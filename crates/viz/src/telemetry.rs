//! Turns reports into curves, state lanes, log messages and the 3D scene.

use std::collections::HashMap;
use std::path::Path;
use std::time::Duration;

use r550_core::arbiter::Source;
use r550_core::battery::BatteryStatus;
use r550_core::chassis::{MotionState, WheelDrive};
use r550_core::motion::SpinMode;
use r550_core::protocol::{DiagnosticsReport, Report, STATUS_NAMES, StateReport};
use r550_core::speed_loop::PWM_PERIOD_COUNTS;
use rerun::{
    EntityPath, RecordingStream, Scalars, SeriesLines, StateChange, TextLog, TextLogLevel,
};

use crate::model::Scene;

pub const TIMELINE: &str = "robot_time";

/// PS2 button names, from bit 0.
const BUTTON_NAMES: [&str; 16] = [
    "SELECT", "L3", "R3", "START", "UP", "RIGHT", "DOWN", "LEFT", "L2", "R2", "L1", "R1",
    "TRIANGLE", "CIRCLE", "CROSS", "SQUARE",
];
/// Status bits that warn when they come on: low battery, the three stalls and the IMU fault.
const WARNING_BITS: u16 = 0b1111_1000;

const WHEELS: [&str; 3] = ["A", "B", "C"];
const XYZ: [&str; 3] = ["x", "y", "z"];

/// Series names of every plot, logged once.
const SERIES: &[(&str, &[&str])] = &[
    ("plots/wheel/a", &["target", "measured"]),
    ("plots/wheel/b", &["target", "measured"]),
    ("plots/wheel/c", &["target", "measured"]),
    ("plots/wheel_error", &WHEELS),
    ("plots/duty", &WHEELS),
    ("plots/velocity/vx/measured", &["measured"]),
    ("plots/velocity/vx/command", &["command"]),
    ("plots/velocity/vy/measured", &["measured"]),
    ("plots/velocity/vy/command", &["command"]),
    ("plots/velocity/wz/measured", &["wheels", "gyro"]),
    ("plots/velocity/wz/command", &["command"]),
    ("plots/attitude/yaw", &["odometry", "IMU", "difference"]),
    ("plots/attitude/tilt", &["roll", "pitch"]),
    ("plots/imu/gyro", &XYZ),
    ("plots/imu/accel", &XYZ),
    ("plots/pose", &["x", "y"]),
    ("plots/encoder", &WHEELS),
    ("plots/battery", &["volts"]),
    ("plots/settings/gains", &["kp", "ki"]),
    ("plots/settings/speed_limit", &["mm/s"]),
    ("plots/inputs/sticks", &["lx", "ly", "rx", "ry"]),
    ("plots/inputs/rc", &["CH1", "CH2", "CH3", "CH4"]),
    ("plots/link", &["state frames lost"]),
];

/// Follows the robot's clock and frame numbers across controller restarts.
#[derive(Default)]
struct LinkTracker {
    offset_us: u64,
    last_us: u64,
    sequence: Option<u8>,
    lost: u64,
}

impl LinkTracker {
    /// Returns the timeline position of `time_us` and whether the controller restarted.
    fn advance(&mut self, time_us: u64) -> (u64, bool) {
        let restarted = time_us < self.last_us;
        if restarted {
            // The timeline keeps rising across the restart.
            self.offset_us += self.last_us;
            self.sequence = None;
        }
        self.last_us = time_us;
        (self.offset_us + time_us, restarted)
    }

    /// Returns how many state frames are missing before number `sequence`.
    fn count(&mut self, sequence: u8) -> u8 {
        let lost = self
            .sequence
            .map_or(0, |last| sequence.wrapping_sub(last).wrapping_sub(1));
        self.sequence = Some(sequence);
        self.lost += u64::from(lost);
        lost
    }
}

pub struct Telemetry {
    rec: RecordingStream,
    scene: Scene,
    link: LinkTracker,
    /// The value last logged to each state lane.
    states: HashMap<&'static str, &'static str>,
    status_lanes: [EntityPath; 8],
    status: Option<u16>,
    buttons: Option<u16>,
}

impl Telemetry {
    pub fn new(rec: RecordingStream, urdf: &Path) -> anyhow::Result<Self> {
        let scene = Scene::new(rec.clone(), urdf)?;
        for &(entity, names) in SERIES {
            rec.log_static(
                entity,
                &SeriesLines::new().with_names(names.iter().copied()),
            )?;
        }
        let status_lanes = STATUS_NAMES
            .map(|name| EntityPath::new(vec!["state".into(), "status".into(), name.into()]));
        Ok(Self {
            rec,
            scene,
            link: LinkTracker::default(),
            states: HashMap::new(),
            status_lanes,
            status: None,
            buttons: None,
        })
    }

    pub fn log(&mut self, report: &Report) -> anyhow::Result<()> {
        let time_us = match report {
            Report::State(state) => state.time_us,
            Report::Diagnostics(diagnostics) => diagnostics.time_us,
        };
        let (timeline_us, restarted) = self.link.advance(time_us);
        self.rec
            .set_time(TIMELINE, Duration::from_micros(timeline_us));
        if restarted {
            self.message(TextLogLevel::WARN, "controller restarted")?;
            self.scene.restart_trail()?;
        }
        match report {
            Report::State(state) => self.state(state),
            Report::Diagnostics(diagnostics) => self.diagnostics(diagnostics),
        }
    }

    fn state(&mut self, state: &StateReport) -> anyhow::Result<()> {
        let lost = self.link.count(state.sequence);
        if lost > 0 {
            self.message(TextLogLevel::WARN, format!("lost {lost} state frames"))?;
        }
        self.scalars("plots/link", [self.link.lost as f64])?;

        let source = source_name(state.source);
        if self.change("state/source", source)? {
            self.message(TextLogLevel::INFO, format!("source: {source}"))?;
        }
        self.status(state.status)?;

        self.scene.state(state)?;

        let velocity = state.velocity;
        self.scalar("plots/velocity/vx/measured", velocity.vx_m_s)?;
        self.scalar("plots/velocity/vy/measured", velocity.vy_m_s)?;
        self.floats(
            "plots/velocity/wz/measured",
            [velocity.wz_rad_s, state.gyro_rad_s[2]],
        )?;

        let [roll, pitch, imu_yaw] = euler_deg(state.quaternion);
        let odometry = state.odometry;
        let yaw = odometry.yaw_rad.to_degrees();
        let difference = (yaw - imu_yaw + 180.0).rem_euclid(360.0) - 180.0;
        self.floats("plots/attitude/yaw", [yaw, imu_yaw, difference])?;
        self.floats("plots/attitude/tilt", [roll, pitch])?;

        self.floats("plots/imu/gyro", state.gyro_rad_s)?;
        self.floats("plots/imu/accel", state.accel_m_s2)?;
        self.floats("plots/pose", [odometry.x_m, odometry.y_m])?;
        self.scalars("plots/encoder", odometry.counts.map(f64::from))?;
        self.scalar("plots/battery", f32::from(state.battery_mv) / 1_000.0)
    }

    fn diagnostics(&mut self, report: &DiagnosticsReport) -> anyhow::Result<()> {
        let motion = motion_name(report.state);
        if self.change("state/motion", motion)? {
            self.message(TextLogLevel::INFO, format!("motion state: {motion}"))?;
        }
        let drive = match report.drive {
            WheelDrive::Coast => "coast",
            WheelDrive::Brake => "brake",
            WheelDrive::Duty(_) => "duty",
        };
        self.change("state/drive", drive)?;
        let battery = match report.battery {
            BatteryStatus::Ok => "ok",
            BatteryStatus::Warning => "warning",
            BatteryStatus::Cutoff => "cutoff",
        };
        self.change("state/battery", battery)?;
        let spin = match (report.command.unwrap_or_default().spin, report.spinning) {
            (SpinMode::Off, false) => "off",
            (SpinMode::Off, true) => "off, spinning",
            (SpinMode::Align, false) => "align",
            (SpinMode::Align, true) => "align, spinning",
            (SpinMode::On, false) => "on",
            (SpinMode::On, true) => "on, spinning",
        };
        self.change("state/spin", spin)?;
        let presence = |present| if present { "present" } else { "absent" };
        self.change("state/pad", presence(report.pad.is_some()))?;
        self.change("state/rc", presence(report.rc_channels_us.is_some()))?;
        // The wire is active low.
        self.buttons(report.pad.map_or(0, |pad| !pad.buttons))?;

        self.scene.command(report.command)?;

        let wheels = ["plots/wheel/a", "plots/wheel/b", "plots/wheel/c"];
        for (i, entity) in wheels.into_iter().enumerate() {
            self.floats(entity, [report.target_m_s[i], report.measured_m_s[i]])?;
        }
        let error =
            std::array::from_fn::<f32, 3, _>(|i| report.target_m_s[i] - report.measured_m_s[i]);
        self.floats("plots/wheel_error", error)?;
        let duty = match report.drive {
            WheelDrive::Duty(duty) => duty,
            WheelDrive::Coast | WheelDrive::Brake => [0; 3],
        };
        self.floats(
            "plots/duty",
            duty.map(|d| f32::from(d) / f32::from(PWM_PERIOD_COUNTS) * 100.0),
        )?;

        let command = report.command.unwrap_or_default().velocity;
        self.scalar("plots/velocity/vx/command", command.vx_m_s)?;
        self.scalar("plots/velocity/vy/command", command.vy_m_s)?;
        self.scalar("plots/velocity/wz/command", command.wz_rad_s)?;

        let settings = report.settings;
        self.floats(
            "plots/settings/gains",
            [settings.gains.kp, settings.gains.ki],
        )?;
        self.scalar("plots/settings/speed_limit", f32::from(settings.speed_mm_s))?;

        if let Some(pad) = report.pad {
            self.floats(
                "plots/inputs/sticks",
                [pad.lx, pad.ly, pad.rx, pad.ry].map(f32::from),
            )?;
        }
        if let Some(channels) = report.rc_channels_us {
            self.floats("plots/inputs/rc", channels.map(f32::from))?;
        }
        Ok(())
    }

    fn status(&mut self, bits: u16) -> anyhow::Result<()> {
        let previous = self.status.replace(bits);
        for (i, lane) in self.status_lanes.iter().enumerate() {
            let set = bits & (1 << i) != 0;
            if previous.is_none_or(|previous| set != (previous & (1 << i) != 0)) {
                let value = if set { "on" } else { "off" };
                self.rec.log(lane.clone(), &StateChange::single(value))?;
            }
        }
        let raised = bits & !previous.unwrap_or(0) & WARNING_BITS;
        for (i, name) in STATUS_NAMES.iter().enumerate() {
            if raised & (1 << i) != 0 {
                self.message(TextLogLevel::WARN, *name)?;
            }
        }
        Ok(())
    }

    fn buttons(&mut self, pressed: u16) -> anyhow::Result<()> {
        if self.buttons.replace(pressed) == Some(pressed) {
            return Ok(());
        }
        let names: Vec<_> = BUTTON_NAMES
            .iter()
            .enumerate()
            .filter(|(i, _)| pressed & (1 << i) != 0)
            .map(|(_, name)| *name)
            .collect();
        let value = if names.is_empty() {
            "none".to_owned()
        } else {
            names.join("+")
        };
        self.rec.log("state/buttons", &StateChange::single(value))?;
        Ok(())
    }

    /// Logs a state lane when its value changes, and returns whether it did.
    fn change(&mut self, entity: &'static str, value: &'static str) -> anyhow::Result<bool> {
        if self.states.insert(entity, value) == Some(value) {
            return Ok(false);
        }
        self.rec.log(entity, &StateChange::single(value))?;
        Ok(true)
    }

    fn message(&self, level: &str, text: impl Into<String>) -> anyhow::Result<()> {
        self.rec
            .log("log", &TextLog::new(text.into()).with_level(level))?;
        Ok(())
    }

    fn scalar(&self, entity: &str, value: f32) -> anyhow::Result<()> {
        self.floats(entity, [value])
    }

    fn floats<const N: usize>(&self, entity: &str, values: [f32; N]) -> anyhow::Result<()> {
        self.scalars(entity, values.map(f64::from))
    }

    fn scalars<const N: usize>(&self, entity: &str, values: [f64; N]) -> anyhow::Result<()> {
        self.rec.log(entity, &Scalars::new(values))?;
        Ok(())
    }
}

/// Roll, pitch and yaw in degrees of a body to world quaternion, w first.
fn euler_deg([w, x, y, z]: [f32; 4]) -> [f32; 3] {
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw].map(f32::to_degrees)
}

fn source_name(source: Option<Source>) -> &'static str {
    match source {
        None => "none",
        Some(Source::Ps2) => "PS2",
        Some(Source::Rc) => "RC",
        Some(Source::Bluetooth) => "Bluetooth",
        Some(Source::Usart3) => "USART3",
        Some(Source::Usart1) => "USART1",
        Some(Source::Uart5) => "UART5",
        Some(Source::Can) => "CAN",
    }
}

fn motion_name(state: MotionState) -> &'static str {
    match state {
        MotionState::SwitchOff => "switch off",
        MotionState::Stalled => "stalled",
        MotionState::LowBattery => "low battery",
        MotionState::Calibrating => "calibrating",
        MotionState::Idle => "idle",
        MotionState::Driving => "driving",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_timeline_keeps_rising_across_a_restart() {
        let mut link = LinkTracker::default();
        assert_eq!(link.advance(1_000_000), (1_000_000, false));
        assert_eq!(link.advance(1_000_000), (1_000_000, false));
        link.count(200);
        assert_eq!(link.advance(20_000), (1_020_000, true));
        // The frame numbers start over too, so nothing counts as lost.
        assert_eq!(link.count(0), 0);
        assert_eq!(link.advance(40_000), (1_040_000, false));
        assert_eq!(link.advance(10_000), (1_050_000, true));
    }

    #[test]
    fn counts_lost_frames_across_the_wrap() {
        let mut link = LinkTracker::default();
        assert_eq!(link.count(254), 0);
        assert_eq!(link.count(255), 0);
        assert_eq!(link.count(0), 0);
        assert_eq!(link.count(3), 2);
        link.count(254);
        assert_eq!(link.count(1), 2);
        assert_eq!(link.lost, 2 + 250 + 2);
    }
}
