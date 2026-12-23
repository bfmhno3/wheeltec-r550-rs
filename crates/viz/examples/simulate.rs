//! Writes the frames a driving robot would send to standard output, in real time:
//! `cargo run -p r550-viz --example simulate --target host-tuple | just viz -`

use std::io::Write;
use std::time::{Duration, Instant};

use r550_core::arbiter::Source;
use r550_core::battery::BatteryStatus;
use r550_core::chassis::{Chassis, ChassisInput, ChassisOutput, WheelDrive};
use r550_core::kinematics::{BodyVelocity, CONTROL_PERIOD_S, METERS_PER_COUNT};
use r550_core::manual::ManualSettings;
use r550_core::motion::MotionCommand;
use r550_core::protocol::{
    DIAGNOSTICS_WIRE_LEN, DiagnosticsReport, STATE_WIRE_LEN, StateReport, StatusFlags,
    encode_diagnostics, encode_state,
};
use r550_core::speed_loop::PWM_PERIOD_COUNTS;

const TICK: Duration = Duration::from_millis(10);

/// Duration in control periods and velocity `[vx, vy, wz]` of each leg.
const LEGS: [(u32, Option<[f32; 3]>); 4] = [
    (400, Some([0.3, 0.0, 0.0])),
    (400, Some([0.0, 0.3, 0.0])),
    (400, Some([0.0, 0.0, 1.0])),
    (200, None),
];

/// First-order motors with encoders, closed around the controller.
#[derive(Default)]
struct Rig {
    chassis: Chassis,
    speed_m_s: [f32; 3],
    residual_counts: [f32; 3],
}

impl Rig {
    fn step(&mut self, mut input: ChassisInput) -> ChassisOutput {
        for i in 0..3 {
            let counts =
                self.speed_m_s[i] * CONTROL_PERIOD_S / METERS_PER_COUNT + self.residual_counts[i];
            input.wheel_delta_counts[i] = counts as i16;
            self.residual_counts[i] = counts - f32::from(input.wheel_delta_counts[i]);
        }
        let output = self.chassis.step(&input);
        for i in 0..3 {
            let duty = match output.drive {
                WheelDrive::Duty(d) => f32::from(d[i]),
                WheelDrive::Brake | WheelDrive::Coast => 0.0,
            };
            let steady = duty / f32::from(PWM_PERIOD_COUNTS) * 1.15;
            self.speed_m_s[i] += (steady - self.speed_m_s[i]) * 0.1;
        }
        output
    }
}

fn main() -> std::io::Result<()> {
    let mut out = std::io::stdout().lock();
    let mut rig = Rig::default();
    let settings = ManualSettings::DEFAULT;
    let mut state_wire = [0; STATE_WIRE_LEN];
    let mut diagnostics_wire = [0; DIAGNOSTICS_WIRE_LEN];
    let mut deadline = Instant::now();
    let mut tick = 0_u32;
    let mut sequence = 0_u8;
    let commands = LEGS.into_iter().flat_map(|(ticks, velocity)| {
        let command = velocity.map(|[vx_m_s, vy_m_s, wz_rad_s]| {
            MotionCommand::from(BodyVelocity {
                vx_m_s,
                vy_m_s,
                wz_rad_s,
            })
        });
        (0..ticks).map(move |_| command)
    });
    for command in commands {
        let output = rig.step(ChassisInput {
            command,
            enable_switch: true,
            gains: settings.gains,
            ..ChassisInput::default()
        });
        tick += 1;
        deadline += TICK;
        std::thread::sleep(deadline.saturating_duration_since(Instant::now()));
        // Frames go out at half the control rate.
        if !tick.is_multiple_of(2) {
            continue;
        }

        let time_us = u64::from(tick) * TICK.as_micros() as u64;
        let odometry = rig.chassis.odometry();
        // The IMU agrees with the wheels.
        let (sin, cos) = (odometry.yaw_rad / 2.0).sin_cos();
        let status = StatusFlags {
            enable_switch: true,
            state: output.state,
            ..StatusFlags::default()
        };
        let state = StateReport {
            sequence,
            source: command.map(|_| Source::Usart3),
            status: status.bits(),
            battery_mv: 12_000,
            time_us,
            odometry,
            velocity: output.velocity,
            gyro_rad_s: [0.0, 0.0, output.velocity.wz_rad_s],
            accel_m_s2: [0.0, 0.0, 9.806_65],
            quaternion: [cos, 0.0, 0.0, sin],
        };
        let diagnostics = DiagnosticsReport {
            sequence,
            time_us,
            state: output.state,
            drive: output.drive,
            spinning: output.spinning,
            command,
            battery: BatteryStatus::Ok,
            settings,
            target_m_s: output.target_m_s,
            measured_m_s: output.measured_m_s,
            pad: None,
            rc_channels_us: None,
        };
        out.write_all(encode_state(&state, &mut state_wire))?;
        out.write_all(encode_diagnostics(&diagnostics, &mut diagnostics_wire))?;
        out.flush()?;
        sequence = sequence.wrapping_add(1);
    }
    Ok(())
}
