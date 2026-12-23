//! The motion control step: safety gating, ramping, kinematics, speed loops and odometry.

use crate::kinematics::{
    BodyVelocity, CONTROL_PERIOD_S, MAX_WHEEL_SPEED_M_S, METERS_PER_COUNT, forward, inverse,
    limit_wheel_speeds,
};
use crate::odometry::Odometry;
use crate::ramp::VelocityRamp;
use crate::speed_loop::{SpeedGains, SpeedLoop};
use crate::stall::StallDetector;

/// Blocked motors brake this long before they are released.
const BRAKE_TICKS: u8 = 100;
/// The wheels must be still this long before the loop stops regulating.
const IDLE_TICKS: u8 = 10;
const STILL_M_S: f32 = 0.02;

#[derive(Clone, Copy, Debug, Default)]
pub struct ChassisInput {
    /// Encoder counts since the previous step, positive for positive wheel rotation.
    pub wheel_delta_counts: [i16; 3],
    /// The arbitrated command, `None` when no source is alive.
    pub command: Option<BodyVelocity>,
    pub enable_switch: bool,
    pub battery_low: bool,
    pub calibrating: bool,
    pub gains: SpeedGains,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum WheelDrive {
    #[default]
    Coast,
    Brake,
    /// Signed duty in PWM counts.
    Duty([i16; 3]),
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MotionState {
    #[default]
    SwitchOff,
    Stalled,
    LowBattery,
    Calibrating,
    Idle,
    Driving,
}

impl MotionState {
    /// No safety condition is holding the motors.
    pub fn motion_allowed(self) -> bool {
        matches!(self, Self::Idle | Self::Driving)
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct ChassisOutput {
    pub drive: WheelDrive,
    pub state: MotionState,
    pub stalled: [bool; 3],
    pub target_m_s: [f32; 3],
    pub measured_m_s: [f32; 3],
    /// Measured chassis velocity.
    pub velocity: BodyVelocity,
}

impl ChassisOutput {
    /// Motors released with the enable switch off.
    pub const STOPPED: Self = Self {
        drive: WheelDrive::Coast,
        state: MotionState::SwitchOff,
        stalled: [false; 3],
        target_m_s: [0.0; 3],
        measured_m_s: [0.0; 3],
        velocity: BodyVelocity::ZERO,
    };
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Chassis {
    ramp: VelocityRamp,
    loops: [SpeedLoop; 3],
    stall: [StallDetector; 3],
    odometry: Odometry,
    /// Duty applied during the current period.
    duty: [f32; 3],
    blocked_ticks: u8,
    still_ticks: u8,
}

impl Chassis {
    pub const fn new() -> Self {
        Self {
            ramp: VelocityRamp::new(),
            loops: [SpeedLoop::new(); 3],
            stall: [StallDetector::new(); 3],
            odometry: Odometry::new(),
            duty: [0.0; 3],
            blocked_ticks: 0,
            still_ticks: 0,
        }
    }

    pub fn odometry(&self) -> Odometry {
        self.odometry
    }

    /// Runs one control period of [`CONTROL_PERIOD_S`].
    pub fn step(&mut self, input: &ChassisInput) -> ChassisOutput {
        self.odometry.update(input.wheel_delta_counts);
        let measured_m_s = input
            .wheel_delta_counts
            .map(|d| f32::from(d) * METERS_PER_COUNT / CONTROL_PERIOD_S);

        let mut stalled = [false; 3];
        for (i, detector) in self.stall.iter_mut().enumerate() {
            if !input.enable_switch {
                detector.reset();
            }
            stalled[i] = detector.update(self.duty[i], measured_m_s[i]);
        }

        let mut output = ChassisOutput {
            stalled,
            measured_m_s,
            velocity: forward(measured_m_s),
            ..ChassisOutput::default()
        };

        let blocked = if !input.enable_switch {
            Some(MotionState::SwitchOff)
        } else if stalled.contains(&true) {
            Some(MotionState::Stalled)
        } else if input.battery_low {
            Some(MotionState::LowBattery)
        } else if input.calibrating {
            Some(MotionState::Calibrating)
        } else {
            None
        };
        if let Some(state) = blocked {
            self.ramp.reset();
            self.stop_loops();
            self.still_ticks = 0;
            output.state = state;
            output.drive = if self.blocked_ticks < BRAKE_TICKS {
                self.blocked_ticks += 1;
                WheelDrive::Brake
            } else {
                WheelDrive::Coast
            };
            return output;
        }
        self.blocked_ticks = 0;

        let target = input.command.unwrap_or(BodyVelocity::ZERO);
        let ramped = self.ramp.step(target);
        output.target_m_s = limit_wheel_speeds(inverse(ramped), MAX_WHEEL_SPEED_M_S);

        let still = target == BodyVelocity::ZERO
            && ramped == BodyVelocity::ZERO
            && measured_m_s.iter().all(|m| m.abs() < STILL_M_S);
        self.still_ticks = if still {
            self.still_ticks.saturating_add(1)
        } else {
            0
        };
        if self.still_ticks >= IDLE_TICKS {
            self.stop_loops();
            output.state = MotionState::Idle;
            output.drive = WheelDrive::Brake;
            return output;
        }

        for (i, speed_loop) in self.loops.iter_mut().enumerate() {
            self.duty[i] = speed_loop.update(output.target_m_s[i], measured_m_s[i], input.gains);
        }
        output.state = MotionState::Driving;
        output.drive = WheelDrive::Duty(self.duty.map(|d| d as i16));
        output
    }

    fn stop_loops(&mut self) {
        self.loops = [SpeedLoop::new(); 3];
        self.duty = [0.0; 3];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::speed_loop::PWM_PERIOD_COUNTS;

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
                let counts = self.speed_m_s[i] * CONTROL_PERIOD_S / METERS_PER_COUNT
                    + self.residual_counts[i];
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

    fn enabled(command: Option<BodyVelocity>) -> ChassisInput {
        ChassisInput {
            command,
            enable_switch: true,
            ..ChassisInput::default()
        }
    }

    const FORWARD: BodyVelocity = BodyVelocity {
        vx_m_s: 0.5,
        vy_m_s: 0.0,
        wz_rad_s: 0.0,
    };

    #[test]
    fn reaches_the_commanded_speed_then_idles() {
        let mut rig = Rig::default();
        let mut output = ChassisOutput::default();
        for _ in 0..300 {
            output = rig.step(enabled(Some(FORWARD)));
        }
        assert_eq!(output.state, MotionState::Driving);
        assert!((output.velocity.vx_m_s - 0.5).abs() < 0.025);
        for _ in 0..300 {
            output = rig.step(enabled(None));
        }
        assert_eq!(output.state, MotionState::Idle);
        assert_eq!(output.drive, WheelDrive::Brake);
    }

    #[test]
    fn every_blocked_state_brakes_then_coasts() {
        let base = enabled(Some(FORWARD));
        let cases = [
            (
                ChassisInput {
                    enable_switch: false,
                    ..base
                },
                MotionState::SwitchOff,
            ),
            (
                ChassisInput {
                    battery_low: true,
                    ..base
                },
                MotionState::LowBattery,
            ),
            (
                ChassisInput {
                    calibrating: true,
                    ..base
                },
                MotionState::Calibrating,
            ),
        ];
        for (input, state) in cases {
            let mut chassis = Chassis::new();
            for tick in 0..200 {
                let output = chassis.step(&input);
                assert_eq!(output.state, state);
                let expected = if tick < 100 {
                    WheelDrive::Brake
                } else {
                    WheelDrive::Coast
                };
                assert_eq!(output.drive, expected);
            }
        }
    }

    #[test]
    fn stuck_wheels_stall_until_the_switch_is_cycled() {
        let mut chassis = Chassis::new();
        let input = enabled(Some(FORWARD));
        let tripped = (0..300).any(|_| chassis.step(&input).state == MotionState::Stalled);
        assert!(tripped);
        assert_eq!(chassis.step(&input).drive, WheelDrive::Brake);
        chassis.step(&ChassisInput {
            enable_switch: false,
            ..input
        });
        assert_eq!(chassis.step(&input).state, MotionState::Driving);
    }

    #[test]
    fn reenabling_starts_from_zero_duty() {
        let mut rig = Rig::default();
        for _ in 0..200 {
            rig.step(enabled(Some(FORWARD)));
        }
        rig.step(ChassisInput {
            enable_switch: false,
            ..enabled(Some(FORWARD))
        });
        rig.speed_m_s = [0.0; 3];
        rig.residual_counts = [0.0; 3];
        let first = rig.chassis.step(&enabled(Some(FORWARD)));
        let WheelDrive::Duty(duty) = first.drive else {
            panic!("not driving: {first:?}");
        };
        // One ramp step of at most 0.01 m/s, with no duty carried over.
        let gains = SpeedGains::DEFAULT;
        let limit = ((gains.kp + gains.ki) * 0.01) as i16;
        assert!(duty.iter().all(|d| d.abs() <= limit), "{duty:?}");
    }
}
