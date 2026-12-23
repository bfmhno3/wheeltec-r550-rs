//! State shared by the manual inputs: PS2, RC and Bluetooth.

use crate::kinematics::BodyVelocity;
use crate::motion::{MotionCommand, SpinMode};
use crate::speed_loop::SpeedGains;

const DEFAULT_SPEED_MM_S: u16 = 500;
pub const MAX_SPEED_MM_S: u16 = 1_000;
/// A centred input keeps control this long after the last motion.
const HOLD_US: u64 = 500_000;

/// Settings the operator can change at run time.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ManualSettings {
    pub speed_mm_s: u16,
    pub gains: SpeedGains,
}

impl ManualSettings {
    pub const DEFAULT: Self = Self {
        speed_mm_s: DEFAULT_SPEED_MM_S,
        gains: SpeedGains::DEFAULT,
    };

    pub fn adjust_speed(&mut self, delta_mm_s: i32) {
        let speed = i32::from(self.speed_mm_s).saturating_add(delta_mm_s);
        self.speed_mm_s = speed.clamp(0, i32::from(MAX_SPEED_MM_S)) as u16;
    }
}

impl Default for ManualSettings {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// Decides when a manual input claims the robot.
#[derive(Clone, Copy, Debug, Default)]
pub struct ManualHold {
    last_motion_us: Option<u64>,
}

impl ManualHold {
    pub const fn new() -> Self {
        Self {
            last_motion_us: None,
        }
    }

    /// `None` means the input gives up control, which hands it back to the host.
    pub fn update(&mut self, command: MotionCommand, now_us: u64) -> Option<MotionCommand> {
        if command.velocity != BodyVelocity::ZERO || command.spin == SpinMode::On {
            self.extend(now_us);
            return Some(command);
        }
        self.last_motion_us
            .is_some_and(|at| now_us.saturating_sub(at) < HOLD_US)
            .then_some(command)
    }

    /// Counts as motion, for when the robot moves although the input is centred.
    pub fn extend(&mut self, now_us: u64) {
        self.last_motion_us = Some(now_us);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn holds_zero_for_half_a_second_after_motion() {
        let motion = MotionCommand::from(BodyVelocity {
            vx_m_s: 0.5,
            ..BodyVelocity::ZERO
        });
        let zero = MotionCommand::default();
        let mut hold = ManualHold::new();
        assert_eq!(hold.update(zero, 0), None);
        assert_eq!(hold.update(motion, 1_000), Some(motion));
        assert_eq!(hold.update(zero, 500_999), Some(zero));
        assert_eq!(hold.update(zero, 501_000), None);
    }

    #[test]
    fn spinning_keeps_control_and_alignment_passes_through() {
        let on = MotionCommand {
            spin: SpinMode::On,
            ..MotionCommand::default()
        };
        let align = MotionCommand {
            spin: SpinMode::Align,
            ..MotionCommand::default()
        };
        let mut hold = ManualHold::new();
        assert_eq!(hold.update(on, 0), Some(on));
        assert_eq!(hold.update(on, 600_000), Some(on));
        assert_eq!(hold.update(align, 700_000), Some(align));
        hold.extend(1_000_000);
        assert_eq!(hold.update(align, 1_499_999), Some(align));
        assert_eq!(hold.update(align, 1_500_000), None);
    }

    #[test]
    fn speed_is_clamped() {
        let mut settings = ManualSettings::DEFAULT;
        settings.adjust_speed(10_000);
        assert_eq!(settings.speed_mm_s, MAX_SPEED_MM_S);
        settings.adjust_speed(-10_000);
        assert_eq!(settings.speed_mm_s, 0);
    }
}
