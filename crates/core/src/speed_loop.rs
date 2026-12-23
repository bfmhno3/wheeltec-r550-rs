//! Incremental PI speed controller for one wheel.

use crate::kinematics::CONTROL_PERIOD_S;

/// Timer counts in one motor PWM period.
pub const PWM_PERIOD_COUNTS: u16 = 16_800;
pub const MAX_DUTY: f32 = 16_700.0;
/// Mean wheel speed at full duty, measured at about 11.8 V.
const NO_LOAD_SPEED_M_S: f32 = 1.28;
const MAX_TRACKING_LAG_S: f32 = 0.25;

/// Gains in PWM counts per m/s of error, applied once per control period.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpeedGains {
    pub kp: f32,
    pub ki: f32,
}

impl SpeedGains {
    /// Tuned with the wheels off the ground; the vendor's 300/300 took over a second to settle.
    pub const DEFAULT: Self = Self {
        kp: 4_000.0,
        ki: 1_000.0,
    };

    /// How far the wheel speed trails a changing target. The integral term sets it.
    pub fn tracking_lag_s(self) -> f32 {
        // A zero `ki` divides to infinity, which the limit catches.
        (CONTROL_PERIOD_S * f32::from(PWM_PERIOD_COUNTS) / (self.ki * NO_LOAD_SPEED_M_S))
            .min(MAX_TRACKING_LAG_S)
    }
}

impl Default for SpeedGains {
    fn default() -> Self {
        Self::DEFAULT
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct SpeedLoop {
    duty: f32,
    previous_error_m_s: f32,
}

impl SpeedLoop {
    pub const fn new() -> Self {
        Self {
            duty: 0.0,
            previous_error_m_s: 0.0,
        }
    }

    /// Returns the signed duty in PWM counts.
    pub fn update(&mut self, target_m_s: f32, measured_m_s: f32, gains: SpeedGains) -> f32 {
        let error = target_m_s - measured_m_s;
        self.duty += gains.kp * (error - self.previous_error_m_s) + gains.ki * error;
        self.duty = self.duty.clamp(-MAX_DUTY, MAX_DUTY);
        self.previous_error_m_s = error;
        self.duty
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn saturates_and_resets() {
        let mut speed_loop = SpeedLoop::new();
        for _ in 0..1_000 {
            speed_loop.update(1.0, 0.0, SpeedGains::DEFAULT);
        }
        assert_eq!(speed_loop.update(1.0, 0.0, SpeedGains::DEFAULT), MAX_DUTY);
        // Saturation must not wind up: the output leaves the limit at once.
        assert!(speed_loop.update(1.0, 1.1, SpeedGains::DEFAULT) < MAX_DUTY);
        speed_loop.reset();
        assert_eq!(speed_loop.update(0.0, 0.0, SpeedGains::DEFAULT), 0.0);
    }
}
