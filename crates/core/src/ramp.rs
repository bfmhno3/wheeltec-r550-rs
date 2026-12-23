//! Acceleration limiting that keeps the direction of planar motion.

use libm::sqrtf;

use crate::kinematics::{BodyVelocity, CONTROL_PERIOD_S};

const LINEAR_ACCEL_M_S2: f32 = 1.0;
const LINEAR_DECEL_M_S2: f32 = 2.5;
const ANGULAR_ACCEL_RAD_S2: f32 = 5.0;
const ANGULAR_DECEL_RAD_S2: f32 = 12.0;

#[derive(Clone, Copy, Debug, Default)]
pub struct VelocityRamp {
    current: BodyVelocity,
}

impl VelocityRamp {
    pub const fn new() -> Self {
        Self {
            current: BodyVelocity::ZERO,
        }
    }

    /// Advances one control period toward `target`.
    pub fn step(&mut self, target: BodyVelocity) -> BodyVelocity {
        let c = &mut self.current;

        let dx = target.vx_m_s - c.vx_m_s;
        let dy = target.vy_m_s - c.vy_m_s;
        let slowing = target.vx_m_s * target.vx_m_s + target.vy_m_s * target.vy_m_s
            < c.vx_m_s * c.vx_m_s + c.vy_m_s * c.vy_m_s
            || target.vx_m_s * c.vx_m_s + target.vy_m_s * c.vy_m_s < 0.0;
        let max = CONTROL_PERIOD_S
            * if slowing {
                LINEAR_DECEL_M_S2
            } else {
                LINEAR_ACCEL_M_S2
            };
        let distance = sqrtf(dx * dx + dy * dy);
        if distance <= max {
            c.vx_m_s = target.vx_m_s;
            c.vy_m_s = target.vy_m_s;
        } else {
            c.vx_m_s += dx * max / distance;
            c.vy_m_s += dy * max / distance;
        }

        c.wz_rad_s = step_angular(c.wz_rad_s, target.wz_rad_s);

        self.current
    }

    /// Continues from `current`, for when something else has been driving.
    pub fn set(&mut self, current: BodyVelocity) {
        self.current = current;
    }
}

/// Advances an angular velocity one control period toward `target_rad_s`.
pub(crate) fn step_angular(current_rad_s: f32, target_rad_s: f32) -> f32 {
    let dw = target_rad_s - current_rad_s;
    let slowing = target_rad_s.abs() < current_rad_s.abs() || target_rad_s * current_rad_s < 0.0;
    let max = CONTROL_PERIOD_S
        * if slowing {
            ANGULAR_DECEL_RAD_S2
        } else {
            ANGULAR_ACCEL_RAD_S2
        };
    if dw.abs() <= max {
        target_rad_s
    } else {
        current_rad_s + max * dw.signum()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn starts_in_the_target_direction_and_arrives() {
        let target = BodyVelocity {
            vx_m_s: 0.3,
            vy_m_s: 0.4,
            wz_rad_s: 0.0,
        };
        let mut ramp = VelocityRamp::new();
        for _ in 0..49 {
            let v = ramp.step(target);
            assert!((v.vy_m_s / v.vx_m_s - 4.0 / 3.0).abs() < 1e-4);
            assert_ne!(v, target);
        }
        // 0.5 m/s at 1 m/s2 takes 50 periods; allow one for rounding.
        ramp.step(target);
        assert_eq!(ramp.step(target), target);
    }

    #[test]
    fn reversal_passes_through_zero_without_jumping() {
        let target = BodyVelocity {
            vx_m_s: 0.5,
            vy_m_s: 0.0,
            wz_rad_s: 2.0,
        };
        let reverse = BodyVelocity {
            vx_m_s: -0.5,
            vy_m_s: 0.0,
            wz_rad_s: -2.0,
        };
        let mut ramp = VelocityRamp::new();
        for _ in 0..100 {
            ramp.step(target);
        }
        let mut previous = ramp.step(target);
        for _ in 0..100 {
            let v = ramp.step(reverse);
            assert!((v.vx_m_s - previous.vx_m_s).abs() <= 0.025 + 1e-6);
            assert!((v.wz_rad_s - previous.wz_rad_s).abs() <= 0.12 + 1e-6);
            previous = v;
        }
        assert_eq!(previous, reverse);
    }
}
