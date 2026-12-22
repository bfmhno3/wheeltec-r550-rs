//! Three-wheel omni kinematics. Wheel arrays are always `[A, B, C]`.

use core::f32::consts::PI;

/// Period of the motor control loop.
pub const CONTROL_PERIOD_S: f32 = 0.01;
pub const WHEEL_DIAMETER_M: f32 = 0.060;
/// Distance from the chassis centre to each wheel.
pub const BASE_RADIUS_M: f32 = 0.109;
/// Quadrature decoding (4) x GMR lines (500) x gear ratio (30).
pub const COUNTS_PER_WHEEL_REV: f32 = 60_000.0;
pub const METERS_PER_COUNT: f32 = PI * WHEEL_DIAMETER_M / COUNTS_PER_WHEEL_REV;
pub const MAX_WHEEL_SPEED_M_S: f32 = 1.0;

const SQRT_3: f32 = 1.732_050_8;

/// Chassis velocity in the ROS frame: x forward, y left, z counter-clockwise.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BodyVelocity {
    pub vx_m_s: f32,
    pub vy_m_s: f32,
    pub wz_rad_s: f32,
}

impl BodyVelocity {
    pub const ZERO: Self = Self {
        vx_m_s: 0.0,
        vy_m_s: 0.0,
        wz_rad_s: 0.0,
    };
}

/// Wheel rim speeds in m/s that produce the given chassis velocity.
pub fn inverse(v: BodyVelocity) -> [f32; 3] {
    let spin = BASE_RADIUS_M * v.wz_rad_s;
    [
        v.vy_m_s + spin,
        -SQRT_3 / 2.0 * v.vx_m_s - v.vy_m_s / 2.0 + spin,
        SQRT_3 / 2.0 * v.vx_m_s - v.vy_m_s / 2.0 + spin,
    ]
}

/// Chassis velocity that results from the given wheel rim speeds.
pub fn forward([a, b, c]: [f32; 3]) -> BodyVelocity {
    BodyVelocity {
        vx_m_s: (c - b) / SQRT_3,
        vy_m_s: (2.0 * a - b - c) / 3.0,
        wz_rad_s: (a + b + c) / (3.0 * BASE_RADIUS_M),
    }
}

/// Scales all wheels by one factor so that none exceeds `max`, keeping the direction of travel.
pub fn limit_wheel_speeds(wheels: [f32; 3], max: f32) -> [f32; 3] {
    let peak = wheels.iter().fold(0.0_f32, |peak, w| peak.max(w.abs()));
    if peak > max {
        wheels.map(|w| w * max / peak)
    } else {
        wheels
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn velocity(vx_m_s: f32, vy_m_s: f32, wz_rad_s: f32) -> BodyVelocity {
        BodyVelocity {
            vx_m_s,
            vy_m_s,
            wz_rad_s,
        }
    }

    #[test]
    fn forward_inverts_inverse() {
        let v = velocity(0.3, -0.2, 1.1);
        let back = forward(inverse(v));
        assert!((back.vx_m_s - v.vx_m_s).abs() < 1e-6);
        assert!((back.vy_m_s - v.vy_m_s).abs() < 1e-6);
        assert!((back.wz_rad_s - v.wz_rad_s).abs() < 1e-5);
    }

    #[test]
    fn wheel_directions_for_pure_motions() {
        let x = inverse(velocity(1.0, 0.0, 0.0));
        assert!(x[0] == 0.0 && x[1] < 0.0 && x[2] > 0.0);
        let y = inverse(velocity(0.0, 1.0, 0.0));
        assert!(y[0] > 0.0 && y[1] < 0.0 && y[2] < 0.0);
        let z = inverse(velocity(0.0, 0.0, 1.0));
        assert!(z.iter().all(|w| *w == BASE_RADIUS_M));
    }

    #[test]
    fn limiting_keeps_ratios() {
        assert_eq!(limit_wheel_speeds([2.0, -4.0, 1.0], 1.0), [0.5, -1.0, 0.25]);
        assert_eq!(limit_wheel_speeds([0.5, -0.5, 0.0], 1.0), [0.5, -0.5, 0.0]);
    }
}
