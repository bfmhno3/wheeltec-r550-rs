//! Dead reckoning from the wheel encoders.

use core::f32::consts::{PI, TAU};

use libm::{cosf, sinf};

use crate::kinematics::{METERS_PER_COUNT, forward};

/// Pose in the ROS frame, relative to where the controller started.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Odometry {
    /// Accumulated encoder counts per wheel, wrapping.
    pub counts: [i32; 3],
    pub x_m: f32,
    pub y_m: f32,
    /// In (-pi, pi].
    pub yaw_rad: f32,
}

impl Odometry {
    pub const fn new() -> Self {
        Self {
            counts: [0; 3],
            x_m: 0.0,
            y_m: 0.0,
            yaw_rad: 0.0,
        }
    }

    pub fn update(&mut self, delta_counts: [i16; 3]) {
        for (total, delta) in self.counts.iter_mut().zip(delta_counts) {
            *total = total.wrapping_add(i32::from(delta));
        }
        // Forward kinematics is linear, so it maps wheel displacement to body displacement.
        let step = forward(delta_counts.map(|d| f32::from(d) * METERS_PER_COUNT));
        let heading = self.yaw_rad + step.wz_rad_s / 2.0;
        let (sin, cos) = (sinf(heading), cosf(heading));
        self.x_m += step.vx_m_s * cos - step.vy_m_s * sin;
        self.y_m += step.vx_m_s * sin + step.vy_m_s * cos;
        self.yaw_rad = wrap_angle(self.yaw_rad + step.wz_rad_s);
    }
}

/// Brings an angle at most one turn out of range back into (-pi, pi].
pub(crate) fn wrap_angle(angle_rad: f32) -> f32 {
    if angle_rad > PI {
        angle_rad - TAU
    } else if angle_rad <= -PI {
        angle_rad + TAU
    } else {
        angle_rad
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::BASE_RADIUS_M;

    #[test]
    fn straight_line() {
        let mut odometry = Odometry::new();
        for _ in 0..100 {
            odometry.update([0, -1_000, 1_000]);
        }
        let wheel_m = 100_000.0 * METERS_PER_COUNT;
        assert!((odometry.x_m - wheel_m * 2.0 / 1.732_050_8).abs() < 1e-5);
        assert!(odometry.y_m.abs() < 1e-6 && odometry.yaw_rad.abs() < 1e-6);
        assert_eq!(odometry.counts, [0, -100_000, 100_000]);
    }

    #[test]
    fn one_full_turn_in_place() {
        // Each wheel rolls the circumference of the base circle.
        let counts = (TAU * BASE_RADIUS_M / METERS_PER_COUNT) as i32;
        let mut odometry = Odometry::new();
        let mut remaining = counts;
        while remaining > 0 {
            let step = remaining.min(1_000) as i16;
            odometry.update([step; 3]);
            remaining -= i32::from(step);
        }
        assert_eq!(odometry.counts, [counts; 3]);
        assert!(odometry.yaw_rad.abs() < 1e-3);
        assert!(odometry.x_m.abs() < 1e-6 && odometry.y_m.abs() < 1e-6);
    }
}
