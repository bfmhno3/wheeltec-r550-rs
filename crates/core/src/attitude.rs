//! Mahony attitude filter with proportional correction only.

use libm::{atan2f, cosf, sinf, sqrtf};

use crate::imu::STANDARD_GRAVITY_M_S2;

const GAIN: f32 = 1.0;

/// Orientation of the body relative to a world frame with z up.
#[derive(Clone, Copy, Debug)]
pub struct Attitude {
    q: [f32; 4],
    aligned: bool,
}

impl Default for Attitude {
    fn default() -> Self {
        Self::new()
    }
}

impl Attitude {
    pub const fn new() -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            aligned: false,
        }
    }

    /// Body to world quaternion, w first.
    pub fn quaternion(&self) -> [f32; 4] {
        self.q
    }

    /// The first call sets roll and pitch from gravity, with zero yaw.
    pub fn update(&mut self, gyro_rad_s: [f32; 3], accel_m_s2: [f32; 3], dt_s: f32) {
        let [ax, ay, az] = accel_m_s2;
        if !self.aligned {
            let roll = atan2f(ay, az) / 2.0;
            let pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) / 2.0;
            let (sr, cr) = (sinf(roll), cosf(roll));
            let (sp, cp) = (sinf(pitch), cosf(pitch));
            self.q = [cr * cp, sr * cp, cr * sp, -sr * sp];
            self.aligned = true;
            return;
        }

        let [w, x, y, z] = self.q;
        let [mut gx, mut gy, mut gz] = gyro_rad_s;
        let norm = sqrtf(ax * ax + ay * ay + az * az);
        // Accelerometer readings far from 1 g are dominated by motion.
        if (0.85 * STANDARD_GRAVITY_M_S2..=1.15 * STANDARD_GRAVITY_M_S2).contains(&norm) {
            let (ax, ay, az) = (ax / norm, ay / norm, az / norm);
            // Estimated "up" in the body frame.
            let vx = 2.0 * (x * z - w * y);
            let vy = 2.0 * (w * x + y * z);
            let vz = w * w - x * x - y * y + z * z;
            gx += GAIN * (ay * vz - az * vy);
            gy += GAIN * (az * vx - ax * vz);
            gz += GAIN * (ax * vy - ay * vx);
        }

        let half = dt_s / 2.0;
        let q = [
            w + half * (-x * gx - y * gy - z * gz),
            x + half * (w * gx + y * gz - z * gy),
            y + half * (w * gy - x * gz + z * gx),
            z + half * (w * gz + x * gy - y * gx),
        ];
        let norm = sqrtf(q.iter().map(|c| c * c).sum());
        self.q = q.map(|c| c / norm);
    }
}

#[cfg(test)]
mod tests {
    use core::f32::consts::{FRAC_PI_2, FRAC_PI_6};

    use super::*;

    const LEVEL: [f32; 3] = [0.0, 0.0, STANDARD_GRAVITY_M_S2];

    fn roll(q: [f32; 4]) -> f32 {
        let [w, x, y, z] = q;
        atan2f(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    }

    #[test]
    fn converges_to_a_tilt() {
        let tilted = [
            0.0,
            STANDARD_GRAVITY_M_S2 * sinf(FRAC_PI_6),
            STANDARD_GRAVITY_M_S2 * cosf(FRAC_PI_6),
        ];
        let mut aligned = Attitude::new();
        aligned.update([0.0; 3], tilted, 0.005);
        assert!((roll(aligned.quaternion()) - FRAC_PI_6).abs() < 1e-5);

        let mut attitude = Attitude::new();
        attitude.update([0.0; 3], LEVEL, 0.005);
        for _ in 0..2_000 {
            attitude.update([0.0; 3], tilted, 0.005);
        }
        assert!((roll(attitude.quaternion()) - FRAC_PI_6).abs() < 1e-3);
    }

    #[test]
    fn integrates_yaw() {
        let mut attitude = Attitude::new();
        attitude.update([0.0; 3], LEVEL, 0.005);
        for _ in 0..200 {
            attitude.update([0.0, 0.0, FRAC_PI_2], LEVEL, 0.005);
        }
        let [w, x, y, z] = attitude.quaternion();
        assert!((2.0 * atan2f(z, w) - FRAC_PI_2).abs() < 1e-3);
        assert!(x.abs() < 1e-6 && y.abs() < 1e-6);
    }
}
