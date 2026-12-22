//! MPU-6050 sample conversion and gyroscope calibration.

/// Gyro LSB per rad/s at the +/-500 deg/s range.
pub const GYRO_LSB_PER_RAD_S: f32 = 3_754.94;
pub const STANDARD_GRAVITY_M_S2: f32 = 9.806_65;
/// Accelerometer LSB per m/s^2 at the +/-2 g range.
pub const ACCEL_LSB_PER_M_S2: f32 = 16_384.0 / STANDARD_GRAVITY_M_S2;

const CALIBRATION_SAMPLES: u16 = 400;
const MAX_GYRO_SPAN_LSB: i32 = 100;
const MAX_ACCEL_SPAN_LSB: i32 = 1_640;
/// A larger mean is rotation, not bias.
const MAX_BIAS_LSB: i32 = 1_310;

/// One sample in LSB, in the ROS frame.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RawImu {
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
}

impl RawImu {
    /// Converts the burst read of registers `0x3B..=0x48`, applying the board's mounting.
    pub fn from_registers(registers: &[u8; 14]) -> Self {
        let word = |at: usize| i16::from_be_bytes([registers[at], registers[at + 1]]);
        // The sensor's y axis points forward, its x axis to the right.
        let axes = |at: usize| [word(at + 2), word(at).saturating_neg(), word(at + 4)];
        Self {
            accel: axes(0),
            gyro: axes(8),
        }
    }

    pub fn accel_m_s2(&self) -> [f32; 3] {
        self.accel.map(|a| f32::from(a) / ACCEL_LSB_PER_M_S2)
    }

    pub fn gyro_rad_s(&self) -> [f32; 3] {
        self.gyro.map(|g| f32::from(g) / GYRO_LSB_PER_RAD_S)
    }
}

/// Averages the gyroscope while the robot is still.
#[derive(Clone, Copy, Debug, Default)]
pub struct GyroCalibrator {
    count: u16,
    sum: [i32; 3],
    min: RawImu,
    max: RawImu,
}

impl GyroCalibrator {
    pub const fn new() -> Self {
        const ZERO: RawImu = RawImu {
            accel: [0; 3],
            gyro: [0; 3],
        };
        Self {
            count: 0,
            sum: [0; 3],
            min: ZERO,
            max: ZERO,
        }
    }

    /// Returns the gyro bias in rad/s once a full window without motion was seen.
    pub fn push(&mut self, sample: &RawImu) -> Option<[f32; 3]> {
        if self.count > 0 {
            let mut moved = false;
            for i in 0..3 {
                self.min.gyro[i] = self.min.gyro[i].min(sample.gyro[i]);
                self.max.gyro[i] = self.max.gyro[i].max(sample.gyro[i]);
                self.min.accel[i] = self.min.accel[i].min(sample.accel[i]);
                self.max.accel[i] = self.max.accel[i].max(sample.accel[i]);
                moved |= i32::from(self.max.gyro[i]) - i32::from(self.min.gyro[i])
                    > MAX_GYRO_SPAN_LSB
                    || i32::from(self.max.accel[i]) - i32::from(self.min.accel[i])
                        > MAX_ACCEL_SPAN_LSB;
            }
            if moved {
                *self = Self::new();
            }
        }
        if self.count == 0 {
            self.min = *sample;
            self.max = *sample;
        }
        for (sum, &gyro) in self.sum.iter_mut().zip(&sample.gyro) {
            *sum += i32::from(gyro);
        }
        self.count += 1;
        if self.count < CALIBRATION_SAMPLES {
            return None;
        }
        let sum = self.sum;
        *self = Self::new();
        let samples = i32::from(CALIBRATION_SAMPLES);
        sum.iter()
            .all(|s| s.abs() <= MAX_BIAS_LSB * samples)
            .then(|| sum.map(|s| s as f32 / samples as f32 / GYRO_LSB_PER_RAD_S))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn maps_registers_to_the_ros_frame() {
        let registers = [0, 1, 0, 2, 0, 3, 9, 9, 0x80, 0, 0, 5, 0xff, 0xfa];
        let sample = RawImu::from_registers(&registers);
        assert_eq!(sample.accel, [2, -1, 3]);
        assert_eq!(sample.gyro, [5, i16::MAX, -6]);
    }

    fn still(gyro_z: i16) -> RawImu {
        RawImu {
            accel: [0, 0, 16_384],
            gyro: [0, 0, gyro_z],
        }
    }

    #[test]
    fn calibrates_the_bias() {
        let mut calibrator = GyroCalibrator::new();
        for _ in 0..399 {
            assert_eq!(calibrator.push(&still(40)), None);
        }
        let bias = calibrator.push(&still(40)).unwrap();
        assert!((bias[2] - 40.0 / GYRO_LSB_PER_RAD_S).abs() < 1e-7);
        assert_eq!(bias[..2], [0.0, 0.0]);
    }

    #[test]
    fn restarts_on_motion() {
        let mut calibrator = GyroCalibrator::new();
        for _ in 0..300 {
            calibrator.push(&still(0));
        }
        let mut shaken = still(0);
        shaken.accel[0] = 2_000;
        calibrator.push(&shaken);
        // The window restarts at the disturbance and again when it ends.
        for _ in 0..399 {
            assert_eq!(calibrator.push(&still(0)), None);
        }
        assert!(calibrator.push(&still(0)).is_some());
    }

    #[test]
    fn rejects_steady_rotation() {
        let mut calibrator = GyroCalibrator::new();
        assert!((0..800).all(|_| calibrator.push(&still(2_000)).is_none()));
    }
}
