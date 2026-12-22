//! MPU-6050 sample conversion.

/// Gyro LSB per rad/s at the +/-500 deg/s range.
pub const GYRO_LSB_PER_RAD_S: f32 = 3_754.94;
pub const STANDARD_GRAVITY_M_S2: f32 = 9.806_65;
/// Accelerometer LSB per m/s^2 at the +/-2 g range.
pub const ACCEL_LSB_PER_M_S2: f32 = 16_384.0 / STANDARD_GRAVITY_M_S2;
