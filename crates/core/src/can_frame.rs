//! The vendor's CAN frames, big-endian and in the ROS frame.

use libm::roundf;

use crate::imu::{ACCEL_LSB_PER_M_S2, GYRO_LSB_PER_RAD_S};
use crate::kinematics::BodyVelocity;

const HEADER: u8 = 0x7B;
const TRAILER: u8 = 0x7D;

/// Parses `vx, vy` in mm/s and `wz` in mrad/s.
pub fn decode_command(data: &[u8]) -> Option<BodyVelocity> {
    let &[x0, x1, y0, y1, w0, w1, ..] = data else {
        return None;
    };
    let milli = |bytes| f32::from(i16::from_be_bytes(bytes)) / 1_000.0;
    Some(BodyVelocity {
        vx_m_s: milli([x0, x1]),
        vy_m_s: milli([y0, y1]),
        wz_rad_s: milli([w0, w1]),
    })
}

/// Contents of the three state frames.
#[derive(Clone, Copy, Debug, Default)]
pub struct CanState {
    pub motion_allowed: bool,
    pub velocity: BodyVelocity,
    pub accel_m_s2: [f32; 3],
    pub gyro_rad_s: [f32; 3],
    pub battery_mv: u16,
}

/// Builds the 24-byte state record split over three frames.
pub fn encode_state(state: &CanState) -> [[u8; 8]; 3] {
    let v = state.velocity;
    let values = [v.vx_m_s, v.vy_m_s, v.wz_rad_s]
        .map(|x| x * 1_000.0)
        .into_iter()
        .chain(state.accel_m_s2.map(|a| a * ACCEL_LSB_PER_M_S2))
        .chain(state.gyro_rad_s.map(|g| g * GYRO_LSB_PER_RAD_S));

    let mut record = [0; 24];
    record[0] = HEADER;
    record[1] = u8::from(!state.motion_allowed);
    for (slot, value) in record[2..20].as_chunks_mut::<2>().0.iter_mut().zip(values) {
        // The cast saturates.
        *slot = (roundf(value) as i16).to_be_bytes();
    }
    record[20..22].copy_from_slice(&state.battery_mv.to_be_bytes());
    record[22] = record[..22].iter().fold(0, |xor, byte| xor ^ byte);
    record[23] = TRAILER;

    let mut frames = [[0; 8]; 3];
    frames.as_flattened_mut().copy_from_slice(&record);
    frames
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn decodes_commands() {
        assert_eq!(
            decode_command(&[0x00, 0xc8, 0xff, 0x9c, 0x01, 0xf4]),
            Some(BodyVelocity {
                vx_m_s: 0.2,
                vy_m_s: -0.1,
                wz_rad_s: 0.5
            })
        );
        assert_eq!(decode_command(&[0; 5]), None);
    }

    #[test]
    fn encodes_the_state_vector() {
        let frames = encode_state(&CanState {
            motion_allowed: true,
            velocity: BodyVelocity {
                vx_m_s: 0.2,
                vy_m_s: -0.1,
                wz_rad_s: 0.5,
            },
            accel_m_s2: [0.0, 0.0, 9.806_65],
            gyro_rad_s: [0.0, 0.0, 0.5],
            battery_mv: 12_000,
        });
        assert_eq!(
            frames,
            [
                [0x7b, 0x00, 0x00, 0xc8, 0xff, 0x9c, 0x01, 0xf4],
                [0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x00, 0x00],
                [0x00, 0x00, 0x07, 0x55, 0x2e, 0xe0, 0xf9, 0x7d],
            ]
        );
    }

    #[test]
    fn saturates() {
        let frames = encode_state(&CanState {
            velocity: BodyVelocity {
                vx_m_s: 100.0,
                vy_m_s: -100.0,
                wz_rad_s: 0.0,
            },
            ..CanState::default()
        });
        assert_eq!(frames[0][2..6], [0x7f, 0xff, 0x80, 0x00]);
    }
}
