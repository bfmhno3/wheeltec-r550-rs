//! The serial protocol spoken with the host computer, described in `docs/protocol.md`.
//!
//! Frame: `COBS(payload || crc16_le) || 0x00`, all fields little-endian.

use crate::arbiter::Source;
use crate::chassis::MotionState;
use crate::kinematics::BodyVelocity;
use crate::odometry::Odometry;

pub const PROTOCOL_VERSION: u8 = 1;
const TYPE_COMMAND: u8 = 0x01;
const TYPE_STATE: u8 = 0x81;
const COMMAND_LEN: usize = 8;
const STATE_LEN: usize = 92;
/// COBS overhead of one byte for payloads shorter than 254 bytes.
const COMMAND_ENCODED_LEN: usize = COMMAND_LEN + 2 + 1;
/// Largest state frame on the wire, including the delimiter.
pub const STATE_WIRE_LEN: usize = STATE_LEN + 2 + 1 + 1;

/// CRC-16/CCITT-FALSE.
fn crc16(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |crc, &byte| {
        (0..8).fold(crc ^ (u16::from(byte) << 8), |crc, _| {
            if crc & 0x8000 == 0 {
                crc << 1
            } else {
                (crc << 1) ^ 0x1021
            }
        })
    })
}

/// Reassembles command frames from a byte stream.
#[derive(Clone, Copy, Debug, Default)]
pub struct CommandDecoder {
    buffer: [u8; COMMAND_ENCODED_LEN],
    len: usize,
    overflowed: bool,
}

impl CommandDecoder {
    pub const fn new() -> Self {
        Self {
            buffer: [0; COMMAND_ENCODED_LEN],
            len: 0,
            overflowed: false,
        }
    }

    /// Returns the velocity when `byte` completes a valid command frame.
    pub fn push(&mut self, byte: u8) -> Option<BodyVelocity> {
        if byte != 0 {
            if self.len < self.buffer.len() {
                self.buffer[self.len] = byte;
                self.len += 1;
            } else {
                self.overflowed = true;
            }
            return None;
        }
        let len = core::mem::take(&mut self.len);
        if core::mem::take(&mut self.overflowed) {
            return None;
        }
        decode_command(&self.buffer[..len])
    }
}

fn decode_command(encoded: &[u8]) -> Option<BodyVelocity> {
    let mut decoded = [0; COMMAND_LEN + 2];
    if cobs_decode(encoded, &mut decoded)? != decoded.len() {
        return None;
    }
    let [version, kind, x0, x1, y0, y1, w0, w1, crc0, crc1] = decoded;
    if version != PROTOCOL_VERSION
        || kind != TYPE_COMMAND
        || crc16(&decoded[..COMMAND_LEN]) != u16::from_le_bytes([crc0, crc1])
    {
        return None;
    }
    let milli = |bytes| f32::from(i16::from_le_bytes(bytes)) / 1_000.0;
    Some(BodyVelocity {
        vx_m_s: milli([x0, x1]),
        vy_m_s: milli([y0, y1]),
        wz_rad_s: milli([w0, w1]),
    })
}

/// Decodes into `out` and returns the length, or `None` if malformed or too long.
fn cobs_decode(encoded: &[u8], out: &mut [u8]) -> Option<usize> {
    let mut rest = encoded;
    let mut len = 0;
    while let Some((&code, tail)) = rest.split_first() {
        let run = usize::from(code).checked_sub(1)?;
        let (data, tail) = tail.split_at_checked(run)?;
        out.get_mut(len..len + run)?.copy_from_slice(data);
        len += run;
        rest = tail;
        if code != 0xFF && !rest.is_empty() {
            *out.get_mut(len)? = 0;
            len += 1;
        }
    }
    Some(len)
}

/// Encodes a payload shorter than 254 bytes and appends the delimiter.
fn cobs_encode(data: &[u8], out: &mut [u8]) -> usize {
    let mut code_at = 0;
    let mut len = 1;
    for &byte in data {
        if byte == 0 {
            out[code_at] = (len - code_at) as u8;
            code_at = len;
        } else {
            out[len] = byte;
        }
        len += 1;
    }
    out[code_at] = (len - code_at) as u8;
    out[len] = 0;
    len + 1
}

/// The conditions reported in the status word.
#[derive(Clone, Copy, Debug, Default)]
pub struct StatusFlags {
    pub enable_switch: bool,
    pub state: MotionState,
    pub calibrating: bool,
    pub low_battery: bool,
    /// Wheels A, B and C.
    pub stalled: [bool; 3],
    pub imu_fault: bool,
}

impl StatusFlags {
    pub fn bits(self) -> u16 {
        let flags = [
            self.enable_switch,
            matches!(self.state, MotionState::Idle | MotionState::Driving),
            self.calibrating,
            self.low_battery,
            self.stalled[0],
            self.stalled[1],
            self.stalled[2],
            self.imu_fault,
        ];
        flags
            .iter()
            .enumerate()
            .fold(0, |bits, (i, &set)| bits | (u16::from(set) << i))
    }
}

/// Contents of the periodic state frame.
#[derive(Clone, Copy, Debug, Default)]
pub struct StateReport {
    pub sequence: u8,
    pub source: Option<Source>,
    pub status: u16,
    pub battery_mv: u16,
    /// Time since boot.
    pub time_us: u64,
    pub odometry: Odometry,
    pub velocity: BodyVelocity,
    pub gyro_rad_s: [f32; 3],
    pub accel_m_s2: [f32; 3],
    /// Body to world, w first.
    pub quaternion: [f32; 4],
}

/// Writes the wire form of `report` into `out` and returns the used part.
pub fn encode_state<'a>(report: &StateReport, out: &'a mut [u8; STATE_WIRE_LEN]) -> &'a [u8] {
    let mut payload = [0; STATE_LEN + 2];
    let mut len = 0;
    let mut put = |bytes: &[u8]| {
        payload[len..len + bytes.len()].copy_from_slice(bytes);
        len += bytes.len();
    };
    put(&[
        PROTOCOL_VERSION,
        TYPE_STATE,
        report.sequence,
        report.source.map_or(0, |source| source as u8),
    ]);
    put(&report.status.to_le_bytes());
    put(&report.battery_mv.to_le_bytes());
    put(&report.time_us.to_le_bytes());
    for count in report.odometry.counts {
        put(&count.to_le_bytes());
    }
    let floats = [
        report.odometry.x_m,
        report.odometry.y_m,
        report.odometry.yaw_rad,
        report.velocity.vx_m_s,
        report.velocity.vy_m_s,
        report.velocity.wz_rad_s,
    ];
    for value in floats
        .into_iter()
        .chain(report.gyro_rad_s)
        .chain(report.accel_m_s2)
        .chain(report.quaternion)
    {
        put(&value.to_le_bytes());
    }
    let crc = crc16(&payload[..STATE_LEN]);
    payload[STATE_LEN..].copy_from_slice(&crc.to_le_bytes());
    let len = cobs_encode(&payload, out);
    &out[..len]
}

#[cfg(test)]
mod tests {
    use super::*;

    const COMMAND: [u8; 12] = [
        0x04, 0x01, 0x01, 0xc8, 0x07, 0x9c, 0xff, 0xf4, 0x01, 0x14, 0xf4, 0x00,
    ];
    const EXPECTED: BodyVelocity = BodyVelocity {
        vx_m_s: 0.2,
        vy_m_s: -0.1,
        wz_rad_s: 0.5,
    };

    fn feed(decoder: &mut CommandDecoder, bytes: &[u8]) -> Option<BodyVelocity> {
        bytes.iter().filter_map(|&b| decoder.push(b)).last()
    }

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16(b"123456789"), 0x29B1);
    }

    #[test]
    fn decodes_command_vectors() {
        let mut decoder = CommandDecoder::new();
        assert_eq!(feed(&mut decoder, &COMMAND), Some(EXPECTED));
        let zero = [
            0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x03, 0x8c, 0xce, 0x00,
        ];
        assert_eq!(feed(&mut decoder, &zero), Some(BodyVelocity::ZERO));
    }

    #[test]
    fn rejects_every_single_bit_error() {
        for i in 0..COMMAND.len() - 1 {
            for bit in 0..8 {
                let mut frame = COMMAND;
                frame[i] ^= 1 << bit;
                let mut decoder = CommandDecoder::new();
                assert_eq!(feed(&mut decoder, &frame), None, "byte {i} bit {bit}");
                assert_eq!(feed(&mut decoder, &[0]), None);
            }
        }
    }

    #[test]
    fn recovers_after_garbage_and_overlong_input() {
        let mut decoder = CommandDecoder::new();
        assert_eq!(feed(&mut decoder, &[0x55, 0x12, 0x00]), None);
        assert_eq!(feed(&mut decoder, &COMMAND), Some(EXPECTED));
        assert_eq!(feed(&mut decoder, &[0x33; 100]), None);
        assert_eq!(feed(&mut decoder, &COMMAND), None);
        assert_eq!(feed(&mut decoder, &COMMAND), Some(EXPECTED));
    }

    #[test]
    fn encodes_the_state_vector() {
        let report = StateReport {
            sequence: 7,
            source: Some(Source::Usart3),
            status: 0x0003,
            battery_mv: 12_000,
            time_us: 1_000_000,
            odometry: Odometry {
                counts: [1_000, -2_000, 3_000],
                x_m: 0.5,
                y_m: -0.25,
                yaw_rad: 1.5,
            },
            velocity: BodyVelocity {
                vx_m_s: 0.2,
                vy_m_s: -0.1,
                wz_rad_s: 0.5,
            },
            gyro_rad_s: [0.0, 0.0, 0.5],
            accel_m_s2: [0.0, 0.0, 9.806_65],
            quaternion: [1.0, 0.0, 0.0, 0.0],
        };
        let mut out = [0; STATE_WIRE_LEN];
        let wire = encode_state(&report, &mut out);
        assert_eq!(wire.len(), 96);
        assert_eq!(
            wire[..12],
            [
                0x06, 0x01, 0x81, 0x07, 0x04, 0x03, 0x06, 0xe0, 0x2e, 0x40, 0x42, 0x0f
            ]
        );
        assert_eq!(wire[92..], [0x03, 0x5f, 0x78, 0x00]);
        let mut decoded = [0; STATE_LEN + 2];
        assert_eq!(cobs_decode(&wire[..95], &mut decoded), Some(94));
        assert_eq!(crc16(&decoded[..92]), 0x785F);
    }

    #[test]
    fn status_bits() {
        let flags = StatusFlags {
            enable_switch: true,
            state: MotionState::Driving,
            stalled: [false, false, true],
            imu_fault: true,
            ..StatusFlags::default()
        };
        assert_eq!(flags.bits(), 0b1100_0011);
    }
}
