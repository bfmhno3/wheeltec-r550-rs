//! The serial protocol spoken with the host computer, described in `docs/protocol.md`.
//!
//! Frame: `COBS(payload || crc16_le) || 0x00`, all fields little-endian.

use core::mem::discriminant;

use crate::arbiter::Source;
use crate::battery::BatteryStatus;
use crate::chassis::{MotionState, WheelDrive};
use crate::kinematics::BodyVelocity;
use crate::manual::ManualSettings;
use crate::motion::{MotionCommand, SpinMode};
use crate::odometry::Odometry;
use crate::ps2::PadState;
use crate::speed_loop::SpeedGains;

pub const PROTOCOL_VERSION: u8 = 1;
const TYPE_COMMAND: u8 = 0x01;
const TYPE_STATE: u8 = 0x81;
const TYPE_DIAGNOSTICS: u8 = 0x82;
const COMMAND_LEN: usize = 8;
const STATE_LEN: usize = 92;
const DIAGNOSTICS_LEN: usize = 82;
/// COBS overhead of one byte for payloads shorter than 254 bytes.
const COMMAND_ENCODED_LEN: usize = COMMAND_LEN + 2 + 1;
/// Largest state frame on the wire, including the delimiter.
pub const STATE_WIRE_LEN: usize = STATE_LEN + 2 + 1 + 1;
/// Diagnostics frame on the wire, including the delimiter.
pub const DIAGNOSTICS_WIRE_LEN: usize = DIAGNOSTICS_LEN + 2 + 1 + 1;

// The position of a value in these tables is its code on the wire.
const SOURCES: [Option<Source>; 8] = [
    None,
    Some(Source::Ps2),
    Some(Source::Rc),
    Some(Source::Bluetooth),
    Some(Source::Usart3),
    Some(Source::Usart1),
    Some(Source::Uart5),
    Some(Source::Can),
];
const MOTION_STATES: [MotionState; 6] = [
    MotionState::SwitchOff,
    MotionState::Stalled,
    MotionState::LowBattery,
    MotionState::Calibrating,
    MotionState::Idle,
    MotionState::Driving,
];
/// Only the variant counts; the duty values have their own field.
const WHEEL_DRIVES: [WheelDrive; 3] = [
    WheelDrive::Coast,
    WheelDrive::Brake,
    WheelDrive::Duty([0; 3]),
];
const SPIN_MODES: [SpinMode; 3] = [SpinMode::Off, SpinMode::Align, SpinMode::On];
const BATTERY_STATUSES: [BatteryStatus; 3] = [
    BatteryStatus::Ok,
    BatteryStatus::Warning,
    BatteryStatus::Cutoff,
];

const FLAG_SPINNING: u8 = 1 << 0;
const FLAG_COMMAND: u8 = 1 << 1;
const FLAG_PAD: u8 = 1 << 2;
const FLAG_RC: u8 = 1 << 3;

fn code<T: PartialEq>(table: &[T], value: T) -> u8 {
    table
        .iter()
        .position(|entry| *entry == value)
        .map_or(0, |i| i as u8)
}

fn value<T: Copy>(table: &[T], code: u8) -> Option<T> {
    table.get(usize::from(code)).copied()
}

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

/// Collects the encoded bytes of one frame up to its delimiter.
#[derive(Clone, Copy, Debug)]
struct FrameBuffer<const N: usize> {
    buffer: [u8; N],
    len: usize,
    overflowed: bool,
}

impl<const N: usize> FrameBuffer<N> {
    const fn new() -> Self {
        Self {
            buffer: [0; N],
            len: 0,
            overflowed: false,
        }
    }

    /// Returns the encoded frame when `byte` delimits one that fitted.
    fn push(&mut self, byte: u8) -> Option<&[u8]> {
        if byte != 0 {
            if self.len < N {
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
        Some(&self.buffer[..len])
    }
}

/// Reassembles command frames from a byte stream.
#[derive(Clone, Copy, Debug)]
pub struct CommandDecoder(FrameBuffer<COMMAND_ENCODED_LEN>);

impl Default for CommandDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl CommandDecoder {
    pub const fn new() -> Self {
        Self(FrameBuffer::new())
    }

    /// Returns the velocity when `byte` completes a valid command frame.
    pub fn push(&mut self, byte: u8) -> Option<BodyVelocity> {
        decode_command(self.0.push(byte)?)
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

/// Names of the status bits, from bit 0.
pub const STATUS_NAMES: [&str; 8] = [
    "enable switch",
    "motion allowed",
    "calibrating",
    "low battery",
    "wheel A stalled",
    "wheel B stalled",
    "wheel C stalled",
    "IMU fault",
];

impl StatusFlags {
    pub fn bits(self) -> u16 {
        let flags = [
            self.enable_switch,
            self.state.motion_allowed(),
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
#[derive(Clone, Copy, Debug, Default, PartialEq)]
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

/// Contents of the diagnostics frame: the control loop, the settings and the raw remotes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DiagnosticsReport {
    /// Same number as the state frame sent just before.
    pub sequence: u8,
    /// Time since boot.
    pub time_us: u64,
    pub state: MotionState,
    pub drive: WheelDrive,
    pub spinning: bool,
    /// `None` when no source is alive.
    pub command: Option<MotionCommand>,
    pub battery: BatteryStatus,
    pub settings: ManualSettings,
    /// Wheels A, B and C.
    pub target_m_s: [f32; 3],
    pub measured_m_s: [f32; 3],
    /// The latest PS2 reply, unfiltered.
    pub pad: Option<PadState>,
    /// Channels 1 to 4, `None` without a signal on all of them.
    pub rc_channels_us: Option<[u16; 4]>,
}

/// A payload under construction; `N` includes the CRC.
struct Payload<const N: usize> {
    bytes: [u8; N],
    len: usize,
}

impl<const N: usize> Payload<N> {
    fn new(kind: u8) -> Self {
        let mut payload = Self {
            bytes: [0; N],
            len: 0,
        };
        payload.put(&[PROTOCOL_VERSION, kind]);
        payload
    }

    fn put(&mut self, bytes: &[u8]) {
        self.bytes[self.len..self.len + bytes.len()].copy_from_slice(bytes);
        self.len += bytes.len();
    }

    fn put_f32s(&mut self, values: impl IntoIterator<Item = f32>) {
        for value in values {
            self.put(&value.to_le_bytes());
        }
    }

    /// Appends the CRC, writes the wire form into `out` and returns its length.
    fn finish(mut self, out: &mut [u8]) -> usize {
        let crc = crc16(&self.bytes[..self.len]);
        self.put(&crc.to_le_bytes());
        cobs_encode(&self.bytes, out)
    }
}

/// Writes the wire form of `report` into `out` and returns the used part.
pub fn encode_state<'a>(report: &StateReport, out: &'a mut [u8; STATE_WIRE_LEN]) -> &'a [u8] {
    let mut payload = Payload::<{ STATE_LEN + 2 }>::new(TYPE_STATE);
    payload.put(&[report.sequence, code(&SOURCES, report.source)]);
    payload.put(&report.status.to_le_bytes());
    payload.put(&report.battery_mv.to_le_bytes());
    payload.put(&report.time_us.to_le_bytes());
    for count in report.odometry.counts {
        payload.put(&count.to_le_bytes());
    }
    payload.put_f32s([
        report.odometry.x_m,
        report.odometry.y_m,
        report.odometry.yaw_rad,
        report.velocity.vx_m_s,
        report.velocity.vy_m_s,
        report.velocity.wz_rad_s,
    ]);
    payload.put_f32s(report.gyro_rad_s);
    payload.put_f32s(report.accel_m_s2);
    payload.put_f32s(report.quaternion);
    let len = payload.finish(out);
    &out[..len]
}

/// Writes the wire form of `report` into `out` and returns the used part.
pub fn encode_diagnostics<'a>(
    report: &DiagnosticsReport,
    out: &'a mut [u8; DIAGNOSTICS_WIRE_LEN],
) -> &'a [u8] {
    let drive = discriminant(&report.drive);
    let drive_code = WHEEL_DRIVES
        .iter()
        .position(|entry| discriminant(entry) == drive)
        .map_or(0, |i| i as u8);
    let flags = [
        (report.spinning, FLAG_SPINNING),
        (report.command.is_some(), FLAG_COMMAND),
        (report.pad.is_some(), FLAG_PAD),
        (report.rc_channels_us.is_some(), FLAG_RC),
    ]
    .into_iter()
    .fold(0, |flags, (set, bit)| if set { flags | bit } else { flags });
    let duty = match report.drive {
        WheelDrive::Duty(duty) => duty,
        WheelDrive::Coast | WheelDrive::Brake => [0; 3],
    };
    let command = report.command.unwrap_or_default();

    let mut payload = Payload::<{ DIAGNOSTICS_LEN + 2 }>::new(TYPE_DIAGNOSTICS);
    payload.put(&[
        report.sequence,
        code(&MOTION_STATES, report.state),
        drive_code,
        flags,
        code(&SPIN_MODES, command.spin),
        code(&BATTERY_STATUSES, report.battery),
    ]);
    payload.put(&report.time_us.to_le_bytes());
    for duty in duty {
        payload.put(&duty.to_le_bytes());
    }
    payload.put(&report.settings.speed_mm_s.to_le_bytes());
    payload.put_f32s(report.target_m_s);
    payload.put_f32s(report.measured_m_s);
    payload.put_f32s([
        command.velocity.vx_m_s,
        command.velocity.vy_m_s,
        command.velocity.wz_rad_s,
        report.settings.gains.kp,
        report.settings.gains.ki,
    ]);
    for width_us in report.rc_channels_us.unwrap_or_default() {
        payload.put(&width_us.to_le_bytes());
    }
    let pad = report.pad.map_or([0; 6], |pad| {
        let [low, high] = pad.buttons.to_le_bytes();
        [low, high, pad.rx, pad.ry, pad.lx, pad.ly]
    });
    payload.put(&pad);
    let len = payload.finish(out);
    &out[..len]
}

/// A frame sent by the robot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Report {
    State(StateReport),
    Diagnostics(DiagnosticsReport),
}

/// Reassembles the robot's frames from a byte stream, for the host side.
#[derive(Clone, Copy, Debug)]
pub struct ReportDecoder(FrameBuffer<{ STATE_WIRE_LEN - 1 }>);

impl Default for ReportDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl ReportDecoder {
    pub const fn new() -> Self {
        Self(FrameBuffer::new())
    }

    /// Returns the report when `byte` completes a valid frame.
    pub fn push(&mut self, byte: u8) -> Option<Report> {
        decode_report(self.0.push(byte)?)
    }
}

fn decode_report(encoded: &[u8]) -> Option<Report> {
    let mut decoded = [0; STATE_LEN + 2];
    let len = cobs_decode(encoded, &mut decoded)?;
    let (payload, crc) = decoded[..len].split_last_chunk()?;
    if crc16(payload) != u16::from_le_bytes(*crc) {
        return None;
    }
    let mut fields = Fields(payload);
    if fields.u8()? != PROTOCOL_VERSION {
        return None;
    }
    match (fields.u8()?, payload.len()) {
        (TYPE_STATE, STATE_LEN) => decode_state(fields).map(Report::State),
        (TYPE_DIAGNOSTICS, DIAGNOSTICS_LEN) => decode_diagnostics(fields).map(Report::Diagnostics),
        _ => None,
    }
}

/// The unread part of a payload.
struct Fields<'a>(&'a [u8]);

impl Fields<'_> {
    fn bytes<const N: usize>(&mut self) -> Option<[u8; N]> {
        let (head, tail) = self.0.split_first_chunk()?;
        self.0 = tail;
        Some(*head)
    }

    fn u8(&mut self) -> Option<u8> {
        self.bytes().map(u8::from_le_bytes)
    }

    fn u16(&mut self) -> Option<u16> {
        self.bytes().map(u16::from_le_bytes)
    }

    fn i16(&mut self) -> Option<i16> {
        self.bytes().map(i16::from_le_bytes)
    }

    fn i32(&mut self) -> Option<i32> {
        self.bytes().map(i32::from_le_bytes)
    }

    fn u64(&mut self) -> Option<u64> {
        self.bytes().map(u64::from_le_bytes)
    }

    fn f32(&mut self) -> Option<f32> {
        self.bytes().map(f32::from_le_bytes)
    }

    fn array<T: Copy + Default, const N: usize>(
        &mut self,
        read: fn(&mut Self) -> Option<T>,
    ) -> Option<[T; N]> {
        let mut values = [T::default(); N];
        for value in &mut values {
            *value = read(self)?;
        }
        Some(values)
    }
}

/// Decodes the fields after the type byte.
fn decode_state(mut fields: Fields<'_>) -> Option<StateReport> {
    // Struct fields are evaluated in this order, which is the wire order.
    Some(StateReport {
        sequence: fields.u8()?,
        source: value(&SOURCES, fields.u8()?)?,
        status: fields.u16()?,
        battery_mv: fields.u16()?,
        time_us: fields.u64()?,
        odometry: Odometry {
            counts: fields.array(Fields::i32)?,
            x_m: fields.f32()?,
            y_m: fields.f32()?,
            yaw_rad: fields.f32()?,
        },
        velocity: BodyVelocity {
            vx_m_s: fields.f32()?,
            vy_m_s: fields.f32()?,
            wz_rad_s: fields.f32()?,
        },
        gyro_rad_s: fields.array(Fields::f32)?,
        accel_m_s2: fields.array(Fields::f32)?,
        quaternion: fields.array(Fields::f32)?,
    })
}

/// Decodes the fields after the type byte.
fn decode_diagnostics(mut fields: Fields<'_>) -> Option<DiagnosticsReport> {
    let sequence = fields.u8()?;
    let state = value(&MOTION_STATES, fields.u8()?)?;
    let mut drive = value(&WHEEL_DRIVES, fields.u8()?)?;
    let flags = fields.u8()?;
    let spin = value(&SPIN_MODES, fields.u8()?)?;
    let battery = value(&BATTERY_STATUSES, fields.u8()?)?;
    let time_us = fields.u64()?;
    let duty = fields.array(Fields::i16)?;
    if let WheelDrive::Duty(counts) = &mut drive {
        *counts = duty;
    }
    let speed_mm_s = fields.u16()?;
    let target_m_s = fields.array(Fields::f32)?;
    let measured_m_s = fields.array(Fields::f32)?;
    let velocity = BodyVelocity {
        vx_m_s: fields.f32()?,
        vy_m_s: fields.f32()?,
        wz_rad_s: fields.f32()?,
    };
    let gains = SpeedGains {
        kp: fields.f32()?,
        ki: fields.f32()?,
    };
    let rc_channels_us = fields.array(Fields::u16)?;
    let pad = PadState {
        buttons: fields.u16()?,
        rx: fields.u8()?,
        ry: fields.u8()?,
        lx: fields.u8()?,
        ly: fields.u8()?,
    };
    Some(DiagnosticsReport {
        sequence,
        time_us,
        state,
        drive,
        spinning: flags & FLAG_SPINNING != 0,
        command: (flags & FLAG_COMMAND != 0).then_some(MotionCommand { velocity, spin }),
        battery,
        settings: ManualSettings { speed_mm_s, gains },
        target_m_s,
        measured_m_s,
        pad: (flags & FLAG_PAD != 0).then_some(pad),
        rc_channels_us: (flags & FLAG_RC != 0).then_some(rc_channels_us),
    })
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

    fn state_vector() -> StateReport {
        StateReport {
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
        }
    }

    #[test]
    fn encodes_the_state_vector() {
        let report = state_vector();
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

    fn diagnostics_vector() -> DiagnosticsReport {
        DiagnosticsReport {
            sequence: 7,
            time_us: 1_000_000,
            state: MotionState::Driving,
            drive: WheelDrive::Duty([8_400, -4_200, 100]),
            spinning: true,
            command: Some(MotionCommand {
                velocity: EXPECTED,
                spin: SpinMode::On,
            }),
            battery: BatteryStatus::Warning,
            settings: ManualSettings {
                speed_mm_s: 500,
                gains: SpeedGains {
                    kp: 4_000.0,
                    ki: 1_000.0,
                },
            },
            target_m_s: [0.5, -0.25, 0.125],
            measured_m_s: [0.5, -0.5, 0.25],
            pad: Some(PadState {
                buttons: 0xFFF7,
                rx: 128,
                ry: 127,
                lx: 0,
                ly: 255,
            }),
            rc_channels_us: Some([1_500, 1_000, 2_000, 1_501]),
        }
    }

    fn receive(decoder: &mut ReportDecoder, bytes: &[u8]) -> Option<Report> {
        bytes.iter().filter_map(|&b| decoder.push(b)).last()
    }

    #[test]
    fn encodes_the_diagnostics_vector() {
        let mut out = [0; DIAGNOSTICS_WIRE_LEN];
        let wire = encode_diagnostics(&diagnostics_vector(), &mut out);
        assert_eq!(wire.len(), 86);
        assert_eq!(
            wire[..12],
            [
                0x0c, 0x01, 0x82, 0x07, 0x05, 0x02, 0x0f, 0x02, 0x01, 0x40, 0x42, 0x0f
            ]
        );
        assert_eq!(wire[78..], [0xff, 0x80, 0x7f, 0x04, 0xff, 0x03, 0x80, 0x00]);
        let mut decoded = [0; DIAGNOSTICS_LEN + 2];
        assert_eq!(cobs_decode(&wire[..85], &mut decoded), Some(84));
        assert_eq!(crc16(&decoded[..82]), 0x8003);
    }

    #[test]
    fn decodes_what_it_encodes() {
        let mut decoder = ReportDecoder::new();
        let empty = DiagnosticsReport::default();
        for report in [diagnostics_vector(), empty] {
            let mut out = [0; DIAGNOSTICS_WIRE_LEN];
            let wire = encode_diagnostics(&report, &mut out);
            assert_eq!(
                receive(&mut decoder, wire),
                Some(Report::Diagnostics(report))
            );
        }
        let mut out = [0; STATE_WIRE_LEN];
        let wire = encode_state(&state_vector(), &mut out);
        assert_eq!(
            receive(&mut decoder, wire),
            Some(Report::State(state_vector()))
        );
    }

    #[test]
    fn report_decoder_recovers_after_bad_input() {
        let mut out = [0; DIAGNOSTICS_WIRE_LEN];
        let wire = encode_diagnostics(&diagnostics_vector(), &mut out);
        let expected = Some(Report::Diagnostics(diagnostics_vector()));
        let mut decoder = ReportDecoder::new();
        assert_eq!(receive(&mut decoder, &[0x55, 0x12, 0x00]), None);
        assert_eq!(receive(&mut decoder, wire), expected);
        assert_eq!(receive(&mut decoder, &[0x33; 200]), None);
        assert_eq!(receive(&mut decoder, wire), None);
        assert_eq!(receive(&mut decoder, wire), expected);
    }

    #[test]
    fn rejects_an_unknown_motion_state() {
        let mut out = [0; DIAGNOSTICS_WIRE_LEN];
        let wire = encode_diagnostics(&diagnostics_vector(), &mut out);
        let mut payload = [0; DIAGNOSTICS_LEN + 2];
        cobs_decode(&wire[..wire.len() - 1], &mut payload).unwrap();
        payload[3] = 6;
        let crc = crc16(&payload[..DIAGNOSTICS_LEN]);
        payload[DIAGNOSTICS_LEN..].copy_from_slice(&crc.to_le_bytes());
        let mut forged = [0; DIAGNOSTICS_WIRE_LEN];
        let len = cobs_encode(&payload, &mut forged);
        assert_eq!(receive(&mut ReportDecoder::new(), &forged[..len]), None);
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
