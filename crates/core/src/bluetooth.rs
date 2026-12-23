//! The protocol of the vendor's phone app, spoken over a Bluetooth serial module at 9600 baud.

use core::f32::consts::FRAC_PI_2;

use crate::imu::GYRO_LSB_PER_RAD_S;
use crate::kinematics::BodyVelocity;
use crate::manual::{MAX_SPEED_MM_S, ManualSettings};
use crate::speed_loop::SpeedGains;
use crate::text::Line;

const PAGE_STEERING: u8 = 0x4B;
const PAGE_DIRECTION: [u8; 2] = [0x49, 0x4A];
const FASTER: u8 = 0x58;
const SLOWER: u8 = 0x59;
const SPEED_STEP_MM_S: i32 = 100;
const MAX_GAIN: u32 = 5_000;
/// Longest parameter block, from `{` up to but excluding `}`.
const BLOCK_CAPACITY: usize = 16;

/// Text sent to the app.
pub type Message = Line<40>;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    Motion(BodyVelocity),
    /// The app asks for the current parameters.
    SendParameters,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
enum Block {
    #[default]
    Outside,
    Collecting(usize),
    Overflowed,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct BluetoothParser {
    steering_page: bool,
    previous: u8,
    block: Block,
    buffer: [u8; BLOCK_CAPACITY],
}

impl BluetoothParser {
    pub const fn new() -> Self {
        Self {
            steering_page: false,
            previous: 0,
            block: Block::Outside,
            buffer: [0; BLOCK_CAPACITY],
        }
    }

    pub fn push(&mut self, byte: u8, settings: &mut ManualSettings) -> Option<Event> {
        let previous = core::mem::replace(&mut self.previous, byte);
        if byte == b'{' {
            self.buffer[0] = byte;
            self.block = Block::Collecting(1);
            return None;
        }
        match self.block {
            Block::Collecting(len) if byte == b'}' => {
                self.block = Block::Outside;
                return apply_block(&self.buffer[..len], settings);
            }
            Block::Collecting(len) => {
                self.block = if len < BLOCK_CAPACITY {
                    self.buffer[len] = byte;
                    Block::Collecting(len + 1)
                } else {
                    Block::Overflowed
                };
                return None;
            }
            Block::Overflowed => {
                if byte == b'}' {
                    self.block = Block::Outside;
                }
                return None;
            }
            Block::Outside => {}
        }

        match byte {
            PAGE_STEERING => self.steering_page = true,
            _ if PAGE_DIRECTION.contains(&byte) => self.steering_page = false,
            FASTER => {
                settings.adjust_speed(SPEED_STEP_MM_S);
                return None;
            }
            SLOWER => {
                settings.adjust_speed(-SPEED_STEP_MM_S);
                return None;
            }
            _ => {}
        }
        let velocity = if self.steering_page {
            steering(byte, settings.speed_mm_s)
        } else {
            direction(byte, settings.speed_mm_s)
        };
        match velocity {
            None => Some(Event::Motion(BodyVelocity::ZERO)),
            // The app repeats bytes while a key is held. A single byte may be module text.
            Some(velocity) => (byte == previous).then_some(Event::Motion(velocity)),
        }
    }
}

/// Direction page: eight directions, clockwise from forward. `None` is stop.
fn direction(byte: u8, speed_mm_s: u16) -> Option<BodyVelocity> {
    let index = match byte {
        0x41..=0x48 => byte - 0x41,
        0x01..=0x08 => byte - 0x01,
        _ => return None,
    };
    let (x, y) = [
        (1.0, 0.0),
        (1.0, -1.0),
        (0.0, -1.0),
        (-1.0, -1.0),
        (-1.0, 0.0),
        (-1.0, 1.0),
        (0.0, 1.0),
        (1.0, 1.0),
    ][usize::from(index)];
    let speed_m_s = f32::from(speed_mm_s) / 1_000.0;
    Some(BodyVelocity {
        vx_m_s: x * speed_m_s,
        vy_m_s: y * speed_m_s,
        wz_rad_s: 0.0,
    })
}

/// Steering page: drive forward or backward, or turn in place. `None` is stop.
fn steering(byte: u8, speed_mm_s: u16) -> Option<BodyVelocity> {
    let speed_m_s = f32::from(speed_mm_s) / 1_000.0;
    let turn_rad_s = FRAC_PI_2 * f32::from(speed_mm_s) / 500.0;
    let (vx_m_s, wz_rad_s) = match byte {
        0x41 => (speed_m_s, 0.0),
        0x45 => (-speed_m_s, 0.0),
        0x43 => (0.0, -turn_rad_s),
        0x47 => (0.0, turn_rad_s),
        _ => return None,
    };
    Some(BodyVelocity {
        vx_m_s,
        vy_m_s: 0.0,
        wz_rad_s,
    })
}

/// Handles `{<id>:<value>` and the parameter request `{?:P`.
fn apply_block(block: &[u8], settings: &mut ManualSettings) -> Option<Event> {
    if block.get(3) == Some(&b'P') {
        return Some(Event::SendParameters);
    }
    let value = parse(block.get(3..)?)?;
    let gain = value.min(MAX_GAIN) as f32;
    match block[1] {
        b'0' => settings.speed_mm_s = value.min(u32::from(MAX_SPEED_MM_S)) as u16,
        b'1' => settings.gains.kp = gain,
        b'2' => settings.gains.ki = gain,
        _ => {}
    }
    None
}

fn parse(digits: &[u8]) -> Option<u32> {
    if digits.is_empty() {
        return None;
    }
    digits.iter().try_fold(0_u32, |value, &digit| {
        digit.is_ascii_digit().then(|| {
            value
                .saturating_mul(10)
                .saturating_add(u32::from(digit - b'0'))
        })
    })
}

/// `{C<speed>:<kp>:<ki>}$`
pub fn parameters_message(speed_mm_s: u16, gains: SpeedGains) -> Message {
    let mut line = Message::new();
    line.push_str("{C")
        .push_int(i32::from(speed_mm_s))
        .push_str(":")
        .push_int(gains.kp as i32)
        .push_str(":")
        .push_int(gains.ki as i32)
        .push_str("}$");
    line
}

/// `{A<A cm/s>:<B cm/s>:<battery %>:<gyro z>}$`, shown on the app's dashboard.
pub fn dashboard_message(
    wheel_a_m_s: f32,
    wheel_b_m_s: f32,
    battery_mv: u16,
    gyro_z_rad_s: f32,
) -> Message {
    let percent = ((i32::from(battery_mv) - 10_000) / 27).clamp(0, 100);
    let mut line = Message::new();
    line.push_str("{A")
        .push_int((wheel_a_m_s.abs() * 100.0) as i32)
        .push_str(":")
        .push_int((wheel_b_m_s.abs() * 100.0) as i32)
        .push_str(":")
        .push_int(percent)
        .push_str(":")
        .push_int((gyro_z_rad_s * GYRO_LSB_PER_RAD_S) as i32)
        .push_str("}$");
    line
}

/// `{B<gx>:<gy>:<gz>}$` in raw gyro LSB, plotted by the app.
pub fn waveform_message(gyro_rad_s: [f32; 3]) -> Message {
    let [x, y, z] = gyro_rad_s.map(|g| (g * GYRO_LSB_PER_RAD_S) as i32);
    let mut line = Message::new();
    line.push_str("{B")
        .push_int(x)
        .push_str(":")
        .push_int(y)
        .push_str(":")
        .push_int(z)
        .push_str("}$");
    line
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed(parser: &mut BluetoothParser, settings: &mut ManualSettings, bytes: &[u8]) -> [f32; 3] {
        let mut last = BodyVelocity::ZERO;
        for &byte in bytes {
            if let Some(Event::Motion(v)) = parser.push(byte, settings) {
                last = v;
            }
        }
        [last.vx_m_s, last.vy_m_s, last.wz_rad_s]
    }

    fn moves(bytes: &[u8]) -> bool {
        let mut parser = BluetoothParser::new();
        let mut settings = ManualSettings::DEFAULT;
        bytes.iter().any(|&byte| {
            matches!(
                parser.push(byte, &mut settings),
                Some(Event::Motion(v)) if v != BodyVelocity::ZERO
            )
        })
    }

    #[test]
    fn direction_page() {
        let expected = [
            [0.5, 0.0, 0.0],
            [0.5, -0.5, 0.0],
            [0.0, -0.5, 0.0],
            [-0.5, -0.5, 0.0],
            [-0.5, 0.0, 0.0],
            [-0.5, 0.5, 0.0],
            [0.0, 0.5, 0.0],
            [0.5, 0.5, 0.0],
        ];
        let mut parser = BluetoothParser::new();
        let mut settings = ManualSettings::DEFAULT;
        for (i, velocity) in expected.into_iter().enumerate() {
            for byte in [0x41 + i as u8, 0x01 + i as u8] {
                assert_eq!(feed(&mut parser, &mut settings, &[byte, byte]), velocity);
            }
        }
        assert_eq!(
            parser.push(0x5A, &mut settings),
            Some(Event::Motion(BodyVelocity::ZERO))
        );
    }

    #[test]
    fn steering_page() {
        let mut parser = BluetoothParser::new();
        let mut settings = ManualSettings::DEFAULT;
        parser.push(PAGE_STEERING, &mut settings);
        let cases = [
            (0x41, [0.5, 0.0, 0.0]),
            (0x45, [-0.5, 0.0, 0.0]),
            (0x43, [0.0, 0.0, -FRAC_PI_2]),
            (0x47, [0.0, 0.0, FRAC_PI_2]),
            (0x42, [0.0, 0.0, 0.0]),
        ];
        for (byte, velocity) in cases {
            assert_eq!(feed(&mut parser, &mut settings, &[byte, byte]), velocity);
        }
        parser.push(0x49, &mut settings);
        assert_eq!(
            feed(&mut parser, &mut settings, &[0x43, 0x43]),
            [0.0, -0.5, 0.0]
        );
    }

    #[test]
    fn module_text_does_not_move_the_robot() {
        assert!(!moves(b"CONNECTED\r\n"));
        assert!(!moves(b"DISCONNECTED\r\n"));
        assert!(!moves(b"A"));
        assert!(moves(b"AA"));
    }

    #[test]
    fn speed_keys_produce_no_motion_event() {
        let mut parser = BluetoothParser::new();
        let mut settings = ManualSettings::DEFAULT;
        assert_eq!(parser.push(FASTER, &mut settings), None);
        assert_eq!(settings.speed_mm_s, 600);
        assert_eq!(parser.push(SLOWER, &mut settings), None);
        assert_eq!(settings.speed_mm_s, 500);
    }

    #[test]
    fn parameter_blocks() {
        let mut parser = BluetoothParser::new();
        let mut settings = ManualSettings::DEFAULT;
        let send = |parser: &mut BluetoothParser, settings: &mut ManualSettings, s: &[u8]| {
            s.iter()
                .filter_map(|&byte| parser.push(byte, settings))
                .last()
        };
        assert_eq!(send(&mut parser, &mut settings, b"{0:9999}"), None);
        send(&mut parser, &mut settings, b"{1:250}");
        send(&mut parser, &mut settings, b"{2:99999999999}");
        assert_eq!(settings.speed_mm_s, 1_000);
        assert_eq!((settings.gains.kp, settings.gains.ki), (250.0, 5_000.0));
        assert_eq!(
            send(&mut parser, &mut settings, b"{Q:P}"),
            Some(Event::SendParameters)
        );
        let before = settings;
        for bad in [&b"{0:}"[..], b"{0:1x}", b"{}", b"{0}", b"{9:1}"] {
            assert_eq!(send(&mut parser, &mut settings, bad), None);
        }
        assert_eq!(settings, before);
    }

    #[test]
    fn motion_bytes_inside_blocks_are_ignored() {
        assert!(!moves(b"{AA}"));
        assert!(!moves(b"{0123456789012345678AA"));
        assert!(moves(b"{0123456789012345678AA}AA"));
    }

    #[test]
    fn messages() {
        assert_eq!(
            parameters_message(500, SpeedGains::DEFAULT).as_str(),
            "{C500:4000:1000}$"
        );
        assert_eq!(
            dashboard_message(-0.25, 0.5, 12_700, 0.0).as_str(),
            "{A25:50:100:0}$"
        );
        assert_eq!(
            waveform_message([1.0, -1.0, 0.0]).as_str(),
            "{B3754:-3754:0}$"
        );
    }
}
