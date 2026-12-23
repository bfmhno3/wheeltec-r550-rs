//! PS2 controller frames and stick mapping.

use core::f32::consts::FRAC_PI_2;

use crate::kinematics::BodyVelocity;
use crate::manual::ManualSettings;
use crate::motion::{MotionCommand, SpinMode};

const ID_ANALOG: u8 = 0x73;
const ID_DIGITAL: u8 = 0x41;
const READY: u8 = 0x5A;
const BUTTON_START: u16 = 1 << 3;
const BUTTON_L2: u16 = 1 << 8;
const BUTTON_L1: u16 = 1 << 10;
const BUTTON_R1: u16 = 1 << 11;
const DEADBAND: i16 = 20;
/// Speed change per update while L1 or L2 is held.
const SPEED_STEP_MM_S: i32 = 10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadState {
    /// Active low.
    pub buttons: u16,
    pub rx: u8,
    pub ry: u8,
    pub lx: u8,
    pub ly: u8,
}

impl PadState {
    fn pressed(self, button: u16) -> bool {
        self.buttons & button == 0
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reply {
    Pad(PadState),
    /// A controller is present but has to be switched to analog mode.
    NotAnalog,
    Disconnected,
}

/// Decodes the reply to the poll command `01 42 00 ...`.
pub fn decode(frame: &[u8; 9]) -> Reply {
    let [_, id, ready, low, high, rx, ry, lx, ly] = *frame;
    if ready != READY {
        return Reply::Disconnected;
    }
    match id {
        ID_ANALOG => {
            let sticks = [rx, ry, lx, ly];
            if sticks == [0x00; 4] || sticks == [0xFF; 4] {
                Reply::Disconnected
            } else {
                Reply::Pad(PadState {
                    buttons: u16::from_le_bytes([low, high]),
                    rx,
                    ry,
                    lx,
                    ly,
                })
            }
        }
        ID_DIGITAL => Reply::NotAnalog,
        _ => Reply::Disconnected,
    }
}

/// Missing replies in a row after which the pad counts as gone.
pub const LOSS_FRAMES: u8 = 5;

const NEUTRAL: PadState = PadState {
    buttons: 0xFFFF,
    rx: 128,
    ry: 128,
    lx: 128,
    ly: 128,
};

/// The value of each field that two of the three frames agree on or bracket. Motor noise
/// corrupts single frames without breaking their header.
fn median(a: PadState, b: PadState, c: PadState) -> PadState {
    let mid = |a: u8, b: u8, c: u8| a.max(b).min(a.min(b).max(c));
    PadState {
        buttons: (a.buttons & b.buttons) | (a.buttons & c.buttons) | (b.buttons & c.buttons),
        rx: mid(a.rx, b.rx, c.rx),
        ry: mid(a.ry, b.ry, c.ry),
        lx: mid(a.lx, b.lx, c.lx),
        ly: mid(a.ly, b.ly, c.ly),
    }
}

/// Turns pad states into commands. The pad stays locked until START is pressed.
#[derive(Clone, Copy, Debug)]
pub struct Ps2Control {
    unlocked: bool,
    /// The two previous frames.
    history: [PadState; 2],
    missed: u8,
    /// R1 toggles spin mode.
    spin: bool,
    r1_was_pressed: bool,
}

impl Default for Ps2Control {
    fn default() -> Self {
        Self::new()
    }
}

impl Ps2Control {
    pub const fn new() -> Self {
        Self {
            unlocked: false,
            history: [NEUTRAL; 2],
            missed: 0,
            spin: false,
            r1_was_pressed: false,
        }
    }

    /// Call at 50 Hz. [`LOSS_FRAMES`] calls without a pad in a row lock it again.
    /// Spin mode ends when `motion_allowed` is false and does not resume by itself.
    pub fn update(
        &mut self,
        pad: Option<PadState>,
        motion_allowed: bool,
        settings: &mut ManualSettings,
    ) -> Option<MotionCommand> {
        let Some(latest) = pad else {
            self.missed = self.missed.saturating_add(1);
            if self.missed >= LOSS_FRAMES {
                *self = Self::new();
            }
            return None;
        };
        self.missed = 0;
        let [older, newer] = self.history;
        let pad = median(older, newer, latest);
        self.history = [newer, latest];
        self.unlocked |= pad.pressed(BUTTON_START);
        // Tracked while locked too, so R1 held through START does not toggle.
        let r1 = pad.pressed(BUTTON_R1);
        let r1_edge = r1 && !self.r1_was_pressed;
        self.r1_was_pressed = r1;
        if !self.unlocked {
            return None;
        }
        self.spin ^= r1_edge;
        // A blocked robot must not start spinning by itself when it is enabled again.
        self.spin &= motion_allowed;
        if pad.pressed(BUTTON_L1) {
            settings.adjust_speed(SPEED_STEP_MM_S);
        }
        if pad.pressed(BUTTON_L2) {
            settings.adjust_speed(-SPEED_STEP_MM_S);
        }
        let axis = |raw: u8| {
            let value = 128 - i16::from(raw);
            if value.abs() < DEADBAND {
                0.0
            } else {
                f32::from(value) / 128.0
            }
        };
        let speed_mm_s = f32::from(settings.speed_mm_s);
        let velocity = BodyVelocity {
            vx_m_s: axis(pad.ly) * speed_mm_s / 1_000.0,
            vy_m_s: axis(pad.lx) * speed_mm_s / 1_000.0,
            wz_rad_s: axis(pad.rx) * FRAC_PI_2 * speed_mm_s / 500.0,
        };
        let spin = if self.spin {
            SpinMode::On
        } else {
            SpinMode::Align
        };
        Some(MotionCommand { velocity, spin })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const IDLE: PadState = PadState {
        buttons: 0xFFFF,
        rx: 128,
        ry: 128,
        lx: 128,
        ly: 128,
    };

    #[test]
    fn decodes_frames() {
        let analog = [0xFF, 0x73, 0x5A, 0xF7, 0xFF, 1, 2, 3, 4];
        assert_eq!(
            decode(&analog),
            Reply::Pad(PadState {
                buttons: 0xFFF7,
                rx: 1,
                ry: 2,
                lx: 3,
                ly: 4
            })
        );
        let digital = [0xFF, 0x41, 0x5A, 0xFF, 0xFF, 0, 0, 0, 0];
        assert_eq!(decode(&digital), Reply::NotAnalog);
    }

    #[test]
    fn unplugged_bus_never_gives_motion() {
        assert_eq!(decode(&[0x00; 9]), Reply::Disconnected);
        assert_eq!(decode(&[0xFF; 9]), Reply::Disconnected);
        let dead_sticks = [0xFF, 0x73, 0x5A, 0xFF, 0xFF, 0, 0, 0, 0];
        assert_eq!(decode(&dead_sticks), Reply::Disconnected);
    }

    /// Feeds the same frame twice, as a steady input does.
    fn hold(
        control: &mut Ps2Control,
        pad: PadState,
        settings: &mut ManualSettings,
    ) -> Option<MotionCommand> {
        control.update(Some(pad), true, settings);
        control.update(Some(pad), true, settings)
    }

    #[test]
    fn start_unlocks_and_loss_locks() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        let forward = PadState { ly: 0, ..IDLE };
        assert_eq!(hold(&mut control, forward, &mut settings), None);
        let start = PadState {
            buttons: !BUTTON_START,
            ..forward
        };
        let v = hold(&mut control, start, &mut settings).unwrap().velocity;
        assert_eq!((v.vx_m_s, v.vy_m_s, v.wz_rad_s), (0.5, 0.0, 0.0));
        for _ in 1..LOSS_FRAMES {
            assert_eq!(control.update(None, true, &mut settings), None);
        }
        assert!(control.update(Some(forward), true, &mut settings).is_some());
        for _ in 0..LOSS_FRAMES {
            control.update(None, true, &mut settings);
        }
        assert_eq!(hold(&mut control, forward, &mut settings), None);
    }

    #[test]
    fn a_single_corrupted_frame_has_no_effect() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        let start = PadState {
            buttons: !BUTTON_START,
            ..IDLE
        };
        // One frame cannot unlock.
        assert_eq!(control.update(Some(start), true, &mut settings), None);
        assert_eq!(control.update(Some(IDLE), true, &mut settings), None);
        hold(&mut control, start, &mut settings);
        hold(&mut control, IDLE, &mut settings);
        let corrupted = PadState {
            buttons: !BUTTON_L1,
            ly: 0xFF,
            ..IDLE
        };
        for pad in [corrupted, IDLE, IDLE] {
            assert_eq!(
                control.update(Some(pad), true, &mut settings),
                Some(MotionCommand {
                    velocity: BodyVelocity::ZERO,
                    spin: SpinMode::Align,
                })
            );
        }
        assert_eq!(settings, ManualSettings::DEFAULT);
    }

    #[test]
    fn deadband_and_speed_buttons() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        let start = PadState {
            buttons: !(BUTTON_START | BUTTON_L1),
            ly: 140,
            ..IDLE
        };
        let v = hold(&mut control, start, &mut settings);
        assert_eq!(v.map(|c| c.velocity), Some(BodyVelocity::ZERO));
        assert_eq!(settings.speed_mm_s, 510);
        let slower = PadState {
            buttons: !BUTTON_L2,
            ..IDLE
        };
        // L1 is still held by the majority of the first of these frames.
        control.update(Some(slower), true, &mut settings);
        let speed = settings.speed_mm_s;
        control.update(Some(slower), true, &mut settings);
        assert_eq!(settings.speed_mm_s, speed - 10);
    }

    const START: PadState = PadState {
        buttons: !BUTTON_START,
        ..IDLE
    };
    const R1: PadState = PadState {
        buttons: !BUTTON_R1,
        ..IDLE
    };

    fn spin_mode(
        control: &mut Ps2Control,
        pad: PadState,
        settings: &mut ManualSettings,
    ) -> SpinMode {
        hold(control, pad, settings).unwrap().spin
    }

    #[test]
    fn r1_toggles_spin_once_per_press() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        assert_eq!(
            spin_mode(&mut control, START, &mut settings),
            SpinMode::Align
        );
        for _ in 0..20 {
            assert_eq!(spin_mode(&mut control, R1, &mut settings), SpinMode::On);
        }
        assert_eq!(spin_mode(&mut control, IDLE, &mut settings), SpinMode::On);
        assert_eq!(spin_mode(&mut control, R1, &mut settings), SpinMode::Align);
    }

    #[test]
    fn r1_is_ignored_while_locked_and_when_held_through_start() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        assert_eq!(hold(&mut control, R1, &mut settings), None);
        let both = PadState {
            buttons: !(BUTTON_START | BUTTON_R1),
            ..IDLE
        };
        assert_eq!(
            spin_mode(&mut control, both, &mut settings),
            SpinMode::Align
        );
        assert_eq!(spin_mode(&mut control, R1, &mut settings), SpinMode::Align);
    }

    #[test]
    fn blocked_motion_clears_spin_for_good() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        hold(&mut control, START, &mut settings);
        assert_eq!(spin_mode(&mut control, R1, &mut settings), SpinMode::On);
        let blocked = control.update(Some(IDLE), false, &mut settings);
        assert_eq!(blocked.map(|c| c.spin), Some(SpinMode::Align));
        assert_eq!(
            spin_mode(&mut control, IDLE, &mut settings),
            SpinMode::Align
        );
    }

    #[test]
    fn losing_the_pad_clears_spin() {
        let mut settings = ManualSettings::DEFAULT;
        let mut control = Ps2Control::new();
        hold(&mut control, START, &mut settings);
        assert_eq!(spin_mode(&mut control, R1, &mut settings), SpinMode::On);
        for _ in 0..LOSS_FRAMES {
            control.update(None, true, &mut settings);
        }
        assert_eq!(
            spin_mode(&mut control, START, &mut settings),
            SpinMode::Align
        );
    }
}
