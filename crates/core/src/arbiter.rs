//! Chooses which command source drives the robot.

use crate::motion::MotionCommand;

/// Command sources. A lower number wins.
#[repr(u8)]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    Ps2 = 1,
    Rc = 2,
    Bluetooth = 3,
    Usart3 = 4,
    Usart1 = 5,
    Uart5 = 6,
    Can = 7,
}

impl Source {
    /// How long a command from this source stays valid.
    pub const fn timeout_us(self) -> u64 {
        match self {
            Self::Ps2 | Self::Rc => 200_000,
            Self::Bluetooth | Self::Usart3 | Self::Usart1 | Self::Uart5 | Self::Can => 500_000,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Slot {
    source: Source,
    command: MotionCommand,
    at_us: u64,
}

/// Holds the latest command of every source.
#[derive(Clone, Copy, Debug, Default)]
pub struct Arbiter {
    slots: [Option<Slot>; 7],
}

impl Arbiter {
    pub const fn new() -> Self {
        Self { slots: [None; 7] }
    }

    pub fn submit(&mut self, source: Source, command: MotionCommand, now_us: u64) {
        self.slots[source as usize - 1] = Some(Slot {
            source,
            command,
            at_us: now_us,
        });
    }

    pub fn release(&mut self, source: Source) {
        self.slots[source as usize - 1] = None;
    }

    /// The command of the highest priority source that has not timed out.
    pub fn select(&self, now_us: u64) -> Option<(Source, MotionCommand)> {
        self.slots
            .iter()
            .flatten()
            .find(|slot| now_us.saturating_sub(slot.at_us) < slot.source.timeout_us())
            .map(|slot| (slot.source, slot.command))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinematics::BodyVelocity;

    fn velocity(vx_m_s: f32) -> MotionCommand {
        BodyVelocity {
            vx_m_s,
            ..BodyVelocity::ZERO
        }
        .into()
    }

    #[test]
    fn higher_priority_wins_until_it_expires() {
        let mut arbiter = Arbiter::new();
        assert_eq!(arbiter.select(0), None);
        arbiter.submit(Source::Can, velocity(0.1), 0);
        arbiter.submit(Source::Ps2, velocity(0.2), 0);
        assert_eq!(arbiter.select(199_999), Some((Source::Ps2, velocity(0.2))));
        assert_eq!(arbiter.select(200_000), Some((Source::Can, velocity(0.1))));
        assert_eq!(arbiter.select(500_000), None);
    }

    #[test]
    fn release_hands_over_at_once() {
        let mut arbiter = Arbiter::new();
        arbiter.submit(Source::Usart3, velocity(0.1), 0);
        arbiter.submit(Source::Bluetooth, velocity(0.2), 0);
        arbiter.release(Source::Bluetooth);
        assert_eq!(arbiter.select(1), Some((Source::Usart3, velocity(0.1))));
    }
}
