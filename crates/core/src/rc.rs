//! RC receiver pulse decoding and channel mapping.

use core::f32::consts::FRAC_PI_2;
use core::ops::RangeInclusive;

use crate::kinematics::BodyVelocity;
use crate::manual::{MAX_SPEED_MM_S, ManualSettings};

const PULSE_US: RangeInclusive<u16> = 800..=2_200;
/// Consecutive pulses needed before widths are trusted.
const PULSE_STREAK: u8 = 3;
/// Samples needed before the receiver may arm.
const ARM_SAMPLES: u8 = 50;
const CENTRE_US: i32 = 1_500;
const DEADBAND_US: i32 = 100;

/// Measures the high pulses of one PWM channel from the timestamps of both edges.
#[derive(Clone, Copy, Debug, Default)]
pub struct PulseDecoder {
    last_us: u16,
    streak: u8,
    previous_in_range: bool,
}

impl PulseDecoder {
    pub const fn new() -> Self {
        Self {
            last_us: 0,
            streak: 0,
            previous_in_range: false,
        }
    }

    /// Returns the pulse width when this edge ends a trusted high pulse.
    pub fn edge(&mut self, at_us: u16) -> Option<u16> {
        let diff = at_us.wrapping_sub(self.last_us);
        self.last_us = at_us;
        let in_range = PULSE_US.contains(&diff);
        if in_range {
            self.streak = self.streak.saturating_add(1);
        } else if !self.previous_in_range {
            // Two long intervals in a row: not just the gap between pulses.
            self.streak = 0;
        }
        self.previous_in_range = in_range;
        (in_range && self.streak >= PULSE_STREAK).then_some(diff)
    }
}

/// Turns channel widths into commands.
#[derive(Clone, Copy, Debug, Default)]
pub struct RcControl {
    samples: u8,
    armed: bool,
}

impl RcControl {
    pub const fn new() -> Self {
        Self {
            samples: 0,
            armed: false,
        }
    }

    /// Call at 50 Hz with channels 1 to 4. `None` means the signal is lost.
    pub fn update(
        &mut self,
        channels_us: Option<[u16; 4]>,
        settings: &ManualSettings,
    ) -> Option<BodyVelocity> {
        let Some(channels_us) = channels_us else {
            *self = Self::new();
            return None;
        };
        let [ch1, ch2, ch3, ch4] = channels_us.map(|width| {
            let offset = i32::from(width.clamp(1_000, 2_000)) - CENTRE_US;
            if offset.abs() < DEADBAND_US {
                0
            } else {
                offset
            }
        });
        if !self.armed {
            if self.samples < ARM_SAMPLES {
                self.samples += 1;
                return None;
            }
            self.armed = ch1 == 0 && ch2 == 0 && ch4 == 0;
            if !self.armed {
                return None;
            }
        }
        let speed_mm_s =
            (i32::from(settings.speed_mm_s) + ch3).clamp(0, i32::from(MAX_SPEED_MM_S)) as f32;
        Some(BodyVelocity {
            vx_m_s: ch2 as f32 * speed_mm_s / 500.0 / 1_000.0,
            vy_m_s: -ch4 as f32 * speed_mm_s / 500.0 / 1_000.0,
            wz_rad_s: -ch1 as f32 * FRAC_PI_2 / 500.0 * speed_mm_s / 500.0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn measures_pulses_across_timer_wrap() {
        let mut decoder = PulseDecoder::new();
        let mut at = 60_000_u16;
        decoder.edge(at);
        let mut widths = 0;
        for _ in 0..8 {
            at = at.wrapping_add(1_600);
            if let Some(width) = decoder.edge(at) {
                assert_eq!(width, 1_600);
                widths += 1;
            }
            at = at.wrapping_add(18_400);
            assert_eq!(decoder.edge(at), None);
        }
        assert_eq!(widths, 6);
    }

    #[test]
    fn noise_clears_the_streak() {
        let mut decoder = PulseDecoder::new();
        for at in [0, 1_500, 3_000, 4_500] {
            decoder.edge(at);
        }
        decoder.edge(10_000);
        decoder.edge(20_000);
        assert_eq!(decoder.edge(21_500), None);
    }

    const CENTRED: [u16; 4] = [1_500; 4];

    #[test]
    fn arms_only_when_centred_and_disarms_on_loss() {
        let settings = ManualSettings::DEFAULT;
        let mut control = RcControl::new();
        let deflected = [1_500, 2_000, 1_500, 1_500];
        for _ in 0..100 {
            assert_eq!(control.update(Some(deflected), &settings), None);
        }
        assert_eq!(
            control.update(Some(CENTRED), &settings),
            Some(BodyVelocity::ZERO)
        );
        let v = control.update(Some(deflected), &settings).unwrap();
        assert_eq!(v.vx_m_s, 0.5);
        assert_eq!(control.update(None, &settings), None);
        for _ in 0..50 {
            assert_eq!(control.update(Some(CENTRED), &settings), None);
        }
        assert!(control.update(Some(CENTRED), &settings).is_some());
    }

    #[test]
    fn channel_mapping_with_throttle() {
        let settings = ManualSettings::DEFAULT;
        let mut control = RcControl::new();
        for _ in 0..=50 {
            control.update(Some(CENTRED), &settings);
        }
        let v = control
            .update(Some([2_000, 1_500, 2_000, 2_000]), &settings)
            .unwrap();
        assert_eq!(v.vx_m_s, 0.0);
        assert_eq!(v.vy_m_s, -1.0);
        assert!((v.wz_rad_s + FRAC_PI_2 * 2.0).abs() < 1e-6);
    }
}
