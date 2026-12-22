//! Detects a wheel that does not follow a near full-scale duty.

const TRIP_TICKS: u8 = 50;
const TRIP_DUTY: f32 = 15_000.0;
const MOVING_M_S: f32 = 0.02;

/// Latching detector for one wheel. It also trips on a reversed encoder.
#[derive(Clone, Copy, Debug, Default)]
pub struct StallDetector {
    ticks: u8,
    stalled: bool,
}

impl StallDetector {
    pub const fn new() -> Self {
        Self {
            ticks: 0,
            stalled: false,
        }
    }

    /// `duty` is the one applied during the period in which `measured_m_s` was taken.
    pub fn update(&mut self, duty: f32, measured_m_s: f32) -> bool {
        if duty.abs() >= TRIP_DUTY && measured_m_s * duty.signum() < MOVING_M_S {
            self.ticks = self.ticks.saturating_add(1);
            self.stalled |= self.ticks >= TRIP_TICKS;
        } else {
            self.ticks = 0;
        }
        self.stalled
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trips_on_stuck_wheel_and_latches() {
        let mut detector = StallDetector::new();
        for _ in 0..49 {
            assert!(!detector.update(16_000.0, 0.0));
        }
        assert!(detector.update(16_000.0, 0.0));
        assert!(detector.update(0.0, 0.0));
        detector.reset();
        assert!(!detector.update(0.0, 0.0));
    }

    #[test]
    fn trips_on_reversed_encoder() {
        let mut detector = StallDetector::new();
        let tripped = (0..50).any(|_| detector.update(-16_700.0, 0.5));
        assert!(tripped);
    }

    #[test]
    fn tolerates_a_short_reversal() {
        let mut detector = StallDetector::new();
        for _ in 0..10 {
            for _ in 0..30 {
                assert!(!detector.update(16_700.0, -0.5));
            }
            assert!(!detector.update(16_700.0, 0.5));
        }
    }
}
