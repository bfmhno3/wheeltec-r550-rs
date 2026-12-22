//! Battery voltage measurement through the C30D divider (R27 / R26) on PB0, and undervoltage
//! supervision of the 3S lithium pack.

const ADC_REFERENCE_MV: u32 = 3_300;
const ADC_FULL_SCALE: u32 = 4_095;
/// (100 kOhm + 10 kOhm) / 10 kOhm.
const DIVIDER_RATIO: u32 = 11;

const CUTOFF_MV: u32 = 10_000;
const WARNING_MV: u32 = 10_500;
const RECOVERED_MV: u32 = 10_700;
/// Samples that must agree before the status changes.
const SAMPLES: u8 = 5;

/// Converts a right-aligned 12-bit ADC reading to battery millivolts.
pub fn millivolts(raw: u16) -> u32 {
    u32::from(raw) * ADC_REFERENCE_MV * DIVIDER_RATIO / ADC_FULL_SCALE
}

/// Ordered from healthy to empty.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum BatteryStatus {
    Ok,
    Warning,
    /// Motion is not allowed. This is the state until the first good samples.
    #[default]
    Cutoff,
}

/// Filtered undervoltage detection with hysteresis. Call at 10 Hz.
#[derive(Clone, Copy, Debug, Default)]
pub struct BatteryMonitor {
    status: BatteryStatus,
    pending: BatteryStatus,
    count: u8,
}

impl BatteryMonitor {
    pub const fn new() -> Self {
        Self {
            status: BatteryStatus::Cutoff,
            pending: BatteryStatus::Cutoff,
            count: 0,
        }
    }

    pub fn update(&mut self, mv: u32) -> BatteryStatus {
        use BatteryStatus::{Cutoff, Ok, Warning};

        let wanted = match self.status {
            Cutoff if mv >= WARNING_MV => Ok,
            Cutoff => Cutoff,
            _ if mv < CUTOFF_MV => Cutoff,
            Ok if mv < WARNING_MV => Warning,
            Warning if mv >= RECOVERED_MV => Ok,
            status => status,
        };
        if wanted == self.status {
            self.count = 0;
            return self.status;
        }
        if self.count == 0 || (wanted > self.status) != (self.pending > self.status) {
            self.pending = wanted;
            self.count = 0;
        } else if wanted > self.status {
            // Only the change all samples agree on.
            self.pending = self.pending.min(wanted);
        } else {
            self.pending = self.pending.max(wanted);
        }
        self.count += 1;
        if self.count >= SAMPLES {
            self.status = self.pending;
            self.count = 0;
        }
        self.status
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn converts_adc_range_to_battery_voltage() {
        assert_eq!(millivolts(0), 0);
        assert_eq!(millivolts(1_354), 12_002);
        assert_eq!(millivolts(4_095), 36_300);
    }

    fn feed(monitor: &mut BatteryMonitor, mv: u32, samples: u8) -> BatteryStatus {
        (0..samples).fold(monitor.status, |_, _| monitor.update(mv))
    }

    #[test]
    fn hysteresis() {
        let mut monitor = BatteryMonitor::new();
        assert_eq!(feed(&mut monitor, 10_499, 20), BatteryStatus::Cutoff);
        assert_eq!(feed(&mut monitor, 12_000, 4), BatteryStatus::Cutoff);
        assert_eq!(feed(&mut monitor, 12_000, 1), BatteryStatus::Ok);
        assert_eq!(feed(&mut monitor, 10_499, 5), BatteryStatus::Warning);
        assert_eq!(feed(&mut monitor, 10_699, 20), BatteryStatus::Warning);
        assert_eq!(feed(&mut monitor, 10_700, 5), BatteryStatus::Ok);
        assert_eq!(feed(&mut monitor, 9_999, 5), BatteryStatus::Cutoff);
        assert_eq!(feed(&mut monitor, 10_499, 20), BatteryStatus::Cutoff);
        assert_eq!(feed(&mut monitor, 10_500, 5), BatteryStatus::Ok);
    }

    #[test]
    fn short_dips_do_not_trip() {
        let mut monitor = BatteryMonitor::new();
        feed(&mut monitor, 12_000, 5);
        for _ in 0..10 {
            assert_eq!(feed(&mut monitor, 9_000, 4), BatteryStatus::Ok);
            assert_eq!(feed(&mut monitor, 12_000, 1), BatteryStatus::Ok);
        }
    }

    #[test]
    fn noise_around_the_cutoff_still_warns() {
        let mut monitor = BatteryMonitor::new();
        feed(&mut monitor, 12_000, 5);
        for i in 0..5 {
            monitor.update(if i % 2 == 0 { 9_990 } else { 10_010 });
        }
        assert_eq!(monitor.status, BatteryStatus::Warning);
    }
}
