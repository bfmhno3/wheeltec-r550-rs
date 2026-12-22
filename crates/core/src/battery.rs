//! Battery voltage measurement through the C30D divider (R27 / R26) on PB0.

const ADC_REFERENCE_MV: u32 = 3_300;
const ADC_FULL_SCALE: u32 = 4_095;
/// (100 kOhm + 10 kOhm) / 10 kOhm.
const DIVIDER_RATIO: u32 = 11;

/// Converts a right-aligned 12-bit ADC reading to battery millivolts.
pub fn millivolts(raw: u16) -> u32 {
    u32::from(raw) * ADC_REFERENCE_MV * DIVIDER_RATIO / ADC_FULL_SCALE
}

#[cfg(test)]
mod tests {
    use super::millivolts;

    #[test]
    fn converts_adc_range_to_battery_voltage() {
        assert_eq!(millivolts(0), 0);
        assert_eq!(millivolts(1_354), 12_002);
        assert_eq!(millivolts(4_095), 36_300);
    }
}
