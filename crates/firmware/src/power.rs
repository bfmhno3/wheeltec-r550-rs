//! Battery supervision and the undervoltage buzzer.

use defmt::info;
use embassy_stm32::Peri;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::gpio::Output;
use embassy_stm32::peripherals::{ADC1, PB0};
use embassy_time::{Duration, Ticker};
use r550_core::battery::{BatteryMonitor, BatteryStatus, millivolts};

use crate::state::{BATTERY, BatterySnapshot};

/// Buzzer and monitor run at 10 Hz.
const BEEP_TICKS: u8 = 5;
const CUTOFF_REPEAT_TICKS: u8 = 100;
/// Below this the board runs from USB and there is no battery to warn about.
const NO_BATTERY_MV: u16 = 5_000;
const AVERAGED_READS: u32 = 16;

pub fn read_battery_mv(adc: &mut Adc<'_, ADC1>, pin: &mut Peri<'_, PB0>) -> u16 {
    let sum: u32 = (0..AVERAGED_READS)
        .map(|_| u32::from(adc.blocking_read(pin, SampleTime::CYCLES480)))
        .sum();
    // At most 36.3 V.
    millivolts((sum / AVERAGED_READS) as u16) as u16
}

#[embassy_executor::task]
pub async fn power_task(
    mut adc: Adc<'static, ADC1>,
    mut battery_pin: Peri<'static, PB0>,
    mut buzzer: Output<'static>,
) {
    let mut monitor = BatteryMonitor::new();
    let mut status = BatteryStatus::Cutoff;
    let mut beep = BEEP_TICKS;
    let mut cutoff_ticks = 0;
    let mut ticker = Ticker::every(Duration::from_hz(10));
    loop {
        let mv = read_battery_mv(&mut adc, &mut battery_pin);
        let previous = status;
        status = monitor.update(mv.into());
        BATTERY.set(BatterySnapshot { mv, status });
        if status != previous {
            info!("battery: {} mV", mv);
        }

        if status == BatteryStatus::Warning && previous == BatteryStatus::Ok {
            beep = BEEP_TICKS;
        }
        if status == BatteryStatus::Cutoff {
            if cutoff_ticks == 0 && mv >= NO_BATTERY_MV {
                beep = BEEP_TICKS;
            }
            cutoff_ticks = (cutoff_ticks + 1) % CUTOFF_REPEAT_TICKS;
        } else {
            cutoff_ticks = 0;
        }
        buzzer.set_level((beep > 0).into());
        beep = beep.saturating_sub(1);

        ticker.next().await;
    }
}
