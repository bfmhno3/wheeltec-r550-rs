//! The user button and the LED.

use embassy_stm32::gpio::{Input, Output};
use embassy_time::{Duration, Ticker, Timer};
use r550_core::battery::BatteryStatus;
use r550_core::button::{Click, ClickDetector};
use r550_core::chassis::MotionState;

use crate::state::{BATTERY, CALIBRATE, CONTROL, IMU};

/// A double click recalibrates the gyroscope.
#[embassy_executor::task]
pub async fn button_task(button: Input<'static>) {
    let mut detector = ClickDetector::new();
    let mut ticker = Ticker::every(Duration::from_hz(100));
    loop {
        ticker.next().await;
        if detector.update(button.is_low()) == Some(Click::Double) {
            CALIBRATE.signal(());
        }
    }
}

/// Blinks slowly when all is well, faster on a fault and fastest while calibrating.
#[embassy_executor::task]
pub async fn led_task(mut led: Output<'static>) {
    loop {
        led.toggle();
        let fault = CONTROL.get().output.state == MotionState::Stalled
            || BATTERY.get().status == BatteryStatus::Cutoff
            || IMU.get().fault;
        let half_period_ms = if IMU.get().calibrating {
            50
        } else if fault {
            150
        } else {
            300
        };
        Timer::after_millis(half_period_ms).await;
    }
}
