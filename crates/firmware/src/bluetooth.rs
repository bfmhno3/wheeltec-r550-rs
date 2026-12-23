//! The vendor's phone app on the Bluetooth module at USART2.

use embassy_stm32::usart::{BufferedUartRx, BufferedUartTx};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker};
use embedded_io_async::{Read, Write};
use r550_core::arbiter::Source;
use r550_core::bluetooth::{
    BluetoothParser, Event, dashboard_message, parameters_message, waveform_message,
};
use r550_core::manual::ManualHold;

use crate::state::{self, BATTERY, CONTROL, IMU, SETTINGS};

static SEND_PARAMETERS: Signal<CriticalSectionRawMutex, ()> = Signal::new();

#[embassy_executor::task]
pub async fn bluetooth_rx_task(mut rx: BufferedUartRx<'static>) {
    let mut parser = BluetoothParser::new();
    let mut hold = ManualHold::new();
    let mut buffer = [0; 32];
    loop {
        let Ok(len) = rx.read(&mut buffer).await else {
            continue;
        };
        for &byte in &buffer[..len] {
            let mut settings = SETTINGS.get();
            let event = parser.push(byte, &mut settings);
            SETTINGS.set(settings);
            match event {
                Some(Event::Motion(velocity)) => {
                    let command = hold.update(velocity.into(), Instant::now().as_micros());
                    state::submit(Source::Bluetooth, command);
                }
                Some(Event::SendParameters) => SEND_PARAMETERS.signal(()),
                None => {}
            }
        }
    }
}

#[embassy_executor::task]
pub async fn bluetooth_tx_task(mut tx: BufferedUartTx<'static>) {
    let mut waveform = false;
    let mut ticker = Ticker::every(Duration::from_hz(10));
    loop {
        ticker.next().await;
        let message = if SEND_PARAMETERS.try_take().is_some() {
            let settings = SETTINGS.get();
            parameters_message(settings.speed_mm_s, settings.gains)
        } else {
            waveform = !waveform;
            if waveform {
                waveform_message(IMU.get().gyro_rad_s)
            } else {
                let measured = CONTROL.get().output.measured_m_s;
                dashboard_message(
                    measured[0],
                    measured[1],
                    BATTERY.get().mv,
                    IMU.get().gyro_rad_s[2],
                )
            }
        };
        // A failed write only loses one telemetry message.
        let _ = tx.write_all(message.as_bytes()).await;
    }
}
