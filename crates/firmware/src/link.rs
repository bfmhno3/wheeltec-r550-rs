//! The host protocol on USART1, USART3 and UART5.

use embassy_stm32::usart::{BufferedUartRx, BufferedUartTx};
use embassy_time::{Duration, Ticker};
use embedded_io_async::{Read, Write};
use r550_core::arbiter::Source;
use r550_core::battery::BatteryStatus;
use r550_core::protocol::{CommandDecoder, STATE_WIRE_LEN, StateReport, StatusFlags, encode_state};

use crate::state::{self, BATTERY, CONTROL, IMU};

#[embassy_executor::task(pool_size = 3)]
pub async fn link_rx_task(mut rx: BufferedUartRx<'static>, source: Source) {
    let mut decoder = CommandDecoder::new();
    let mut buffer = [0; 32];
    loop {
        // Line errors corrupt a frame at most, and the CRC rejects it.
        let Ok(len) = rx.read(&mut buffer).await else {
            continue;
        };
        for &byte in &buffer[..len] {
            if let Some(velocity) = decoder.push(byte) {
                state::submit(source, Some(velocity.into()));
            }
        }
    }
}

#[embassy_executor::task(pool_size = 3)]
pub async fn link_tx_task(mut tx: BufferedUartTx<'static>) {
    let mut sequence = 0_u8;
    let mut wire = [0; STATE_WIRE_LEN];
    let mut ticker = Ticker::every(Duration::from_hz(50));
    loop {
        ticker.next().await;
        let frame = encode_state(&report(sequence), &mut wire);
        // A failed write loses one frame; the sequence number shows it.
        let _ = tx.write_all(frame).await;
        sequence = sequence.wrapping_add(1);
    }
}

fn report(sequence: u8) -> StateReport {
    let control = CONTROL.get();
    let imu = IMU.get();
    let battery = BATTERY.get();
    let status = StatusFlags {
        enable_switch: control.enable_switch,
        state: control.output.state,
        calibrating: imu.calibrating,
        low_battery: battery.status == BatteryStatus::Cutoff,
        stalled: control.output.stalled,
        imu_fault: imu.fault,
    };
    StateReport {
        sequence,
        source: control.source,
        status: status.bits(),
        battery_mv: battery.mv,
        time_us: control.time_us,
        odometry: control.odometry,
        velocity: control.output.velocity,
        gyro_rad_s: imu.gyro_rad_s,
        accel_m_s2: imu.accel_m_s2,
        quaternion: imu.quaternion,
    }
}
