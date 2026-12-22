//! The vendor's CAN frames on CAN1 at 1 Mbit/s.

use defmt::{unwrap, warn};
use embassy_futures::join::join;
use embassy_stm32::can::filter::Mask32;
use embassy_stm32::can::{Can, CanRx, CanTx, Fifo, Frame, Id, StandardId};
use embassy_time::{Duration, Ticker, Timer};
use r550_core::arbiter::Source;
use r550_core::can_frame::{CanState, decode_command, encode_state};
use r550_core::chassis::MotionState;

use crate::state::{self, BATTERY, CONTROL, IMU};

const BITRATE: u32 = 1_000_000;
const COMMAND_ID: u16 = 0x181;
const STATE_IDS: [u16; 3] = [0x101, 0x102, 0x103];

#[embassy_executor::task]
pub async fn can_task(mut can: Can<'static>) {
    can.modify_config()
        .set_bitrate(BITRATE)
        .set_automatic_retransmit(false);
    let command_id = unwrap!(StandardId::new(COMMAND_ID));
    can.modify_filters().enable_bank(
        0,
        Fifo::Fifo0,
        Mask32::frames_with_std_id(command_id, StandardId::MAX),
    );
    can.enable().await;
    let (tx, rx) = can.split();
    join(receive(rx), transmit(tx)).await;
}

async fn receive(mut rx: CanRx<'_>) {
    // The driver reports an error again and again until the bus recovers, for example while no
    // other node acknowledges. Log only changes.
    let mut logged = None;
    loop {
        match rx.read().await {
            Ok(envelope) => {
                logged = None;
                let frame = envelope.frame;
                let is_command = matches!(
                    frame.id(),
                    Id::Standard(id) if id.as_raw() == COMMAND_ID
                ) && !frame.header().rtr();
                if is_command && let Some(velocity) = decode_command(frame.data()) {
                    state::submit(Source::Can, Some(velocity));
                }
            }
            Err(error) => {
                let kind = Some(core::mem::discriminant(&error));
                if logged != kind {
                    warn!("CAN error: {}", error);
                    logged = kind;
                }
                Timer::after_millis(10).await;
            }
        }
    }
}

async fn transmit(mut tx: CanTx<'_>) {
    let mut ticker = Ticker::every(Duration::from_hz(20));
    loop {
        ticker.next().await;
        let control = CONTROL.get();
        let imu = IMU.get();
        let frames = encode_state(&CanState {
            motion_allowed: matches!(
                control.output.state,
                MotionState::Idle | MotionState::Driving
            ),
            velocity: control.output.velocity,
            accel_m_s2: imu.accel_m_s2,
            gyro_rad_s: imu.gyro_rad_s,
            battery_mv: BATTERY.get().mv,
        });
        for (id, data) in STATE_IDS.into_iter().zip(frames) {
            let frame = unwrap!(Frame::new_standard(id, &data));
            // Full mailboxes mean nobody listens; drop the frame instead of waiting.
            let _ = tx.try_write(&frame);
        }
    }
}
