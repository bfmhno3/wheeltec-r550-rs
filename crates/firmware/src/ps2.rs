//! The PS2 receiver, bit-banged because it needs open-ended gaps between bytes.

use defmt::info;
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::peripherals::{PE8, PE10, PE12, PE15};
use embassy_time::{Duration, Instant, Ticker, Timer, block_for};
use r550_core::arbiter::Source;
use r550_core::manual::ManualHold;
use r550_core::ps2::{LOSS_FRAMES, Ps2Control, Reply, decode};

use crate::state::{self, CONTROL, PS2_PAD, SETTINGS};

const HALF_BIT: Duration = Duration::from_micros(5);
const BYTE_GAP_US: u64 = 16;
const POLL: [u8; 9] = [0x01, 0x42, 0, 0, 0, 0, 0, 0, 0];
/// Switches the controller to analog mode and locks it there.
const CONFIGURE: [&[u8]; 6] = [
    &[0x01, 0x42, 0x00, 0x00, 0x00],
    &[0x01, 0x42, 0x00, 0x00, 0x00],
    &[0x01, 0x42, 0x00, 0x00, 0x00],
    &[0x01, 0x43, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00],
    &[0x01, 0x44, 0x00, 0x01, 0x03, 0x00, 0x00, 0x00, 0x00],
    &[0x01, 0x43, 0x00, 0x00, 0x5A, 0x5A, 0x5A, 0x5A, 0x5A],
];
const CONFIGURE_INTERVAL: Duration = Duration::from_secs(1);

pub struct Ps2Bus<'d> {
    clk: Output<'d>,
    cs: Output<'d>,
    cmd: Output<'d>,
    dat: Input<'d>,
}

impl<'d> Ps2Bus<'d> {
    pub fn new(
        clk: Peri<'d, PE8>,
        cs: Peri<'d, PE10>,
        cmd: Peri<'d, PE12>,
        dat: Peri<'d, PE15>,
    ) -> Self {
        Self {
            clk: Output::new(clk, Level::High, Speed::Low),
            cs: Output::new(cs, Level::High, Speed::Low),
            cmd: Output::new(cmd, Level::Low, Speed::Low),
            // Reads as zero, which decodes as disconnected, when nothing is plugged in.
            dat: Input::new(dat, Pull::Down),
        }
    }

    /// Sends `command` and stores the bytes received meanwhile in `reply`, as far as it reaches.
    async fn transfer(&mut self, command: &[u8], reply: &mut [u8]) {
        self.cs.set_low();
        Timer::after_micros(BYTE_GAP_US).await;
        for (i, &byte) in command.iter().enumerate() {
            let received = self.exchange(byte);
            if let Some(slot) = reply.get_mut(i) {
                *slot = received;
            }
            Timer::after_micros(BYTE_GAP_US).await;
        }
        self.cs.set_high();
        Timer::after_micros(BYTE_GAP_US).await;
    }

    /// Clocks one byte, least significant bit first.
    fn exchange(&mut self, byte: u8) -> u8 {
        let mut received = 0;
        for bit in 0..8 {
            self.cmd.set_level((byte & (1 << bit) != 0).into());
            self.clk.set_low();
            block_for(HALF_BIT);
            // The controller changes the line on the rising edge, so read just before it.
            received |= u8::from(self.dat.is_high()) << bit;
            self.clk.set_high();
            block_for(HALF_BIT);
        }
        received
    }
}

#[embassy_executor::task]
pub async fn ps2_task(mut bus: Ps2Bus<'static>) {
    let mut control = Ps2Control::new();
    let mut hold = ManualHold::new();
    let mut missed = LOSS_FRAMES;
    let mut configured_at: Option<Instant> = None;
    let mut ticker = Ticker::every(Duration::from_hz(50));
    loop {
        ticker.next().await;
        let mut frame = [0; 9];
        bus.transfer(&POLL, &mut frame).await;
        let reply = decode(&frame);

        let connected = reply != Reply::Disconnected;
        let appeared = connected && missed >= LOSS_FRAMES;
        missed = if connected {
            0
        } else {
            missed.saturating_add(1)
        };
        if (appeared || reply == Reply::NotAnalog)
            && configured_at.is_none_or(|at| at.elapsed() >= CONFIGURE_INTERVAL)
        {
            info!("configuring the PS2 controller");
            for command in CONFIGURE {
                bus.transfer(command, &mut []).await;
            }
            configured_at = Some(Instant::now());
        }

        let pad = match reply {
            Reply::Pad(pad) => Some(pad),
            Reply::NotAnalog | Reply::Disconnected => None,
        };
        PS2_PAD.set(pad);
        let output = CONTROL.get().output;
        let mut settings = SETTINGS.get();
        let command = control.update(pad, output.state.motion_allowed(), &mut settings);
        SETTINGS.set(settings);
        // Without a command nothing is submitted, and the previous one times out.
        if let Some(command) = command {
            let now_us = Instant::now().as_micros();
            // Centred sticks must not give up control before a spin has finished.
            if output.spinning {
                hold.extend(now_us);
            }
            state::submit(Source::Ps2, hold.update(command, now_us));
        }
    }
}
