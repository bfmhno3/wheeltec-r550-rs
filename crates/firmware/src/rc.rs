//! The RC receiver on servo connectors J1, J2, J4 and J5, measured by TIM8 input capture.

use core::cell::RefCell;

use embassy_stm32::Peri;
use embassy_stm32::gpio::{AfType, Flex, Pull};
use embassy_stm32::interrupt;
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::peripherals::{PC6, PC7, PC8, PC9, TIM8};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::Channel;
use embassy_stm32::timer::low_level::{FilterValue, InputCaptureMode, InputTISelection, Timer};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_time::{Duration, Instant, Ticker};
use r550_core::arbiter::Source;
use r550_core::manual::ManualHold;
use r550_core::rc::{PulseDecoder, RcControl};

use crate::state::{self, RC_CHANNELS_US, SETTINGS};

/// Receiver channels 1 to 4 arrive on timer channels 1 to 4.
const CHANNELS: [Channel; 4] = [Channel::Ch1, Channel::Ch2, Channel::Ch3, Channel::Ch4];
const AF_TIM8: u8 = 3;
/// A channel without a pulse for this long is lost.
const SIGNAL_TIMEOUT: Duration = Duration::from_millis(100);

struct Capture {
    timer: Timer<'static, TIM8>,
    _pins: [Flex<'static>; 4],
    decoders: [PulseDecoder; 4],
    /// Width in microseconds and time of the latest trusted pulse.
    pulses: [Option<(u16, Instant)>; 4],
}

static CAPTURE: Mutex<CriticalSectionRawMutex, RefCell<Option<Capture>>> =
    Mutex::new(RefCell::new(None));

/// Starts capturing both edges of the four channels.
pub fn start(
    tim: Peri<'static, TIM8>,
    ch1: Peri<'static, PC6>,
    ch2: Peri<'static, PC7>,
    ch3: Peri<'static, PC8>,
    ch4: Peri<'static, PC9>,
) {
    let pins = [
        Flex::new(ch1),
        Flex::new(ch2),
        Flex::new(ch3),
        Flex::new(ch4),
    ]
    .map(|mut pin| {
        pin.set_as_af_unchecked(AF_TIM8, AfType::input(Pull::Down));
        pin
    });

    let mut timer = Timer::new(tim);
    timer.set_tick_freq(Hertz(1_000_000));
    for channel in CHANNELS {
        timer.set_input_ti_selection(channel, InputTISelection::Normal);
        timer.set_input_capture_filter(channel, FilterValue::FCK_INT_N8);
        timer.set_input_capture_mode(channel, InputCaptureMode::BothEdges);
        timer.enable_channel(channel, true);
        timer.enable_input_interrupt(channel, true);
    }
    timer.start();

    CAPTURE.lock(|capture| {
        *capture.borrow_mut() = Some(Capture {
            timer,
            _pins: pins,
            decoders: [PulseDecoder::new(); 4],
            pulses: [None; 4],
        });
    });
    interrupt::TIM8_CC.unpend();
    // SAFETY: the handler only touches `CAPTURE`, which is initialised above and guarded by a
    // critical section.
    unsafe { interrupt::TIM8_CC.enable() };
}

#[interrupt]
fn TIM8_CC() {
    CAPTURE.lock(|capture| {
        let mut capture = capture.borrow_mut();
        let Some(capture) = capture.as_mut() else {
            return;
        };
        for (i, channel) in CHANNELS.into_iter().enumerate() {
            if capture.timer.get_input_interrupt(channel) {
                // Reading the capture register clears the flag.
                let at_us = capture.timer.get_capture_value(channel);
                if let Some(width_us) = capture.decoders[i].edge(at_us) {
                    capture.pulses[i] = Some((width_us, Instant::now()));
                }
            }
        }
    });
}

/// Widths of channels 1 to 4, if all of them are current.
fn channel_widths() -> Option<[u16; 4]> {
    let pulses = CAPTURE.lock(|capture| capture.borrow().as_ref().map(|c| c.pulses))?;
    let mut widths = [0; 4];
    for (width, pulse) in widths.iter_mut().zip(pulses) {
        let (width_us, at) = pulse?;
        if at.elapsed() >= SIGNAL_TIMEOUT {
            return None;
        }
        *width = width_us;
    }
    Some(widths)
}

#[embassy_executor::task]
pub async fn rc_task() {
    let mut control = RcControl::new();
    let mut hold = ManualHold::new();
    let mut ticker = Ticker::every(Duration::from_hz(50));
    loop {
        ticker.next().await;
        // Without a command nothing is submitted, and the previous one times out.
        let channels = channel_widths();
        RC_CHANNELS_US.set(channels);
        if let Some(velocity) = control.update(channels, &SETTINGS.get()) {
            let command = hold.update(velocity.into(), Instant::now().as_micros());
            state::submit(Source::Rc, command);
        }
    }
}
