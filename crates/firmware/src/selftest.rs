//! The vendor's power-on self-test, entered by holding the user button.
//!
//! It borrows the hardware before any task starts, so nothing else knows about it.

use defmt::{info, warn};
use embassy_futures::select::{Either, select};
use embassy_stm32::Peri;
use embassy_stm32::adc::{Adc, SampleTime};
use embassy_stm32::gpio::{Input, Output};
use embassy_stm32::peripherals::{ADC1, IWDG, PB0, PB1};
use embassy_stm32::usart::BufferedUart;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::{Duration, Ticker, Timer};
use embedded_io_async::{Read, ReadReady, Write};
use r550_core::button::{Click, ClickDetector};
use r550_core::chassis::WheelDrive;
use r550_core::display::FrameBuffer;
use r550_core::kinematics::{CONTROL_PERIOD_S, METERS_PER_COUNT};
use r550_core::selftest::{MotorCheck, SelfTestData, Step, bluetooth_label};
use r550_core::speed_loop::MAX_DUTY;
use r550_core::ui::{SelfTestView, draw_self_test};

use crate::encoders::Encoders;
use crate::imu::Mpu6050;
use crate::motors::Motors;
use crate::oled::Oled;
use crate::power::read_battery_mv;

const TICK: Duration = Duration::from_millis(10);
/// The screen is redrawn every this many ticks.
const REFRESH_TICKS: u32 = 10;
const MIN_BATTERY_MV: u16 = 10_000;
const FORWARD_TICKS: u32 = 300;
const BACKWARD_TICKS: u32 = 500;
/// Duty change per tick.
const DUTY_SLEW: i16 = 334;
const SERVO_MIN_US: u16 = 500;
const SERVO_MAX_US: u16 = 2_500;
const SERVO_STEP_US: u16 = 5;
const BUZZER_TICKS: u32 = 100;
const ECHO_CAPACITY: usize = 64;

pub struct SelfTestHardware<'a, 'd> {
    pub motors: &'a mut Motors<'d>,
    pub encoders: &'a mut Encoders<'d>,
    pub adc: &'a mut Adc<'d, ADC1>,
    pub battery_pin: &'a mut Peri<'d, PB0>,
    pub potentiometer_pin: &'a mut Peri<'d, PB1>,
    pub imu: &'a mut Mpu6050<'d>,
    pub oled: &'a mut Oled<'d>,
    pub buzzer: &'a mut Output<'d>,
    pub button: &'a Input<'d>,
    pub enable_switch: &'a Input<'d>,
    pub bluetooth: &'a mut BufferedUart<'d>,
    pub usart3: &'a mut BufferedUart<'d>,
    /// Signals of J7, J6, J5, J4, J2 and J1, the order in which they are tested.
    pub servos: [Output<'a>; 6],
    pub watchdog: &'a mut IndependentWatchdog<'d, IWDG>,
}

/// Progress within the current step.
struct Progress {
    ticks: u32,
    duty: i16,
    peak_m_s: [f32; 3],
    pulse_us: u16,
    falling: bool,
    swept: bool,
    label: &'static str,
    echo: [u8; ECHO_CAPACITY],
    echo_len: usize,
}

impl Progress {
    const fn new() -> Self {
        Self {
            ticks: 0,
            duty: 0,
            peak_m_s: [0.0; 3],
            pulse_us: SERVO_MIN_US,
            falling: false,
            swept: false,
            label: "",
            echo: [0; ECHO_CAPACITY],
            echo_len: 0,
        }
    }
}

/// Runs until the operator leaves. The watchdog must already be unleashed.
pub async fn run(mut hw: SelfTestHardware<'_, '_>) {
    info!("self-test");
    let mut step = Step::FIRST;
    let mut progress = Progress::new();
    let mut detector = ClickDetector::new();
    // The press that started the self-test is not a click.
    let mut released = false;
    let mut buffer = FrameBuffer::new();
    let mut data = SelfTestData::None;
    let mut tick = 0_u32;
    let mut ticker = Ticker::every(TICK);
    enter(&mut hw, step).await;

    loop {
        ticker.next().await;
        hw.watchdog.pet();

        released |= hw.button.is_high();
        let next = match detector.update(released && hw.button.is_low()) {
            Some(Click::Single) => match step.next() {
                Some(next) => Some(next),
                None => break,
            },
            Some(Click::Double) => break,
            None => None,
        };
        if let Some(next) = next {
            leave(step, &progress);
            step = next;
            progress = Progress::new();
            data = SelfTestData::None;
            tick = 0;
            enter(&mut hw, step).await;
        }

        let refresh = tick.is_multiple_of(REFRESH_TICKS);
        if let Some(new_data) = run_step(&mut hw, step, &mut progress, refresh).await {
            data = new_data;
        }
        if refresh {
            draw_self_test(&mut buffer, &SelfTestView { step, data });
            hw.oled.flush(&buffer).await;
        }
        tick = tick.wrapping_add(1);
    }

    leave(step, &progress);
    make_safe(&mut hw, WheelDrive::Coast);
}

fn make_safe(hw: &mut SelfTestHardware<'_, '_>, drive: WheelDrive) {
    hw.motors.apply(drive);
    hw.buzzer.set_low();
    for servo in &mut hw.servos {
        servo.set_low();
    }
}

async fn enter(hw: &mut SelfTestHardware<'_, '_>, step: Step) {
    make_safe(hw, WheelDrive::Brake);
    // Start from the current counts, and ignore bytes received before the step.
    hw.encoders.delta();
    drain(hw.bluetooth).await;
    drain(hw.usart3).await;
    if step.number() == 4 {
        // Initialisation takes longer than the watchdog allows without petting.
        let pet = async {
            loop {
                hw.watchdog.pet();
                Timer::after(TICK).await;
            }
        };
        if let Either::First(Err(error)) = select(hw.imu.init(), pet).await {
            warn!("IMU init failed: {}", error);
        }
    }
}

fn leave(step: Step, progress: &Progress) {
    if step.number() == 3 {
        let [a, b, c] = progress.peak_m_s;
        info!("peak wheel speeds in m/s: A {}, B {}, C {}", a, b, c);
    }
}

async fn drain(uart: &mut BufferedUart<'_>) {
    let mut scratch = [0; 16];
    while matches!(uart.read_ready(), Ok(true)) {
        if uart.read(&mut scratch).await.is_err() {
            break;
        }
    }
}

/// Advances the step by one tick and returns new screen data, if any.
async fn run_step(
    hw: &mut SelfTestHardware<'_, '_>,
    step: Step,
    progress: &mut Progress,
    refresh: bool,
) -> Option<SelfTestData> {
    match step.number() {
        1 => Some(SelfTestData::Potentiometer(
            hw.adc
                .blocking_read(hw.potentiometer_pin, SampleTime::CYCLES480),
        )),
        3 => Some(SelfTestData::Motors(drive_motors(hw, progress))),
        5 if refresh => Some(SelfTestData::Imu(hw.imu.read().await.ok())),
        7..=12 => {
            let index = usize::from(step.number() - 7);
            sweep_servo(&mut hw.servos[index], progress).await;
            Some(SelfTestData::ServoPulseUs(progress.pulse_us))
        }
        14 => {
            let on = (progress.ticks / BUZZER_TICKS).is_multiple_of(2);
            progress.ticks += 1;
            hw.buzzer.set_level(on.into());
            Some(SelfTestData::Buzzer(on))
        }
        15 => Some(SelfTestData::EnableSwitch(hw.enable_switch.is_high())),
        17 => {
            let mut bytes = [0; 16];
            if matches!(hw.bluetooth.read_ready(), Ok(true))
                && let Ok(len) = hw.bluetooth.read(&mut bytes).await
                && let Some(label) = bytes[..len].iter().rev().find_map(|&b| bluetooth_label(b))
            {
                progress.label = label;
            }
            Some(SelfTestData::Bluetooth(progress.label))
        }
        19 => {
            echo(hw.usart3, progress).await;
            None
        }
        _ => None,
    }
}

/// Runs the wheels open loop, forward and then backward, and records their peak speeds.
fn drive_motors(hw: &mut SelfTestHardware<'_, '_>, progress: &mut Progress) -> MotorCheck {
    let delta = hw.encoders.delta();
    let speeds_m_s = delta.map(|d| f32::from(d) * METERS_PER_COUNT / CONTROL_PERIOD_S);
    let blocked = if !hw.enable_switch.is_high() {
        Some(MotorCheck::SwitchOff)
    } else if read_battery_mv(hw.adc, hw.battery_pin) < MIN_BATTERY_MV {
        Some(MotorCheck::LowBattery)
    } else {
        None
    };
    if let Some(blocked) = blocked {
        hw.motors.apply(WheelDrive::Brake);
        // The sequence starts over once the condition is gone.
        progress.ticks = 0;
        progress.duty = 0;
        return blocked;
    }

    for (peak, speed) in progress.peak_m_s.iter_mut().zip(speeds_m_s) {
        *peak = peak.max(speed.abs());
    }
    let target = if progress.ticks < FORWARD_TICKS {
        Some(MAX_DUTY as i16)
    } else if progress.ticks < FORWARD_TICKS + BACKWARD_TICKS {
        Some(-(MAX_DUTY as i16))
    } else {
        None
    };
    match target {
        Some(target) => {
            progress.duty += (target - progress.duty).clamp(-DUTY_SLEW, DUTY_SLEW);
            hw.motors.apply(WheelDrive::Duty([progress.duty; 3]));
            progress.ticks += 1;
        }
        None => hw.motors.apply(WheelDrive::Brake),
    }
    MotorCheck::Running(speeds_m_s)
}

/// Emits one pulse; the width sweeps up and down once, then stays at the minimum.
async fn sweep_servo(servo: &mut Output<'_>, progress: &mut Progress) {
    if !progress.swept {
        if progress.falling {
            progress.pulse_us -= SERVO_STEP_US;
            progress.swept = progress.pulse_us <= SERVO_MIN_US;
        } else {
            progress.pulse_us += SERVO_STEP_US;
            progress.falling = progress.pulse_us >= SERVO_MAX_US;
        }
    }
    servo.set_high();
    Timer::after_micros(progress.pulse_us.into()).await;
    servo.set_low();
}

/// Collects bytes until `#` and sends them back.
async fn echo(uart: &mut BufferedUart<'_>, progress: &mut Progress) {
    let mut byte = [0];
    while matches!(uart.read_ready(), Ok(true)) && uart.read(&mut byte).await.is_ok() {
        let end = byte[0] == b'#';
        if !end {
            progress.echo[progress.echo_len] = byte[0];
            progress.echo_len += 1;
        }
        if end || progress.echo_len == ECHO_CAPACITY {
            // A failed echo shows up on the host.
            let _ = uart.write_all(&progress.echo[..progress.echo_len]).await;
            let _ = uart.write_all(b"\r\n").await;
            progress.echo_len = 0;
        }
    }
}
