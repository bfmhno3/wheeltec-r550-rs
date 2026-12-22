#![no_std]
#![no_main]

mod board;
mod control;
mod encoders;
mod imu;
mod indicators;
mod motors;
mod power;
mod state;

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::adc::Adc;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::rcc;
use embassy_stm32::wdg::IndependentWatchdog;
use panic_probe as _;

use crate::encoders::Encoders;
use crate::imu::Mpu6050;
use crate::motors::Motors;

/// The control loop pets the watchdog every 10 ms.
const WATCHDOG_TIMEOUT_US: u32 = 100_000;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    info!("sysclk: {}", rcc::clocks(&p.RCC).sys.to_hertz());

    let motors = Motors::new(
        p.TIM1, p.TIM9, p.TIM10, p.TIM11, p.PB8, p.PB9, p.PE5, p.PE6, p.PE11, p.PE9, p.PE14, p.PE13,
    );
    let encoders = Encoders::new(
        p.TIM2, p.PA15, p.PB3, p.TIM3, p.PB4, p.PB5, p.TIM4, p.PB6, p.PB7,
    );
    let enable_switch = Input::new(p.PD3, Pull::Up);
    let button = Input::new(p.PE0, Pull::Up);
    let led = Output::new(p.PA12, Level::Low, Speed::Low);
    // Only sounds with the H1-2 to H1-4 jumper fitted.
    let buzzer = Output::new(p.PA8, Level::Low, Speed::Low);
    let adc = Adc::new(p.ADC1);
    let imu = Mpu6050::new(p.I2C2, p.PB10, p.PB11, p.DMA1_CH7, p.DMA1_CH2);

    // A panic or a hang ends in a watchdog reset, which stops the PWM outputs. The watchdog is
    // deliberately not frozen while debugging: a halted core would leave the motors running, so
    // a breakpoint resets the MCU.
    let mut watchdog = IndependentWatchdog::new(p.IWDG, WATCHDOG_TIMEOUT_US);
    watchdog.unleash();

    interrupt::UART4.set_priority(Priority::P6);
    let high_priority = control::EXECUTOR.start(interrupt::UART4);
    high_priority.spawn(unwrap!(control::control_task(
        motors,
        encoders,
        enable_switch,
        watchdog
    )));
    high_priority.spawn(unwrap!(imu::imu_task(imu)));

    spawner.spawn(unwrap!(power::power_task(adc, p.PB0, buzzer)));
    spawner.spawn(unwrap!(indicators::button_task(button)));
    spawner.spawn(unwrap!(indicators::led_task(led)));
}
