#![no_std]
#![no_main]

mod bluetooth;
mod board;
mod can;
mod control;
mod encoders;
mod imu;
mod indicators;
mod link;
mod motors;
mod oled;
mod power;
mod ps2;
mod rc;
mod selftest;
mod state;

use defmt::{info, unwrap};
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::adc::Adc;
use embassy_stm32::can::Can;
use embassy_stm32::gpio::{Input, Level, Output, Pull, Speed};
use embassy_stm32::interrupt::{self, InterruptExt, Priority};
use embassy_stm32::rcc;
use embassy_stm32::wdg::IndependentWatchdog;
use panic_probe as _;
use r550_core::arbiter::Source;

use crate::board::{Irqs, buffered_uart};
use crate::encoders::Encoders;
use crate::imu::Mpu6050;
use crate::motors::Motors;
use crate::oled::Oled;
use crate::ps2::Ps2Bus;
use crate::selftest::SelfTestHardware;

/// The control loop pets the watchdog every 10 ms.
const WATCHDOG_TIMEOUT_US: u32 = 100_000;

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    info!("sysclk: {}", rcc::clocks(&p.RCC).sys.to_hertz());

    let mut motors = Motors::new(
        p.TIM1, p.TIM9, p.TIM10, p.TIM11, p.PB8, p.PB9, p.PE5, p.PE6, p.PE11, p.PE9, p.PE14, p.PE13,
    );
    let mut encoders = Encoders::new(
        p.TIM2, p.PA15, p.PB3, p.TIM3, p.PB4, p.PB5, p.TIM4, p.PB6, p.PB7,
    );
    let enable_switch = Input::new(p.PD3, Pull::Up);
    let button = Input::new(p.PE0, Pull::Up);
    let led = Output::new(p.PA12, Level::Low, Speed::Low);
    // Only sounds with the H1-2 to H1-4 jumper fitted.
    let mut buzzer = Output::new(p.PA8, Level::Low, Speed::Low);
    let mut adc = Adc::new(p.ADC1);
    let mut battery_pin = p.PB0;
    let mut potentiometer_pin = p.PB1;
    let mut imu = Mpu6050::new(p.I2C2, p.PB10, p.PB11, p.DMA1_CH7, p.DMA1_CH2);
    let mut usart3 = buffered_uart!(p.USART3, rx: p.PD9, tx: p.PD8, baud: 115_200);
    let usart1 = buffered_uart!(p.USART1, rx: p.PA10, tx: p.PA9, baud: 115_200);
    let uart5 = buffered_uart!(p.UART5, rx: p.PD2, tx: p.PC12, baud: 115_200);
    let can = Can::new(p.CAN1, p.PD0, p.PD1, Irqs);
    let mut usart2 = buffered_uart!(p.USART2, rx: p.PD6, tx: p.PD5, baud: 9_600);
    let ps2 = Ps2Bus::new(p.PE8, p.PE10, p.PE12, p.PE15);
    let mut oled = Oled::new(p.PD14, p.PD13, p.PD12, p.PD11);
    oled.init().await;

    // A panic or a hang ends in a watchdog reset, which stops the PWM outputs. The watchdog is
    // deliberately not frozen while debugging: a halted core would leave the motors running, so
    // a breakpoint resets the MCU.
    let mut watchdog = IndependentWatchdog::new(p.IWDG, WATCHDOG_TIMEOUT_US);
    watchdog.unleash();

    let mut pc6 = p.PC6;
    let mut pc7 = p.PC7;
    let mut pc8 = p.PC8;
    let mut pc9 = p.PC9;
    if button.is_low() {
        selftest::run(SelfTestHardware {
            motors: &mut motors,
            encoders: &mut encoders,
            adc: &mut adc,
            battery_pin: &mut battery_pin,
            potentiometer_pin: &mut potentiometer_pin,
            imu: &mut imu,
            oled: &mut oled,
            buzzer: &mut buzzer,
            button: &button,
            enable_switch: &enable_switch,
            bluetooth: &mut usart2,
            usart3: &mut usart3,
            servos: [
                Output::new(p.PB15, Level::Low, Speed::Low),
                Output::new(p.PB14, Level::Low, Speed::Low),
                Output::new(pc9.reborrow(), Level::Low, Speed::Low),
                Output::new(pc8.reborrow(), Level::Low, Speed::Low),
                Output::new(pc7.reborrow(), Level::Low, Speed::Low),
                Output::new(pc6.reborrow(), Level::Low, Speed::Low),
            ],
            watchdog: &mut watchdog,
        })
        .await;
    }

    interrupt::UART4.set_priority(Priority::P6);
    let high_priority = control::EXECUTOR.start(interrupt::UART4);
    high_priority.spawn(unwrap!(control::control_task(
        motors,
        encoders,
        enable_switch,
        watchdog
    )));
    high_priority.spawn(unwrap!(imu::imu_task(imu)));

    spawner.spawn(unwrap!(power::power_task(adc, battery_pin, buzzer)));
    spawner.spawn(unwrap!(indicators::button_task(button)));
    spawner.spawn(unwrap!(indicators::led_task(led)));
    for (uart, source) in [
        (usart3, Source::Usart3),
        (usart1, Source::Usart1),
        (uart5, Source::Uart5),
    ] {
        let (tx, rx) = uart.split();
        spawner.spawn(unwrap!(link::link_rx_task(rx, source)));
        spawner.spawn(unwrap!(link::link_tx_task(tx)));
    }
    spawner.spawn(unwrap!(can::can_task(can)));
    let (tx, rx) = usart2.split();
    spawner.spawn(unwrap!(bluetooth::bluetooth_rx_task(rx)));
    spawner.spawn(unwrap!(bluetooth::bluetooth_tx_task(tx)));
    spawner.spawn(unwrap!(ps2::ps2_task(ps2)));
    rc::start(p.TIM8, pc6, pc7, pc8, pc9);
    spawner.spawn(unwrap!(rc::rc_task()));
    spawner.spawn(unwrap!(oled::ui_task(oled)));
}
