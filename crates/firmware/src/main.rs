#![no_std]
#![no_main]

mod board;

use defmt::info;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::rcc;
use embassy_time::Timer;
use panic_probe as _;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = board::init();
    info!("sysclk: {}", rcc::clocks(&p.RCC).sys.to_hertz());

    let mut led = Output::new(p.PA12, Level::Low, Speed::Low);
    loop {
        led.toggle();
        info!("heartbeat");
        Timer::after_millis(500).await;
    }
}
