//! C30D board bring-up.

use embassy_stm32::rcc::{
    AHBPrescaler, APBPrescaler, Hse, HseMode, Pll, PllMul, PllPDiv, PllPreDiv, PllSource, Sysclk,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Config, Peripherals, bind_interrupts, can, dma, i2c, peripherals, usart};

/// Starts the 8 MHz crystal and runs the core at 168 MHz (APB1 42 MHz, APB2 84 MHz).
pub fn init() -> Peripherals {
    let mut config = Config::default();
    config.rcc.hse = Some(Hse {
        freq: Hertz(8_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll_src = PllSource::HSE;
    // 8 MHz / 4 * 168 / 2 = 168 MHz.
    config.rcc.pll = Some(Pll {
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL168,
        divp: Some(PllPDiv::DIV2),
        divq: None,
        divr: None,
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.ahb_pre = AHBPrescaler::DIV1;
    config.rcc.apb1_pre = APBPrescaler::DIV4;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    embassy_stm32::init(config)
}

bind_interrupts!(pub struct Irqs {
    I2C2_EV => i2c::EventInterruptHandler<peripherals::I2C2>;
    I2C2_ER => i2c::ErrorInterruptHandler<peripherals::I2C2>;
    DMA1_STREAM7 => dma::InterruptHandler<peripherals::DMA1_CH7>;
    DMA1_STREAM2 => dma::InterruptHandler<peripherals::DMA1_CH2>;
    USART1 => usart::BufferedInterruptHandler<peripherals::USART1>;
    USART3 => usart::BufferedInterruptHandler<peripherals::USART3>;
    UART5 => usart::BufferedInterruptHandler<peripherals::UART5>;
    USART2 => usart::BufferedInterruptHandler<peripherals::USART2>;
    CAN1_TX => can::TxInterruptHandler<peripherals::CAN1>;
    CAN1_RX0 => can::Rx0InterruptHandler<peripherals::CAN1>;
    CAN1_RX1 => can::Rx1InterruptHandler<peripherals::CAN1>;
    CAN1_SCE => can::SceInterruptHandler<peripherals::CAN1>;
});

/// Opens a [`BufferedUart`](embassy_stm32::usart::BufferedUart) with 8N1 framing. Each use gets
/// its own static buffers, so it must be executed only once.
macro_rules! buffered_uart {
    ($peripheral:expr, rx: $rx:expr, tx: $tx:expr, baud: $baud:expr) => {{
        static TX: static_cell::StaticCell<[u8; 256]> = static_cell::StaticCell::new();
        static RX: static_cell::StaticCell<[u8; 128]> = static_cell::StaticCell::new();
        let mut config = embassy_stm32::usart::Config::default();
        config.baudrate = $baud;
        defmt::unwrap!(embassy_stm32::usart::BufferedUart::new(
            $peripheral,
            $rx,
            $tx,
            TX.init([0; 256]),
            RX.init([0; 128]),
            $crate::board::Irqs,
            config,
        ))
    }};
}
pub(crate) use buffered_uart;
