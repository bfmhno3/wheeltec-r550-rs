//! The SSD1306 display, bit-banged, and the status screen.

use cortex_m::asm::delay;
use embassy_futures::yield_now;
use embassy_stm32::Peri;
use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::peripherals::{PD11, PD12, PD13, PD14};
use embassy_time::{Duration, Ticker, Timer};
use r550_core::display::FrameBuffer;
use r550_core::ui::{StatusView, draw_status};

use crate::state::{BATTERY, CONTROL, IMU};

/// Core cycles after each clock edge.
const EDGE_CYCLES: u32 = 8;
/// Display off, clock, multiplexing, offset, charge pump, page addressing, orientation,
/// COM pins, contrast, timing, and display on.
const INIT_COMMANDS: [u8; 25] = [
    0xAE, 0xD5, 0x50, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
    0x81, 0xEF, 0xD9, 0xF1, 0xDB, 0x30, 0xA4, 0xA6, 0xAF,
];

pub struct Oled<'d> {
    sclk: Output<'d>,
    sdin: Output<'d>,
    rst: Output<'d>,
    dc: Output<'d>,
}

impl<'d> Oled<'d> {
    pub fn new(
        sclk: Peri<'d, PD14>,
        sdin: Peri<'d, PD13>,
        rst: Peri<'d, PD12>,
        dc: Peri<'d, PD11>,
    ) -> Self {
        Self {
            sclk: Output::new(sclk, Level::High, Speed::Medium),
            sdin: Output::new(sdin, Level::Low, Speed::Medium),
            rst: Output::new(rst, Level::High, Speed::Low),
            dc: Output::new(dc, Level::Low, Speed::Medium),
        }
    }

    /// Resets and configures the controller. The screen content is undefined until a flush.
    pub async fn init(&mut self) {
        self.rst.set_low();
        Timer::after_millis(100).await;
        self.rst.set_high();
        self.commands(&INIT_COMMANDS);
    }

    /// Writes the whole buffer, letting other tasks run between pages.
    pub async fn flush(&mut self, buffer: &FrameBuffer) {
        for (page, columns) in (0xB0..).zip(buffer.pages()) {
            self.commands(&[page, 0x00, 0x10]);
            self.dc.set_high();
            for &byte in columns {
                self.write(byte);
            }
            yield_now().await;
        }
    }

    fn commands(&mut self, commands: &[u8]) {
        self.dc.set_low();
        for &command in commands {
            self.write(command);
        }
    }

    /// Shifts out one byte, most significant bit first.
    fn write(&mut self, byte: u8) {
        for bit in (0..8).rev() {
            self.sclk.set_low();
            self.sdin.set_level((byte & (1 << bit) != 0).into());
            delay(EDGE_CYCLES);
            self.sclk.set_high();
            delay(EDGE_CYCLES);
        }
    }
}

#[embassy_executor::task]
pub async fn ui_task(mut oled: Oled<'static>) {
    let mut buffer = FrameBuffer::new();
    let mut ticker = Ticker::every(Duration::from_hz(10));
    loop {
        ticker.next().await;
        let control = CONTROL.get();
        draw_status(
            &mut buffer,
            &StatusView {
                gyro_z_rad_s: IMU.get().gyro_rad_s[2],
                target_m_s: control.output.target_m_s,
                measured_m_s: control.output.measured_m_s,
                wz_rad_s: control.output.velocity.wz_rad_s,
                source: control.source,
                state: control.output.state,
                battery_mv: BATTERY.get().mv,
            },
        );
        oled.flush(&buffer).await;
    }
}
