//! Frame buffer of the 128x64 monochrome display.

use core::convert::Infallible;

use embedded_graphics::Pixel;
use embedded_graphics::draw_target::DrawTarget;
use embedded_graphics::geometry::{OriginDimensions, Size};
use embedded_graphics::pixelcolor::BinaryColor;

pub const WIDTH: usize = 128;
pub const HEIGHT: usize = 64;
/// A page is a band of eight pixel rows.
pub const PAGES: usize = HEIGHT / 8;

/// Page-major pixels, bit 0 on top, as the SSD1306 stores them.
#[derive(Clone)]
pub struct FrameBuffer {
    pages: [[u8; WIDTH]; PAGES],
}

impl Default for FrameBuffer {
    fn default() -> Self {
        Self::new()
    }
}

impl FrameBuffer {
    pub const fn new() -> Self {
        Self {
            pages: [[0; WIDTH]; PAGES],
        }
    }

    pub fn clear(&mut self) {
        self.pages = [[0; WIDTH]; PAGES];
    }

    pub fn pages(&self) -> &[[u8; WIDTH]; PAGES] {
        &self.pages
    }
}

impl OriginDimensions for FrameBuffer {
    fn size(&self) -> Size {
        Size::new(WIDTH as u32, HEIGHT as u32)
    }
}

impl DrawTarget for FrameBuffer {
    type Color = BinaryColor;
    type Error = Infallible;

    fn draw_iter<I>(&mut self, pixels: I) -> Result<(), Self::Error>
    where
        I: IntoIterator<Item = Pixel<Self::Color>>,
    {
        for Pixel(point, color) in pixels {
            let (Ok(x), Ok(y)) = (usize::try_from(point.x), usize::try_from(point.y)) else {
                continue;
            };
            if x >= WIDTH || y >= HEIGHT {
                continue;
            }
            let bit = 1 << (y % 8);
            if color.is_on() {
                self.pages[y / 8][x] |= bit;
            } else {
                self.pages[y / 8][x] &= !bit;
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use embedded_graphics::geometry::Point;

    use super::*;

    fn draw(buffer: &mut FrameBuffer, x: i32, y: i32) {
        let Ok(()) = buffer.draw_iter([Pixel(Point::new(x, y), BinaryColor::On)]);
    }

    #[test]
    fn maps_corners_to_pages_and_bits() {
        let mut buffer = FrameBuffer::new();
        draw(&mut buffer, 0, 0);
        draw(&mut buffer, 127, 0);
        draw(&mut buffer, 0, 63);
        draw(&mut buffer, 127, 63);
        assert_eq!(buffer.pages[0][0], 0x01);
        assert_eq!(buffer.pages[0][127], 0x01);
        assert_eq!(buffer.pages[7][0], 0x80);
        assert_eq!(buffer.pages[7][127], 0x80);
    }

    #[test]
    fn ignores_pixels_outside() {
        let mut buffer = FrameBuffer::new();
        for (x, y) in [(-1, 0), (0, -1), (128, 0), (0, 64), (i32::MAX, i32::MIN)] {
            draw(&mut buffer, x, y);
        }
        assert!(buffer.pages.iter().flatten().all(|&byte| byte == 0));
    }
}
