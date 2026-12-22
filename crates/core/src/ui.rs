//! Screen layouts: six rows of 21 characters.

use embedded_graphics::Drawable;
use embedded_graphics::geometry::{Point, Size};
use embedded_graphics::mono_font::MonoTextStyle;
use embedded_graphics::mono_font::ascii::FONT_6X10;
use embedded_graphics::pixelcolor::BinaryColor;
use embedded_graphics::primitives::{Primitive, PrimitiveStyle, Rectangle};
use embedded_graphics::text::{Baseline, Text};

use crate::arbiter::Source;
use crate::chassis::MotionState;
use crate::display::FrameBuffer;
use crate::selftest::{MotorCheck, SelfTestData, Step};
use crate::text::Line;

const ROWS: usize = 6;
const ROW_HEIGHT: i32 = 10;
const BAR_FULL_SCALE: u32 = 4_095;
const BAR_WIDTH: u32 = 120;

type Rows = [Line<32>; ROWS];

#[derive(Clone, Copy, Debug, Default)]
pub struct StatusView {
    pub gyro_z_rad_s: f32,
    pub target_m_s: [f32; 3],
    pub measured_m_s: [f32; 3],
    /// Measured rotation of the chassis.
    pub wz_rad_s: f32,
    pub source: Option<Source>,
    pub state: MotionState,
    pub battery_mv: u16,
}

#[derive(Clone, Copy, Debug)]
pub struct SelfTestView {
    pub step: Step,
    pub data: SelfTestData,
}

pub fn draw_status(buffer: &mut FrameBuffer, view: &StatusView) {
    buffer.clear();
    draw_rows(buffer, &status_rows(view));
}

pub fn draw_self_test(buffer: &mut FrameBuffer, view: &SelfTestView) {
    buffer.clear();
    draw_rows(buffer, &self_test_rows(view));
    if let SelfTestData::Potentiometer(raw) = view.data {
        let width = u32::from(raw).min(BAR_FULL_SCALE) * BAR_WIDTH / BAR_FULL_SCALE;
        let Ok(()) = Rectangle::new(Point::new(0, 3 * ROW_HEIGHT), Size::new(width, 8))
            .into_styled(PrimitiveStyle::with_fill(BinaryColor::On))
            .draw(buffer);
    }
}

fn draw_rows(buffer: &mut FrameBuffer, rows: &Rows) {
    let style = MonoTextStyle::new(&FONT_6X10, BinaryColor::On);
    for (row, y) in rows.iter().zip((0..).step_by(ROW_HEIGHT as usize)) {
        let Ok(_) =
            Text::with_baseline(row.as_str(), Point::new(0, y), style, Baseline::Top).draw(buffer);
    }
}

fn milli(value: f32) -> i32 {
    (value * 1_000.0) as i32
}

fn status_rows(view: &StatusView) -> Rows {
    let mut rows = Rows::default();
    rows[0]
        .push_str("OMNI GZ ")
        .push_int(view.gyro_z_rad_s.to_degrees() as i32)
        .push_str(" dps");
    for (i, name) in ["A", "B", "C"].into_iter().enumerate() {
        rows[i + 1]
            .push_str(name)
            .push_int_padded(milli(view.target_m_s[i]), 6)
            .push_int_padded(milli(view.measured_m_s[i]), 6)
            .push_str(" mm/s");
    }
    rows[4]
        .push_str("WZ ")
        .push_int(milli(view.wz_rad_s))
        .push_str(" mrad/s");

    let source = match view.source {
        Some(Source::Ps2) => "PS2",
        Some(Source::Rc) => "RC",
        Some(Source::Bluetooth) => "BT",
        Some(Source::Usart3) => "ROS",
        Some(Source::Usart1) => "UART1",
        Some(Source::Uart5) => "UART5",
        Some(Source::Can) => "CAN",
        None => "----",
    };
    let state = match view.state {
        MotionState::Idle | MotionState::Driving => "ON",
        MotionState::SwitchOff => "OFF",
        MotionState::Stalled => "STALL",
        MotionState::LowBattery => "LOWV",
        MotionState::Calibrating => "CAL",
    };
    let centivolts = i32::from(view.battery_mv / 10);
    rows[5]
        .push_str(source)
        .push_str(" ")
        .push_str(state)
        .push_str(" ")
        .push_int(centivolts / 100)
        .push_str(".")
        .push_int(centivolts / 10 % 10)
        .push_int(centivolts % 10)
        .push_str("V");
    rows
}

fn on_off(on: bool) -> &'static str {
    if on { "ON" } else { "OFF" }
}

fn self_test_rows(view: &SelfTestView) -> Rows {
    let mut rows = Rows::default();
    let title = match view.step.number() {
        0 => "SELF TEST",
        1 => "POTENTIOMETER",
        2 | 3 => "LIFT THE WHEELS",
        4 | 5 => "IMU",
        6..=12 => "SERVOS",
        13 | 14 => "BUZZER",
        15 => "ENABLE SWITCH",
        16 | 17 => "BLUETOOTH",
        18 | 19 => "USART3 115200",
        _ => "DONE",
    };
    rows[0].push_str(title);
    match view.step.number() {
        0 => {
            rows[1].push_str("Read the manual");
        }
        18 | 19 => {
            rows[1].push_str("End data with #");
        }
        _ => {}
    }
    match view.data {
        SelfTestData::None => {}
        SelfTestData::Potentiometer(raw) => {
            rows[1].push_int(i32::from(raw));
        }
        SelfTestData::Motors(MotorCheck::Running(speeds_m_s)) => {
            for (i, name) in ["A", "B", "C"].into_iter().enumerate() {
                rows[i + 1]
                    .push_str(name)
                    .push_int_padded(milli(speeds_m_s[i]), 7)
                    .push_str(" mm/s");
            }
        }
        SelfTestData::Motors(MotorCheck::SwitchOff) => {
            rows[1].push_str("SWITCH OFF");
        }
        SelfTestData::Motors(MotorCheck::LowBattery) => {
            rows[1].push_str("LOW BATTERY");
        }
        SelfTestData::Imu(Some(sample)) => {
            rows[1].push_str("     GYRO  ACCEL");
            for (i, name) in ["X", "Y", "Z"].into_iter().enumerate() {
                rows[i + 2]
                    .push_str(name)
                    .push_int_padded(i32::from(sample.gyro[i]), 8)
                    .push_int_padded(i32::from(sample.accel[i]), 7);
            }
        }
        SelfTestData::Imu(None) => {
            rows[1].push_str("IMU FAULT");
        }
        SelfTestData::ServoPulseUs(pulse_us) => {
            if let Some(connector) = view.step.servo_connector() {
                rows[1]
                    .push_str("J")
                    .push_int(i32::from(connector))
                    .push_str(" ")
                    .push_int(i32::from(pulse_us))
                    .push_str(" us");
            }
        }
        SelfTestData::Buzzer(on) | SelfTestData::EnableSwitch(on) => {
            rows[1].push_str(on_off(on));
        }
        SelfTestData::Bluetooth(label) => {
            rows[1].push_str(label);
        }
    }
    rows[ROWS - 1]
        .push_str("NEXT:1x EXIT:2x   ")
        .push_int(i32::from(view.step.item()))
        .push_str("/8");
    rows
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::imu::RawImu;

    const COLUMNS: usize = 21;

    fn assert_fits(rows: &Rows) {
        for row in rows {
            assert!(row.as_str().len() <= COLUMNS, "{:?}", row.as_str());
        }
    }

    #[test]
    fn status_rows_fit_with_extreme_values() {
        let view = StatusView {
            gyro_z_rad_s: -100.0,
            target_m_s: [-20.0; 3],
            measured_m_s: [-20.0; 3],
            wz_rad_s: -200.0,
            source: Some(Source::Uart5),
            state: MotionState::Stalled,
            battery_mv: u16::MAX,
        };
        let rows = status_rows(&view);
        assert_fits(&rows);
        assert_eq!(rows[5].as_str(), "UART5 STALL 65.53V");
    }

    #[test]
    fn self_test_rows_fit() {
        let sample = RawImu {
            accel: [i16::MIN; 3],
            gyro: [i16::MIN; 3],
        };
        let mut step = Some(Step::FIRST);
        while let Some(current) = step {
            // Every kind of data a step can show.
            let data: &[SelfTestData] = match current.number() {
                1 => &[SelfTestData::Potentiometer(u16::MAX)],
                3 => &[
                    SelfTestData::Motors(MotorCheck::Running([-20.0; 3])),
                    SelfTestData::Motors(MotorCheck::LowBattery),
                ],
                5 => &[SelfTestData::Imu(Some(sample)), SelfTestData::Imu(None)],
                7..=12 => &[SelfTestData::ServoPulseUs(u16::MAX)],
                14 | 15 => &[SelfTestData::Buzzer(false)],
                17 => &[SelfTestData::Bluetooth("FORWARD")],
                _ => &[SelfTestData::None],
            };
            for &data in data {
                assert_fits(&self_test_rows(&SelfTestView {
                    step: current,
                    data,
                }));
            }
            step = current.next();
        }
    }

    #[test]
    fn draws_the_potentiometer_bar() {
        let mut buffer = FrameBuffer::new();
        draw_self_test(
            &mut buffer,
            &SelfTestView {
                step: Step::FIRST,
                data: SelfTestData::Potentiometer(4_095),
            },
        );
        // The bar starts at row 30, bit 6 of page 3.
        assert_ne!(buffer.pages()[3][119] & 0x40, 0);
        assert_eq!(buffer.pages()[3][120] & 0x40, 0);
    }
}
