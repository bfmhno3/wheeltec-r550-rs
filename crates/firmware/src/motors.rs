//! The AT8236 motor drivers of wheels A, B and C, driven by two PWM inputs each.

use embassy_stm32::Peri;
use embassy_stm32::gpio::{AfType, Flex, Level, Output, OutputType, Speed};
use embassy_stm32::peripherals::{
    PB8, PB9, PE5, PE6, PE9, PE11, PE13, PE14, TIM1, TIM9, TIM10, TIM11,
};
use embassy_stm32::time::Hertz;
use embassy_stm32::timer::Channel;
use embassy_stm32::timer::low_level::{CountingMode, OutputCompareMode, Timer};
use embassy_stm32::timer::simple_pwm::{PwmPin, SimplePwm};
use r550_core::chassis::WheelDrive;
use r550_core::speed_loop::PWM_PERIOD_COUNTS;

/// Electrical direction of each motor relative to positive wheel rotation.
const SIGNS: [i16; 3] = [-1, 1, -1];
const FREQUENCY: Hertz = Hertz(10_000);
/// Alternate function of TIM9, TIM10 and TIM11.
const AF_TIM9_TO_11: u8 = 3;

pub struct Motors<'d> {
    tim1: SimplePwm<'d, TIM1>,
    tim9: Timer<'d, TIM9>,
    tim10: Timer<'d, TIM10>,
    tim11: Timer<'d, TIM11>,
    _af_pins: [Flex<'d>; 4],
    /// Motor D is not fitted; its driver inputs stay low.
    _motor_d: [Output<'d>; 2],
}

impl<'d> Motors<'d> {
    /// Starts all PWM outputs coasting. Both timer clocks are 168 MHz.
    #[expect(clippy::too_many_arguments, reason = "one argument per peripheral")]
    pub fn new(
        tim1: Peri<'d, TIM1>,
        tim9: Peri<'d, TIM9>,
        tim10: Peri<'d, TIM10>,
        tim11: Peri<'d, TIM11>,
        a_first: Peri<'d, PB8>,
        a_second: Peri<'d, PB9>,
        b_first: Peri<'d, PE5>,
        b_second: Peri<'d, PE6>,
        c_first: Peri<'d, PE11>,
        c_second: Peri<'d, PE9>,
        d_first: Peri<'d, PE14>,
        d_second: Peri<'d, PE13>,
    ) -> Self {
        let mut tim1 = SimplePwm::new(
            tim1,
            Some(PwmPin::new(c_second, OutputType::PushPull)),
            Some(PwmPin::new(c_first, OutputType::PushPull)),
            None,
            None,
            FREQUENCY,
            CountingMode::EdgeAlignedUp,
        );
        tim1.ch1().enable();
        tim1.ch2().enable();

        let period = PWM_PERIOD_COUNTS - 1;
        let mode = OutputCompareMode::PwmMode1;

        let tim9 = Timer::new(tim9);
        let r = tim9.regs_2ch();
        r.arr().write(|w| w.set_arr(period));
        tim9.set_autoreload_preload(true);
        for channel in 0..2 {
            r.ccmr_output(0).modify(|w| {
                w.set_ocm(channel, mode.into());
                w.set_ocpe(channel, true);
            });
            r.ccr(channel).write(|w| w.set_ccr(0));
            r.ccer().modify(|w| w.set_cce(channel, true));
        }
        r.egr().write(|w| w.set_ug(true));
        r.cr1().modify(|w| w.set_cen(true));

        macro_rules! single_channel {
            ($tim:ident) => {{
                let timer = Timer::new($tim);
                let r = timer.regs_1ch();
                r.arr().write(|w| w.set_arr(period));
                timer.set_autoreload_preload(true);
                r.ccmr_output(0).modify(|w| {
                    w.set_ocm(0, mode.into());
                    w.set_ocpe(0, true);
                });
                r.ccr(0).write(|w| w.set_ccr(0));
                r.ccer().modify(|w| w.set_cce(0, true));
                r.egr().write(|w| w.set_ug(true));
                r.cr1().modify(|w| w.set_cen(true));
                timer
            }};
        }
        let tim10 = single_channel!(tim10);
        let tim11 = single_channel!(tim11);

        // The compare values are zero, so the pins stay low when they are connected.
        let af_pins = [
            Flex::new(a_first),
            Flex::new(a_second),
            Flex::new(b_first),
            Flex::new(b_second),
        ]
        .map(|mut pin| {
            pin.set_as_af_unchecked(
                AF_TIM9_TO_11,
                AfType::output(OutputType::PushPull, Speed::VeryHigh),
            );
            pin
        });

        Self {
            tim1,
            tim9,
            tim10,
            tim11,
            _af_pins: af_pins,
            _motor_d: [
                Output::new(d_first, Level::Low, Speed::Low),
                Output::new(d_second, Level::Low, Speed::Low),
            ],
        }
    }

    pub fn apply(&mut self, drive: WheelDrive) {
        let [a, b, c] = match drive {
            WheelDrive::Coast => [(0, 0); 3],
            WheelDrive::Brake => [(PWM_PERIOD_COUNTS, PWM_PERIOD_COUNTS); 3],
            WheelDrive::Duty(duty) => [0, 1, 2].map(|i| compare_values(duty[i] * SIGNS[i])),
        };
        self.set_a(a);
        self.set_b(b);
        self.set_c(c);
    }

    fn set_a(&mut self, (first, second): (u16, u16)) {
        self.tim10.regs_1ch().ccr(0).write(|w| w.set_ccr(first));
        self.tim11.regs_1ch().ccr(0).write(|w| w.set_ccr(second));
    }

    fn set_b(&mut self, (first, second): (u16, u16)) {
        let r = self.tim9.regs_2ch();
        r.ccr(0).write(|w| w.set_ccr(first));
        r.ccr(1).write(|w| w.set_ccr(second));
    }

    fn set_c(&mut self, (first, second): (u16, u16)) {
        self.tim1.channel(Channel::Ch2).set_duty_cycle(first.into());
        self.tim1
            .channel(Channel::Ch1)
            .set_duty_cycle(second.into());
    }
}

/// Compare values of the two driver inputs for a slow decay duty.
fn compare_values(duty: i16) -> (u16, u16) {
    let drive_level = PWM_PERIOD_COUNTS.saturating_sub(duty.unsigned_abs());
    if duty >= 0 {
        (drive_level, PWM_PERIOD_COUNTS)
    } else {
        (PWM_PERIOD_COUNTS, drive_level)
    }
}
