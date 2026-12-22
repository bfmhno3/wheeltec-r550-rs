//! Quadrature encoders of wheels A, B and C.

use embassy_stm32::Peri;
use embassy_stm32::gpio::Pull;
use embassy_stm32::peripherals::{PA15, PB3, PB4, PB5, PB6, PB7, TIM2, TIM3, TIM4};
use embassy_stm32::timer::qei::{Config, Qei};

pub struct Encoders<'d> {
    a: Qei<'d, TIM2>,
    b: Qei<'d, TIM3>,
    c: Qei<'d, TIM4>,
    previous: [u16; 3],
}

impl<'d> Encoders<'d> {
    #[expect(clippy::too_many_arguments, reason = "one argument per peripheral")]
    pub fn new(
        tim2: Peri<'d, TIM2>,
        a1: Peri<'d, PA15>,
        a2: Peri<'d, PB3>,
        tim3: Peri<'d, TIM3>,
        b1: Peri<'d, PB4>,
        b2: Peri<'d, PB5>,
        tim4: Peri<'d, TIM4>,
        c1: Peri<'d, PB6>,
        c2: Peri<'d, PB7>,
    ) -> Self {
        let config = Config {
            ch1_pull: Pull::Up,
            ch2_pull: Pull::Up,
            ..Config::default()
        };
        let mut encoders = Self {
            a: Qei::new(tim2, a1, a2, config),
            b: Qei::new(tim3, b1, b2, config),
            c: Qei::new(tim4, c1, c2, config),
            previous: [0; 3],
        };
        encoders.previous = encoders.counts();
        encoders
    }

    fn counts(&self) -> [u16; 3] {
        [self.a.count(), self.b.count(), self.c.count()]
    }

    /// Counts since the previous call, positive for positive wheel rotation.
    pub fn delta(&mut self) -> [i16; 3] {
        // The counters are never reset, so no edge is lost.
        let counts = self.counts();
        let delta =
            [0, 1, 2].map(|i| (counts[i].wrapping_sub(self.previous[i]) as i16).wrapping_neg());
        self.previous = counts;
        delta
    }
}
