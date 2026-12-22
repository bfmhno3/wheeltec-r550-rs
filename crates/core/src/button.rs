//! Single and double click detection for the user button.

/// Updates within which a second press makes a double click.
const DOUBLE_CLICK_TICKS: u8 = 50;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Click {
    Single,
    Double,
}

/// Call [`ClickDetector::update`] at 100 Hz.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClickDetector {
    was_pressed: bool,
    /// Updates since the first press.
    window: Option<u8>,
}

impl ClickDetector {
    pub const fn new() -> Self {
        Self {
            was_pressed: false,
            window: None,
        }
    }

    /// A press held past the double click window gives nothing.
    pub fn update(&mut self, pressed: bool) -> Option<Click> {
        let press_edge = pressed && !self.was_pressed;
        self.was_pressed = pressed;
        let Some(ticks) = self.window else {
            self.window = press_edge.then_some(0);
            return None;
        };
        let ticks = ticks + 1;
        if press_edge {
            self.window = None;
            return Some(Click::Double);
        }
        if ticks < DOUBLE_CLICK_TICKS {
            self.window = Some(ticks);
            return None;
        }
        self.window = None;
        (!pressed).then_some(Click::Single)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn clicks(pattern: &[(bool, usize)]) -> (usize, usize) {
        let mut detector = ClickDetector::new();
        let mut count = (0, 0);
        for &(pressed, ticks) in pattern {
            for _ in 0..ticks {
                match detector.update(pressed) {
                    Some(Click::Single) => count.0 += 1,
                    Some(Click::Double) => count.1 += 1,
                    None => {}
                }
            }
        }
        count
    }

    #[test]
    fn click_timing() {
        assert_eq!(clicks(&[(true, 10), (false, 100)]), (1, 0));
        assert_eq!(
            clicks(&[(true, 10), (false, 30), (true, 10), (false, 100)]),
            (0, 1)
        );
        assert_eq!(
            clicks(&[(true, 10), (false, 60), (true, 10), (false, 100)]),
            (2, 0)
        );
        assert_eq!(clicks(&[(true, 200), (false, 100)]), (0, 0));
    }
}
