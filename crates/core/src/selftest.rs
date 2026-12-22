//! The steps of the power-on self-test.

use crate::imu::RawImu;

const LAST_STEP: u8 = 20;
/// Servo connectors in the order they are exercised, from step 7.
const SERVO_CONNECTORS: [u8; 6] = [7, 6, 5, 4, 2, 1];

/// One button click advances one step.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Step(u8);

impl Step {
    pub const FIRST: Self = Self(0);

    pub fn number(self) -> u8 {
        self.0
    }

    /// `None` after the last step.
    pub fn next(self) -> Option<Self> {
        (self.0 < LAST_STEP).then(|| Self(self.0 + 1))
    }

    /// The tested item, 0 (introduction) to 8.
    pub fn item(self) -> u8 {
        match self.0 {
            0 => 0,
            1 => 1,
            2 | 3 => 2,
            4 | 5 => 3,
            6..=12 => 4,
            13 | 14 => 5,
            15 => 6,
            16 | 17 => 7,
            _ => 8,
        }
    }

    /// The connector number (J1 to J7) of the servo driven in this step.
    pub fn servo_connector(self) -> Option<u8> {
        SERVO_CONNECTORS
            .get(usize::from(self.0.checked_sub(7)?))
            .copied()
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MotorCheck {
    /// Measured speeds of wheels A, B and C.
    Running([f32; 3]),
    SwitchOff,
    LowBattery,
}

/// Live values shown below the title of a step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SelfTestData {
    None,
    /// Raw 12-bit ADC value.
    Potentiometer(u16),
    Motors(MotorCheck),
    /// `None` when the IMU cannot be read.
    Imu(Option<RawImu>),
    ServoPulseUs(u16),
    Buzzer(bool),
    EnableSwitch(bool),
    /// See [`bluetooth_label`].
    Bluetooth(&'static str),
}

/// The name of a key of the app's direction pad.
pub fn bluetooth_label(byte: u8) -> Option<&'static str> {
    match byte {
        b'A' => Some("FORWARD"),
        b'C' => Some("RIGHT"),
        b'E' => Some("BACK"),
        b'G' => Some("LEFT"),
        b'Z' => Some("STOP"),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn walks_all_steps() {
        let mut step = Step::FIRST;
        let mut connectors = [0; 6];
        let mut servos = 0;
        while let Some(next) = step.next() {
            assert!(next.item() >= step.item());
            step = next;
            if let Some(connector) = step.servo_connector() {
                connectors[servos] = connector;
                servos += 1;
            }
        }
        assert_eq!((step.number(), step.item()), (20, 8));
        assert_eq!(connectors, SERVO_CONNECTORS);
    }
}
