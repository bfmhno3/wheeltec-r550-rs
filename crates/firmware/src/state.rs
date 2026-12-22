//! Data shared between tasks. No lock is held across an `.await`.

use core::cell::{Cell, RefCell};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use r550_core::arbiter::{Arbiter, Source};
use r550_core::battery::BatteryStatus;
use r550_core::chassis::ChassisOutput;
use r550_core::kinematics::BodyVelocity;
use r550_core::manual::ManualSettings;

/// What the control loop saw in its latest period.
#[derive(Clone, Copy)]
pub struct ControlSnapshot {
    pub output: ChassisOutput,
}

/// The state of the IMU.
#[derive(Clone, Copy)]
pub struct ImuSnapshot {
    pub calibrating: bool,
    pub fault: bool,
}

#[derive(Clone, Copy)]
pub struct BatterySnapshot {
    pub status: BatteryStatus,
}

/// A value written by one task and read by others.
pub struct Shared<T: Copy>(Mutex<CriticalSectionRawMutex, Cell<T>>);

impl<T: Copy> Shared<T> {
    const fn new(value: T) -> Self {
        Self(Mutex::new(Cell::new(value)))
    }

    pub fn get(&self) -> T {
        self.0.lock(Cell::get)
    }

    pub fn set(&self, value: T) {
        self.0.lock(|cell| cell.set(value));
    }
}

static COMMANDS: Mutex<CriticalSectionRawMutex, RefCell<Arbiter>> =
    Mutex::new(RefCell::new(Arbiter::new()));

pub static SETTINGS: Shared<ManualSettings> = Shared::new(ManualSettings::DEFAULT);

pub static CONTROL: Shared<ControlSnapshot> = Shared::new(ControlSnapshot {
    output: ChassisOutput::STOPPED,
});

pub static IMU: Shared<ImuSnapshot> = Shared::new(ImuSnapshot {
    calibrating: true,
    fault: false,
});

pub static BATTERY: Shared<BatterySnapshot> = Shared::new(BatterySnapshot {
    status: BatteryStatus::Cutoff,
});

/// Requests a new gyroscope calibration.
pub static CALIBRATE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The command in control right now.
pub fn select_command() -> Option<(Source, BodyVelocity)> {
    let now_us = Instant::now().as_micros();
    COMMANDS.lock(|arbiter| arbiter.borrow().select(now_us))
}
