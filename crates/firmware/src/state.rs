//! Data shared between tasks. No lock is held across an `.await`.

use core::cell::{Cell, RefCell};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use r550_core::arbiter::{Arbiter, Source};
use r550_core::battery::BatteryStatus;
use r550_core::chassis::ChassisOutput;
use r550_core::manual::ManualSettings;
use r550_core::motion::MotionCommand;
use r550_core::odometry::Odometry;
use r550_core::ps2::PadState;

/// What the control loop saw in its latest period.
#[derive(Clone, Copy)]
pub struct ControlSnapshot {
    /// Time since boot.
    pub time_us: u64,
    pub output: ChassisOutput,
    pub odometry: Odometry,
    pub source: Option<Source>,
    /// The command in control, `None` when no source is alive.
    pub command: Option<MotionCommand>,
    pub enable_switch: bool,
}

/// The latest IMU sample, with the gyro bias removed.
#[derive(Clone, Copy)]
pub struct ImuSnapshot {
    pub calibrating: bool,
    pub fault: bool,
    pub gyro_rad_s: [f32; 3],
    pub accel_m_s2: [f32; 3],
    /// Body to world, w first.
    pub quaternion: [f32; 4],
}

#[derive(Clone, Copy)]
pub struct BatterySnapshot {
    pub mv: u16,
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
    time_us: 0,
    output: ChassisOutput::STOPPED,
    odometry: Odometry::new(),
    source: None,
    command: None,
    enable_switch: false,
});

/// The latest PS2 reply, unfiltered.
pub static PS2_PAD: Shared<Option<PadState>> = Shared::new(None);

/// Widths of RC channels 1 to 4, `None` without a signal.
pub static RC_CHANNELS_US: Shared<Option<[u16; 4]>> = Shared::new(None);

pub static IMU: Shared<ImuSnapshot> = Shared::new(ImuSnapshot {
    calibrating: true,
    fault: false,
    gyro_rad_s: [0.0; 3],
    accel_m_s2: [0.0; 3],
    quaternion: [1.0, 0.0, 0.0, 0.0],
});

pub static BATTERY: Shared<BatterySnapshot> = Shared::new(BatterySnapshot {
    mv: 0,
    status: BatteryStatus::Cutoff,
});

/// Requests a new gyroscope calibration.
pub static CALIBRATE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Stores the latest command of `source`; `None` gives up control at once.
pub fn submit(source: Source, command: Option<MotionCommand>) {
    let now_us = Instant::now().as_micros();
    COMMANDS.lock(|arbiter| {
        let mut arbiter = arbiter.borrow_mut();
        match command {
            Some(command) => arbiter.submit(source, command, now_us),
            None => arbiter.release(source),
        }
    });
}

/// The command in control right now.
pub fn select_command() -> Option<(Source, MotionCommand)> {
    let now_us = Instant::now().as_micros();
    COMMANDS.lock(|arbiter| arbiter.borrow().select(now_us))
}
