//! The 100 Hz motor control loop, on an executor that preempts all other tasks.

use defmt::info;
use embassy_executor::InterruptExecutor;
use embassy_stm32::gpio::Input;
use embassy_stm32::interrupt;
use embassy_stm32::peripherals::IWDG;
use embassy_stm32::wdg::IndependentWatchdog;
use embassy_time::{Duration, Instant, Ticker};
use r550_core::battery::BatteryStatus;
use r550_core::chassis::{Chassis, ChassisInput, MotionState};
use r550_core::kinematics::CONTROL_PERIOD_S;

use crate::encoders::Encoders;
use crate::motors::Motors;
use crate::state::{self, BATTERY, CONTROL, ControlSnapshot, IMU, SETTINGS};

pub static EXECUTOR: InterruptExecutor = InterruptExecutor::new();

/// UART4 is not used on this board; its interrupt runs [`EXECUTOR`].
#[interrupt]
unsafe fn UART4() {
    // SAFETY: this is the handler of the interrupt `EXECUTOR` was started with.
    unsafe { EXECUTOR.on_interrupt() }
}

#[embassy_executor::task]
pub async fn control_task(
    mut motors: Motors<'static>,
    mut encoders: Encoders<'static>,
    enable_switch: Input<'static>,
    mut watchdog: IndependentWatchdog<'static, IWDG>,
) {
    let mut chassis = Chassis::new();
    let mut state = MotionState::default();
    let mut ticker = Ticker::every(Duration::from_millis((CONTROL_PERIOD_S * 1_000.0) as u64));
    // Forget counts from before the loop ran, such as from the self-test.
    encoders.delta();
    loop {
        ticker.next().await;
        let command = state::select_command();
        let enabled = enable_switch.is_high();
        let output = chassis.step(&ChassisInput {
            wheel_delta_counts: encoders.delta(),
            command: command.map(|(_, command)| command),
            enable_switch: enabled,
            battery_low: BATTERY.get().status == BatteryStatus::Cutoff,
            calibrating: IMU.get().calibrating,
            gains: SETTINGS.get().gains,
        });
        motors.apply(output.drive);
        CONTROL.set(ControlSnapshot {
            time_us: Instant::now().as_micros(),
            output,
            odometry: chassis.odometry(),
            source: command.map(|(source, _)| source),
            command: command.map(|(_, command)| command),
            enable_switch: enabled,
        });
        watchdog.pet();

        if output.state != state {
            state = output.state;
            info!("motion state: {}", name(state));
        }
    }
}

fn name(state: MotionState) -> &'static str {
    match state {
        MotionState::SwitchOff => "switch off",
        MotionState::Stalled => "stalled",
        MotionState::LowBattery => "low battery",
        MotionState::Calibrating => "calibrating",
        MotionState::Idle => "idle",
        MotionState::Driving => "driving",
    }
}
