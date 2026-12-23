//! Turns the arbitrated command into the body velocity to drive, including spin mode.
//!
//! In spin mode the chassis rotates at a fixed rate and the command acts in a heading frame
//! that does not rotate with the body. Its forward direction is where the front pointed when
//! the spin started, and the command's `wz_rad_s` turns it.

use core::f32::consts::PI;

use libm::{cosf, sinf, sqrtf};

use crate::kinematics::{BASE_RADIUS_M, BodyVelocity, CONTROL_PERIOD_S, MAX_WHEEL_SPEED_M_S};
use crate::odometry::wrap_angle;
use crate::ramp::{VelocityRamp, step_angular};

/// Body rotation rate in spin mode, counter-clockwise.
pub const SPIN_RATE_RAD_S: f32 = PI;
/// Translation above this would saturate a wheel and slow the spin down.
const MAX_SPIN_TRANSLATION_M_S: f32 = MAX_WHEEL_SPEED_M_S - BASE_RADIUS_M * SPIN_RATE_RAD_S;
const ALIGN_GAIN_PER_S: f32 = 2.0;
/// At this distance from the heading the proportional rate equals the spin rate.
const CLOSING_ANGLE_RAD: f32 = SPIN_RATE_RAD_S / ALIGN_GAIN_PER_S;
const ALIGNED_RAD: f32 = 0.05;
/// The alignment gives up after 5 s.
const ALIGN_LIMIT_TICKS: u16 = 500;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SpinMode {
    /// Drive normally. Ends a spin at once.
    #[default]
    Off,
    /// Drive normally, but first finish a running spin with the front at the heading.
    Align,
    /// Rotate at the fixed rate; the velocity is relative to the heading.
    On,
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MotionCommand {
    pub velocity: BodyVelocity,
    pub spin: SpinMode,
}

impl From<BodyVelocity> for MotionCommand {
    fn from(velocity: BodyVelocity) -> Self {
        Self {
            velocity,
            spin: SpinMode::Off,
        }
    }
}

#[derive(Clone, Copy, Debug)]
struct Spin {
    /// Forward direction of the heading frame, as an odometry yaw.
    heading_rad: f32,
    rate_rad_s: f32,
    /// The rotation is slowing toward the heading.
    closing: bool,
    align_ticks: u16,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MotionPlanner {
    /// Runs in the heading frame while spinning and in the body frame otherwise.
    ramp: VelocityRamp,
    spin: Option<Spin>,
    /// The body velocity returned by the previous step.
    output: BodyVelocity,
}

impl MotionPlanner {
    pub const fn new() -> Self {
        Self {
            ramp: VelocityRamp::new(),
            spin: None,
            output: BodyVelocity::ZERO,
        }
    }

    pub fn is_spinning(&self) -> bool {
        self.spin.is_some()
    }

    /// Forgets the motion and any spin, for when the motors are stopped.
    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Advances one control period. `yaw_rad` is the current odometry yaw and `lag_s` how far
    /// the wheels trail their targets.
    pub fn step(&mut self, command: MotionCommand, yaw_rad: f32, lag_s: f32) -> BodyVelocity {
        match command.spin {
            SpinMode::On => {
                let spin = self.spin.get_or_insert(Spin {
                    heading_rad: yaw_rad,
                    rate_rad_s: self.output.wz_rad_s,
                    closing: false,
                    align_ticks: 0,
                });
                spin.closing = false;
                spin.align_ticks = 0;
            }
            SpinMode::Align => {
                if let Some(spin) = &mut self.spin {
                    spin.align_ticks = spin.align_ticks.saturating_add(1);
                    let error = wrap_angle(spin.heading_rad - yaw_rad);
                    // Entering the window from above leaves room to slow down smoothly.
                    if (0.75 * CLOSING_ANGLE_RAD..=CLOSING_ANGLE_RAD).contains(&error) {
                        spin.closing = true;
                    }
                    if spin.align_ticks >= ALIGN_LIMIT_TICKS
                        || spin.closing && error.abs() <= ALIGNED_RAD
                    {
                        self.leave_spin();
                    }
                }
            }
            SpinMode::Off => self.leave_spin(),
        }

        let Some(spin) = &mut self.spin else {
            self.output = self.ramp.step(command.velocity);
            return self.output;
        };

        let mut target = command.velocity;
        let speed = sqrtf(target.vx_m_s * target.vx_m_s + target.vy_m_s * target.vy_m_s);
        if speed > MAX_SPIN_TRANSLATION_M_S {
            let scale = MAX_SPIN_TRANSLATION_M_S / speed;
            target.vx_m_s *= scale;
            target.vy_m_s *= scale;
        }
        // A turning heading could stay ahead of the body and never let it align.
        if command.spin == SpinMode::Align {
            target.wz_rad_s = 0.0;
        }
        // Ramp before rotating: the rotation alone exceeds the linear acceleration limit.
        let v = self.ramp.step(target);
        spin.heading_rad = wrap_angle(spin.heading_rad + v.wz_rad_s * CONTROL_PERIOD_S);

        let rate_target = if spin.closing {
            (ALIGN_GAIN_PER_S * wrap_angle(spin.heading_rad - yaw_rad))
                .clamp(-SPIN_RATE_RAD_S, SPIN_RATE_RAD_S)
        } else {
            SPIN_RATE_RAD_S
        };
        spin.rate_rad_s = step_angular(spin.rate_rad_s, rate_target);

        // The body turns on while the wheels catch up, so aim that much further back.
        let angle = spin.heading_rad - yaw_rad - spin.rate_rad_s * lag_s;
        let (sin, cos) = (sinf(angle), cosf(angle));
        self.output = BodyVelocity {
            vx_m_s: v.vx_m_s * cos - v.vy_m_s * sin,
            vy_m_s: v.vx_m_s * sin + v.vy_m_s * cos,
            wz_rad_s: spin.rate_rad_s,
        };
        self.output
    }

    /// Hands the current motion to the ramp, so the wheel targets do not jump.
    fn leave_spin(&mut self) {
        if self.spin.take().is_some() {
            self.ramp.set(self.output);
        }
    }
}
