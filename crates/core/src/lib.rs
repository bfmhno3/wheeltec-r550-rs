//! Hardware-independent logic for the R550 robot, testable on the host.

#![no_std]
#![forbid(unsafe_code)]

pub mod arbiter;
pub mod attitude;
pub mod battery;
pub mod bluetooth;
pub mod button;
pub mod can_frame;
pub mod chassis;
pub mod display;
pub mod imu;
pub mod kinematics;
pub mod manual;
pub mod motion;
pub mod odometry;
pub mod protocol;
pub mod ps2;
pub mod ramp;
pub mod rc;
pub mod selftest;
pub mod speed_loop;
pub mod stall;
pub mod text;
pub mod ui;
