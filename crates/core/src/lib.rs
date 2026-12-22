//! Hardware-independent logic for the R550 robot, testable on the host.

#![no_std]
#![forbid(unsafe_code)]

pub mod battery;
pub mod chassis;
pub mod kinematics;
pub mod odometry;
pub mod ramp;
pub mod speed_loop;
pub mod stall;
