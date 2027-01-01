//! Server for the Freenove Big Hexapod, compatible with the original clients.
//!
//! `protocol` and `motion` do no I/O: no threads, sleeps, files or hardware.
//! `motion` uses the commands defined in `protocol`, never the reverse.

pub mod motion;
pub mod protocol;
mod rounding;
