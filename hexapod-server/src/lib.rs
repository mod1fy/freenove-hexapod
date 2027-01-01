//! Server for the Freenove Big Hexapod, compatible with the original clients.
//!
//! `protocol` and `motion` do no I/O: no threads, sleeps, files or hardware.
//! `motion` uses the commands defined in `protocol`, never the reverse.
//! `server` connects them to the network and to the traits in `hardware`.

pub mod hardware;
pub mod motion;
pub mod protocol;
mod rounding;
pub mod server;
