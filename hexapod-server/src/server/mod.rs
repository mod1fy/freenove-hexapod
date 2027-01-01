//! The threads and sockets around `protocol` and `motion`.
//!
//! One thread each for commands, video, motion, the buzzer and the battery, plus one that
//! reads the camera while a video client is connected.

mod buzzer;
mod commands;
mod errors;
mod motion;
mod points;
mod port;
mod power;
mod video;

use std::io;
use std::net::{IpAddr, SocketAddr};
use std::sync::Arc;
use std::sync::mpsc::{self, Sender};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use crate::hardware::Hardware;
use crate::motion::Calibration;
use commands::{Peripherals, Session};
use motion::Message;
pub use points::PointsFile;
use port::Port;
use power::Power;

pub const COMMAND_PORT: u16 = 5002;
pub const VIDEO_PORT: u16 = 8002;

/// Time between two frames. Python needs an estimated 31 ms.
pub const TICK: Duration = Duration::from_millis(30);

/// How long a client may be unreachable, for example without Wi-Fi, before
/// its connection ends and the robot stops.
pub const LOST_AFTER: Duration = Duration::from_secs(5);

/// Time between two battery measurements.
pub const BATTERY_CHECK: Duration = Duration::from_secs(1);

#[derive(Debug, Clone)]
pub struct Config {
    pub address: IpAddr,
    /// 0 picks a free port.
    pub command_port: u16,
    pub video_port: u16,
    pub tick: Duration,
    pub battery_check: Duration,
}

impl Config {
    pub fn new(address: IpAddr) -> Self {
        Self { address, command_port: COMMAND_PORT, video_port: VIDEO_PORT, tick: TICK, battery_check: BATTERY_CHECK }
    }
}

/// A running server. Call [`Server::shutdown`] to end it properly.
pub struct Server {
    command_port: Arc<Port>,
    video_port: Arc<Port>,
    motion: Sender<Message>,
    /// Dropping it ends the battery thread.
    battery: Sender<()>,
    /// In the order in which they end.
    threads: Vec<JoinHandle<()>>,
}

impl Server {
    /// Starts the server and moves the legs to their start position. Fails
    /// before moving anything if a port is in use.
    pub fn start(
        config: &Config,
        calibration: Calibration,
        points: PointsFile,
        hardware: Hardware,
    ) -> io::Result<Self> {
        let command_port = Arc::new(Port::open(SocketAddr::new(config.address, config.command_port))?);
        let video_port = Arc::new(Port::open(SocketAddr::new(config.address, config.video_port))?);

        let Hardware { servos, imu, servo_power, buzzer, battery, sonar, leds, camera } = hardware;
        let power = Arc::new(Power::new(battery, servo_power)?);

        let (motion, messages) = mpsc::channel();
        let (buzzer_sender, buzzer_messages) = mpsc::channel();
        let (battery, stop_battery) = mpsc::channel();
        let (tick, battery_check) = (config.tick, config.battery_check);
        let battery_buzzer = buzzer_sender.clone();
        let battery_motion = motion.clone();
        let session = Session {
            motion: motion.clone(),
            buzzer: buzzer_sender,
            power: power.clone(),
            peripherals: Peripherals { sonar, leds },
        };
        let threads = vec![
            spawn("commands", {
                let port = command_port.clone();
                move || commands::serve(&port, session)
            })?,
            spawn("video", {
                let port = video_port.clone();
                move || video::serve(&port, camera)
            })?,
            spawn("battery", move || {
                power::monitor(&power, &battery_motion, &battery_buzzer, battery_check, tick, &stop_battery)
            })?,
            // Ends when the command and battery threads drop their senders.
            spawn("buzzer", move || buzzer::run(buzzer, &buzzer_messages))?,
            spawn("motion", move || motion::run(calibration, &points, servos, imu, tick, &messages))?,
        ];
        Ok(Self { command_port, video_port, motion, battery, threads })
    }

    pub fn command_address(&self) -> SocketAddr {
        self.command_port.address()
    }

    pub fn video_address(&self) -> SocketAddr {
        self.video_port.address()
    }

    /// Disconnects the client, puts raised legs on the ground, relaxes the
    /// servos and waits for all threads.
    pub fn shutdown(self) {
        self.command_port.close();
        self.video_port.close();
        drop(self.battery);
        let _ = self.motion.send(Message::Shutdown);
        for thread in self.threads {
            let _ = thread.join();
        }
    }
}

fn spawn(name: &str, run: impl FnOnce() + Send + 'static) -> io::Result<JoinHandle<()>> {
    thread::Builder::new().name(name.to_owned()).spawn(run)
}
