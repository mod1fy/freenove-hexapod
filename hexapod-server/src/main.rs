use std::error::Error;
use std::net::{IpAddr, Ipv4Addr};
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::{env, io};

use hexapod_server::hardware::fake::{self, Event, Readings};
use hexapod_server::hardware::robot;
use hexapod_server::motion::{Calibration, servo};
use hexapod_server::server::{Config, PointsFile, Server};
use signal_hook::consts::{SIGINT, SIGTERM};
use signal_hook::iterator::Signals;

const INTERFACE: &str = "wlan0";

const USAGE: &str = "\
Usage: hexapod-server [--fake] [--listen ADDRESS] [--points FILE]

Without --fake, this moves the legs to their start position.

  --fake            Use a fake robot and a test video.
  --listen ADDRESS  Listen on this IP address instead of that of wlan0.
  --points FILE     Calibration file (default: point.txt). With --fake it may
                    be missing.
  --help            Show this text.";

struct Options {
    fake: bool,
    listen: Option<IpAddr>,
    points: PathBuf,
}

impl Options {
    /// `None` if only the usage text was asked for.
    fn parse(mut args: impl Iterator<Item = String>) -> Result<Option<Self>, String> {
        let mut options = Self { fake: false, listen: None, points: "point.txt".into() };
        while let Some(arg) = args.next() {
            let mut value = || args.next().ok_or(format!("{arg} needs a value"));
            match arg.as_str() {
                "--fake" => options.fake = true,
                "--listen" => {
                    let value = value()?;
                    options.listen = Some(value.parse().map_err(|_| format!("{value:?} is not an IP address"))?);
                }
                "--points" => options.points = value()?.into(),
                "--help" | "-h" => return Ok(None),
                _ => return Err(format!("unknown option {arg}")),
            }
        }
        Ok(Some(options))
    }
}

fn main() -> ExitCode {
    let options = match Options::parse(env::args().skip(1)) {
        Ok(Some(options)) => options,
        Ok(None) => {
            println!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        Err(error) => {
            eprintln!("{error}\n\n{USAGE}");
            return ExitCode::from(2);
        }
    };
    match run(options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn run(options: Options) -> Result<(), Box<dyn Error>> {
    let address = match options.listen {
        Some(address) => address,
        None => IpAddr::V4(interface_address(INTERFACE)?),
    };
    let points = PointsFile(options.points);
    let calibration = match points.load() {
        Err(error) if options.fake && error.kind() == io::ErrorKind::NotFound => {
            eprintln!("{error}: using a fake robot without calibration");
            Calibration::new([[140, 0, 0]; 6])
        }
        result => result?,
    };

    // Before the server starts, so that no signal is missed. A second signal
    // ends the program at once.
    let mut signals = Signals::new([SIGINT, SIGTERM])?;
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register_conditional_shutdown(signal, 1, stopping.clone())?;
    }

    let hardware = if options.fake { fake::hardware(Readings::default(), print_event) } else { robot::hardware()? };
    let server = Server::start(&Config::new(address), calibration, points, hardware)?;
    eprintln!("listening on {} and {}", server.command_address(), server.video_address());

    signals.forever().next();
    stopping.store(true, Ordering::SeqCst);
    eprintln!("stopping");
    server.shutdown();
    Ok(())
}

fn interface_address(name: &str) -> Result<Ipv4Addr, Box<dyn Error>> {
    let addresses = if_addrs::get_if_addrs()?.into_iter().filter(|interface| interface.name == name);
    let ipv4 = addresses.map(|interface| interface.ip()).find_map(|address| match address {
        IpAddr::V4(address) => Some(address),
        IpAddr::V6(_) => None,
    });
    ipv4.ok_or_else(|| format!("{name} has no IPv4 address, use --listen to choose another one").into())
}

fn print_event(event: Event) {
    match event {
        // There are too many leg frames to print.
        Event::Servos(pulses) if pulses.iter().all(|(_, count)| *count == servo::OFF) => println!("servos relaxed"),
        Event::Servos(pulses) if pulses.len() > 2 => {}
        event => println!("{event:?}"),
    }
}
