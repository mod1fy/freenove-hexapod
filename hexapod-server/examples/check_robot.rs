//! Checks the parts of the real robot one at a time, without moving it.

#[path = "../tests/common/mod.rs"]
mod common;

use std::error::Error;
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use hexapod_server::hardware::ads7830::BatterySensor;
use hexapod_server::hardware::gpio::{OutputPin, Ultrasonic};
use hexapod_server::hardware::i2c::PiBus;
use hexapod_server::hardware::pca9685::ServoChips;
use hexapod_server::hardware::{Battery, Pulse, Servos, Sonar, Switch};
use hexapod_server::motion::servo;
use hexapod_server::protocol::battery_volts;
use signal_hook::consts::{SIGINT, SIGTERM};

const USAGE: &str = "\
Usage: check_robot battery|sonar|buzzer|servos

  battery  Read both voltages ten times.
  sonar    Measure the distance ten times.
  buzzer   Beep twice.
  servos   Cut the servo power, write the recorded movements to the servo
           chips and compare what they hold. Needs the tests folder, in
           HEXAPOD_TESTS. At the end all servos are switched off.

Stop the server first. Nothing here moves the robot as long as cutting the
servo power works, so check that the legs are limp during \"servos\".";

type Result = std::result::Result<(), Box<dyn Error>>;

fn main() -> ExitCode {
    let check: fn() -> Result = match std::env::args().nth(1).as_deref() {
        Some("battery") => battery,
        Some("sonar") => sonar,
        Some("buzzer") => buzzer,
        Some("servos") => servos,
        _ => {
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    match check() {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("error: {error}");
            ExitCode::FAILURE
        }
    }
}

fn battery() -> Result {
    let mut battery = BatterySensor(PiBus::open()?);
    for _ in 0..10 {
        let started = Instant::now();
        let readings = battery.read()?;
        let [servos, pi] = readings.map(battery_volts);
        println!("servos {servos:.2} V, Raspberry Pi {pi:.2} V {readings:?} in {:?}", started.elapsed());
        thread::sleep(Duration::from_millis(300));
    }
    Ok(())
}

fn sonar() -> Result {
    let mut sonar = Ultrasonic::open()?;
    for _ in 0..10 {
        let started = Instant::now();
        let metres = sonar.read()?;
        println!("{:.1} cm in {:?}", metres * 100.0, started.elapsed());
        thread::sleep(Duration::from_millis(300));
    }
    Ok(())
}

fn buzzer() -> Result {
    let mut buzzer = OutputPin::buzzer()?;
    for _ in 0..2 {
        buzzer.set(true)?;
        thread::sleep(Duration::from_millis(150));
        buzzer.set(false)?;
        thread::sleep(Duration::from_millis(100));
    }
    Ok(())
}

fn servos() -> Result {
    let stopping = Arc::new(AtomicBool::new(false));
    for signal in [SIGINT, SIGTERM] {
        signal_hook::flag::register(signal, stopping.clone())?;
    }
    // Stays off until the program ends.
    let _power = OutputPin::servo_power()?;
    println!("servo power is off");
    let mut servos = ServoChips::new(PiBus::open()?)?;

    let mut times = Vec::new();
    let result = common::check_registers(&mut servos, |time| {
        times.push(time);
        if times.len().is_multiple_of(500) {
            println!("{} frames", times.len());
        }
        !stopping.load(Ordering::Relaxed)
    });

    // The power may return when the program ends. Without a pulse, the servos
    // do not move then. This also covers the head.
    let off: Vec<Pulse> = (0..32).map(|channel| (channel, servo::OFF)).collect();
    let switched_off = servos.write(&off).and_then(|()| servos.read_back());
    match switched_off {
        Ok(counts) if counts == [servo::OFF; 32] => println!("all servos are switched off"),
        other => eprintln!("SWITCH THE ROBOT OFF NOW, its servos may move when this program ends: {other:?}"),
    }

    if !times.is_empty() {
        times.sort();
        let average = times.iter().sum::<Duration>() / times.len() as u32;
        println!(
            "{} frames, time to write one: average {average:?}, median {:?}, 99% {:?}, longest {:?}",
            times.len(),
            times[times.len() / 2],
            times[times.len() * 99 / 100],
            times[times.len() - 1],
        );
    }
    result?;
    println!("every frame matches the recordings");
    Ok(())
}
