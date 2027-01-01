//! Reads the recordings, replays them through the motion engine, and compares.
//! The format is described in `tests/fixtures/README.md`.
#![allow(dead_code)] // each test program uses a different part

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use hexapod_server::hardware::i2c::Bus;
use hexapod_server::hardware::pca9685::ServoChips;
use hexapod_server::hardware::{Pulse, Servos};
use hexapod_server::motion::{CALIBRATION_SAMPLES, Calibration, Engine, Frame, ImuOffsets, ImuSample, Output, servo};
use hexapod_server::protocol::{Command, MotionCommand, parse};
use serde_json::{Value, json};

/// For values that depend on the order of floating-point operations.
const TOLERANCE: f64 = 1e-9;

pub struct Case {
    pub name: String,
    /// Starts with the `case` line.
    pub lines: Vec<Value>,
}

pub fn fixtures(file: &str) -> Vec<Case> {
    read_cases(&folder("fixtures").join(file))
}

pub fn fixture(file: &str, name: &str) -> Case {
    find(fixtures(file), name)
}

pub fn expected_path(file: &str) -> PathBuf {
    folder("expected").join(file)
}

pub fn read_cases(path: &Path) -> Vec<Case> {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    let mut cases: Vec<Case> = Vec::new();
    for line in text.lines() {
        let line: Value = serde_json::from_str(line).unwrap();
        if kind(&line) == "case" {
            cases.push(Case { name: line["name"].as_str().unwrap().to_owned(), lines: Vec::new() });
        }
        cases.last_mut().unwrap().lines.push(line);
    }
    cases
}

pub fn find(cases: Vec<Case>, name: &str) -> Case {
    cases.into_iter().find(|case| case.name == name).unwrap_or_else(|| panic!("no case {name:?}"))
}

/// `HEXAPOD_TESTS` is the place of the `tests` folder on another computer, such
/// as the robot.
fn folder(name: &str) -> PathBuf {
    let tests = std::env::var_os("HEXAPOD_TESTS").map(PathBuf::from);
    tests.unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("tests")).join(name)
}

pub fn kind(line: &Value) -> &str {
    line["type"].as_str().unwrap()
}

pub fn frames(lines: &[Value]) -> Vec<&Value> {
    lines.iter().filter(|line| kind(line) == "frame").collect()
}

pub fn motion(text: &str) -> Option<MotionCommand> {
    match parse(text) {
        Ok(Command::Motion(command)) => Some(command),
        _ => None,
    }
}

/// An engine with what the real one has around it: a clock, servo registers
/// and `point.txt`.
pub struct Robot {
    pub engine: Engine,
    pub now: Duration,
    pwm: [Option<u16>; 32],
    angles: Value,
    points: String,
    /// What happened, in the format of the recordings, without times.
    pub log: Vec<Value>,
}

impl Robot {
    /// Starts like the Python server does, from a `case` line.
    pub fn start(case: &Value) -> Self {
        let points = case["point_txt"].as_str().unwrap();
        let mut robot = Self {
            engine: Engine::new(
                Calibration::from_text(points).unwrap(),
                ImuOffsets::measure(&calibration_samples(&case["imu_start"])),
            ),
            now: Duration::ZERO,
            pwm: [None; 32],
            angles: Value::Null,
            points: points.to_owned(),
            log: vec![case.clone()],
        };
        robot.step(None);
        robot
    }

    pub fn step(&mut self, sample: Option<(ImuSample, &Value)>) {
        let output = self.engine.step(self.now, sample.map(|(sample, _)| sample));
        match output {
            Output::Idle => {}
            Output::Frame(frame) => {
                let mut line = self.frame_line(&frame);
                if let Some((_, recorded)) = sample {
                    line["accel"] = recorded["accel"].clone();
                    line["gyro"] = recorded["gyro"].clone();
                }
                self.log.push(line);
            }
            Output::Relax => {
                for channel in servo::RELAX_CHANNELS {
                    self.pwm[channel] = Some(servo::OFF);
                }
                self.log.push(json!({"type": "relax", "pwm": self.pwm}));
            }
            Output::SavePoints(text) => self.points = text,
        }
    }

    fn frame_line(&mut self, frame: &Frame) -> Value {
        if let Some(angles) = frame.angles {
            for (channel, angle) in servo::LEG_CHANNELS.iter().flatten().zip(angles.as_flattened()) {
                self.pwm[*channel] = Some(servo::pulse(*angle));
            }
            self.angles = json!(angles);
        }
        let mut line = json!({
            "type": "frame",
            "written": frame.angles.is_some(),
            "feet": frame.feet,
            "angles": self.angles,
            "pwm": self.pwm,
        });
        if let Some(b) = frame.balance {
            // In the order Python returns and calculates them.
            line["imu"] = json!([b.about_y, b.about_x, b.about_z]);
            line["pid"] = json!([b.correct_y, b.correct_x]);
        }
        line
    }

    /// Gives a command and runs it to its end, or `loops` gait cycles. Invalid
    /// commands are ignored.
    pub fn command(&mut self, text: &str, loops: u64) {
        let Some(command) = motion(text) else { return };
        self.engine.handle(command, self.now);
        let repeats = matches!(command, MotionCommand::Move(m) if m.repeats());
        for _ in 0..if repeats { loops } else { 1 } {
            self.finish_movement();
        }
    }

    /// One gait cycle, or all of any other movement.
    fn finish_movement(&mut self) {
        loop {
            self.step(None);
            if !self.engine.is_busy() {
                return;
            }
        }
    }

    /// Replays a case's commands, pauses and IMU samples, and returns the log.
    pub fn replay(case: &Case) -> Vec<Value> {
        let mut robot = Self::start(&case.lines[0]);
        let entry = calibration_samples(&case.lines[0]["imu_entry"]);
        for (index, line) in case.lines.iter().enumerate() {
            match kind(line) {
                "command" => {
                    robot.log_step(line);
                    robot.now = robot.now.max(recorded_time(line));
                    robot.command(line["data"].as_str().unwrap(), line["loops"].as_u64().unwrap());
                    let samples: Vec<_> = case.lines[index + 1..]
                        .iter()
                        .take_while(|line| kind(line) != "command")
                        .filter(|line| line.get("accel").is_some())
                        .collect();
                    if !samples.is_empty() {
                        robot.balance(&entry, &samples);
                    }
                }
                "idle" => {
                    robot.log_step(line);
                    robot.now = robot.now.max(recorded_time(line));
                    robot.step(None);
                }
                "file" => {
                    let text = robot.points.clone();
                    robot.log.push(json!({"type": "file", "name": "point.txt", "text": text}));
                }
                _ => {}
            }
        }
        robot.log
    }

    fn log_step(&mut self, line: &Value) {
        let mut line = line.clone();
        line.as_object_mut().unwrap().remove("t");
        self.log.push(line);
    }

    fn balance(&mut self, entry: &[ImuSample], samples: &[&Value]) {
        let started = self.now;
        for sample in entry {
            self.wait_for_imu();
            self.step(Some((*sample, &Value::Null)));
        }
        for line in samples {
            self.wait_for_imu();
            self.step(Some((sample(&line["accel"], &line["gyro"]), line)));
        }
        let waited = self.now - started;
        assert!(waited >= Duration::from_secs(3), "only waited {waited:?}");
    }

    fn wait_for_imu(&mut self) {
        for _ in 0..1000 {
            if self.engine.wants_imu() {
                return;
            }
            self.now += Duration::from_millis(10);
            self.step(None);
        }
        panic!("the engine never asked for an IMU sample");
    }
}

/// In whole microseconds, like the recorder's clock.
fn recorded_time(line: &Value) -> Duration {
    Duration::from_micros((line["t"].as_f64().unwrap() * 1e6).round() as u64)
}

fn sample(accel: &Value, gyro: &Value) -> ImuSample {
    let vector = |value: &Value| std::array::from_fn(|axis| value[axis].as_f64().unwrap());
    ImuSample { accel: vector(accel), gyro: vector(gyro) }
}

/// The recorded list, repeated as often as the server reads it.
fn calibration_samples(list: &Value) -> Vec<ImuSample> {
    let Some(list) = list.as_array() else {
        return Vec::new();
    };
    let samples = list.iter().map(|pair| sample(&pair[0], &pair[1]));
    samples.cycle().take(CALIBRATION_SAMPLES).collect()
}

/// Returns the first difference, with enough detail to find its cause.
pub fn difference(expected: &[Value], actual: &[Value]) -> Option<String> {
    for (index, (expected_line, actual_line)) in expected.iter().zip(actual).enumerate() {
        // In calculation order, so the first difference shows what is wrong.
        for field in [
            "type", "name", "data", "text", "loops", "seconds", "accel", "gyro", "imu", "pid", "feet", "written",
            "raw", "angles", "pwm",
        ] {
            let (want, got) = (&expected_line[field], &actual_line[field]);
            if !same(field, want, got) {
                let frame = frames(&expected[..index]).len();
                return Some(format!(
                    "line {index} (frame {frame}), field {field:?}\n  expected {want}\n  got      {got}"
                ));
            }
        }
    }
    (expected.len() != actual.len()).then(|| format!("expected {} lines, got {}", expected.len(), actual.len()))
}

fn same(field: &str, want: &Value, got: &Value) -> bool {
    match (want, got) {
        (Value::Array(want), Value::Array(got)) => {
            want.len() == got.len() && want.iter().zip(got).all(|(want, got)| same(field, want, got))
        }
        (Value::Number(want), Value::Number(got)) => {
            let tolerance = if ["feet", "imu", "pid"].contains(&field) { TOLERANCE } else { 0.0 };
            (want.as_f64().unwrap() - got.as_f64().unwrap()).abs() <= tolerance
        }
        _ => want == got,
    }
}

/// Calculates the recorded walks and postures, writes each frame to the servo
/// chips, and compares what they then hold with the recording. Calls `progress`
/// with the time that writing took, and ends early if that returns `false`.
pub fn check_registers<B: Bus>(
    servos: &mut ServoChips<B>,
    mut progress: impl FnMut(Duration) -> bool,
) -> Result<(), String> {
    let changed = read_cases(&expected_path("walking.jsonl"));
    // Cases that a fix changed on purpose, all of them walks.
    let walks = fixtures("walking.jsonl").into_iter().map(|case| {
        let recorded = changed.iter().find(|changed| changed.name == case.name);
        (recorded.map(|case| case.lines.clone()).unwrap_or(case.lines.clone()), case)
    });
    let postures = fixtures("posture.jsonl").into_iter().map(|case| (case.lines.clone(), case));
    for (recorded, case) in walks.chain(postures) {
        let name = &case.name;
        let calculated = Robot::replay(&case);
        let mut recorded = &recorded[..];
        if kind(recorded.last().unwrap()) == "error" {
            // Python failed during the last command, which is ignored here.
            recorded = &recorded[..recorded.iter().rposition(|line| kind(line) == "command").unwrap()];
        }
        let (recorded, calculated) = (frames(recorded), frames(&calculated));
        if recorded.len() != calculated.len() {
            return Err(format!("{name}: {} frames instead of {}", calculated.len(), recorded.len()));
        }
        for (index, (recorded, calculated)) in recorded.into_iter().zip(calculated).enumerate() {
            let pulses: Vec<Pulse> = servo::LEG_CHANNELS
                .as_flattened()
                .iter()
                .filter_map(|&channel| Some((channel as u8, calculated["pwm"][channel].as_u64()? as u16)))
                .collect();
            let started = Instant::now();
            servos.write(&pulses).map_err(|error| format!("{name}, frame {index}: {error}"))?;
            let written = started.elapsed();
            let counts = servos.read_back().map_err(|error| format!("{name}, frame {index}: {error}"))?;
            for (channel, count) in counts.into_iter().enumerate() {
                let expected = &recorded["pwm"][channel];
                if !expected.is_null() && *expected != count {
                    return Err(format!("{name}, frame {index}, channel {channel}: {count} instead of {expected}"));
                }
            }
            if !progress(written) {
                return Err("stopped".to_owned());
            }
        }
    }
    Ok(())
}
