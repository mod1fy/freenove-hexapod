//! Replays the bytes received on port 5002: splitting, parsing and replies.

mod common;

use std::collections::VecDeque;

use common::{Robot, difference, fixtures, kind, motion};
use hexapod_server::motion::servo;
use hexapod_server::protocol::{Command, LineBuffer, Reply, battery_volts, parse};
use serde_json::{Value, json};

const SERVO_POWER_PIN: u32 = 4;
const BUZZER_PIN: u32 = 17;

/// Sensor values the recorder supplied, which the recordings do not contain.
/// See `network()` in `tools/record.py`.
struct Sensors {
    battery: VecDeque<[u8; 2]>,
    metres: VecDeque<f64>,
}

impl Sensors {
    fn of(case: &str) -> Self {
        let battery = match case {
            "power, every reading" => (0..=255).map(|value| [value, 255 - value]).collect(),
            // Python reads until two readings in a row are equal.
            "power, unstable reading" => [[133, 140]].into(),
            _ => VecDeque::new(),
        };
        let metres = match case {
            "sonic" => {
                let fixed =
                    [0.0, 0.0004, 0.0005, 0.02, 0.1, 0.12345, 0.25, 0.3333, 0.5, 1.0, 1.0005, 1.2345, 2.999, 3.0];
                let random = 0.71389; // round(random.Random(3).uniform(0, 3), 5)
                let halves = (1..20).step_by(2).map(|n| f64::from(n) / 2000.0 + 0.5);
                fixed.into_iter().chain([random]).chain(halves).collect()
            }
            _ => [0.5].into(),
        };
        Self { battery, metres }
    }
}

/// What a command does, in the format of the recordings.
fn effects(command: Command, robot: &mut Robot, sensors: &mut Sensors) -> Vec<Value> {
    let servo = |channel: u8, angle| json!({"type": "servo", "channel": channel, "pwm": servo::pulse(angle)});
    let gpio = |pin, value: bool| json!({"type": "gpio", "pin": pin, "value": u8::from(value)});
    let send = |reply: Reply| json!({"type": "send", "data": reply.to_string()});
    match command {
        Command::Motion(command) => {
            use hexapod_server::protocol::MotionCommand::ToggleRelax;
            if command != ToggleRelax {
                return vec![json!({"type": "motion", "command": format!("{command:?}")})];
            }
            robot.engine.handle(command, robot.now);
            robot.step(None);
            vec![robot.log.pop().unwrap()]
        }
        Command::Head { channel, angle } if channel < 32 => vec![servo(channel, angle)],
        Command::Head { .. } => vec![],
        Command::Camera { x, y } => vec![servo(0, x), servo(1, y)],
        Command::Buzzer(on) => vec![gpio(BUZZER_PIN, on)],
        Command::ServoPower(on) => vec![gpio(SERVO_POWER_PIN, !on)],
        Command::Power => {
            let readings = sensors.battery.pop_front().unwrap_or([136, 136]);
            vec![send(Reply::Power { volts: readings.map(battery_volts) })]
        }
        Command::Sonic => vec![send(Reply::Sonic { cm: sensors.metres.pop_front().unwrap() * 100.0 })],
        // LED effects are checked in stage 4b, parsing here.
        Command::LedColor(color) => vec![json!({"type": "led", "command": color})],
        Command::LedMode(mode) => vec![json!({"type": "led", "command": mode})],
    }
}

/// The recorded effects of each read, in comparable form.
fn recorded_effects(lines: &[Value]) -> Vec<Value> {
    let mut result: Vec<Value> = Vec::new();
    for line in lines {
        let mut line = line.clone();
        match kind(&line) {
            "motion" => {
                let parts: Vec<&str> = line["parts"].as_array().unwrap().iter().map(|p| p.as_str().unwrap()).collect();
                // Python passes unknown commands on; here the parser rejects them.
                let Some(command) = motion(&parts.join("#")) else { continue };
                line = json!({"type": "motion", "command": format!("{command:?}")});
            }
            // One command causes several LED updates.
            "led" => {
                if result.last().is_some_and(|last| kind(last) == "led") {
                    continue;
                }
                line = json!({"type": "led"});
            }
            _ => {}
        }
        result.push(line);
    }
    result
}

fn run(case: &str, start: &Value, reads: &[&str]) -> Vec<Value> {
    let mut robot = Robot::start(start);
    let mut sensors = Sensors::of(case);
    let mut buffer = LineBuffer::new();
    let mut log = vec![start.clone()];
    for data in reads {
        log.push(json!({"type": "recv", "data": data}));
        for line in buffer.push(data.as_bytes()) {
            if let Ok(command) = parse(&line.unwrap()) {
                log.extend(effects(command, &mut robot, &mut sensors));
            }
        }
    }
    log
}

fn reads(lines: &[Value]) -> Vec<&str> {
    lines.iter().filter(|line| kind(line) == "recv").map(|line| line["data"].as_str().unwrap()).collect()
}

#[test]
fn network() {
    let mut checked = 0;
    for case in fixtures("network.jsonl") {
        // Issues 3 and 5 are not copied, see below. Video belongs to stage 3.
        if case.name.contains("(issue") || case.name == "video" {
            continue;
        }
        let actual = run(&case.name, &case.lines[0], &reads(&case.lines));
        let mut expected = recorded_effects(&case.lines);
        if case.name == "power, every reading" {
            // Low-battery beeps are added with the buzzer in stage 3.
            expected.retain(|line| kind(line) != "gpio");
        }
        if let Some(difference) = difference(&expected, &actual) {
            panic!("{}: {difference}", case.name);
        }
        for (expected, actual) in expected.iter().zip(&actual) {
            for field in ["channel", "pin", "value"] {
                assert_eq!(expected[field], actual[field], "{}: {field}", case.name);
            }
            if kind(expected) == "motion" {
                assert_eq!(expected["command"], actual["command"], "{}", case.name);
            }
        }
        checked += 1;
    }
    assert_eq!(checked, 14);
}

/// Issue 5: Python loses commands that are split between two reads.
#[test]
fn split_commands_are_joined() {
    let case = common::fixture("network.jsonl", "split command (issue 5)");
    let actual = run(&case.name, &case.lines[0], &reads(&case.lines));
    assert_eq!(
        actual[1..],
        [
            json!({"type": "recv", "data": "CMD_POWER\nCMD_BUZ"}),
            json!({"type": "send", "data": "CMD_POWER#8.0#8.0\n"}),
            json!({"type": "recv", "data": "ZER#1\n"}),
            json!({"type": "gpio", "pin": BUZZER_PIN, "value": 1}),
            json!({"type": "recv", "data": "CMD_SONIC"}),
            json!({"type": "recv", "data": "\n"}),
            json!({"type": "send", "data": "CMD_SONIC#50.0\n"}),
        ]
    );
}

/// Issue 3: in Python, a malformed command ends the command thread.
#[test]
fn malformed_commands_are_ignored() {
    let mut checked = 0;
    for case in fixtures("network.jsonl") {
        if !case.name.contains("(issue 3)") {
            continue;
        }
        let bad = reads(&case.lines)[0];
        let actual = run(&case.name, &case.lines[0], &[bad, "CMD_POWER\n"]);
        assert_eq!(
            actual[1..],
            [
                json!({"type": "recv", "data": bad}),
                json!({"type": "recv", "data": "CMD_POWER\n"}),
                json!({"type": "send", "data": "CMD_POWER#8.0#8.0\n"}),
            ],
            "{}",
            case.name
        );
        checked += 1;
    }
    assert_eq!(checked, 4);
}
