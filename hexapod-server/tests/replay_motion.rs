//! Replays the motion recordings. Every case must match Python, unless it is
//! listed here with a reason.

mod common;

use common::{Case, Robot, difference, expected_path, fixtures, frames, kind, read_cases};
use hexapod_server::motion::{Calibration, coordinate_to_angle, servo};
use serde_json::{Value, json};

/// Python bugs that were never copied. The correct result is derived from the
/// recording.
enum NotCopied {
    /// Issue 3: the last command is invalid and ended the thread. It must be
    /// ignored instead, without moving.
    LastCommandIgnored,
    /// Issue 6: `CMD_BALANCE#0` blocked auto-relax. The servos must relax at
    /// the first pause.
    RelaxesAtFirstPause,
}

fn not_copied(file: &str, case: &str) -> Option<NotCopied> {
    match (file, case) {
        ("walking.jsonl", "bad number" | "decimal number")
        | ("posture.jsonl", "bad number")
        | ("calibration.jsonl", "missing argument") => Some(NotCopied::LastCommandIgnored),
        ("auto_relax.jsonl", "blocked by balance off (issue 6)")
        | ("balance.jsonl", "body height, balance off, then move") => Some(NotCopied::RelaxesAtFirstPause),
        _ => None,
    }
}

/// Why a case differs from Python on purpose. These are compared with
/// `tests/expected/`, which holds Rust results.
fn intended_change(file: &str, case: &str) -> Option<&'static str> {
    match (file, case) {
        // These already have a suitable frame count (issue 10).
        ("walking.jsonl", "gait 1 speed 8" | "gait 2 speed 6") => None,
        // These do not walk.
        ("walking.jsonl", "stop without moving first" | "unknown gait" | "bad number" | "decimal number") => None,
        ("walking.jsonl", _) if case.ends_with("(outside 2-10)") => Some("gait speed limit and issue 10"),
        ("walking.jsonl", _) => Some("issue 10"),
        ("auto_relax.jsonl", "after a stop" | "not while walking") => Some("issue 10"),
        // Nothing moves, so there is no error to correct.
        ("balance.jsonl", "still") => None,
        ("balance.jsonl", "different offsets at start and entry") => Some("issues 7, 8 and 9"),
        ("balance.jsonl", "body height, balance off, then move") => Some("issues 8, 9 and 10"),
        ("balance.jsonl", _) => Some("issues 8 and 9"),
        _ => None,
    }
}

fn correct(recorded: &[Value], bug: Option<NotCopied>) -> Vec<Value> {
    let mut lines = recorded.to_vec();
    match bug {
        None => {}
        Some(NotCopied::LastCommandIgnored) => {
            assert_eq!(kind(lines.last().unwrap()), "error");
            let last = lines.iter().rposition(|line| kind(line) == "command").unwrap();
            lines.truncate(last + 1);
        }
        Some(NotCopied::RelaxesAtFirstPause) => {
            let pause = lines.iter().position(|line| kind(line) == "idle").unwrap();
            assert_ne!(kind(&lines[pause + 1]), "relax");
            let mut pwm = frames(&lines[..pause]).last().unwrap()["pwm"].clone();
            for channel in servo::RELAX_CHANNELS {
                pwm[channel] = json!(servo::OFF);
            }
            lines.insert(pause + 1, json!({"type": "relax", "pwm": pwm}));
            // Relaxing also writes the channels that no servo uses.
            for line in &mut lines[pause + 2..] {
                for channel in servo::RELAX_CHANNELS {
                    if line["pwm"][channel].is_null() && line.get("pwm").is_some() {
                        line["pwm"][channel] = json!(servo::OFF);
                    }
                }
            }
        }
    }
    lines
}

fn check(file: &str) {
    let update = std::env::var_os("UPDATE_EXPECTED").is_some();
    let path = expected_path(file);
    let mut saved = if update || !path.exists() { Vec::new() } else { read_cases(&path) };
    let mut output = String::new();
    let mut failures = Vec::new();

    for case in fixtures(file) {
        let actual = Robot::replay(&case);
        let python = correct(&case.lines, not_copied(file, &case.name));
        let from_python = difference(&python, &actual);
        let Some(reason) = intended_change(file, &case.name) else {
            failures.extend(from_python.map(|d| format!("{}: {d}", case.name)));
            continue;
        };
        if from_python.is_none() {
            failures.push(format!("{}: listed as changed ({reason}), but matches Python", case.name));
        }
        if update {
            for line in &actual {
                output += &format!("{line}\n");
            }
            continue;
        }
        match saved.iter().position(|saved| saved.name == case.name) {
            None => failures.push(format!("{}: no result in tests/expected", case.name)),
            Some(index) => {
                let Case { lines, .. } = saved.remove(index);
                failures.extend(difference(&lines, &actual).map(|d| format!("{} ({reason}): {d}", case.name)));
            }
        }
    }
    if update && !output.is_empty() {
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, output).unwrap();
    }
    failures.extend(saved.iter().map(|case| format!("{}: unused result in tests/expected", case.name)));
    assert!(failures.is_empty(), "{file}: {} cases differ\n\n{}", failures.len(), failures.join("\n\n"));
}

#[test]
fn leg_maths() {
    for case in fixtures("leg_maths.jsonl") {
        let calibration = Calibration::from_text(case.lines[0]["point_txt"].as_str().unwrap()).unwrap();
        for (index, line) in frames(&case.lines).into_iter().enumerate() {
            let feet = std::array::from_fn(|leg| std::array::from_fn(|axis| line["feet"][leg][axis].as_f64().unwrap()));
            let context = format!("{}, frame {index}, feet {feet:?}", case.name);
            if let Some(raw) = line.get("raw") {
                assert_eq!(&json!(feet.map(|[x, y, z]| coordinate_to_angle(-z, x, y))), raw, "raw: {context}");
            }
            let angles = calibration.servo_angles(&feet);
            assert_eq!(json!(angles.is_some()), line["written"], "written: {context}");
            let Some(angles) = angles else { continue };
            assert_eq!(json!(angles), line["angles"], "angles: {context}");
            for (channel, angle) in servo::LEG_CHANNELS.iter().flatten().zip(angles.as_flattened()) {
                assert_eq!(json!(servo::pulse(*angle)), line["pwm"][*channel], "channel {channel}: {context}");
            }
        }
    }
}

#[test]
fn calibration() {
    check("calibration.jsonl");
}

#[test]
fn posture() {
    check("posture.jsonl");
}

#[test]
fn walking() {
    check("walking.jsonl");
}

#[test]
fn balance() {
    check("balance.jsonl");
}

#[test]
fn auto_relax() {
    check("auto_relax.jsonl");
}

/// Issue 3: Python's motion thread ends here.
#[test]
fn works_after_a_bad_command() {
    for file in ["walking.jsonl", "posture.jsonl", "calibration.jsonl"] {
        for case in fixtures(file) {
            if !matches!(not_copied(file, &case.name), Some(NotCopied::LastCommandIgnored)) {
                continue;
            }
            let mut robot = Robot::start(&case.lines[0]);
            for line in case.lines.iter().filter(|line| kind(line) == "command") {
                robot.command(line["data"].as_str().unwrap(), 1);
            }
            let before = frames(&robot.log).len();
            robot.command("CMD_POSITION#0#0#0", 1);
            assert_eq!(frames(&robot.log).len(), before + 2, "{}", case.name);
        }
    }
}
