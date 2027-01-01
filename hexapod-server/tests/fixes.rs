//! Checks the intended differences from Python without relying on saved Rust
//! results.

mod common;

use common::{Case, Robot, difference, fixture, kind};
use serde_json::Value;

/// The case with only its first command.
fn first_command(mut case: Case) -> Case {
    let second = case.lines.iter().enumerate().filter(|(_, line)| kind(line) == "command").nth(1);
    if let Some((index, _)) = second {
        case.lines.truncate(index);
    }
    case
}

fn only_frames(lines: Vec<Value>) -> Vec<Value> {
    lines.into_iter().filter(|line| kind(line) == "frame").collect()
}

/// Speeds outside 2-10 act as the nearest limit, whose frames Python recorded.
#[test]
fn gait_speed_limit() {
    for gait in [1, 2] {
        for (speed, limited) in [(1, 2), (11, 10), (12, 10), (14, 10)] {
            let outside = fixture("walking.jsonl", &format!("gait {gait} speed {speed} (outside 2-10)"));
            let limit = first_command(fixture("walking.jsonl", &format!("gait {gait} speed {limited}")));
            let difference = difference(&only_frames(limit.lines), &only_frames(Robot::replay(&outside)));
            assert_eq!(difference, None, "gait {gait} speed {speed}");
        }
    }
}
