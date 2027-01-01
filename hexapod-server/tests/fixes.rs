//! Checks the intended differences from Python without relying on saved Rust
//! results.

mod common;

use common::{Case, Robot, difference, fixture, kind};
use serde_json::{Value, json};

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

/// Speeds outside 2-10 act as the nearest limit.
#[test]
fn gait_speed_limit() {
    for gait in [1, 2] {
        for (speed, limited) in [(1, 2), (11, 10), (12, 10), (14, 10)] {
            let outside = fixture("walking.jsonl", &format!("gait {gait} speed {speed} (outside 2-10)"));
            let limit = first_command(fixture("walking.jsonl", &format!("gait {gait} speed {limited}")));
            let difference = difference(&only_frames(Robot::replay(&limit)), &only_frames(Robot::replay(&outside)));
            assert_eq!(difference, None, "gait {gait} speed {speed}");
        }
    }
}

type Feet = [[f64; 3]; 6];

/// Foot positions after each frame of a command, for two cycles. The robot
/// stands in the normal stance first, which is returned separately.
fn walk(gait: u8, speed: i32, [x, y, angle]: [i32; 3]) -> (Feet, [Vec<Feet>; 2]) {
    let start = json!({"type": "case", "point_txt": "140\t0\t0\n".repeat(6)});
    let mut robot = Robot::start(&start);
    robot.command("CMD_MOVE#1#0#0#10#0", 1);
    let feet = |robot: &mut Robot| -> Vec<Feet> {
        let frame = |line: &Value| {
            std::array::from_fn(|leg| std::array::from_fn(|axis| line["feet"][leg][axis].as_f64().unwrap()))
        };
        std::mem::take(&mut robot.log).iter().filter(|line| kind(line) == "frame").map(frame).collect()
    };
    let stance = *feet(&mut robot).last().unwrap();
    let command = format!("CMD_MOVE#{gait}#{x}#{y}#{speed}#{angle}");
    robot.command(&command, 1);
    let mut first = feet(&mut robot);
    if x != 0 || y != 0 {
        first.remove(0); // the old position, written once more
        robot.step(None);
        while robot.engine.is_busy() {
            robot.step(None);
        }
    } else {
        robot.command(&command, 1);
    }
    (stance, [first, feet(&mut robot)])
}

const MOVES: [[i32; 3]; 6] = [[0, 35, 0], [35, -35, 0], [-20, 15, 10], [0, 0, 10], [0, 0, -10], [35, 0, -10]];

fn all_walks(check: impl Fn(u8, &str, Feet, [Vec<Feet>; 2])) {
    for gait in [1, 2] {
        for speed in 2..=10 {
            for command in MOVES {
                let (stance, cycles) = walk(gait, speed, command);
                check(gait, &format!("gait {gait} speed {speed} move {command:?}"), stance, cycles);
            }
        }
    }
}

/// The largest horizontal and vertical movement of a foot between two frames.
fn jump(from: &Feet, to: &Feet) -> [f64; 2] {
    let moves = from.iter().zip(to).map(|(a, b)| [(a[0] - b[0]).hypot(a[1] - b[1]), (a[2] - b[2]).abs()]);
    moves.fold([0.0, 0.0], |a, b| [a[0].max(b[0]), a[1].max(b[1])])
}

/// Issue 10: each foot ends the cycle where it started. Gait 1 ends with legs
/// 2, 4 and 6 in the air, where its next cycle continues.
#[test]
fn feet_return_to_their_start() {
    all_walks(|gait, name, stance, cycles| {
        for cycle in &cycles {
            let end = cycle.last().unwrap();
            for leg in 0..6 {
                let lift = if gait == 1 && leg % 2 == 1 { 40.0 } else { 0.0 };
                let target = [stance[leg][0], stance[leg][1], stance[leg][2] + lift];
                for axis in 0..3 {
                    assert!((end[leg][axis] - target[axis]).abs() < 1e-9, "{name}, leg {}: {:?}", leg + 1, end[leg]);
                }
            }
        }
    });
}

/// Issue 10: the step into the next cycle is no larger than those within it.
#[test]
fn no_jump_between_cycles() {
    all_walks(|_, name, _, [first, second]| {
        let between = jump(first.last().unwrap(), &second[0]);
        let within = second.windows(2).map(|pair| jump(&pair[0], &pair[1]));
        let largest = within.fold([0.0f64, 0.0], |a, b| [a[0].max(b[0]), a[1].max(b[1])]);
        for axis in 0..2 {
            assert!(between[axis] <= largest[axis] + 1e-9, "{name}: {between:?}, within {largest:?}");
        }
    });
}

/// Issue 10: no foot is raised or lowered in one go, not even in the first
/// frame after standing still.
#[test]
fn feet_are_raised_gradually() {
    all_walks(|gait, name, stance, [first, second]| {
        let phases = if gait == 1 { 8 } else { 18 };
        let limit = 40.0 / (first.len() / phases) as f64 + 1e-9;
        let all: Vec<Feet> = [stance].into_iter().chain(first).chain(second).collect();
        for (index, pair) in all.windows(2).enumerate() {
            let [_, height] = jump(&pair[0], &pair[1]);
            assert!(height <= limit, "{name}, frame {index}: {height} mm, limit {limit}");
        }
    });
}

/// Issue 10: gait 1 at speed 8 kept its frame count, so the ramp must be its
/// only difference from Python.
#[test]
fn ramp_changes_only_the_first_lift() {
    let case = fixture("walking.jsonl", "gait 1 speed 8");
    let (python, rust) = (only_frames(case.lines.clone()), only_frames(Robot::replay(&case)));
    assert_eq!(python.len(), rust.len());
    // The start position, the old position once more, then two cycles of 48.
    // Only the first starts from a stop.
    let ramp = 2..2 + 48 / 8;
    for (index, (python, rust)) in python.iter().zip(&rust).enumerate() {
        for leg in 0..6 {
            let [want, got] = [python, rust].map(|line| &line["feet"][leg]);
            for axis in 0..3 {
                if axis == 2 && leg % 2 == 1 && ramp.contains(&index) {
                    continue;
                }
                let error = (want[axis].as_f64().unwrap() - got[axis].as_f64().unwrap()).abs();
                assert!(error < 1e-9, "frame {index}, leg {}: {want} {got}", leg + 1);
            }
        }
    }
}
