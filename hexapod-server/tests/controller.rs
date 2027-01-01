//! The command queue, and stopping at any moment of a walk (issues 4 and 15).

mod common;

use std::time::Duration;

use hexapod_server::motion::{Calibration, Controller, Engine, Feet, Frame, ImuOffsets, ImuSample, Output};

const TICK: Duration = Duration::from_millis(30);

const LEVEL: ImuSample = ImuSample { accel: [0.0, 0.0, 9.8], gyro: [0.0; 3] };

struct Robot {
    controller: Controller,
    now: Duration,
    outputs: Vec<Output>,
}

impl Robot {
    /// Standing in the normal stance, with nothing to do.
    fn standing() -> Self {
        let calibration = Calibration::new([[140, 0, 0]; 6]);
        let controller = Controller::new(Engine::new(calibration, ImuOffsets::default()));
        let mut robot = Self { controller, now: Duration::ZERO, outputs: Vec::new() };
        robot.push(STOP);
        robot.finish();
        robot
    }

    fn push(&mut self, command: &str) {
        self.controller.push(common::motion(command).unwrap());
    }

    fn step(&mut self) {
        self.now += TICK;
        self.controller.start_commands(self.now);
        let sample = self.controller.wants_imu().then_some(LEVEL);
        let output = self.controller.step(self.now, sample);
        self.outputs.push(output);
    }

    fn steps(&mut self, count: usize) {
        (0..count).for_each(|_| self.step());
    }

    /// Runs until nothing is left to do, and returns the number of steps.
    fn finish(&mut self) -> usize {
        for count in 0..2000 {
            if self.controller.is_idle() {
                return count;
            }
            self.step();
        }
        panic!("the robot does not come to rest");
    }

    fn frames(&self) -> impl DoubleEndedIterator<Item = &Frame> {
        self.outputs.iter().filter_map(|output| match output {
            Output::Frame(frame) => Some(frame),
            _ => None,
        })
    }

    fn feet(&self) -> Feet {
        self.frames().next_back().unwrap().feet
    }
}

const STOP: &str = "CMD_MOVE#1#0#0#8#0";

fn close(a: &Feet, b: &Feet) -> bool {
    a.as_flattened().iter().zip(b.as_flattened()).all(|(a, b)| (a - b).abs() < 1e-9)
}

/// Checks that no foot jumps (walking moves them up to 30 mm per frame) and that the robot never stands on fewer than
/// three legs, each on a different side.
fn check_smooth(name: &str, frames: &[&Frame], ground: f64, horizontal: f64) {
    for (index, pair) in frames.windows(2).enumerate() {
        assert!(pair[1].angles.is_some(), "{name}, frame {index}: out of range");
        let supported = |legs: [usize; 3]| legs.iter().all(|&leg| (pair[1].feet[leg][2] - ground).abs() < 1e-9);
        let on_ground = (0..6).filter(|&leg| (pair[1].feet[leg][2] - ground).abs() < 1e-9).count();
        assert!(supported([0, 2, 4]) || supported([1, 3, 5]) || on_ground >= 5, "{name}, frame {index}: may fall");
        for (leg, (from, to)) in pair[0].feet.iter().zip(&pair[1].feet).enumerate() {
            let across = (from[0] - to[0]).hypot(from[1] - to[1]);
            let height = (from[2] - to[2]).abs();
            assert!(height <= 8.0, "{name}, frame {index}, leg {}: {height} mm in height", leg + 1);
            assert!(across <= horizontal, "{name}, frame {index}, leg {}: {across} mm across", leg + 1);
            // Feet on the ground must not be dragged.
            let grounded = (from[2] - ground).abs() < 1e-9 && (to[2] - ground).abs() < 1e-9;
            assert!(!grounded || across < 1e-9, "{name}, frame {index}, leg {}: dragged {across} mm", leg + 1);
        }
    }
}

/// Issue 15: whenever a stop comes, the robot stops at once, and ends up in the
/// normal stance without a jump.
#[test]
fn stop_at_any_moment() {
    for command in [
        "CMD_MOVE#1#35#35#2#10",
        "CMD_MOVE#1#0#35#10#0",
        "CMD_MOVE#2#20#-20#4#-5",
        "CMD_MOVE#2#0#35#10#0",
        "CMD_MOVE#1#0#0#5#10",
    ] {
        for moment in (1..400).step_by(7) {
            let mut robot = Robot::standing();
            let stance = robot.feet();
            robot.push(command);
            robot.steps(moment);
            if robot.controller.is_idle() {
                break; // the turn is over
            }
            robot.push(STOP);
            let start = robot.frames().count() - 1;
            let steps = robot.finish();
            assert!(steps <= 42, "{command} stopped at {moment}: took {steps} steps");
            assert!(close(&robot.feet(), &stance), "{command} stopped at {moment}");
            let frames: Vec<_> = robot.frames().skip(start).collect();
            check_smooth(&format!("{command} stopped at {moment}"), &frames, stance[0][2], 13.0);
        }
    }
}

/// A walk can itself put feet out of range, and those frames are skipped. The
/// stop must still end in the normal stance.
#[test]
fn stop_while_out_of_range() {
    for moment in (1..200).step_by(7) {
        let mut robot = Robot::standing();
        let stance = robot.feet();
        robot.push("CMD_MOVE#2#35#-35#4#-10");
        robot.steps(moment);
        robot.push(STOP);
        assert!(robot.finish() <= 42);
        assert!(close(&robot.feet(), &stance), "stopped at {moment}");
        assert!(robot.frames().next_back().unwrap().angles.is_some());
    }
}

/// A turn on the spot with gait 1 ends with three legs in the air. They do not
/// stay there.
#[test]
fn legs_are_lowered_after_a_turn() {
    let mut robot = Robot::standing();
    let stance = robot.feet();
    robot.push("CMD_MOVE#1#0#0#8#10");
    robot.finish();
    assert!(robot.frames().any(|frame| frame.feet[1][2] > stance[1][2] + 39.0));
    assert!(close(&robot.feet(), &stance));
}

/// Issue 4: a command sent during a movement is carried out after it.
#[test]
fn position_during_a_turn() {
    let mut robot = Robot::standing();
    robot.push("CMD_MOVE#1#0#0#8#10");
    robot.steps(10);
    robot.push("CMD_POSITION#0#0#20");
    let steps = robot.finish();
    assert!(steps >= 38, "the turn of 48 frames was cut short after {steps} more");
    let mut expected = Robot::standing();
    expected.push("CMD_POSITION#0#0#20");
    expected.finish();
    assert!(close(&robot.feet(), &expected.feet()));
}

/// The client sends a move for every joystick movement. They must not
/// interrupt the walk, and only the newest counts.
#[test]
fn new_moves_take_over_between_cycles() {
    let mut robot = Robot::standing();
    robot.push("CMD_MOVE#1#0#25#8#0");
    robot.steps(10);
    for x in 1..=20 {
        robot.push(&format!("CMD_MOVE#1#{x}#25#8#0"));
        robot.step();
    }
    robot.steps(300);

    let mut plain = Robot::standing();
    plain.push("CMD_MOVE#1#0#25#8#0");
    plain.steps(300);
    let mut newest = Robot::standing();
    newest.push("CMD_MOVE#1#20#25#8#0");
    newest.steps(300);

    // The start position and stance, an extra frame, then cycles of 48.
    let feet = |robot: &Robot| robot.frames().map(|frame| frame.feet).collect::<Vec<_>>();
    let (actual, plain, newest) = (feet(&robot), feet(&plain), feet(&newest));
    let first = actual.len() - 330 + 1;
    assert!(actual[..first + 48].iter().zip(&plain).all(|(a, b)| close(a, b)), "the first cycle changed");
    for index in first + 48..first + 48 * 3 {
        assert!(close(&actual[index], &newest[index]), "frame {index}");
    }
}

/// Changing the gait or the kind of movement lands first.
#[test]
fn other_commands_land_first() {
    for next in ["CMD_MOVE#2#0#25#8#0", "CMD_ATTITUDE#0#0#0", "CMD_RELAX", "CMD_BALANCE#1", "CMD_BALANCE#0"] {
        for moment in [20, 48, 49, 50, 51, 70] {
            let mut robot = Robot::standing();
            let stance = robot.feet();
            robot.push("CMD_MOVE#1#0#25#8#0");
            robot.steps(moment);
            robot.push(next);
            robot.steps(120);
            let landed = robot.frames().skip(moment).position(|frame| close(&frame.feet, &stance));
            assert!(landed.is_some(), "{next} after {moment}");
            if next == "CMD_RELAX" {
                assert_eq!(robot.outputs.iter().filter(|output| **output == Output::Relax).count(), 1);
                // The walk must not switch the servos back on.
                assert!(robot.controller.is_idle());
            }
        }
    }
}

#[test]
fn queue_rules() {
    let mut robot = Robot::standing();
    robot.outputs.clear();
    // Only the newest position is carried out.
    for z in 1..=10 {
        robot.push(&format!("CMD_POSITION#0#0#{z}"));
    }
    robot.push("CMD_ATTITUDE#1#0#0");
    robot.finish();
    // For each: the old position once more, then the new one.
    assert_eq!(robot.outputs.len(), 4);

    // A stop removes waiting moves, but nothing else.
    robot.outputs.clear();
    robot.push("CMD_CALIBRATION#one#140#0#5");
    robot.push("CMD_CALIBRATION#two#140#0#6");
    robot.push("CMD_CALIBRATION#save");
    robot.push("CMD_MOVE#1#0#25#8#0");
    robot.push(STOP);
    robot.finish();
    let saved: Vec<_> =
        robot.outputs.iter().filter_map(|o| if let Output::SavePoints(text) = o { Some(text) } else { None }).collect();
    assert_eq!(saved, [&format!("140\t0\t5\n140\t0\t6\n{}", "140\t0\t0\n".repeat(4))]);

    // A stop is not lost when another move follows it at once.
    let mut robot = Robot::standing();
    let stance = robot.feet();
    robot.push("CMD_MOVE#1#0#35#8#0");
    robot.steps(30);
    robot.push(STOP);
    robot.push("CMD_MOVE#1#0#-35#8#0");
    let before = robot.frames().count();
    robot.steps(60);
    assert!(robot.frames().skip(before).any(|frame| close(&frame.feet, &stance)));
    assert!(!robot.controller.is_idle());
}

/// Issue 2: without a client, the robot stops. It does not move if it was
/// standing still, and finishes saving the calibration.
#[test]
fn abandoned() {
    let mut robot = Robot::standing();
    let stance = robot.feet();
    robot.push("CMD_MOVE#2#0#35#8#0");
    robot.steps(40);
    robot.push("CMD_MOVE#2#35#0#8#0");
    robot.controller.abandon(robot.now);
    robot.finish();
    assert!(close(&robot.feet(), &stance));

    robot.outputs.clear();
    robot.push("CMD_POSITION#0#0#5");
    robot.push("CMD_CALIBRATION#save");
    robot.controller.abandon(robot.now);
    robot.finish();
    assert!(robot.outputs.iter().any(|output| matches!(output, Output::SavePoints(_))));

    for command in ["CMD_ATTITUDE#5#5#5", "CMD_RELAX", "CMD_CALIBRATION"] {
        let mut robot = Robot::standing();
        robot.push(command);
        robot.finish();
        robot.outputs.clear();
        robot.controller.abandon(robot.now);
        assert!(robot.controller.is_idle(), "{command}");
    }

    let mut robot = Robot::standing();
    robot.push("CMD_BALANCE#1");
    robot.steps(400);
    assert!(!robot.controller.is_idle());
    robot.controller.abandon(robot.now);
    assert!(robot.controller.is_idle());
}

/// Auto-relax still works after an abandoned walk, and idle time is not spent
/// on steps.
#[test]
fn relaxes_after_a_walk() {
    let mut robot = Robot::standing();
    robot.push("CMD_MOVE#1#0#35#8#0");
    robot.steps(1000);
    robot.controller.abandon(robot.now);
    let abandoned = robot.now;
    robot.finish();
    assert!(!robot.outputs.contains(&Output::Relax));
    let wake = robot.controller.wake_at().unwrap();
    assert!(wake > abandoned + Duration::from_secs(10) && wake < abandoned + Duration::from_secs(11));
    assert_eq!(robot.controller.step(wake, None), Output::Relax);
}

#[test]
fn unknown_gait_is_over_at_once() {
    let mut robot = Robot::standing();
    robot.push("CMD_MOVE#3#0#0#8#10");
    assert!(robot.finish() <= 1);
}
