use std::collections::VecDeque;
use std::f64::consts::PI;

use super::Feet;
use super::gait::LIFT;

/// Frames for lowering raised feet: 5 mm each at most.
const LOWER_FRAMES: u32 = 8;
/// Frames for one step back to the normal stance.
const STEP_FRAMES: u32 = 16;

/// Feet closer than this to their target are there.
const CLOSE: f64 = 1e-6;

/// Ends a walk at any moment: first raised feet go down, then legs that are
/// away from the normal stance step back to it, three at a time.
///
/// Positions are in the legs' own coordinates.
#[derive(Debug, Clone)]
pub(super) struct Landing {
    feet: Feet,
    target: Feet,
    phases: VecDeque<Phase>,
    frame: u32,
}

#[derive(Debug, Clone)]
struct Phase {
    /// Foot positions when the phase starts. Only these legs move.
    from: [Option<[f64; 3]>; 6],
    frames: u32,
    lift: f64,
}

impl Landing {
    pub fn new(feet: Feet, target: Feet) -> Self {
        let raised = |leg: usize| (feet[leg][2] - target[leg][2]).abs() > CLOSE;
        let displaced =
            |leg: usize| !raised(leg) && (feet[leg][0] - target[leg][0]).hypot(feet[leg][1] - target[leg][1]) > CLOSE;
        let moving = |condition: &dyn Fn(usize) -> bool| std::array::from_fn(|leg| condition(leg).then_some(feet[leg]));
        let phases = [
            Phase { from: moving(&raised), frames: LOWER_FRAMES, lift: 0.0 },
            Phase { from: moving(&|leg| leg % 2 == 0 && displaced(leg)), frames: STEP_FRAMES, lift: LIFT },
            Phase { from: moving(&|leg| leg % 2 == 1 && displaced(leg)), frames: STEP_FRAMES, lift: LIFT },
        ];
        let phases = phases.into_iter().filter(|phase| phase.from.iter().any(Option::is_some)).collect();
        Self { feet, target, phases, frame: 0 }
    }

    pub fn is_finished(&self) -> bool {
        self.phases.is_empty()
    }

    /// Calculates the next frame.
    pub fn advance(&mut self) -> Feet {
        if let Some(phase) = self.phases.front() {
            self.frame += 1;
            let progress = f64::from(self.frame) / f64::from(phase.frames);
            let finished = self.frame == phase.frames;
            for (leg, from) in phase.from.iter().enumerate() {
                let Some(from) = from else { continue };
                let target = self.target[leg];
                self.feet[leg] = if finished {
                    target
                } else {
                    let mut foot = std::array::from_fn(|axis| from[axis] + (target[axis] - from[axis]) * progress);
                    foot[2] += phase.lift * (PI * progress).sin();
                    foot
                };
            }
            if finished {
                self.phases.pop_front();
                self.frame = 0;
            }
        }
        self.feet
    }
}
