use std::fmt;

/// A valid command. Values with a documented limit are already limited.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Command {
    /// For the motion engine.
    Motion(MotionCommand),
    /// Moves one servo directly. Channels above 31 do not exist.
    Head {
        channel: u8,
        angle: i32,
    },
    /// Moves head servo 0 to `x` and head servo 1 to `y`.
    Camera {
        x: i32,
        y: i32,
    },
    /// Not limited to 0-255.
    LedColor([i32; 3]),
    LedMode(u8),
    Buzzer(bool),
    Sonic,
    Power,
    /// `false` cuts servo power.
    ServoPower(bool),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotionCommand {
    Move(Move),
    Position {
        x: i32,
        y: i32,
        z: i32,
    },
    Attitude {
        roll: i32,
        pitch: i32,
        yaw: i32,
    },
    Balance(bool),
    /// Return to the calibration pose.
    CalibrationPose,
    /// `leg` is 0-5.
    CalibrateLeg {
        leg: usize,
        position: [i32; 3],
    },
    SaveCalibration,
    /// Switches between relaxed and active.
    ToggleRelax,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Move {
    pub gait: Gait,
    pub x: i32,
    pub y: i32,
    /// 2-10. Python does not limit it, and stops stepping from 12 or 13 on.
    pub speed: i32,
    /// Degrees turned per gait cycle.
    pub angle: i32,
}

impl Move {
    /// A move without x and y runs once; any other repeats until replaced.
    pub fn repeats(&self) -> bool {
        self.x != 0 || self.y != 0
    }

    /// A move that goes nowhere: stand still.
    pub fn is_stop(&self) -> bool {
        !self.repeats() && self.angle == 0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gait {
    /// Gait 1: three legs at a time.
    Tripod,
    /// Gait 2: one leg at a time.
    Wave,
    /// Anything else. The command is accepted, but the robot does not walk.
    Unknown,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParseError {
    UnknownCommand(String),
    WrongArgumentCount,
    InvalidNumber(String),
}

impl fmt::Display for ParseError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::UnknownCommand(name) => write!(f, "unknown command {name:?}"),
            Self::WrongArgumentCount => write!(f, "wrong number of arguments"),
            Self::InvalidNumber(text) => write!(f, "invalid number {text:?}"),
        }
    }
}

impl std::error::Error for ParseError {}

/// Parses one line, without its line break.
///
/// Unlike the Python server, which looks for the command name anywhere in the
/// line, this only accepts it as the first field.
pub fn parse(line: &str) -> Result<Command, ParseError> {
    let mut fields = line.split('#');
    let name = fields.next().unwrap_or_default();
    let args: Vec<&str> = fields.collect();

    // Python ignores extra arguments for some commands but not for others.
    Ok(match name {
        "CMD_MOVE" => {
            let [gait, x, y, speed, angle] = exactly(&args)?;
            Command::Motion(MotionCommand::Move(Move {
                gait: match gait {
                    "1" => Gait::Tripod,
                    "2" => Gait::Wave,
                    _ => Gait::Unknown,
                },
                x: number(x)?.clamp(-35, 35),
                y: number(y)?.clamp(-35, 35),
                speed: number(speed)?.clamp(2, 10),
                angle: number(angle)?,
            }))
        }
        "CMD_POSITION" => {
            let [x, y, z] = exactly(&args)?;
            Command::Motion(MotionCommand::Position {
                x: number(x)?.clamp(-40, 40),
                y: number(y)?.clamp(-40, 40),
                z: number(z)?.clamp(-20, 20),
            })
        }
        "CMD_ATTITUDE" => {
            let [roll, pitch, yaw] = exactly(&args)?;
            Command::Motion(MotionCommand::Attitude {
                roll: number(roll)?.clamp(-15, 15),
                pitch: number(pitch)?.clamp(-15, 15),
                yaw: number(yaw)?.clamp(-15, 15),
            })
        }
        "CMD_BALANCE" => {
            let [state] = exactly(&args)?;
            Command::Motion(MotionCommand::Balance(state == "1"))
        }
        "CMD_CALIBRATION" => Command::Motion(calibration(&args)?),
        "CMD_RELAX" => Command::Motion(MotionCommand::ToggleRelax),
        "CMD_HEAD" => {
            let [channel, angle] = exactly(&args)?;
            Command::Head {
                channel: number(channel)?.try_into().map_err(|_| ParseError::InvalidNumber(channel.to_owned()))?,
                angle: number(angle)?,
            }
        }
        "CMD_CAMERA" => {
            let [x, y] = exactly(&args)?;
            Command::Camera { x: number(x)?.clamp(50, 180), y: number(y)?.clamp(0, 180) }
        }
        "CMD_LED" => {
            let [r, g, b] = at_least(&args)?;
            Command::LedColor([number(r)?, number(g)?, number(b)?])
        }
        "CMD_LED_MOD" => {
            let [mode] = at_least(&args)?;
            Command::LedMode(mode.parse().map_err(|_| ParseError::InvalidNumber(mode.to_owned()))?)
        }
        "CMD_BUZZER" => {
            let [state] = at_least(&args)?;
            Command::Buzzer(state == "1")
        }
        "CMD_SERVOPOWER" => {
            let [state] = at_least(&args)?;
            Command::ServoPower(state != "0")
        }
        "CMD_SONIC" => Command::Sonic,
        "CMD_POWER" => Command::Power,
        _ => return Err(ParseError::UnknownCommand(name.to_owned())),
    })
}

fn calibration(args: &[&str]) -> Result<MotionCommand, ParseError> {
    let leg = match args.first().copied() {
        Some("one") => 0,
        Some("two") => 1,
        Some("three") => 2,
        Some("four") => 3,
        Some("five") => 4,
        Some("six") => 5,
        Some("save") => return Ok(MotionCommand::SaveCalibration),
        // Python also takes the calibration pose for an unknown leg name.
        _ => return Ok(MotionCommand::CalibrationPose),
    };
    let [x, y, z] = at_least(&args[1..])?;
    Ok(MotionCommand::CalibrateLeg { leg, position: [number(x)?, number(y)?, number(z)?] })
}

fn exactly<'a, const N: usize>(args: &[&'a str]) -> Result<[&'a str; N], ParseError> {
    args.try_into().map_err(|_| ParseError::WrongArgumentCount)
}

fn at_least<'a, const N: usize>(args: &[&'a str]) -> Result<[&'a str; N], ParseError> {
    args.first_chunk().copied().ok_or(ParseError::WrongArgumentCount)
}

fn number(text: &str) -> Result<i32, ParseError> {
    // Python's int() also ignores surrounding spaces.
    text.trim().parse().map_err(|_| ParseError::InvalidNumber(text.to_owned()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn motion(line: &str) -> MotionCommand {
        match parse(line) {
            Ok(Command::Motion(command)) => command,
            other => panic!("{line}: {other:?}"),
        }
    }

    #[test]
    fn motion_commands() {
        assert_eq!(
            motion("CMD_MOVE#1#-36#25#8#-10"),
            MotionCommand::Move(Move { gait: Gait::Tripod, x: -35, y: 25, speed: 8, angle: -10 })
        );
        assert_eq!(motion("CMD_POSITION#41#-41#21"), MotionCommand::Position { x: 40, y: -40, z: 20 });
        assert_eq!(motion("CMD_ATTITUDE#16#-16#3"), MotionCommand::Attitude { roll: 15, pitch: -15, yaw: 3 });
        assert_eq!(motion("CMD_BALANCE#1"), MotionCommand::Balance(true));
        assert_eq!(motion("CMD_BALANCE#0"), MotionCommand::Balance(false));
        assert_eq!(motion("CMD_RELAX"), MotionCommand::ToggleRelax);
        assert_eq!(motion("CMD_CALIBRATION"), MotionCommand::CalibrationPose);
        assert_eq!(motion("CMD_CALIBRATION#save"), MotionCommand::SaveCalibration);
        assert_eq!(motion("CMD_CALIBRATION#six#1#-2#3"), MotionCommand::CalibrateLeg { leg: 5, position: [1, -2, 3] });
    }

    #[test]
    fn gait_speed_is_limited() {
        for (speed, limited) in [(-5, 2), (1, 2), (2, 2), (7, 7), (10, 10), (11, 10), (99, 10)] {
            let MotionCommand::Move(command) = motion(&format!("CMD_MOVE#1#0#25#{speed}#0")) else { panic!() };
            assert_eq!(command.speed, limited, "{speed}");
        }
    }

    #[test]
    fn other_commands() {
        assert_eq!(parse("CMD_LED#1#2#300"), Ok(Command::LedColor([1, 2, 300])));
        assert_eq!(parse("CMD_LED_MOD#5"), Ok(Command::LedMode(5)));
        assert_eq!(parse("CMD_CAMERA#0#200"), Ok(Command::Camera { x: 50, y: 180 }));
        assert_eq!(parse("CMD_SERVOPOWER#0"), Ok(Command::ServoPower(false)));
        assert_eq!(parse("CMD_SONIC"), Ok(Command::Sonic));
    }

    #[test]
    fn bad_commands() {
        for line in ["", "CMD_NOTHING#1", "foo#CMD_POWER", "cmd_power"] {
            assert!(matches!(parse(line), Err(ParseError::UnknownCommand(_))), "{line}");
        }
        for line in [
            "CMD_MOVE#1#0#25#10",
            "CMD_MOVE#1#0#25#10#0#0",
            "CMD_POSITION",
            "CMD_BALANCE",
            "CMD_CALIBRATION#one#1#2",
            "CMD_HEAD#0",
            "CMD_LED#1#2",
            "CMD_LED_MOD",
            "CMD_BUZZER",
        ] {
            assert_eq!(parse(line), Err(ParseError::WrongArgumentCount), "{line}");
        }
        for line in [
            "CMD_MOVE#1#abc#0#10#0",
            "CMD_MOVE#1#0#10.5#10#0",
            "CMD_POSITION#1##3",
            "CMD_HEAD#-1#90",
            "CMD_POSITION#99999999999#0#0",
        ] {
            assert!(matches!(parse(line), Err(ParseError::InvalidNumber(_))), "{line}");
        }
    }
}
