//! The server over real TCP connections, with fake hardware.

mod common;

use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::net::{Ipv4Addr, SocketAddr, TcpStream};
use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError};
use std::time::{Duration, Instant};

use common::{fixture, fixtures, kind};
use hexapod_server::hardware::fake::{self, Event, Readings, VIDEO};
use hexapod_server::hardware::{LedCommand, Pulse};
use hexapod_server::motion::{Calibration, servo};
use hexapod_server::protocol::{Command, parse};
use hexapod_server::server::{Config, LOST_AFTER, PointsFile, Server};
use serde_json::Value;

const FAST: Duration = Duration::from_millis(2);
/// For tests that are not about the battery monitor.
const NEVER: Duration = Duration::from_secs(3600);
const PATIENCE: Duration = Duration::from_secs(5);

struct Robot {
    server: Option<Server>,
    events: Receiver<Event>,
    points: PathBuf,
    command_address: SocketAddr,
    video_address: SocketAddr,
}

impl Robot {
    fn start(readings: Readings) -> Self {
        Self::start_with(readings, NEVER)
    }

    fn start_with(readings: Readings, battery_check: Duration) -> Self {
        static COUNT: AtomicU32 = AtomicU32::new(0);
        let name = format!("hexapod-{}-{}.txt", std::process::id(), COUNT.fetch_add(1, Ordering::Relaxed));
        let points = std::env::temp_dir().join(name);
        let (sender, events) = mpsc::channel();
        let sender = Mutex::new(sender);
        let hardware = fake::hardware(readings, move |event| {
            let _ = sender.lock().unwrap().send(event);
        });
        let config = Config {
            command_port: 0,
            video_port: 0,
            tick: FAST,
            battery_check,
            ..Config::new(Ipv4Addr::LOCALHOST.into())
        };
        let calibration = Calibration::new([[140, 0, 0]; 6]);
        let server = Server::start(&config, calibration, PointsFile(points.clone()), hardware).unwrap();
        let robot = Self {
            command_address: server.command_address(),
            video_address: server.video_address(),
            server: Some(server),
            events,
            points,
        };
        assert_eq!(robot.event(), Event::ServoPower(true));
        assert!(is_frame(&robot.event()), "no start position");
        robot
    }

    fn connect(&self) -> Client {
        Client::new(self.command_address)
    }

    fn event(&self) -> Event {
        self.events.recv_timeout(PATIENCE).expect("nothing happened")
    }

    fn other_event(&self) -> Event {
        self.wait_for(|event| !is_frame(event))
    }

    fn wait_for(&self, condition: impl Fn(&Event) -> bool) -> Event {
        loop {
            let event = self.event();
            if condition(&event) {
                return event;
            }
        }
    }

    fn wait_until_walking(&self) {
        for _ in 0..30 {
            self.wait_for(is_frame);
        }
    }

    /// Waits until the legs stop, and returns the last frame.
    fn wait_until_still(&self, patience: Duration) -> Vec<Pulse> {
        let end = Instant::now() + patience;
        let mut last = None;
        while Instant::now() < end {
            match self.events.recv_timeout(Duration::from_millis(300)) {
                Ok(Event::Servos(pulses)) => last = Some(pulses),
                Ok(_) => {}
                Err(RecvTimeoutError::Timeout) => return last.expect("the robot did not move"),
                Err(error) => panic!("{error}"),
            }
        }
        panic!("the robot keeps moving");
    }

    fn shutdown(&mut self) {
        if let Some(server) = self.server.take() {
            server.shutdown();
        }
    }
}

impl Drop for Robot {
    fn drop(&mut self) {
        self.shutdown();
        let _ = std::fs::remove_file(&self.points);
    }
}

struct Client(TcpStream);

impl Client {
    fn new(address: SocketAddr) -> Self {
        let stream = TcpStream::connect(address).unwrap();
        stream.set_read_timeout(Some(PATIENCE)).unwrap();
        stream.set_nodelay(true).unwrap();
        Self(stream)
    }

    fn send(&mut self, text: &str) {
        self.0.write_all(text.as_bytes()).unwrap();
    }

    fn receive(&mut self, length: usize) -> Vec<u8> {
        let mut data = vec![0; length];
        self.0.read_exact(&mut data).expect("no reply");
        data
    }

    fn expect(&mut self, text: &str) {
        assert_eq!(String::from_utf8(self.receive(text.len())).unwrap(), text);
    }

    /// Returns once all earlier commands were read.
    fn sync(&mut self) {
        self.send("CMD_POWER\n");
        self.expect("CMD_POWER#8.0#8.0\n");
    }
}

fn is_frame(event: &Event) -> bool {
    matches!(event, Event::Servos(pulses) if pulses.len() == 18)
}

fn is_relax(event: &Event) -> bool {
    matches!(event, Event::Servos(pulses)
        if pulses.len() == 24 && pulses.iter().all(|&(channel, count)| channel >= 8 && count == servo::OFF))
}

const WALK: &str = "CMD_MOVE#1#0#25#8#0\n";
const STOP: &str = "CMD_MOVE#1#0#0#8#0\n";

/// The leg positions after a stop, from a robot that never walked.
fn stance() -> Vec<Pulse> {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send(STOP);
    robot.wait_until_still(PATIENCE)
}

// --- The recordings ---------------------------------------------------------

fn readings(case: &str) -> Readings {
    let mut readings = Readings::default();
    match case {
        "power, every reading" => readings.battery = (0..=255).map(|value| [value, 255 - value]).collect(),
        "power, unstable reading" => readings.battery = [[133, 140]].into(),
        // See `network()` in `tools/record.py`.
        "sonic" => {
            let fixed = [0.0, 0.0004, 0.0005, 0.02, 0.1, 0.12345, 0.25, 0.3333, 0.5, 1.0, 1.0005, 1.2345, 2.999, 3.0];
            let halves = (1..20).step_by(2).map(|n| f64::from(n) / 2000.0 + 0.5);
            readings.metres = fixed.into_iter().chain([0.71389]).chain(halves).collect();
        }
        _ => {}
    }
    readings
}

/// What a recorded line should look like here. `None` if it is checked
/// elsewhere.
fn expected_event(line: &Value) -> Option<Event> {
    let number = |field: &str| line[field].as_u64().unwrap();
    match kind(line) {
        "servo" => Some(Event::Servos(vec![(number("channel") as u8, number("pwm") as u16)])),
        "gpio" if number("pin") == 4 => Some(Event::ServoPower(number("value") == 0)),
        "gpio" => Some(Event::Buzzer(number("value") == 1)),
        _ => None,
    }
}

/// Sends the recorded bytes, and compares the replies and everything done to
/// the robot. Motion frames are checked by the replay tests.
#[test]
fn recorded_network_cases() {
    let mut checked = 0;
    for case in fixtures("network.jsonl") {
        // Not copied, or tested below.
        if case.name.contains("(issue") || case.name == "video" {
            continue;
        }
        let beeps = case.name == "power, every reading";
        let text = |wanted: &str| -> String {
            let lines = case.lines.iter().filter(|line| kind(line) == wanted);
            lines.map(|line| line["data"].as_str().unwrap()).collect()
        };
        let robot = Robot::start(readings(&case.name));
        let mut client = robot.connect();
        for line in case.lines.iter().filter(|line| kind(line) == "recv") {
            client.send(line["data"].as_str().unwrap());
        }
        client.expect(&text("send"));

        // The buzzer, the servos and the rest run in different threads, so
        // only the order within each group is certain.
        let group = |event: &Event| match event {
            Event::Buzzer(_) => 0,
            Event::Servos(_) => 1,
            _ => 2,
        };
        let mut expected: [VecDeque<Event>; 3] = Default::default();
        for event in case.lines.iter().filter_map(expected_event) {
            if !beeps {
                expected[group(&event)].push_back(event);
            }
        }
        for line in text("recv").lines() {
            match parse(line) {
                Ok(Command::LedColor(color)) => expected[2].push_back(Event::Leds(LedCommand::Color(color))),
                Ok(Command::LedMode(mode)) => expected[2].push_back(Event::Leds(LedCommand::Mode(mode))),
                _ => {}
            }
        }
        // CMD_CAMERA moves both servos in one write.
        let mut single = VecDeque::new();
        while expected.iter().any(|events| !events.is_empty()) {
            let event = single.pop_front().unwrap_or_else(|| robot.event());
            match event {
                Event::Servos(pulses) if pulses.len() == 2 => {
                    single.extend(pulses.into_iter().map(|pulse| Event::Servos(vec![pulse])));
                }
                event if is_frame(&event) || is_relax(&event) => {}
                event => assert_eq!(Some(&event), expected[group(&event)].pop_front().as_ref(), "{}", case.name),
            }
        }
        checked += 1;
    }
    assert_eq!(checked, 14);
}

#[test]
fn relax_toggles() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send("CMD_RELAX\nCMD_RELAX\nCMD_RELAX\n");
    assert!(is_relax(&robot.event()));
    assert!(is_frame(&robot.event()));
    assert!(is_relax(&robot.event()));
}

// --- Receiving commands -----------------------------------------------------

/// Issue 5
#[test]
fn split_commands() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    for byte in "CMD_BUZZER#1\nCMD_SONIC\n".bytes() {
        client.0.write_all(&[byte]).unwrap();
        std::thread::sleep(Duration::from_millis(3));
    }
    client.expect("CMD_SONIC#50.0\n");
    assert_eq!(robot.event(), Event::Buzzer(true));
}

/// Issue 3
#[test]
fn malformed_commands() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    for bad in ["CMD_MOVE#1#abc#0#10#0\n", "CMD_HEAD#0#abc\n", "CMD_BUZZER\n", "CMD_NOTHING\n", "#\n", "\u{7f}\0\n"] {
        client.send(bad);
        client.sync();
    }
    client.0.write_all(b"\xff\xfe\n").unwrap();
    client.sync();
    client.send(&("x".repeat(100_000) + "\n"));
    client.sync();
    client.send("CMD_POSITION#0#0#5\n");
    robot.wait_for(is_frame);
}

// --- Motion -----------------------------------------------------------------

/// Issues 4 and 15: a stop takes effect in the middle of a slow step.
#[test]
fn stop_mid_step() {
    let stance = stance();
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send("CMD_MOVE#2#0#35#2#0\n");
    robot.wait_until_walking();
    client.send(STOP);
    client.sync();
    while robot.events.try_recv().is_ok() {}
    let mut frames = 0;
    let mut last = Vec::new();
    while let Ok(Event::Servos(pulses)) = robot.events.recv_timeout(Duration::from_millis(300)) {
        frames += 1;
        last = pulses;
    }
    assert!(frames <= 45, "{frames} frames after the stop");
    assert_eq!(last, stance);
}

/// Issue 4: no command gets lost, and head servos do not wait.
#[test]
fn commands_during_a_movement() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send("CMD_MOVE#1#0#0#2#10\n");
    robot.wait_until_walking();
    client.send("CMD_CALIBRATION#one#140#0#5\nCMD_CALIBRATION#two#140#0#6\nCMD_CALIBRATION#save\nCMD_HEAD#0#90\n");
    let mut frames = 0;
    loop {
        match robot.event() {
            Event::Servos(pulses) if pulses.len() == 1 => break,
            _ => frames += 1,
        }
    }
    assert!(frames < 60, "the head waited for the turn to finish");
    robot.wait_until_still(PATIENCE);
    let saved = std::fs::read_to_string(&robot.points).unwrap();
    assert_eq!(saved, format!("140\t0\t5\n140\t0\t6\n{}", "140\t0\t0\n".repeat(4)));
}

#[test]
fn balance_over_the_network() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send("CMD_BALANCE#1\n");
    // Two frames at once, and then it measures for three seconds.
    robot.wait_for(is_frame);
    robot.wait_for(is_frame);
    robot.wait_until_walking();
    client.send("CMD_BALANCE#0\n");
    client.sync();
    // A frame may be on its way, but no more than that.
    std::thread::sleep(FAST * 10);
    while robot.events.try_recv().is_ok() {}
    assert!(robot.events.recv_timeout(Duration::from_millis(300)).is_err(), "still balancing");
}

/// Cutting the servo power ends any movement, so that the robot does not go on
/// when the power returns. Python walks on.
#[test]
fn servo_power_off_ends_movements() {
    let stance = stance();
    for movement in [WALK, "CMD_MOVE#2#0#35#2#0\n", "CMD_MOVE#1#0#0#2#10\n", "CMD_BALANCE#1\n"] {
        let robot = Robot::start(Readings::default());
        let mut client = robot.connect();
        client.send(movement);
        robot.wait_until_walking();
        // The position is dropped with the movement.
        client.send("CMD_POSITION#0#0#20\nCMD_SERVOPOWER#0\n");
        assert_eq!(robot.other_event(), Event::ServoPower(false));
        client.sync();
        let mut frames = Vec::new();
        while let Ok(event) = robot.events.recv_timeout(Duration::from_millis(300)) {
            let Event::Servos(pulses) = event else { panic!("{movement}: {event:?}") };
            frames.push(pulses);
        }
        assert!(frames.len() <= 45, "{movement}: {} frames without power", frames.len());
        if movement.starts_with("CMD_MOVE") {
            assert_eq!(frames.last(), Some(&stance), "{movement}");
        }

        client.send("CMD_SERVOPOWER#1\n");
        assert_eq!(robot.event(), Event::ServoPower(true));
        let next = robot.events.recv_timeout(Duration::from_millis(300));
        assert!(next.is_err(), "{movement} goes on when the power returns: {next:?}");

        client.send(WALK);
        robot.wait_until_walking();
    }
}

/// Calibration is the exception: it is still saved.
#[test]
fn servo_power_off_keeps_calibration() {
    let robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    client.send("CMD_MOVE#1#0#0#2#10\n");
    robot.wait_until_walking();
    client.send("CMD_CALIBRATION#one#140#0#5\nCMD_CALIBRATION#save\nCMD_SERVOPOWER#0\n");
    client.sync();
    robot.wait_until_still(PATIENCE);
    let saved = std::fs::read_to_string(&robot.points).unwrap();
    assert!(saved.starts_with("140\t0\t5\n"), "{saved}");
}

// --- Connections ------------------------------------------------------------

/// Issue 1
#[test]
fn reconnect() {
    let robot = Robot::start(Readings::default());
    for _ in 0..5 {
        robot.connect().sync();
    }
}

/// Issue 2, for a client that closes the connection or crashes.
#[test]
fn stops_when_the_client_leaves() {
    let stance = stance();
    for reset in [false, true] {
        let robot = Robot::start(Readings::default());
        let mut client = robot.connect();
        client.send("CMD_BUZZER#1\n");
        client.send(WALK);
        robot.wait_for(|event| *event == Event::Buzzer(true));
        robot.wait_until_walking();
        if reset {
            socket2::SockRef::from(&client.0).set_linger(Some(Duration::ZERO)).unwrap();
        }
        drop(client);
        robot.wait_for(|event| *event == Event::Buzzer(false));
        assert_eq!(robot.wait_until_still(PATIENCE), stance, "reset: {reset}");
        robot.connect().sync();
    }
}

/// A second client is served when the first one has gone.
#[test]
fn one_client_at_a_time() {
    let robot = Robot::start(Readings::default());
    let mut first = robot.connect();
    first.sync();
    let mut second = robot.connect();
    second.send("CMD_SONIC\n");
    second.0.set_read_timeout(Some(Duration::from_millis(200))).unwrap();
    assert_eq!(second.0.read(&mut [0]).unwrap_err().kind(), ErrorKind::WouldBlock);
    first.sync();
    drop(first);
    second.0.set_read_timeout(Some(PATIENCE)).unwrap();
    second.expect("CMD_SONIC#50.0\n");
}

/// Lost Wi-Fi: nobody closes the connection. Needs a network of its own that
/// it can switch off, so run it with `tools/test_lost_connection.sh`.
#[test]
#[ignore = "run with tools/test_lost_connection.sh"]
fn stops_when_the_network_is_lost() {
    let ip = |args: &str| {
        let status = std::process::Command::new("ip").args(args.split(' ')).status().unwrap();
        assert!(status.success(), "ip {args}");
    };
    let stance = stance();
    // The same connection with and without unanswered data on its way.
    for replies in [false, true] {
        let robot = Robot::start(Readings::default());
        let mut client = robot.connect();
        client.send(WALK);
        robot.wait_until_walking();
        if replies {
            // More requests than the server can answer before the loss.
            client.send(&"CMD_SONIC\n".repeat(20_000));
        }
        ip("link set lo down");
        let lost = Instant::now();
        assert_eq!(robot.wait_until_still(LOST_AFTER * 3), stance);
        let waited = lost.elapsed();
        eprintln!("replies on their way: {replies}, stopped after {waited:?}");
        assert!(waited < LOST_AFTER + Duration::from_secs(3), "{waited:?}");
        ip("link set lo up");
        robot.connect().sync();
    }
}

// --- Battery warning --------------------------------------------------------

/// Issue 16: the warning is the recorded one, but does not delay commands.
#[test]
fn battery_warning() {
    let case = fixture("network.jsonl", "power, every reading");
    let recorded: Vec<_> = case.lines.iter().filter(|line| kind(line) == "gpio").take(6).collect();

    let battery = [[0, 255], [0, 255], [94, 102], [93, 102], [94, 101]].into();
    let robot = Robot::start(Readings { battery, ..Readings::default() });
    let mut client = robot.connect();
    let started = Instant::now();
    client.send("CMD_POWER\nCMD_POWER\n");
    client.expect("CMD_POWER#0.0#15.0\nCMD_POWER#0.0#15.0\n");
    assert!(started.elapsed() < Duration::from_millis(150));
    // The second request does not add more beeps.
    let first = recorded[0]["t"].as_f64().unwrap();
    for line in recorded {
        assert_eq!(Some(robot.event()), expected_event(line));
        let difference = started.elapsed().as_secs_f64() - (line["t"].as_f64().unwrap() - first);
        assert!(difference.abs() < 0.1, "{line}: {difference} s off");
    }
    assert!(robot.events.recv_timeout(Duration::from_millis(300)).is_err());

    // Exactly at the limit there is no warning, below it there is.
    client.send("CMD_POWER\n");
    client.expect("CMD_POWER#5.53#6.0\n");
    assert!(robot.events.recv_timeout(Duration::from_millis(200)).is_err());
    for reply in ["CMD_POWER#5.47#6.0\n", "CMD_POWER#5.53#5.94\n"] {
        client.send("CMD_POWER\n");
        client.expect(reply);
        for _ in 0..3 {
            assert_eq!(robot.event(), Event::Buzzer(true));
            assert_eq!(robot.event(), Event::Buzzer(false));
        }
        std::thread::sleep(Duration::from_millis(150));
    }
}

/// 5.9 V and 8 V
const LOW_SERVOS: [u8; 2] = [100, 136];
const LOW_PI: [u8; 2] = [136, 100];
const FULL: [u8; 2] = [136, 136];
const CHECK: Duration = Duration::from_millis(40);

/// A low battery lands the robot before it cuts the power. Moves are ignored
/// until the client switches the power on again.
#[test]
fn low_battery_cuts_the_servo_power() {
    let stance = stance();
    for low in [LOW_SERVOS, LOW_PI] {
        let robot = Robot::start_with(Readings { battery: [low; 5].into(), ..Readings::default() }, CHECK);
        let mut client = robot.connect();
        client.send(WALK);
        let mut last = Vec::new();
        let mut beeped = false;
        loop {
            match robot.event() {
                Event::Servos(pulses) => last = pulses,
                Event::Buzzer(_) => beeped = true,
                event => {
                    assert_eq!(event, Event::ServoPower(false));
                    break;
                }
            }
        }
        assert!(beeped);
        assert_eq!(last, stance, "not landed when the power was cut");

        client.send(WALK);
        client.send("CMD_BALANCE#1\n");
        client.sync();
        while let Ok(event) = robot.events.recv_timeout(Duration::from_millis(300)) {
            assert!(matches!(event, Event::Buzzer(_)), "{event:?}");
        }
        client.send("CMD_SERVOPOWER#1\n");
        assert_eq!(robot.event(), Event::ServoPower(true));
        assert!(robot.events.recv_timeout(Duration::from_millis(200)).is_err());
        client.send(WALK);
        robot.wait_until_walking();
    }
}

/// It protects the battery without a client too, and again if the power is
/// switched on while the battery is still low.
#[test]
fn low_battery_without_a_client() {
    let robot = Robot::start_with(Readings { battery: [LOW_SERVOS; 500].into(), ..Readings::default() }, CHECK);
    robot.wait_for(|event| *event == Event::ServoPower(false));
    robot.connect().send("CMD_SERVOPOWER#1\n");
    robot.wait_for(|event| *event == Event::ServoPower(true));
    robot.wait_for(|event| *event == Event::ServoPower(false));
}

/// Short drops do not count, and neither does the voltage of the servos while
/// the client has switched them off.
#[test]
fn battery_is_not_low() {
    let drops = [[LOW_SERVOS; 4].as_slice(), &[FULL], &[LOW_SERVOS; 4], &[FULL], &[LOW_PI; 4]].concat();
    let robot = Robot::start_with(Readings { battery: drops.into(), ..Readings::default() }, CHECK);
    assert!(robot.events.recv_timeout(CHECK * 20).is_err());

    let robot = Robot::start_with(Readings { battery: [[0, 136]; 20].into(), ..Readings::default() }, CHECK);
    let mut client = robot.connect();
    client.send("CMD_SERVOPOWER#0\n");
    assert_eq!(robot.other_event(), Event::ServoPower(false));
    assert!(robot.events.recv_timeout(CHECK * 15).is_err());
}

/// The Raspberry Pi drains its battery also while the servos are off.
#[test]
fn low_pi_battery_without_servo_power() {
    let robot = Robot::start_with(Readings { battery: [LOW_PI; 100].into(), ..Readings::default() }, CHECK);
    let mut client = robot.connect();
    client.send("CMD_SERVOPOWER#0\n");
    robot.wait_for(|event| *event == Event::ServoPower(false));
    assert_eq!(robot.event(), Event::Buzzer(true));
}

/// The client's buzzer button works during a warning.
#[test]
fn buzzer_during_a_warning() {
    let robot = Robot::start(Readings { battery: [[0, 0]].into(), ..Readings::default() });
    let mut client = robot.connect();
    client.send("CMD_POWER\n");
    assert_eq!(robot.event(), Event::Buzzer(true));
    client.send("CMD_BUZZER#0\n");
    assert_eq!(robot.event(), Event::Buzzer(false));
    assert!(robot.events.recv_timeout(Duration::from_millis(400)).is_err());
}

// --- Video ------------------------------------------------------------------

fn read_frame(client: &mut Client) -> Vec<u8> {
    let length = u32::from_le_bytes(client.receive(4).try_into().unwrap());
    client.receive(length as usize)
}

#[test]
fn video() {
    let robot = Robot::start(Readings::default());
    for _ in 0..2 {
        let mut client = Client::new(robot.video_address);
        assert_eq!(robot.other_event(), Event::Camera(true));
        for _ in 0..3 {
            let frame = read_frame(&mut client);
            assert!(VIDEO.contains(&&frame[..]));
        }
        drop(client);
        assert_eq!(robot.other_event(), Event::Camera(false));
    }
}

/// The command port works the same while a video client does not read.
#[test]
fn video_client_that_does_not_read() {
    let robot = Robot::start(Readings::default());
    let _video = Client::new(robot.video_address);
    assert_eq!(robot.other_event(), Event::Camera(true));
    std::thread::sleep(Duration::from_millis(500));
    robot.connect().sync();
}

// --- Shutdown ---------------------------------------------------------------

/// Issue 11: it ends all threads and connections, with the legs down and the
/// servos relaxed.
#[test]
fn shutdown_while_walking() {
    let stance = stance();
    let mut robot = Robot::start(Readings::default());
    let mut client = robot.connect();
    let mut video = Client::new(robot.video_address);
    read_frame(&mut video);
    client.send(WALK);
    robot.wait_until_walking();

    let started = Instant::now();
    robot.shutdown();
    assert!(started.elapsed() < Duration::from_secs(2));

    let events: Vec<Event> = robot.events.try_iter().collect();
    let servos: Vec<_> = events.iter().filter(|event| matches!(event, Event::Servos(_))).collect();
    let [.., last_frame, relax] = &servos[..] else { panic!("no movement") };
    assert_eq!(**last_frame, Event::Servos(stance));
    assert!(is_relax(relax));
    assert!(events.contains(&Event::Camera(false)));
    assert_eq!(client.0.read(&mut [0]).unwrap(), 0);
    assert!(TcpStream::connect(robot.command_address).is_err());
    assert!(TcpStream::connect(robot.video_address).is_err());
}

/// Issue 12: a second server fails before it touches the robot.
#[test]
fn port_in_use() {
    let robot = Robot::start(Readings::default());
    let config =
        Config { command_port: robot.command_address.port(), video_port: 0, ..Config::new(Ipv4Addr::LOCALHOST.into()) };
    let hardware = fake::hardware(Readings::default(), |event| panic!("{event:?}"));
    let result = Server::start(&config, Calibration::new([[140, 0, 0]; 6]), PointsFile("unused".into()), hardware);
    assert_eq!(result.err().unwrap().kind(), ErrorKind::AddrInUse);
}
