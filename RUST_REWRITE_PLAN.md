# Rust server rewrite plan

Goal: replace the Python server in `Freenove_Big_Hexapod_Robot_Kit_for_Raspberry_Pi/Code/Server` with a Rust server that existing clients can use unchanged, and fix the problems listed in [SERVER_ISSUES.md](SERVER_ISSUES.md).

Based on reading the code at submodule commit `b7d228c`. Stage 1 has run the Python code on a PC with fake hardware; nothing has been run on the robot. Items marked **(check)** are assumptions to confirm before relying on them.

## How to use this document

Each stage is done in its own session. At the start of a session:

1. Read this document and [SERVER_ISSUES.md](SERVER_ISSUES.md), including the handoff log below.
2. Check that the previous stage is done and its outputs exist.
3. Work only on your stage. Record anything that belongs to another stage in the handoff log.
4. Never edit the Freenove submodule.

Before finishing, run the stage's "Done when" check, tick its boxes, and update the status table and handoff log. If a check could not be run, say so there.

Run the stages in order, because each one needs the previous one's output.

## Status

| Stage | State | Branch or commit |
|---|---|---|
| 1. Record the Python behaviour | Done | `fede537` |
| 2. Port the protocol and motion maths | Done | `491586e` |
| 3. Add the server | Done | `305e722` |
| 4a. Servos and basic hardware | PC part done, nothing run on the robot yet | `stage-4a-servos` |
| 4b. IMU, LEDs and camera | Not started | |
| 5. Switch over | Not started | |

### Handoff log

Newest first. For each stage, note deviations from the plan, surprises, unfinished work, and anything the next session needs to know.

#### Stage 4a (unfinished)

Done on the PC: `CMD_SERVOPOWER#0` ends movements, the drivers are written, and the build for the Pi works. **Nothing has run on the robot**, because it was not reachable. All "on the robot" steps are still open.

To continue, on the robot:

1. The Pi runs a 64-bit system (`arm64`). Build on the Pi itself, or on a PC (see Conventions) and copy `hexapod-server`, `check_robot` and the `tests` folder. Stop the Python server.
2. Run `check_robot battery`, then `sonar` and `buzzer`. They do not touch the servos.
3. Run `check_robot servos`, with `HEXAPOD_TESTS=<tests folder>` if it was built on another computer. It cuts the servo power, replays the recordings, compares what the chips hold, and prints the I2C time per frame. Ask the user first, and have them check that the legs go limp.
4. Only then start the server, following the safety rules. It needs the robot's own `point.txt`.

Good to know:

- Without `--fake`, the server now moves the legs when it starts. The drivers refuse to run on anything but a Raspberry Pi.
- The servo power stays off from opening the hardware until `Server::start`. A second server fails at the pins, before it disturbs the servo chips.
- A failed servo write is tried once more.
- After 10 attempts without two equal readings, the battery value is the last one. Python tries forever.
- The sonar measures once per request. gpiozero smooths over several readings, so values may vary more.
- The IMU, LEDs and camera report "not supported yet" until stage 4b. Balance mode then only holds still.
- **Low battery** (added after a cell of the servo pack was drained to 0.1 V): a thread reads both packs every second. After 5 readings in a row below 6.4 V (`src/server/power.rs`), it lands the robot, cuts the servo power and beeps every 30 s. Moves and balance mode are then ignored until `CMD_SERVOPOWER#1`; if the battery is still low, the power is cut again. It cannot switch off the Raspberry Pi, which goes on draining its own pack.
- `params.json` is still not read. Only the LEDs need it, so it belongs to stage 4b.

To check on the robot:

- Whether the 6.4 V limit is too high: the voltage drops while walking, so a good battery might trigger it. Also what the servo voltage reads while GPIO 4 cuts the power.
- Whether the servo chips keep their settings while the servo power is off. If not, they must be set up again on `CMD_SERVOPOWER#1`.
- What GPIO 4 does when the program ends, that is, whether the servos keep power.
- That `/dev/gpiochip0` is the chip with the header pins.

Open question: a `CMD_MOVE` that arrives while the servo power is off still starts a walk, which becomes visible when the power returns. The plan only covers movements from before the power was cut.

#### Stage 3

The server works with fake hardware. The unmodified Python client passes `tools/check_client.py`, which operates its real window, including three connections in a row. A lost network was tested by switching off the interface in a network namespace: the robot stood still after about 5.5 s. Nothing has run on the robot.

How it behaves, where the plan left it open:

- **Stopping:** raised legs go down first (8 frames), then legs away from the normal stance step back to it, three at a time. This takes at most 40 frames, about 1.2 s. A stop, `CMD_RELAX`, a disconnect and a shutdown all do this, at any moment.
- **Other commands while walking:** position, attitude, balance and calibration also end a walk this way, but let a turn on the spot finish. A new move with the same gait waits for the end of the cycle, as in Python, because the client sends many while the joystick is dragged. At speed 2 that can take 4-5 s. A change of gait lands in between.
- **After a turn on the spot,** gait 1 no longer leaves legs 2, 4 and 6 in the air.
- **Waiting moves:** only the newest is kept, like positions and attitudes.
- **Disconnect:** also ends balance mode and turns the buzzer off. A robot that is standing still does not move. Waiting commands are dropped, except calibration.
- **A second client** can connect but is served only when the first one has gone.
- **Lost connection:** after 5 s (`LOST_AFTER`), using TCP keepalive and the TCP user timeout.
- **Battery warning:** requests during a warning do not add beeps. `CMD_BUZZER` ends it.
- **Failing threads:** a panic ends the whole program, so systemd can restart it.

Also changed: a turn on the spot with an unknown gait used to block auto-relax.

For stages 4a and 4b:

- Implement the traits in `src/hardware/mod.rs` and create a `Hardware` in `main.rs`, which now refuses to start without `--fake`. `fake.rs` shows a minimal version of each.
- `params.json` is not read yet. Only the hardware needs it.
- `servo_power` is `true` when the servos have power, which is GPIO4 low.
- A whole leg frame arrives in one `Servos::write()` call, so it can be split into block writes.
- The frame tick is `TICK` in `src/server/mod.rs`, 30 ms. Balance mode uses it too, but Python waits 20 ms there, so check this when tuning balance.
- `Battery` and `Sonar` are read in the command thread, so they must return quickly.
- The LED effects do not exist yet. `Leds::command()` gets the command and must return at once, so the effects need their own thread. Python stops the effect when the client leaves; the server does not tell `Leds` about that.
- `CMD_SERVOPOWER#0` does not end a walk, as in Python: the robot walks on when the power returns. Decided: change this at the start of stage 4a (see there).
- On the robot, check that stopping mid-step is stable, and that 5 s is long enough for normal Wi-Fi dropouts.

#### Stage 2

All recorded cases match Python or are listed as intended differences, and the independent checks pass. Nothing has run on the robot.

Deviations:

- Commands are only recognised as the first field of a line. Python finds a command name anywhere, so `foo#CMD_POWER` worked there.
- Extra check: `tools/check_fixes.py` applies the same fixes to a temporary copy of the Python code and compares all 74 changed cases, gaits included. The submodule is not touched.
- The `network` test leaves out the low-battery beeps (in "power, every reading") and the video framing. Both belong to stage 3.

Decided while fixing issue 10, to confirm on the robot:

- At speed 10, gait 2 is exactly between 36 and 54 frames. It uses 36, because 54 would make it the same as speed 9. That is 20% fewer than Python's 45 (42 of which it used), so its legs move faster.
- The ramp for gait 1's first lift starts from the current foot height. It therefore does nothing when one gait 1 cycle follows another.

For stage 3:

- `Engine` takes one command at a time through `handle()` and gives one result per `step()`. It has no queue. Call `handle()` when `is_busy()` is `false`; earlier, it drops the gait cycle where it is. Stopping mid-step (issue 15) still has to be added to the engine.
- Gait 1 ends each cycle with legs 2, 4 and 6 raised 40 mm, so a stop still lowers them in a single frame. Handle this together with issue 15.
- While `wants_imu()` is `true`, pass a sample to `step()`. Measuring the balance offsets takes 100 samples, one per step, so call `step()` without waiting for the tick or it takes 3 s instead of an instant.
- `CMD_HEAD` accepts any channel, including leg servos and channels above 31, as Python does. `servo::pulse()` limits angles to 0-180, which Python does not.
- `CMD_RELAX` does not stop a walk, as in Python: the next gait frame switches the servos back on.
- The first move after start-up lowers legs by 39 mm in one frame, because the start pose is higher than the walking stance. Python does the same.

#### Stage 1

Done on a PC with Python 3.14.10 and numpy 2.5.5. Two runs gave identical files and the submodule is unchanged. The format, and what the recordings cannot show, are in `hexapod-server/tests/fixtures/README.md`.

Deviations:

- Added a fake `rpi_ws281x`, because `led.py` imports it for every PCB version. This also made it cheap to record PCB v1 LEDs.
- The Python environment is `.venv/` in the repository root (not in git).
- Network cases also cover the video framing on port 8002.

Found while recording, for stage 2:

- Gaits other than `1` and `2` do not walk at all. The contract table said they act as gait 2; corrected.
- The gait speed is not limited. Speeds above 10 give very short cycles, and from 12 (gait 1) or 13 (gait 2) the robot does not step. Decided: limit it to 2-10 (see Decisions). The recordings include speeds 1, 11, 12 and 14.
- Changing to a different kind of motion command first writes one extra frame at the old position, to un-relax the servos. `CMD_MOVE` with x and y at `0` does not, even when it turns.
- Some moves within the allowed limits still put a foot out of range, so frames are skipped: for example gait 2, speed 10, x 25, y -25.
- Cases marked "(issue N)" and lines of type `error` record bugs. Do not reproduce those from issues 3, 5 and 6.
- Posture and balance use numpy numbers, whose `round(x, 2)` handles exact ties differently from Python's. No recorded foot position is affected, so the usual rounding is fine.

For stage 4b: `led.py` detects the Pi model itself and ignores `Pi_Version` in `params.json`.

## Inputs and outputs

| Stage | Needs | Leaves behind |
|---|---|---|
| 1 | Python source, Python with `numpy` | `tools/record.py`, recordings, a description of their format |
| 2 | Recordings | Protocol and motion library, replay tests, expected results for fixed behaviour |
| 3 | Library; a PC that can run the Python client | Working server, hardware traits, fake hardware |
| 4a | Server, robot (Raspberry Pi 4B) | Pi build, servo, battery, buzzer and sonar drivers, tuned frame tick |
| 4b | Stage 4a, robot (PCB version 2) | IMU, LED and camera drivers, tuned balance |
| 5 | Tested server | systemd service, install and rollback instructions |

## Conventions

Paths are relative to `hexapod-server/`.

| Path | Contents |
|---|---|
| `src/protocol/` | Line buffer, command parser, replies |
| `src/motion/` | Motion engine, command queue, landing, leg maths, gaits, IMU filter, servo channels |
| `src/server/` | Threads, sockets, `point.txt` |
| `src/hardware/` | Hardware traits, drivers and the fake robot |
| `examples/check_robot.rs` | Checks parts of the real robot without moving it |
| `src/leds/` | Stage 4b |
| `src/main.rs` | Options, signals, starts the server |
| `assets/test-video/` | Frames of the fake camera |
| `tools/record.py` | Recording script |
| `tools/check_fixes.py` | Compares fixed behaviour with Python code that has the same fixes |
| `tools/check_client.py` | Operates the unmodified Python client against the server |
| `tools/test_lost_connection.sh` | Runs the lost-network test in its own network namespace |
| `tests/common/` | Reads, replays and compares recordings |
| `tests/fixtures/` | Recordings, one JSON Lines file per scenario, plus a `README.md` describing the format |
| `tests/expected/` | Rust results for cases that a bug fix changed on purpose |
| `tests/` | Replay and server tests |

It is a single crate. `protocol` and `motion` do no I/O, and neither may depend on `server` or `hardware`.

Build with `cargo build` and test with `cargo test`. Fill in the rest once they work:

| Task | Command |
|---|---|
| Regenerate the recordings | From the repository root: `.venv/bin/python hexapod-server/tools/record.py` (setup is in `tests/fixtures/README.md`) |
| Check the recordings are up to date | The same with `--check` |
| Check the fixes against patched Python | From the repository root: `.venv/bin/python hexapod-server/tools/check_fixes.py` |
| Save new expected results | `UPDATE_EXPECTED=1 cargo test --test replay_motion` |
| Run with fake hardware | `cargo run -- --fake --listen 127.0.0.1` |
| Test a lost network | `tools/test_lost_connection.sh` |
| Check with the Python client | `cargo build`, then `python3 tools/check_client.py` (packages are listed in the script) |
| Build for the Pi, 64-bit | Once: `rustup target add aarch64-unknown-linux-musl`. Then `cargo build --release --target aarch64-unknown-linux-musl --bins --example check_robot` |
| Build for the Pi, 32-bit | The same with `armv7-unknown-linux-musleabihf` |
| Check parts of the robot | On the Pi: `./check_robot battery`, `sonar`, `buzzer` or `servos` |

## Decisions

- The robot has a Raspberry Pi 4B and PCB version 2. Other hardware is not tested, and LEDs on PCB version 1 are not supported.
- The Rust code goes in `hexapod-server/` in this repo. The Freenove folder is a submodule and stays untouched.
- One program, using plain threads and channels. There is one client at a time, so async adds little.
- One thread owns all motion and servo output.
- Hardware sits behind traits, with a fake version for running on a PC.
- The Qt server window is replaced by a systemd service.
- The Python behaviour is reproduced first. Bugs are fixed afterwards, in separate commits.
- Gait speed is limited to 2-10, the documented range. This differs from Python on purpose: lower values act as 2 and higher values as 10.
- `CMD_SERVOPOWER#0` also ends any walk or balancing. This differs from Python on purpose, so that the robot does not walk on when the power returns.
- A low battery ends any movement and cuts the servo power. Python only beeps when a client asks for the voltage, but the batteries have no protection of their own.

## Compatibility contract

Where the code and `robot_control_communication_protocol.md` disagree, follow the code.

### Ports

| Port | Format |
|---|---|
| 5002 | UTF-8 text commands, `CMD_X#arg#arg\n` |
| 8002 | Repeated JPEG frames (400x300), each preceded by its length as a 4-byte little-endian unsigned integer |

Both listen on the `wlan0` address by default.

### Commands

| Command | Behaviour to keep |
|---|---|
| `CMD_MOVE#gait#x#y#speed#angle` | Gait `1` or `2`; any other gait does not walk. Speed is limited to 2-10 (Python does not limit it). x and y limited to ±35. Repeats until replaced, except when x and y are both `0`: then it runs once. |
| `CMD_POSITION#x#y#z` | x and y limited to ±40, z to ±20. Changes the body height used by later commands. |
| `CMD_ATTITUDE#roll#pitch#yaw` | Each limited to ±15 |
| `CMD_BALANCE#0\|1` | Starts or stops balance mode |
| `CMD_CALIBRATION` | Resets to the calibration pose and disables auto-relax until the next motion command. Not in the protocol document. |
| `CMD_CALIBRATION#one..six#x#y#z` | Sets one leg's calibration |
| `CMD_CALIBRATION#save` | Writes `point.txt` |
| `CMD_HEAD#channel#angle` | Uses servo angles (0-180), not the documented -90 to 90 |
| `CMD_CAMERA#x#y` | x limited to 50-180, y to 0-180 |
| `CMD_LED#r#g#b` | Sets the colour and restarts the current mode |
| `CMD_LED_MOD#0..5` | Sets the mode. `0` turns the LEDs off but keeps the previous mode. |
| `CMD_BUZZER#0\|1` | `1` is on |
| `CMD_SONIC` | Replies `CMD_SONIC#<cm>\n`, one decimal |
| `CMD_POWER` | Replies `CMD_POWER#<v1>#<v2>\n`, in Python float format (`8.0`, not `8` or `8.00`) |
| `CMD_RELAX` | Toggles between relaxed and active |
| `CMD_SERVOPOWER#0\|1` | `0` cuts servo power immediately (GPIO4 high) and ends any walk or balancing (Python walks on when the power returns). `1` restores power. |

Servos also relax after 10 seconds without a motion command.

### Files and options

- `point.txt`: six lines of three tab-separated integers. Accept trailing tabs.
- `params.json`: `Pcb_Version` and `Pi_Version`, each 1 or 2. If it is missing, exit with a clear error instead of prompting. With `Pcb_Version` 1, log that LEDs are not supported and run without them.
- The server always runs without a UI. The Python `-t` and `-n` options are not carried over.

## Architecture

```text
5002 -> line buffer -> parser -> typed Command -+-> motion thread -> servos + IMU
                                                +-> LED thread
                                                +-> buzzer / battery / sonar
8002 <- latest JPEG frame <- camera
```

- **Motion:** a state machine that advances one frame per tick, so it can react to new commands between frames.
- **Command queue:** blocking and ordered. Consecutive position or attitude updates collapse to the newest. Calibration commands are never dropped. A stop replaces any pending move.
- **PCA9685 access:** the head servos share a chip with leg servos, so all servo writes go through one owner.
- **Video:** a slow client skips frames instead of building up delay.

### Hardware

| Part | Connection | Approach |
|---|---|---|
| Servos (2x PCA9685) | I2C `0x40`, `0x41` | Linux I2C interface, block writes |
| IMU (MPU6050) | I2C `0x68` | Linux I2C interface |
| Battery (ADS7830) | I2C `0x48` | Linux I2C interface, with a retry limit |
| Servo power, buzzer | GPIO 4, 17 | Linux GPIO character device |
| Sonar | GPIO 27 trigger, 22 echo | Kernel edge timestamps, with a timeout |
| LEDs (PCB v2) | SPI0 | Linux SPI interface |
| Camera | CSI | `rpicam-vid` child process producing MJPEG, split into frames **(check options and JPEG format)** |

The robot has a Pi 4B. These Linux interfaces should cover the Pi 5 as well, but that is not tested.

## Code facts that are easy to miss

**Servo channels.** Channels 0-15 are on `0x41`. Channels 16-31 are on `0x40`, as channel minus 16.

| Leg | Joint 1 | Joint 2 | Joint 3 |
|---|---|---|---|
| 1 | 15 | 14 | 13 |
| 2 | 12 | 11 | 10 |
| 3 | 9 | 8 | **31** |
| 4 | 22 | 23 | **27** |
| 5 | 19 | 20 | 21 |
| 6 | 16 | 17 | 18 |

The head uses channels 0 and 1.

**Motion:**

- `update_imu_state()` returns pitch, roll, yaw, but the caller names them roll, pitch, yaw. Keep which angle drives which axis; correcting the names on one side only would swap the balance axes (issue 18).
- Every gait cycle restarts from the stored body position. Only the body height carries over between commands.
- `CMD_MOVE` with x and y at `0` but a non-zero angle still turns the robot for one cycle.
- Legs 1-3 and 4-6 convert joint angles to servo angles differently, because they are mirrored.
- If any foot position is out of range, the whole frame is skipped, not just that leg.

## Handling the known issues

Numbers refer to [SERVER_ISSUES.md](SERVER_ISSUES.md).

| Issue | Approach |
|---|---|
| 1. Clients cannot reconnect | Keep the listeners open; an empty read always ends the session |
| 2. Keeps walking after a disconnect | Stop motion when the session ends. Use TCP keepalive to detect lost Wi-Fi; this needs no client change. |
| 3. Malformed command kills a thread | The parser returns an error, which is logged, and the command is ignored |
| 4. Commands lost during a movement | Command queue |
| 5. Split commands dropped | Buffer until `\n`, with a maximum line length |
| 6. `CMD_BALANCE#0` never cleared | Typed commands are consumed once; balance off is a state change |
| 7. Recalibration has no effect | Apply the new offsets |
| 8. Quaternion typo | Correct the term and calculate from the old values |
| 9. Shared PID | One controller per axis |
| 10. Feet jump at cycle end | Round the frame count to a multiple of 8 (gait 1) or 18 (gait 2), and ramp gait 1's first lift |
| 11. Broken shutdown | One shutdown path: stop threads, close sockets, relax servos |
| 12. Server starts twice | Only one start path |
| 13. Busy loops | Blocking waits |
| 14. Too many I2C writes | Register auto-increment; about 4 block writes per frame instead of 72 |
| 15. Gait cannot be interrupted | Check for commands every frame; lower raised legs before stopping |
| 16. Beeps block commands | Run beeps outside the command thread |
| 17. No authentication | Cannot be fixed without changing clients. Keep to `wlan0` and a trusted network or VPN. |
| 18. Roll and pitch names swapped | Name angles by axis (`about_x`, `about_y`) and keep the current mapping; confirm it on the robot in stage 4b |

**Walking speed:** a Python frame takes an estimated 31 ms: 21 ms of I2C writes plus a 10 ms delay. Keeping only the delay could make the robot walk 2-3 times faster. Start with a fixed 30 ms tick and tune it on the robot.

## Verification with the recordings

The recordings in `tests/fixtures/` are the answer key. Their format is described in `tests/fixtures/README.md`.

### Replay tests

For each `case`, start a fresh motion engine with the recorded `point.txt`, replay the `command` and `idle` lines, and compare every frame in calculation order: `feet`, `raw` (leg maths only), `angles`, `pwm`. Report the case, frame and first field that differs, since that shows which calculation is wrong.

Compare `feet`, `imu` and `pid` with a small tolerance, and everything else exactly.

| Stage | Recordings | What they check |
|---|---|---|
| 2 | `leg_maths`, then `calibration`, `posture`, `walking`, `balance`, `auto_relax` | Motion maths, from simple to complex |
| 2 | `network` | Parsing and exact replies |
| 3 | `network` | The same bytes over a real TCP connection |
| 4a | `walking`, `posture` | PWM values read back from the PCA9685 chips, with servo power off **(check that the chips still respond)** |
| 4b | `leds`, `balance` | LED bytes; balance maths before retuning |

### Where Rust should differ from Python

**Bugs that are not copied (issues 3, 5 and 6):** cases marked "(issue N)" and `error` lines show the old failure. Test the correct result instead: for example, a bad command is ignored and the next one still works. Keep an explicit list of these cases in the tests, each with its reason.

**Bugs that are copied first, then fixed (issues 7-10):** match Python fully and commit. Then, for each fix:

1. Never change `tests/fixtures/`. The recorder can only reproduce the old Python behaviour.
2. List the cases the fix may change. Any other difference fails the test.
3. Check the fix independently, because Rust's own output cannot prove that Rust is right:
   - **Gait (issue 10):** each foot ends the cycle where it started, with no large jumps between frames.
   - **Balance (issues 7-9):** compare with a temporary copy of the Python code that has the same fix. Never edit the submodule.
4. Then save the new Rust results in `tests/expected/`, to catch later regressions.

### What the recordings cannot check

Real timing, threads, reconnecting and stopping mid-step need their own tests in stage 3. Physical movement has to be checked on the robot.

## Stages

### 1. Record the Python behaviour

Write `hexapod-server/tools/record.py`, which runs the unmodified Python code on a PC with fake hardware.

- **Fake modules:**
  - `smbus`: stores register writes and returns preset battery readings
  - `mpu6050`: plays back fixed samples
  - `gpiozero`: logs pin changes and returns a preset distance
  - `spidev`: logs LED bytes
  - `picamera2`, `libcamera`: empty stubs
  - `rpi_ws281x`: logs LED colours
- **Isolation:** run in a temporary copy with its own `point.txt` and `params.json`.
- **Repeatability:** use a virtual clock for `time.sleep` and `time.time`. Call `condition_monitor()` and `receive_commands()` directly; the fakes supply input and raise an exception to end the loops.
- **Output:** after each `set_leg_angles()`, save one JSON line with foot positions, leg angles and final PWM register values.

Scenarios:

- [x] Leg maths: a grid of foot positions, including unreachable ones
- [x] Walking: both gaits, speeds 2-10, several directions and turning angles
- [x] Position and attitude, at and beyond their limits
- [x] Balance with preset IMU samples
- [x] Calibration: each leg, save, and a non-zero `point.txt`
- [x] Auto-relax
- [x] Network: raw bytes in, exact replies out
- [x] LEDs: first frames of each mode

**Done when:** two runs produce identical files, and the submodule is unchanged.

### 2. Port the protocol and motion maths

- [x] Command parser and reply formatting
- [x] Leg maths, calibration, posture, gaits
- [x] IMU filter and PID
- [x] Tests that replay the recordings, as described in [Verification with the recordings](#verification-with-the-recordings)

Match Python's rounding: halves round to the nearest even number, and some intermediate values are rounded to two decimals.

First match Python, apart from the bugs that are not copied, and commit.

Next, limit the gait speed to 2-10, in its own commit. Only the eight walking cases marked "(outside 2-10)" may change. They use the same move as the first cycle of the speed 2 and speed 10 cases, so the Python recordings can check them: speed 1 must match the first cycle of speed 2, and speeds 11, 12 and 14 the first cycle of speed 10, for the same gait.

- [x] Limit the gait speed

Then fix issues 7-10 in separate commits, following [Where Rust should differ from Python](#where-rust-should-differ-from-python). Issue 10 needs two commits, in this order:

- [x] Round the frame count. Gait 1 at speed 8 (48 frames) and gait 2 at speed 6 (108 frames) already have suitable counts, so they must not change.
- [x] Ramp gait 1's first lift. This changes foot heights in every gait 1 case, but not horizontal positions or gait 2.

**Done when:** every recorded case either matches Python or is on the list of intended differences, and the independent checks pass for each fix.

### 3. Add the server

- [x] Command and video listeners
- [x] Motion thread, command queue and shutdown
- [x] Fake hardware mode with test video frames
- [x] Option to listen on another address, since a PC may have no `wlan0`
- [x] Replay the `network` recordings over TCP
- [x] Tests for reconnecting, split and malformed commands, commands sent mid-movement, stopping mid-step, and lost connections

Don't copy the Python threading and socket bugs; test for the correct behaviour instead.

**Done when:** the unmodified Python client works against it on a PC, including reconnecting.

### 4. Add the real hardware

This stage is split into two sessions. Safety rules for both:

- **Ask the user before running anything that can move the servos**, and wait for a clear yes. This includes starting the server, because it moves the legs to their start position.
- Never run the Rust and Python servers at the same time.
- Test with the robot supported and its legs off the ground first. Move to the ground only when the user agrees.
- The user must be at the robot, with a way to cut power within reach.

#### 4a. Servos and basic hardware

Do this first, on the PC, before connecting any hardware:

- [x] Make `CMD_SERVOPOWER#0` end any walk or balancing. The client's "Relax" button sends it, and the robot must not walk on when the button is pressed again.
  - Cut the power first and without waiting for the motion thread.
  - Then end the movement and drop waiting commands except calibration, as on a disconnect.
  - `CMD_SERVOPOWER#1` only restores power. The legs may still jump to their current position then; check how strongly on the robot.
  - Test on the PC: walk, power off, power on, and the robot does not walk until the next move command. Do the same for balance mode and a turn on the spot.

Then on the robot:

- [ ] Find out whether the Pi runs a 64-bit or 32-bit system (`dpkg --print-architecture`: `arm64` or `armhf`), and build for it
- [ ] Battery (moves nothing, so it checks I2C safely)
- [ ] With servo power off, replay `walking` and `posture` and compare the PWM values read back from the chips
- [ ] Servo power, then servos
- [ ] Buzzer and sonar
- [ ] Measure I2C time per frame; try 400 kHz if every device works reliably
- [ ] Tune the frame tick

**Done when:** the robot walks like it does with the Python server, and stop, disconnect and lost Wi-Fi all stop it on the ground.

#### 4b. IMU, LEDs and camera

- [ ] IMU: tilt about one axis at a time to confirm the axis mapping (issue 18)
- [ ] Balance: replay the recordings, then retune on the robot
- [ ] LEDs: bytes match the "pcb 2" recordings, then check by eye. The "pcb 1" cases are not needed. If colours flicker, check whether the SPI clock changes with the Pi's core frequency.
- [ ] Camera

**Done when:** balance, every LED mode and video work with the unmodified Python client.

### 5. Switch over

- [ ] systemd service
- [ ] Install and rollback instructions
- [ ] Keep the Python server as a fallback; never run both at once

**Done when:** the server starts at boot and survives an extended test run.

## Open questions

- Is the Freenove phone app used? If so, test it too; its source is not in this repo.

## What the PC tests cannot prove

Real I2C timing, camera output, sensor noise and physical movement can only be checked on the robot, in stage 4.
