# Recordings of the Python server

Made by `tools/record.py` from the unmodified Freenove server at submodule commit `b7d228c`, with fake hardware and a virtual clock. Do not edit them by hand.

From the repository root, set up once:

```bash
python3 -m venv .venv
```

```bash
.venv/bin/pip install -r hexapod-server/tools/requirements.txt
```

Regenerate:

```bash
.venv/bin/python hexapod-server/tools/record.py
```

Record again and compare with the saved files, without changing them:

```bash
.venv/bin/python hexapod-server/tools/record.py --check
```

## Files

| File | Contents |
|---|---|
| `leg_maths.jsonl` | All six legs at the same point, over a grid and random points, with and without calibration; one unreachable leg |
| `walking.jsonl` | Both gaits: speeds, directions, turns, body heights, changes of command |
| `posture.jsonl` | `CMD_POSITION` and `CMD_ATTITUDE`, inside and beyond their limits |
| `balance.jsonl` | Balance mode with preset IMU samples |
| `calibration.jsonl` | Each leg, saving, non-zero `point.txt` |
| `auto_relax.jsonl` | When the servos do and do not relax by themselves |
| `network.jsonl` | Bytes received on port 5002 and their effects; framing on port 8002 |
| `leds.jsonl` | First updates of each LED mode, for both PCB versions |

## Format

Each line is a JSON object with a `type` and `t`, the virtual time in seconds since the case began. Only the server's own sleeps and `idle` steps advance `t`. I2C and calculation take no time, so `t` is not the real speed of the robot.

A `case` line starts a new case with a freshly started server. Everything up to the next `case` belongs to it.

| Type | Fields |
|---|---|
| `case` | `name`; `point_txt`: file contents at start. Balance cases add `imu_start` and `imu_entry`, LED cases add `pcb` |
| `command` | `data`: a command given to the motion thread or LED code. `loops`: how many times the motion loop runs before the next step; a repeating `CMD_MOVE` does one gait cycle per loop |
| `idle` | `seconds` that pass without a command |
| `frame` | One `set_leg_angles()` call, see below |
| `relax` | `pwm` after all leg servos are switched off |
| `file` | `name`, `text`: contents of `point.txt` at this moment |
| `error` | `error`: Python exception that ended the thread. Ends the case, except in `leds.jsonl` |
| `recv`, `send` | `data`: text of one TCP read or reply |
| `motion` | `parts`: a command handed to the motion thread |
| `servo` | `channel`, `pwm`: a servo moved by `CMD_HEAD` or `CMD_CAMERA` |
| `gpio` | `pin`, `value`: 4 is servo power (1 is off), 17 is the buzzer |
| `led` | One LED update. PCB 2: `spi` bytes in hex and clock `speed`. PCB 1: `pixels`, the 24-bit values passed to `rpi_ws281x` |
| `video` | `hex`: one write to the video socket |

### Frames

| Field | Meaning |
|---|---|
| `written` | `false` if a foot was out of range and the whole frame was skipped. `angles` and `pwm` then still hold the previous frame's values |
| `feet` | `[x, y, z]` in mm for legs 1-6, each in its own leg's coordinates |
| `angles` | Servo angles in degrees for legs 1-6, joints 1-3, after calibration and limits |
| `pwm` | PCA9685 "off" count for channels 0-31 (the "on" count is 0). `4096` is relaxed, `null` is never written |
| `raw` | `leg_maths` only: `coordinate_to_angle(-z, x, y)` per leg, before mirroring and calibration. Present for skipped frames too |
| `accel`, `gyro` | Balance only: the IMU sample used |
| `imu` | Balance only: the three values of `update_imu_state()`, in return order (pitch, roll, yaw) |
| `pid` | Balance only: the two PID outputs, in call order |

The first frame of a case is the start position, written when the server starts.

### Balance input

The server averages 100 IMU readings at start-up and 100 more on entering balance mode. `imu_start` and `imu_entry` are lists of `[accel, gyro]` samples, repeated from the beginning until 100 are read. After that there is one sample per frame. The two frames after `CMD_BALANCE#1` without `accel` come from un-relaxing and from moving to the level pose.

## Limits

- Cases marked "(issue N)" record a known bug. Use them to know what changes, not as a target.
- Real threads are not reproduced. In `network.jsonl`, LED effects run inline for at most 8 updates, and motion commands stop at the `motion` line.
- Floating-point values were recorded on x86-64. Compare `feet`, `imu` and `pid` with a small tolerance, and everything else exactly.
- The fakes are based on how the server uses the libraries. They show what the server sends, not how real hardware responds.
