# Server: known bugs and bottlenecks

Review of `Code/Server` at commit `b7d228c`. Line numbers refer to that commit.

**How each issue was checked**

- **Reproduced**: seen when running the real `server.py` / `control.py` on a PC with stubbed hardware.
- **Code reading**: found by reading the source, not run.

Nothing has been tested on a Raspberry Pi or a real robot.

## Summary

| # | Issue | Severity | Checked by |
|---|---|---|---|
| 1 | [Clients cannot reconnect](#1-clients-cannot-reconnect) | Critical | Reproduced |
| 2 | [Robot keeps walking after a disconnect](#2-robot-keeps-walking-after-a-disconnect) | Critical | Reproduced |
| 3 | [A malformed command kills a thread](#3-a-malformed-command-kills-a-thread) | Critical | Reproduced (motion thread), code reading (command thread) |
| 4 | [Commands are lost during a movement](#4-commands-are-lost-during-a-movement) | High | Reproduced |
| 5 | [Commands split across TCP reads are dropped](#5-commands-split-across-tcp-reads-are-dropped) | High | Code reading |
| 6 | [`CMD_BALANCE#0` is never cleared](#6-cmd_balance0-is-never-cleared) | Medium | Reproduced |
| 7 | [Balance recalibration has no effect](#7-balance-recalibration-has-no-effect) | Medium | Reproduced |
| 8 | [Typo in the quaternion update](#8-typo-in-the-quaternion-update) | Medium | Code reading |
| 9 | [Roll and pitch share one PID controller](#9-roll-and-pitch-share-one-pid-controller) | Medium | Code reading |
| 10 | [Feet jump at the end of a gait cycle](#10-feet-jump-at-the-end-of-a-gait-cycle) | Medium | Reproduced |
| 11 | [Shutdown is broken](#11-shutdown-is-broken) | Medium | Qt error reproduced separately, rest code reading |
| 12 | [`-t` without `-n` starts the server twice](#12--t-without--n-starts-the-server-twice) | Medium | Code reading |
| 13 | [Busy loops use 100% CPU](#13-busy-loops-use-100-cpu) | High | Reproduced (motion thread), code reading (`main.py`) |
| 14 | [Servo updates use too many I2C writes](#14-servo-updates-use-too-many-i2c-writes) | High | Write count reproduced, timing estimated |
| 15 | [Gait cycles cannot be interrupted](#15-gait-cycles-cannot-be-interrupted) | High | Code reading, timing estimated |
| 16 | [Low-battery beeps block commands](#16-low-battery-beeps-block-commands) | Low | Code reading |
| 17 | [No authentication](#17-no-authentication) | Depends on network | Code reading |
| 18 | [Roll and pitch names are swapped between files](#18-roll-and-pitch-names-are-swapped-between-files) | Low | Code reading |

## Critical bugs

### 1. Clients cannot reconnect

**Where:** `main.py:26,49,57`, `server.py:128,133`

`main.py` sets `server.tcp_flag`, but `server.py` checks `is_tcp_active`, which is never set to true. When a client disconnects, `recv()` returns an empty string forever. The command thread spins, printing `['']`, and the listening socket stays closed, so new connections are refused.

With `is_tcp_active` set to true in the test, reconnecting worked.

**Fix:** use one flag name in both files, and always leave the receive loop on an empty read.

### 2. Robot keeps walking after a disconnect

**Where:** `control.py:159-167`, `server.py:206`

A non-zero `CMD_MOVE` stays in `command_queue` and repeats until another command replaces it. Nothing clears it on disconnect, so the robot walks on. This still happens with issue 1 fixed.

**Fix:** stop the motion on disconnect. Also add a timeout for lost Wi-Fi, where the disconnect may not be noticed. The timeout needs a client heartbeat or repeated move commands.

### 3. A malformed command kills a thread

**Where:** `control.py:142-144,151-153,181-213,331-337`, `server.py:146,183,186-187,200`

Arguments are converted with `int()` or indexed without error handling:

- `CMD_MOVE#1#abc#0#10#0` raises `ValueError` and ends the motion thread. The robot cannot move until the server restarts.
- `CMD_HEAD#0#abc`, or `CMD_BUZZER` with no argument, ends the command thread.

**Fix:** validate commands when they arrive, and catch and log errors per command in both threads.

## Other bugs

### 4. Commands are lost during a movement

**Where:** `control.py:147,158,162,218`

`command_queue` is a single slot. It is cleared after an action finishes, which also erases any command that arrived in the meantime. In the test, a `CMD_POSITION` sent during a turn in place was never executed.

**Fix:** take the command and clear the slot together, under a lock, before running it. A `queue.Queue` or a `Condition` would also work.

### 5. Commands split across TCP reads are dropped

**Where:** `server.py:126,137-140`

TCP does not preserve message boundaries. If a read ends in the middle of a command, that part is discarded, and the remainder is later parsed as a separate command.

**Fix:** keep the incomplete tail in a buffer and prepend it to the next read.

### 6. `CMD_BALANCE#0` is never cleared

**Where:** `control.py:168-174`

Only `CMD_BALANCE#1` clears the slot. After `CMD_BALANCE#0` the slot stays occupied, so the 10-second servo auto-relax does not run until another command clears it. Unknown commands get stuck the same way.

**Fix:** clear the slot for every command, including unknown ones.

### 7. Balance recalibration has no effect

**Where:** `control.py:316`, `imu.py:38,82-87`

Entering balance mode measures new sensor offsets and stores them in `Error_value_accel_data` and `Error_value_gyro_data`. The IMU code reads `error_accel_data` and `error_gyro_data`, so it keeps the offsets from startup.

**Fix:** assign to `error_accel_data` and `error_gyro_data`.

### 8. Typo in the quaternion update

**Where:** `imu.py:114`

The last term is `self.quaternion_y * self.quaternion_x`. It should be `self.quaternion_y * gyro_x`. Lines 111-114 also update the quaternion in place, so later lines mix old and new values.

**Fix:** correct the term, and calculate all four values from the old quaternion before assigning them.

### 9. Roll and pitch share one PID controller

**Where:** `control.py:20,323-324`, `pid.py:18-29`

Both axes call the same `Incremental_PID`, which stores the last error. The derivative for one axis is therefore calculated from the other axis's error.

**Fix:** create one controller per axis.

### 10. Feet jump at the end of a gait cycle

**Where:** `control.py:334-336,349-404`

The number of frames `F` does not always divide evenly into the gait phases, so the feet do not finish where the next cycle starts. The largest horizontal error measured was 15.6 mm (gait 2, speed 10). At speed 9, gait 2 also ended 11.8 mm too low.

Gait 1 also starts by raising three legs 40 mm in a single frame (`control.py:356`).

**Fix:** round `F` to a multiple of 8 for gait 1 and 18 for gait 2.

### 11. Shutdown is broken

**Where:** `main.py:65-79,95`, `server.py:66-72`, `Thread.py`

- `closeEvent` uses `server_socket` and `server_socket1`, which do not exist. The error is hidden by a bare `except`.
- The servos are not relaxed on exit.
- With `-n`, Ctrl+C calls `close()` on a Qt window that was never initialised, which raises `RuntimeError`. The remaining threads can keep the process alive.
- `stop_server()` does not close the listening sockets.
- `stop_thread()` cannot interrupt a thread blocked in `accept()`. It also does not wait for threads to finish, so old and new LED effects can briefly overlap.

**Fix:** use a stop event, close the sockets to unblock threads, join the threads, and relax the servos.

### 12. `-t` without `-n` starts the server twice

**Where:** `main.py:18-30`

The UI starts the server automatically, then `-t` starts it again. `SO_REUSEPORT` lets both sets of sockets listen on the same ports, so a connection may reach the wrong one.

**Fix:** skip the second start if the server is already running, and use `SO_REUSEADDR`.

### 18. Roll and pitch names are swapped between files

**Where:** `imu.py:122-128,141`, `control.py:274-283,322-325`

`update_imu_state()` returns pitch, roll, yaw, but both callers unpack the result as roll, pitch, yaw.

In balance mode this appears to be a naming problem only. The two files use different axis conventions:

| Rotation about | Name in `imu.py` | Name in `control.py` |
|---|---|---|
| X | roll | pitch |
| Y | pitch | roll |

The swapped unpacking therefore sends each angle to the matching axis. Changing only the return order or only the unpacking would swap the balance axes. This assumes the IMU's X and Y axes line up with the robot's, which has not been checked on the robot.

The test code at the end of `imu.py` does print the two angles under the wrong names.

**Fix:** use one axis convention in both files, or name the values by axis (`about_x`, `about_y`), without changing which angle drives which axis. Check by tilting the robot about one axis at a time.

## Bottlenecks

### 13. Busy loops use 100% CPU

**Where:** `control.py:134`, `main.py:92-93`

`condition_monitor` polls without sleeping and used 100% of a core while idle. `main.py -n` has a second loop of the same kind. Python threads share one interpreter lock, so these loops also slow down the video and command threads.

**Fix:** wait on a `Condition` or queue in `condition_monitor`, and on an `Event` in `main.py`.

### 14. Servo updates use too many I2C writes

**Where:** `pca9685.py:59-64`, `control.py:97-119`

Each servo takes four separate writes, so 18 servos need 72 writes per frame. At 100 kHz this is an estimated 21 ms, on top of the 10 ms delay between frames. `setup.py` does not set an I2C speed, so 100 kHz is an assumption.

**Fix:** enable register auto-increment on the PCA9685 and use block writes. Raise the bus speed to 400 kHz if every device on it works reliably. Faster frames also speed up walking, so retune the frame delay.

### 15. Gait cycles cannot be interrupted

**Where:** `control.py:329-404`

A new command, including stop, waits for the current cycle to finish. At the slowest speed that is an estimated 4-5 s for gait 1 and 6 s for gait 2. `CMD_RELAX` is not a reliable stop either, because the next gait frame turns the servos back on. `CMD_SERVOPOWER#0` acts immediately.

**Fix:** check for a new command on every frame, and lower raised legs before stopping.

### 16. Low-battery beeps block commands

**Where:** `server.py:153-158`

The warning sleeps for 0.75 s in the command thread. The client requests the battery level every 3 s, so commands are delayed each time while the battery is low.

**Fix:** run the beeps in a background thread.

## Security

### 17. No authentication

**Where:** `server.py:53-64`

Anyone who can reach ports 5002 and 8002 on the Wi-Fi interface can control the robot or watch the camera. Traffic is not encrypted.

**Fix:** use a trusted network, or add a shared token or a VPN.

## Suggested order

1. Issues 1-3: safety and recovery.
2. Issues 4, 5, 6 and 13: these share the same command-handling code.
3. Issue 15, so the robot stops promptly.
4. Issues 7-9 and 18: balance mode. Retest on the robot, because the tuning may change.
5. The rest.
