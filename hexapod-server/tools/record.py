#!/usr/bin/env python3
"""Record how the unmodified Freenove Python server behaves, using fake hardware.

    record.py            regenerate tests/fixtures/*.jsonl
    record.py --check    record again and compare with the saved files

The output format is described in tests/fixtures/README.md.

The Python sources are copied to a temporary folder and run from there, so the
submodule is never written to. The fakes replace only hardware modules, the
clock, thread start-up and the command that detects the Pi model.
"""

import argparse
import contextlib
import itertools
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
import threading
import time
import types
import warnings
from pathlib import Path

sys.dont_write_bytecode = True

PROJECT = Path(__file__).resolve().parent.parent
SUBMODULE = PROJECT.parent / "Freenove_Big_Hexapod_Robot_Kit_for_Raspberry_Pi"
SOURCE = SUBMODULE / "Code" / "Server"
FIXTURES = PROJECT / "tests" / "fixtures"
EXPECTED_COMMIT = "b7d228cc870b0a802d3768bfcf742f85fa8695f6"

DEFAULT_POINTS = [[140, 0, 0]] * 6
OFFSET_POINTS = [[140, 5, 3], [135, 0, -6], [146, -8, 0], [140, 10, 10], [131, -4, 7], [150, 3, -12]]
STILL = ([0.0, 0.0, 9.8], [0.0, 0.0, 0.0])


class StopRecording(BaseException):
    """Ends the server's endless loops. Not an Exception, so nothing swallows it."""


# --- Recorder state ---------------------------------------------------------


class Clock:
    """Virtual time, kept in whole microseconds so it never drifts."""

    def __init__(self):
        self.us = 0
        self.on_monitor_loop = None
        self._loop_line = None

    def reset(self):
        self.us = 1_000_000_000
        self.on_monitor_loop = None

    def sleep(self, seconds):
        self.us += round(seconds * 1_000_000)

    def time(self):
        # condition_monitor() reads the time first thing in every iteration.
        # That call is where the next scripted command is delivered. It also
        # reads the time when auto-relaxing, which must not deliver anything.
        frame = sys._getframe(1)
        if self.on_monitor_loop and frame.f_code.co_name == "condition_monitor":
            if self._loop_line is None:
                self._loop_line = frame.f_lineno
            if frame.f_lineno == self._loop_line:
                self.on_monitor_loop()
        return self.us / 1_000_000

    def elapsed(self):
        return (self.us - 1_000_000_000) / 1_000_000


class Recorder:
    def __init__(self):
        self.lines = []
        self.hidden = set()

    def emit(self, kind, **fields):
        if kind not in self.hidden:
            self.lines.append({"type": kind, "t": clock.elapsed(), **fields})

    def take(self):
        lines, self.lines = self.lines, []
        return lines


clock = Clock()
rec = Recorder()


# --- Fake hardware ----------------------------------------------------------


class Bus:
    """State behind every fake SMBus object."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.registers = {0x40: {}, 0x41: {}}
        self.adc = {}
        self.adc_command = None
        self.writes = 0
        self.in_frame = False

    def channel(self, channel):
        """The (on, off) counts of a servo channel, or None if never written."""
        regs = self.registers[0x41 if channel < 16 else 0x40]
        base = 0x06 + 4 * (channel % 16)
        if base not in regs:
            return None
        return regs[base] | regs[base + 1] << 8, regs[base + 2] | regs[base + 3] << 8

    def pwm(self):
        """The 'off' count of all 32 channels. 4096 means relaxed."""
        result = []
        for channel in range(32):
            value = self.channel(channel)
            if value is None:
                result.append(None)
                continue
            on, off = value
            # The server only ever writes (0, pulse) or (4096, 4096).
            assert on == 0 and off < 4096 or on == off == 4096, (channel, on, off)
            result.append(off)
        return result


bus = Bus()


class FakeSMBus:
    def __init__(self, number):
        assert number == 1

    def write_byte_data(self, address, register, value):
        assert 0 <= value <= 255, value
        bus.registers[address][register] = value
        bus.writes += 1
        # The fourth byte of a channel written outside a frame: a head servo.
        if not bus.in_frame and 0x06 <= register <= 0x45 and (register - 0x06) % 4 == 3:
            channel = (register - 0x06) // 4 + (16 if address == 0x40 else 0)
            rec.emit("servo", channel=channel, pwm=bus.channel(channel)[1])

    def read_byte_data(self, address, register):
        return bus.registers[address].get(register, 0)

    def write_byte(self, address, value):
        assert address == 0x48
        bus.adc_command = value

    def read_byte(self, address):
        assert address == 0x48
        readings = bus.adc[bus.adc_command]
        return readings.pop(0) if len(readings) > 1 else readings[0]

    def close(self):
        pass


class Imu:
    """Samples for the fake MPU6050.

    The server averages 100 readings at start-up and again when it enters
    balance mode; `start` and `entry` are repeated to supply those. `samples`
    then gives one reading per balance frame.
    """

    def __init__(self):
        self.reset()

    def reset(self, samples=(), start=(STILL,), entry=(STILL,)):
        self.samples = list(samples)
        self.start = list(start)
        self.entry = list(entry)
        self.reads = 0
        self.current = None
        self.on_last_sample = None

    def accel(self):
        index = self.reads
        self.reads += 1
        if index < 100:
            self.current = self.start[index % len(self.start)]
        elif index < 200:
            self.current = self.entry[index % len(self.entry)]
        elif index - 200 < len(self.samples):
            self.current = self.samples[index - 200]
        else:
            raise StopRecording
        return dict(zip("xyz", self.current[0]))

    def gyro(self):
        if self.reads - 200 == len(self.samples) and self.on_last_sample:
            self.on_last_sample()
        return dict(zip("xyz", self.current[1]))


imu_input = Imu()


class FakeMpu6050:
    ACCEL_RANGE_2G = 0x00
    GYRO_RANGE_250DEG = 0x00

    def __init__(self, address, bus):
        assert (address, bus) == (0x68, 1)

    def set_accel_range(self, value):
        pass

    def set_gyro_range(self, value):
        pass

    def get_accel_data(self):
        return imu_input.accel()

    def get_gyro_data(self):
        return imu_input.gyro()


class FakeOutputDevice:
    def __init__(self, pin):
        self.pin = pin

    def on(self):
        rec.emit("gpio", pin=self.pin, value=1)

    def off(self):
        rec.emit("gpio", pin=self.pin, value=0)

    def close(self):
        pass


class FakeDistanceSensor:
    distances = []  # metres, one per reading

    def __init__(self, echo, trigger, max_distance):
        assert (echo, trigger) == (22, 27)

    @property
    def distance(self):
        return self.distances.pop(0)

    def close(self):
        pass


class Leds:
    """Counts LED updates and ends the endless effects after `limit` of them."""

    limit = None
    shown = 0

    @classmethod
    def start(cls, limit):
        cls.limit, cls.shown = limit, 0

    @classmethod
    def show(cls, **fields):
        if cls.limit is not None and cls.shown >= cls.limit:
            raise StopRecording
        cls.shown += 1
        rec.emit("led", **fields)


class FakeSpiDev:
    def open(self, bus_number, device):
        assert (bus_number, device) == (0, 0)

    def xfer(self, data, speed):
        Leds.show(speed=speed, spi=bytes(data).hex())

    def close(self):
        pass


class FakeNeoPixel:
    def __init__(self, count, pin, frequency, dma, invert, brightness, channel):
        self.pixels = [0] * count

    def begin(self):
        return 0

    def setPixelColor(self, index, color):
        self.pixels[index] = color

    def show(self):
        Leds.show(pixels=[f"{pixel:06x}" for pixel in self.pixels])


class FakeCamera:
    started = False

    def __init__(self, *args, **kwargs):
        pass

    def __getattr__(self, name):
        return lambda *args, **kwargs: None


class FakeThread:
    """Never runs in parallel. LED effects run for a few updates, inline."""

    led_updates = 8
    ident = None

    def __init__(self, target, args=()):
        self.target, self.args = target, args

    def start(self):
        if self.target.__name__ != "process_light_command":
            return
        started_at = clock.us
        Leds.start(self.led_updates)
        with contextlib.suppress(StopRecording):
            self.target(*self.args)
        Leds.start(None)
        clock.us = started_at


def fake_module(name, **members):
    module = types.ModuleType(name)
    module.__dict__.update(members)
    sys.modules[name] = module


def install_fakes():
    fake_module("smbus", SMBus=FakeSMBus)
    fake_module("mpu6050", mpu6050=FakeMpu6050)
    fake_module(
        "gpiozero",
        OutputDevice=FakeOutputDevice,
        DistanceSensor=FakeDistanceSensor,
        PWMSoftwareFallback=type("PWMSoftwareFallback", (Warning,), {}),
        DistanceSensorNoEcho=type("DistanceSensorNoEcho", (Warning,), {}),
    )
    fake_module("spidev", SpiDev=FakeSpiDev)
    # led.py imports this even when the PCB version does not use it.
    fake_module("rpi_ws281x", Adafruit_NeoPixel=FakeNeoPixel, Color=lambda r, g, b: r << 16 | g << 8 | b)
    fake_module("picamera2", Picamera2=FakeCamera, Preview=FakeCamera)
    fake_module("picamera2.encoders", H264Encoder=FakeCamera, JpegEncoder=FakeCamera)
    fake_module("picamera2.outputs", FileOutput=FakeCamera)
    fake_module("libcamera", Transform=FakeCamera)


# --- Hooks around the real code ---------------------------------------------


def import_server():
    """Import the copied server modules and observe them without changing them."""
    import control
    import led
    import parameter
    import server

    # parameter.py runs `cat` on a Pi-only file to detect the model.
    parameter.subprocess = types.SimpleNamespace(
        run=lambda *args, **kwargs: types.SimpleNamespace(returncode=0, stdout="Raspberry Pi 4 Model B")
    )
    for module in (control, server):
        module.threading = types.SimpleNamespace(Thread=FakeThread, Condition=threading.Condition)

    real_set_leg_angles = control.Control.set_leg_angles
    real_relax = control.Servo.relax
    real_update_imu = control.IMU.update_imu_state
    real_pid = control.Incremental_PID.pid_calculate
    balance = {}

    def set_leg_angles(self):
        before = bus.writes
        bus.in_frame = True
        try:
            real_set_leg_angles(self)
        finally:
            bus.in_frame = False
        extra = dict(balance)
        balance.clear()
        rec.emit(
            "frame",
            written=bus.writes != before,
            feet=self.leg_positions,
            angles=self.current_angles,
            pwm=bus.pwm(),
            **extra,
        )
        # Snapshot now: the server keeps changing these lists in place.
        if rec.lines:
            rec.lines[-1] = json.loads(json.dumps(rec.lines[-1]))

    def relax(self):
        bus.in_frame = True
        try:
            real_relax(self)
        finally:
            bus.in_frame = False
        rec.emit("relax", pwm=bus.pwm())

    def update_imu_state(self):
        result = real_update_imu(self)
        accel, gyro = imu_input.current
        balance.update(accel=accel, gyro=gyro, imu=list(result), pid=[])
        return result

    def pid_calculate(self, value):
        result = real_pid(self, value)
        balance["pid"].append(result)
        return result

    control.Control.set_leg_angles = set_leg_angles
    control.Servo.relax = relax
    control.IMU.update_imu_state = update_imu_state
    control.Incremental_PID.pid_calculate = pid_calculate
    return types.SimpleNamespace(control=control, led=led, server=server)


def write_inputs(points=DEFAULT_POINTS, point_text=None, pcb=2):
    """Write the two files the server reads from its working folder."""
    if point_text is None:
        point_text = "".join("\t".join(map(str, row)) + "\n" for row in points)
    Path("point.txt").write_text(point_text)
    Path("params.json").write_text(json.dumps({"Pcb_Version": pcb, "Pi_Version": 1}))
    return point_text


def reset(name, hidden=(), imu=None, **inputs):
    """Start a new case with fresh hardware, clock and files."""
    clock.reset()
    bus.reset()
    imu_input.reset(**(imu or {}))
    Leds.start(None)
    rec.hidden = set(hidden)
    point_text = write_inputs(**inputs)
    extra = {}
    if imu:
        extra = {"imu_start": imu_input.start, "imu_entry": imu_input.entry}
    rec.emit("case", name=name, point_txt=point_text, **extra)


# --- Motion cases -----------------------------------------------------------


def do(command, loops=1):
    """Deliver a command and let the motion loop go round `loops` times."""
    return ("command", command, loops)


def idle(seconds):
    """Let time pass, then let the motion loop go round once."""
    return ("idle", seconds, 1)


def show_file():
    return ("file", None, 0)


def motion_case(server, name, steps, **inputs):
    reset(name, hidden=("gpio", "servo"), **inputs)
    control = server.control.Control()
    queue = iter(steps)
    state = {"loops": 0, "early": None}

    def next_step():
        return next(queue, None)

    def deliver(step):
        control.command_queue = step[1].split("#")
        control.timeout = clock.us / 1_000_000

    def on_loop():
        if state["loops"] > 0:
            state["loops"] -= 1
            if state["loops"] > 0:
                return
        early, state["early"] = state["early"], None
        step = early or next_step()
        while step and step[0] == "file":
            rec.emit("file", name="point.txt", text=Path("point.txt").read_text())
            step = next_step()
        if step is None:
            raise StopRecording
        kind, value, state["loops"] = step
        if kind == "idle":
            clock.sleep(value)
            rec.emit("idle", seconds=value)
        else:
            rec.emit("command", data=value, loops=state["loops"])
            if not early:
                deliver(step)

    def on_last_sample():
        # Only a new command ends balance mode, so hand over the next one here.
        # It is recorded once the last balance frame is done.
        state["early"] = next_step()
        state["loops"] = 0
        if state["early"]:
            assert state["early"][0] == "command"
            deliver(state["early"])
        imu_input.on_last_sample = None

    clock.on_monitor_loop = on_loop
    imu_input.on_last_sample = on_last_sample
    try:
        control.condition_monitor()
    except StopRecording:
        pass
    except Exception as error:
        rec.emit("error", error=type(error).__name__)
    clock.on_monitor_loop = None


def leg_maths(server):
    """Every leg at the same point, over a grid that goes out of range."""
    reset("grid", hidden=("gpio", "servo"))
    control = server.control.Control()
    rec.take()
    clock.reset()
    grid = list(itertools.product(range(0, 261, 20), range(-120, 121, 40), range(-140, 141, 20)))
    rng = random.Random(1)
    scattered = [
        (round(rng.uniform(40, 240), 3), round(rng.uniform(-120, 120), 3), round(rng.uniform(-150, 110), 3))
        for _ in range(400)
    ]

    def point(legs):
        control.leg_positions = [list(leg) for leg in legs]
        try:
            # The argument order set_leg_angles() uses.
            raw = [list(control.coordinate_to_angle(-z, x, y)) for x, y, z in legs]
        except ZeroDivisionError:
            raw = None
        try:
            control.set_leg_angles()
        except ZeroDivisionError:
            rec.emit("error", error="ZeroDivisionError")
        rec.lines[-1]["raw"] = raw

    for name, points in (("default", DEFAULT_POINTS), ("offsets", OFFSET_POINTS)):
        reset(name, hidden=("gpio", "servo"), points=points)
        control = server.control.Control()
        for position in scattered[:100] if name == "offsets" else grid + scattered:
            point([position] * 6)
    # One unreachable foot stops the whole frame, whichever leg it belongs to.
    reset("one leg out of range", hidden=("gpio", "servo"))
    control = server.control.Control()
    for leg in range(6):
        for bad in ((249, 0, 0), (89, 0, 0)):
            legs = [(150 + 5 * leg, 10, -20)] * 6
            legs[leg] = bad
            point(legs)
    for legs in ([(248, 0, 0)] * 6, [(90, 0, 0)] * 6):
        point(legs)


def walking(server):
    def case(name, *steps, **inputs):
        motion_case(server, name, steps, **inputs)

    for gait in (1, 2):
        for speed in range(2, 11):
            case(
                f"gait {gait} speed {speed}",
                do(f"CMD_MOVE#{gait}#0#25#{speed}#0"),
                do(f"CMD_MOVE#{gait}#-20#15#{speed}#10"),
            )
        directions = [(0, 35), (35, 0), (0, -35), (-35, 0), (25, 25), (-25, 25), (25, -25), (-25, -25), (60, -60)]
        for x, y in directions:
            case(f"gait {gait} direction {x},{y}", do(f"CMD_MOVE#{gait}#{x}#{y}#10#0", loops=2))
        for x, y, angle in [(0, 0, 10), (0, 0, -10), (0, 0, 3), (0, 35, 10), (35, 0, -10), (10, -20, 5), (0, 0, 40)]:
            case(f"gait {gait} turn {x},{y},{angle}", do(f"CMD_MOVE#{gait}#{x}#{y}#10#{angle}"))
        # Speed is not limited by the server.
        for speed in (1, 11, 12, 14):
            case(f"gait {gait} speed {speed} (outside 2-10)", do(f"CMD_MOVE#{gait}#0#25#{speed}#0"))
        for z in (-20, 20):
            case(
                f"gait {gait} after body height {z}",
                do(f"CMD_POSITION#15#-10#{z}"),
                do(f"CMD_MOVE#{gait}#0#25#10#0"),
                do(f"CMD_MOVE#{gait}#0#0#10#0"),
            )
    case("stop without moving first", do("CMD_MOVE#1#0#0#8#0", loops=3))
    case("unknown gait", do("CMD_MOVE#3#0#25#10#0", loops=2), do("CMD_MOVE#3#0#0#10#0"))
    case(
        "change gait, turn, stop",
        do("CMD_MOVE#1#0#25#10#0", loops=2),
        do("CMD_MOVE#2#25#0#10#0"),
        do("CMD_MOVE#1#0#0#10#8", loops=2),
        do("CMD_MOVE#1#0#0#10#0"),
        do("CMD_MOVE#1#0#25#10#0"),
    )
    case("walk after attitude", do("CMD_ATTITUDE#10#-5#8"), do("CMD_MOVE#1#0#25#10#0"))
    case("bad number", do("CMD_MOVE#1#abc#0#10#0"))
    case("decimal number", do("CMD_MOVE#1#0#10.5#10#0"))
    case("wrong argument count", do("CMD_MOVE#1#0#25#10", loops=2), do("CMD_MOVE#1#0#25#10#0"))


def posture(server):
    steps = [
        do(f"CMD_POSITION#{x}#{y}#{z}")
        for x, y, z in itertools.product((-60, -40, -13, 0, 27, 40, 41), (-41, -40, 0, 18, 40, 60), (-30, -20, 0, 7, 20, 21))
    ]
    motion_case(server, "position", steps)
    steps = [
        do(f"CMD_ATTITUDE#{roll}#{pitch}#{yaw}")
        for roll, pitch, yaw in itertools.product((-30, -15, -6, 0, 9, 15, 16), repeat=3)
    ]
    motion_case(server, "attitude", steps)
    for z in (-20, 0, 20):
        motion_case(
            server,
            f"attitude after body height {z}",
            [do(f"CMD_POSITION#30#-25#{z}")]
            + [do(f"CMD_ATTITUDE#{r}#{p}#{y}") for r, p, y in ((0, 0, 0), (15, 15, 15), (-15, 7, 0), (4, -15, -9))]
            + [do("CMD_POSITION#0#0#0"), do("CMD_ATTITUDE#5#5#5")],
        )
    motion_case(server, "bad number", [do("CMD_POSITION#1#x#3")])
    motion_case(server, "wrong argument count", [do("CMD_POSITION#1#2", loops=2), do("CMD_ATTITUDE#1#2#3")])
    motion_case(server, "non-zero point.txt", [do("CMD_POSITION#20#-10#5"), do("CMD_ATTITUDE#5#-9#3")], points=OFFSET_POINTS)


def balance(server):
    rng = random.Random(2)

    def noisy(accel, gyro=(0, 0, 0), a=0.05, g=0.5):
        return (
            [round(v + rng.uniform(-a, a), 4) for v in accel],
            [round(v + rng.uniform(-g, g), 4) for v in gyro],
        )

    on = do("CMD_BALANCE#1")
    motion_case(server, "still", [on], imu={"samples": [STILL] * 50})
    motion_case(server, "noise", [on], imu={"samples": [noisy((0, 0, 9.8)) for _ in range(200)]})
    for axis in (0, 1):
        for sign in (1, -1):
            samples = []
            for i in range(150):
                accel = [0, 0, 9.6]
                accel[axis] = sign * 2.0 * min(i, 60) / 60
                gyro = [0, 0, 0]
                gyro[1 - axis] = sign * (10 if i < 60 else 0)
                samples.append(noisy(accel, gyro))
            motion_case(server, f"tilt {'-' if sign < 0 else '+'}{'xy'[axis]}", [on], imu={"samples": samples})
    samples = [noisy((rng.uniform(-3, 3), rng.uniform(-3, 3), 9), (0, 0, 20), a=0.5, g=90) for _ in range(150)]
    motion_case(server, "shaking, with gyro jumps over 60", [on], imu={"samples": samples})
    # The offsets measured on entering balance mode are ignored (issue 7).
    start = [noisy((0.2, -0.1, 9.9), (1.5, -0.7, 0.3)) for _ in range(5)]
    entry = [noisy((-0.5, 0.6, 9.5), (-3, 2, 1)) for _ in range(5)]
    motion_case(
        server,
        "different offsets at start and entry",
        [on],
        imu={"samples": [noisy((0.2, -0.1, 9.9), (1.5, -0.7, 0.3)) for _ in range(100)], "start": start, "entry": entry},
    )
    samples = [noisy((1.0, -0.5, 9.7)) for _ in range(30)]
    motion_case(
        server,
        "body height, balance off, then move",
        [do("CMD_POSITION#0#0#15"), on, do("CMD_BALANCE#0"), idle(11), do("CMD_MOVE#1#0#25#10#0")],
        imu={"samples": samples},
    )


def calibration(server):
    legs = ("one", "two", "three", "four", "five", "six")
    offsets = ((140, 5, 0), (132, 0, 8), (147, -9, -4), (140, 12, 15), (125, -6, 3), (155, 2, -11))
    motion_case(server, "reset", [do("CMD_CALIBRATION"), do("CMD_POSITION#0#0#0"), do("CMD_CALIBRATION")])
    for leg, (x, y, z) in zip(legs, offsets):
        motion_case(
            server,
            f"leg {leg}",
            [do(f"CMD_CALIBRATION#{leg}#{x}#{y}#{z}"), show_file(), do("CMD_CALIBRATION#save"), show_file(),
             do("CMD_POSITION#10#5#-5")],
        )
    motion_case(
        server,
        "all legs, then save",
        [do("CMD_CALIBRATION")]
        + [do(f"CMD_CALIBRATION#{leg}#{x}#{y}#{z}") for leg, (x, y, z) in zip(legs, offsets)]
        + [do("CMD_CALIBRATION#save"), show_file(), do("CMD_ATTITUDE#8#-4#6")],
    )
    motion_case(
        server,
        "non-zero point.txt",
        [do("CMD_CALIBRATION"), do("CMD_CALIBRATION#two#138#1#-2"), do("CMD_CALIBRATION#save"), show_file(),
         do("CMD_POSITION#0#0#0")],
        points=OFFSET_POINTS,
    )
    text = "".join("\t".join(map(str, row)) + "\t\n" for row in OFFSET_POINTS)
    motion_case(server, "trailing tabs", [do("CMD_CALIBRATION"), do("CMD_CALIBRATION#save"), show_file()], point_text=text)
    motion_case(server, "large offset", [do("CMD_CALIBRATION#three#60#90#-80"), do("CMD_POSITION#0#0#0")])
    motion_case(server, "unknown leg", [do("CMD_CALIBRATION#seven#1#2#3"), do("CMD_CALIBRATION#save"), show_file()])
    motion_case(server, "missing argument", [do("CMD_CALIBRATION#one#140#0")])


def auto_relax(server):
    move = "CMD_MOVE#1#0#25#10#0"
    motion_case(server, "never before the first command", [idle(60)])
    motion_case(
        server,
        "after a position",
        [do("CMD_POSITION#0#0#0"), idle(9), idle(1), idle(0.01), idle(10), idle(0.01), do("CMD_POSITION#5#0#0")],
    )
    motion_case(
        server, "after an attitude", [do("CMD_ATTITUDE#5#0#0"), idle(10.5), do("CMD_ATTITUDE#5#0#0"), do("CMD_ATTITUDE#6#0#0")]
    )
    motion_case(server, "after a stop", [do(move), do("CMD_MOVE#1#0#0#10#0"), idle(10.5), do(move)])
    motion_case(server, "stop command while relaxed", [do("CMD_POSITION#0#0#0"), idle(10.5), do("CMD_MOVE#1#0#0#10#0")])
    motion_case(server, "not while walking", [do(move, loops=50), do("CMD_MOVE#1#0#0#10#0"), idle(10.5)])
    motion_case(server, "not after calibration", [do("CMD_POSITION#0#0#0"), do("CMD_CALIBRATION"), idle(60)])
    motion_case(server, "blocked by balance off (issue 6)", [do("CMD_BALANCE#0"), idle(60), do("CMD_POSITION#0#0#0"), idle(10.5)])
    motion_case(server, "blocked by an unknown command (issue 6)", [do("CMD_NOTHING"), idle(60)])


# --- Network cases ----------------------------------------------------------


class FakeConnection:
    def __init__(self, chunks):
        self.chunks = list(chunks)

    def recv(self, size):
        if not self.chunks:
            raise ConnectionResetError  # ends receive_commands() cleanly
        chunk = self.chunks.pop(0)
        assert len(chunk) <= size
        rec.emit("recv", data=chunk.decode())
        return chunk

    def send(self, data):
        rec.emit("send", data=data.decode())

    def makefile(self, mode):
        return self

    def write(self, data):
        rec.emit("video", hex=bytes(data).hex())


class FakeListener:
    def __init__(self, chunks):
        self.chunks = chunks

    def accept(self):
        return FakeConnection(self.chunks), ("192.0.2.1", 50000)

    def close(self):
        pass


def network(server):
    def case(name, *chunks, distances=(), battery=None):
        reset(name)
        bus.adc = {0x84: [136], 0xA4: [136]}
        if battery:
            bus.adc = {0x84: list(battery[0]), 0xA4: list(battery[1])}
        FakeDistanceSensor.distances = list(distances)
        rec.hidden = {"gpio", "led", "frame", "servo"}
        instance = server.server.Server()
        rec.hidden = set()
        instance.command_socket = FakeListener([chunk.encode() for chunk in chunks])

        # Motion commands only go as far as the slot the motion thread reads.
        class WatchedControl(type(instance.control_system)):
            def __setattr__(self, key, value):
                if key == "command_queue":
                    rec.emit("motion", parts=list(value))
                super().__setattr__(key, value)

        instance.control_system.__class__ = WatchedControl
        try:
            instance.receive_commands()
        except Exception as error:
            rec.emit("error", error=type(error).__name__)

    case("power", "CMD_POWER\n")
    # Each reading is taken twice, so 256 requests cover every ADC value.
    values = [value for value in range(256) for _ in range(2)]
    case("power, every reading", *["CMD_POWER\n"] * 256, battery=(values, values[::-1]))
    case("power, unstable reading", "CMD_POWER\n", battery=([130, 131, 131, 132, 133, 133], [140, 140]))
    metres = [0, 0.0004, 0.0005, 0.02, 0.1, 0.12345, 0.25, 0.3333, 0.5, 1, 1.0005, 1.2345, 2.999, 3.0]
    metres += [round(random.Random(3).uniform(0, 3), 5)] + [n / 2000 + 0.5 for n in range(1, 20, 2)]
    case("sonic", *["CMD_SONIC\n"] * len(metres), distances=metres)
    case("buzzer", "CMD_BUZZER#1\n", "CMD_BUZZER#0\n", "CMD_BUZZER#1\nCMD_BUZZER#2\n")
    case("head", *[f"CMD_HEAD#{channel}#{angle}\n" for channel in (0, 1) for angle in (*range(0, 181, 9), 7, 101)])
    case("head, other channels and counts", "CMD_HEAD#5#90\n", "CMD_HEAD#32#90\n", "CMD_HEAD#0\n", "CMD_HEAD#0#90#1\n")
    case("camera", *[f"CMD_CAMERA#{x}#{y}\n" for x, y in ((90, 90), (0, -10), (49, 0), (50, 180), (180, 181), (200, 77))])
    case("camera, wrong argument count", "CMD_CAMERA#90\n")
    case("relax", *["CMD_RELAX\n"] * 3)
    case("servo power", "CMD_SERVOPOWER#0\n", "CMD_SERVOPOWER#1\n", "CMD_SERVOPOWER#2\n")
    case("led", "CMD_LED#10#20#30\n", "CMD_LED_MOD#3\n", "CMD_LED#1#2#3\n", "CMD_LED_MOD#0\n", "CMD_LED#4#5#6\n")
    case(
        "motion commands",
        "CMD_MOVE#1#0#25#8#0\n",
        "CMD_POSITION#1#2#3\n",
        "CMD_ATTITUDE#1#2#3\n",
        "CMD_BALANCE#1\n",
        "CMD_CALIBRATION\n",
        "CMD_CALIBRATION#one#1#2#3\n",
        "CMD_CALIBRATION#save\n",
        "CMD_NOTHING#1\n",
    )
    case("several commands in one read", "CMD_SONIC\nCMD_POWER\n\nCMD_MOVE#1#0#25#8#0\nCMD_BUZZER#1\n", distances=[0.5])
    case("split command (issue 5)", "CMD_POWER\nCMD_BUZ", "ZER#1\n", "CMD_SONIC", "\n", distances=[0.5])
    for chunk in ("CMD_BUZZER\n", "CMD_HEAD#0#abc\n", "CMD_CAMERA#1.5#2\n", "CMD_SERVOPOWER\n"):
        case(f"malformed {chunk.strip()} (issue 3)", chunk, "CMD_POWER\n")

    reset("video", hidden=("gpio", "led", "frame", "servo"))
    instance = server.server.Server()
    instance.video_socket = FakeListener([])
    frames = iter([b"\xff\xd8first\xff\xd9", b"\xff\xd8" + b"x" * 300 + b"\xff\xd9"])
    instance.camera_device.get_frame = lambda: next(frames)
    instance.transmit_video()


# --- LED cases --------------------------------------------------------------


def leds(server):
    def case(name, *commands, pcb=2):
        """Run LED commands in turn. Each is (text, number of updates to record)."""
        reset(name, pcb=pcb)
        rec.lines[-1]["pcb"] = pcb
        led = server.led.Led()
        for text, limit in commands:
            rec.emit("command", data=text)
            Leds.start(limit)
            try:
                led.process_light_command(text.split("#"))
            except StopRecording:
                pass
            except Exception as error:
                rec.emit("error", error=type(error).__name__)
            Leds.start(None)

    for pcb in (2, 1):
        for mode, updates in (("0", 10), ("1", 10), ("2", 24), ("3", 20), ("4", 260), ("5", 260)):
            case(f"pcb {pcb} mode {mode}", (f"CMD_LED_MOD#{mode}", updates), pcb=pcb)
        case(f"pcb {pcb} colour", ("CMD_LED#255#128#1", 10), ("CMD_LED#0#7#200", 10), pcb=pcb)
    case("colour outside 0-255", ("CMD_LED#300#256#511", 10))
    case("colour restarts the current mode", ("CMD_LED_MOD#3", 5), ("CMD_LED#9#8#7", 5))
    case("off keeps the previous mode", ("CMD_LED_MOD#3", 5), ("CMD_LED_MOD#0", 10), ("CMD_LED#9#8#7", 5))
    case("unknown mode", ("CMD_LED_MOD#9", 5), ("CMD_LED#9#8#7", 5), ("CMD_LED_MOD#1", 5))
    case("bad number", ("CMD_LED#1#x#3", 5), ("CMD_LED_MOD#1", 5))


SCENARIOS = {
    "leg_maths": leg_maths,
    "walking": walking,
    "posture": posture,
    "balance": balance,
    "calibration": calibration,
    "auto_relax": auto_relax,
    "network": network,
    "leds": leds,
}


# --- Main program -----------------------------------------------------------


def submodule_state():
    def git(*args):
        return subprocess.run(["git", "-C", SUBMODULE, *args], check=True, capture_output=True, text=True).stdout

    return git("rev-parse", "HEAD").strip(), git("status", "--porcelain", "--ignored")


def record_all():
    """Run every scenario in a temporary copy. Returns {file name: content}."""
    work = PROJECT / ".record-work"
    work.mkdir(exist_ok=True)
    start = os.getcwd()
    real_time, real_sleep = time.time, time.sleep
    try:
        with tempfile.TemporaryDirectory(dir=work) as folder:
            for source in SOURCE.glob("*.py"):
                shutil.copy(source, folder)
            os.chdir(folder)
            sys.path.insert(0, folder)
            install_fakes()
            server = import_server()
            time.time, time.sleep = clock.time, clock.sleep
            output = {}
            for name, scenario in SCENARIOS.items():
                with open(os.devnull, "w") as quiet, contextlib.redirect_stdout(quiet):
                    scenario(server)
                lines = [json.dumps(line, separators=(",", ":"), allow_nan=False) for line in rec.take()]
                output[f"{name}.jsonl"] = "\n".join(lines) + "\n"
            return output
    finally:
        time.time, time.sleep = real_time, real_sleep
        os.chdir(start)
        shutil.rmtree(work, ignore_errors=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--check", action="store_true", help="compare with the saved recordings, change nothing")
    args = parser.parse_args()
    warnings.filterwarnings("ignore", category=PendingDeprecationWarning)  # numpy.asmatrix

    before = submodule_state()
    if before[0] != EXPECTED_COMMIT:
        sys.exit(f"The submodule is at {before[0]}, expected {EXPECTED_COMMIT}.")
    if before[1]:
        sys.exit(f"The submodule has local changes:\n{before[1]}")
    output = record_all()
    if submodule_state() != before:
        sys.exit("The submodule changed while recording.")

    if args.check:
        saved = {path.name: path.read_text() for path in FIXTURES.glob("*.jsonl")}
        different = sorted(name for name in saved.keys() | output.keys() if saved.get(name) != output.get(name))
        if different:
            sys.exit("Different from the saved recordings: " + ", ".join(different))
        print(f"All {len(output)} recordings are identical.")
        return
    FIXTURES.mkdir(parents=True, exist_ok=True)
    for name, text in output.items():
        (FIXTURES / name).write_text(text)
        print(f"{name:20} {text.count(chr(10)):6} lines {len(text) / 1e6:6.2f} MB")


if __name__ == "__main__":
    main()
