#!/usr/bin/env python3
"""Check the Rust results for fixed bugs against Python code with the same fixes.

    check_fixes.py       record patched Python and compare with tests/expected/

Uses the recorder on a temporary, patched copy of the server. The submodule is
never written to.
"""

import json
import shutil
import sys
import tempfile
import warnings
from pathlib import Path

import record

EXPECTED = record.PROJECT / "tests" / "expected"
TOLERANCE = 1e-9

# (file, old text, new text). The old text must occur exactly once.
PATCHES = [
    # Issue 6: every CMD_BALANCE command is used up, not only CMD_BALANCE#1.
    (
        "control.py",
        """                    self.imu6050()
""",
        """                    self.imu6050()
                else:
                    self.command_queue = ['', '', '', '', '', '']
""",
    ),
    # Gait speed limit.
    (
        "control.py",
        "        gait = data[1]\n",
        "        gait = data[1]\n        data = data[:4] + [str(self.restrict_value(int(data[4]), 2, 10))] + data[5:]\n",
    ),
    # Issue 7: use the offsets measured on entering balance mode.
    (
        "control.py",
        "self.imu.Error_value_accel_data, self.imu.Error_value_gyro_data =",
        "self.imu.error_accel_data, self.imu.error_gyro_data =",
    ),
    # Issue 8: update the quaternion from its old values, with the right last term.
    (
        "imu.py",
        "        self.quaternion_w += (-self.quaternion_x",
        "        w, x, y, z = self.quaternion_w, self.quaternion_x, self.quaternion_y, self.quaternion_z\n"
        "        self.quaternion_w += (-self.quaternion_x",
    ),
    (
        "imu.py",
        "(self.quaternion_w * gyro_x + self.quaternion_y * gyro_z - self.quaternion_z * gyro_y)",
        "(w * gyro_x + y * gyro_z - z * gyro_y)",
    ),
    (
        "imu.py",
        "(self.quaternion_w * gyro_y - self.quaternion_x * gyro_z + self.quaternion_z * gyro_x)",
        "(w * gyro_y - x * gyro_z + z * gyro_x)",
    ),
    (
        "imu.py",
        "(self.quaternion_w * gyro_z + self.quaternion_x * gyro_y - self.quaternion_y * self.quaternion_x)",
        "(w * gyro_z + x * gyro_y - y * gyro_x)",
    ),
    # Issue 9: one PID controller per axis.
    (
        "control.py",
        "        self.pid_controller = Incremental_PID(0.500, 0.00, 0.0025)\n",
        "        self.pid_controller = Incremental_PID(0.500, 0.00, 0.0025)\n"
        "        self.pid_controller_2 = Incremental_PID(0.500, 0.00, 0.0025)\n",
    ),
    (
        "control.py",
        "pitch = self.pid_controller.pid_calculate(pitch)",
        "pitch = self.pid_controller_2.pid_calculate(pitch)",
    ),
    # Issue 10: whole frames in every phase of the gait.
    (
        "control.py",
        "F = round(self.map_value(int(data[4]), 2, 10, 126, 22))",
        "F = 8 * round(round(self.map_value(int(data[4]), 2, 10, 126, 22)) / 8)",
    ),
    (
        "control.py",
        "F = round(self.map_value(int(data[4]), 2, 10, 171, 45))",
        "F = 18 * round(round(self.map_value(int(data[4]), 2, 10, 171, 45)) / 18)",
    ),
    # Issue 10: raise legs 2, 4 and 6 gradually at the start of gait 1.
    (
        "control.py",
        "        points = copy.deepcopy(self.body_points)\n        xy = ",
        "        points = copy.deepcopy(self.body_points)\n"
        "        start = [foot[2] + 14 for foot in self.leg_positions]\n        xy = ",
    ),
    (
        "control.py",
        "points[2 * i + 1][2] = Z + self.body_height",
        "points[2 * i + 1][2] = start[2 * i + 1] + (Z + self.body_height - start[2 * i + 1]) * (j + 1) / (F / 8)",
    ),
]


def patch(folder):
    for name, old, new in PATCHES:
        path = Path(folder) / name
        text = path.read_text()
        assert text.count(old) == 1, (name, old)
        path.write_text(text.replace(old, new))


def read_cases(text):
    cases = {}
    for line in map(json.loads, text.splitlines()):
        if line["type"] == "case":
            lines = cases[line["name"]] = []
        line.pop("t", None)
        lines.append(line)
    return cases


def same(a, b):
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(map(same, a, b))
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(same(a[key], b[key]) for key in a)
    if isinstance(a, float) or isinstance(b, float):
        return a is not None and b is not None and abs(a - b) <= TOLERANCE
    return a == b


def main():
    warnings.filterwarnings("ignore", category=PendingDeprecationWarning)  # numpy.asmatrix
    with tempfile.TemporaryDirectory() as folder:
        for source in record.SOURCE.glob("*.py"):
            shutil.copy(source, folder)
        patch(folder)
        record.SOURCE = Path(folder)
        files = sorted(EXPECTED.glob("*.jsonl"))
        record.SCENARIOS = {path.stem: record.SCENARIOS[path.stem] for path in files}
        output = record.record_all()

    checked, failures = 0, []
    for path in files:
        python = read_cases(output[path.name])
        for name, rust in read_cases(path.read_text()).items():
            checked += 1
            want = python[name]
            index = next((i for i, (a, b) in enumerate(zip(want, rust)) if not same(a, b)), None)
            if index is not None:
                failures.append(f"{path.name}, {name}: line {index}\n  Python {want[index]}\n  Rust   {rust[index]}")
            elif len(want) != len(rust):
                failures.append(f"{path.name}, {name}: Python has {len(want)} lines, Rust {len(rust)}")
    if failures:
        sys.exit("\n".join(failures))
    print(f"All {checked} changed cases match the patched Python code.")


if __name__ == "__main__":
    main()
