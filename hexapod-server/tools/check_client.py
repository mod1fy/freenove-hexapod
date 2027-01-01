"""Check the Rust server with the unmodified Python client.

Starts the server with fake hardware and operates the real client window, which
is not shown on the screen. Needs PyQt5, opencv-python, numpy and Pillow:

    cargo build
    python3 tools/check_client.py

The client runs in a temporary copy, because it writes to its own folder.
"""

import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CLIENT = ROOT.parent / "Freenove_Big_Hexapod_Robot_Kit_for_Raspberry_Pi" / "Code" / "Client"
SERVER = ROOT / "target" / "debug" / "hexapod-server"


class ServerLog:
    """Starts the server and collects what it prints."""

    def __init__(self, points):
        self.process = subprocess.Popen(
            [SERVER, "--fake", "--listen", "127.0.0.1", "--points", points],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        self.lines = []
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            self.lines.append(line.strip())

    def count(self, text):
        return sum(text in line for line in list(self.lines))


def main():
    work = Path(tempfile.mkdtemp(prefix="hexapod-client-"))
    server = None
    try:
        shutil.copytree(CLIENT, work / "Client")
        os.chdir(work / "Client")
        sys.path.insert(0, str(work / "Client"))
        server = ServerLog(work / "point.txt")
        check(server, work / "point.txt")
    finally:
        if server and server.process.poll() is None:
            server.process.kill()
        shutil.rmtree(work)


def check(server, points):
    os.environ["QT_QPA_PLATFORM"] = "offscreen"
    # OpenCV may bring its own Qt plugins, which do not fit PyQt5.
    import cv2  # noqa: F401

    os.environ.pop("QT_QPA_PLATFORM_PLUGIN_PATH", None)
    from PyQt5.QtWidgets import QApplication

    import Main

    app = QApplication([])
    window = Main.MyWindow()

    def wait(what, condition, seconds=8):
        end = time.time() + seconds
        while time.time() < end:
            app.processEvents()
            if condition():
                print(f"ok: {what}", file=sys.stderr)
                return
            time.sleep(0.01)
        raise SystemExit(f"FAILED: {what}\nserver output:\n" + "\n".join(server.lines))

    def run(seconds):
        end = time.time() + seconds
        while time.time() < end:
            app.processEvents()
            time.sleep(0.01)

    wait("server starts", lambda: server.count("listening on"))
    window.lineEdit_IP_Adress.setText("127.0.0.1")

    for attempt in (1, 2, 3):
        # Connecting again must work like the first time.
        window.power_value = [100, 100]
        window.label_sonic.setText("")
        window.client.image = ""
        window.client.video_flag = True
        window.Button_Connect.click()
        wait(f"connection {attempt}", lambda: server.count("command client connected") == attempt)
        wait("client sees the connection", lambda: window.client.tcp_flag)
        wait("video arrives", lambda: getattr(window.client.image, "shape", None) == (300, 400, 3))
        window.Button_Video.click()
        for _ in range(3):
            shown = window.Video.pixmap().toImage()
            wait("picture changes", lambda: window.Video.pixmap().toImage() != shown)
        window.Button_Video.click()
        window.Button_Sonic.click()
        wait("distance", lambda: window.label_sonic.text() == "Obstacle:50.0cm")
        window.Button_Sonic.click()
        wait("battery", lambda: window.power_value == ["8.0", "8.0"])

        # Walk, and then stop with the buttons and joystick released.
        window.move_point = [325, 535]
        window.move()
        run(1)
        window.move_point = [325, 635]
        window.move()
        run(1.5)

        window.Button_Buzzer.pressed.emit()
        wait("buzzer on", lambda: server.count("Buzzer(true)") == attempt)
        window.Button_Buzzer.released.emit()
        wait("buzzer off", lambda: server.count("Buzzer(false)") >= attempt)
        heads = server.count("Servos(")
        window.slider_head.setValue(100 + attempt)
        wait("head", lambda: server.count("Servos(") > heads)
        window.Button_Relax.click()
        wait("servo power off", lambda: server.count("ServoPower(false)") == attempt)
        window.Button_Relax.click()
        wait("servo power on", lambda: server.count("ServoPower(true)") == attempt + 1)
        window.slider_Z.setValue(attempt)
        window.slider_roll.setValue(attempt)
        window.Button_IMU.click()
        run(0.5)
        window.Button_IMU.click()

        window.client.send_data("CMD_LED_MOD#1\n")
        window.client.send_data("CMD_LED#1#2#3\n")
        wait("LEDs", lambda: server.count("Leds(Color([1, 2, 3]))") == attempt)
        window.client.send_data("CMD_CALIBRATION\nCMD_CALIBRATION#one#140#0#%d\nCMD_CALIBRATION#save\n" % attempt)
        wait("calibration saved", lambda: points.exists() and points.read_text().startswith(f"140\t0\t{attempt}\n"))

        # Leave while walking.
        window.move_point = [325, 535]
        window.move()
        run(0.5)
        window.Button_Connect.click()
        wait("disconnected", lambda: server.count("command client disconnected") == attempt)
        wait("camera stopped", lambda: server.count("Camera(false)") == attempt)

    ignored = [line for line in server.lines if "ignored" in line or "skipped" in line]
    if ignored:
        raise SystemExit("FAILED: the server did not accept everything:\n" + "\n".join(ignored))

    server.process.send_signal(signal.SIGINT)
    wait("server stops", lambda: server.process.poll() is not None)
    wait("without an error", lambda: server.process.returncode == 0)
    wait("servos relaxed", lambda: server.lines[-1] == "servos relaxed")


if __name__ == "__main__":
    main()
