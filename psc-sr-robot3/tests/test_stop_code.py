"""
Test that everything stops when robot code is stopped, even if the code ignores it.

Each test runs a robot program with a pretend Arduino on a virtual serial port, and
stops it as the robot does: SIGTERM, then SIGKILL if it's still running 5 seconds later.
"""
from __future__ import annotations

import os
import signal
import subprocess
import sys
import textwrap
import threading
import time
from pathlib import Path

import pytest

if sys.platform == "win32":
    pytest.skip("Windows has no virtual serial ports", allow_module_level=True)

import pty
import tty

# The length of each command the pretend Arduino gets, by its first letter.
LENGTHS = {'v': 1, 'm': 1, 'b': 1, 'w': 5, 'e': 6, 'o': 2, 'i': 2, 'h': 2, 'l': 2}
REPLIES = {'v': 'SRcustom:9', 'm': '5000', 'b': 'arduino', 'w': 'OK', 'e': 'OK'}

SETUP = """
    import signal, sys, threading, time
    from sr.robot3 import OUTPUT, timeout
    from sr.robot3.arduino import Arduino
    from sr.robot3.utils import ensure_atexit_on_term

    ensure_atexit_on_term()
    arduino = Arduino(sys.argv[1])
    motor = arduino.dc_motor(3, 5)
    servo = arduino.servo(7)
    arduino.pins[8].mode = OUTPUT
    arduino.pins[8].digital_write(True)
    servo.position = 0.5
    motor.power = 1
    print("ready", flush=True)
"""


class PretendArduino:
    """Remembers the state its commands leave the pins in, as the firmware would."""

    def __init__(self) -> None:
        self.fd, other_end = pty.openpty()
        tty.setraw(self.fd)
        tty.setraw(other_end)
        self.port = os.ttyname(other_end)
        self.duties = {}
        self.pulses = {}
        self.levels = {}
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self) -> None:
        data = ''
        while True:
            try:
                data += os.read(self.fd, 256).decode()
            except OSError:
                return
            while data and len(data) >= LENGTHS[data[0]]:
                command, data = data[:LENGTHS[data[0]]], data[LENGTHS[data[0]]:]
                self._handle(command)
                time.sleep(0.002)  # As long as an Uno takes to answer
                os.write(self.fd, (REPLIES.get(command[0], '') + '\n').encode())

    def _handle(self, command: str) -> None:
        action, pin = command[0], ord(command[1:2] or 'a') - ord('a')
        if action == 'w':
            self.duties[pin] = int(command[2:])
        elif action == 'e':
            self.pulses[pin] = int(command[2:])
        elif action in 'hl':
            self.levels[pin] = action
        elif action == 'i':
            self.levels.pop(pin, None)


def run_and_stop(tmp_path: Path, code: str, stop: bool = True):
    arduino = PretendArduino()
    script = tmp_path / 'robot.py'
    script.write_text(textwrap.dedent(SETUP) + textwrap.dedent(code))
    process = subprocess.Popen(
        [sys.executable, '-u', str(script), arduino.port],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env={**os.environ, 'PYTHONPATH': str(Path(__file__).parent.parent)})
    assert process.stdout is not None
    for line in process.stdout:
        if line == 'ready\n':
            break
    assert arduino.duties == {3: 255, 5: 0}
    assert arduino.levels == {8: 'h'}
    time.sleep(0.3)
    if stop:
        process.send_signal(signal.SIGTERM)
    started = time.monotonic()
    try:
        output, _ = process.communicate(timeout=5 if stop else 8)
    except subprocess.TimeoutExpired:
        process.kill()
        output, _ = process.communicate()
    time.sleep(0.1)
    print(output)
    return arduino, process.returncode, time.monotonic() - started


def assert_stopped(arduino: PretendArduino) -> None:
    assert arduino.duties == {3: 0, 5: 0}, "the DC motor is still running"
    assert arduino.pulses == {7: 0}, "the servo is still held"
    assert arduino.levels == {}, "pin 8 is still on"


NORMAL_LOOP = """
    while True:
        motor.power = 1
        time.sleep(0.01)
"""
# Never leaves the library for long, so it's usually waiting for a reply when stopped.
BARE_EXCEPT = """
    while True:
        try:
            motor.power = 1
            servo.position = 0.5
        except:
            pass
"""
BARE_EXCEPT_WITH_SLEEP = """
    while True:
        try:
            motor.power = 1
            time.sleep(0.2)
        except:
            pass
"""
THREAD = """
    def drive():
        while True:
            motor.power = 1
            time.sleep(0.01)

    threading.Thread(target=drive).start()
"""


@pytest.mark.parametrize("code", [
    pytest.param(NORMAL_LOOP, id="normal"),
    pytest.param(BARE_EXCEPT, id="bare-except"),
    pytest.param(BARE_EXCEPT_WITH_SLEEP, id="bare-except-with-sleep"),
    pytest.param(THREAD, id="thread"),
])
def test_everything_stops_when_code_is_stopped(tmp_path, code) -> None:
    arduino, returncode, _ = run_and_stop(tmp_path, code)
    assert_stopped(arduino)
    # The main part of the code has already finished when only a thread is left.
    assert returncode in ((0, 1) if code == THREAD else (1,))


@pytest.mark.parametrize("code", [
    pytest.param(NORMAL_LOOP, id="normal"),
    pytest.param(BARE_EXCEPT, id="bare-except"),
    pytest.param(THREAD, id="thread"),
])
def test_everything_stops_when_the_match_ends(tmp_path, code) -> None:
    arduino, _, _ = run_and_stop(
        tmp_path, "\n    timeout.kill_after_delay(1)\n" + code, stop=False)
    assert_stopped(arduino)


@pytest.mark.parametrize("code", [
    pytest.param("", id="normal"),
    pytest.param(THREAD.replace("target=drive", "target=drive, daemon=True"), id="thread"),
])
def test_everything_stops_when_code_finishes(tmp_path, code) -> None:
    arduino, returncode, _ = run_and_stop(tmp_path, code, stop=False)
    assert_stopped(arduino)
    assert returncode == 0


def test_code_has_time_to_tidy_up(tmp_path) -> None:
    """Code that takes a moment to finish, such as to put an arm down, isn't cut off."""
    arduino, returncode, seconds = run_and_stop(tmp_path, """
    try:
        time.sleep(60)
    finally:
        time.sleep(2)
        print("tidied up")
    """)
    assert_stopped(arduino)
    assert returncode == 1
    assert 2 <= seconds < 3
