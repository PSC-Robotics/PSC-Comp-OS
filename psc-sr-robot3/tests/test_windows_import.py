"""
Test that sr.robot3 can be imported on Windows, for writing robot code on a computer.

On other systems, Windows is imitated in a fresh Python: sys.platform is changed, and the
modules that Windows doesn't have can't be imported.
"""
import subprocess
import sys

import pytest

IMITATE_WINDOWS = """
import sys

if sys.platform != "win32":
    # These check sys.platform themselves, and need the real answer to load.
    import asyncio, ctypes, multiprocessing, pathlib, signal, subprocess, tempfile
    import cv2, numpy.typing, paho.mqtt.client, pydantic, serial, serial.tools.list_ports
    import april_vision, april_vision.helpers

    for name in ("fcntl", "termios", "pwd", "grp", "resource", "tty", "pty"):
        sys.modules[name] = None  # Importing it now raises ImportError
    sys.platform = "win32"
"""

WITHOUT_APRIL_VISION = """
for name in [name for name in sys.modules if name.split(".")[0] == "april_vision"]:
    del sys.modules[name]
sys.modules["april_vision"] = None
"""


def run(code: str) -> str:
    result = subprocess.run(
        [sys.executable, "-c", IMITATE_WINDOWS + code],
        capture_output=True, text=True, timeout=60)
    assert result.returncode == 0, result.stderr
    return result.stdout + result.stderr


def test_every_module_imports_on_windows():
    output = run("""
import importlib, pkgutil
import sr.robot3
from sr.robot3 import *

names = [module.name for module in pkgutil.walk_packages(sr.robot3.__path__, "sr.robot3.")]
for name in names:
    importlib.import_module(name)
print(len(names), "modules imported")
""")
    assert "modules imported" in output


@pytest.mark.parametrize("function", ["_usb_servo_board", "_i2c_bus"])
def test_linux_only_hardware_gives_a_clear_error_on_windows(function):
    output = run(f"""
from sr.robot3 import I2CError
from sr.robot3.i2c import I2CBus
from sr.robot3.usb_servo import CP2112Bus, UsbDevfsTransport, find_adapters

def _usb_servo_board():
    assert find_adapters() == []
    import os
    CP2112Bus(UsbDevfsTransport(os.devnull), "test").scan()

def _i2c_bus():
    I2CBus().scan()

try:
    {function}()
except I2CError as error:
    print("I2CError:", error)
""")
    assert "I2CError:" in output


def test_imports_on_windows_without_april_vision():
    """As with Python 3.14 or newer on Windows, where pip can't install april_vision."""
    output = run(WITHOUT_APRIL_VISION + """
from sr.robot3 import Robot
from sr.robot3.camera import AprilCamera
from sr.robot3.marker import Marker

assert AprilCamera._discover() == {}
print("imported")
""")
    assert "imported" in output
    assert "Python 3.13 or older" in output
