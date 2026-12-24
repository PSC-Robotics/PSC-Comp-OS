"""Test how Arduinos are named when one or several are plugged in."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from sr.robot3.arduino import Arduino
from sr.robot3.robot import Robot

from .conftest import MockSerialWrapper


def port(serial_number, location, device, vid=0x1A86, pid=0x7523):
    return SimpleNamespace(
        device=device, manufacturer=None, product='USB Serial', vid=vid, pid=pid,
        serial_number=serial_number, location=location)


def uno(serial_number, location, device):
    return port(serial_number, location, device, vid=0x2341, pid=0x0043)


def connect(monkeypatch, *ports, **kwargs):
    """A robot with only Arduinos, on these USB ports."""
    monkeypatch.setattr('sr.robot3.arduino.comports', lambda: list(ports))
    # Each Arduino gets its own mock serial port
    monkeypatch.setattr(
        'sr.robot3.arduino.SerialWrapper',
        lambda *args, **kwargs: MockSerialWrapper([("v", "SRcustom:4")])(*args, **kwargs))
    robot = object.__new__(Robot)
    robot._arduinos = Arduino._get_supported_boards(**kwargs)
    return robot


@pytest.mark.parametrize(("only", "name"), [
    pytest.param(uno('7543', '1-1.2:1.0', '/dev/ttyACM0'), '7543', id="genuine"),
    pytest.param(port(None, '1-1.2', '/dev/ttyUSB0'), 'usb-1-1.2', id="clone"),
    pytest.param(port('0001', '1-1.2', '/dev/ttyUSB0'), '0001', id="shared-serial"),
    pytest.param(port(None, None, 'COM3'), 'COM3', id="unknown-usb-port"),
])
def test_one_arduino_is_robot_arduino(monkeypatch, only, name) -> None:
    robot = connect(monkeypatch, only)
    assert robot.arduino is robot.arduinos[name]
    assert robot.arduino._identity.asset_tag == name


@pytest.mark.parametrize("serial_number", [None, '', '0001'])
def test_clones_are_named_by_usb_port(monkeypatch, serial_number) -> None:
    robot = connect(
        monkeypatch,
        port(serial_number, '1-1.2', '/dev/ttyUSB0'),
        port(serial_number, '1-1.3', '/dev/ttyUSB1'),
        uno('7543', '1-1.4:1.0', '/dev/ttyACM0'),
    )
    assert list(robot.arduinos) == ['usb-1-1.2', 'usb-1-1.3', '7543']
    assert robot.arduinos['usb-1-1.2']._serial._port == '/dev/ttyUSB0'
    assert robot.arduinos['usb-1-1.3']._serial._port == '/dev/ttyUSB1'


def test_names_do_not_depend_on_the_order_arduinos_are_found(monkeypatch) -> None:
    robot = connect(
        monkeypatch,
        port(None, '1-1.3', '/dev/ttyUSB0'), port(None, '1-1.2', '/dev/ttyUSB1'))
    assert robot.arduinos['usb-1-1.3']._serial._port == '/dev/ttyUSB0'


def test_robot_arduino_with_two_says_what_they_are_called(monkeypatch) -> None:
    robot = connect(
        monkeypatch,
        port(None, '1-1.2', '/dev/ttyUSB0'), port(None, '1-1.3', '/dev/ttyUSB1'))
    with pytest.raises(RuntimeError, match=r"2 Arduinos: usb-1-1\.2, usb-1-1\.3\. Choose"):
        robot.arduino


def test_robot_arduino_without_one(monkeypatch) -> None:
    with pytest.raises(RuntimeError, match="No boards of this type found"):
        connect(monkeypatch).arduino


@pytest.mark.parametrize("ignored", ['7543', 'usb-1-1.2'])
def test_arduinos_are_ignored_by_name(monkeypatch, ignored) -> None:
    robot = connect(
        monkeypatch,
        port(None, '1-1.2', '/dev/ttyUSB0'), uno('7543', '1-1.4:1.0', '/dev/ttyACM0'),
        ignored_serials=[ignored])
    assert {'7543', 'usb-1-1.2'} - set(robot.arduinos) == {ignored}
