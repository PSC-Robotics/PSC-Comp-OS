"""
Test that the arduino board can be created and used.

This test uses a mock serial wrapper to simulate the connection to the arduino board.
"""
from __future__ import annotations

import logging
from typing import NamedTuple

import pytest

from sr.robot3.arduino import AnalogPins, Arduino, GPIOPinMode
from sr.robot3.utils import BoardIdentity, singular

from .conftest import MockSerialWrapper


class MockArduino(NamedTuple):
    """A mock arduino board."""

    serial_wrapper: MockSerialWrapper
    arduino_board: Arduino


@pytest.fixture
def arduino_serial(monkeypatch) -> None:
    serial_wrapper = MockSerialWrapper([
        ("v", "SRduino:2.0"),  # Called by Arduino.__init__
    ])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)
    arduino_board = Arduino('test://', initial_identity=BoardIdentity(asset_tag='TEST123'))

    yield MockArduino(serial_wrapper, arduino_board)

    # Test that we made all the expected calls
    assert serial_wrapper.request_index == len(serial_wrapper.responses)


def test_arduino_board_identify(arduino_serial: MockArduino) -> None:
    """
    Test that we can create a arduino board with a mock serial wrapper.

    Uses the identify method to test that the mock serial wrapper is working.
    """
    serial_wrapper = arduino_serial.serial_wrapper
    serial_wrapper._add_responses([
        ("v", "SSRduino:2.0"),
    ])
    arduino_board = arduino_serial.arduino_board

    # Test that the port was correctly passed to the mock serial wrapper init
    assert serial_wrapper._port == 'test://'

    # Test that the identity is correctly set from the first *IDN? response
    assert arduino_board._identity.board_type == "SRduino"
    assert arduino_board._identity.asset_tag == "TEST123"

    # Test identify returns the identity
    assert arduino_board.identify().asset_tag == "TEST123"


def test_arduino_custom_command(arduino_serial: MockArduino) -> None:
    """
    Test that we can send a custom command to the arduino board.

    This test uses the mock serial wrapper to simulate the arduino.
    """
    arduino = arduino_serial.arduino_board
    arduino_serial.serial_wrapper._add_responses([
        ("test:f", "ACK123"),
    ])

    # Test that we can send a custom command
    pin_str = arduino.map_pin_number(5)
    assert pin_str == "f"  # zero indexed from 'a'
    assert arduino.command(f"test:{pin_str}") == "ACK123"


def test_arduino_stepper_move(arduino_serial: MockArduino) -> None:
    arduino = arduino_serial.arduino_board
    arduino_serial.serial_wrapper._add_responses([
        ("sef10001201000", "OK"),
        ("sfg00000300002", "OK"),
    ])

    arduino.stepper_move(4, 5, 12, step_delay_us=1000)
    arduino.stepper_move(5, 6, 3, direction=False, step_delay_us=2)


@pytest.mark.parametrize(
    ("arguments", "keyword_arguments", "message"),
    [
        ((0, 5, 1), {}, "Invalid step pin"),
        ((4, 4, 1), {}, "must be different"),
        ((4, 5, 0), {}, "steps must be"),
        ((4, 5, 4000), {}, "too long"),
        ((4, 5, 1), {"step_delay_us": 10001}, "step_delay_us must be"),
    ],
)
def test_arduino_stepper_move_validates_arguments(
    arduino_serial: MockArduino,
    arguments: tuple[int, int, int],
    keyword_arguments: dict[str, object],
    message: str,
) -> None:
    with pytest.raises(ValueError, match=message):
        arduino_serial.arduino_board.stepper_move(*arguments, **keyword_arguments)


def test_arduino_stepper_move_requires_updated_firmware(
    arduino_serial: MockArduino,
) -> None:
    arduino = arduino_serial.arduino_board
    arduino_serial.serial_wrapper._add_responses([
        ("sef10000101000", ""),
    ])

    with pytest.raises(RuntimeError, match="update its firmware"):
        arduino.stepper_move(4, 5, 1, step_delay_us=1000)


def test_arduino_pins(arduino_serial: MockArduino) -> None:
    """
    Test the arduino pins properties and methods.

    This test uses the mock serial wrapper to simulate the arduino.
    """
    arduino = arduino_serial.arduino_board
    arduino_serial.serial_wrapper._add_responses([
        ("oc", ""),  # pin 2 is set to output
        ("pk", ""),  # pin 10 is set to input pullup
        ("io", ""),  # pin 14 is set to input
    ])

    with pytest.raises(IOError):
        arduino.pins[2].mode = 1

    # Test that we can set the mode of a pin
    arduino.pins[2].mode = GPIOPinMode.OUTPUT
    arduino.pins[10].mode = GPIOPinMode.INPUT_PULLUP
    arduino.pins[AnalogPins.A0].mode = GPIOPinMode.INPUT

    # Test that we can get the mode of a pin
    assert arduino.pins[2].mode == GPIOPinMode.OUTPUT
    assert arduino.pins[10].mode == GPIOPinMode.INPUT_PULLUP
    assert arduino.pins[AnalogPins.A0].mode == GPIOPinMode.INPUT

    # Test that we can get the digital value of a pin
    arduino_serial.serial_wrapper._add_responses([
        ("rc", "h"),  # pin 2 read
        ("rk", "l"),  # pin 10 read
        ("ro", "h"),  # pin 14 read
    ])
    assert arduino.pins[2].digital_read() is True
    assert arduino.pins[10].digital_read() is False
    assert arduino.pins[AnalogPins.A0].digital_read() is True

    # Test that we can set the digital value of a pin
    arduino_serial.serial_wrapper._add_responses([
        ("hc", "ACK"),  # pin 2 write
        ("lc", "ACK"),  # pin 2 write
    ])
    arduino.pins[2].digital_write(True)
    arduino.pins[2].digital_write(False)
    with pytest.raises(IOError, match=r"Digital write is not supported.*"):
        arduino.pins[10].digital_write(False)
    with pytest.raises(IOError, match=r"Digital write is not supported.*"):
        arduino.pins[AnalogPins.A0].digital_write(True)

    # Test that we can get the analog value of a pin
    arduino_serial.serial_wrapper._add_responses([
        ("il", ""),  # pin 11 is set to input
        ("ao", "1000"),  # pin 14 analog read
    ])
    with pytest.raises(IOError, match=r"Analog read is not supported.*"):
        arduino.pins[2].analog_read()

    arduino.pins[11].mode = GPIOPinMode.INPUT
    with pytest.raises(IOError, match=r"Pin does not support analog read"):
        arduino.pins[11].analog_read()
    # 4.888 = round((5 / 1023) * 1000, 3)
    assert arduino.pins[AnalogPins.A0].analog_read() == 4.888


def test_invalid_properties(arduino_serial: MockArduino) -> None:
    """
    Test that settng invalid properties raise an AttributeError.
    """
    arduino_board = arduino_serial.arduino_board

    with pytest.raises(AttributeError):
        arduino_board.invalid_property = 1

    with pytest.raises(AttributeError):
        arduino_board.pins.invalid_property = 1

    with pytest.raises(AttributeError):
        arduino_board.pins[0].invalid_property = 1


def test_arduino_board_discovery(monkeypatch) -> None:
    """
    Test that discovery finds arduino boards from USB serial ports.

    Test that different USB pid/vid combinations are ignored.
    """
    class ListPortInfo(NamedTuple):
        """A mock serial port info."""
        device: str
        manufacturer: str
        product: str
        serial_number: str
        vid: int
        pid: int

    def mock_comports() -> list[ListPortInfo]:
        ports = [
            ListPortInfo(
                device='test://1',
                manufacturer='Student Robotics',
                product='Arduino',
                serial_number='TEST123',
                vid=0x2341,
                pid=0x0043,
            ),
            ListPortInfo(  # A arduino board with a different pid/vid
                device='test://3',
                manufacturer='Other',
                product='Arduino',
                serial_number='OTHER',
                vid=0x1234,
                pid=0x5678,
            ),
            ListPortInfo(  # An unrelated device
                device='test://5',
                manufacturer='Student Robotics',
                product='OTHER',
                serial_number='TESTABC',
                vid=0x2341,
                pid=0x0043,
            ),
        ]
        return ports

    serial_wrapper = MockSerialWrapper([
        ("v", "SRduino:2.0"),  # USB discovered board
        ("v", "Arduino:4.3"),  # USB invalid board
        ("v", "SRcustom:3.0"),  # Manually added board
        ("v", "OTHER:4.3"),  # Manual invalid board
        ("v", "SRduino:2.0"),  # identity check
        ("v", "SRcustom:3.0"),  # identity check
    ])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)
    monkeypatch.setattr('sr.robot3.arduino.comports', mock_comports)

    arduino_boards = Arduino._get_supported_boards(manual_boards=['test://2', 'test://4'])
    assert len(arduino_boards) == 2
    # Manually added boards use the serial port as the asset tag
    assert {'TEST123', 'test://2'} == set(arduino_boards.keys())

    identity = arduino_boards['TEST123'].identify()
    assert identity.board_type == "SRduino"
    assert identity.sw_version == "2.0"

    identity = arduino_boards['test://2'].identify()
    assert identity.board_type == "SRcustom"
    assert identity.sw_version == "3.0"


def test_arduino_board_new_sourcebots_identity(monkeypatch, caplog) -> None:
    """
    Test that we raise an error if the arduino board returns an old style identity.
    """
    serial_wrapper = MockSerialWrapper([
        ("v", "NACK:Invalid command"),  # Called by Arduino.__init__
    ])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)

    with caplog.at_level(logging.WARNING):
        arduino = Arduino._get_valid_board('test://', BoardIdentity(board_type="manual"))

    assert arduino is None
    assert caplog.records[0].message == (
        "Board returned type 'NACK', expected 'SR*'. Ignoring this device"
    )


def test_arduino_board_old_sourcebots_identity(monkeypatch, caplog) -> None:
    """
    Test that we raise an error if the arduino board returns an old style identity.
    """
    serial_wrapper = MockSerialWrapper([
        ("v", "Error, unknown command: v"),  # Called by Arduino.__init__
    ])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)

    with caplog.at_level(logging.WARNING):
        arduino = Arduino._get_valid_board('test://', BoardIdentity(board_type="manual"))

    assert arduino is None
    assert caplog.records[0].message == (
        "Board returned type 'Error, unknown command', expected 'SR*'. Ignoring this device"
    )


@pytest.mark.hardware
def test_physical_arduino_board_discovery() -> None:
    """Test that we can discover physical arduino boards."""
    arduino_boards = Arduino._get_supported_boards()
    assert len(arduino_boards) == 1, "Did not find exactly one arduino board."
    arduino_board = singular(arduino_boards)
    identity = arduino_board.identify()
    assert identity.board_type == "Arduino", "arduino board is not the correct type."
    asset_tag = identity.asset_tag
    assert arduino_board == arduino_boards[asset_tag], \
        "Singular arduino board is not the same as the one in the list of arduino boards."


@pytest.mark.parametrize(
    ("version", "requests", "full_scale"),
    [
        # PSC firmware 5 reports its analog reference: 3.3V on a Due, 5V on an Uno
        ("SRcustom:5", [("m", "3300")], 3.3),
        ("SRcustom:5", [("m", "5000")], 5.0),
        # Older firmware isn't asked, and 5V is assumed
        ("SRcustom:4", [], 5.0),
    ],
)
def test_arduino_analog_reference(monkeypatch, version, requests, full_scale) -> None:
    serial_wrapper = MockSerialWrapper([("v", version), *requests])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)
    arduino_board = Arduino('test://', initial_identity=BoardIdentity(asset_tag='TEST123'))
    serial_wrapper._add_responses([("io", ""), ("ao", "1023"), ("ao", "0")])

    arduino_board.pins[AnalogPins.A0].mode = GPIOPinMode.INPUT
    assert arduino_board.pins[AnalogPins.A0].analog_read() == pytest.approx(full_scale)
    assert arduino_board.pins[AnalogPins.A0].analog_read() == 0
    assert serial_wrapper.request_index == len(serial_wrapper.responses)


@pytest.mark.parametrize(
    ("vid", "pid"),
    [
        (0x2341, 0x003D),  # Due (Programming Port)
        (0x2341, 0x0042),  # Mega 2560
        (0x2341, 0x8036),  # Leonardo
        (0x2341, 0x0069),  # Uno R4 Minima
        (0x2341, 0x0058),  # Nano Every
        (0x1A86, 0x7523),  # CH340 clone
    ],
)
def test_more_arduino_boards_are_detected(vid, pid) -> None:
    from sr.robot3.arduino import SUPPORTED_VID_PIDS
    assert (vid, pid) in SUPPORTED_VID_PIDS


C3_PINS = "esp32c3:0,1,2,3,4,5,6,7,8,9,10,20,21:0,1,2,3,4"


@pytest.mark.parametrize(
    ("vid", "pid"), [(0x303A, 0x1001), (0x303A, 0x0002), (0x303A, 0x81FB)])
def test_esp32_native_usb_is_detected(monkeypatch, vid, pid) -> None:
    from sr.robot3.arduino import SUPPORTED_VIDS
    assert vid in SUPPORTED_VIDS


def make_board(monkeypatch, version: str, requests: list) -> tuple[Arduino, MockSerialWrapper]:
    serial_wrapper = MockSerialWrapper([("v", version), *requests])
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', serial_wrapper)
    board = Arduino('test://', initial_identity=BoardIdentity(asset_tag='TEST123'))
    return board, serial_wrapper


def test_esp32_uses_the_pins_it_lists(monkeypatch) -> None:
    # Firmware 9 on an ESP32 lists its pins, which are its GPIO numbers
    board, serial_wrapper = make_board(
        monkeypatch, "SRcustom:9", [("m", "3300"), ("b", C3_PINS)])
    assert board._board_name == "esp32c3"
    assert len(board.pins) == 22
    assert serial_wrapper.encoding == 'latin-1'
    for pin in (*range(0, 11), 20, 21):
        board.pins[pin]._check_if_disabled()
    for pin in range(11, 20):
        with pytest.raises(IOError, match=f"Pin {pin} isn't on this board"):
            board.pins[pin].mode = GPIOPinMode.OUTPUT
    with pytest.raises(ValueError, match="Invalid step pin"):
        board.stepper(12, 2)
    with pytest.raises(IOError, match="analog"):
        board.pins[5].analog_read()

    serial_wrapper._add_responses([("ia", ""), ("aa", "1023"), ("ou", ""), ("hu", "")])
    board.pins[0].mode = GPIOPinMode.INPUT
    assert board.pins[0].analog_read() == pytest.approx(3.3)
    board.pins[20].mode = GPIOPinMode.OUTPUT
    board.pins[20].digital_write(True)
    assert serial_wrapper.request_index == len(serial_wrapper.responses)


def test_esp32_pins_past_29_are_sent_as_single_bytes(monkeypatch) -> None:
    board, serial_wrapper = make_board(
        monkeypatch, "SRcustom:9", [("m", "3300"), ("b", "esp32:2,4,5,25,32,33,39:32,33,39")])
    assert len(board.pins) == 40
    assert board.map_pin_number(39) == chr(ord('a') + 39)
    assert chr(ord('a') + 39).encode(serial_wrapper.encoding) == bytes([ord('a') + 39])
    assert board.pins[39]._supports_analog
    assert not board.pins[25]._supports_analog


def test_uno_on_firmware_9_keeps_uno_pins(monkeypatch) -> None:
    board, serial_wrapper = make_board(
        monkeypatch, "SRcustom:9", [("m", "5000"), ("b", "arduino")])
    assert board._board_name == "arduino"
    assert len(board.pins) == 20
    for pin in range(2, 20):
        board.pins[pin]._check_if_disabled()
    assert board._servo_timer_pins == (9, 10)
    assert serial_wrapper.request_index == len(serial_wrapper.responses)
