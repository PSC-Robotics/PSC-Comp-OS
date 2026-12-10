"""Test I2C and PCA9685 servo drivers on an Arduino, against a fake of its firmware."""
from __future__ import annotations

import atexit
from typing import Optional

import pytest

from sr.robot3 import I2CError
from sr.robot3.arduino import Arduino, GPIOPinMode
from sr.robot3.i2c import ArduinoI2CBus, ServoDriver
from sr.robot3.utils import BoardIdentity

UNO = ("SRcustom:9", "5000", "arduino", (18, 19))
MEGA = ("SRcustom:9", "5000", "arduino", (20, 21))
C3 = ("SRcustom:9", "3300", "esp32c3:0,1,2,3,4,5,6,7,8,9,10:0,1,2,3,4", (8, 9))


class FakeFirmware:
    """
    Answers commands as the firmware does, with I2C devices whose registers are
    remembered, as a PCA9685's are.
    """

    def __init__(self, version: str, reference: str, board: str, i2c_pins: tuple[int, int],
                 addresses=(0x40,)) -> None:
        self.version = version
        self.reference = reference
        self.board = board
        self.default_pins = i2c_pins
        self.esp32 = board.startswith('esp32')
        self.registers: dict[int, dict[int, int]] = {address: {} for address in addresses}
        self.pointers = {address: 0 for address in addresses}
        self.started: Optional[tuple[int, int]] = None
        self.commands: list[str] = []
        self.error: Optional[int] = None  # Every transfer fails with this
        self.encoding = 'utf-8'
        self.identity = BoardIdentity()

    def __call__(self, *args, **kwargs) -> FakeFirmware:
        return self

    def set_identity(self, identity: BoardIdentity) -> None:
        self.identity = identity

    def write(self, command: str, endl: str = '\n') -> None:
        self.query(command, endl)

    def query(self, command: str, endl: str = '\n') -> str:
        self.commands.append(command)
        if command == 'v':
            return self.version
        if command == 'm':
            return self.reference
        if command == 'b':
            return self.board
        if command[0] in 'iop' and len(command) == 2:
            return ''
        if command[0] == 't':
            return 'OK'
        assert command[0] == 'c', command
        return self.i2c(command[1:])

    def i2c(self, command: str) -> str:
        action, rest = command[0], command[1:]
        if action == 'p':
            return f"{self.default_pins[0]},{self.default_pins[1]}"
        if action == 'b':
            pins = (ord(rest[0]) - ord('a'), ord(rest[1]) - ord('a'))
            if not self.esp32 and pins != self.default_pins:
                raise RuntimeError("This board's I2C pins are 18 (SDA) and 19 (SCL)")
            if self.esp32 and pins[0] == 34:
                raise RuntimeError("Pin 34 can only be an input")
            self.started = pins
            return "OK"
        if self.started is None:
            return "E:6"
        if action == 'f':
            return ",".join(f"{address:02x}" for address in self.registers)
        assert action == 'x'
        address = int(rest[0:2], 16)
        count = int(rest[2:4], 16)
        data = bytes.fromhex(rest[4:4 + 2 * count])
        read = int(rest[4 + 2 * count:], 16)
        assert count <= 32 and read <= 32 and (count or read)
        if self.error is not None:
            return f"E:{self.error}"
        if address not in self.registers:
            return "E:2"
        registers = self.registers[address]
        if data:
            self.pointers[address] = data[0]
            for offset, value in enumerate(data[1:]):
                registers[data[0] + offset] = value
        if not read:
            return "OK"
        pointer = self.pointers[address]
        return "R:" + bytes(registers.get(pointer + offset, 0) for offset in range(read)).hex()

    def transfers(self) -> list[str]:
        return [command for command in self.commands if command.startswith('cx')]


def make_arduino(monkeypatch, board=UNO, **kwargs) -> tuple[Arduino, FakeFirmware]:
    firmware = FakeFirmware(*board, **kwargs)
    monkeypatch.setattr('sr.robot3.arduino.SerialWrapper', firmware)
    monkeypatch.setattr(atexit, 'register', lambda *args, **kwargs: None)
    arduino = Arduino('test://', initial_identity=BoardIdentity(asset_tag='TEST123'))
    return arduino, firmware


def test_servo_driver_on_an_uno(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    driver = arduino.servo_driver()
    assert isinstance(driver, ServoDriver)
    assert firmware.transfers() == []  # Nothing sent to the driver until a servo moves
    driver.servos[0].position = 0
    assert firmware.commands[3:5] == ['cp', 'cbst']  # A4 and A5
    # Sleep, all off, prescale 121 for 50Hz, read it back, then wake with auto-increment
    assert firmware.transfers() == [
        'cx40020010' '00', 'cx4002fd10' '00', 'cx4002fe79' '00', 'cx4001fe' '01',
        'cx40020020' '00', 'cx40050600003301' '00',
    ]
    # 1500us at 50Hz is 307 of 4096 steps: 0x133
    assert [firmware.registers[0x40][register] for register in range(6, 10)] == [0, 0, 0x33, 1]


def test_same_driver_and_bus_returned(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    assert arduino.servo_driver() is arduino.servo_driver(address=0x40)
    assert arduino.i2c_bus() is arduino.i2c_bus(sda=18, scl=19)
    assert firmware.commands.count('cp') == 1


def test_two_drivers_share_the_bus(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, addresses=(0x40, 0x41))
    arduino.servo_driver().servos[15].position = 1
    arduino.servo_driver(address=0x41).servos[0].disable()
    assert firmware.registers[0x40][0x06 + 4 * 15 + 2] == 0x9a  # 2000us: 410 steps
    assert firmware.registers[0x41][0x09] == 0x10  # Full off


def test_i2c_device_reads_and_writes(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, addresses=(0x48,))
    device = arduino.i2c_bus().device(0x48)
    device.write(0x10, [1, 2, 3])
    assert device.read(0x11, 2) == bytes([2, 3])
    device.send(0x12)
    assert device.receive(1) == bytes([3])
    assert arduino.i2c_bus().scan() == [0x48]


def test_uno_i2c_pins_cant_be_used_for_anything_else(monkeypatch) -> None:
    arduino, _ = make_arduino(monkeypatch)
    arduino.i2c_bus()
    with pytest.raises(IOError, match="Pin A4 is the I2C bus's SDA pin"):
        arduino.pins[18].mode = GPIOPinMode.OUTPUT
    with pytest.raises(ValueError, match="Pin 19 is already used by the I2C bus"):
        arduino.servo(19)
    with pytest.raises(ValueError, match="Pin 18 is already used by the I2C bus"):
        arduino.stepper(18, 4)
    arduino.pins[17].mode = GPIOPinMode.OUTPUT


def test_i2c_on_a_motors_pins_is_refused(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    firmware.commands.clear()
    arduino.stepper(18, 4)
    with pytest.raises(ValueError, match="Pin 18 is already used by another motor"):
        arduino.i2c_bus()
    assert 'cb' not in ''.join(firmware.commands)


def test_uno_refuses_other_pins(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    with pytest.raises(ValueError, match=r"I2C pins are A4 \(SDA\) and A5 \(SCL\)"):
        arduino.servo_driver(sda=2, scl=3)
    assert firmware.started is None
    arduino.pins[2].mode = GPIOPinMode.OUTPUT


def test_mega_i2c_pins_are_outside_the_numbered_pins(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, board=MEGA)
    bus = arduino.i2c_bus()
    assert firmware.started == (20, 21)
    assert repr(bus) == "<ArduinoI2CBus 20 (SDA) and 21 (SCL)>"


def test_esp32_uses_the_boards_pins_or_any_free_ones(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, board=C3)
    arduino.i2c_bus()
    assert firmware.started == (8, 9)

    arduino, firmware = make_arduino(monkeypatch, board=C3)
    bus = arduino.i2c_bus(sda=4, scl=5)
    assert firmware.started == (4, 5)
    assert repr(bus) == "<ArduinoI2CBus GPIO 4 (SDA) and GPIO 5 (SCL)>"
    with pytest.raises(IOError, match="Pin GPIO 5 is the I2C bus's SCL pin"):
        arduino.pins[5].mode = GPIOPinMode.INPUT
    arduino.pins[8].mode = GPIOPinMode.INPUT
    with pytest.raises(ValueError, match="already on GPIO 4 .SDA. and GPIO 5 .SCL."):
        arduino.servo_driver(sda=8, scl=9)


@pytest.mark.parametrize(("sda", "scl", "message"), [
    (12, 9, "Invalid sda provided"),  # Flash pin
    (4, 4, "sda and scl must be different"),
    ("4", 5, "Invalid sda provided"),
])
def test_esp32_bad_pins(monkeypatch, sda, scl, message) -> None:
    arduino, firmware = make_arduino(monkeypatch, board=C3)
    with pytest.raises(ValueError, match=message):
        arduino.i2c_bus(sda=sda, scl=scl)
    assert firmware.started is None
    assert arduino._claims == {}


def test_firmware_refusing_pins_releases_them(monkeypatch) -> None:
    arduino, firmware = make_arduino(
        monkeypatch, board=("SRcustom:9", "3300", "esp32:2,4,5,34:34", (21, 22)))
    with pytest.raises(ValueError, match="Pin 34 can only be an input"):
        arduino.i2c_bus(sda=34, scl=4)
    assert arduino._claims == {}
    arduino.pins[34].mode = GPIOPinMode.INPUT


def test_bus_is_started_again_after_the_arduino_resets(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    driver = arduino.servo_driver()
    driver.servos[0].position = 0
    firmware.started = None  # The Arduino reset
    driver.servos[0].position = -1
    assert firmware.commands[-3:] == ['cx4005060000cd0000', 'cbst', 'cx4005060000cd0000']
    assert firmware.registers[0x40][0x08] == 0xcd  # 1000us: 205 steps


def test_missing_driver_points_at_the_arduinos_pins(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, addresses=())
    with pytest.raises(I2CError, match=r"none were found.*A4 \(SDA\) and A5 \(SCL\)"):
        arduino.servo_driver().servos[0].position = 0


def test_wrong_address_names_the_devices_found(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, addresses=(0x41,))
    with pytest.raises(I2CError, match="these did: 0x41"):
        arduino.servo_driver().servos[0].position = 0


@pytest.mark.parametrize(("error", "message"), [
    (3, "didn't accept the data"),
    (5, "timed out.*SDA or SCL may be shorted"),
    (4, "found a fault on the bus"),
])
def test_bus_errors(monkeypatch, error, message) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    firmware.error = error
    with pytest.raises(I2CError, match=message):
        arduino.i2c_bus().device(0x40).write(0, 0)


def test_transfers_over_32_bytes_are_refused(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch)
    device = arduino.i2c_bus().device(0x40)
    with pytest.raises(ValueError, match="at most 32 bytes"):
        device.write(0, bytes(32))
    with pytest.raises(ValueError, match="at most 32 bytes"):
        device.read(0, 33)
    device.write(0, bytes(31))
    assert len(device.read(0, 32)) == 32


def test_same_address_as_a_servo_driver_is_refused(monkeypatch) -> None:
    arduino, _ = make_arduino(monkeypatch)
    arduino.servo_driver()
    with pytest.raises(ValueError, match="already used by a servo driver.*change this"):
        arduino.i2c_bus().device(0x40)


def test_old_firmware_needs_updating(monkeypatch) -> None:
    arduino, firmware = make_arduino(monkeypatch, board=("SRcustom:8", "5000", "", (18, 19)))
    with pytest.raises(RuntimeError, match="firmware version 9"):
        arduino.servo_driver()
    assert arduino._claims == {}


def test_simulator_has_no_i2c(monkeypatch) -> None:
    arduino, _ = make_arduino(monkeypatch)
    monkeypatch.setattr('sr.robot3.arduino.IN_SIMULATOR', True)
    with pytest.raises(I2CError, match="not in the simulator"):
        arduino.servo_driver()


def test_unexpected_reply(monkeypatch) -> None:
    bus = ArduinoI2CBus(lambda command: "R:zz", 18, 19)
    with pytest.raises(I2CError, match="unexpected I2C reply"):
        bus.device(0x40).read(0)
