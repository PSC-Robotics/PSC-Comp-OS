"""Test USB servo boards (a PCA9685 through a CP2112 adapter) against a fake adapter."""
import errno
import sys
from types import SimpleNamespace

import pytest

from sr.robot3 import I2CError, Robot
from sr.robot3.usb_servo import (
    CP2112Bus, USBServoBoard, find_adapters, find_servo_drivers,
)


class FakeCP2112:
    """
    Answers reports as the CP2112 does on the robot: nothing is sent unasked, a
    status report is sent only after a transfer, and read data is fetched with
    a force-send request.
    """

    def __init__(self, drivers=(0x40,), stuck=False):
        self.registers = {address: {0x00: 0x11, 0xFE: 0x1E} for address in drivers}
        self.pointers = {}
        self.writes = []
        self.config = None
        self.opened = False
        self.closed = False
        self.stuck = stuck
        self._replies = []
        self._status = None
        self._data = b""

    # Transport interface
    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    def set_feature(self, report):
        assert report[0] == 0x06 and len(report) == 14
        self.config = report

    def read(self):
        return self._replies.pop(0) if self._replies else None

    def write(self, report):
        kind = report[0]
        if kind == 0x14:  # write
            address, length = report[1] >> 1, report[2]
            self._transfer(address, write=bytes(report[3:3 + length]))
        elif kind == 0x10:  # read
            address = report[1] >> 1
            self._transfer(address, read=int.from_bytes(report[2:4], "big"))
        elif kind == 0x11:  # write then read
            address = report[1] >> 1
            length = int.from_bytes(report[2:4], "big")
            register = bytes(report[5:5 + report[4]])
            self._transfer(address, write=register, read=length)
        elif kind == 0x15:
            if self._status is not None and not self.stuck:
                self._replies.append(bytes([0x16, *self._status, 0, 0, 0, 0]))
            elif self.stuck:
                self._replies.append(bytes([0x16, 0x01, 0x00, 0, 0, 0, 0]))
        elif kind == 0x12:
            length = int.from_bytes(report[1:3], "big")
            chunk, self._data = self._data[:length], self._data[length:]
            self._replies.append(bytes([0x13, 0x00, len(chunk)]) + chunk)
        elif kind == 0x17:
            self._status = None

    def _transfer(self, address, write=None, read=None):
        if address not in self.registers:
            self._status = (0x03, 0x00)  # Address not acknowledged
            return
        registers = self.registers[address]
        if write:
            self.writes.append((address, write))
            self.pointers[address] = write[0]
            for offset, value in enumerate(write[1:]):
                registers[write[0] + offset] = value
        if read:
            start = self.pointers.get(address, 0)
            self._data = bytes(registers.get(start + i, 0) for i in range(read))
        self._status = (0x02, 0x05)


@pytest.fixture(autouse=True)
def no_atexit(monkeypatch):
    monkeypatch.setattr("sr.robot3.usb_servo.atexit.register", lambda *args: None)
    monkeypatch.setattr("sr.robot3.i2c.at_exit", lambda *args: None)


def boards_for(*adapters):
    fakes = dict(adapters)
    found = USBServoBoard._get_supported_boards(
        find=lambda: [(path, path.rsplit("/", 1)[1]) for path in fakes],
        make_transport=lambda path: fakes[path],
    )
    return found, fakes


def test_finds_a_servo_driver_and_configures_the_adapter():
    adapter = FakeCP2112()
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    assert list(boards) == ["008"]
    board = boards["008"]
    assert board.identify().board_type == "PSC-USB-SERVO"
    assert board.identify().asset_tag == "008"
    assert len(board.servos) == 16
    assert adapter.opened
    # 100kHz, 25ms timeouts, SCL low timeout on, one try.
    assert adapter.config == bytes.fromhex("06000186a00200001900190100" "01")
    # Detection only reads: nothing is written to the servo driver.
    assert adapter.writes == [(0x40, b"\x00"), (0x40, b"\xfe")]


def test_moving_a_servo_sets_up_the_driver_and_writes_the_pulse():
    adapter = FakeCP2112()
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    servo = boards["008"].servos[3]
    servo.position = 0
    registers = adapter.registers[0x40]
    assert registers[0xFE] == 121  # 50Hz
    off = registers[0x06 + 4 * 3 + 2] | registers[0x06 + 4 * 3 + 3] << 8
    assert off == 307  # 1500µs
    assert servo.position == 0
    servo.position = None
    assert registers[0x06 + 4 * 3 + 3] == 0x10


def test_reset_disables_every_servo():
    adapter = FakeCP2112()
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    board = boards["008"]
    board.servos[0].position = 1
    board.reset()
    assert all(adapter.registers[0x40][0x06 + 4 * port + 3] == 0x10 for port in range(16))
    assert board.servos[0].position is None


def test_several_drivers_on_one_adapter_get_their_own_names():
    adapter = FakeCP2112(drivers=(0x40, 0x41, 0x70))
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    # 0x70 is the all-call address every PCA9685 answers on, not another driver.
    assert list(boards) == ["008", "008-41"]


def test_an_adapter_with_nothing_connected_is_skipped(caplog):
    adapter = FakeCP2112(drivers=())
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    assert dict(boards) == {}
    assert "no servo driver connected" in caplog.text


def test_a_stuck_bus_gives_an_error_instead_of_hanging(caplog, monkeypatch):
    monkeypatch.setattr("sr.robot3.usb_servo.time.sleep", lambda seconds: None)
    adapter = FakeCP2112(stuck=True)
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    assert dict(boards) == {}
    assert "couldn't use it" in caplog.text


def test_an_adapter_that_cant_be_opened_is_skipped(caplog):
    adapter = FakeCP2112()

    def refuse():
        raise PermissionError(errno.EACCES, "Permission denied")
    adapter.open = refuse
    boards, _ = boards_for(("/dev/bus/usb/001/008", adapter))
    assert dict(boards) == {}
    assert "isn't allowed" in caplog.text


def test_long_writes_are_refused_with_a_clear_error():
    bus = CP2112Bus(FakeCP2112(), "X")
    with pytest.raises(I2CError, match="1 to 61 bytes"):
        bus.device(0x50).write(0, bytes(61))


def test_long_reads_come_in_several_reports():
    adapter = FakeCP2112(drivers=(0x50,))
    adapter.registers[0x50].update({i: i for i in range(100)})
    bus = CP2112Bus(adapter, "X")
    assert bus.device(0x50).read(0, 100) == bytes(range(100))


def test_scan_and_missing_devices_explain_themselves():
    bus = CP2112Bus(FakeCP2112(drivers=(0x40,)), "X")
    assert bus.scan() == [0x40]
    with pytest.raises(I2CError, match="but these did: 0x40"):
        bus.device(0x41).read(0)


def test_find_servo_drivers_ignores_chips_that_arent_pca9685s():
    adapter = FakeCP2112(drivers=(0x40, 0x48))
    adapter.registers[0x48][0xFE] = 0  # Not a possible PCA9685 prescale
    assert find_servo_drivers(CP2112Bus(adapter, "X")) == [0x40]


@pytest.mark.skipif(sys.platform == "win32", reason="Windows names can't contain a colon")
def test_find_adapters_reads_sysfs(tmp_path, monkeypatch):
    def device(name, vendor, product, bus, number, serial=None):
        folder = tmp_path / name
        folder.mkdir()
        (folder / "idVendor").write_text(vendor + "\n")
        (folder / "idProduct").write_text(product + "\n")
        (folder / "busnum").write_text(f"{bus}\n")
        (folder / "devnum").write_text(f"{number}\n")
        if serial:
            (folder / "serial").write_text(serial + "\n")
    device("1-1.1", "10c4", "ea90", 1, 8, "00F7FC2F")
    device("1-1.2", "046d", "0825", 1, 7, "WEBCAM")
    device("1-1.3", "10c4", "ea90", 1, 9)
    (tmp_path / "1-1:1.0").mkdir()  # Interfaces have no idVendor
    monkeypatch.setattr("sr.robot3.usb_servo.SYS_USB_DEVICES", str(tmp_path))
    assert find_adapters() == [
        ("/dev/bus/usb/001/008", "00F7FC2F"),
        ("/dev/bus/usb/001/009", "1-1.3"),
    ]


def test_adapters_with_the_same_serial_are_named_by_port(tmp_path, monkeypatch, caplog):
    for name, number in (("1-1.2", 8), ("1-1.4", 9)):
        folder = tmp_path / name
        folder.mkdir()
        for key, value in (("idVendor", "10c4"), ("idProduct", "ea90"), ("busnum", "1"),
                           ("devnum", str(number)), ("serial", "0001")):
            (folder / key).write_text(value + "\n")
    monkeypatch.setattr("sr.robot3.usb_servo.SYS_USB_DEVICES", str(tmp_path))
    assert find_adapters() == [
        ("/dev/bus/usb/001/008", "0001-1-1.2"),
        ("/dev/bus/usb/001/009", "0001-1-1.4"),
    ]
    assert caplog.text.count("have the serial number 0001") == 1


def test_two_servo_boards_say_how_to_choose_one():
    boards, _ = boards_for(("/dev/bus/usb/001/008", FakeCP2112()),
                           ("/dev/bus/usb/001/009", FakeCP2112()))
    robot = SimpleNamespace(_servo_boards=boards)
    with pytest.raises(RuntimeError, match=r"2 servo boards: 008, 009\. .*servo_boards\["):
        Robot.servo_board.fget(robot)
    robot._servo_boards = {"008": boards["008"]}
    assert Robot.servo_board.fget(robot) is boards["008"]
