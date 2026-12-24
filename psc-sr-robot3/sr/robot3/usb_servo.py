"""
USB servo boards: a PCA9685 servo driver connected through a CP2112 USB-to-I2C adapter.

They're found automatically when the robot starts, and work like Student Robotics'
servo board: ``robot.servo_board.servos[0].position = 0.5``.

The adapter is used directly over USB (usbdevfs), not through Linux's HID driver,
which on the brain board passes requests to the adapter but never its replies.
"""
from __future__ import annotations

import atexit
import ctypes
import errno
import glob
import logging
import os
import struct
import threading
import time
from types import MappingProxyType
from typing import Callable, Optional, Union

from .exceptions import I2CError
from .i2c import (
    EREMOTEIO, PCA9685_MODE1, PCA9685_PRESCALE, SERVO_DRIVER_USER,
    I2CBus, ServoDriver, ServoPorts, _load_ioctl,
)
from .logging import log_to_debug
from .stopping import check_not_stopping
from .utils import IN_SIMULATOR, Board, BoardIdentity

LOGGER = logging.getLogger(__name__)

CP2112_VENDOR_ID = "10c4"
CP2112_PRODUCT_ID = "ea90"
SYS_USB_DEVICES = "/sys/bus/usb/devices"

# Report IDs, from Silicon Labs AN495.
SMBUS_CONFIG = 0x06
DATA_READ_REQUEST = 0x10
DATA_WRITE_READ_REQUEST = 0x11
DATA_READ_FORCE_SEND = 0x12
DATA_READ_RESPONSE = 0x13
DATA_WRITE_REQUEST = 0x14
TRANSFER_STATUS_REQUEST = 0x15
TRANSFER_STATUS_RESPONSE = 0x16
CANCEL_TRANSFER = 0x17

STATUS_BUSY = 0x01
STATUS_COMPLETE = 0x02
STATUS_ERROR = 0x03
ERROR_ADDRESS_NACK = 0x00
ERROR_BUS_NOT_FREE = 0x01

REPORT_SIZE = 64
MAX_WRITE = 61
MAX_WRITE_READ_ADDRESS = 16
MAX_READ = 512
MAX_READ_CHUNK = 61

I2C_HZ = 100_000
# Milliseconds before the adapter gives up on a stuck transfer.
I2C_TIMEOUT_MS = 25
USB_TIMEOUT_MS = 100
STATUS_POLLS = 50

# From Linux's usbdevice_fs.h
_IOC_WRITE, _IOC_READ = 1, 2


def _ioc(direction: int, number: int, size: int) -> int:
    return (direction << 30) | (size << 16) | (ord("U") << 8) | number


class _BulkTransfer(ctypes.Structure):
    _fields_ = [
        ("ep", ctypes.c_uint),
        ("len", ctypes.c_uint),
        ("timeout", ctypes.c_uint),
        ("data", ctypes.c_void_p),
    ]


class _DisconnectClaim(ctypes.Structure):
    _fields_ = [
        ("interface", ctypes.c_uint),
        ("flags", ctypes.c_uint),
        ("driver", ctypes.c_char * 256),
    ]


class _ControlTransfer(ctypes.Structure):
    _fields_ = [
        ("bRequestType", ctypes.c_uint8),
        ("bRequest", ctypes.c_uint8),
        ("wValue", ctypes.c_uint16),
        ("wIndex", ctypes.c_uint16),
        ("wLength", ctypes.c_uint16),
        ("timeout", ctypes.c_uint32),
        ("data", ctypes.c_void_p),
    ]


USBDEVFS_CONTROL = _ioc(_IOC_READ | _IOC_WRITE, 0, ctypes.sizeof(_ControlTransfer))
USBDEVFS_BULK = _ioc(_IOC_READ | _IOC_WRITE, 2, ctypes.sizeof(_BulkTransfer))
USBDEVFS_RELEASEINTERFACE = _ioc(_IOC_READ, 16, 4)
USBDEVFS_DISCONNECT_CLAIM = _ioc(_IOC_READ, 27, ctypes.sizeof(_DisconnectClaim))
ENDPOINT_OUT = 0x01
ENDPOINT_IN = 0x81


class UsbDevfsTransport:
    """
    The adapter's interrupt endpoints, through /dev/bus/usb.

    :param path: The adapter's device file, such as /dev/bus/usb/001/008.
    """

    def __init__(self, path: str) -> None:
        self._path = path
        self._fd: Optional[int] = None
        self._last = b""

    def open(self) -> None:
        """Take the adapter from whichever kernel driver has it."""
        fd = os.open(self._path, os.O_RDWR)
        try:
            # Detaches usbhid (or hid-cp2112) and claims interface 0 in one step.
            _load_ioctl()(fd, USBDEVFS_DISCONNECT_CLAIM, _DisconnectClaim(0, 0, b""))
        except OSError:
            os.close(fd)
            raise
        self._fd = fd

    def close(self) -> None:
        """Release the adapter."""
        if self._fd is None:
            return
        try:
            _load_ioctl()(self._fd, USBDEVFS_RELEASEINTERFACE, struct.pack("I", 0))
        except OSError:
            pass
        os.close(self._fd)
        self._fd = None

    def _transfer(self, endpoint: int, data: bytes, timeout_ms: int) -> int:
        assert self._fd is not None
        buffer = ctypes.create_string_buffer(data, REPORT_SIZE)
        request = _BulkTransfer(
            endpoint, REPORT_SIZE, timeout_ms, ctypes.addressof(buffer))
        length = int(_load_ioctl()(self._fd, USBDEVFS_BULK, request))
        if endpoint == ENDPOINT_IN:
            self._last = buffer.raw[:length]
        return length

    def set_feature(self, report: bytes) -> None:
        """Send a feature report (HID SET_REPORT) over the control endpoint."""
        assert self._fd is not None
        buffer = ctypes.create_string_buffer(report, len(report))
        request = _ControlTransfer(
            0x21, 0x09, (3 << 8) | report[0], 0, len(report), USB_TIMEOUT_MS,
            ctypes.addressof(buffer))
        _load_ioctl()(self._fd, USBDEVFS_CONTROL, request)

    def write(self, report: bytes) -> None:
        """Send an output report, padded to 64 bytes."""
        self._transfer(ENDPOINT_OUT, report.ljust(REPORT_SIZE, b"\0"), USB_TIMEOUT_MS)

    def read(self) -> Optional[bytes]:
        """Wait briefly for an input report; None if there isn't one."""
        try:
            self._transfer(ENDPOINT_IN, b"", USB_TIMEOUT_MS)
        except OSError as error:
            if error.errno == errno.ETIMEDOUT:
                return None
            raise
        return self._last


Transport = UsbDevfsTransport


class CP2112Bus(I2CBus):
    """
    An I2C bus through a CP2112 USB-to-I2C adapter.

    :param transport: The adapter's USB endpoints.
    :param serial: The adapter's USB serial number, used in messages.
    """
    __slots__ = ('_transport', '_serial', '_lock', '_opened')

    def __init__(self, transport: Transport, serial: str) -> None:
        super().__init__(path=f"USB servo board {serial}")
        self._transport = transport
        self._serial = serial
        self._lock = threading.Lock()
        self._opened = False

    @property
    def _wiring_help(self) -> str:
        return (
            "Check the USB servo board's wires: SDA to SDA, SCL to SCL, GND to GND, "
            "and that the servo driver has power."
        )

    @property
    def _name(self) -> str:
        return f"USB servo board {self._serial}"

    def _open(self) -> int:
        if self._opened:
            return 0
        if IN_SIMULATOR:
            raise I2CError("USB servo boards are only available on the robot.")
        try:
            self._transport.open()
        except PermissionError as error:
            raise I2CError(
                f"Your code isn't allowed to use {self._name}. The robot's software "
                "may need updating."
            ) from error
        except OSError as error:
            raise I2CError(
                f"Can't open {self._name}: {error.strerror}. Try unplugging it and "
                "plugging it back in."
            ) from error
        self._opened = True
        atexit.register(self._transport.close)
        self._configure()
        return 0

    def _configure(self) -> None:
        """Set the clock, and timeouts so a stuck bus gives an error instead of hanging."""
        config = (
            bytes([SMBUS_CONFIG]) + I2C_HZ.to_bytes(4, "big")
            + bytes([0x02, 0x00])  # The adapter's own address, no automatic read reports
            + I2C_TIMEOUT_MS.to_bytes(2, "big") + I2C_TIMEOUT_MS.to_bytes(2, "big")
            + bytes([0x01])  # Give up if SCL is held low for 25ms
            + (1).to_bytes(2, "big")  # Try each transfer once
        )
        self._transport.set_feature(config)
        self._transport.write(bytes([CANCEL_TRANSFER, 0x01]))
        self._drain()

    def _drain(self) -> None:
        for _ in range(4):
            if self._transport.read() is None:
                return

    def _wait_for(self, report_id: int) -> bytes:
        for _ in range(4):
            report = self._transport.read()
            if report and report[0] == report_id:
                return report
        raise OSError(errno.ETIMEDOUT, "The USB servo board didn't reply")

    def _wait_until_done(self) -> None:
        for _ in range(STATUS_POLLS):
            self._transport.write(bytes([TRANSFER_STATUS_REQUEST, 0x01]))
            report = self._wait_for(TRANSFER_STATUS_RESPONSE)
            status, detail = report[1], report[2]
            if status == STATUS_COMPLETE:
                return
            if status == STATUS_ERROR:
                if detail == ERROR_ADDRESS_NACK:
                    raise OSError(EREMOTEIO, "Remote I/O error")
                if detail == ERROR_BUS_NOT_FREE:
                    raise OSError(errno.EBUSY, "the bus is stuck")
                raise OSError(errno.EIO, "Input/output error")
            time.sleep(0.001)
        self._transport.write(bytes([CANCEL_TRANSFER, 0x01]))
        raise OSError(errno.ETIMEDOUT, "The I2C transfer didn't finish")

    def _collect(self, length: int) -> bytes:
        data = b""
        while len(data) < length:
            chunk = min(length - len(data), MAX_READ_CHUNK)
            self._transport.write(bytes([DATA_READ_FORCE_SEND]) + chunk.to_bytes(2, "big"))
            report = self._wait_for(DATA_READ_RESPONSE)
            received = report[3:3 + report[2]]
            if not received:
                raise OSError(errno.EIO, "The USB servo board sent no data")
            data += received
        return data[:length]

    def _write(self, address: int, data: bytes) -> None:
        if not 1 <= len(data) <= MAX_WRITE:
            raise I2CError(
                f"{self._name} can write 1 to {MAX_WRITE} bytes at once, not {len(data)}")
        self._transport.write(
            bytes([DATA_WRITE_REQUEST, address << 1, len(data)]) + data)
        self._wait_until_done()

    def _read(self, address: int, length: int, register: Optional[bytes] = None) -> bytes:
        if not 1 <= length <= MAX_READ:
            raise I2CError(f"{self._name} can read 1 to {MAX_READ} bytes at once")
        if register is None:
            self._transport.write(
                bytes([DATA_READ_REQUEST, address << 1]) + length.to_bytes(2, "big"))
        else:
            self._transport.write(
                bytes([DATA_WRITE_READ_REQUEST, address << 1]) + length.to_bytes(2, "big")
                + bytes([len(register)]) + register)
        self._wait_until_done()
        return self._collect(length)

    def _raw_transfer(self, address: int, *messages: Union[bytes, int]) -> list[bytes]:
        with self._lock:
            check_not_stopping()
            self._open()
            results = []
            index = 0
            while index < len(messages):
                part = messages[index]
                following = messages[index + 1] if index + 1 < len(messages) else None
                if (
                    isinstance(part, bytes) and isinstance(following, int)
                    and 1 <= len(part) <= MAX_WRITE_READ_ADDRESS
                ):
                    # A register address then a read, with a repeated start between.
                    results.append(self._read(address, following, register=part))
                    index += 2
                elif isinstance(part, bytes):
                    self._write(address, part)
                    index += 1
                else:
                    results.append(self._read(address, part))
                    index += 1
            return results

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} {self._serial}>"


class USBServoBoard(Board):
    """
    A servo board on USB: a PCA9685 servo driver connected through a CP2112 adapter.

    It works like Student Robotics' servo board, with 16 servos instead of 12.

    :param bus: The adapter's I2C bus.
    :param address: The servo driver's I2C address.
    :param asset_tag: The board's name in ``robot.servo_boards``.
    """
    __slots__ = ('_bus', '_driver', '_identity')

    @staticmethod
    def get_board_type() -> str:
        """
        Return the type of the board.

        :return: The literal string 'PSC-USB-SERVO'.
        """
        return 'PSC-USB-SERVO'

    def __init__(self, bus: CP2112Bus, address: int, asset_tag: str) -> None:
        self._bus = bus
        # Found by find_servo_drivers, and logged as the board, so not announced again
        self._driver = ServoDriver(bus._reserve(address, SERVO_DRIVER_USER), announce=False)
        self._identity = BoardIdentity(
            manufacturer='PSC Robotics',
            board_type=self.get_board_type(),
            asset_tag=asset_tag,
            sw_version='PCA9685',
        )

    @classmethod
    def _get_supported_boards(
        cls, find: Optional[Callable[[], list[tuple[str, str]]]] = None,
        make_transport: Callable[[str], Transport] = UsbDevfsTransport,
    ) -> MappingProxyType[str, USBServoBoard]:
        """
        Find the USB servo boards.

        :param find: Lists (device file, serial number) for each adapter; for tests.
        :param make_transport: Opens an adapter's device file; for tests.
        :return: A mapping of serial numbers to boards.
        """
        if IN_SIMULATOR:
            return MappingProxyType({})
        boards: dict[str, USBServoBoard] = {}
        for path, serial in (find or find_adapters)():
            bus = CP2112Bus(make_transport(path), serial)
            try:
                addresses = find_servo_drivers(bus)
            except I2CError as error:
                LOGGER.warning(f"Found a USB servo board, but couldn't use it: {error}")
                continue
            except OSError as error:
                LOGGER.warning(
                    f"Found a USB servo board, but couldn't use it: {error.strerror}. "
                    "Check its wiring, then unplug it and plug it back in.")
                continue
            if not addresses:
                LOGGER.warning(
                    f"USB servo board {serial} has no servo driver connected. "
                    f"{bus._wiring_help}")
                continue
            for address in addresses:
                name = serial if address == addresses[0] else f"{serial}-{address:02X}"
                boards[name] = cls(bus, address, name)
        return MappingProxyType(boards)

    @property
    @log_to_debug
    def servos(self) -> ServoPorts:
        """
        The servos, by the number printed on the board, from 0 to 15.

        :return: The servos.
        """
        return self._driver.servos

    @log_to_debug
    def identify(self) -> BoardIdentity:
        """
        Get the identity of the board.

        :return: The identity of the board.
        """
        return self._identity

    @log_to_debug
    def reset(self) -> None:
        """Disable every servo."""
        for servo in self._driver.servos:
            servo.disable()

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__}: {self._identity.asset_tag}>"


def find_adapters() -> list[tuple[str, str]]:
    """
    Find the CP2112 adapters plugged in.

    :return: (device file, serial number) for each adapter.
    """
    adapters = []
    for device in sorted(glob.glob(os.path.join(SYS_USB_DEVICES, "*"))):
        try:
            with open(os.path.join(device, "idVendor")) as file:
                vendor = file.read().strip()
            with open(os.path.join(device, "idProduct")) as file:
                product = file.read().strip()
            if (vendor, product) != (CP2112_VENDOR_ID, CP2112_PRODUCT_ID):
                continue
            with open(os.path.join(device, "busnum")) as file:
                bus = int(file.read())
            with open(os.path.join(device, "devnum")) as file:
                number = int(file.read())
            try:
                with open(os.path.join(device, "serial")) as file:
                    serial = file.read().strip()
            except OSError:
                serial = os.path.basename(device)
        except (OSError, ValueError):
            continue
        adapters.append((
            f"/dev/bus/usb/{bus:03d}/{number:03d}",
            serial or "unknown",
            os.path.basename(device),
        ))
    # Some adapters all have the same serial number. Those are named by the USB port
    # they're plugged into instead, so each still gets a name of its own.
    serials = [serial for _, serial, _ in adapters]
    named = []
    warned = set()
    for path, serial, port in adapters:
        if serials.count(serial) > 1:
            if serial not in warned:
                warned.add(serial)
                LOGGER.warning(
                    f"{serials.count(serial)} USB servo boards have the serial number "
                    f"{serial}, so they're named by the USB port they're plugged into, "
                    f"such as {serial}-{port}. Keep each in the same port.")
            serial = f"{serial}-{port}"
        named.append((path, serial))
    return named


# 0x70 is every PCA9685's "all call" address, so it's never a separate driver.
PCA9685_ALL_CALL = 0x70
PCA9685_ADDRESSES = [a for a in range(0x40, 0x78) if a != PCA9685_ALL_CALL]


def find_servo_drivers(bus: CP2112Bus) -> list[int]:
    """
    Find the PCA9685 servo drivers on an adapter, by reading registers only.

    :return: Their addresses.
    """
    found = []
    for address in PCA9685_ADDRESSES:
        try:
            mode1, prescale = (
                bus._raw_transfer(address, bytes([PCA9685_MODE1]), 1)[0][0],
                bus._raw_transfer(address, bytes([PCA9685_PRESCALE]), 1)[0][0],
            )
        except OSError as error:
            if error.errno in (EREMOTEIO, errno.ENXIO):
                continue
            raise
        # A PCA9685's prescale register can't be below 3.
        if prescale >= 3:
            LOGGER.debug(f"PCA9685 at {address:#04x}: MODE1={mode1:#04x}")
            found.append(address)
    return found
