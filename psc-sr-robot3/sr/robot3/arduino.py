"""The Arduino module provides an interface to the Arduino firmware."""
from __future__ import annotations

import logging
import threading
import time
import warnings
from collections import Counter
from enum import Enum, IntEnum
from types import MappingProxyType
from typing import Optional, Sequence

from serial.tools.list_ports import comports
from serial.tools.list_ports_common import ListPortInfo

from .exceptions import I2CError, IncorrectBoardError
from .i2c import (
    DEFAULT_SERVO_DRIVER_ADDRESS,
    SERVO_DRIVER_USER, ArduinoI2CBus, ServoDriver,
)
from .logging import log_to_debug
from .motor_board import MotorPower
from .pin_motors import NEEDS_FIRMWARE_8, DCMotor, Stepper
from .serial_wrapper import SerialWrapper
from .stopping import at_exit
from .utils import (
    IN_SIMULATOR, Board, BoardIdentity, float_bounds_check,
    get_simulator_boards, get_USB_identity, map_to_float, map_to_int,
)

logger = logging.getLogger(__name__)
BAUDRATE = 115200
MAX_STEPPER_COMMAND_US = 350_000
MAX_STEPPER_DELAY_US = 10_000
MIN_STEPPER_DELAY_US = 2
MAX_STEPPER_STEPS = 99999
DEFAULT_STEP_DELAY_US = 1000
STEPPER_PIN_COMMAND = 's'
PWM_COMMAND = 'w'
SERVO_COMMAND = 'e'
BACKGROUND_STEPPER_COMMAND = 't'
I2C_COMMAND = 'c'
# Firmware version 8 steps up to 4 stepper motors itself, in the background.
BACKGROUND_STEPPER_FW_VERSION = 8
MAX_BACKGROUND_STEPPERS = 4
MIN_BACKGROUND_DELAY_US = 50          # 20000 steps per second
MAX_BACKGROUND_DELAY_US = 1_000_000   # 1 step per second
# The firmware stops its steppers after 2 seconds without a command; while any move,
# the library checks on them more often than that.
STEPPER_KEEPALIVE_S = 0.5
STEPPER_POLL_S = 0.02
if IN_SIMULATOR:
    # Place each command on a new line in the simulator to simplify the implementation
    ENDLINE = '\n'
else:
    ENDLINE = ''

# USB IDs of boards the PSC firmware runs on, from the Arduino cores' boards.txt.
# The board is only used if it then answers with SR-compatible firmware.
SUPPORTED_VID_PIDS = {
    # Uno R3, Uno Mini
    (0x2341, 0x0043), (0x2341, 0x0001), (0x2341, 0x0243), (0x2341, 0x006A),
    (0x2341, 0x0062), (0x2A03, 0x0043),
    # Uno R4 Minima and WiFi
    (0x2341, 0x0069), (0x2341, 0x0369), (0x2341, 0x1002), (0x2341, 0x006D),
    # Mega 2560
    (0x2341, 0x0010), (0x2341, 0x0042), (0x2341, 0x0210), (0x2341, 0x0242),
    (0x2A03, 0x0010), (0x2A03, 0x0042),
    # Leonardo and Micro (running a sketch, not the bootloader)
    (0x2341, 0x8036), (0x2A03, 0x8036), (0x2341, 0x8037), (0x2A03, 0x8037),
    (0x2341, 0x8237),
    # Nano Every, Uno WiFi Rev2
    (0x2341, 0x0058), (0x03EB, 0x2145),
    # Due (Programming Port)
    (0x2341, 0x003D), (0x2A03, 0x003D),
    # Zero (Programming Port), Nano 33 IoT, MKR WiFi 1010, MKR Zero
    (0x03EB, 0x2157), (0x2341, 0x8057), (0x2341, 0x8054), (0x2341, 0x804F),
    # Clones with CH340 / CH9102 USB chips
    (0x1A86, 0x7523), (0x1A86, 0x55D4),
    # Ruggeduino
    (0x10C4, 0xEA60), (0x16D0, 0x0613),
}
# Boards whose USB is the ESP32 chip's own, with any product ID: ESP32-S2, S3, C3,
# C6 and H2 boards. Other ESP32 boards use USB chips such as the CH340, above.
SUPPORTED_VIDS = {0x303A}

# Firmware from this version reports its analog reference voltage ('m' command).
ANALOG_REFERENCE_FW_VERSION = 5
# Firmware from this version can set PWM duty cycles ('w' command), for DC motors.
PWM_FW_VERSION = 6
# Firmware from this version can drive servos ('e' command).
SERVO_FW_VERSION = 7
# The servo pulses the firmware can send, in microseconds.
SERVO_MIN_US, SERVO_MAX_US = 500, 2500
# On boards such as the Uno, the servos' timer also makes the PWM on these pins.
SERVO_TIMER_PINS = (9, 10)
SERVO_TIMER_HELP = (
    "On most Arduinos, such as the Uno, servos use the timer that makes the PWM on pins 9 "
    "and 10, so pins 9 and 10 can't drive DC motors while a servo is in use. Use pins 3, 5, "
    "6 or 11 for DC motors.")
DEFAULT_ANALOG_REFERENCE_V = 5.0
# Firmware from this version reports the board's name ('b' command), and on an
# ESP32 its pins: "esp32c3:0,1,2,...:0,1,2,3,4", the usable pins then the analog ones.
BOARD_NAME_FW_VERSION = 9
# Firmware from this version drives I2C devices, such as PCA9685 servo drivers.
I2C_FW_VERSION = 9


class GPIOPinMode(str, Enum):
    """The possible modes for a GPIO pin."""
    INPUT = 'INPUT'
    INPUT_PULLUP = 'INPUT_PULLUP'
    OUTPUT = 'OUTPUT'


class AnalogPins(IntEnum):
    """The analog pins on the Arduino."""
    A0 = 14
    A1 = 15
    A2 = 16
    A3 = 17
    A4 = 18
    A5 = 19


MODE_CHAR_MAP = {
    GPIOPinMode.INPUT: 'i',
    GPIOPinMode.INPUT_PULLUP: 'p',
    GPIOPinMode.OUTPUT: 'o',
}


DIGITAL_READ_MODES = {GPIOPinMode.INPUT, GPIOPinMode.INPUT_PULLUP, GPIOPinMode.OUTPUT}
DIGITAL_WRITE_MODES = {GPIOPinMode.OUTPUT}
ANALOG_READ_MODES = {GPIOPinMode.INPUT}


def _arduino_names(ports: Sequence[ListPortInfo]) -> list[str]:
    """
    The name of the Arduino on each port, used in ``Robot.arduinos``.

    It's the board's USB serial number. Many cheaper boards don't have one, or all have
    the same one, so those are named after the USB port they're plugged into, as cameras
    are: ``usb-1-1.2``. They keep that name while they stay in that port.
    """
    serials = [get_USB_identity(port).asset_tag for port in ports]
    counts = Counter(serials)
    names = []
    for port, serial_number in zip(ports, serials):
        if serial_number and counts[serial_number] == 1:
            names.append(serial_number)
        elif location := getattr(port, 'location', None):
            # The location can end with the USB interface: 1-1.2:1.0
            names.append(f"usb-{location.split(':')[0]}")
        else:
            names.append(port.device)
    return names


class Arduino(Board):
    """
    The Arduino board interface.

    This is intended to be used with Arduino boards running the SR or PSC
    firmware. Pins are numbered like an Uno (2-13, A0-A5) on every Arduino. On an ESP32
    they're the GPIO numbers printed on the board.

    :param serial_port: The serial port to connect to.
    :param initial_identity: The identity of the board, as reported by the USB descriptor.
    """
    __slots__ = (
        '_serial_num', '_serial', '_pins', '_identity', '_motors', '_claims', '_keepalive',
        '_keepalive_lock', '_keepalive_stop', '_board_name', '_servo_timer_pins', '_i2c',
        '_servo_drivers',
    )

    @staticmethod
    def get_board_type() -> str:
        """
        Return the type of the board.

        :return: The literal string 'Arduino'.
        """
        return 'Arduino'

    def __init__(
        self,
        serial_port: str,
        initial_identity: Optional[BoardIdentity] = None,
    ) -> None:
        if initial_identity is None:
            initial_identity = BoardIdentity()

        # The arduino firmware cannot access the serial number reported in the USB descriptor
        self._serial_num = initial_identity.asset_tag
        self._serial = SerialWrapper(
            serial_port,
            BAUDRATE,
            identity=initial_identity,
            delay_after_connect=2,  # Wait for the board to reset after connecting
        )

        self._pins = (
            tuple(  # Pins 0 and 1 are reserved for serial comms
                Pin(self._serial, index, supports_analog=False, disabled=True)
                for index in range(2))
            + tuple(Pin(self._serial, index, supports_analog=False) for index in range(2, 14))
            + tuple(Pin(self._serial, index, supports_analog=True) for index in range(14, 20))
        )

        # Motors by kind and pins, and which motor uses each pin.
        self._motors: dict[tuple, object] = {}
        self._claims: dict[int, tuple] = {}
        self._keepalive: Optional[threading.Thread] = None
        self._keepalive_lock = threading.Lock()
        self._keepalive_stop = False
        self._i2c: Optional[ArduinoI2CBus] = None
        self._servo_drivers: dict[int, ServoDriver] = {}

        self._identity = self.identify()
        # Arduino board type is not validated to allow for custom firmwares
        if not self._identity.board_type.startswith('SR'):
            raise IncorrectBoardError(self._identity.board_type, 'SR*')
        self._serial.set_identity(self._identity)

        analog_reference = self._read_analog_reference()
        for pin in self._pins:
            pin._analog_reference = analog_reference

        self._board_name = ''
        self._servo_timer_pins: tuple[int, ...] = SERVO_TIMER_PINS
        if self._firmware_version() >= BOARD_NAME_FW_VERSION:
            self._read_board_pins(analog_reference)
        at_exit(self._release_outputs)

    def _read_board_pins(self, analog_reference: float) -> None:
        """
        Ask firmware version 9 or later which board it's on.

        An ESP32 also lists its pins, which are its GPIO numbers, so they replace the
        Uno's. Its servos don't share a timer with pins 9 and 10.
        """
        fields = self._serial.query('b', endl=ENDLINE).strip().split(':')
        self._board_name = fields[0]
        if len(fields) < 3:
            return

        def pin_list(field: str) -> set[int]:
            return {int(pin) for pin in field.split(',') if pin.strip()}

        usable, analog = pin_list(fields[1]), pin_list(fields[2])
        if not usable:
            return
        # GPIO numbers past 29 are sent as bytes beyond ASCII
        self._serial.encoding = 'latin-1'
        self._servo_timer_pins = ()
        self._pins = tuple(
            Pin(
                self._serial, index, supports_analog=index in analog,
                disabled=False if index in usable else f"Pin {index} isn't on this board",
            )
            for index in range(max(usable) + 1)
        )
        for pin in self._pins:
            pin._analog_reference = analog_reference

    def _read_analog_reference(self) -> float:
        """
        Get the voltage that an analog reading's full scale represents.

        3.3V boards such as the Due read up to 3.3V. Firmware before version 5
        doesn't report it, so 5V is assumed, as on an Uno.
        """
        if self._firmware_version() < ANALOG_REFERENCE_FW_VERSION:
            return DEFAULT_ANALOG_REFERENCE_V
        try:
            return int(self._serial.query('m', endl=ENDLINE)) / 1000
        except ValueError:
            return DEFAULT_ANALOG_REFERENCE_V

    def _firmware_version(self) -> int:
        """Get the firmware's major version, or 0 if it doesn't report a number."""
        try:
            return int(self._identity.sw_version.split('.')[0])
        except ValueError:
            return 0

    @classmethod
    def _get_valid_board(
        cls,
        serial_port: str,
        initial_identity: Optional[BoardIdentity] = None,
    ) -> Optional[Arduino]:
        """
        Attempt to connect to an Arduino and returning None if it fails identification.

        :param serial_port: The serial port to connect to.
        :param initial_identity: The identity of the board, as reported by the USB descriptor.

        :return: An Arduino object, or None if the board could not be identified.
        """
        try:
            board = cls(serial_port, initial_identity)
        except IncorrectBoardError as err:
            logger.warning(
                f"Board returned type {err.returned_type!r}, "
                f"expected {err.expected_type!r}. Ignoring this device")
            return None
        except Exception:
            if initial_identity is not None:
                if initial_identity.board_type == 'manual':
                    logger.warning(
                        f"Manually specified Arduino at port {serial_port!r} "
                        "could not be identified. Ignoring this device")
                elif initial_identity.manufacturer == 'sbot_simulator':
                    logger.warning(
                        f"Simulator specified arduino at port {serial_port!r} "
                        "could not be identified. Ignoring this device")
                return None

            logger.warning(
                f"Found Arduino-like serial port at {serial_port!r}, "
                "but it could not be identified. Ignoring this device")
            return None
        return board

    @classmethod
    def _get_simulator_boards(cls) -> MappingProxyType[str, Arduino]:
        """
        Get the simulator boards.

        :return: A mapping of board serial numbers to Arduinos
        """
        boards = {}
        # The filter here is the name of the emulated board in the simulator
        for board_info in get_simulator_boards('Arduino'):

            # Create board identity from the info given
            initial_identity = BoardIdentity(
                manufacturer='sbot_simulator',
                board_type=board_info.type_str,
                asset_tag=board_info.serial_number,
            )
            if (board := cls._get_valid_board(board_info.url, initial_identity)) is None:
                continue

            boards[board._identity.asset_tag] = board
        return MappingProxyType(boards)

    @classmethod
    def _get_supported_boards(
        cls,
        manual_boards: Optional[list[str]] = None,
        ignored_serials: Optional[list[str]] = None,
    ) -> MappingProxyType[str, Arduino]:
        """
        Discover the connected Arduinos, by matching the USB descriptor to SUPPORTED_VID_PIDS
        or SUPPORTED_VIDS.

        :param manual_boards: A list of manually specified board port strings,
            defaults to None
        :param ignored_serials: The names of Arduinos to ignore during board discovery
        :return: A mapping of names, from _arduino_names, to Arduinos
        """
        if IN_SIMULATOR:
            return cls._get_simulator_boards()

        boards = {}
        if ignored_serials is None:
            ignored_serials = []
        ports = [
            port for port in comports()
            if (port.vid, port.pid) in SUPPORTED_VID_PIDS or port.vid in SUPPORTED_VIDS
        ]
        for port, name in zip(ports, _arduino_names(ports)):
            # Create board identity from USB port info
            initial_identity = get_USB_identity(port)
            if {initial_identity.asset_tag, name} & set(ignored_serials):
                continue
            initial_identity = initial_identity._replace(asset_tag=name)

            if (board := cls._get_valid_board(port.device, initial_identity)) is None:
                continue

            boards[board._identity.asset_tag] = board

        # Add any manually specified boards
        if isinstance(manual_boards, list):
            for manual_port in manual_boards:
                # Create board identity from the info given
                initial_identity = BoardIdentity(
                    board_type='manual',
                    asset_tag=manual_port,
                )

                if (board := cls._get_valid_board(manual_port, initial_identity)) is None:
                    continue

                boards[board._identity.asset_tag] = board
        return MappingProxyType(boards)

    @log_to_debug
    def identify(self) -> BoardIdentity:
        """
        Get the identity of the board.

        The asset tag of the board is its name in ``Robot.arduinos``: the serial number
        from the USB descriptor, or the USB port it's plugged into if it has no serial
        number of its own.

        :return: The identity of the board.
        """
        response = self._serial.query('v', endl=ENDLINE)
        response_fields = response.split(':')

        # The arduino firmware cannot access the serial number reported in the USB descriptor
        return BoardIdentity(
            manufacturer=(
                "Student Robotics"
                if response_fields[0].startswith('SR')
                else "Arduino"),
            board_type=response_fields[0],
            asset_tag=self._serial_num,
            sw_version=response_fields[1],
        )

    @property
    @log_to_debug
    def pins(self) -> tuple[Pin, ...]:
        """
        The pins on the Arduino.

        :return: A tuple of the pins on the Arduino.
        """
        return self._pins

    @log_to_debug
    def command(self, command: str) -> str:
        """
        Send a command to the board.

        :param command: The command to send to the board.
        :return: The response from the board.
        """
        if IN_SIMULATOR:
            logger.warning("The command method is not fully supported in the simulator")
        return self._serial.query(command, endl=ENDLINE)

    def map_pin_number(self, pin_number: int) -> str:
        """
        Map the pin number to the the serial format.
        Pin numbers are sent as printable ASCII characters, with 0 being 'a'.

        :param pin_number: The pin number to encode.
        :return: The pin number in the serial format.
        :raises ValueError: If the pin number is invalid.
        """
        try:  # bounds check
            self.pins[pin_number]._check_if_disabled()
        except (IndexError, IOError):
            raise ValueError("Invalid pin provided") from None
        return chr(pin_number + ord('a'))

    @log_to_debug
    def ultrasound_measure(
        self,
        pulse_pin: int,
        echo_pin: int,
    ) -> int:
        """
        Measure the distance to an object using an ultrasound sensor.

        The sensor can only measure distances up to 4m.

        :param pulse_pin: The pin to send the ultrasound pulse from.
        :param echo_pin: The pin to read the ultrasound echo from.
        :raises ValueError: If either of the pins are invalid
        :return: The distance measured by the ultrasound sensor in mm.
        """
        try:  # bounds check
            pulse_id = self.map_pin_number(pulse_pin)
        except ValueError:
            raise ValueError("Invalid pulse pin provided") from None
        try:
            echo_id = self.map_pin_number(echo_pin)
        except ValueError:
            raise ValueError("Invalid echo pin provided") from None

        response = self._serial.query(f'u{pulse_id}{echo_id}', endl=ENDLINE)
        return int(response)

    @log_to_debug
    def _stepper_move(
        self,
        step_pin: int,
        direction_pin: int,
        steps: int,
        *,
        direction: bool = True,
        step_delay_us: int = 1000,
    ) -> None:
        """Move a step/direction driver by a finite number of steps.

        The Arduino generates one 2 microsecond STEP pulse per step and holds
        the STEP line low for ``step_delay_us`` between pulses. This is a
        blocking operation; the maximum pulse train is bounded to fit within
        the serial command timeout. Acceleration and position tracking are not
        provided.

        :param step_pin: Arduino pin connected to the driver's STEP input.
        :param direction_pin: Arduino pin connected to the driver's DIR input.
        :param steps: Number of rising STEP edges to generate (1 to 99999).
        :param direction: True drives DIR high; False drives DIR low.
        :param step_delay_us: Low time between STEP pulses in microseconds.
        :raises ValueError: If pins, step count, direction, or timing are invalid.
        :raises RuntimeError: If the attached firmware does not support this command.
        """
        if not isinstance(steps, int) or isinstance(steps, bool) or not 1 <= steps <= 99999:
            raise ValueError("steps must be an integer from 1 to 99999")
        if not isinstance(direction, bool):
            raise ValueError("direction must be a bool")
        if (
            not isinstance(step_delay_us, int)
            or isinstance(step_delay_us, bool)
            or not 2 <= step_delay_us <= MAX_STEPPER_DELAY_US
        ):
            raise ValueError(
                f"step_delay_us must be an integer from 2 to {MAX_STEPPER_DELAY_US}"
            )
        if steps * (step_delay_us + 100) > MAX_STEPPER_COMMAND_US:
            raise ValueError(
                "stepper move is too long for one serial command; use smaller moves"
            )
        if step_pin == direction_pin:
            raise ValueError("step_pin and direction_pin must be different")
        for pin in (step_pin, direction_pin):
            owner = self._claims.get(pin)
            if owner is not None and owner[0] != 'stepper':
                raise ValueError(f"Pin {pin} is already used by {self._describe(owner)}")

        try:
            step_pin_id = self.map_pin_number(step_pin)
        except (TypeError, ValueError):
            raise ValueError("Invalid step pin provided") from None
        try:
            direction_pin_id = self.map_pin_number(direction_pin)
        except (TypeError, ValueError):
            raise ValueError("Invalid direction pin provided") from None

        command = (
            f"{STEPPER_PIN_COMMAND}{step_pin_id}{direction_pin_id}"
            f"{int(direction)}{steps:05d}{step_delay_us:05d}"
        )
        response = self._serial.query(command, endl=ENDLINE)
        if response != "OK":
            raise RuntimeError(
                "Arduino firmware does not support stepper_move; update its firmware"
            )

    def stepper_move(
        self,
        step_pin: int,
        direction_pin: int,
        steps: int,
        *,
        direction: bool = True,
        step_delay_us: int = 1000,
    ) -> None:
        """
        Deprecated: use ``robot.arduino.stepper(step_pin, direction_pin).move(steps)``, which
        also counts the motor's position. This still works, but logs a warning.

        Moves a step/direction stepper driver by a number of steps, as ``stepper().move``.
        """
        warnings.warn(
            "stepper_move() is deprecated: use "
            f"robot.arduino.stepper({step_pin}, {direction_pin}).move("
            f"{steps if direction else -steps}) instead",
            DeprecationWarning, stacklevel=2)
        self._stepper_move(
            step_pin, direction_pin, steps, direction=direction, step_delay_us=step_delay_us)

    @staticmethod
    def _describe(owner: tuple) -> str:
        if owner[0] == 'i2c':
            return "the I2C bus"
        return "another motor or servo"

    def _claim(self, key: tuple, pins: tuple[int, ...], names: tuple[str, ...]) -> None:
        for pin, name in zip(pins, names):
            # Checked first, as the I2C bus's pins can't be used for anything else.
            owner = self._claims.get(pin) if isinstance(pin, int) else None
            if owner is not None and owner != key:
                raise ValueError(f"Pin {pin} is already used by {self._describe(owner)}")
            try:
                self.map_pin_number(pin)
            except (TypeError, ValueError):
                raise ValueError(f"Invalid {name.replace('_', ' ')} provided") from None
        if len(set(pins)) != len(pins):
            raise ValueError(f"{' and '.join(names)} must be different")
        for pin in pins:
            self._claims[pin] = key

    def _release_outputs(self) -> None:
        """
        Make the pins set as outputs inputs again while exiting, as the brain board's
        are, so nothing is left driven. Registered as an exit handler.
        """
        for pin in self._pins:
            if pin._mode == GPIOPinMode.OUTPUT:
                try:
                    pin.mode = GPIOPinMode.INPUT
                except Exception:
                    logger.warning(f"Failed to turn off the output pins of {self!r}.")
                    return

    def _set_duty(self, pin: int, duty: float) -> None:
        response = self._serial.query(
            f"{PWM_COMMAND}{self.map_pin_number(pin)}{round(duty * 255):03d}", endl=ENDLINE)
        if response != "OK":
            raise RuntimeError(
                "Arduino firmware does not support DC motors; update its firmware")

    def _stop_dc_motors(self) -> None:
        """Let the DC motors coast while exiting. Registered as an exit handler."""
        for motor in self._motors.values():
            if isinstance(motor, DCMotor):
                try:
                    motor.power = MotorPower.COAST
                except Exception:
                    logger.warning(f"Failed to stop {motor!r}.")

    @log_to_debug
    def dc_motor(self, in1_pin: int, in2_pin: int) -> DCMotor:
        """
        Get a DC motor connected through a two-input driver, such as a DRV8871.

        Set its ``power`` from -1 to 1, or to ``BRAKE`` or ``COAST``. Both pins must
        support PWM (on an Uno: 3, 5, 6, 9, 10 and 11). Asking for the same pins again
        returns the same motor. The motor starts coasting, and is stopped when your
        code ends.

        :param in1_pin: Arduino pin connected to the driver's IN1 input.
        :param in2_pin: Arduino pin connected to the driver's IN2 input.
        :raises ValueError: If a pin is invalid or used by another motor.
        :raises RuntimeError: If the Arduino's firmware is too old for DC motors.
        """
        key = ('dc', in1_pin, in2_pin)
        if key not in self._motors:
            if self._uses_servos() and {in1_pin, in2_pin} & set(self._servo_timer_pins):
                raise ValueError(SERVO_TIMER_HELP)
            self._claim(key, (in1_pin, in2_pin), ('in1_pin', 'in2_pin'))
            if self._firmware_version() < PWM_FW_VERSION:
                del self._claims[in1_pin], self._claims[in2_pin]
                raise RuntimeError(
                    f"DC motors need Arduino firmware version {PWM_FW_VERSION} or later; "
                    "update its firmware"
                )
            if not any(isinstance(motor, DCMotor) for motor in self._motors.values()):
                at_exit(self._stop_dc_motors)

            def set_inputs(in1: float, in2: float) -> None:
                self._set_duty(in1_pin, in1)
                self._set_duty(in2_pin, in2)

            self._motors[key] = DCMotor(set_inputs, f"IN1=pin {in1_pin} IN2=pin {in2_pin}")
        return self._motors[key]  # type: ignore[return-value]

    @log_to_debug
    def stepper(
        self,
        step_pin: int,
        direction_pin: int,
        *,
        max_speed: Optional[float] = None,
        step_delay_us: Optional[int] = None,
        acceleration: Optional[float] = None,
    ) -> Stepper:
        """
        Get a stepper motor connected through a step/direction driver, such as an A4988.

        Move it with ``move(steps)``, or keep it turning with ``speed``; it counts its
        ``position`` in steps. With firmware version 8 or later, the Arduino steps up to
        4 motors itself, in the background, so they can move at once, as on the brain
        board. Older firmware moves one motor at a time, waiting for each move.
        Asking for the same pins again returns the same motor.

        :param step_pin: Arduino pin connected to the driver's STEP input.
        :param direction_pin: Arduino pin connected to the driver's DIR input.
        :param max_speed: The speed moves use when they don't give one, in steps per
            second (1 to 20000; 100 to 500000 before firmware version 8). Defaults to
            1000 for a new motor.
        :param acceleration: How quickly the motor speeds up and slows down, in steps
            per second per second. Defaults to None: start and stop at full speed.
            Needs firmware version 8.
        :param step_delay_us: The time between steps, in microseconds, instead of
            ``max_speed``.
        :raises ValueError: If a pin is invalid or used by another motor.
        :raises RuntimeError: If the Arduino already has 4 background steppers.
        """
        if max_speed is not None and step_delay_us is not None:
            raise ValueError("give max_speed or step_delay_us, not both")
        key = ('stepper', step_pin, direction_pin)
        background = self._firmware_version() >= BACKGROUND_STEPPER_FW_VERSION
        if key not in self._motors and background:
            self._claim(key, (step_pin, direction_pin), ('step_pin', 'direction_pin'))
            try:
                self._motors[key] = ArduinoStepper(self, step_pin, direction_pin)
            except Exception:
                del self._claims[step_pin], self._claims[direction_pin]
                raise
            if sum(isinstance(m, ArduinoStepper) for m in self._motors.values()) == 1:
                at_exit(self._stop_steppers)
        elif key not in self._motors:
            if acceleration is not None:
                Stepper._check_acceleration(acceleration)
                raise ValueError(f"acceleration {NEEDS_FIRMWARE_8}")
            self._claim(key, (step_pin, direction_pin), ('step_pin', 'direction_pin'))

            def move_steps(steps: int, direction: bool, delay: int) -> None:
                self._stepper_move(
                    step_pin, direction_pin, steps, direction=direction, step_delay_us=delay)

            def max_steps(delay: int) -> int:
                return max(1, min(MAX_STEPPER_STEPS, MAX_STEPPER_COMMAND_US // (delay + 100)))

            self._motors[key] = Stepper(
                move_steps, max_steps, MIN_STEPPER_DELAY_US, MAX_STEPPER_DELAY_US,
                DEFAULT_STEP_DELAY_US, f"STEP=pin {step_pin} DIR=pin {direction_pin}",
            )
        motor = self._motors[key]
        assert isinstance(motor, Stepper)
        if max_speed is not None:
            motor.max_speed = max_speed
        if step_delay_us is not None:
            motor.step_delay_us = step_delay_us
        if acceleration is not None:
            motor.acceleration = acceleration
        return motor

    def _stop_steppers(self) -> None:
        """Stop the background steppers while exiting. Registered as an exit handler."""
        self._keepalive_stop = True
        for motor in self._motors.values():
            if isinstance(motor, ArduinoStepper):
                try:
                    motor._halt()
                except Exception:
                    logger.warning(f"Failed to stop {motor!r}.")

    def _keep_steppers_alive(self) -> None:
        """
        While any background stepper moves, check on it every half second. As well as
        noticing when moves finish, this tells the firmware the robot is still running:
        it stops its steppers after 2 seconds without a command.
        """
        with self._keepalive_lock:
            if self._keepalive is not None and self._keepalive.is_alive():
                return
            self._keepalive_stop = False
            self._keepalive = threading.Thread(
                target=self._keepalive_loop, name="arduino stepper keepalive", daemon=True)
            self._keepalive.start()

    def _keepalive_loop(self) -> None:
        while not self._keepalive_stop:
            time.sleep(STEPPER_KEEPALIVE_S)
            moving = False
            for motor in list(self._motors.values()):
                if isinstance(motor, ArduinoStepper):
                    try:
                        moving = motor._query()[1] or moving
                    except Exception:
                        logger.debug("Failed to check an Arduino stepper", exc_info=True)
                        return
            if not moving:
                return

    @log_to_debug
    def servo(self, pin: int) -> ArduinoServo:
        """
        Get a normal PWM servo, such as an SG90, with its signal wire on a pin.

        Set its ``position`` from -1 to 1, or to None to let it go limp, as on the servo
        board. Up to 12 servos can be used (on an ESP32, as many as its PWM channels: 6 on
        a C3, shared with DC motors). Asking for the same pin again returns the same
        servo. Servos go limp when your code ends.

        :param pin: The Arduino pin connected to the servo's signal wire, from 2 to 13 or A0
            to A5 (on an ESP32, its GPIO number).
        :raises ValueError: If the pin is invalid or used by a motor, or a DC motor uses
            pin 9 or 10.
        :raises RuntimeError: If the Arduino's firmware is too old for servos.
        """
        key = ('servo', pin)
        if key not in self._motors:
            timer_pins = set(self._servo_timer_pins)
            if any(isinstance(motor, DCMotor) and set(motor_key[1:]) & timer_pins
                   for motor_key, motor in self._motors.items()):
                raise ValueError(SERVO_TIMER_HELP)
            self._claim(key, (pin,), ('pin',))
            if self._firmware_version() < SERVO_FW_VERSION:
                del self._claims[pin]
                raise RuntimeError(
                    f"Servos need Arduino firmware version {SERVO_FW_VERSION} or later; "
                    "update its firmware")
            if not any(isinstance(motor, ArduinoServo) for motor in self._motors.values()):
                at_exit(self._stop_servos)
            self._motors[key] = ArduinoServo(self, pin)
        return self._motors[key]  # type: ignore[return-value]

    @property
    def _is_esp32(self) -> bool:
        return self._board_name.startswith('esp32')

    def _pin_name(self, pin: int) -> str:
        """A pin's name as printed on the board: "A4" on an Uno, "GPIO 8" on an ESP32."""
        if self._is_esp32:
            return f"GPIO {pin}"
        if AnalogPins.A0 <= pin <= AnalogPins.A5:
            return f"A{pin - AnalogPins.A0}"
        return str(pin)

    def _query_i2c(self, command: str) -> str:
        return self._serial.query(I2C_COMMAND + command, endl=ENDLINE)

    @log_to_debug
    def i2c_bus(
        self, *, sda: Optional[int] = None, scl: Optional[int] = None,
    ) -> ArduinoI2CBus:
        """
        Get the Arduino's I2C bus, for I2C devices. Get a device on it with
        ``bus.device(address)``.

        Leave out ``sda`` and ``scl`` to use the board's own I2C pins: A4 (SDA) and A5
        (SCL) on an Uno or Nano, 2 and 3 on a Leonardo, and 20 and 21 on a Mega or Due.
        An ESP32 can use any two of its free pins instead, given as GPIO numbers. Each
        Arduino has one I2C bus, so asking again returns the same bus. Devices share it
        by having different addresses.

        The bus's pins can't be used for anything else while your code runs.

        :param sda: On an ESP32, the GPIO number of the data pin.
        :param scl: On an ESP32, the GPIO number of the clock pin.
        :raises ValueError: If a pin is invalid or used by a motor or servo, or the bus is
            already on other pins.
        :raises RuntimeError: If the Arduino's firmware is too old for I2C.
        :raises I2CError: In the simulator, which has no I2C devices.
        """
        bus = self._i2c
        if bus is not None:
            if sda in (None, bus.sda) and scl in (None, bus.scl):
                return bus
            raise ValueError(
                f"The Arduino's I2C bus is already on {bus._pins}, and an Arduino has one "
                "I2C bus. Connect every I2C device to those pins, each with its own address."
            )
        if IN_SIMULATOR:
            raise I2CError("I2C is only available on the robot, not in the simulator.")
        if self._firmware_version() < I2C_FW_VERSION:
            raise RuntimeError(
                f"I2C needs Arduino firmware version {I2C_FW_VERSION} or later; "
                "update its firmware")
        try:
            default_sda, default_scl = (int(pin) for pin in self._query_i2c('p').split(','))
        except ValueError:
            raise RuntimeError("The Arduino's firmware doesn't support I2C") from None
        if not self._is_esp32 and (
            sda not in (None, default_sda) or scl not in (None, default_scl)
        ):
            raise ValueError(
                f"This Arduino's I2C pins are {self._pin_name(default_sda)} (SDA) and "
                f"{self._pin_name(default_scl)} (SCL). Connect the device to them, and "
                "leave out sda and scl."
            )
        sda = default_sda if sda is None else sda
        scl = default_scl if scl is None else scl

        key = ('i2c', sda, scl)
        # A Mega's and a Due's I2C pins, 20 and 21, aren't numbered by the library.
        claimed = [
            (pin, name) for pin, name in ((sda, 'sda'), (scl, 'scl'))
            if self._is_esp32 or not isinstance(pin, int) or pin < len(self._pins)
        ]
        self._claim(key, tuple(pin for pin, _ in claimed), tuple(name for _, name in claimed))
        bus = ArduinoI2CBus(self._query_i2c, sda, scl, self._pin_name)
        try:
            bus._start()
        except RuntimeError as error:
            for pin, _ in claimed:
                del self._claims[pin]
            raise ValueError(str(error)) from None
        for pin, name in claimed:
            self._pins[pin]._disabled = (
                f"Pin {self._pin_name(pin)} is the I2C bus's {name.upper()} pin")
        self._i2c = bus
        return bus

    @log_to_debug
    def servo_driver(
        self,
        *,
        address: int = DEFAULT_SERVO_DRIVER_ADDRESS,
        sda: Optional[int] = None,
        scl: Optional[int] = None,
    ) -> ServoDriver:
        """
        Get a PCA9685 servo driver connected to the Arduino's I2C pins.

        Move its servos with ``driver.servos[port].position``, as on the brain board. It
        uses the Arduino's I2C bus (see ``i2c_bus``), so other I2C devices can share the
        pins. Asking for the same address again returns the same driver.

        :param address: The driver's I2C address.
        :param sda: On an ESP32, the GPIO number connected to the driver's SDA pin.
        :param scl: On an ESP32, the GPIO number connected to the driver's SCL pin.
        :raises ValueError: If the address or a pin is invalid, or the address is
            already used by another device.
        :raises RuntimeError: If the Arduino's firmware is too old for I2C.
        """
        bus = self.i2c_bus(sda=sda, scl=scl)
        if address not in self._servo_drivers:
            device = bus._reserve(address, SERVO_DRIVER_USER)
            self._servo_drivers[address] = ServoDriver(device)
        return self._servo_drivers[address]

    def _uses_servos(self) -> bool:
        return any(isinstance(motor, ArduinoServo) for motor in self._motors.values())

    def _stop_servos(self) -> None:
        """Let the servos go limp while exiting. Registered as an exit handler."""
        for motor in self._motors.values():
            if isinstance(motor, ArduinoServo):
                try:
                    motor.disable()
                except Exception:
                    logger.warning(f"Failed to stop {motor!r}.")

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__}: {self._serial}>"


class ArduinoStepper(Stepper):
    """
    A stepper motor that the Arduino steps itself, in the background (firmware version
    8 and later), with the same controls as a stepper on the brain board.

    Several motors can move at once, moves can carry on while the code does other
    things (``wait=False``), a motor can keep turning at a ``speed``, and moves can
    speed up and slow down with an ``acceleration``. The Arduino keeps count of the
    position.

    :param arduino: The Arduino the driver is connected to.
    :param step_pin: Arduino pin connected to the driver's STEP input.
    :param direction_pin: Arduino pin connected to the driver's DIR input.
    """
    __slots__ = ('_arduino', '_step_pin', '_direction_pin', '_step_id', '_accel', '_last')

    def __init__(self, arduino: Arduino, step_pin: int, direction_pin: int) -> None:
        super().__init__(
            self._no_move_steps, lambda _delay: 1, MIN_BACKGROUND_DELAY_US,
            MAX_BACKGROUND_DELAY_US, DEFAULT_STEP_DELAY_US,
            f"STEP=pin {step_pin} DIR=pin {direction_pin}",
        )
        self._arduino = arduino
        self._step_pin = step_pin
        self._direction_pin = direction_pin
        self._step_id = arduino.map_pin_number(step_pin)
        self._accel: Optional[float] = None
        self._last = (0, False, 0)
        self._configure()

    @staticmethod
    def _no_move_steps(steps: int, direction: bool, delay: int) -> None:
        raise AssertionError("ArduinoStepper moves on the Arduino")  # pragma: no cover

    def _send(self, action: str, arguments: str = '') -> str:
        response = self._arduino._serial.query(
            f"{BACKGROUND_STEPPER_COMMAND}{action}{self._step_id}{arguments}", endl=ENDLINE)
        if response.startswith('NACK'):
            message = response.removeprefix('NACK:')
            if message == 'Too many steppers':
                message = (f"an Arduino can drive up to {MAX_BACKGROUND_STEPPERS} stepper "
                           "motors at once")
            raise RuntimeError(
                f"The Arduino couldn't control the stepper on pin {self._step_pin}: {message}")
        return response

    def _configure(self) -> None:
        accel = 0 if self._accel is None else max(1, round(self._accel))
        self._send('c', f"{self._arduino.map_pin_number(self._direction_pin)}{accel:07d}")

    def _query(self) -> tuple[int, bool, int]:
        """Ask the Arduino for the position, whether it's moving, and its speed."""
        response = self._send('q')
        try:
            position, moving, speed = response.split(',')
            self._last = (int(position), moving == '1', int(speed))
        except ValueError:
            raise RuntimeError(
                f"Unexpected reply from the Arduino's stepper: {response!r}") from None
        return self._last

    def _halt(self) -> None:
        self._send('k')

    @property
    def acceleration(self) -> Optional[float]:
        """
        How quickly the motor speeds up and slows down, in steps per second per second.

        ``None`` (the default) starts and stops at full speed. Accelerating lets a
        motor reach higher speeds without skipping steps: try 1000 to 5000.
        """
        return self._accel

    @acceleration.setter
    def acceleration(self, value: Optional[float]) -> None:
        self._accel = self._check_acceleration(value)
        self._configure()

    @property
    def speed(self) -> float:
        """
        How fast the motor is turning, in steps per second; negative is backwards.

        Setting it starts the motor turning at that speed, and the code carries on.
        It keeps turning until the speed is changed, set to 0, or a move is given.
        Speeds between -1 and 1 stop the motor. With an ``acceleration``, the motor
        speeds up or slows down to the new speed.
        """
        return float(self._query()[2])

    @speed.setter
    @log_to_debug(setter=True)
    def speed(self, value: float) -> None:
        value = self._check_turning_speed(value)
        speed = round(value)
        self._send('s', f"{'-' if speed < 0 else '+'}{abs(speed):05d}")
        if speed:
            self._arduino._keep_steppers_alive()

    @property
    def is_moving(self) -> bool:
        """Whether the motor is moving, or slowing down to stop."""
        return self._query()[1]

    @property
    @log_to_debug
    def position(self) -> int:
        """
        The number of steps moved since the motor was created or the position was set.

        Positive steps are counted up and negative steps down.
        """
        return self._query()[0]

    @position.setter
    @log_to_debug(setter=True)
    def position(self, value: int) -> None:
        """
        Set the current position, for example to 0 when the motor reaches a limit switch.

        :param value: The position, in steps.
        :raises RuntimeError: If the motor is moving.
        """
        if not isinstance(value, int) or isinstance(value, bool):
            raise ValueError("position must be an integer")
        self._check_position(value)
        try:
            self._send('p', f"{'-' if value < 0 else '+'}{abs(value):09d}")
        except RuntimeError as error:
            if 'Moving' in str(error):
                raise RuntimeError(
                    "the position can't be set while the motor is moving") from None
            raise

    @staticmethod
    def _check_position(position: int) -> None:
        if abs(position) > 999_999_999:
            raise ValueError("positions must be from -999999999 to 999999999 steps")

    def wait(self) -> None:
        """
        Wait until the motor has finished moving.

        A motor turning at a ``speed`` never finishes, so this waits until the speed
        is set to 0 from another thread.
        """
        while self._query()[1]:
            time.sleep(STEPPER_POLL_S)

    @log_to_debug
    def stop(self) -> None:
        """
        Stop the motor, slowing down first with an ``acceleration``, and wait until it
        has stopped.
        """
        if self._accel is None:
            self._halt()
        else:
            self._send('s', '+00000')
            self.wait()

    def _start_move(self, target: int, speed: Optional[float], step_delay_us: Optional[int],
                    wait: bool) -> None:
        self._check_position(target)
        delay = self._move_delay(speed, step_delay_us)
        top = max(1, round(1_000_000 / delay))
        self._send('m', f"{'-' if target < 0 else '+'}{abs(target):09d}{top:05d}")
        self._arduino._keep_steppers_alive()
        if wait:
            self.wait()

    @log_to_debug
    def move(
        self,
        steps: int,
        *,
        speed: Optional[float] = None,
        wait: bool = True,
        step_delay_us: Optional[int] = None,
    ) -> None:
        """
        Move the motor by a number of steps, from where it is now.

        Positive steps drive the direction pin high, and negative steps drive it low.
        This replaces any move in progress, or a ``speed``.

        :param steps: The number of steps to move. Negative steps move the other way.
        :param speed: The top speed for this move, in steps per second. Defaults to
            ``max_speed``.
        :param wait: Wait until the move has finished. With ``wait=False`` the code
            carries on while the motor moves: use ``wait()`` or ``is_moving`` to know
            when it has finished.
        :param step_delay_us: The time between steps for this move, in microseconds,
            instead of ``speed``.
        :raises ValueError: If the steps or speed are invalid.
        """
        self._check_steps(steps)
        self._move_delay(speed, step_delay_us)  # Check before asking where it is
        self._start_move(self._query()[0] + steps, speed, step_delay_us, wait)

    @log_to_debug
    def move_to(
        self,
        position: int,
        *,
        speed: Optional[float] = None,
        wait: bool = True,
        step_delay_us: Optional[int] = None,
    ) -> None:
        """
        Move the motor to a position, in steps.

        This replaces any move in progress, or a ``speed``.

        :param position: The position to move to.
        :param speed: The top speed for this move, in steps per second. Defaults to
            ``max_speed``.
        :param wait: Wait until the move has finished.
        :param step_delay_us: The time between steps for this move, in microseconds,
            instead of ``speed``.
        """
        self._check_steps(position, "position")
        self._start_move(position, speed, step_delay_us, wait)

    def __repr__(self) -> str:
        return (f"<{self.__class__.__qualname__} {self._description} "
                f"position={self._last[0]}>")


class ArduinoServo:
    """
    A normal PWM servo on an Arduino pin, with the same controls as a servo on the servo
    board: ``robot.arduino.servo(9).position = 0.5``.

    :param arduino: The Arduino the servo is connected to.
    :param pin: The Arduino pin connected to the servo's signal wire.
    """
    __slots__ = ('_arduino', '_pin', '_duty_min', '_duty_max', '_position')

    def __init__(self, arduino: Arduino, pin: int) -> None:
        self._arduino = arduino
        self._pin = pin
        self._duty_min, self._duty_max = 1000, 2000
        self._position: Optional[float] = None

    def _send(self, pulse_us: int) -> None:
        command = (f"{SERVO_COMMAND}{self._arduino.map_pin_number(self._pin)}"
                   f"{pulse_us:04d}")
        response = self._arduino._serial.query(command, endl=ENDLINE)
        if response != "OK":
            raise RuntimeError(f"The Arduino couldn't move the servo on pin {self._pin}: "
                               f"{response.removeprefix('NACK:')}")

    @log_to_debug
    def set_duty_limits(self, lower: int, upper: int) -> None:
        """
        Set the pulse lengths of positions -1 and 1. Used from the next move.

        :param lower: The pulse at position -1, in µs.
        :param upper: The pulse at position 1, in µs.
        :raises TypeError: If the limits are not ints.
        :raises ValueError: If the limits are not in the range 500 to 2500.
        """
        message = (f"Arduino servo pulse limits are ints in µs, in the range {SERVO_MIN_US} "
                   f"to {SERVO_MAX_US}")
        if (not isinstance(lower, int) or not isinstance(upper, int)
                or isinstance(lower, bool) or isinstance(upper, bool)):
            raise TypeError(message)
        if not (SERVO_MIN_US <= lower <= SERVO_MAX_US
                and SERVO_MIN_US <= upper <= SERVO_MAX_US):
            raise ValueError(message)
        self._duty_min, self._duty_max = lower, upper

    @log_to_debug
    def get_duty_limits(self) -> tuple[int, int]:
        """The pulse lengths of positions -1 and 1, in µs."""
        return self._duty_min, self._duty_max

    @property
    @log_to_debug
    def position(self) -> Optional[float]:
        """
        The last position set, from -1.0 to 1.0, or None if the servo is limp.

        Set this to move the servo, or to None to stop sending pulses. The Arduino can't
        sense where a servo really is, so this is where it was told to go.
        """
        return self._position

    @position.setter
    @log_to_debug(setter=True)
    def position(self, value: Optional[float]) -> None:
        if value is None:
            self.disable()
            return
        value = float_bounds_check(
            value, -1.0, 1.0, 'Servo position is a float between -1.0 and 1.0')
        self._send(map_to_int(value, -1.0, 1.0, self._duty_min, self._duty_max))
        self._position = value

    @log_to_debug
    def disable(self) -> None:
        """Stop sending pulses, so the servo goes limp or a continuous one stops."""
        self._send(0)
        self._position = None

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} pin={self._pin}>"


class Pin:
    """
    A pin on the Arduino.

    :param serial: The serial wrapper to use to communicate with the board.
    :param index: The index of the pin.
    :param supports_analog: Whether the pin supports analog reads.
    :param disabled: Whether the pin can be controlled.
    """
    __slots__ = (
        '_serial', '_index', '_supports_analog', '_disabled', '_mode', '_analog_reference',
    )

    def __init__(
        self,
        serial: SerialWrapper,
        index: int,
        supports_analog: bool,
        disabled: bool | str = False
    ):
        self._serial = serial
        self._index = index
        self._analog_reference = DEFAULT_ANALOG_REFERENCE_V
        self._supports_analog = supports_analog
        # True, or why the pin can't be controlled
        self._disabled: bool | str = disabled
        self._mode = GPIOPinMode.INPUT

    @property
    @log_to_debug
    def mode(self) -> GPIOPinMode:
        """
        Get the mode of the pin.

        This returns the cached value since the board does not report this.

        :raises IOError: If this pin cannot be controlled.
        :return: The mode of the pin.
        """
        self._check_if_disabled()
        return self._mode

    @mode.setter
    @log_to_debug(setter=True)
    def mode(self, value: GPIOPinMode) -> None:
        """
        Set the mode of the pin.

        To do analog or digital reads set the mode to INPUT or INPUT_PULLUP.
        To do digital writes set the mode to OUTPUT.

        :param value: The mode to set the pin to.
        :raises IOError: If the pin mode is not a GPIOPinMode.
        :raises IOError: If this pin cannot be controlled.
        """
        self._check_if_disabled()
        if not isinstance(value, GPIOPinMode):
            raise IOError('Pin mode only supports being set to a GPIOPinMode')

        mode_char = MODE_CHAR_MAP.get(value)
        if mode_char is None:
            raise IOError(f'Pin mode {value} is not supported')
        self._serial.write(self._build_command(mode_char), endl=ENDLINE)
        self._mode = value

    @log_to_debug
    def digital_read(self) -> bool:
        """
        Perform a digital read on the pin.

        :raises IOError: If the pin's current mode does not support digital read
        :raises IOError: If this pin cannot be controlled.
        :return: The digital value of the pin.
        """
        self._check_if_disabled()
        if self.mode not in DIGITAL_READ_MODES:
            raise IOError(f'Digital read is not supported in {self.mode}')
        response = self._serial.query(self._build_command('r'), endl=ENDLINE)
        return response == 'h'

    @log_to_debug
    def digital_write(self, value: bool) -> None:
        """
        Write a digital value to the pin.

        :param value: The value to write to the pin.
        :raises IOError: If the pin's current mode does not support digital write.
        :raises IOError: If this pin cannot be controlled.
        """
        self._check_if_disabled()
        if self.mode not in DIGITAL_WRITE_MODES:
            raise IOError(f'Digital write is not supported in {self.mode}')
        if value:
            self._serial.write(self._build_command('h'), endl=ENDLINE)
        else:
            self._serial.write(self._build_command('l'), endl=ENDLINE)

    @log_to_debug
    def analog_read(self) -> float:
        """
        Get the analog voltage on the pin.

        This is returned in volts. Only pins A0-A5 support analog reads.
        Readings range from 0 to 5V, or 0 to 3.3V on 3.3V boards such as the Due.

        :raises IOError: If the pin or its current mode does not support analog read.
        :raises IOError: If this pin cannot be controlled.
        :return: The analog voltage on the pin, from 0 to the board's reference voltage.
        """
        ADC_MAX = 1023  # 10 bit ADC
        ADC_MIN = 0

        self._check_if_disabled()
        if self.mode not in ANALOG_READ_MODES:
            raise IOError(f'Analog read is not supported in {self.mode}')
        if not self._supports_analog:
            raise IOError('Pin does not support analog read')
        response = self._serial.query(self._build_command('a'), endl=ENDLINE)
        # map the response from the ADC range to the voltage range
        return map_to_float(int(response), ADC_MIN, ADC_MAX, 0.0, self._analog_reference)

    def _check_if_disabled(self) -> None:
        """
        Check if the pin is disabled.

        :raises IOError: If the pin is disabled.
        """
        if self._disabled:
            raise IOError(
                self._disabled if isinstance(self._disabled, str)
                else 'This pin cannot be controlled.')

    def _map_pin_number(self) -> str:
        """
        Map the pin number to the the serial format.
        Pin numbers are sent as printable ASCII characters, with 0 being 'a'.

        :return: The pin number in the serial format.
        """
        return chr(self._index + ord('a'))

    def _build_command(self, cmd_char: str) -> str:
        """
        Generate the command to send to the board.

        :param cmd_char: The command character to send.
        :return: The command string.
        """
        return f'{cmd_char}{self._map_pin_number()}'

    def __repr__(self) -> str:
        return (
            f"<{self.__class__.__qualname__} "
            f"index={self._index} analog={self._supports_analog} "
            f"disabled={self._disabled} {self._serial}>"
        )


if __name__ == '__main__':  # pragma: no cover
    arduinos = Arduino._get_supported_boards()
    for serial_num, board in arduinos.items():
        print(serial_num)

        board.pins[4].mode = GPIOPinMode.INPUT
        board.pins[4].mode = GPIOPinMode.INPUT_PULLUP

        # Digital write
        board.pins[13].mode = GPIOPinMode.OUTPUT
        board.pins[13].digital_write(True)
        digital_write_value = board.pins[13].digital_read()
        print(f'Set pin 13 to output and set to {digital_write_value}')

        # Digital read
        board.pins[4].mode = GPIOPinMode.INPUT
        digital_read_value = board.pins[4].digital_read()
        print(f'Input 4 = {digital_read_value}')

        board.pins[5].mode = GPIOPinMode.INPUT_PULLUP
        digital_read_value = board.pins[5].digital_read()
        print(f'Input 5 = {digital_read_value}')

        # Analog read
        board.pins[AnalogPins.A0].mode = GPIOPinMode.INPUT
        analog_read_value = board.pins[AnalogPins.A0].analog_read()
        print(f'Analog input A0 = {analog_read_value}')
