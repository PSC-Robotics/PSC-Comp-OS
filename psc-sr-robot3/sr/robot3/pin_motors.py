"""
DC motors and stepper motors driven directly from the Raspberry Pi's or an Arduino's pins.

A DC motor uses a driver with two inputs, such as a DRV8871 (IN1 and IN2).
A stepper motor uses a driver with step and direction inputs, such as an A4988.
The boards create these objects: see ``Brain.dc_motor`` and ``Arduino.dc_motor``.
"""
from __future__ import annotations

import json
import logging
import math
import threading
from typing import Callable, Optional, Union

from .logging import log_to_debug
from .motor_board import MotorPower

logger = logging.getLogger(__name__)

# The Raspberry Pi pins DC motors are driving are published here (retained), so
# psc-statusd can stop the motors if the code is killed before it can stop them itself.
MOTOR_PINS_TOPIC = 'psc/motors'
_announcer: Optional[Callable[[str], None]] = None
_driven_pins: list[int] = []
_driven_lock = threading.Lock()

NEEDS_FIRMWARE_8 = (
    "needs version 8 or later of the PSC Arduino firmware, which moves several stepper "
    "motors at once; upload the latest firmware to the Arduino")


def set_announcer(announcer: Optional[Callable[[str], None]]) -> None:
    """Set the function that publishes the Pi pins DC motors drive, and announce none."""
    global _announcer
    with _driven_lock:
        _announcer = announcer
        _driven_pins.clear()
    _announce()


def register_driven_pins(pins: tuple[int, ...]) -> None:
    """
    Record Raspberry Pi pins that robot code drives (DC motors' pins and outputs), so the
    status service makes them inputs again when the code stops, even if it's killed.
    """
    with _driven_lock:
        _driven_pins.extend(pin for pin in pins if pin not in _driven_pins)
    _announce()


def _announce() -> None:
    with _driven_lock:
        announcer = _announcer
        message = json.dumps({"pi": sorted(_driven_pins)})
    if announcer is not None:
        try:
            announcer(message)
        except Exception:
            logger.debug("Failed to announce the pins driving DC motors", exc_info=True)


class DCMotor:
    """
    A DC motor connected through a two-input driver, such as a DRV8871.

    Power is set like the motor board's motors: from -1 (full speed reverse) to 1
    (full speed forwards), with ``BRAKE`` (0) to stop quickly and ``COAST`` to let the
    motor spin freely.

    :param set_inputs: Sets the driver's IN1 and IN2 to duty cycles from 0 to 1.
    :param description: Describes the motor's pins, for messages.
    """
    __slots__ = ('_set_inputs', '_description', '_power')

    def __init__(self, set_inputs: Callable[[float, float], None], description: str) -> None:
        self._set_inputs = set_inputs
        self._description = description
        self._power: float = MotorPower.COAST
        self._set_inputs(0.0, 0.0)

    @property
    @log_to_debug
    def power(self) -> float:
        """
        The power the motor was last set to.

        :return: The power, from -1 to 1, or ``COAST``.
        """
        return self._power

    @power.setter
    @log_to_debug(setter=True)
    def power(self, value: Union[float, MotorPower]) -> None:
        """
        Set the motor's power.

        :param value: From -1 (full reverse) to 1 (full forwards), ``BRAKE`` or ``COAST``.
        :raises ValueError: If the power is not a number from -1 to 1 or ``COAST``.
        """
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("power must be a number from -1 to 1, BRAKE or COAST")
        if value == MotorPower.COAST:
            self._set_inputs(0.0, 0.0)  # Both inputs low: the outputs are off
            self._power = MotorPower.COAST
            return
        if math.isnan(value) or not -1 <= value <= 1:
            raise ValueError("power must be a number from -1 to 1, BRAKE or COAST")
        # Slow decay: the off part of each PWM cycle brakes rather than coasts, so the
        # speed follows the power closely. Both inputs high (power 0) is brake.
        if value >= 0:
            self._set_inputs(1.0, 1.0 - value)
        else:
            self._set_inputs(1.0 + value, 1.0)
        self._power = float(value)

    def __repr__(self) -> str:
        power = "COAST" if self._power == MotorPower.COAST else self._power
        return f"<{self.__class__.__qualname__} {self._description} power={power}>"


class Stepper:
    """
    A stepper motor connected through a step/direction driver, such as an A4988.

    The motor counts the steps it has moved in ``position``. Speeds are in steps per
    second. This is a stepper on an Arduino with firmware before version 8: moves wait
    until the motor has finished moving, one motor at a time, without acceleration.
    See :class:`BrainStepper`, and ``ArduinoStepper`` for firmware version 8.

    :param move_steps: Moves the motor (steps, direction, step delay in microseconds).
    :param max_steps: The most steps ``move_steps`` can move at once, for a step delay.
    :param min_step_delay_us: The shortest supported step delay, in microseconds.
    :param max_step_delay_us: The longest supported step delay, in microseconds.
    :param step_delay_us: The time between steps used when a move doesn't give one.
    :param description: Describes the motor's pins, for messages.
    """
    __slots__ = (
        '_move_steps', '_max_steps', '_min_delay', '_max_delay',
        '_step_delay_us', '_position', '_description',
    )

    def __init__(
        self,
        move_steps: Callable[[int, bool, int], None],
        max_steps: Callable[[int], int],
        min_step_delay_us: int,
        max_step_delay_us: int,
        step_delay_us: int,
        description: str,
    ) -> None:
        self._move_steps = move_steps
        self._max_steps = max_steps
        self._min_delay = min_step_delay_us
        self._max_delay = max_step_delay_us
        self._description = description
        self._position = 0
        self._step_delay_us = self._check_delay(step_delay_us)

    def _check_delay(self, step_delay_us: int) -> int:
        if (
            not isinstance(step_delay_us, int)
            or isinstance(step_delay_us, bool)
            or not self._min_delay <= step_delay_us <= self._max_delay
        ):
            raise ValueError(
                f"step_delay_us must be an integer from {self._min_delay} to {self._max_delay}"
            )
        return step_delay_us

    def _speed_range(self) -> tuple[float, float]:
        return 1_000_000 / self._max_delay, 1_000_000 / self._min_delay

    def _check_speed(self, speed: float, name: str) -> int:
        """Check a speed in steps per second, and return its step delay in microseconds."""
        low, high = self._speed_range()
        if (
            not isinstance(speed, (int, float))
            or isinstance(speed, bool)
            or not math.isfinite(speed)
            or not low <= speed <= high
        ):
            raise ValueError(f"{name} must be from {low:g} to {high:g} steps per second")
        return min(self._max_delay, max(self._min_delay, round(1_000_000 / speed)))

    @staticmethod
    def _check_acceleration(value: Optional[float]) -> Optional[float]:
        if value is not None and (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or not math.isfinite(value)
            or not 1 <= value <= 1_000_000
        ):
            raise ValueError(
                "acceleration must be None, or from 1 to 1000000 steps per second per second")
        return None if value is None else float(value)

    def _check_turning_speed(self, value: float) -> float:
        """Check a speed to turn at, which may be negative; -1 to 1 is stopped."""
        if (
            not isinstance(value, (int, float))
            or isinstance(value, bool)
            or not math.isfinite(value)
        ):
            raise ValueError("speed must be a number of steps per second")
        _low, high = self._speed_range()
        if abs(value) > high:
            raise ValueError(f"speed must be from {-high:g} to {high:g} steps per second")
        return 0.0 if abs(value) < 1 else float(value)

    def _move_delay(self, speed: Optional[float], step_delay_us: Optional[int]) -> int:
        if speed is not None and step_delay_us is not None:
            raise ValueError("give speed or step_delay_us, not both")
        if speed is not None:
            return self._check_speed(speed, "speed")
        if step_delay_us is not None:
            return self._check_delay(step_delay_us)
        return self._step_delay_us

    @staticmethod
    def _check_steps(steps: int, name: str = "steps") -> int:
        if not isinstance(steps, int) or isinstance(steps, bool):
            raise ValueError(f"{name} must be an integer")
        return steps

    @property
    def max_speed(self) -> float:
        """
        The speed moves use when they don't give one, in steps per second.

        Slower is more reliable and gives more torque. Defaults to 1000.
        """
        return 1_000_000 / self._step_delay_us

    @max_speed.setter
    def max_speed(self, value: float) -> None:
        self._step_delay_us = self._check_speed(value, "max_speed")

    @property
    def step_delay_us(self) -> int:
        """
        The time between steps, in microseconds, when a move doesn't give one.

        The same setting as ``max_speed``, as a time: 1000 microseconds is 1000 steps
        per second. A longer delay is slower but gives more torque.
        """
        return self._step_delay_us

    @step_delay_us.setter
    def step_delay_us(self, value: int) -> None:
        self._step_delay_us = self._check_delay(value)

    @property
    def acceleration(self) -> Optional[float]:
        """
        How quickly the motor speeds up and slows down, in steps per second per second.

        ``None`` starts and stops at full speed. Arduino firmware before version 8
        can't accelerate.
        """
        return None

    @acceleration.setter
    def acceleration(self, value: Optional[float]) -> None:
        if value is not None:
            raise ValueError(f"acceleration {NEEDS_FIRMWARE_8}")

    @property
    def speed(self) -> float:
        """
        How fast the motor is turning, in steps per second; negative is backwards.

        Setting it keeps the motor turning at that speed until it's changed. Arduino
        firmware before version 8 can't do this.
        """
        return 0.0

    @speed.setter
    def speed(self, value: float) -> None:
        raise ValueError(f"setting speed {NEEDS_FIRMWARE_8}")

    @property
    def is_moving(self) -> bool:
        """Whether the motor is moving."""
        return False

    def wait(self) -> None:
        """Wait until the motor has finished moving."""

    def stop(self) -> None:
        """Stop the motor, and wait until it has stopped."""

    @property
    @log_to_debug
    def position(self) -> int:
        """
        The number of steps moved since the motor was created or the position was set.

        Positive steps are counted up and negative steps down.
        """
        return self._position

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
        if self.is_moving:
            raise RuntimeError("the position can't be set while the motor is moving")
        self._position = value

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
        Move the motor by a number of steps.

        Positive steps drive the direction pin high, and negative steps drive it low.

        :param steps: The number of steps to move. Negative steps move the other way.
        :param speed: The speed for this move, in steps per second. Defaults to
            ``max_speed``.
        :param wait: Wait until the move has finished. Arduino firmware before version
            8 can't move without waiting.
        :param step_delay_us: The time between steps for this move, in microseconds,
            instead of ``speed``.
        :raises ValueError: If the steps or speed are invalid.
        """
        self._check_steps(steps)
        delay = self._move_delay(speed, step_delay_us)
        if not wait:
            raise ValueError(f"wait=False {NEEDS_FIRMWARE_8}")
        direction = steps > 0
        remaining = abs(steps)
        chunk = self._max_steps(delay)
        while remaining:
            count = min(remaining, chunk)
            self._move_steps(count, direction, delay)
            self._position += count if direction else -count
            remaining -= count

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

        :param position: The position to move to.
        :param speed: The speed for this move, in steps per second. Defaults to
            ``max_speed``.
        :param wait: Wait until the move has finished.
        :param step_delay_us: The time between steps for this move, in microseconds,
            instead of ``speed``.
        """
        self._check_steps(position, "position")
        self.move(position - self._position, speed=speed, wait=wait,
                  step_delay_us=step_delay_us)

    def __repr__(self) -> str:
        return f"<{self.__class__.__qualname__} {self._description} position={self._position}>"


class BrainStepper(Stepper):
    """
    A stepper motor driven from the brain board's GPIO pins.

    Each motor is stepped by its own background thread, so several can move at once,
    and code can carry on while they move (``move(..., wait=False)``) or turn
    continuously (``speed``). With an ``acceleration``, moves speed up and slow down
    smoothly instead of starting and stopping at full speed.

    A new move, or a new speed, replaces whatever the motor was doing.

    :param set_direction: Sets the direction pin (True for high).
    :param pulse: Pulses the step pin once, returning the ``clock_ns`` time it went high.
    :param wait_until: Waits until a time from ``clock_ns``.
    :param clock_ns: A monotonic clock in nanoseconds.
    :param min_step_delay_us: The shortest supported step delay, in microseconds.
    :param max_step_delay_us: The longest supported step delay, in microseconds.
    :param step_delay_us: The time between steps used when a move doesn't give one.
    :param direction_setup_us: Time between setting the direction pin and a step.
    :param description: Describes the motor's pins, for messages.
    """
    __slots__ = (
        '_set_direction', '_pulse', '_wait_until', '_clock_ns', '_setup_ns', '_lock',
        '_changed', '_mode', '_target', '_run_delay', '_target_speed', '_accel', '_v',
        '_direction', '_thread', '_error', '_closed',
    )

    def __init__(
        self,
        set_direction: Callable[[bool], None],
        pulse: Callable[[], int],
        wait_until: Callable[[int], None],
        clock_ns: Callable[[], int],
        min_step_delay_us: int,
        max_step_delay_us: int,
        step_delay_us: int,
        direction_setup_us: int,
        description: str,
    ) -> None:
        super().__init__(
            self._no_move_steps, lambda _delay: 1, min_step_delay_us, max_step_delay_us,
            step_delay_us, description,
        )
        self._set_direction = set_direction
        self._pulse = pulse
        self._wait_until = wait_until
        self._clock_ns = clock_ns
        self._setup_ns = direction_setup_us * 1000
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._mode: Optional[str] = None  # None (stopped), 'move' or 'speed'
        self._target = 0  # The position a move is going to
        self._run_delay = step_delay_us  # The top speed of the move, as a step delay
        self._target_speed = 0.0  # The speed asked for, in 'speed' mode
        self._accel: Optional[float] = None
        self._v = 0.0  # The current speed, in steps per second; negative is backwards
        self._direction: Optional[bool] = None
        self._thread: Optional[threading.Thread] = None
        self._error: Optional[BaseException] = None
        self._closed = False

    @staticmethod
    def _no_move_steps(steps: int, direction: bool, delay: int) -> None:
        raise AssertionError("BrainStepper moves in its own thread")  # pragma: no cover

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
        checked = self._check_acceleration(value)
        with self._lock:
            self._accel = checked

    @property
    def speed(self) -> float:
        """
        How fast the motor is turning, in steps per second; negative is backwards.

        Setting it starts the motor turning at that speed, and the code carries on.
        It keeps turning until the speed is changed, set to 0, or a move is given.
        Speeds between -1 and 1 stop the motor. With an ``acceleration``, the motor
        speeds up or slows down to the new speed.
        """
        return self._v

    @speed.setter
    @log_to_debug(setter=True)
    def speed(self, value: float) -> None:
        value = self._check_turning_speed(value)
        with self._lock:
            self._raise_error()
            if value == 0 and self._mode is None:
                return
            self._mode = 'speed'
            self._target_speed = float(value)
            self._start()

    @property
    def is_moving(self) -> bool:
        """Whether the motor is moving, or slowing down to stop."""
        return self._mode is not None

    def wait(self) -> None:
        """
        Wait until the motor has finished moving.

        A motor turning at a ``speed`` never finishes, so this waits until the speed
        is set to 0 from another thread.
        """
        with self._lock:
            while self._mode is not None and not self._closed:
                self._changed.wait(0.1)
            self._raise_error()

    @log_to_debug
    def stop(self) -> None:
        """
        Stop the motor, slowing down first with an ``acceleration``, and wait until it
        has stopped.
        """
        with self._lock:
            if self._mode is None:
                return
            if self._accel is None:
                self._mode = None
                self._changed.notify_all()
            else:
                self._mode = 'speed'
                self._target_speed = 0.0
                self._changed.notify_all()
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
        delay = self._move_delay(speed, step_delay_us)
        with self._lock:
            self._raise_error()
            self._go_to(self._position + steps, delay)
        if wait:
            self.wait()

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
        delay = self._move_delay(speed, step_delay_us)
        with self._lock:
            self._raise_error()
            self._go_to(position, delay)
        if wait:
            self.wait()

    # Everything below runs with self._lock held, except _run's stepping.

    def _go_to(self, target: int, delay: int) -> None:
        if target == self._position and self._mode is None:
            return
        self._mode = 'move'
        self._target = target
        self._run_delay = delay
        self._start()

    def _raise_error(self) -> None:
        if self._closed:
            raise RuntimeError("the stepper motor was stopped because the code is ending")
        if self._error is not None:
            error, self._error = self._error, None
            raise RuntimeError(f"stepper motor {self._description} failed: {error}") from error

    def _start(self) -> None:
        if self._thread is None:
            self._thread = threading.Thread(
                target=self._run, name=f"stepper {self._description}", daemon=True)
            self._thread.start()
        self._changed.notify_all()

    def _close(self) -> None:
        """Stop the motor straight away and end its thread. Used when the code ends."""
        with self._lock:
            self._closed = True
            self._mode = None
            self._changed.notify_all()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(1)

    def _ramp(self, v: float, want: float) -> float:
        """The speed for the next step, changing from v toward want by one step's worth."""
        accel = self._accel
        assert accel is not None
        if v == 0 or (want != 0 and (v > 0) == (want > 0) and abs(want) > abs(v)):
            # Starting, or speeding up: v^2 = u^2 + 2as, with s one step
            sign = want if v == 0 else v
            return math.copysign(min(math.sqrt(v * v + 2 * accel), abs(want)), sign)
        # Slowing down, to |want| in the same direction, or to a stop
        floor = abs(want) if want != 0 and (v > 0) == (want > 0) else 0.0
        squared = v * v - 2 * accel
        # Speeds below sqrt(accel) count as stopped: rounding can leave a tiny speed
        # that would wait seconds for its next step.
        new = max(math.sqrt(squared) if squared > accel else 0.0, floor)
        return math.copysign(new, v) if new > 0 else 0.0

    def _plan(self) -> Optional[float]:
        """The speed of the next step, or None when the motor should stop."""
        v, accel = self._v, self._accel
        if self._mode == 'speed':
            want = self._target_speed
            if accel is None:
                return want or None
            new = self._ramp(v, want)
            if new == 0 and want != 0:
                new = self._ramp(0.0, want)  # Stopped while reversing: set off the other way
            return new or None

        to_go = self._target - self._position
        top = 1_000_000 / self._run_delay
        if accel is None:
            return math.copysign(top, to_go) if to_go else None
        start = min(math.sqrt(2 * accel), top)
        # Arriving, slowed down: within one step's worth of slowing from a stop
        if to_go == 0 and (abs(v) <= start or v * v <= 4 * accel):
            return None
        if to_go == 0 or (v != 0 and (v > 0) != (to_go > 0)):
            want = 0.0  # Going the wrong way, or past the end: slow down first
        elif v * v / (2 * accel) > abs(to_go) - 2:
            # Close enough to the end to start slowing down. The margin of a step makes
            # sure it never arrives too fast and overshoots, despite rounding.
            want = 0.0
        else:
            want = math.copysign(top, to_go)
        new = self._ramp(v, want)
        if new == 0 and to_go:
            new = math.copysign(start, to_go)  # Keep creeping until the end
        return new

    def _run(self) -> None:
        last_planned: Optional[int] = None
        last_actual = 0
        stepped = 0  # The step just taken (+1 or -1), counted with the next plan
        while True:
            with self._lock:
                self._position += stepped
                stepped = 0
                while self._mode is None and not self._closed:
                    self._v = 0.0
                    self._changed.notify_all()
                    self._changed.wait()
                if self._closed:
                    self._v = 0.0
                    self._changed.notify_all()
                    return
                speed = self._plan()
                if speed is None:
                    self._mode = None
                    continue
                self._v = speed
            forward = speed > 0
            period_ns = 1000 * min(
                self._max_delay, max(self._min_delay, round(1_000_000 / abs(speed))))
            try:
                if forward != self._direction:
                    self._set_direction(forward)
                    self._direction = forward
                    earliest = self._clock_ns() + self._setup_ns
                else:
                    earliest = 0
                if last_planned is None:
                    planned = max(earliest, self._clock_ns())
                else:
                    # Schedule from the planned time, not the actual one, so small delays
                    # don't add up. After a long delay, don't rush to catch up: steps much
                    # closer together than asked for can make the motor skip.
                    planned = max(
                        earliest, last_planned + period_ns, last_actual + period_ns * 3 // 4)
                self._wait_until(planned)
                last_actual = self._pulse()
                last_planned = planned
            except Exception as error:
                with self._lock:
                    self._error = error
                    self._mode = None
                    self._direction = None
                continue
            stepped = 1 if forward else -1
