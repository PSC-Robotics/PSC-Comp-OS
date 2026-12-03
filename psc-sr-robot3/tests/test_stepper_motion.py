"""Brain board steppers: background moves, continuous speed and acceleration."""
import time

import pytest

from sr.robot3.arduino import Arduino

from .test_buzzer_pi import make_pi
from .test_pin_motors import make_arduino


@pytest.fixture(autouse=True)
def no_sleep(monkeypatch):
    # The fake clock only moves when it's read, so waits are spun, not slept.
    monkeypatch.setattr("sr.robot3.brain.time.sleep", lambda secs: None)


def rising_times(gpio, pin):
    return [t for t, p, v in gpio.events if p == pin and v == 1]


def wait_for(condition, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not condition():
        assert time.monotonic() < deadline, "timed out"
        time.sleep(0.001)


def test_two_motors_move_at_the_same_time_without_waiting() -> None:
    pi, gpio = make_pi()
    left = pi.stepper(23, 24, max_speed=200)
    right = pi.stepper(25, 26, max_speed=200)

    left.move(100, wait=False)
    right.move(-100, wait=False)
    assert left.is_moving and right.is_moving
    left.wait()
    right.wait()

    assert (left.position, right.position) == (100, -100)
    assert not left.is_moving and not right.is_moving
    # The two motors' steps are interleaved, not one motor's then the other's
    order = [pin for _, pin, value in gpio.events if pin in (23, 25) and value == 1]
    first_right = order.index(25)
    assert first_right < order.count(23)


def test_speed_turns_until_set_to_zero() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24)

    stepper.speed = -500
    assert stepper.is_moving
    wait_for(lambda: stepper.position <= -20)
    stepper.speed = 0
    stepper.wait()

    stopped_at = stepper.position
    assert stopped_at <= -20
    assert stepper.speed == 0
    assert not stepper.is_moving
    gaps = [b - a for a, b in zip(rising_times(gpio, 23), rising_times(gpio, 23)[1:])]
    assert gaps == pytest.approx([2_000_000] * len(gaps), abs=5_000)

    stepper.speed = 0.5  # below 1 step per second is stopped
    assert not stepper.is_moving
    assert stepper.position == stopped_at


def test_acceleration_ramps_up_and_down() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24, max_speed=1000, acceleration=10_000)

    stepper.move(300)

    assert stepper.position == 300
    rising = rising_times(gpio, 23)
    assert len(rising) == 300
    gaps = [b - a for a, b in zip(rising, rising[1:])]
    fastest = min(gaps)
    assert fastest == pytest.approx(1_000_000, abs=10_000)  # reaches max_speed
    assert gaps[0] > 4 * fastest  # starts slowly
    assert gaps[-1] > 4 * fastest  # and slows down before the end
    # Speeds up smoothly: each gap at the start is no longer than the one before
    assert all(b <= a + 2_000 for a, b in zip(gaps[:40], gaps[1:41]))


@pytest.mark.parametrize("acceleration", [100, 1000, 5000, 50_000])
@pytest.mark.parametrize("top", [100, 1000, 5000])
@pytest.mark.parametrize("distance", [1, 2, 3, 10, 137, -55])
def test_accelerated_moves_end_exactly_without_overshooting(acceleration, top, distance) -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24, max_speed=top, acceleration=acceleration)

    stepper.move(distance)

    assert stepper.position == distance
    assert len(rising_times(gpio, 23)) == abs(distance)  # no steps past the end and back


def test_stop_slows_down_with_acceleration() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24, acceleration=20_000)

    stepper.speed = 1000
    wait_for(lambda: stepper.position >= 100)
    stepper.stop()

    assert not stepper.is_moving
    gaps = [b - a for a, b in zip(rising_times(gpio, 23), rising_times(gpio, 23)[1:])]
    assert gaps[-1] > 2 * min(gaps)  # the last steps were slower


def test_speed_reverses_with_acceleration() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24, acceleration=50_000)

    stepper.speed = 1000
    wait_for(lambda: stepper.position >= 50)
    stepper.speed = -1000
    wait_for(lambda: stepper.position <= -50)
    assert stepper.speed < 0
    stepper.stop()
    assert not stepper.is_moving
    direction = [value for _, pin, value in gpio.events if pin == 24]
    assert direction == [1, 0]  # forwards, then backwards, never stuck stopped


def test_a_new_move_replaces_a_speed() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24)

    stepper.speed = 1000
    wait_for(lambda: stepper.position >= 10)
    stepper.move_to(0)

    assert stepper.position == 0
    assert not stepper.is_moving


def test_position_cannot_be_set_while_moving() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24)

    stepper.speed = 100
    with pytest.raises(RuntimeError, match="while the motor is moving"):
        stepper.position = 0
    stepper.stop()
    stepper.position = 0
    assert stepper.position == 0


def test_a_failing_pin_is_reported_by_the_move() -> None:
    pi, gpio = make_pi()
    output = gpio.output

    def failing_output(pin, value):
        if pin == 23:
            raise OSError("GPIO failed")
        output(pin, value)

    gpio.output = failing_output
    with pytest.raises(RuntimeError, match="GPIO failed"):
        pi.stepper(23, 24).move(5)


def test_cleanup_stops_moving_motors() -> None:
    pi, gpio = make_pi()
    stepper = pi.stepper(23, 24)
    stepper.speed = 200
    wait_for(lambda: stepper.position >= 2)

    pi._cleanup()

    assert not stepper.is_moving
    assert not stepper._thread.is_alive()
    with pytest.raises(RuntimeError, match="code is ending"):
        stepper.move(1)


@pytest.mark.parametrize(
    ("call", "message"),
    [
        (lambda s: s.move(1, speed=0), "speed must be"),
        (lambda s: s.move(1, speed=30_000), "speed must be"),
        (lambda s: s.move(1, speed=100, step_delay_us=1000), "not both"),
        (lambda s: setattr(s, "speed", 30_000), "speed must be"),
        (lambda s: setattr(s, "speed", "fast"), "speed must be"),
        (lambda s: setattr(s, "max_speed", 0.5), "max_speed must be"),
        (lambda s: setattr(s, "acceleration", 0), "acceleration must be"),
        (lambda s: s.move_to(1.5), "position must be"),
    ],
)
def test_brain_stepper_rejects_invalid_arguments(call, message) -> None:
    pi, gpio = make_pi()
    with pytest.raises(ValueError, match=message):
        call(pi.stepper(23, 24))
    assert gpio.events == []


def test_max_speed_and_step_delay_are_the_same_setting() -> None:
    pi, _ = make_pi()
    stepper = pi.stepper(23, 24, max_speed=500)
    assert stepper.step_delay_us == 2000
    stepper.step_delay_us = 4000
    assert stepper.max_speed == 250
    with pytest.raises(ValueError, match="not both"):
        pi.stepper(23, 24, max_speed=500, step_delay_us=2000)


def test_arduino_stepper_takes_speeds_but_only_waits(monkeypatch) -> None:
    arduino, serial = make_arduino(monkeypatch, 6)
    serial._add_responses([("sef1" + "00010" + "02000", "OK")])

    stepper = arduino.stepper(4, 5, max_speed=1000)
    stepper.move(10, speed=500)
    assert stepper.position == 10
    assert serial.request_index == len(serial.responses)

    with pytest.raises(ValueError, match="firmware"):
        stepper.move(10, wait=False)
    with pytest.raises(ValueError, match="firmware"):
        stepper.speed = 100
    with pytest.raises(ValueError, match="firmware"):
        stepper.acceleration = 1000
    with pytest.raises(ValueError, match="firmware"):
        arduino.stepper(4, 5, acceleration=1000)
    assert stepper.acceleration is None
    assert not stepper.is_moving


# Arduino firmware version 8: the Arduino steps the motors itself, in the background.

@pytest.fixture
def arduino8(monkeypatch):
    monkeypatch.setattr("sr.robot3.arduino.time.sleep", lambda secs: None)
    monkeypatch.setattr("sr.robot3.arduino.atexit.register", lambda func: None)
    arduino, serial = make_arduino(monkeypatch, 8)
    # The keepalive thread is tested on its own, so it doesn't add requests here.
    monkeypatch.setattr(Arduino, "_keep_steppers_alive", lambda self: None)
    return arduino, serial


def test_arduino_8_steppers_move_in_the_background(arduino8) -> None:
    arduino, serial = arduino8
    serial._add_responses([
        ("tcef0000000", "OK"),                    # set up 4/5
        ("tcgh0000000", "OK"),                    # set up 6/7
        ("tcgh0002000", "OK"),                    # acceleration=2000
        ("tqe", "0,0,0"),                         # left.move(1000) asks where it is
        ("tme+00000100000800", "OK"),             # ...and starts, at max_speed 800
        ("tqg", "0,0,0"),
        ("tmg+00000100001000", "OK"),             # right.move(1000): waits
        ("tqg", "500,1,1000"),
        ("tqg", "1000,0,0"),
        ("tqe", "1000,0,0"),                      # left.wait()
        ("tqe", "1000,0,0"),                      # left.position
        ("tmg+00000000000500", "OK"),             # right.move_to(0, speed=500)
        ("tqg", "0,0,0"),
    ])

    left = arduino.stepper(4, 5, max_speed=800)
    right = arduino.stepper(6, 7, acceleration=2000)
    assert right.acceleration == 2000
    left.move(1000, wait=False)
    right.move(1000)
    left.wait()
    assert left.position == 1000
    right.move_to(0, speed=500)

    assert serial.request_index == len(serial.responses)
    assert arduino.stepper(4, 5) is left


def test_arduino_8_speed_and_stop(arduino8) -> None:
    arduino, serial = arduino8
    serial._add_responses([
        ("tcef0000000", "OK"),
        ("tse-00750", "OK"),            # speed = -750
        ("tqe", "-40,1,-750"),          # reading the speed asks the Arduino
        ("tse+00000", "OK"),            # speeds between -1 and 1 stop it
        ("tcef0003000", "OK"),
        ("tse+00200", "OK"),
        ("tse+00000", "OK"),            # stop() slows down with acceleration...
        ("tqe", "-12,1,90"),
        ("tqe", "-10,0,0"),             # ...and waits
        ("tcef0000000", "OK"),          # acceleration = None
        ("tke", "OK"),                  # stop() without acceleration: straight away
        ("tke", "OK"),                  # the exit handler
    ])

    stepper = arduino.stepper(4, 5)
    stepper.speed = -750
    assert stepper.speed == -750
    stepper.speed = 0.4
    stepper.acceleration = 3000
    stepper.speed = 200
    stepper.stop()
    stepper.acceleration = None
    stepper.stop()
    arduino._stop_steppers()

    assert serial.request_index == len(serial.responses)


def test_arduino_8_position_and_errors(arduino8) -> None:
    arduino, serial = arduino8
    serial._add_responses([
        ("tcef0000000", "OK"),
        ("tpe-000000025", "OK"),
        ("tpe+000000000", "NACK:Moving"),
        ("tcgh0000000", "OK"),
        ("tcij0000000", "OK"),
        ("tckl0000000", "OK"),
        ("tcmn0000000", "NACK:Too many steppers"),
    ])

    stepper = arduino.stepper(4, 5)
    stepper.position = -25
    with pytest.raises(RuntimeError, match="while the motor is moving"):
        stepper.position = 0
    arduino.stepper(6, 7)
    arduino.stepper(8, 9)
    arduino.stepper(10, 11)
    with pytest.raises(RuntimeError, match="up to 4 stepper motors"):
        arduino.stepper(12, 13)
    arduino._claim(('other',), (12, 13), ('a', 'b'))  # the pins were given back

    with pytest.raises(ValueError, match="speed must be"):
        stepper.speed = 30_000
    with pytest.raises(ValueError, match="acceleration must be"):
        stepper.acceleration = 0
    with pytest.raises(ValueError, match="positions must be"):
        stepper.move_to(2_000_000_000)
    assert serial.request_index == len(serial.responses)


def test_arduino_8_keepalive_checks_until_nothing_moves(arduino8) -> None:
    arduino, serial = arduino8
    serial._add_responses([
        ("tcef0000000", "OK"), ("tcgh0000000", "OK"),
        ("tqe", "10,1,500"), ("tqg", "0,0,0"),    # still moving: check again
        ("tqe", "20,0,0"), ("tqg", "0,0,0"),      # nothing moving: stop checking
    ])
    arduino.stepper(4, 5)
    arduino.stepper(6, 7)

    arduino._keepalive_loop()

    assert serial.request_index == len(serial.responses)


def test_older_arduino_firmware_says_to_update(monkeypatch) -> None:
    arduino, serial = make_arduino(monkeypatch, 7)
    stepper = arduino.stepper(4, 5)
    with pytest.raises(ValueError, match="firmware"):
        stepper.move(10, wait=False)
    with pytest.raises(ValueError, match="firmware"):
        stepper.speed = 100
    with pytest.raises(ValueError, match="firmware"):
        arduino.stepper(6, 7, acceleration=1000)
