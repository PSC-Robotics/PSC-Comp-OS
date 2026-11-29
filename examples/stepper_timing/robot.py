"""
Stepper timing test: moves four stepper motors at the same time, each in its own
thread, and prints how evenly each motor's steps were spaced.

Drivers and motors are optional. With nothing connected, the pins just switch on and
off, which is enough to measure the timing. With drivers connected, keep the robot
off the floor.

Pins, on the brain board's screw terminals (step, direction):
    23, 24    16, 12    17, 27    22, 6

Copy this file to the top of the USB stick, named robot.py, and press the start
button. The results are in log.txt and the web interface's log. "Bursts" are steps
closer together than 75% of the delay, which can make a motor skip; there should be
none. "Late" steps are more than 50% late, which only slows a motor down.
"""
import statistics
import threading
import time

from sr.robot3 import Robot

PINS = [(23, 24), (16, 12), (17, 27), (22, 6)]  # (step, direction)
STEPS = 2000

robot = Robot()
motors = [robot.brain.stepper(step, direction) for step, direction in PINS]

# Record when each step pin goes high, by wrapping the GPIO module the library uses.
gpio = robot.brain._load()
real_output = gpio.output
rising: dict[int, list[int]] = {}


def recording_output(pin, value):
    if value and pin in rising:
        rising[pin].append(time.perf_counter_ns())
    real_output(pin, value)


gpio.output = recording_output


def run(count, delay_us):
    for step, _ in PINS:
        rising[step] = []
    threads = [
        threading.Thread(target=motor.move, args=(STEPS,), kwargs={"step_delay_us": delay_us})
        for motor in motors[:count]
    ]
    started = time.perf_counter()
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    took = time.perf_counter() - started
    print(f"{count} motor(s), {STEPS} steps each, {delay_us}us apart: took {took:.2f}s "
          f"(ideal {STEPS * delay_us / 1e6:.2f}s)")
    for step, _ in PINS[:count]:
        times = rising[step]
        gaps = [(b - a) / 1000 for a, b in zip(times, times[1:])]
        bursts = sum(gap < 0.75 * delay_us for gap in gaps)
        late = sum(gap > 1.5 * delay_us for gap in gaps)
        print(f"  GPIO {step}: gaps min {min(gaps):.0f}us, median {statistics.median(gaps):.0f}us, "
              f"max {max(gaps):.0f}us; bursts {bursts}, late {late}")
    # Turn the motors back the other way, ready for the next run.
    for motor in motors[:count]:
        motor.move_to(0, step_delay_us=delay_us)


for delay in (2000, 1000, 500):
    run(1, delay)
    run(4, delay)

gpio.output = real_output
print("Stepper timing test finished")
