"""
Two stepper motors on the brain board, moving forwards together, each in its own thread.

Pins, on the brain board's screw terminals (step, direction):
    left 23, 24    right 25, 26

Copy this file to the top of the USB stick, named robot.py, and press the start
button. Keep the robot off the floor the first time.

The motors on each side of a robot face opposite ways, so one wheel may turn
backwards. If it does, swap the wires of one coil on that motor while the power is off.
See https://docs.psc-robotics.uk/doc/stepper-api-hVixnSdZ2H
"""
import threading

from sr.robot3 import Robot

robot = Robot()

# Wired to the brain board: (step GPIO, direction GPIO)
left_stepper = robot.brain.stepper(23, 24)
right_stepper = robot.brain.stepper(25, 26)


def move_both(steps, step_delay_us=2000):
    """Move both motors by the same number of steps at the same time."""
    left = threading.Thread(target=left_stepper.move, args=(steps,),
                            kwargs={'step_delay_us': step_delay_us})
    right = threading.Thread(target=right_stepper.move, args=(steps,),
                             kwargs={'step_delay_us': step_delay_us})
    left.start()
    right.start()
    # Wait for both motors to finish
    left.join()
    right.join()


# Forwards one full turn (200 steps)
move_both(200)
robot.sleep(1)

# Back to where they started
move_both(-200)
