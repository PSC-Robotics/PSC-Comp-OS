"""
Two stepper motors on the brain board, moving forwards together.

Pins, on the brain board's screw terminals (step, direction):
    left 23, 24    right 25, 26

Copy this file to the top of the USB stick, named robot.py, and press the start
button. Keep the robot off the floor the first time.

The motors on each side of a robot face opposite ways, so one wheel may turn
backwards. If it does, swap the wires of one coil on that motor while the power is off.
See https://docs.psc-robotics.uk/doc/stepper-api-hVixnSdZ2H
"""
from sr.robot3 import Robot

robot = Robot()

# Wired to the brain board: (step GPIO, direction GPIO). Speeds are in steps per
# second, and acceleration makes each move speed up and slow down smoothly.
left = robot.brain.stepper(23, 24, max_speed=800, acceleration=2000)
right = robot.brain.stepper(25, 26, max_speed=800, acceleration=2000)

# Forwards five full turns (1000 steps): wait=False starts the left motor and
# carries straight on, so both motors move at the same time.
left.move(1000, wait=False)
right.move(1000)  # This one waits until it has finished
left.wait()       # Make sure the left motor has finished too

robot.sleep(1)

# Back to where they started
left.move_to(0, wait=False)
right.move_to(0)
left.wait()
