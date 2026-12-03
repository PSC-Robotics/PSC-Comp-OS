"""
Two stepper motors on an Arduino, moving forwards together.

The Arduino needs version 8 or later of the PSC Arduino firmware, which steps the
motors itself in the background. Upload it from the Arduino page:
https://docs.psc-robotics.uk/doc/arduino-fJ9tdq3X2g

Pins, on the Arduino (step, direction):
    left 5, 6    right 7, 8

Copy this file to the top of the USB stick, named robot.py, and press the start
button. Keep the robot off the floor the first time.

The motors on each side of a robot face opposite ways, so one wheel may turn
backwards. If it does, swap the wires of one coil on that motor while the power is off.
See https://docs.psc-robotics.uk/doc/stepper-api-hVixnSdZ2H
"""
from sr.robot3 import Robot

robot = Robot()

# Wired to the Arduino: (step pin, direction pin). Speeds are in steps per second,
# and acceleration makes each move speed up and slow down smoothly.
left = robot.arduino.stepper(5, 6, max_speed=800, acceleration=2000)
right = robot.arduino.stepper(7, 8, max_speed=800, acceleration=2000)

# Forwards five full turns (1000 steps): wait=False starts the left motor and
# carries straight on, so both motors move at the same time.
left.move(1000, wait=False)
right.move(1000)  # This one waits until it has finished
left.wait()       # Make sure the left motor has finished too

robot.sleep(1)

# Turn on the spot for 2 seconds at 400 steps per second, then stop
left.speed = 400
right.speed = -400
robot.sleep(2)
left.stop()
right.stop()
