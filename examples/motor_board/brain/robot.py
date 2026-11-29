"""
Drive two DC motors through two-input motor drivers (IN1 and IN2), such as the
DRV8871 or the two channels of an MDD3A, wired to the brain board's screw terminals.

Wiring (the labels on the brain board's case). Use one DRV8871 per motor.

    Left motor:  IN1 -> 23, IN2 -> 24, on the terminal labelled 23, 24
                 (MDD3A: M1A -> 23, M1B -> 24)
    Right motor: IN1 -> 16, IN2 -> 12, on the terminal labelled 16, 12
                 (MDD3A: M2A -> 16, M2B -> 12)

    Driver power -> a +12 and GND terminal, checking the polarity
    OUT1, OUT2   -> the motor's two wires

See Wiring a DC Motor Driver in the docs. Turn the power switch off and disconnect
the battery before wiring. Never power a motor from the brain board's 5V. Copy this
file to the top of the USB stick, named robot.py, plug it into the robot and press
the start button.
"""
from sr.robot3 import BRAKE, COAST, Robot

robot = Robot()  # Waits here until the start button is pressed

left_motor = robot.brain.dc_motor(23, 24)   # IN1, IN2
right_motor = robot.brain.dc_motor(16, 12)  # IN1, IN2


def drive(left, right, seconds):
    """Set both motors' power (-1 to 1) for a number of seconds."""
    left_motor.power = left
    right_motor.power = right
    robot.sleep(seconds)


print("Forwards at half speed")
drive(0.5, 0.5, 2)

print("Stop")
drive(BRAKE, BRAKE, 1)

print("Backwards at half speed")
drive(-0.5, -0.5, 2)

print("Turn on the spot to the right")
drive(0.5, -0.5, 1)

print("Turn on the spot to the left")
drive(-0.5, 0.5, 1)

print("Full speed forwards")
drive(1, 1, 1)

print("Coast to a stop")
drive(COAST, COAST, 1)

print("Done")
# The motors are also stopped automatically when the code ends.
