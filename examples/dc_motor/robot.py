"""
DC motor test for a DRV8871 motor driver wired to the brain board's screw terminals.

Wiring (the labels on the brain board's case):
    Driver IN1  -> 27, on the terminal labelled 17, 27
    Driver IN2  -> 17, on the same terminal
    Driver power terminal -> the +12 and GND terminal on the bottom edge
    Driver OUT1 / OUT2    -> the motor's two wires

See Wiring a DC Motor Driver in the docs. Turn the power switch off and disconnect
the battery before wiring. Copy this file to the top of the USB stick as robot.py,
plug it into the robot, keep the robot off the floor, then press the start button.
"""
from sr.robot3 import BRAKE, COAST, Robot

robot = Robot()  # waits here until the start button is pressed

motor = robot.brain.dc_motor(27, 17)  # IN1, IN2

print("Speeding up forwards")
for step in range(1, 11):
    motor.power = step / 10  # 0.1, 0.2 ... 1.0
    robot.sleep(0.3)

print("Full speed forwards")
robot.sleep(2)

print("Brake")
motor.power = BRAKE
robot.sleep(1)

print("Half speed in reverse")
motor.power = -0.5
robot.sleep(2)

print("Full speed in reverse")
motor.power = -1
robot.sleep(2)

print("Coast to a stop")
motor.power = COAST
robot.sleep(1)

print("Done")
