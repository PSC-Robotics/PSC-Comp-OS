"""
Move servos on a USB servo board: a PCA9685 servo driver wired to a CP2112
USB-to-I2C adapter, plugged into one of the brain board's USB ports.

Wiring (adapter to driver):

    Adapter    Driver
      GND  ->  GND
      SDA  ->  SDA
      SCL  ->  SCL
      3V3  ->  VCC
               V+  -> 5V to 6V for the servos, from a separate supply

Plug servos into ports 0 and 1 on the driver. A normal servo sweeps to one end, the
middle, then the other end. A continuous rotation servo spins one way, stops, then
spins the other way.

Copy this file to the top of the USB stick, named robot.py, and press the start
button. The log in the web interface shows each step.
"""
from sr.robot3 import Robot

robot = Robot()  # Waits here until the start button is pressed

# The log says "Found USBServoBoard" when the robot starts. robot.servo_board says what to
# check if there's no servo board, or which to choose if there are several.
board = robot.servo_board

for _ in range(3):
    for position in (-1, 0, 1, 0):
        print(f"Servos 0 and 1 to {position}")
        board.servos[0].position = position
        board.servos[1].position = -position
        robot.sleep(1)

# Servos also stop by themselves when the code ends.
board.servos[0].position = None
board.servos[1].position = None
print("Done")
