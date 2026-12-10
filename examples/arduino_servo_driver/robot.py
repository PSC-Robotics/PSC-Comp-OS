"""
Move a servo on a PCA9685 16-channel servo driver connected to an Arduino.

The Arduino needs version 9 or later of the PSC Arduino firmware. Upload it from the
Arduino page: https://docs.psc-robotics.uk/doc/arduino-fJ9tdq3X2g

Wiring:

    Driver    Uno or Nano    Leonardo    Mega    ESP32
      GND  -> GND            GND         GND     GND
      SDA  -> A4             2           20      the board's SDA pin
      SCL  -> A5             3           21      the board's SCL pin
      VCC  -> 5V             5V          5V      3.3V
      V+   -> 5V for the servos, from the HAT or a separate supply

On an ESP32, other free pins can be used instead: give their GPIO numbers with
robot.arduino.servo_driver(sda=4, scl=5).

Plug the servo into the port marked 0 on the driver.

A normal servo sweeps to one end, the middle, then the other end. A continuous
rotation servo spins one way, stops, then spins the other way.

Copy this file to the top of your USB stick, named robot.py, and press the start
button.
"""
from sr.robot3 import Robot

robot = Robot()  # Waits here until the start button is pressed

driver = robot.arduino.servo_driver()
servo = driver.servos[0]

for _ in range(3):
    for position in (-1, 0, 1, 0):
        print(f"Position {position}")
        servo.position = position
        robot.sleep(1)

# Servos also stop by themselves when your code ends.
servo.position = None
print("Done")
