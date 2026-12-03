"""
Drive a two-wheel stepper robot with a gamepad, such as an Xbox controller.

Pair a Bluetooth controller from the Gamepads button in the web interface, or plug
one in with a USB cable.

Pins, on the brain board's screw terminals (step, direction):
    left 23, 24    right 25, 26

Controls
    Left stick up/down       drive forwards and backwards
    Right stick left/right   turn
    Right trigger            hold for full speed (otherwise half speed)
    B                        hold to stop

If the controller disconnects, its sticks read 0, so the robot stops.
"""
from sr.robot3 import Robot

TOP_SPEED = 1000  # Steps per second at full speed. Lower it if the motors skip steps.

robot = Robot()
# acceleration stops the wheels jumping straight to full speed, which can make
# stepper motors skip steps
left = robot.brain.stepper(23, 24, acceleration=3000)
right = robot.brain.stepper(25, 26, acceleration=3000)

robot.wait_for_gamepad()  # Waits here until a controller connects
gamepad = robot.gamepad
print(f"Driving with {gamepad.name}")

while True:
    top = TOP_SPEED if gamepad.right_trigger > 0.5 else TOP_SPEED / 2
    forward = gamepad.left_y
    turn = gamepad.right_x

    # Mix forward and turn, keeping each wheel between -1 and 1
    left_power = max(-1.0, min(1.0, forward + turn))
    right_power = max(-1.0, min(1.0, forward - turn))

    if gamepad.is_pressed("b"):
        left_power = right_power = 0

    # Each wheel keeps turning at its speed until it's changed
    left.speed = left_power * top
    right.speed = right_power * top

    robot.sleep(0.02)
