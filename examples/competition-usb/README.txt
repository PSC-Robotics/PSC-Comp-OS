PSC Robotics competition USB sticks
====================================

To test your robot as it will run in a match, copy one astoria.json to the top
level of an empty USB stick (FAT32 or exFAT), and plug it into a spare USB port.

  zone-0/astoria.json   Starting in zone 0 (top left)
  zone-1/astoria.json   Starting in zone 1 (bottom right)

The status LED flashes yellow for 5 seconds when the robot reads the stick. The
robot's Wi-Fi and Bluetooth are then off, and your code stops 180 seconds after the
start button is pressed. Plugging in a different competition stick (such as the
other zone's) replaces all of the first one's settings: anything the new stick
leaves out goes back to normal. Unplug the stick to return the robot to normal: the
LED flashes orange for 10 seconds to show competition mode has ended. Don't put a
robot.py on this stick: use a separate stick for your code.

Optional: add "battery_alarm_enabled": false to astoria.json to turn the low
battery alarm off (no beeps, red LEDs or stopping code) while the stick is in.
