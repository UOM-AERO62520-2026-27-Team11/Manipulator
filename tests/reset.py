import time
from pymycobot.mycobot import MyCobot

# Connect
mc = MyCobot('/dev/ttyAMA0', 1000000)

# 1. Re-activate the arm (power on and lock all motors)
print("Re-activating the arm...")
mc.power_on()
time.sleep(2) # wait 2 seconds so the motors are fully started

# 2. Back to center (all 6 joints to zero, speed 50)
print("Moving back to center zero position...")
mc.send_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 50)
time.sleep(3)

print("Reached center position, motors stay locked.")
