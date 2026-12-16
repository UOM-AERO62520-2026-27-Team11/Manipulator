import time
from pymycobot.mycobot import MyCobot

# Connect to the arm
mc = MyCobot('/dev/ttyAMA0', 1000000)

# Make sure the motors are powered on
mc.power_on()
time.sleep(2)

print("Init: moving all joints to the center zero position...")
mc.send_angles([0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 50)
time.sleep(3) # wait 3 seconds to make sure it is fully at zero

# Test angle range and motion speed
test_angle = 30  # each joint moves +/-30 degrees
speed = 50       # motion speed

print("=== Starting joint-by-joint test ===")

# Joint numbers go from 1 to 6
for joint_id in range(1, 7):
    print(f"\n---> Testing joint {joint_id}")
    
    # 1. Move in the positive direction
    print(f"Joint {joint_id}: moving to +{test_angle} deg")
    mc.send_angle(joint_id, test_angle, speed)
    time.sleep(2) # give the arm time to move
    
    # 2. Move in the negative direction (from +30 straight to -30, a longer move, so wait longer)
    print(f"Joint {joint_id}: moving to -{test_angle} deg")
    mc.send_angle(joint_id, -test_angle, speed)
    time.sleep(3) 
    
    # 3. Back to the center at 0 deg
    print(f"Joint {joint_id}: back to center zero")
    mc.send_angle(joint_id, 0, speed)
    time.sleep(2)

print("\n=== Test finished, all joints are back at zero ===")