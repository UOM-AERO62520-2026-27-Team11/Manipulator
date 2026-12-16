#!/usr/bin/env python3
"""
Gripper holding test: after closing, keep holding until Ctrl+C.
While it runs you can shake the base and watch whether the gripper value changes (value moving toward open = shaken loose).

Before running you MUST stop sync_real_pi.py (Ctrl+C in Terminal 2); only one program can use the serial port.
"""
import subprocess
import sys
import time

from pymycobot import MyCobot280, PI_PORT, PI_BAUD

TORQUE = 980        # holding torque 150~980, 980 is the maximum
SPEED = 50          # gripper speed 0~100
KEEP_PERIOD = 1.0   # resend the target position every N seconds
GRIPPER_TYPE = 1    # 1 = adaptive gripper
SQUEEZE = 5         # how much tighter than the "just touching the object" position (gripper value units)
                    #    too small -> not tight enough; too large -> stalls again, buzzes, releases after a few seconds. Try between 3~10
CONTACT_WAIT = 1.2  # how long after closing to read the "touching the object" position (must be less than 4 s, before the protection triggers)

# ---- 1. Check whether another program is using the serial port ----
busy = subprocess.run(["pgrep", "-f", "sync_real_pi.py"], capture_output=True, text=True).stdout.strip()
if busy:
    print("sync_real_pi.py is running (PID: %s) and would fight this program for the serial port." % busy.replace("\n", ", "))
    print("   Stop it with Ctrl+C in its terminal first, then run this test.")
    sys.exit(1)

mc = MyCobot280(PI_PORT, PI_BAUD)
time.sleep(0.5)

# ---- 2. Set the holding torque ----
print("Current gripper torque:", mc.get_HTS_gripper_torque())
mc.set_HTS_gripper_torque(TORQUE)
time.sleep(0.1)
print("Gripper torque after setting:", mc.get_HTS_gripper_torque())

# ---- 3. Open, put the object in ----
input("\nPress Enter -> open the gripper...")
mc.set_gripper_state(0, SPEED, GRIPPER_TYPE)
time.sleep(2)
open_value = mc.get_gripper_value(GRIPPER_TYPE)
print("Gripper value after opening:", open_value)
try:
    print("Gripper protection current:", mc.get_gripper_protect_current())
except Exception:
    pass

# ---- 4. Close: first touch the object, then change to "just a bit tighter than the object" to avoid stalling ----
input("\nPut the object in the gripper, press Enter -> close and keep holding...")
mc.set_gripper_state(1, SPEED, GRIPPER_TYPE)
time.sleep(CONTACT_WAIT)                       # wait for the fingers to touch the object and stop (not too long, or the protection triggers)
contact = mc.get_gripper_value(GRIPPER_TYPE)
print(f"Gripper value when touching the object: {contact}")

# Find the direction automatically: does the value get smaller or larger when closing
direction = -1 if open_value > contact else 1
target = max(0, min(100, contact + direction * SQUEEZE))
mc.set_gripper_value(target, SPEED, GRIPPER_TYPE)   # target only a bit tighter than the object -> moderate force, no stall
print(f"Hold target value: {target} ({SQUEEZE} tighter than the contact position)")
print("\nHolding the grip now, you can start shaking the base. Press Ctrl+C to stop.")
print("   If it still buzzes or releases after a few seconds -> make SQUEEZE smaller; if it is not tight enough -> make it larger\n")

try:
    while True:
        mc.set_gripper_value(target, SPEED, GRIPPER_TYPE)   # resend the same target position (does not stall)
        time.sleep(KEEP_PERIOD)
        value = mc.get_gripper_value(GRIPPER_TYPE)
        # moved more than 3 toward "open" = shaken loose
        loosened = value is not None and (value - contact) * (-direction) > 3
        flag = "  WARNING: moved toward open, may be loose" if loosened else ""
        print(f"[{time.strftime('%H:%M:%S')}] Gripper value: {value}{flag}")
except KeyboardInterrupt:
    pass

# ---- 5. End: ask whether to open (default keeps holding, so the object does not fall) ----
ans = input("\nTest finished. Open the gripper? (y/N): ").strip().lower()
if ans == "y":
    mc.set_gripper_state(0, SPEED, GRIPPER_TYPE)
    print("Opened.")
else:
    print("Staying closed (no more close commands are sent after the program exits).")
print("Remember to run sync_real_pi.py again")
