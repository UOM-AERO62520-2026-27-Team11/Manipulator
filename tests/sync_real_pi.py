#!/usr/bin/env python3
"""
Real-arm sync node (myCobot 280 Pi only)
Subscribes to /joint_states published by MoveIt and sends the joint angles to the real arm over serial.
The official sync_plan.py looks for /dev/ttyUSB* (M5 version); the Pi version needs /dev/ttyAMA0 at 1000000 baud.
"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32
from pymycobot import MyCobot280

PORT = "/dev/ttyAMA0"
BAUD = 1000000
SPEED = 50            # real arm speed 0~100
SEND_PERIOD = 0.05    # send at most 20 times per second, to avoid flooding the serial port
GRIPPER_SPEED = 70    # gripper speed 0~100
GRIPPER_TORQUE = 900  # adaptive gripper holding torque 150~980; larger = tighter grip (increase if it slips)
GRIPPER_KEEP_PERIOD = 2.0  # after gripping, resend the hold target every N seconds
GRIPPER_SQUEEZE = 5        # how much tighter than the "just touching the object" position (keep the same as the best value found with gripper_test.py)
GRIPPER_CONTACT_WAIT = 1.2 # how long after closing to read the "touching the object" position (must be less than the ~4 s stall protection time)

# ---- Real angle reading / error check ----
REAL_READ_PERIOD = 0.3  # read the real joint angles every N seconds (~3 Hz; faster would slow down sending commands)
SETTLE_TOL = 0.2        # if two readings differ by less than this (degrees) -> the real arm has stopped
SETTLE_MIN_WAIT = 0.5   # after the last command, wait at least this long (seconds) before checking if it has stopped

JOINT_ORDER = [
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
    "joint6output_to_joint6",
]


class SyncRealPi(Node):
    def __init__(self):
        super().__init__("sync_real_pi")
        self.mc = MyCobot280(PORT, BAUD)
        time.sleep(0.05)
        self.mc.set_fresh_mode(1)  # fresh mode: a new command immediately replaces the old one, smoother following
        time.sleep(0.05)
        self.last_sent = None
        self.last_time = 0.0
        self.create_subscription(JointState, "joint_states", self.cb, 10)
        # Gripper command: 0 = open, 1 = close (only one program can use the serial port, so this node also controls the gripper)
        self.create_subscription(Int32, "gripper_cmd", self.gripper_cb, 10)

        # Holding torque: the default may be too low, so the object slips when shaken
        try:
            old = self.mc.get_HTS_gripper_torque()
            self.mc.set_HTS_gripper_torque(GRIPPER_TORQUE)
            time.sleep(0.05)
            self.get_logger().info(f"Gripper torque: {old} -> {self.mc.get_HTS_gripper_torque()}")
        except Exception as e:
            self.get_logger().warn(f"Failed to set gripper torque (continuing): {e}")

        # Gripper state machine: closing all the way stalls the motor -> after ~4 s the protection releases it.
        # So close until it touches the object, read that position, then change the target to
        # "just a bit tighter than the object" and keep pushing with moderate force
        self.gripper_closed = False
        self.t_cmd = 0.0          # time of the last gripper command
        self.open_value = None    # value when open (used to find the closing direction)
        self.hold_target = None   # target value for holding the grip
        self.last_keep = 0.0
        self.create_timer(0.2, self.gripper_tick)

        # Real angles: read periodically and publish to /real_joint_states (radians, same format as /joint_states)
        # When the real arm has stopped, print target / real / error once in the terminal
        self.real_pub = self.create_publisher(JointState, "real_joint_states", 10)
        self.prev_real = None   # last real angles read (degrees)
        self.reported = True    # whether the error for the current target has already been printed
        self.create_timer(REAL_READ_PERIOD, self.read_real)

        self.get_logger().info(f"Connected to real arm {PORT} @ {BAUD}, syncing /joint_states and /gripper_cmd")

    def gripper_cb(self, msg: Int32):
        flag = 1 if msg.data else 0
        self.gripper_closed = bool(flag)
        self.hold_target = None
        self.t_cmd = time.time()
        if not flag:
            self.open_value = None
        self.mc.set_gripper_state(flag, GRIPPER_SPEED, 1)  # third argument 1 = adaptive gripper
        self.get_logger().info("Gripper: " + ("CLOSE" if flag else "OPEN"))

    def gripper_tick(self):
        now = time.time()
        if not self.gripper_closed:
            # 1.5 s after opening, record the open value
            if self.open_value is None and self.t_cmd and now - self.t_cmd > 1.5:
                self.open_value = self.mc.get_gripper_value(1)
            return
        if self.hold_target is None:
            if now - self.t_cmd < GRIPPER_CONTACT_WAIT:
                return
            contact = self.mc.get_gripper_value(1)
            if contact is None or contact < 0:
                return  # read failed, try again next time
            # Closing direction: open value larger than contact value -> closing makes the value smaller (also the default)
            direction = 1 if (self.open_value is not None and self.open_value < contact) else -1
            self.hold_target = max(0, min(100, contact + direction * GRIPPER_SQUEEZE))
            self.mc.set_gripper_value(self.hold_target, GRIPPER_SPEED, 1)
            self.last_keep = now
            self.get_logger().info(f"Gripper touched object at {contact} -> hold target {self.hold_target} (no stall)")
        elif now - self.last_keep >= GRIPPER_KEEP_PERIOD:
            self.mc.set_gripper_value(self.hold_target, GRIPPER_SPEED, 1)
            self.last_keep = now

    def cb(self, msg: JointState):
        now = time.time()
        if now - self.last_time < SEND_PERIOD:
            return
        d = dict(zip(msg.name, msg.position))
        if not all(j in d for j in JOINT_ORDER):
            return
        angles = [round(math.degrees(d[j]), 2) for j in JOINT_ORDER]
        # don't resend if the angles have not changed
        if self.last_sent and max(abs(a - b) for a, b in zip(angles, self.last_sent)) < 0.3:
            return
        self.mc.send_angles(angles, SPEED)
        self.last_sent = angles
        self.last_time = now
        self.reported = False  # new target: report the error once the arm has stopped
        self.get_logger().info(f"send_angles: {angles}")

    def read_real(self):
        real = self.mc.get_angles()
        if not isinstance(real, list) or len(real) != 6:
            return  # serial read occasionally fails (returns -1 or empty), try again next time

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_ORDER
        msg.position = [math.radians(a) for a in real]
        self.real_pub.publish(msg)

        prev, self.prev_real = self.prev_real, real
        if self.reported or self.last_sent is None or prev is None:
            return
        if time.time() - self.last_time < SETTLE_MIN_WAIT:
            return  # a command was just sent, the MoveIt trajectory may not be finished yet
        if max(abs(a - b) for a, b in zip(real, prev)) > SETTLE_TOL:
            return  # the real arm is still moving

        err = [round(r - t, 2) for r, t in zip(real, self.last_sent)]
        worst = max(range(6), key=lambda i: abs(err[i]))
        self.get_logger().info(
            "\n====== Arm stopped, error check ======"
            f"\nTarget angles (deg): {self.last_sent}"
            f"\nReal angles (deg):   {real}"
            f"\nError (real-target): {err}"
            f"\nLargest error: J{worst + 1} = {err[worst]} deg"
            f"\nComputed end pose (mm, deg): {self.mc.get_coords()}"
        )
        self.reported = True


def main():
    rclpy.init()
    node = SyncRealPi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
