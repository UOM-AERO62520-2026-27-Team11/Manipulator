#!/usr/bin/env python3
"""
Print the real joint angles of the arm (degrees), about 3 times per second.

Reads the /real_joint_states topic published by sync_real_pi.py.
It does NOT use the serial port, so it can run at the same time as sync_real_pi.py.

Usage:
    Terminal 2: python3 sync_real_pi.py   (must be running)
    Terminal 4: python3 watch_real.py     (Ctrl+C to stop)
"""
import math

import rclpy
from sensor_msgs.msg import JointState


def main():
    rclpy.init()
    node = rclpy.create_node("watch_real")

    def on_msg(msg: JointState):
        deg = [round(math.degrees(p), 2) for p in msg.position]
        print("J1~J6 (deg):", deg)

    node.create_subscription(JointState, "real_joint_states", on_msg, 10)
    print("Waiting for /real_joint_states ... (is sync_real_pi.py running?)")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
