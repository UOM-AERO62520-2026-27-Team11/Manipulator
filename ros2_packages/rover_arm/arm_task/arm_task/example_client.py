#!/usr/bin/env python3
"""
示例：上层（NUC 上的导航 / 状态机）怎么调用机械臂。导航同学可以照着这个改。

    ros2 run arm_task example_client pick 0.20 0.0 base_link   # 抓 base_link 坐标系里 (0.20, 0.0) 的物体
    ros2 run arm_task example_client place bin                 # 放进垃圾桶

NUC 上也需要编译 arm_task_interfaces（只要接口包，不需要 MoveIt），
并且 ROS_DOMAIN_ID、RMW_IMPLEMENTATION 和 Pi 一致。
"""
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PointStamped

from arm_task_interfaces.action import Pick, Place


class ArmClient(Node):
    def __init__(self):
        super().__init__("arm_example_client")
        self.pick_cli = ActionClient(self, Pick, "/arm/pick")
        self.place_cli = ActionClient(self, Place, "/arm/place")

    def _run(self, client, goal, timeout=120.0):
        if not client.wait_for_server(timeout_sec=10.0):
            return False, "找不到机械臂 Action（Pi 上的 arm_bringup 在运行吗？DOMAIN_ID 一致吗？）"
        send = client.send_goal_async(goal, feedback_callback=lambda fb: self.get_logger().info(
            f"机械臂阶段: {fb.feedback.stage}"))
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            return False, "目标被拒绝（机械臂正忙？）"
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res, timeout_sec=timeout)
        if not res.done():
            handle.cancel_goal_async()
            return False, "超时，已请求取消"
        r = res.result().result
        return r.success, r.message

    def pick(self, x, y, frame="base_link"):
        goal = Pick.Goal()
        goal.target = PointStamped()
        goal.target.header.frame_id = frame   # stamp 留 0 = 用最新 TF
        goal.target.point.x, goal.target.point.y = float(x), float(y)
        return self._run(self.pick_cli, goal)

    def place(self, location="bin"):
        goal = Place.Goal()
        goal.location = location
        return self._run(self.place_cli, goal)


def main():
    rclpy.init()
    node = ArmClient()
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    try:
        if args and args[0] == "pick":
            x, y = float(args[1]), float(args[2])
            frame = args[3] if len(args) > 3 else "base_link"
            ok, msg = node.pick(x, y, frame)
        elif args and args[0] == "place":
            ok, msg = node.place(args[1] if len(args) > 1 else "bin")
        else:
            print(__doc__)
            return
        print(("✅ " if ok else "❌ ") + msg)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
