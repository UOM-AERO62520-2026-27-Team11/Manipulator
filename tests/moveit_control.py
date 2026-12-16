#!/usr/bin/env python3
"""
Control MoveIt2 from code (myCobot 280)
How it works: send a goal to the /move_action action server of the move_group node;
MoveIt does the planning (collision avoidance, joint limits) + execution (sends to arm_group_controller).

Requires this to be running:
    ros2 launch mycobot_280_moveit2 demo.launch.py
"""
import math

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints, JointConstraint, PositionConstraint,
    OrientationConstraint, MoveItErrorCodes,
)
from moveit_msgs.srv import GetPositionFK
from shape_msgs.msg import SolidPrimitive

GROUP = "arm_group"          # planning group name in the SRDF
BASE_FRAME = "g_base"        # base frame
EE_LINK = "joint6_flange"    # end flange
JOINTS = [
    "joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3",
    "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6",
]


class MyCobotMoveIt(Node):
    def __init__(self):
        super().__init__("mycobot_moveit_control")
        self.client = ActionClient(self, MoveGroup, "move_action")
        self.fk_cli = self.create_client(GetPositionFK, "compute_fk")
        self.get_logger().info("Waiting for move_group to start...")
        self.client.wait_for_server()
        self.fk_cli.wait_for_service()
        self.get_logger().info("Connected to move_group")

    # ---------- Common: send the goal and wait for the result ----------
    def _send(self, goal_constraints, speed=0.3):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = GROUP
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = speed       # speed scale 0~1
        req.max_acceleration_scaling_factor = speed
        req.goal_constraints = [goal_constraints]
        goal.planning_options.plan_only = False       # False = execute right after planning
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 3

        send_future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if not handle.accepted:
            self.get_logger().error("Goal rejected")
            return False
        res_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future)
        code = res_future.result().result.error_code.val
        ok = code == MoveItErrorCodes.SUCCESS
        self.get_logger().info("Motion done" if ok else f"FAILED, error code {code}")
        return ok

    # ---------- Method 1: joint-space goal (unit: degrees) ----------
    def move_joints(self, angles_deg, speed=0.3):
        self.get_logger().info(f"Joint goal (deg): {angles_deg}")
        c = Constraints()
        for name, deg in zip(JOINTS, angles_deg):
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = math.radians(deg)
            jc.tolerance_above = jc.tolerance_below = 0.01
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        return self._send(c, speed)

    # ---------- Method 2: Cartesian pose goal (unit: meters + quaternion) ----------
    def move_pose(self, x, y, z, qx, qy, qz, qw, speed=0.3, pos_tol=0.005, ori_tol=0.05):
        self.get_logger().info(f"Pose goal: xyz=({x:.3f},{y:.3f},{z:.3f})")
        c = Constraints()

        pc = PositionConstraint()
        pc.header.frame_id = BASE_FRAME
        pc.link_name = EE_LINK
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol])
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.w = 1.0
        pc.constraint_region.primitives.append(sphere)
        pc.constraint_region.primitive_poses.append(p)
        pc.weight = 1.0
        c.position_constraints.append(pc)

        oc = OrientationConstraint()
        oc.header.frame_id = BASE_FRAME
        oc.link_name = EE_LINK
        oc.orientation.x, oc.orientation.y = qx, qy
        oc.orientation.z, oc.orientation.w = qz, qw
        oc.absolute_x_axis_tolerance = ori_tol
        oc.absolute_y_axis_tolerance = ori_tol
        oc.absolute_z_axis_tolerance = ori_tol
        oc.weight = 1.0
        c.orientation_constraints.append(oc)
        return self._send(c, speed)

    # ---------- Helper: forward kinematics, the end pose for a set of joint angles ----------
    def fk(self, angles_deg) -> PoseStamped:
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [EE_LINK]
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [math.radians(a) for a in angles_deg]
        fut = self.fk_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result().pose_stamped[0]


def main():
    rclpy.init()
    bot = MyCobotMoveIt()

    # 1) back to zero
    bot.move_joints([0, 0, 0, 0, 0, 0])

    # 2) joint-space moves
    bot.move_joints([30, -30, -30, 0, 0, 0])
    bot.move_joints([-30, -20, -40, 10, 0, 0])

    # 3) Cartesian pose move: first use FK to compute a pose that is surely reachable, then let MoveIt get there with IK
    target = bot.fk([0, -20, -50, -20, 0, 0]).pose
    p, q = target.position, target.orientation
    bot.get_logger().info(f"FK result: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}")
    bot.move_pose(p.x, p.y, p.z, q.x, q.y, q.z, q.w)

    # from this pose, move the end 3 cm down (keeping the orientation)
    bot.move_pose(p.x, p.y, p.z - 0.03, q.x, q.y, q.z, q.w)

    # 4) back to zero
    bot.move_joints([0, 0, 0, 0, 0, 0])

    bot.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
