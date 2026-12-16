#!/usr/bin/env python3
"""
arm_task_server：机械臂任务服务（给导航 / 上层状态机调用）

提供两个 Action（长任务，有反馈、可取消）：
  pick   (arm_task_interfaces/action/Pick)  ：抓取地面上的物体，收到搬运姿态
  place  (arm_task_interfaces/action/Place) ：移到放置位（例如垃圾桶上方），张开夹爪，收回搬运姿态

一次只执行一个任务；忙的时候新目标会被拒绝。
真正的运动逻辑在 pick_core.py（和 ~/tests/pick_and_hold.py 同一套，已在真机验证）。
接口说明见 docs/INTERFACES.md。
"""
import math
import threading

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
import tf2_geometry_msgs  # noqa: F401  注册 PointStamped 的 TF 转换
from tf2_ros import Buffer, TransformListener

from arm_task_interfaces.action import Pick, Place
from arm_task import pick_core
from arm_task.grasp_math import target_to_polar, check_reachable


class Cancelled(Exception):
    pass


class ArmTaskServer(Node):
    def __init__(self):
        super().__init__("arm_task_server")
        # ---- 参数：pick_core 的标定参数（小写名字，对应 pick_core 里的大写常量）----
        overrides = {}
        for key in pick_core.CONFIGURABLE:
            default = getattr(pick_core, key)
            overrides[key] = self.declare_parameter("pick." + key.lower(), float(default)).value
        overrides["CARRY_POSE"] = list(self.declare_parameter(
            "pick.carry_pose", [float(v) for v in pick_core.CARRY_POSE]).value)
        overrides["GRIPPER_BOX"] = list(self.declare_parameter(
            "pick.gripper_box", [float(v) for v in pick_core.GRIPPER_BOX]).value)
        pick_core.configure(overrides)   # 超出范围会直接报错退出

        self.base_frame = pick_core.BASE_FRAME
        self.max_reach = self.declare_parameter("max_reach", 0.24).value
        self.tf_timeout = self.declare_parameter("tf_timeout", 0.5).value
        # 放置位：名字 → 6 个关节角（度）
        self.place_names = list(self.declare_parameter("place_names", ["bin"]).value)
        self.place_poses = {}
        for name in self.place_names:
            pose = list(self.declare_parameter(f"place_poses.{name}", [0.0] * 6).value)
            if len(pose) != 6:
                raise ValueError(f"place_poses.{name} 需要 6 个关节角（度）")
            self.place_poses[name] = pose

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.busy = threading.Lock()
        cb = ReentrantCallbackGroup()
        ActionServer(self, Pick, "pick", self.execute_pick, goal_callback=self.on_goal,
                     cancel_callback=self.on_cancel, callback_group=cb)
        ActionServer(self, Place, "place", self.execute_place, goal_callback=self.on_goal,
                     cancel_callback=self.on_cancel, callback_group=cb)
        self.get_logger().info(f"arm_task_server 就绪：pick / place（放置位: {self.place_names}）")

    # ---------- 通用 ----------
    def on_goal(self, _goal):
        if self.busy.locked():
            self.get_logger().warn("正在执行其他任务，拒绝新目标")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(self, _handle):
        self.get_logger().info("收到取消请求，会在当前阶段结束后停止")
        return CancelResponse.ACCEPT

    def make_stage_cb(self, goal_handle, feedback_type):
        def stage(name):
            if goal_handle.is_cancel_requested:
                raise Cancelled()
            fb = feedback_type.Feedback()
            fb.stage = name
            goal_handle.publish_feedback(fb)
            self.get_logger().info(f"阶段: {name}")
        return stage

    def finish(self, goal_handle, result_type, ok, msg):
        result = result_type.Result()
        result.success, result.message = ok, msg
        if ok:
            goal_handle.succeed()
        elif goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.abort()
        # rclpy 不允许同一行代码交替使用不同日志级别，所以分开写
        if ok:
            self.get_logger().info(msg)
        else:
            self.get_logger().error(msg)
        return result

    def to_base(self, point_stamped):
        """把目标点转换到 g_base 坐标系"""
        if point_stamped.header.frame_id in ("", self.base_frame):
            return point_stamped.point
        return self.tf_buffer.transform(point_stamped, self.base_frame,
                                        timeout=Duration(seconds=self.tf_timeout)).point

    # ---------- pick ----------
    def execute_pick(self, goal_handle):
        with self.busy:
            stage = self.make_stage_cb(goal_handle, Pick)
            try:
                p = self.to_base(goal_handle.request.target)
            except Exception as e:
                return self.finish(goal_handle, Pick, False, f"TF 转换失败: {e}")
            dist, ang = target_to_polar(p.x, p.y)
            ok, msg = check_reachable(dist, ang, max_distance=self.max_reach)
            if not ok:
                return self.finish(goal_handle, Pick, False, msg)
            self.get_logger().info(f"抓取目标: 距离 {dist:.3f} m，方向 {math.degrees(ang):.1f}°")
            worker = None
            try:
                worker = pick_core.FloorPick(dist, math.degrees(ang))
                done = worker.run(confirm=False, stage_cb=stage)
                return self.finish(goal_handle, Pick, bool(done),
                                   "抓取完成，已收到搬运姿态" if done else "抓取失败（看上面的日志）")
            except Cancelled:
                return self.finish(goal_handle, Pick, False, "已取消")
            except Exception as e:
                return self.finish(goal_handle, Pick, False, f"抓取出错: {e}")
            finally:
                if worker:
                    worker.destroy_node()

    # ---------- place ----------
    def execute_place(self, goal_handle):
        with self.busy:
            stage = self.make_stage_cb(goal_handle, Place)
            name = goal_handle.request.location or "bin"
            if name not in self.place_poses:
                return self.finish(goal_handle, Place, False, f"未知放置位 '{name}'，可选: {self.place_names}")
            drop = self.place_poses[name]
            worker = None
            try:
                worker = pick_core.FloorPick(0.20, 0.0)   # 只用它的运动工具，目标值无关
                worker.add_floor()
                worker.set_gripper_box(True)
                stage("moving_to_drop")
                if not worker.is_valid(drop):
                    return self.finish(goal_handle, Place, False, f"放置位 {name}={drop} 会碰撞，请检查参数")
                if not worker.move_joints(drop, pick_core.HOLD_SPEED):
                    return self.finish(goal_handle, Place, False, "去放置位的路径规划失败")
                stage("opening_gripper")
                worker.gripper(close=False)
                stage("stowing")
                cur = worker.current_joints()
                carry = worker.safe_carry_pose(cur[5] if cur else 0.0)
                if carry is None or not worker.move_joints(carry, pick_core.SPEED):
                    return self.finish(goal_handle, Place, False, "已放下，但收回搬运姿态失败")
                return self.finish(goal_handle, Place, True, f"已放到 {name}，已收回搬运姿态")
            except Cancelled:
                return self.finish(goal_handle, Place, False, "已取消")
            except Exception as e:
                return self.finish(goal_handle, Place, False, f"放置出错: {e}")
            finally:
                if worker:
                    worker.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ArmTaskServer()
    # 用自己的多线程 executor（不是全局 executor）：
    # pick_core 里的工作节点会用全局 executor 做 spin_until_future_complete，两者互不干扰
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
