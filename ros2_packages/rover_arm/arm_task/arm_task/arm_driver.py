#!/usr/bin/env python3
"""
arm_driver：机械臂硬件桥（唯一一个占用串口的节点）

职责（只做这一件事）：
  - 订阅 joint_states（MoveIt 的虚拟控制器发布），把 6 个关节角通过串口发给 myCobot 280 Pi
  - 订阅 gripper_cmd（0 = 张开，1 = 闭合），用"不堵转"的方式控制自适应夹爪

接口说明见 docs/INTERFACES.md。参数见 config/arm_params.yaml。
fake_hardware:=true 时不打开串口，只打印日志（没有真机时测试用）。
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32

from arm_task.grasp_math import gripper_hold_target, require_range

JOINT_ORDER = [
    "joint2_to_joint1", "joint3_to_joint2", "joint4_to_joint3",
    "joint5_to_joint4", "joint6_to_joint5", "joint6output_to_joint6",
]
GRIPPER_TYPE = 1  # 1 = 自适应夹爪


class FakeMyCobot:
    """没有真机时的替身：记录指令，不碰串口"""
    def __init__(self, logger):
        self.log = logger
        self.value = 100

    def set_fresh_mode(self, m): pass
    def get_HTS_gripper_torque(self): return -1
    def set_HTS_gripper_torque(self, t): pass
    def send_angles(self, angles, speed): self.log.debug(f"[fake] send_angles {angles}")
    def set_gripper_state(self, flag, speed, t):
        self.value = 40 if flag else 100
        self.log.info(f"[fake] set_gripper_state({flag})")
    def set_gripper_value(self, v, speed, t): self.log.info(f"[fake] set_gripper_value({v})")
    def get_gripper_value(self, t): return self.value


class ArmDriver(Node):
    def __init__(self):
        super().__init__("arm_driver")
        # ---- 参数（带范围校验）----
        p = self.declare_parameter
        self.fake = p("fake_hardware", False).value
        port = p("port", "/dev/ttyAMA0").value
        baud = p("baud", 1000000).value
        self.speed = require_range("joint_speed", p("joint_speed", 50).value, 1, 100)
        self.send_period = require_range("send_period", p("send_period", 0.05).value, 0.02, 1.0)
        self.g_speed = require_range("gripper_speed", p("gripper_speed", 70).value, 1, 100)
        torque = require_range("gripper_torque", p("gripper_torque", 900).value, 150, 980)
        self.squeeze = require_range("gripper_squeeze", p("gripper_squeeze", 5).value, 0, 30)
        self.contact_wait = require_range("gripper_contact_wait", p("gripper_contact_wait", 1.2).value, 0.3, 3.5)
        self.keep_period = require_range("gripper_keep_period", p("gripper_keep_period", 2.0).value, 0.5, 10.0)

        # ---- 硬件 ----
        if self.fake:
            self.mc = FakeMyCobot(self.get_logger())
            self.get_logger().warn("fake_hardware=true：不连接真机，只打印指令")
        else:
            from pymycobot import MyCobot280   # 只有真机模式才导入
            self.mc = MyCobot280(port, baud)
            time.sleep(0.05)
        self.mc.set_fresh_mode(1)
        try:
            old = self.mc.get_HTS_gripper_torque()
            self.mc.set_HTS_gripper_torque(torque)
            self.get_logger().info(f"夹爪力矩: {old} → {torque}")
        except Exception as e:  # 有的固件不支持，继续运行
            self.get_logger().warn(f"设置夹爪力矩失败（继续运行）: {e}")

        # ---- 接口（QoS 说明见 docs/INTERFACES.md）----
        # joint_states：流式数据，只要最新的 → keep last 1
        self.create_subscription(JointState, "joint_states", self.on_joint_states,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                            history=HistoryPolicy.KEEP_LAST))
        # gripper_cmd：指令不能丢 → reliable，keep last 10
        self.create_subscription(Int32, "gripper_cmd", self.on_gripper_cmd,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.VOLATILE))

        self.last_sent = None
        self.last_time = 0.0
        self.gripper_closed = False
        self.t_cmd = 0.0
        self.open_value = None
        self.hold_target = None
        self.last_keep = 0.0
        self.create_timer(0.2, self.gripper_tick)
        self.get_logger().info(f"arm_driver 就绪（{'fake' if self.fake else f'{port} @ {baud}'}）")

    # ---------- 关节同步 ----------
    def on_joint_states(self, msg: JointState):
        now = time.time()
        if now - self.last_time < self.send_period:
            return
        d = dict(zip(msg.name, msg.position))
        if not all(j in d for j in JOINT_ORDER):
            return  # 不是机械臂的 joint_states（例如车轮），忽略
        angles = [round(math.degrees(d[j]), 2) for j in JOINT_ORDER]
        if self.last_sent and max(abs(a - b) for a, b in zip(angles, self.last_sent)) < 0.3:
            return
        self.mc.send_angles(angles, self.speed)
        self.last_sent = angles
        self.last_time = now
        self.get_logger().debug(f"send_angles: {angles}")

    # ---------- 夹爪（不堵转） ----------
    def on_gripper_cmd(self, msg: Int32):
        flag = 1 if msg.data else 0
        self.gripper_closed = bool(flag)
        self.hold_target = None
        self.t_cmd = time.time()
        if not flag:
            self.open_value = None
        self.mc.set_gripper_state(flag, self.g_speed, GRIPPER_TYPE)
        self.get_logger().info("夹爪：" + ("闭合" if flag else "张开"))

    def gripper_tick(self):
        now = time.time()
        if not self.gripper_closed:
            if self.open_value is None and self.t_cmd and now - self.t_cmd > 1.5:
                self.open_value = self.mc.get_gripper_value(GRIPPER_TYPE)
            return
        if self.hold_target is None:
            if now - self.t_cmd < self.contact_wait:
                return
            contact = self.mc.get_gripper_value(GRIPPER_TYPE)
            if contact is None or contact < 0:
                return
            self.hold_target = gripper_hold_target(self.open_value, contact, self.squeeze)
            self.mc.set_gripper_value(self.hold_target, self.g_speed, GRIPPER_TYPE)
            self.last_keep = now
            self.get_logger().info(f"夹爪碰到物体 {contact} → 保持目标 {self.hold_target}（不堵转）")
        elif now - self.last_keep >= self.keep_period:
            self.mc.set_gripper_value(self.hold_target, self.g_speed, GRIPPER_TYPE)
            self.last_keep = now


def main(args=None):
    rclpy.init(args=args)
    node = ArmDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
