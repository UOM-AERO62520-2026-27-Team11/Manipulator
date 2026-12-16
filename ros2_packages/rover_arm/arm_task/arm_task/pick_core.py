#!/usr/bin/env python3
"""
抓取任务：抓取放在地面上（和机械臂底座同一平面）的物体，
然后收到【右侧、夹爪朝上】的搬运姿态：力臂短、抗车体晃动，不挡前方相机，
后方 NUC 区域（水平线以下）作为禁区，所有规划都会避开。

需要先运行：
    Terminal 1: ros2 launch mycobot_280_moveit2 demo.launch.py
    Terminal 2: python3 sync_real_pi.py        （真机 + 夹爪，一直挂着）
    Terminal 3: python3 pick_and_hold.py                 ← 正常抓取
           或: python3 pick_and_hold.py --calibrate      ← 高度校准模式（第一次建议先跑）

流程：
    1. 关节运动到物体正上方（预抓取点），夹爪竖直朝下
    2. 张开夹爪（如果上一次的物体还夹着，会放在这里）
    3. 【暂停确认】按回车继续
    4. 笛卡尔【直线】竖直下降到抓取高度（不会走弧线蹭地）
    5. 闭合夹爪
    6. 笛卡尔【直线】竖直抬起
    7. 收到搬运姿态 [90, 90, 90, -90, 0, J6]：手臂折到右侧，夹爪竖直朝上，
       物体在底座右边约 18cm、离车面约 15cm，力臂约 0.25m（全 0° 时约 0.43m）
夹爪的保持夹紧由 sync_real_pi.py 负责（和 gripper_test.py 同样的不堵转方法）。

夹爪 + 物体会作为一个碰撞盒附着在法兰上，MoveIt 规划时会避免它撞到手臂自身和地面。
"""
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK, GetCartesianPath, ApplyPlanningScene, GetStateValidity
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Int32
from sensor_msgs.msg import JointState

from arm_task.moveit_client import MyCobotMoveIt, GROUP, BASE_FRAME, EE_LINK, JOINTS

# ======================= 参数（根据实测修改） =======================
TARGET_DISTANCE = 0.20    # 物体离【底座中心】多远（米）
TARGET_ANGLE_DEG = 0      # 物体在哪个方向：0 = 正前方，+90 = 左边，-90 = 右边（俯视逆时针为正）
                          # 也可以命令行指定：python3 pick_and_hold.py 0.20 30
FLANGE_Z_AT_FLOOR = 0.100  # ⭐ 张开的指尖"刚好碰到地面"时，法兰在 MoveIt 里的高度（米）
                          #    初始值来自之前的实测；用 --calibrate 模式可以精确测出来
GRASP_CLEARANCE = 0.015   # 抓取时指尖离地面留多少空隙（米），防止蹭地
APPROACH = 0.08           # 预抓取点比抓取点高多少（米）
CLAW_YAW_OFFSET_DEG = -135  # 夹爪安装角补偿：由真机验证的"J1=0 时 J6=+45° 爪子与手臂平行"换算而来
                            # 若爪子连线和半径方向差 90°，改成 -45
SPEED = 0.2               # 大范围运动速度比例 0~1
HOLD_SPEED = 0.15         # 抓着物体去搬运姿态的速度（慢一点，物体不容易甩）
CARRY_POSE = [0, 0, 90, -90, 0]  # 搬运姿态 J1~J5（度）：折到【右侧】、夹爪竖直朝上
                          #   J1=90 → 右侧；改成 -90 → 左侧。仿真搜索得出（含 NUC 禁区 + 夹爪碰撞检查）
NUC_ZONE_TOP = 0.13       # ⭐ 后方禁区的高度（米，从车面算）= "水平线"，默认取 J2 肩关节高度
NUC_ZONE_FRONT_X = -0.08  # 禁区从底座中心往后多远开始（米）。量一下 NUC 前沿到底座中心的距离填进来
                          #   （太靠近 0 会让正左/正右的抓取也被判为碰撞）
GRIPPER_BOX = (0.09, 0.09, 0.09)  # 夹爪碰撞盒 宽, 宽, 长（米），沿法兰轴向外伸出
LINE_SPEED = 0.1          # 直线下降/抬起的速度比例（慢一点更安全）
ARM_LATERAL_OFFSET = 0.065  # 280 手臂平面相对底座中心的侧向偏移（URDF 数据，不用改）
J1_LIMIT_DEG = 168          # J1 限位
# ===================================================================

# 允许被 ROS 参数（config/arm_params.yaml）覆盖的参数名 → 允许范围
CONFIGURABLE = {
    "FLANGE_Z_AT_FLOOR": (0.03, 0.20), "GRASP_CLEARANCE": (0.0, 0.05), "APPROACH": (0.03, 0.15),
    "CLAW_YAW_OFFSET_DEG": (-180.0, 180.0), "SPEED": (0.05, 1.0), "HOLD_SPEED": (0.05, 1.0),
    "LINE_SPEED": (0.02, 0.5), "NUC_ZONE_TOP": (0.0, 0.4), "NUC_ZONE_FRONT_X": (-0.5, 0.0),
}


def configure(params: dict):
    """用外部参数覆盖本模块的默认参数（带范围校验）。CARRY_POSE / GRIPPER_BOX 单独处理。"""
    g = globals()
    for key, value in params.items():
        if key in CONFIGURABLE:
            lo, hi = CONFIGURABLE[key]
            if not lo <= value <= hi:
                raise ValueError(f"参数 {key}={value} 超出允许范围 [{lo}, {hi}]")
            g[key] = value
        elif key == "CARRY_POSE":
            if len(value) != 5:
                raise ValueError("CARRY_POSE 需要 5 个数（J1~J5，度）")
            g[key] = [float(v) for v in value]
        elif key == "GRIPPER_BOX":
            g[key] = tuple(float(v) for v in value)
        else:
            raise KeyError(f"未知参数 {key}")


def quat_down(yaw):
    """夹爪竖直朝下（绕 X 转 180°）后再绕竖直轴转 yaw，返回 (x, y, z, w)"""
    return (math.cos(yaw / 2), math.sin(yaw / 2), 0.0, 0.0)


class FloorPick(MyCobotMoveIt):
    def __init__(self, distance=TARGET_DISTANCE, angle_deg=TARGET_ANGLE_DEG):
        super().__init__()
        self.ik_cli = self.create_client(GetPositionIK, "compute_ik")
        self.cart_cli = self.create_client(GetCartesianPath, "compute_cartesian_path")
        self.scene_cli = self.create_client(ApplyPlanningScene, "apply_planning_scene")
        self.valid_cli = self.create_client(GetStateValidity, "check_state_validity")
        self.exec_cli = ActionClient(self, ExecuteTrajectory, "execute_trajectory")
        self.gripper_pub = self.create_publisher(Int32, "gripper_cmd", 10)
        for c in (self.ik_cli, self.cart_cli, self.scene_cli, self.valid_cli):
            c.wait_for_service()
        self.exec_cli.wait_for_server()

        # 目标点：以【底座中心】为原点的极坐标（距离 + 方向）
        if distance <= ARM_LATERAL_OFFSET + 0.02:
            raise ValueError(f"距离 {distance} 太近，必须大于 {ARM_LATERAL_OFFSET + 0.02:.3f} 米")
        angle_deg = (angle_deg + 180) % 360 - 180   # 统一到 -180 ~ 180
        j1_need = angle_deg + math.degrees(math.asin(ARM_LATERAL_OFFSET / distance))
        if not -J1_LIMIT_DEG <= j1_need <= J1_LIMIT_DEG:
            raise ValueError(f"方向 {angle_deg:.0f}° 需要 J1 转 {j1_need:.1f}°，超出 ±{J1_LIMIT_DEG}° 限位"
                             f"（左后方约 150°~180° 够不到）")
        self.dist = distance
        self.theta = math.radians(angle_deg)
        self.x = distance * math.cos(self.theta)
        self.y = distance * math.sin(self.theta)
        # 手臂平面相对底座中心偏了 6.5cm，所以 J1 要多转一点才能让末端落在这条半径上
        self.j1_guess = math.degrees(self.theta + math.asin(ARM_LATERAL_OFFSET / distance))
        self.q = None  # 夹爪姿态，在 go_above() 里选定

    def claw_quat(self, claw_angle):
        """让两个爪子的连线指向 claw_angle 方向（俯视角度，弧度）时的末端姿态"""
        return quat_down(claw_angle + math.radians(CLAW_YAW_OFFSET_DEG))

    # ---------------- 夹爪 ----------------
    def gripper(self, close: bool, wait=2.5):
        t0 = time.time()
        while self.gripper_pub.get_subscription_count() == 0:  # 等 sync_real_pi.py 连上，防止丢消息
            if time.time() - t0 > 5.0:
                self.get_logger().error("❌ 没有找到 /gripper_cmd 的订阅者，sync_real_pi.py 在运行吗？")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        time.sleep(0.3)
        self.gripper_pub.publish(Int32(data=1 if close else 0))
        self.get_logger().info("夹爪 → " + ("闭合 ✊" if close else "张开 ✋"))
        time.sleep(wait)
        return True

    # ---------------- 场景：地面 ----------------
    def add_floor(self):
        """地面 + 后方 NUC 禁区（水平线以下），所有规划都会避开"""
        def box(obj_id, size, x, z):
            obj = CollisionObject()
            obj.header.frame_id = BASE_FRAME
            obj.id = obj_id
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
            p = Pose()
            p.position.x, p.position.z = float(x), float(z)
            p.orientation.w = 1.0
            obj.primitive_poses.append(p)
            obj.operation = CollisionObject.ADD
            return obj
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects.append(box("floor", (1.0, 1.0, 0.02), 0.0, -0.011))
        # NUC 禁区：从 x = NUC_ZONE_FRONT_X 往后 0.5m，左右各 0.5m，从车面到 NUC_ZONE_TOP
        scene.world.collision_objects.append(
            box("nuc_zone", (0.5, 1.0, NUC_ZONE_TOP), NUC_ZONE_FRONT_X - 0.25, NUC_ZONE_TOP / 2))
        fut = self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, fut)

    # ---------------- 场景：把夹爪作为碰撞盒附着到法兰上 ----------------
    def set_gripper_box(self, attach=True):
        # MoveIt 的模型里没有夹爪。不告诉它的话，折叠到搬运姿态时夹爪可能撞到手臂自己
        a = AttachedCollisionObject()
        a.link_name = EE_LINK
        a.touch_links = [EE_LINK, "joint6"]      # 夹爪本来就装在这两个连杆上，不算碰撞
        a.object.header.frame_id = EE_LINK
        a.object.id = "gripper_box"
        if attach:
            w1, w2, length = GRIPPER_BOX
            a.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[w1, w2, length]))
            p = Pose()
            p.position.z = length / 2 + 0.005    # 从法兰面往外伸
            p.orientation.w = 1.0
            a.object.primitive_poses.append(p)
            a.object.operation = CollisionObject.ADD
        else:
            a.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(a)
        if not attach:
            # 附着物体移除后会变成世界里的物体，也一起删掉
            scene.world.collision_objects.append(
                CollisionObject(id="gripper_box", operation=CollisionObject.REMOVE))
        fut = self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, fut)

    # ---------------- 搬运姿态：找一个不碰撞的 J6 ----------------
    def is_valid(self, joints_deg):
        req = GetStateValidity.Request()
        req.group_name = GROUP
        req.robot_state.is_diff = True             # 带上附着的夹爪碰撞盒
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [math.radians(a) for a in joints_deg]
        fut = self.valid_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result().valid

    def current_joints(self):
        """读取机械臂当前关节角（度）"""
        self._js = None
        sub = self.create_subscription(JointState, "joint_states", lambda m: setattr(self, "_js", m), 10)
        t0 = time.time()
        while self._js is None and time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.destroy_subscription(sub)
        if self._js is None:
            return None
        d = dict(zip(self._js.name, self._js.position))
        return [math.degrees(d[j]) for j in JOINTS]

    def safe_carry_pose(self, j6_now):
        """搬运姿态的 J6：从当前角度开始按 0, ±15, ±30… 试，选第一个夹爪不会撞手臂的"""
        for d in sorted(range(-180, 181, 15), key=abs):
            j6 = j6_now + d
            if -165 <= j6 <= 165:
                pose = CARRY_POSE + [round(j6, 2)]
                if self.is_valid(pose):
                    return pose
        return None

    # ---------------- 工具：构造末端位姿 ----------------
    def pose_at(self, z):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(self.x), float(self.y), float(z)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(v) for v in self.q]
        return p

    # ---------------- 逆运动学（带种子） ----------------
    def ik(self, z, seed_deg):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = GROUP
        r.ik_link_name = EE_LINK
        r.avoid_collisions = True
        r.timeout.sec = 1
        r.robot_state.joint_state.name = JOINTS
        r.robot_state.joint_state.position = [math.radians(a) for a in seed_deg]
        r.pose_stamped = PoseStamped(pose=self.pose_at(z))
        r.pose_stamped.header.frame_id = BASE_FRAME
        fut = self.ik_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
        return [round(math.degrees(js[j]), 2) for j in JOINTS]

    # ---------------- 笛卡尔直线运动：从当前位置竖直移动到高度 z ----------------
    def line_to(self, z, speed=None):
        speed = LINE_SPEED if speed is None else speed   # 运行时读取，configure() 修改后也生效
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.group_name = GROUP
        req.link_name = EE_LINK
        req.start_state.is_diff = True          # 从当前状态开始
        req.waypoints = [self.pose_at(z)]
        req.max_step = 0.005                    # 每 5mm 插一个点 → 保证走直线
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = speed
        fut = self.cart_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res.fraction < 0.99:
            self.get_logger().error(f"❌ 直线路径只规划出 {res.fraction * 100:.0f}%，目标高度 z={z:.3f} 可能够不到")
            return False

        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        send = self.exec_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error("❌ 轨迹执行被拒绝")
            return False
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done)
        ok = done.result().result.error_code.val == MoveItErrorCodes.SUCCESS
        self.get_logger().info(f"{'✅' if ok else '❌'} 直线运动到 z={z:.3f}")
        return ok

    # ---------------- 到预抓取点（关节运动） ----------------
    def go_above(self, z_pre):
        # 爪子连线要沿着"底座中心 → 目标"这条半径。一条线有两个朝向（θ 和 θ+180°），
        # 两个都试，选 J6 转得少的那个，避免 J6 超限或绕远路
        seed = [self.j1_guess, -30, -60, 0, 0, 0]     # 肘部朝上的参考姿态
        best = None
        for claw in (self.theta, self.theta + math.pi):
            self.q = self.claw_quat(claw)
            sol = self.ik(z_pre, seed)
            if sol and (best is None or abs(sol[5]) < abs(best[1][5])):
                best = (self.q, sol)
        if best is None:
            self.get_logger().error("❌ 预抓取点 IK 无解：目标太远/太近，或者在后方 NUC 禁区里")
            return False
        self.q, pre = best
        self.last_pre = pre
        self.get_logger().info(f"预抓取关节角: {pre}")
        if not self.is_valid(pre):
            self.get_logger().error("❌ 预抓取姿态会碰撞（多半是目标在后方 NUC 禁区里，或离底座太近），不移动")
            return False
        return self.move_joints(pre, SPEED)

    # ================= 正常抓取 =================
    def run(self, confirm=True, stage_cb=None):
        stage = stage_cb or (lambda name: None)
        z_grasp = FLANGE_Z_AT_FLOOR + GRASP_CLEARANCE
        z_pre = z_grasp + APPROACH
        self.get_logger().info(
            f"目标: 距底座中心 {self.dist * 100:.0f}cm, 方向 {math.degrees(self.theta):.0f}° "
            f"→ (x={self.x:.3f}, y={self.y:.3f}) | 抓取法兰高度 {z_grasp:.3f}")

        self.add_floor()
        self.set_gripper_box(True)
        stage("moving_above")
        if not self.go_above(z_pre):              # 1. 到正上方
            return False
        stage("opening_gripper")
        if not self.gripper(close=False):        # 2. 张开（在目标上方张开，上次夹着的东西不会掉到车上）
            return False
        if confirm:                               # 3. 确认
            input("👀 夹爪应在物体正上方、已张开、方向正确。按回车开始下降（Ctrl+C 取消）...")
        stage("descending")
        if not self.line_to(z_grasp):             # 4. 直线下降
            return False
        stage("closing_gripper")
        self.gripper(close=True, wait=3.0)        # 5. 抓取（多等一会儿，让夹爪夹实）
        stage("lifting")
        if not self.line_to(z_pre):               # 6. 直线慢速抬起
            return False
        # 7. 收到右侧搬运姿态（MoveIt 规划路径，会避开地面、NUC 禁区和手臂自身）
        stage("stowing")
        cur = self.current_joints()
        carry = self.safe_carry_pose(cur[5] if cur else 0.0)
        if carry is None:
            self.get_logger().error("❌ 搬运姿态在任何 J6 角度都会碰撞，请检查 CARRY_POSE / NUC_ZONE")
            return False
        self.get_logger().info(f"搬运姿态: {carry}（右侧、夹爪朝上）")
        if not self.move_joints(carry, HOLD_SPEED):
            self.get_logger().error("❌ 去搬运姿态的路径规划失败，停在抬起位置")
            return False
        self.get_logger().info("🎉 完成：已抓着物体收到搬运姿态")
        return True

    # ================= 高度校准模式 =================
    def calibrate(self):
        z = FLANGE_Z_AT_FLOOR + 0.05             # 从预计地面上方 5cm 开始
        z_min = FLANGE_Z_AT_FLOOR - 0.03         # 安全下限
        print("\n====== 高度校准模式 ======")
        print("请先把物体拿开，只留空地面。夹爪会张开并移到正前方。")
        self.add_floor()
        self.set_gripper_box(False)              # 校准时指尖要碰地，不能带碰撞盒
        if not self.go_above(z) or not self.gripper(close=False):
            return
        print("\n操作：回车 = 下降 5mm | u = 上升 5mm | q = 结束")
        print("当【张开的指尖刚好碰到地面】时，输入 q。\n")
        while True:
            cmd = input(f"当前法兰高度 z = {z:.3f}  > ").strip().lower()
            if cmd == "q":
                break
            nz = z + 0.005 if cmd == "u" else z - 0.005
            if nz < z_min:
                print(f"⚠️ 已到安全下限 {z_min:.3f}，不再下降")
                continue
            if self.line_to(nz, speed=0.1):
                z = nz
        print(f"\n✅ 校准结果：请把文件开头改成  FLANGE_Z_AT_FLOOR = {z:.3f}")
        self.line_to(z + 0.05)                   # 抬起离开地面


def main():
    # 命令行可选：python3 pick_and_hold.py [距离米] [角度度]，例如 0.20 30
    nums = [float(a) for a in sys.argv[1:] if not a.startswith("--")]
    dist = nums[0] if len(nums) > 0 else TARGET_DISTANCE
    angle = nums[1] if len(nums) > 1 else TARGET_ANGLE_DEG
    rclpy.init()
    try:
        node = FloorPick(dist, angle)
    except ValueError as e:
        print(f"❌ {e}")
        rclpy.try_shutdown()
        return
    try:
        if "--calibrate" in sys.argv:
            node.calibrate()
        else:
            node.run(confirm="--no-confirm" not in sys.argv)
    except KeyboardInterrupt:
        node.get_logger().warn("已取消")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
