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

from moveit_control import MyCobotMoveIt, GROUP, BASE_FRAME, EE_LINK, JOINTS

# ======================= Parameters (change based on measurements) =======================
TARGET_DISTANCE = 0.20    # distance of the object from the [base center] (meters)
TARGET_ANGLE_DEG = 0      # direction of the object: 0 = straight ahead, +90 = left, -90 = right (counter-clockwise positive, seen from above)
                          # can also be given on the command line: python3 pick_and_hold.py 0.20 30
FLANGE_Z_AT_FLOOR = 0.100  # flange height in MoveIt (meters) when the open fingertips "just touch the floor"
                          #    initial value from earlier measurements; measure it precisely with --calibrate mode
GRASP_CLEARANCE = 0.015   # gap between fingertips and floor when grasping (meters), to avoid scraping the floor
APPROACH = 0.08           # how much higher the pre-grasp point is than the grasp point (meters)
CLAW_YAW_OFFSET_DEG = -135  # gripper mounting angle offset: derived from the real-arm check "with J1=0, J6=+45 deg the fingers are parallel to the arm"
                            # if the line between the fingers is 90 deg off the radius direction, change to -45
SPEED = 0.2               # speed scale for large moves 0~1
HOLD_SPEED = 0.15         # speed when carrying the object to the carry pose (slower, so the object does not swing)
CARRY_POSE = [0, 0, 90, -90, 0]  # carry pose J1~J5 (degrees): folded to the [right], gripper pointing straight up
                          #   J1=90 -> right side; change to -90 -> left side. Found by simulation search (with NUC zone + gripper collision check)
NUC_ZONE_TOP = 0.13       # height of the rear no-go zone (meters, from the rover deck) = the "horizontal line", default is the J2 shoulder height
NUC_ZONE_FRONT_X = -0.08  # how far behind the base center the no-go zone starts (meters). Measure the distance from the NUC front edge to the base center
                          #   (too close to 0 makes picks straight left/right count as collisions too)
GRIPPER_BOX = (0.09, 0.09, 0.09)  # gripper collision box width, width, length (meters), sticking out along the flange axis
LINE_SPEED = 0.1          # speed scale for straight-line down/up moves (slower is safer)
ARM_LATERAL_OFFSET = 0.065  # sideways offset of the 280 arm plane from the base center (URDF data, do not change)
J1_LIMIT_DEG = 168          # J1 limit
# ===================================================================


def quat_down(yaw):
    """Gripper pointing straight down (rotate 180 deg about X), then rotate yaw about the vertical axis; returns (x, y, z, w)"""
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

        # Target point: polar coordinates (distance + direction) with the [base center] as origin
        if distance <= ARM_LATERAL_OFFSET + 0.02:
            raise ValueError(f"Distance {distance} is too close, must be greater than {ARM_LATERAL_OFFSET + 0.02:.3f} m")
        angle_deg = (angle_deg + 180) % 360 - 180   # normalize to -180 ~ 180
        j1_need = angle_deg + math.degrees(math.asin(ARM_LATERAL_OFFSET / distance))
        if not -J1_LIMIT_DEG <= j1_need <= J1_LIMIT_DEG:
            raise ValueError(f"Direction {angle_deg:.0f} deg needs J1 = {j1_need:.1f} deg, beyond the +/-{J1_LIMIT_DEG} deg limit"
                             f" (the rear-left area of about 150~180 deg cannot be reached)")
        self.dist = distance
        self.theta = math.radians(angle_deg)
        self.x = distance * math.cos(self.theta)
        self.y = distance * math.sin(self.theta)
        # The arm plane is offset 6.5 cm from the base center, so J1 must turn a bit more for the end to land on this radius
        self.j1_guess = math.degrees(self.theta + math.asin(ARM_LATERAL_OFFSET / distance))
        self.q = None  # gripper orientation, chosen in go_above()

    def claw_quat(self, claw_angle):
        """End orientation that makes the line between the two fingers point in the claw_angle direction (top view angle, radians)"""
        return quat_down(claw_angle + math.radians(CLAW_YAW_OFFSET_DEG))

    # ---------------- Gripper ----------------
    def gripper(self, close: bool, wait=2.5):
        t0 = time.time()
        while self.gripper_pub.get_subscription_count() == 0:  # wait for sync_real_pi.py to connect, so the message is not lost
            if time.time() - t0 > 5.0:
                self.get_logger().error("No subscriber on /gripper_cmd. Is sync_real_pi.py running?")
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        time.sleep(0.3)
        self.gripper_pub.publish(Int32(data=1 if close else 0))
        self.get_logger().info("Gripper -> " + ("CLOSE" if close else "OPEN"))
        time.sleep(wait)
        return True

    # ---------------- Scene: floor ----------------
    def add_floor(self):
        """Floor + rear NUC no-go zone (below the horizontal line); all plans avoid them"""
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
        # NUC zone: from x = NUC_ZONE_FRONT_X back 0.5 m, 0.5 m to each side, from the rover deck up to NUC_ZONE_TOP
        scene.world.collision_objects.append(
            box("nuc_zone", (0.5, 1.0, NUC_ZONE_TOP), NUC_ZONE_FRONT_X - 0.25, NUC_ZONE_TOP / 2))
        fut = self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, fut)

    # ---------------- Scene: attach the gripper to the flange as a collision box ----------------
    def set_gripper_box(self, attach=True):
        # The MoveIt model has no gripper. If we don't tell it, the gripper may hit the arm itself when folding to the carry pose
        a = AttachedCollisionObject()
        a.link_name = EE_LINK
        a.touch_links = [EE_LINK, "joint6"]      # the gripper is mounted on these two links, so touching them is not a collision
        a.object.header.frame_id = EE_LINK
        a.object.id = "gripper_box"
        if attach:
            w1, w2, length = GRIPPER_BOX
            a.object.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[w1, w2, length]))
            p = Pose()
            p.position.z = length / 2 + 0.005    # sticks out from the flange face
            p.orientation.w = 1.0
            a.object.primitive_poses.append(p)
            a.object.operation = CollisionObject.ADD
        else:
            a.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects.append(a)
        if not attach:
            # after detaching, the object becomes a world object, so delete that too
            scene.world.collision_objects.append(
                CollisionObject(id="gripper_box", operation=CollisionObject.REMOVE))
        fut = self.scene_cli.call_async(ApplyPlanningScene.Request(scene=scene))
        rclpy.spin_until_future_complete(self, fut)

    # ---------------- Carry pose: find a J6 with no collision ----------------
    def is_valid(self, joints_deg):
        req = GetStateValidity.Request()
        req.group_name = GROUP
        req.robot_state.is_diff = True             # include the attached gripper collision box
        req.robot_state.joint_state.name = JOINTS
        req.robot_state.joint_state.position = [math.radians(a) for a in joints_deg]
        fut = self.valid_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        return fut.result().valid

    def current_joints(self):
        """Read the current joint angles of the arm (degrees)"""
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
        """J6 for the carry pose: starting from the current angle, try 0, +/-15, +/-30... and pick the first where the gripper does not hit the arm"""
        for d in sorted(range(-180, 181, 15), key=abs):
            j6 = j6_now + d
            if -165 <= j6 <= 165:
                pose = CARRY_POSE + [round(j6, 2)]
                if self.is_valid(pose):
                    return pose
        return None

    # ---------------- Helper: build the end pose ----------------
    def pose_at(self, z):
        p = Pose()
        p.position.x, p.position.y, p.position.z = float(self.x), float(self.y), float(z)
        p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = [float(v) for v in self.q]
        return p

    # ---------------- Inverse kinematics (with seed) ----------------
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

    # ---------------- Cartesian straight-line move: vertically from the current position to height z ----------------
    def line_to(self, z, speed=LINE_SPEED):
        req = GetCartesianPath.Request()
        req.header.frame_id = BASE_FRAME
        req.group_name = GROUP
        req.link_name = EE_LINK
        req.start_state.is_diff = True          # start from the current state
        req.waypoints = [self.pose_at(z)]
        req.max_step = 0.005                    # one point every 5 mm -> keeps the path straight
        req.jump_threshold = 0.0
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = speed
        fut = self.cart_cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        res = fut.result()
        if res.fraction < 0.99:
            self.get_logger().error(f"Straight-line path only {res.fraction * 100:.0f}% planned, target height z={z:.3f} may be unreachable")
            return False

        goal = ExecuteTrajectory.Goal(trajectory=res.solution)
        send = self.exec_cli.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error("Trajectory execution was rejected")
            return False
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self, done)
        ok = done.result().result.error_code.val == MoveItErrorCodes.SUCCESS
        self.get_logger().info(f"{'OK' if ok else 'FAILED'}: straight-line move to z={z:.3f}")
        return ok

    # ---------------- To the pre-grasp point (joint move) ----------------
    def go_above(self, z_pre):
        # The line between the fingers should follow the radius "base center -> target". A line has two directions (theta and theta+180 deg);
        # try both and pick the one where J6 turns less, to avoid J6 going past its limit or taking the long way round
        seed = [self.j1_guess, -30, -60, 0, 0, 0]     # reference pose with the elbow up
        best = None
        for claw in (self.theta, self.theta + math.pi):
            self.q = self.claw_quat(claw)
            sol = self.ik(z_pre, seed)
            if sol and (best is None or abs(sol[5]) < abs(best[1][5])):
                best = (self.q, sol)
        if best is None:
            self.get_logger().error("No IK solution for the pre-grasp point: target too far/too close, or inside the rear NUC zone")
            return False
        self.q, pre = best
        self.last_pre = pre
        self.get_logger().info(f"Pre-grasp joint angles: {pre}")
        if not self.is_valid(pre):
            self.get_logger().error("Pre-grasp pose would collide (most likely the target is in the rear NUC zone, or too close to the base); not moving")
            return False
        return self.move_joints(pre, SPEED)

    # ================= Normal pick =================
    def run(self, confirm=True):
        z_grasp = FLANGE_Z_AT_FLOOR + GRASP_CLEARANCE
        z_pre = z_grasp + APPROACH
        self.get_logger().info(
            f"Target: {self.dist * 100:.0f} cm from base center, direction {math.degrees(self.theta):.0f} deg "
            f"-> (x={self.x:.3f}, y={self.y:.3f}) | grasp flange height {z_grasp:.3f}")

        self.add_floor()
        self.set_gripper_box(True)
        if not self.go_above(z_pre):              # 1. move directly above
            return False
        if not self.gripper(close=False):        # 2. open (open above the target, so a previously held object does not fall onto the rover)
            return False
        if confirm:                               # 3. confirm
            input("The gripper should be directly above the object, open, and in the right direction. Press Enter to go down (Ctrl+C to cancel)...")
        if not self.line_to(z_grasp):             # 4. straight down
            return False
        self.gripper(close=True, wait=3.0)        # 5. grasp (wait a bit longer so the gripper holds firmly)
        if not self.line_to(z_pre):               # 6. slow straight up
            return False
        # 7. move to the right-side carry pose (MoveIt plans the path, avoiding the floor, the NUC zone and the arm itself)
        cur = self.current_joints()
        carry = self.safe_carry_pose(cur[5] if cur else 0.0)
        if carry is None:
            self.get_logger().error("The carry pose collides at every J6 angle, check CARRY_POSE / NUC_ZONE")
            return False
        self.get_logger().info(f"Carry pose: {carry} (right side, gripper pointing up)")
        if not self.move_joints(carry, HOLD_SPEED):
            self.get_logger().error("Path planning to the carry pose failed, staying at the lifted position")
            return False
        self.get_logger().info("Done: object grasped and moved to the carry pose")
        return True

    # ================= Height calibration mode =================
    def calibrate(self):
        z = FLANGE_Z_AT_FLOOR + 0.05             # start 5 cm above the expected floor
        z_min = FLANGE_Z_AT_FLOOR - 0.03         # safety lower limit
        print("\n====== Height calibration mode ======")
        print("Remove the object first, leaving only empty floor. The gripper will open and move straight ahead.")
        self.add_floor()
        self.set_gripper_box(False)              # during calibration the fingertips must touch the floor, so no collision box
        if not self.go_above(z) or not self.gripper(close=False):
            return
        print("\nControls: Enter = down 5 mm | u = up 5 mm | q = finish")
        print("When the [open fingertips just touch the floor], type q.\n")
        while True:
            cmd = input(f"Current flange height z = {z:.3f}  > ").strip().lower()
            if cmd == "q":
                break
            nz = z + 0.005 if cmd == "u" else z - 0.005
            if nz < z_min:
                print(f"Reached the safety lower limit {z_min:.3f}, not going lower")
                continue
            if self.line_to(nz, speed=0.1):
                z = nz
        print(f"\nCalibration result: change the top of the file to  FLANGE_Z_AT_FLOOR = {z:.3f}")
        self.line_to(z + 0.05)                   # lift off the floor


def main():
    # Optional command line: python3 pick_and_hold.py [distance in m] [angle in deg], e.g. 0.20 30
    nums = [float(a) for a in sys.argv[1:] if not a.startswith("--")]
    dist = nums[0] if len(nums) > 0 else TARGET_DISTANCE
    angle = nums[1] if len(nums) > 1 else TARGET_ANGLE_DEG
    rclpy.init()
    try:
        node = FloorPick(dist, angle)
    except ValueError as e:
        print(f"Error: {e}")
        rclpy.try_shutdown()
        return
    try:
        if "--calibrate" in sys.argv:
            node.calibrate()
        else:
            node.run(confirm="--no-confirm" not in sys.argv)
    except KeyboardInterrupt:
        node.get_logger().warn("Cancelled")
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
