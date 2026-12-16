# Arm interfaces

Everything on the arm side runs in the `/arm` namespace. The LeoRover also publishes
`/joint_states`, `/robot_description` and `/tf`, so without a namespace the two would collide.

Units follow REP-103: metres and radians. The one exception is joint angles in
`config/arm_params.yaml`, which are in **degrees** to match `pymycobot`.
Frames use x forward, y left, z up.

## Actions — what the NUC / navigation calls

Both actions run one at a time. A second goal sent while the arm is busy is **rejected**.
Both can be cancelled. Cancellation takes effect at the start of the next stage.

### `/arm/pick` — `arm_task_interfaces/action/Pick`

| Field | Type | Meaning |
|---|---|---|
| goal `target` | `geometry_msgs/PointStamped` | Object position on the floor. `frame_id` is `g_base` or any frame TF can transform to `g_base`, for example `base_link`. Only x and y are used. `stamp = 0` means "use the latest TF". |
| result `success`, `message` | bool, string | `message` gives the reason on failure, for example `目标太远：0.400 m（需要 ≤ 0.240 m）` |
| feedback `stage` | string | `moving_above` → `opening_gripper` → `descending` → `closing_gripper` → `lifting` → `stowing` |

- **Reach**: 0.085–0.24 m from the arm base centre. Every direction works except about 150°–180° (rear-left, J1 limit). The rear NUC keep-out zone is also rejected.
- **Duration**: about 40–60 s in simulation.
- **End state**: the arm holds the object in the carry pose (right side, gripper up).

### `/arm/place` — `arm_task_interfaces/action/Place`

| Field | Type | Meaning |
|---|---|---|
| goal `location` | string | A name from `place_names` in `arm_params.yaml`. Currently `"bin"`. |
| result `success`, `message` | bool, string | |
| feedback `stage` | string | `moving_to_drop` → `opening_gripper` → `stowing` |

- `bin` puts the flange at x=0.21, y=-0.07, z=0.23 m in `g_base`, gripper pointing down. **Needs calibrating to the real bin height.**
- **Duration**: about 30–60 s.

## Topics (internal to the arm)

| Topic | Type | Publisher → subscriber | Rate | QoS | Notes |
|---|---|---|---|---|---|
| `/arm/joint_states` | `sensor_msgs/JointState` | MoveIt `joint_state_broadcaster` → `arm_driver` | 100 Hz | reliable, keep last 1 on the subscriber | rad. `arm_driver` forwards to the serial port at most every 0.05 s (20 Hz). Only the latest value matters. |
| `/arm/gripper_cmd` | `std_msgs/Int32` | `arm_task_server` → `arm_driver` | on event | reliable, volatile, keep last 10 | `0` = open, `1` = close. Must not be lost, so it uses reliable. |

## TF

| Transform | Broadcaster (one each, per REP-105) | Type |
|---|---|---|
| `base_link` → `world` | `/arm/arm_mount_tf` | static. **Mount offset is TODO**: launch args `mount_x/y/z/yaw` |
| `world` → `g_base` | MoveIt `static_virtual_joint_tfs` | static, identity |
| `g_base` → arm links | `/arm/robot_state_publisher` | from `/arm/joint_states` |

## Parameters / calibration

All parameters and calibration values are in `arm_task/config/arm_params.yaml`, which is under version control.
Every value is range-checked at startup, and a node refuses to start with an out-of-range value.

| Value | Status |
|---|---|
| `pick.flange_z_at_floor` | measured |
| `pick.claw_yaw_offset_deg` | measured |
| `arm_driver.gripper_squeeze` | measured |
| `pick.nuc_zone_top`, `pick.nuc_zone_front_x` | **TODO: measure** |
| `place_poses.bin` | **TODO: measure** |
| launch `mount_*` | **TODO: measure** |
