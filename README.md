# myCobot 280 Pi - our code

Code we wrote for the myCobot 280 Pi arm (ROS 2 Jazzy + MoveIt2, Ubuntu 24.04).
The official Elephant Robotics code (`mycobot_ros2`) is NOT included; it comes with the arm.

## Folders

| Folder | What it is | Where it lives on the arm |
|---|---|---|
| `tests/` | Standalone scripts: real-arm sync, pick and hold, gripper test, error check | `~/tests/` |
| `ros2_packages/my_arm/` | New ROS 2 package (empty template, created with `ros2 pkg create`) | `~/colcon_ws/src/my_arm/` |
| `ros2_packages/rover_arm/` | Rover litter-pick project: `arm_task` + `arm_task_interfaces` (Pick / Place actions) | was `~/colcon_ws/src/rover_arm/`, now in `~/colcon_ws_backup_20261125/src/` |
| `official_config_changes/` | Official files we changed (copy back over the original) | see below |
| `docs/` | Design documents (software design optioneering) | - |

## Change to the official MoveIt config

The files in `official_config_changes/` are modified copies of files from the
[Elephant Robotics mycobot_ros2](https://github.com/elephantrobotics/mycobot_ros2) package
`mycobot_280_moveit2`, which is released under the BSD license.

`official_config_changes/mycobot_280_moveit2/config/joint_limits.yaml` goes to
`~/colcon_ws/source/mycobot_ros2/mycobot_280/mycobot_280_moveit2/config/joint_limits.yaml`.

It adds velocity (1.0 rad/s) and acceleration (2.0 rad/s^2) limits for all 6 joints.
Without it, MoveIt on ROS 2 Jazzy fails every plan with
"No velocity limit was defined for joint ..." (error code 99999).

`official_config_changes/mycobot_280_moveit2/config/ros2_controllers.yaml` (adds `/**/` to the node keys)
is only needed for `rover_arm`, which runs MoveIt in the `/arm` namespace. It is not applied on the arm now.

## Running the test scripts (on the arm)

```bash
# Terminal 1
ros2 launch mycobot_280_moveit2 demo.launch.py
# Terminal 2 (only program that uses the serial port /dev/ttyAMA0)
cd ~/tests && python3 sync_real_pi.py
# Terminal 3
cd ~/tests && python3 pick_and_hold.py
# Terminal 4 (optional, live real joint angles)
cd ~/tests && python3 watch_real.py
```
