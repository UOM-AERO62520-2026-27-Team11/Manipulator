# rover_arm — myCobot 280 Pi on the LeoRover

Picks litter off the floor and drops it in a bin. Navigation (on the NUC) calls two ROS 2 actions on the arm:

```
NUC (navigation + detection)              myCobot Pi 10.0.0.9   — namespace /arm
──────────────────────────                ─────────────────────────────────────────
litter detected, rover stopped ─ /arm/pick ─▶ arm_task_server ─▶ MoveIt (move_group)
arrived at bin ──────────────── /arm/place ─▶      │                  │
            ◀── feedback (stage) / result ─        └ /arm/gripper_cmd ▶ arm_driver ─serial─▶ arm
```

| Package | What it is |
|---|---|
| `arm_task_interfaces` | `Pick.action`, `Place.action`. **The NUC needs only this package.** |
| `arm_task` | `arm_driver` (the only node that uses the serial port), `arm_task_server` (actions), launch file, parameters |

Interface details (units, frames, rates, QoS) are in [docs/INTERFACES.md](docs/INTERFACES.md).
Network setup is in [docs/NETWORK.md](docs/NETWORK.md).

## Build

```bash
cd ~/colcon_ws
colcon build --packages-select arm_task_interfaces arm_task
source install/setup.bash
# On the NUC: colcon build --packages-select arm_task_interfaces
```

## Run (on the myCobot Pi)

```bash
ros2 launch arm_task arm_bringup.launch.py                        # real arm
ros2 launch arm_task arm_bringup.launch.py fake_hardware:=true    # no serial port
ros2 launch arm_task arm_bringup.launch.py log_level:=debug       # more logging
```

## Call it (from any machine on the network)

```bash
ros2 run arm_task example_client pick 0.20 0.0 base_link
ros2 run arm_task example_client place bin
# or without the example client:
ros2 action send_goal --feedback /arm/pick arm_task_interfaces/action/Pick \
  "{target: {header: {frame_id: base_link}, point: {x: 0.20, y: 0.0}}}"
```

`arm_task/example_client.py` is the starting point for the navigation state machine.

## Tests

```bash
cd ~/colcon_ws/src/rover_arm/arm_task && python3 -m pytest -q test/
```

The maths (`grasp_math.py`) is kept separate from ROS callbacks so it can be tested with known inputs.

## TODO before the first real run

- [ ] Measure the arm mount on the rover. Set launch args `mount_x/y/z/yaw` (`base_link` → arm `world`).
- [ ] Measure the NUC keep-out zone: `pick.nuc_zone_top`, `pick.nuc_zone_front_x`.
- [ ] Calibrate `place_poses.bin` to the real bin height.
- [ ] Set static IPs and chrony (docs/NETWORK.md). Fill in the NUC's IP.
- [ ] Put this folder in a Git repo and push to GitHub. Commit every calibration change with the reason.
