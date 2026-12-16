# Network configuration (Team 11 rover)

## Devices

All robot devices are on the rover's Wi-Fi `<ROVER_WIFI_SSID>`, subnet **10.0.0.0/24**.

| Device | Role | IP | Notes |
|---|---|---|---|
| LeoRover RPi | rover base, camera, `/cmd_vel`, AP + router | 10.0.0.1 | AP `<ROVER_WIFI_SSID>` |
| myCobot 280 Pi | arm (`arm_bringup`) | 10.0.0.9 (wlan0) | Also `eth0` 10.3.14.59 on the lab network, used for SSH only |
| NUC | navigation + detection | **TODO** | 10.0.0.10 was online on 2026-11-25. Confirm what it is. |

## ROS environment — must be identical on every machine

Put these in each machine's `~/.bashrc`. The myCobot Pi already has them.

```bash
source /opt/ros/jazzy/setup.bash
source ~/colcon_ws/install/setup.bash
export ROS_DOMAIN_ID=11
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
# ROS_AUTOMATIC_DISCOVERY_RANGE defaults to SUBNET; leave it unset.
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW=$RMW_IMPLEMENTATION"
```

## Static IP (netplan via NetworkManager)

On Ubuntu 24.04, NetworkManager stores connections as netplan files (`/etc/netplan/90-NM-*.yaml`),
so they are reapplied on boot. Do this **on site**, because a wrong value drops the Wi-Fi link.
Pick an address outside the rover's DHCP range.

```bash
# on the myCobot Pi (example: keep 10.0.0.9)
sudo nmcli con mod "<ROVER_WIFI_SSID>" ipv4.method manual \
     ipv4.addresses 10.0.0.9/24 ipv4.gateway 10.0.0.1 ipv4.dns 10.0.0.1
sudo nmcli con up "<ROVER_WIFI_SSID>"
```

Do the same on the NUC with its own address, for example `10.0.0.10/24`. Do not do this on student laptops.

## Time sync — one clock

Messages carry timestamps, and TF lookups fail if clocks differ.
The NUC runs `chrony` as the local time server, and the Pis sync to it. This keeps working without internet.

```bash
# NUC: sudo apt install chrony, then in /etc/chrony/chrony.conf add:
allow 10.0.0.0/24
local stratum 10
# myCobot Pi: sudo apt install chrony, then in /etc/chrony/chrony.conf add (replace NUC_IP):
server NUC_IP iburst prefer
# check
chronyc tracking      # "System time" offset should be a few ms
```

## Checklist when something does not connect

1. `ping 10.0.0.1` and `ping <other device>`
2. `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION` is the same everywhere
3. `ros2 doctor --report`, run on every device and compare
4. `ros2 node list` should show `/arm/...` nodes from the NUC
5. `ros2 action list` should show `/arm/pick` and `/arm/place`
6. `ros2 topic info /arm/gripper_cmd --verbose` shows QoS
7. `ros2 run rqt_graph rqt_graph` and `ros2 run tf2_tools view_frames` (needs `ssh -X`)

## Testing without disturbing the robot

Use a different domain ID, for example `export ROS_DOMAIN_ID=42`, plus `fake_hardware:=true`.
The test then cannot see or move the real rover or arm.
