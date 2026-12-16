"""
机械臂一键启动（在 Pi 上运行）

    ros2 launch arm_task arm_bringup.launch.py                       # 真机
    ros2 launch arm_task arm_bringup.launch.py fake_hardware:=true   # 不接真机测试
    ros2 launch arm_task arm_bringup.launch.py log_level:=debug      # 看更详细的日志

所有节点都在 /arm 命名空间里：车（LeoRover）也发布 /joint_states、/robot_description，
不分开会互相干扰。对外接口：/arm/pick、/arm/place（Action），见 docs/INTERFACES.md。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

NS = "arm"


def generate_launch_description():
    params = os.path.join(get_package_share_directory("arm_task"), "config", "arm_params.yaml")
    moveit_demo = os.path.join(get_package_share_directory("mycobot_280_moveit2"), "launch", "demo.launch.py")
    log_level = LaunchConfiguration("log_level")
    log_args = ["--ros-args", "--log-level", log_level]

    return LaunchDescription([
        DeclareLaunchArgument("log_level", default_value="info", description="debug / info / warn / error"),
        DeclareLaunchArgument("use_rviz", default_value="false", description="是否打开 RViz（远程 SSH 时较卡）"),
        DeclareLaunchArgument("fake_hardware", default_value="false", description="true = 不连接真机"),
        DeclareLaunchArgument("publish_mount_tf", default_value="true", description="是否发布 车 base_link → 机械臂 world"),
        # ⭐ 机械臂安装在车上的位置（相对车的 base_link，米 / 弧度），量好后改这里
        DeclareLaunchArgument("mount_x", default_value="0.0"),
        DeclareLaunchArgument("mount_y", default_value="0.0"),
        DeclareLaunchArgument("mount_z", default_value="0.0"),
        DeclareLaunchArgument("mount_yaw", default_value="0.0"),

        # 1) MoveIt（move_group + ros2_control 虚拟控制器）放进 /arm
        GroupAction([
            PushRosNamespace(NS),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(moveit_demo),
                                     launch_arguments={"use_rviz": LaunchConfiguration("use_rviz")}.items()),
        ]),

        # 2) 硬件桥：唯一占用串口的节点
        Node(package="arm_task", executable="arm_driver", namespace=NS, output="screen",
             parameters=[params, {"fake_hardware": LaunchConfiguration("fake_hardware")}],
             arguments=log_args),

        # 3) 任务服务：/arm/pick、/arm/place
        Node(package="arm_task", executable="arm_task_server", namespace=NS, output="screen",
             parameters=[params], arguments=log_args),

        # 4) 车 → 机械臂 的安装位置 TF（导航用 base_link 坐标给目标时需要）
        #    REP-105：每个 TF 只有一个发布者。world → g_base 由 MoveIt 发布，这里只发 base_link → world
        Node(package="tf2_ros", executable="static_transform_publisher", name="arm_mount_tf",
             namespace=NS, condition=IfCondition(LaunchConfiguration("publish_mount_tf")),
             arguments=["--x", LaunchConfiguration("mount_x"), "--y", LaunchConfiguration("mount_y"),
                        "--z", LaunchConfiguration("mount_z"), "--yaw", LaunchConfiguration("mount_yaw"),
                        "--frame-id", "base_link", "--child-frame-id", "world"]),
    ])
