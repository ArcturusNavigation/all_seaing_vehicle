"""
Autonomous Navigation Demonstration on the boat: only the nav_demo task server. Use it instead of tasks.launch.py,
so that no other task or controller sends commands. Needs vehicle.launch.py and perception.launch.py (for the YOLO
nodes; fusion and SLAM are not used).

    ros2 launch all_seaing_bringup nav_demo.launch.py [params:=<yaml>]
    ros2 action send_goal /nav_demo all_seaing_interfaces/action/Task "{}"

The task waits until the boat is switched from teleop to autonomous, and stops when it is switched back.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_prefix = get_package_share_directory("all_seaing_bringup")
    label_mappings = os.path.join(bringup_prefix, "config", "perception", "all_label_mappings.yaml")

    nav_demo = Node(
        package="all_seaing_autonomy",
        executable="nav_demo.py",
        output="screen",
        parameters=[
            LaunchConfiguration("params"),
            {
                "robot_frame_id": "base_link",
                "color_label_mappings_file": label_mappings,
                "cameras": ["front", "back_left", "back_right"],
            },
        ],
        remappings=[
            ("front/bounding_boxes", "bounding_boxes"),
            ("front/camera_info", "/zed/zed_node/rgb/camera_info"),
            ("back_left/bounding_boxes", "bounding_boxes/back_left"),
            ("back_left/camera_info", "/back_left_oak/rgb/camera_info"),
            ("back_right/bounding_boxes", "bounding_boxes/back_right"),
            ("back_right/camera_info", "/back_right_oak/rgb/camera_info"),
            ("imu", "/mavros/imu/data"),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "params", default_value=os.path.join(bringup_prefix, "config", "course", "nav_demo_real.yaml"),
            description="parameter file of the task"),
        nav_demo,
    ])
