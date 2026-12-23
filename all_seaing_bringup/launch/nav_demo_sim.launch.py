"""
Autonomous Navigation Demonstration in VRX: a calm world with two gates, the camera -> color segmentation, the
control chain and the nav_demo task server. Reuses the nodes of sim.launch.py that it needs.

    ros2 launch all_seaing_bringup nav_demo_sim.launch.py [no_gui:=true] [launch_rviz:=false] [lidar:=true]
    ros2 action send_goal /nav_demo all_seaing_interfaces/action/Task "{}"
    (then press Enter in the keyboard window: teleop -> autonomous)

world: path of another .sdf file (nav_demo_course.py writes them). harness:=true is for nav_demo_gz_harness.py,
which replaces the keyboard, and sits between detector and task and between control_mux and xdrive_controller.
"""
import importlib.util
import os
import tempfile
import xml.etree.ElementTree as ElementTree

import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter, SetRemap

FROM_SIM_LAUNCH = {"ekf_node", "navsat_transform_node", "odometry_publisher.py", "control_mux.py", "xdrive_controller.py",
                   "color_segmentation.py", "rviz2", "static_transform_publisher"}
LIDAR = {"point_cloud_filter", "obstacle_detector"}
KEYBOARD = {"onshore_node.py"}


CAMERA = "/wamv/sensors/cameras/front_left_camera_sensor"


def light_urdf(urdf, unused):
    """Copy of the boat's URDF without some sensors, and with a 15 Hz camera: rendering is what slows VRX down."""
    tree = ElementTree.parse(urdf)
    for parent in tree.getroot().iter():
        for sensor in [e for e in parent if e.tag == "sensor"]:
            if sensor.get("name") in unused:
                parent.remove(sensor)
            elif sensor.get("type") == "camera":
                sensor.find("update_rate").text = "15"
    path = os.path.join(tempfile.mkdtemp(prefix="nav_demo_"), "wamv_target.urdf")
    tree.write(path)
    return path


def launch_setup(context, *args, **kwargs):
    bringup_prefix = get_package_share_directory("all_seaing_bringup")

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    harness, lidar = arg("harness") == "true", arg("lidar") == "true"

    spec = importlib.util.spec_from_file_location("sim_launch", os.path.join(bringup_prefix, "launch", "sim.launch.py"))
    sim_launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim_launch)
    wanted = FROM_SIM_LAUNCH | (LIDAR if lidar else set()) | (set() if harness else KEYBOARD)
    nodes = [n for n in sim_launch.launch_setup(context)
             if isinstance(n, launch_ros.actions.Node) and n.node_executable in wanted]
    mux = [n for n in nodes if n.node_executable == "control_mux.py"]
    others = [n for n in nodes if n.node_executable != "control_mux.py"]

    nav_demo = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="nav_demo.py",
        output="screen",
        parameters=[
            os.path.join(bringup_prefix, "config", "course", "nav_demo_sim.yaml"),
            {
                "color_label_mappings_file": os.path.join(
                    bringup_prefix, "config", "perception", "color_label_mappings.yaml"),
                "use_lidar": lidar,
            },
            *([arg("params")] if arg("params") else []),
        ],
        remappings=[
            ("front/bounding_boxes", "bounding_boxes_faulty" if harness else "bounding_boxes"),
            ("front/camera_info", CAMERA + "/camera_info"),
            ("imu", "/wamv/sensors/imu/imu/data"),
        ],
    )

    unused = {"front_right_camera_sensor", "far_left_camera_sensor"} | (set() if lidar else {"lidar_wamv_sensor"})
    urdf = os.path.join(get_package_share_directory("all_seaing_description"), "urdf", "xdrive_wamv", "wamv_target.urdf")
    includes = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource([get_package_share_directory("vrx_gz"), "/launch/competition.launch.py"]),
        launch_arguments={
            "world": arg("world"),
            "urdf": light_urdf(urdf, unused),
            "extra_gz_args": "-v -s 0" if arg("no_gui") == "true" else "-v 0",
        }.items(),
    )]
    if not harness:
        includes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            [get_package_share_directory("all_seaing_driver"), "/launch/keyboard.launch.py"])))

    return [
        *others,
        GroupAction([*([SetRemap("cmd_vel", "cmd_vel_ideal")] if harness else []), *mux]),
        nav_demo,
        *includes,
    ]


def generate_launch_description():
    default_world = os.path.join(
        get_package_share_directory("all_seaing_bringup"), "config", "course", "nav_demo_world.sdf")
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=default_world, description="path of the world (.sdf)"),
        DeclareLaunchArgument("no_gui", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("launch_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("lidar", default_value="false", choices=["true", "false"],
                              description="simulate the LiDAR too: only used to avoid obstacles"),
        DeclareLaunchArgument("params", default_value="", description="extra parameter file for nav_demo"),
        DeclareLaunchArgument("harness", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("use_waypoint_client", default_value="false"),  # read by sim.launch.py
        SetParameter("use_sim_time", True),
        OpaqueFunction(function=launch_setup),
    ])
