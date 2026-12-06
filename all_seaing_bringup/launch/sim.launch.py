from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
import launch_ros
import os
import re
import subprocess
import yaml


def light_sensor_urdf(urdf_path, used_camera="front_left", used_rate=10.0, unused_rate=1.0):
    """
    Writes a copy of the simulated boat's URDF with lower camera frame rates and returns its path.

    Gazebo renders every sensor frame before simulated time moves on. The boat model has three
    1280x720 cameras at 30 Hz, and this launch file only uses the front-left one (the other two
    cameras' perception nodes are commented out below), so most of that rendering is unused.
    The copy keeps the resolution and the LiDAR unchanged, sets the used camera to `used_rate` Hz
    (the LiDAR's rate, which is what the camera-LiDAR fusion pairs it with) and the unused cameras
    to `unused_rate` Hz. The copy goes to /tmp so the URDF in the repository is not modified.
    """
    with open(urdf_path, "r") as f:
        urdf = f.read()

    def set_rate(match):
        rate = used_rate if match.group(2) == used_camera else unused_rate
        return f"{match.group(1)}{rate}{match.group(4)}"

    urdf, n = re.subn(
        r'(<sensor name="(\w+)_camera_sensor" type="camera">.*?<update_rate>)([0-9.]+)(</update_rate>)',
        set_rate, urdf, flags=re.DOTALL)
    if n == 0:
        raise RuntimeError(f"sensors:=light found no camera sensors in {urdf_path}")
    out_dir = "/tmp/all_seaing_sim"
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "wamv_target_light_sensors.urdf")
    with open(out_path, "w") as f:
        f.write(urdf)
    return out_path


def launch_setup(context, *args, **kwargs):

    bringup_prefix = get_package_share_directory("all_seaing_bringup")
    description_prefix = get_package_share_directory("all_seaing_description")
    driver_prefix = get_package_share_directory("all_seaing_driver")
    vrx_gz_prefix = get_package_share_directory("vrx_gz")

    robot_localization_params = os.path.join(
        bringup_prefix, "config", "localization", "localize_sim.yaml"
    )
    task_locations = os.path.join(
        bringup_prefix, "config", "course", "task_locations_sim.yaml"
    )
    slam_real_params = os.path.join(
        bringup_prefix, "config", "slam", "slam_real.yaml"
    )
    locations_file = os.path.join(
        bringup_prefix, "config", "localization", "locations.yaml"
    )
    color_label_mappings = os.path.join(
        bringup_prefix, "config", "perception", "color_label_mappings.yaml"
    )
    color_buoy_label_mappings = os.path.join(
        bringup_prefix, "config", "perception", "color_buoy_label_mappings.yaml"
    )
    color_ranges = os.path.join(
        bringup_prefix, "config", "perception", "color_ranges.yaml"
    )
    ycrcb_color_ranges = os.path.join(
        bringup_prefix, "config", "perception", "color_ranges_LED_ycrcb.yaml"
    )
    matching_weights = os.path.join(
        bringup_prefix, "config", "perception", "matching_weights.yaml"
    )
    contour_matching_color_ranges = os.path.join(
        bringup_prefix, "config", "perception", "contour_matching_color_ranges.yaml"
    )
    buoy_label_mappings = os.path.join(
        bringup_prefix, "config", "perception", "buoy_label_mappings.yaml"
    )
    shape_label_mappings = os.path.join(
        bringup_prefix, "config", "perception", "shape_label_mappings.yaml"
    )
    all_label_mappings = os.path.join(
        bringup_prefix, "config", "perception", "all_label_mappings.yaml"
    )
    ransac_params = os.path.join(
        bringup_prefix, "config", "perception", "ransac_params.yaml"
    )
    slam_factor_graph_params = os.path.join(
        bringup_prefix, "config", "slam", "slam_factor_graph.yaml"
    )

    subprocess.run(["cp", "-r", os.path.join(bringup_prefix, "tile"), "/tmp"])

    launch_rviz = LaunchConfiguration("launch_rviz")
    no_gui = str(context.perform_substitution(LaunchConfiguration("no_gui")))
    use_waypoint_client = LaunchConfiguration("use_waypoint_client")
    # world: SDF file under vrx_gz/worlds (e.g. "rb2025/entry_gates.sdf")
    # tasks: which task servers to start ("all", "none", or a comma-separated list of names)
    # task_manager: start run_tasks.py and task_init.py ("auto" = only when tasks is "all")
    world = str(context.perform_substitution(LaunchConfiguration("world")))
    tasks = str(context.perform_substitution(LaunchConfiguration("tasks")))
    task_manager = str(context.perform_substitution(LaunchConfiguration("task_manager")))
    # sensors: "full" = the boat model as it is; "light" = fewer camera frames, see light_sensor_urdf()
    sensors = str(context.perform_substitution(LaunchConfiguration("sensors")))

    ekf_node = launch_ros.actions.Node(
        package="robot_localization",
        executable="ekf_node",
        parameters=[robot_localization_params],
    )

    with open(locations_file, "r") as f:
        locations = yaml.safe_load(f)
    lat = locations["sydney"]["lat"]
    lon = locations["sydney"]["lon"]
    utm = locations["sydney"]["utm"]
    navsat_node = launch_ros.actions.Node(
        package="robot_localization",
        executable="navsat_transform_node",
        remappings=[("gps/fix", "/wamv/sensors/gps/gps/fix")],
        parameters=[
            robot_localization_params,
            {"datum": [lat, lon, 0.0]},
        ],
    )

    controller_node = launch_ros.actions.Node(
        package="all_seaing_controller",
        executable="xdrive_controller.py",
        remappings=[
            ("thrusters/front_left/thrust", "/wamv/thrusters/front_left/thrust"),
            ("thrusters/front_right/thrust", "/wamv/thrusters/front_right/thrust"),
            ("thrusters/back_left/thrust", "/wamv/thrusters/back_left/thrust"),
            ("thrusters/back_right/thrust", "/wamv/thrusters/back_right/thrust"),
        ],
        parameters=[
            {
                "front_right_xy": [1.1, -1.0],
                "back_left_xy": [-2.4, 1.0],
                "front_left_xy": [1.1, 1.0],
                "back_right_xy": [-2.4, -1.0],
                "thruster_angle": 45.0,
                "drag_constants": [5.0, 5.0, 40.0],
                "output_range": [-1500.0, 1500.0],
                "smoothing_factor": 0.8,
            }
        ],
    )

    ycrcb_color_segmentation_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="color_segmentation_ycrcb.py",
        remappings=[
            ("/webcam_image", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"),
        ],
        parameters=[
            {
                "color_label_mappings_file": color_label_mappings,
                "color_ranges_file": ycrcb_color_ranges,
            }
        ],
    )

    color_segmentation_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="color_segmentation.py",
        remappings=[
            ("image", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"),
        ],
        parameters=[
            {
                "color_label_mappings_file": color_label_mappings,
                "color_ranges_file": color_ranges,
            }
        ],
    )

    color_segmentation_node_far_left = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="color_segmentation.py",
        remappings=[
            ("image", "/wamv/sensors/cameras/far_left_camera_sensor/image_raw"),
            ("bounding_boxes", "bounding_boxes/far_left"),
            ("image/segmented", "image/segmented/far_left"),
        ],
        parameters=[
            {
                "color_label_mappings_file": color_label_mappings,
                "color_ranges_file": color_ranges,
            }
        ],
    )

    color_segmentation_node_front_right = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="color_segmentation.py",
        remappings=[
            ("image", "/wamv/sensors/cameras/front_right_camera_sensor/image_raw"),
            ("bounding_boxes", "bounding_boxes/front_right"),
            ("image/segmented", "image/segmented/front_right"),
        ],
        parameters=[
            {
                "color_label_mappings_file": color_label_mappings,
                "color_ranges_file": color_ranges,
            }
        ],
    )

    buoy_yolo_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="yolov11_all_node.py",
        parameters=[
            {"model": ["best"]},
            # {"model": ["roboboat_shape_2025"]},
            {"label_offsets": [0]},
            {"label_config": "buoy_label_mappings"},
            # {"label_config": "shape_label_mappings"},
            # {"use_color_names": False},
            {"ignore_indicator_filters": True},
            {"confs": [0.3]},
        ],
        remappings=[
            ("image", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"),
            ("annotated_image", "annotated_image/buoy"),
        ],
        output="screen",
    )

    shape_yolo_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="yolov11_all_node.py",
        parameters=[
            {"model": ["roboboat_shape_2025"]},
            {"label_config": ["shape_label_mappings"]},
            {"label_offsets": [0]},
            {"confs": [0.4]},
            {"ignore_indicator_filters": True},
        ],
        remappings=[
            ("image", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"),
            ("annotated_image", "annotated_image/shape"),
            ("bounding_boxes", "shape_boxes"),
        ],
        output="screen",
    )

    point_cloud_filter_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="point_cloud_filter",
        remappings=[
            ("point_cloud", "/wamv/sensors/lidars/lidar_wamv_sensor/points"),
        ],
        parameters=[
            {"global_frame_id": "map"},
            {"range_x": [0.0, 100000.0]},
            {"range_y": [5.0, 100000.0]},
            {"range_radius": [1.0, 100000.0]},
            # {"filter_bbox": [-5.0, -5.0, -5.0, 5.0, 5.0, 5.0]},
            {"range_intensity": [0.0, 50.0]},
        ],
    )

    point_cloud_filter_obstacle_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="point_cloud_filter",
        remappings=[
            ("point_cloud", "/wamv/sensors/lidars/lidar_wamv_sensor/points"),
            ("point_cloud/filtered", "point_cloud/filtered_obs")
        ],
        parameters=[
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"global_frame_id": "map"},
            {"range_radius": [1.0, 15.0]},
            {"range_intensity": [0.0, 50.0]},
            {"local_range_z": [-100000.0, 0.0]},
            {"leaf_size_xy": 3.0},
            {"leaf_size_z": 3.0},
            {"min_pts_per_voxel": 10},
            {"convert_to_robot": True},
        ],
    )

    obstacle_detector_raw_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="obstacle_detector",
        remappings=[
            ("point_cloud", "point_cloud/filtered"),
        ],
        parameters=[
            {"base_link_frame": "wamv/wamv/base_link"},
            {"global_frame_id": "map"},
            {"clustering_distance": 1.0},
            {"obstacle_size_min": 5},
            {"range_max": 50.0},
        ],
    )

    obstacle_detector_unlabeled_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="obstacle_detector",
        remappings=[
            ("point_cloud", "point_cloud/filtered"),
            ("obstacle_map/raw", "obstacle_map/unlabeled")
        ],
        parameters=[
            {"base_link_frame": "wamv/wamv/base_link"},
            {"global_frame_id": "map"},
            {"clustering_distance": 1.0},
            {"obstacle_size_min": 5},
            # {"obstacle_size_max": 300},
            # {"obstacle_filter_pts_max": 100},
            # {"obstacle_filter_area_max": 0.2},
            {"obstacle_filter_length_max": 0.5},
            # {"range_max": 50.0},
        ],
    )

    bbox_project_pcloud_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="bbox_project_pcloud",
        output="screen",
        remappings=[
            ("camera_info_topic", "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"),
            ("camera_topic", "/wamv/sensors/cameras/front_left_camera_sensor/image_raw"),
            ("lidar_topic", "point_cloud/filtered"),
            # ("detections/front", "obstacle_map/local"),
            ("detections", "obstacle_map/local"),
        ],
        parameters=[
            # {"camera_name": "front"},
            {"base_link_frame": "wamv/wamv/base_link"},
            {"bbox_object_margin": 0.0},
            {"color_label_mappings_file": color_buoy_label_mappings},
            {"color_ranges_file": color_ranges},
            {"obstacle_size_min": 2},
            {"obstacle_size_max": 2000},
            {"contour_bbox_area_thres": 0.5},
            {"cluster_bbox_area_thres": 0.0},
            {"clustering_distance": 0.1},
            {"matching_weights_file": matching_weights},
            {"contour_matching_color_ranges_file": contour_matching_color_ranges},
            {"is_sim": True},
            {"label_list": True}
        ]
    )

    bbox_project_pcloud_node_far_left = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="bbox_project_pcloud",
        output="screen",
        remappings=[
            ("camera_info_topic", "/wamv/sensors/cameras/far_left_camera_sensor/camera_info"),
            ("camera_topic", "/wamv/sensors/cameras/far_left_camera_sensor/image_raw"),
            ("lidar_topic", "point_cloud/filtered"),
            ("bounding_boxes", "bounding_boxes/far_left"),
        ],
        parameters=[
            {"camera_name": "back_left"},
            {"base_link_frame": "wamv/wamv/base_link"},
            {"bbox_object_margin": 0.0},
            {"color_label_mappings_file": color_buoy_label_mappings},
            {"color_ranges_file": color_ranges},
            {"obstacle_size_min": 2},
            {"obstacle_size_max": 2000},
            {"contour_bbox_area_thres": 0.5},
            {"cluster_bbox_area_thres": 0.0},
            {"clustering_distance": 0.1},
            {"matching_weights_file": matching_weights},
            {"contour_matching_color_ranges_file": contour_matching_color_ranges},
            {"is_sim": True},
            {"label_list": True}
        ]
    )
    
    bbox_project_pcloud_node_front_right = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="bbox_project_pcloud",
        output="screen",
        remappings=[
            ("camera_info_topic", "/wamv/sensors/cameras/front_right_camera_sensor/camera_info"),
            ("camera_topic", "/wamv/sensors/cameras/front_right_camera_sensor/image_raw"),
            ("lidar_topic", "point_cloud/filtered"),
            ("bounding_boxes", "bounding_boxes/front_right"),
        ],
        parameters=[
            {"camera_name": "back_right"},
            {"base_link_frame": "wamv/wamv/base_link"},
            {"bbox_object_margin": 0.0},
            {"color_label_mappings_file": color_buoy_label_mappings},
            {"color_ranges_file": color_ranges},
            {"obstacle_size_min": 2},
            {"obstacle_size_max": 2000},
            {"contour_bbox_area_thres": 0.5},
            {"cluster_bbox_area_thres": 0.0},
            {"clustering_distance": 0.1},
            {"matching_weights_file": matching_weights},
            {"contour_matching_color_ranges_file": contour_matching_color_ranges},
            {"is_sim": True},
            {"label_list": True}
        ]
    )

    multicam_detection_merge_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="multicam_detection_merge.py",
        output="screen",
        # arguments=['--ros-args', '--log-level', 'debug'],
        remappings = [
            ("detections/merged", "obstacle_map/local"),
        ],
        parameters = [
            {"enable_front": True},
            {"enable_back_left": True},
            {"enable_back_right": True},
            {"individual": True},
            {"approximate": False},
            {"delay": 0.1},
            {"duplicate_thres": 0.3},
            {"angle_thres": 15.0},
        ]
    )

    ransac_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="ransac_detector",
        output="screen",
        remappings=[
        ],
        parameters=[
            {"ransac_params_file": ransac_params},
            # {"label_mappings_file": buoy_label_mappings},
            {"label_mappings_file": shape_label_mappings},
        ]
    )

    odometry_publisher_node = launch_ros.actions.Node(
        package = "all_seaing_driver",
        executable = "odometry_publisher.py",
        output = "screen",
        remappings=[
            ("gps_topic", "/wamv/sensors/gps/gps/fix"),
            ("odom_topic", "odometry/filtered"),
            ("odometry/gps", "odometry/gps_sim"),
        ],
        parameters=[
            {"datum": [lat, lon, 0.0]},
            # {"yaw_offset": np.pi/2.0},
            # {"odom_yaw_offset": np.pi/2.0},
            {"yaw_offset": 0.0},
            {"odom_yaw_offset": 0.0},
            {"utm_zone": utm}, # 19 for Boston, 17 for Florida
            {"publish_tf": False},
            {"base_link_frame": "wamv/wamv/base_link"},
            {"use_sim_time": True},
        ]
    )

    object_tracking_map_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="object_tracking_map",
        output="screen",
        # arguments=['--ros-args', '--log-level', 'debug'],
        remappings=[
            ("detections", "obstacle_map/local"),
            # ("odometry/filtered", "odometry/gps_sim"),
            ("odometry/filtered", "odometry/integrated"),
        ],
        parameters=[slam_real_params],
    )

    slam_node = launch_ros.actions.Node(
        package="all_seaing_perception",
        executable="factor_graph_slam",
        output="screen",
        # arguments=['--ros-args', '--log-level', 'debug'],
        remappings=[
            ("detections", "obstacle_map/local"),
            # ("odometry/filtered", "odometry/gps_sim"),
            ("odometry/filtered", "odometry/integrated"),
        ],
        parameters=[slam_factor_graph_params],
    )

    rviz_node = launch_ros.actions.Node(
        package="rviz2",
        executable="rviz2",
        parameters=[
            {"use_sim_time": True},
        ],
        arguments=[
            "-d",
            os.path.join(bringup_prefix, "rviz", "dashboard.rviz"),
        ],
        condition=IfCondition(launch_rviz),
    )

    control_mux = launch_ros.actions.Node(
        package="all_seaing_controller",
        executable="control_mux.py",
    )

    controller_server = launch_ros.actions.Node(
        package="all_seaing_controller",
        executable="controller_server.py",
        parameters=[
            {"global_frame_id": "map"},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"Kpid_x": [1.0, 0.0, 0.0]},
            {"Kpid_y": [1.0, 0.0, 0.0]},
            {"Kpid_theta": [1.0, 0.0, 0.0]},
            {"max_vel": [5.0, 3.0, 1.5]},
            {"avoid_max_dist": 15.0},
            {"avoid_vel_coeff": 3.0},
            {"rot_avoid_vel_coeff": 3.0},
            {"avoid_rot_vel_mag": True},
        ],
        output="screen",
    )

    a_star_server = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="a_star_server",
        output="screen",
    )

    navigation_server = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="navigation_server.py",
        parameters=[
            {"global_frame_id": "map"},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"avoid_obs": True},
        ],
        output="screen",
    )

    navigation_server_nomap = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="navigation_server_nomap.py",
        parameters=[
            {"global_frame_id": "map"},
            {"robot_frame_id": "wamv/wamv/base_link"},
        ],
        output="screen",
    )

    navigation_server_tangent = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="navigation_server_tangent.py",
        parameters=[
            {"global_frame_id": "map"},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"forward_dist": 15.0},
            {"avoid_obs": True},
            {"avoid_max_dist": 15.0},
            {"avoid_vel_coeff": 3.0},
            {"rot_avoid_vel_coeff": 3.0},
            {"avoid_rot_vel_mag": True},
        ],
        output="screen",
    )

    navigation_server_continuous = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="navigation_server_continuous.py",
        parameters=[
            {"global_frame_id": "map"},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"default_forward_speed": 10.0},
            {"Kpid_theta": [3.0, 0.0, 0.0]},
            {"max_vel": [10.0, 3.0, 1.5]},
            {"avoid_obs": True},
            {"avoid_max_dist": 15.0},
            {"avoid_vel_coeff": 3.0},
            {"rot_avoid_vel_coeff": 3.0},
            {"avoid_rot_vel_mag": True},
            {"forward_dist": 5.0},
        ],
        output="screen",
    )

    grid_map_generator = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="grid_map_generator.py",
        parameters=[
            {"global_frame_id": "map"},
            {"timer_period": 1.0},
            {"grid_dim": [800, 800]},
            {"grid_resolution": 0.3},
            {"inflate_dist": 2.5},
            {"inv_decay_rate": 1.2},
            {"default_lidar_range": 40.0},
            {"bayesian": True},
            {"prob_occ_occ": 0.95},
            {"prob_occ_non_occ": 0.35},
            {"prior_occ": 0.45},
        ],
        remappings=[
            ("scan", "/wamv/sensors/lidars/lidar_wamv_sensor/scan"),
            ("odometry/filtered", "odometry/tracked"),
        ]
    )

    onshore_node = launch_ros.actions.Node(
        package="all_seaing_driver",
        executable="onshore_node.py",
        parameters=[
            {"joy_x_scale": 3.0},
            {"joy_y_scale": -2.0},
            {"joy_ang_scale": -1.5},
        ],
        output="screen",
    )

    heartbeat_reporter = launch_ros.actions.Node(
        package="all_seaing_driver",
        executable="comm_protocol_reporter.py",
        remappings=[
        ],
        parameters=[
            {"port": "/dev/ttyACM0"},
            {"is_sim": True},
        ],
        output="screen",
    )
    
    entry_gates = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="entry_gates.py",
        parameters=[
            {"is_sim": True},
            {"red_left": True},
            {"color_label_mappings_file": color_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 50.0},
            # {"gate_dist_back": 5.0},
            {"gate_probe_dist": 10.0},
            {"gate_dist_thres": 50.0},
        ],
        remappings=[
        ]
    )

    follow_buoy_path = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="follow_buoy_path.py",
        parameters=[
            {"is_sim": True},
            {"red_left": True},
            {"color_label_mappings_file": color_label_mappings},
            {"search_task_radius": 50.0},
            {"robot_frame_id": "wamv/wamv/base_link"},
            # {"midpoint_pair_forward_dist": 5.0},
            {"gate_dist_thres": 50.0},
            {"green_buoy_loop_count": 2},
            {"forward_dist": 10.0},
            {"max_turn_vel": [5.0, 0.0, 1.0]},
            {"turn_pid": [0.5, 0.0, 0.0]},
        ],
        remappings=[
            ("odometry/filtered", "odometry/tracked"),
        ]
    )

    speed_challenge = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="speed_challenge.py",
        parameters=[
            {"is_sim": True},
            {"red_left": True},
            {"color_label_mappings_file": color_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 50.0},
            {"probe_distance": 30.0},
            # {"init_gate_dist": 5.0},
            # {"gate_dist_back": 5.0},
            {"gate_dist_thres": 50.0},
            {"max_turn_vel": [5.0, 0.0, 1.0]},
            {"turn_pid": [0.5, 0.0, 0.0]},
        ],
        remappings=[
            ("odometry/filtered", "odometry/tracked"),
        ]
    )

    docking = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="docking.py",
        parameters=[
            {"is_sim": True},
            # {"shape_label_mappings_file": buoy_label_mappings},
            {"shape_label_mappings_file": shape_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 100.0},
            {"dock_width": 2.0},
            {"dock_length": 11.0},
            {"wpt_banner_dist": 12.0},
            {"navigation_dist_thres": 15.0},
            {"duplicate_dist": 0.3},
            {"update_slot_dist_thres": 3.0},
            {"docked_xy_thres": 1.0},
            {"Kpid_x": [0.75, 0.0, 0.0]},
            {"Kpid_y": [0.75, 0.0, 0.0]},
            {"Kpid_theta": [0.75, 0.0, 0.0]},
            {"max_vel": [2.0, 1.0, 0.4]},
            {"avoid_max_dist": 5.0},
            {"avoid_vel_coeff": 3.0},
            {"rot_avoid_vel_coeff": 3.0},
            {"avoid_rot_vel_mag": True},
            {"docking_offset": 1.0},
            {"forward_docking_time": 2.0},
            {"backward_undocking_time": 6.0},
            {"forward_docking_vel": 2.0},
            {"backward_undocking_vel": 2.0},
        ],
        remappings=[
            
        ],
    )
    
    mechanism_navigation = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="mechanism_navigation.py",
        parameters=[
            {"is_sim": True},
            # {"shape_label_mappings_file": buoy_label_mappings},
            {"shape_label_mappings_file": shape_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 100.0},
            {"wpt_banner_dist": 10.0},
            {"navigation_dist_thres": 25.0},
            # {"update_target_dist_thres": 3.0},
            {"shooting_xy_thres": 1.0},
            {"shooting_theta_thres": 10.0},
            {"duplicate_dist": 0.7},
            {"choose_every": 10},
            {"Kpid_x": [0.75, 0.0, 0.0]},
            {"Kpid_y": [0.75, 0.0, 0.0]},
            {"Kpid_theta": [0.75, 0.0, 0.0]},
            {"max_vel": [1.0, 1.0, 0.3]},
        ],
        remappings=[
            
        ],
    )

    return_home = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="return_home.py",
        parameters=[
            {"is_sim": True},
            {"red_left": False},
            {"color_label_mappings_file": color_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 50.0},
            # {"gate_dist_back": 5.0},
            {"gate_probe_dist": 10.0},
            {"gate_dist_thres": 50.0},
        ],
        remappings=[
        ]
    )

    harbor_alert = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="harbor_manual.py",
        parameters=[
            {"is_sim": True},
            {"color_label_mappings_file": color_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"search_task_radius": 50.0},
            # {"buoy_dist_thres": 40.0},
            {"stationkeep_dist": 5.0},
        ],
        remappings=[
        ]
    )

    sound_signal_node = launch_ros.actions.Node(
        package="all_seaing_driver",
        executable="sound_signal_detector.py",
        parameters=[
            {"target_freq": 600.0},
        ],
    )

    follow_buoy_pid = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="follow_buoy_pid.py",
        parameters=[
            {"is_sim": True},
            {"color_label_mappings_file": color_label_mappings},
        ],
        remappings=[
            (
                "camera_info",
                "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"
            ),
        ],
    )

    speed_challenge_pid = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="speed_challenge_pid.py",
        parameters=[
            {"is_sim": True},
            {"color_label_mappings_file": color_label_mappings},
        ],
        remappings=[
            (
                "camera_info",
                "/wamv/sensors/cameras/front_left_camera_sensor/camera_info"
            ),
            (
                "imu",
                "/wamv/sensors/imu/imu/data"
            ),
        ],
    )

    docking_fallback = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="docking_fallback.py",
        parameters=[
            {"is_sim": True},
            # {"shape_label_mappings_file": buoy_label_mappings},
            {"shape_label_mappings_file": shape_label_mappings},
            {"robot_frame_id": "wamv/wamv/base_link"},
            {"dock_width": 2.0},
            {"dock_length": 11.0},
        ],
        remappings=[
            
        ],
    )

    run_tasks = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="run_tasks.py",
        remappings=[
            ("odometry/gps", "odometry/gps_sim"),
        ],
        parameters=[
            {"is_sim": True},
            {"red_left": True},
            {"color_label_mappings_file": color_label_mappings},
            {"task_locations_file": task_locations},
            {"robot_frame_id": "wamv/wamv/base_link"},
        ]
    )

    task_init_server = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="task_init.py",
        parameters=[
            {"is_sim": True},
            {"timer_period": 1.0},
        ],
    )

    delivery_server = launch_ros.actions.Node(
        package="all_seaing_autonomy",
        executable="delivery_server.py",
        parameters=[
            {"is_sim": True},
            {"shape_label_mappings_file": shape_label_mappings},
        ]
    )

    rviz_waypoint_sender = launch_ros.actions.Node(
        package="all_seaing_navigation",
        executable="rviz_waypoint_sender.py",
        parameters=[
            {"xy_threshold": 10.0},
            {"theta_threshold": 180.0},
            {"use_waypoint_client": use_waypoint_client},
            {"is_stationary": False},
        ],
    )

    map_to_odom = launch_ros.actions.Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--frame-id",
            "map",
            "--child-frame-id",
            "odom",
        ],
    )

    wamv_base_link = launch_ros.actions.Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--frame-id",
            "wamv/wamv/base_link",
            "--child-frame-id",
            "base_link",
        ],
    )

    keyboard_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([driver_prefix, "/launch/keyboard.launch.py"]),
    )

    extra_gz_args = "-v -s 0" if no_gui == "true" else "-v 0"
    sim_urdf = f"{description_prefix}/urdf/xdrive_wamv/wamv_target.urdf"
    if sensors == "light":
        sim_urdf = light_sensor_urdf(sim_urdf)
    sim_ld = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([vrx_gz_prefix, "/launch/competition.launch.py"]),
        launch_arguments={
            # "world": "rb2025/rb2025_task1_task2.sdf",
            "world": world,
            # "world": "follow_path_task.sdf",
            # "world": "speed_course_world.sdf",
            # "world": "scan_dock_deliver_task.sdf",
            # "world": "roboboat_full_course.sdf",
            "urdf": sim_urdf,
            "extra_gz_args": extra_gz_args,
        }.items(),
    )

    # Foxglove bridge for the control panel's live views / recorder and Foxglove (ws://localhost:8765),
    # on loopback only: the sim's data stays on this machine
    foxglove_ld = IncludeLaunchDescription(
        XMLLaunchDescriptionSource(os.path.join(get_package_share_directory("foxglove_bridge"), "launch",
                                                "foxglove_bridge_launch.xml")),
        launch_arguments={"port": "8765", "address": "127.0.0.1", "use_sim_time": "true"}.items(),
    )

    # Task servers that the `tasks` launch argument can select, by name. Every task server
    # idles at 30-40% of a CPU core, so starting only the one under test speeds up the simulation.
    task_servers = {
        "entry_gates": entry_gates,
        "follow_buoy_path": follow_buoy_path,
        "speed_challenge": speed_challenge,
        "docking": docking,
        "mechanism_navigation": mechanism_navigation,
        "return_home": return_home,
        "harbor_alert": harbor_alert,
        "delivery_server": delivery_server,
        "follow_buoy_pid": follow_buoy_pid,
        "speed_challenge_pid": speed_challenge_pid,
        "docking_fallback": docking_fallback,
    }
    # "all" keeps the set that this launch file has always started (no PID fallbacks)
    default_tasks = ["entry_gates", "follow_buoy_path", "speed_challenge", "docking",
                     "mechanism_navigation", "return_home", "harbor_alert", "delivery_server"]
    requested_tasks = [name.strip() for name in tasks.split(",") if name.strip()]
    if requested_tasks == ["all"]:
        requested_tasks = default_tasks
    elif requested_tasks == ["none"]:
        requested_tasks = []
    unknown_tasks = [name for name in requested_tasks if name not in task_servers]
    if unknown_tasks:
        raise RuntimeError(
            f"Unknown task server(s) in tasks:={tasks}: {unknown_tasks}. "
            f"Use 'all', 'none', or a comma-separated list of: {', '.join(task_servers)}"
        )
    selected_task_servers = [task_servers[name] for name in requested_tasks]

    # The task manager (run_tasks.py) runs the hard-coded task list and waits for every server in
    # it, so by default it only starts together with the full set of task servers. Without it,
    # start a task by hand: ros2 action send_goal /<action_name> all_seaing_interfaces/action/Task "{}"
    start_task_manager = (task_manager == "true") or (task_manager == "auto" and tasks.strip() == "all")
    task_manager_nodes = [run_tasks, task_init_server] if start_task_manager else []

    return [
        foxglove_ld,
        ekf_node,
        navsat_node,
        controller_node,
        controller_server,
        obstacle_detector_raw_node,
        obstacle_detector_unlabeled_node,
        color_segmentation_node,
        # color_segmentation_node_far_left,
        # color_segmentation_node_front_right,
        # ycrcb_color_segmentation_node,
        # buoy_yolo_node,
        point_cloud_filter_node,
        point_cloud_filter_obstacle_node,
        bbox_project_pcloud_node,
        # bbox_project_pcloud_node_far_left,
        # bbox_project_pcloud_node_front_right,
        # multicam_detection_merge_node,
        ransac_node,
        odometry_publisher_node,
        # object_tracking_map_node,
        slam_node,
        rviz_node,
        control_mux,
        a_star_server,
        # navigation_server,
        # navigation_server_nomap,
        # navigation_server_tangent,
        navigation_server_continuous,
        grid_map_generator,
        onshore_node,
        heartbeat_reporter,
        *task_manager_nodes,
        *selected_task_servers,
        sound_signal_node,
        rviz_waypoint_sender,
        # map_to_odom,
        wamv_base_link,
        keyboard_ld,
        sim_ld,
        # perception_eval_node,
    ]

def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "launch_rviz", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "no_gui", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "use_waypoint_client", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "world",
                default_value="rb2025/follow_path_new.sdf",
                description="Simulation world: an SDF file under vrx_gz/worlds, "
                "e.g. rb2025/entry_gates.sdf or rb2025/safe_passage_draft.sdf",
            ),
            DeclareLaunchArgument(
                "tasks",
                default_value="all",
                description="Task servers to start: 'all', 'none', or a comma-separated list "
                "(entry_gates, follow_buoy_path, speed_challenge, docking, mechanism_navigation, "
                "return_home, harbor_alert, delivery_server, follow_buoy_pid, speed_challenge_pid, "
                "docking_fallback)",
            ),
            DeclareLaunchArgument(
                "sensors",
                default_value="full",
                choices=["full", "light"],
                description="'light' lowers the simulated camera frame rates (used camera 10 Hz, "
                "unused cameras 1 Hz) so the simulation runs faster on machines without a "
                "dedicated GPU. Resolution and LiDAR are unchanged",
            ),
            DeclareLaunchArgument(
                "task_manager",
                default_value="auto",
                choices=["auto", "true", "false"],
                description="Start run_tasks.py and task_init.py. 'auto' starts them only when "
                "tasks is 'all'",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
