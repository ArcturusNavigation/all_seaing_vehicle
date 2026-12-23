#!/usr/bin/env python3
"""
RoboBoat 2027 Autonomous Navigation Demonstration: drive through two red/green gates in a row (red on the
left) without touching a buoy, then stop. The guidance is in gate_navigator.py; this node connects it to ROS.

Needs only the cameras' bounding boxes and the boat's motion (odometry TF). Every box gives a bearing and,
from its height and the buoy's real height, a range. LiDAR-camera fusion, SLAM and maps are not used.

Actions:      nav_demo (Task), search_nav_demo (Search, always declined: this task needs no search)
Subscribes:   <camera>/bounding_boxes (LabeledBoundingBox2DArray) and <camera>/camera_info (CameraInfo) for every
              name in the parameter `cameras`; remap them in the launch file
              heartbeat (Heartbeat): the task waits while the boat is in teleop or e-stopped
              imu (sensor_msgs/Imu): only its heading, only while the odometry TF is missing
              obstacle_map/raw (ObstacleMap, LiDAR, optional, see use_lidar): only to not run into things
Publishes:    control_options (ControlOption, priority 1), nav_demo_markers (MarkerArray, in the pose frame)
TF:           the first of `pose_frames` that has a transform to robot_frame_id when the task starts;
              the frame of every camera (the boxes' header.frame_id, see optical_frames) to robot_frame_id
Parameters:   below, and every field of GateNavigatorConfig (units and meaning are documented there).
              all_seaing_bringup/config/course/nav_demo_{real,sim}.yaml have the values for the boat and VRX.

Without boxes the boat goes straight ahead and stops after search_distance; without odometry it dead-reckons.

Usage:        ros2 launch all_seaing_bringup nav_demo.launch.py
              ros2 action send_goal /nav_demo all_seaing_interfaces/action/Task "{}"
"""
import math
import threading
import time
from dataclasses import fields, replace

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Imu
from tf2_ros import TransformException
from tf_transformations import euler_from_quaternion, quaternion_matrix
from visualization_msgs.msg import Marker, MarkerArray

from all_seaing_autonomy.gate_navigator import GateNavigator, GateNavigatorConfig, NavState
from all_seaing_common.task_server_base import TaskServerBase
from all_seaing_interfaces.msg import Heartbeat, LabeledBoundingBox2DArray, ObstacleMap

# optical frame (x right, y down, z forward) -> camera body frame (x forward, y left, z up)
OPTICAL_TO_BODY = np.array([[0.0, 0.0, 1.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]])


def heading_of(q):
    return euler_from_quaternion([q.x, q.y, q.z, q.w])[2]


class NavDemo(TaskServerBase):
    def __init__(self):
        super().__init__(server_name="nav_demo_server", action_name="nav_demo", search_action_name="search_nav_demo")

        def param(name, default):
            return self.declare_parameter(name, default).value

        self.cameras = param("cameras", ["front"])
        self.pose_frames = param("pose_frames", ["odom_rf2o", "map"])
        # The guidance works at the size of the real course and boat. VRX's boat is larger, and so is its course:
        # everything measured is divided by this, velocity commands are multiplied by it. 1.0 on the boat.
        self.length_scale = param("length_scale", 1.0)
        self.wait_for_auto = param("wait_for_auto", True)  # False: ignore the heartbeat
        self.use_lidar = param("use_lidar", True)
        # Box -> color. Labels are names in color_label_mappings_file; all others don't count as buoys, except
        # other_labels, which count as buoys of unknown color (red looks yellow under glare).
        with open(param("color_label_mappings_file", ""), "r") as f:
            mapping = yaml.safe_load(f)
        self.colors = {}
        for name, color in (("red_labels", "red"), ("green_labels", "green"), ("other_labels", None)):
            for label in param(name, [""]):
                if label:
                    self.colors[mapping[label]] = color
        # The images' frame_id is an optical frame on the boat, but VRX's is the camera's body frame (x forward)
        self.optical_frames = param("optical_frames", True)
        # Box -> range
        self.buoy_height = param("buoy_height", 0.3)  # visible height [m]; corrected on the way through gate 1
        self.buoy_aspect = param("buoy_aspect", 1.0)  # width / height, used when a box is cut off or hidden
        self.max_range = param("max_range", 25.0)
        self.min_box_px = param("min_box_px", 6)  # smaller boxes are ignored
        self.max_box_aspect = param("max_box_aspect", 3.0)  # wider or taller boxes aren't buoys (reflections)
        self.min_probability = param("min_probability", 0.0)

        config = {}
        for field in fields(GateNavigatorConfig):
            default = list(field.default) if isinstance(field.default, tuple) else field.default
            value = param(field.name, default)
            config[field.name] = tuple(value) if isinstance(field.default, tuple) else value
        self.config = GateNavigatorConfig(**config)

        self.lock = threading.Lock()
        self.seen_cameras = set()  # that have sent boxes
        self.new_boxes = []  # (camera, message) since the last tick
        self.camera_info = {}
        self.camera_tf = {}  # camera frame -> 4x4 matrix to the robot frame
        self.points = None
        self.imu_heading = None
        self.heartbeat = None
        self.nav = None
        self.state = None

        group = ReentrantCallbackGroup()
        for camera in self.cameras:
            self.create_subscription(LabeledBoundingBox2DArray, f"{camera}/bounding_boxes",
                                     lambda msg, camera=camera: self.boxes_callback(camera, msg), 10,
                                     callback_group=group)
            self.create_subscription(CameraInfo, f"{camera}/camera_info",
                                     lambda msg, camera=camera: self.camera_info.update({camera: msg}),
                                     qos_profile_sensor_data, callback_group=group)
        self.create_subscription(Heartbeat, "heartbeat", self.heartbeat_callback, 10, callback_group=group)
        self.create_subscription(Imu, "imu", self.imu_callback, qos_profile_sensor_data, callback_group=group)
        self.create_subscription(ObstacleMap, "obstacle_map/raw", self.lidar_callback, 10, callback_group=group)
        self.nav_marker_pub = self.create_publisher(MarkerArray, "nav_demo_markers", 10)

    # ---------------------------------------------------------------- inputs

    def boxes_callback(self, camera, msg):
        self.status.count(f"boxes/{camera}", len(msg.boxes))
        self.seen_cameras.add(camera)
        with self.lock:
            self.new_boxes.append((camera, msg))
            del self.new_boxes[:-10]

    def heartbeat_callback(self, msg):
        self.heartbeat = msg

    def imu_callback(self, msg):
        self.imu_heading = heading_of(msg.orientation)

    def lidar_callback(self, msg):
        if self.use_lidar:
            with self.lock:
                self.points = [(p.x / self.length_scale, p.y / self.length_scale) for ob in msg.obstacles
                               for p in ob.local_chull.polygon.points]

    def get_camera_tf(self, frame):
        """4x4 transform from a camera's optical frame to the robot frame, None if unknown."""
        if frame not in self.camera_tf:
            try:
                tf = self.tf_buffer.lookup_transform(self.robot_frame_id, frame, rclpy.time.Time()).transform
            except TransformException as ex:
                self.status.count("no_camera_tf")
                self.get_logger().warn(f"No transform to camera {frame}: {ex}", throttle_duration_sec=5.0)
                return None
            matrix = quaternion_matrix([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w])
            matrix[:3, 3] = [tf.translation.x, tf.translation.y, tf.translation.z]
            self.camera_tf[frame] = matrix if self.optical_frames else matrix @ OPTICAL_TO_BODY
        return self.camera_tf[frame]

    def boxes_to_detections(self, camera, msg):
        """Boxes of one image -> [(color, bearing, range)] relative to the robot frame, None if not usable."""
        info = self.camera_info.get(camera)
        if info is None:
            self.status.count("no_camera_info")
            self.get_logger().warn(f"No camera_info of {camera}", throttle_duration_sec=5.0)
            return None
        to_robot = self.get_camera_tf(msg.header.frame_id or info.header.frame_id)
        if to_robot is None:
            return None
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        detections = []
        for box in msg.boxes:
            w, h = float(box.max_x - box.min_x), float(box.max_y - box.min_y)
            reason = None
            if box.label not in self.colors:
                reason = "label"
            elif min(w, h) < self.min_box_px:
                reason = "too_small"
            elif max(w, h) > self.max_box_aspect * min(w, h) * max(self.buoy_aspect, 1 / self.buoy_aspect):
                reason = "shape"
            elif 0.0 < box.probability < self.min_probability:
                reason = "probability"
            if reason is not None:
                self.status.count(f"boxes_rejected/{reason}")
                continue
            # a box cut off by the image border is too short or too narrow: use the larger estimate
            size = max(h / fy, w / fx / self.buoy_aspect)
            depth = self.buoy_height / size
            u, v = (box.min_x + box.max_x) / 2, (box.min_y + box.max_y) / 2
            point = to_robot @ np.array([(u - cx) / fx * depth, (v - cy) / fy * depth, depth, 1.0])
            dist = math.hypot(point[0], point[1]) / self.length_scale
            if dist > self.max_range:
                self.status.count("boxes_rejected/range")
                continue
            detections.append((self.colors[box.label], math.atan2(point[1], point[0]), dist))
        return detections

    def get_pose(self):
        """(x, y, heading) in self.pose_frame; (None, None, heading) if only the IMU works; None if nothing does."""
        if self.pose_frame is not None:
            try:
                tf = self.tf_buffer.lookup_transform(self.pose_frame, self.robot_frame_id, rclpy.time.Time()).transform
                return tf.translation.x / self.length_scale, tf.translation.y / self.length_scale, \
                    heading_of(tf.rotation)
            except TransformException:
                pass
        self.status.count("no_pose")
        return None if self.imu_heading is None else (None, None, self.imu_heading)

    def is_autonomous(self):
        if not self.wait_for_auto:
            return True
        return self.heartbeat is not None and not self.heartbeat.in_teleop and not self.heartbeat.e_stopped

    # ---------------------------------------------------------------- task

    def should_accept_task(self, goal_request):
        return True

    def search_goal_callback(self, goal_request):
        return rclpy.action.GoalResponse.REJECT

    def init_setup(self):
        self.pose_frame = next((f for f in self.pose_frames if self.tf_buffer.can_transform(
            f, self.robot_frame_id, rclpy.time.Time())), None)
        if self.pose_frame is None:
            self.get_logger().warn(f"No transform from any of {self.pose_frames}: dead reckoning")
        self.log_event("INFO", "nav_demo_start", pose_frame=self.pose_frame, cameras=list(self.seen_cameras),
                       lidar=self.points is not None)
        # with a single camera gate 1 can be out of view although gate 2 is in view
        config = self.config
        if len(self.seen_cameras) < 2:
            config = replace(config, look_around_first=True)
        self.nav = GateNavigator(config, log=self.log_decision)
        self.state = self.nav.state
        self.was_autonomous = None
        self.last_log = None
        with self.lock:
            self.new_boxes, self.points = [], None
        self.mark_successful()

    def log_decision(self, event, **data):
        self.get_logger().info(f"{event} {data}")
        self.log_event("INFO", event, **data)

    def control_loop(self):
        autonomous = self.is_autonomous()
        if autonomous != self.was_autonomous:
            self.log_decision("nav_demo_autonomous" if autonomous else "nav_demo_waiting_for_autonomous")
            self.was_autonomous = autonomous
        with self.lock:
            boxes, self.new_boxes = self.new_boxes, []
            points, self.points = self.points, None
        if not autonomous:
            self.nav.pause()
            self.send_vel_cmd(0.0, 0.0, 0.0)
            return

        # boxes of all cameras since the last tick; the front camera defines how often a buoy could be seen
        detections, stamp = None, None
        for camera, msg in boxes:
            found = self.boxes_to_detections(camera, msg)
            if found is None or (not found and camera != self.cameras[0]):
                continue
            detections = (detections or []) + found
            stamp = msg.header.stamp
        now = self.get_clock().now()
        age = None
        if stamp is not None:
            age = (now - rclpy.time.Time.from_msg(stamp, clock_type=now.clock_type)).nanoseconds * 1e-9
            self.status.timing("detection_age_ms", age * 1e3)
            if not 0.0 <= age < 1.0:  # clocks don't agree
                age = None

        # the command must not depend on the wall clock: the sim can be slower than real time
        cmd = self.nav.update(now.nanoseconds * 1e-9, self.get_pose(), detections, points, age)
        self.send_vel_cmd(cmd.vx * self.length_scale, cmd.vy * self.length_scale, cmd.wz)
        self.state = self.nav.state
        self.log_estimate(now.nanoseconds * 1e-9, cmd)
        self.publish_markers()
        if self.nav.state == NavState.DONE:
            self.stop_boat()
            self.mark_successful()
        elif self.nav.state == NavState.FAILED:
            self.get_logger().warn(f"nav_demo failed: {self.nav.reason}")
            self.stop_boat()
            self.mark_unsuccessful()

    def log_estimate(self, t, cmd):
        """Twice per second, what the guidance believes and does (run log): pose [m, m, deg], command, gate, buoys."""
        if self.last_log is not None and 0.0 <= t - self.last_log < 0.5:
            return
        self.last_log = t
        nav, gate = self.nav, self.nav.gate

        def rounded(values):
            return [round(float(v), 2) for v in values]

        self.log_event("DEBUG", "nav_demo_estimate", state=nav.state.name,
                       estimate=rounded((*nav.pos, math.degrees(nav.yaw))), position_known=nav.position_known,
                       cmd=rounded((cmd.vx, cmd.vy, cmd.wz)),
                       gate=None if gate is None else rounded((*gate.left, *gate.right)),
                       along_left=None if gate is None else rounded(gate.coords(nav.pos)),
                       buoys=[rounded(b.pos) + [b.votes["red"], b.votes["green"], b.votes[None]]
                              for b in nav.memory.trusted()])

    def stop_boat(self):
        """Zero velocity several times: the x-drive controller keeps its last command and smooths it."""
        for _ in range(15):
            self.send_vel_cmd(0.0, 0.0, 0.0)
            time.sleep(self.timer_period)

    def execute_callback(self, goal_handle):
        try:
            return super().execute_callback(goal_handle)
        finally:  # also when cancelled, aborted by a new goal, or crashed
            self.stop_boat()

    def publish_markers(self):
        """Known buoys (in their color, transparent if not trusted), the target gate and the path through it."""
        markers = [Marker(action=Marker.DELETEALL)]

        def add(kind, scale, rgba, points=None, pos=None):
            marker = Marker(type=kind, id=len(markers), ns="nav_demo")
            marker.header.frame_id = self.pose_frame or self.robot_frame_id
            marker.scale.x = marker.scale.y = marker.scale.z = scale * self.length_scale
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = rgba
            marker.pose.orientation.w = 1.0
            k = self.length_scale
            if pos is not None:
                marker.pose.position.x, marker.pose.position.y = k * float(pos[0]), k * float(pos[1])
            marker.points = [Point(x=k * float(p[0]), y=k * float(p[1])) for p in points or []]
            markers.append(marker)

        for track in self.nav.memory.tracks:
            r, g, b = {"red": (1.0, 0.0, 0.0), "green": (0.0, 1.0, 0.0)}.get(track.color, (0.7, 0.7, 0.7))
            trusted = track.sightings >= self.config.min_sightings
            add(Marker.SPHERE, 2 * self.config.buoy_radius, (r, g, b, 1.0 if trusted else 0.3), pos=track.pos)
        gate = self.nav.gate
        if gate is not None:
            add(Marker.LINE_STRIP, 0.05, (1.0, 1.0, 0.0, 1.0), [gate.left, gate.right])
            add(Marker.LINE_STRIP, 0.05, (0.0, 0.6, 1.0, 1.0),
                [gate.center - self.config.align_dist * gate.dir, gate.center + gate.dir])
        self.nav_marker_pub.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = NavDemo()
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
