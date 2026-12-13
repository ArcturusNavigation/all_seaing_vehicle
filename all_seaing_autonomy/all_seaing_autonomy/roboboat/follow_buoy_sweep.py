#!/usr/bin/env python3
"""
Follow-path variant that sweeps buoys instead of following gate pairs.

Algorithm
---------
1. RED SWEEP
   - Look at all red buoys, find the two edge ones (leftmost / rightmost in the robot frame).
   - If the left edge buoy is higher (further forward) than the right one, start at the right
     edge and the global direction is "right". Otherwise start at the left edge and the
     global direction is "left". (i.e. start at whichever edge buoy is lower.)
   - Repeatedly go to the next closest unvisited red buoy until every red has been passed.
2. If there are green buoys that were not passed during the red sweep, run the exact same
   sweep over the leftover greens.
3. Otherwise (or afterwards) go to the end buoy and finish.

A buoy counts as "passed" when the robot reaches its waypoint, or when the robot simply
drives within `pass_radius` of it (so greens passed on the way don't need a second sweep).
"""
import rclpy
from rclpy.executors import MultiThreadedExecutor

from all_seaing_interfaces.msg import ObstacleMap, Obstacle
from ament_index_python.packages import get_package_share_directory
from all_seaing_common.task_server_base import TaskServerBase
from all_seaing_common.report_pb2 import ObjectDetected, ObjectType, Color, TaskType
from all_seaing_autonomy.buoy_utils import ob_coords, split_buoys, replace_closest

import math
import os
import time
import yaml
import numpy as np
from enum import Enum


class SweepPhase(Enum):
    RED_SWEEP = 1
    GREEN_SWEEP = 2
    GO_TO_END = 3


# ----------------------------------------------------------------------------
# Pure helpers (no ROS) so the selection logic is easy to test
# ----------------------------------------------------------------------------
def choose_start(local_positions):
    """
    local_positions: list of (x, y) in the robot frame (x forward, y left).
    Returns (start_index, side) where side is "left" or "right" (the global direction).
    """
    left_i = max(range(len(local_positions)), key=lambda i: local_positions[i][1])
    right_i = min(range(len(local_positions)), key=lambda i: local_positions[i][1])
    if left_i == right_i:  # only one buoy (or all at same lateral position)
        return left_i, "left" if local_positions[left_i][1] >= 0 else "right"
    # left is higher (further forward) than right -> start at the lower one, the right
    if local_positions[left_i][0] > local_positions[right_i][0]:
        return right_i, "right"
    return left_i, "left"


def nearest_index(pos, positions):
    """Index of the position closest to pos."""
    return min(range(len(positions)), key=lambda i: np.linalg.norm(positions[i] - pos))


class FollowBuoySweep(TaskServerBase):
    def __init__(self):
        # Same names as follow_buoy_path.py so this is a drop-in replacement
        super().__init__(
            server_name="follow_path_server",
            action_name="follow_buoy_path",
            search_action_name="search_followpath",
        )

        self.map_sub = self.create_subscription(
            ObstacleMap, "obstacle_map/global", self.map_cb, 10
        )

        def dbl(name, default):
            self.declare_parameter(name, default)
            return self.get_parameter(name).get_parameter_value().double_value

        self.duplicate_dist = dbl("duplicate_dist", 0.5)  # same-buoy matching distance
        self.adapt_dist = dbl("adapt_dist", 0.7)  # resend waypoint if it moved this much
        self.thresh_dist = dbl("thresh_dist", 1.5)  # waypoint reached distance
        self.pass_offset = dbl("pass_offset", 1.0)  # lateral clearance from a buoy (neg flips side)
        self.pass_radius = dbl("pass_radius", 2.0)  # driving this close to a buoy counts as passing it
        self.forward_dist = dbl("forward_dist", 5.0)  # search distance if end buoy isn't visible
        self.end_stop_dist = dbl("end_stop_dist", 1.0)  # stop this far short of the end buoy
        self.end_search_timeout = dbl("end_search_timeout", 15.0)

        bringup_prefix = get_package_share_directory("all_seaing_bringup")

        self.declare_parameter(
            "color_label_mappings_file",
            os.path.join(bringup_prefix, "config", "perception", "color_label_mappings.yaml"),
        )
        with open(self.get_parameter("color_label_mappings_file").value, "r") as f:
            label_mappings = yaml.safe_load(f)

        self.green_labels = set()
        self.red_labels = set()
        self.red_beacon_labels = set()
        self.green_beacon_labels = set()
        self.end_labels = set()

        self.declare_parameter("end_buoy_label_key", "yellow" if self.is_sim else "yellow_buoy")
        end_key = self.get_parameter("end_buoy_label_key").get_parameter_value().string_value
        if end_key in label_mappings:
            self.end_labels.add(label_mappings[end_key])
        else:
            self.get_logger().warn(f"End buoy label key '{end_key}' not in label mappings")

        if self.is_sim:
            self.green_labels.add(label_mappings["green"])
            self.red_labels.add(label_mappings["red"])
            self.green_beacon_labels.add(label_mappings["yellow"])
            self.green_beacon_labels.add(label_mappings["blue"])
        else:
            self.green_labels.add(label_mappings["green_buoy"])
            self.green_labels.add(label_mappings["green_circle"])
            self.red_labels.add(label_mappings["red_buoy"])
            self.red_labels.add(label_mappings["red_circle"])
            self.green_beacon_labels.add(label_mappings["green_indicator"])
            self.red_beacon_labels.add(label_mappings["red_indicator"])

        # Obstacle reporting (same as follow_buoy_path.py)
        self.declare_parameter(
            "latlng_locations_file",
            os.path.join(bringup_prefix, "config", "localization", "locations.yaml"),
        )
        with open(self.get_parameter("latlng_locations_file").value, "r") as f:
            self.latlng_location_mappings = yaml.safe_load(f)
        self.declare_parameter("location", "nbpark")
        self.location = self.get_parameter("location").get_parameter_value().string_value
        self.latlng_origin = self.latlng_location_mappings[self.location]
        self.tracked_buoys = []
        self.max_tracked_buoy_id = -1

        self.obstacles = None
        self.reset_state()

    # ------------------------------------------------------------------
    # State
    # ------------------------------------------------------------------
    def reset_state(self):
        self.phase = SweepPhase.RED_SWEEP
        self.visited = []  # global positions of passed buoys
        self.target_buoy = None  # obstacle we're currently heading to
        self.approach_dir = None  # unit vector, fixed when the target is chosen
        self.last_buoy_pos = None  # position of the last buoy we passed
        self.global_side = None  # "left" / "right"
        self.sweep_started = False
        self.need_send = True
        self.end_buoy = None
        self.end_search_start = None
        self.sent_end_forward = False

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def is_visited(self, buoy):
        pos = ob_coords(buoy)
        return any(np.linalg.norm(pos - v) < self.duplicate_dist for v in self.visited)

    def unvisited(self, buoys):
        return [b for b in buoys if not self.is_visited(b)]

    def mark_visited(self, pos):
        self.visited.append(np.array(pos, dtype=float))

    def mark_nearby_passed(self, buoys):
        """Any buoy the robot drives close to counts as passed (except the current target)."""
        for b in buoys:
            if self.target_buoy is not None and np.linalg.norm(
                ob_coords(b) - ob_coords(self.target_buoy)
            ) < self.duplicate_dist:
                continue
            if self.is_visited(b):
                continue
            if np.linalg.norm(ob_coords(b) - self.robot_pos) < self.pass_radius:
                self.mark_visited(ob_coords(b))

    def compute_waypoint(self):
        """
        Waypoint beside the target buoy: offset sideways (towards the inside of the
        course, away from the global-direction edge) so we pass it instead of hitting it.
        """
        pos = ob_coords(self.target_buoy)
        d = self.approach_dir
        right_normal = np.array([d[1], -d[0]])
        left_normal = -right_normal
        # buoys sit on the global-direction edge, so pass on the inside
        inward = right_normal if self.global_side == "left" else left_normal
        return pos + self.pass_offset * inward

    def send_or_continue(self, wpt, passed_check_pos=None):
        """Mirror of the send logic in follow_buoy_path.py."""
        adapt = (
            self.sent_waypoint is not None
            and np.linalg.norm(wpt - np.array(self.sent_waypoint)) > self.adapt_dist
        )
        if self.need_send or adapt:
            self.get_logger().info(f"SENDING WAYPOINT {wpt}")
            self.send_waypoint_to_server(wpt)
            self.need_send = False
        elif self.sent_waypoint is not None and (self.waypoint_rejected or self.waypoint_aborted):
            self.get_logger().info("Waypoint aborted by nav server, resending...")
            self.send_waypoint_to_server(self.sent_waypoint)
        else:
            self.move_to_waypoint_continuous(wpt)

    def reached(self, wpt):
        return (
            np.linalg.norm(wpt - self.robot_pos) <= self.thresh_dist or self.moved_to_point
        )

    # ------------------------------------------------------------------
    # Sweep logic
    # ------------------------------------------------------------------
    def pick_target(self, candidates):
        """Choose the next buoy of the sweep from the unvisited candidates."""
        if not self.sweep_started:
            local = [tuple(ob_coords(b, local=True)[:2]) for b in candidates]
            idx, self.global_side = choose_start(local)
            self.sweep_started = True
            self.get_logger().info(
                f"Starting {self.phase.name} on the {self.global_side} edge "
                f"({len(candidates)} buoys)"
            )
        else:
            positions = [ob_coords(b) for b in candidates]
            idx = nearest_index(self.last_buoy_pos, positions)

        self.target_buoy = candidates[idx]
        d = ob_coords(self.target_buoy) - self.robot_pos
        n = np.linalg.norm(d)
        self.approach_dir = d / n if n > 1e-6 else np.array([1.0, 0.0])
        self.need_send = True

    def advance_phase(self, green_buoys):
        self.target_buoy = None
        self.sweep_started = False
        self.last_buoy_pos = None
        if self.phase == SweepPhase.RED_SWEEP and self.unvisited(green_buoys):
            self.phase = SweepPhase.GREEN_SWEEP
            self.get_logger().info("Leftover green buoys, sweeping greens")
        else:
            self.phase = SweepPhase.GO_TO_END
            self.get_logger().info("Sweeps done, heading to end buoy")

    def sweep_step(self, color_buoys, green_buoys):
        candidates = self.unvisited(color_buoys)

        if self.target_buoy is None:
            if not candidates:
                self.advance_phase(green_buoys)
                return
            self.pick_target(candidates)
        else:
            # follow the buoy's latest tracked position
            self.target_buoy, _ = replace_closest(self.target_buoy, color_buoys, self.duplicate_dist)

        wpt = self.compute_waypoint()
        if self.reached(wpt):
            self.get_logger().info(f"Passed buoy at {ob_coords(self.target_buoy)}")
            self.last_buoy_pos = np.array(ob_coords(self.target_buoy), dtype=float)
            self.mark_visited(self.last_buoy_pos)
            self.target_buoy = None
            return
        self.send_or_continue(wpt)

    def end_step(self):
        ends = [o for o in self.obstacles if o.label in self.end_labels]
        if ends:
            if self.end_buoy is None:
                self.end_buoy = min(ends, key=lambda o: np.linalg.norm(ob_coords(o) - self.robot_pos))
                self.need_send = True
            else:
                self.end_buoy, _ = replace_closest(self.end_buoy, ends, self.duplicate_dist)

            pos = ob_coords(self.end_buoy)
            to_buoy = pos - self.robot_pos
            dist = np.linalg.norm(to_buoy)
            # stop a bit short of the buoy
            wpt = pos if dist < 1e-6 else pos - (to_buoy / dist) * min(self.end_stop_dist, dist)
            if np.linalg.norm(wpt - self.robot_pos) <= self.thresh_dist or self.moved_to_point:
                self.get_logger().info("Reached end buoy")
                self.mark_successful()
                return
            self.send_or_continue(wpt)
            return

        # end buoy not visible yet: push forward once, then give up after a timeout
        if self.end_search_start is None:
            self.end_search_start = time.time()
        if not self.sent_end_forward:
            x, y, heading = self.get_robot_pose()
            wpt = np.array([x, y]) + self.forward_dist * np.array([math.cos(heading), math.sin(heading)])
            self.get_logger().info("End buoy not visible, moving forward")
            self.send_waypoint_to_server(wpt)
            self.sent_end_forward = True
        elif time.time() - self.end_search_start > self.end_search_timeout:
            self.get_logger().warn("End buoy never found, finishing")
            self.mark_successful()

    # ------------------------------------------------------------------
    # Task server hooks
    # ------------------------------------------------------------------
    def report_new_obstacles(self):
        for obstacle in self.obstacles:
            if obstacle.id > self.max_tracked_buoy_id:
                new_obs = True
                for tracked_obs in self.tracked_buoys:
                    if np.linalg.norm(ob_coords(tracked_obs) - ob_coords(obstacle)) < self.duplicate_dist:
                        new_obs = False
                        break
                if new_obs:
                    self.tracked_buoys.append(obstacle)
                    if obstacle.label in self.green_beacon_labels:
                        obs_type, obs_color = ObjectType.OBJECT_LIGHT_BEACON, Color.COLOR_GREEN
                    elif obstacle.label in self.red_beacon_labels:
                        obs_type, obs_color = ObjectType.OBJECT_LIGHT_BEACON, Color.COLOR_RED
                    elif obstacle.label in self.green_labels:
                        obs_type, obs_color = ObjectType.OBJECT_BUOY, Color.COLOR_GREEN
                    elif obstacle.label in self.red_labels:
                        obs_type, obs_color = ObjectType.OBJECT_BUOY, Color.COLOR_RED
                    else:
                        obs_type, obs_color = ObjectType.OBJECT_BUOY, Color.COLOR_BLACK
                    self.report_data(ObjectDetected(
                        object_type=obs_type,
                        color=obs_color,
                        position=self.pos_to_latlng(self.latlng_origin, ob_coords(obstacle)),
                        object_id=obstacle.id,
                        task_context=TaskType.TASK_NAV_CHANNEL))

    def map_cb(self, msg):
        self.obstacles = msg.obstacles
        if self.paused:
            return
        self.report_new_obstacles()

    def should_accept_task(self, goal_request):
        if self.first_run:
            if self.obstacles is None:
                return False
            green, red = split_buoys(self.obstacles, self.green_labels, self.red_labels)
            return len(red) > 0 or len(green) > 0
        return True

    def init_setup(self):
        if self.first_run:
            self.get_logger().info("Setup succeeded, starting sweep")
            self.reset_state()
        else:
            self.get_logger().info("Restarting...")
            self.need_send = True
        self.mark_successful()

    def control_loop(self):
        if self.obstacles is None:
            return
        green, red = split_buoys(self.obstacles, self.green_labels, self.red_labels)
        green, red = list(green), list(red)

        if self.phase != SweepPhase.GO_TO_END:
            self.mark_nearby_passed(red + green)

        if self.phase == SweepPhase.RED_SWEEP:
            self.sweep_step(red, green)
        elif self.phase == SweepPhase.GREEN_SWEEP:
            self.sweep_step(green, green)
        else:
            self.end_step()


def main(args=None):
    rclpy.init(args=args)
    node = FollowBuoySweep()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    executor.spin()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
