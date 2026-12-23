"""
Random courses and pass/fail scoring for the Autonomous Navigation Demonstration, shared by the
fast simulation (nav_demo_fast_sim.py) and the Gazebo harness (nav_demo_gz_harness.py).

Course frame: gate 1 is centered at the origin and is passed along +x (red at +y, green at -y).
Everything is at the size of the real course, in metres and radians.

From the demo's rules: gates 6-10 ft wide, 25-100 ft apart, start more than 6 ft before gate 1.
The rules give no limit for how far gate 2 is offset or rotated: MAX_* below are our assumption.
Gate width is measured between buoy centers and the hull is the largest box the boat's LiDAR
self-filter allows, so the simulated clearance is the pessimistic one.
"""
import math
from dataclasses import asdict, dataclass

import numpy as np

FT = 0.3048
WIDTH = (6 * FT, 10 * FT)
SPACING = (25 * FT, 100 * FT)
START_DIST = (6 * FT + 0.05, 8.0)  # bow to the gate line
MAX_OFFSET = 6.0  # sideways offset of gate 2 [m] ...
MAX_OFFSET_RATIO = 0.35  # ... and at most this fraction of the spacing
MAX_GATE_2_ANGLE = math.radians(35)
MAX_START_LEFT = 2.0
MAX_START_HEADING = math.radians(30)

HULL_FRONT, HULL_REAR, HULL_HALF_WIDTH = 0.5, 1.0, 0.5  # from base_link [m]
BUOY_RADIUS = 0.15


@dataclass
class Course:
    width1: float
    width2: float
    spacing: float
    offset: float  # gate 2 center to the left of gate 1's axis
    angle: float  # gate 2 direction relative to gate 1's
    start_dist: float  # bow to gate 1's line
    start_left: float
    start_heading: float
    name: str = "random"

    def buoys(self):
        """[(color, x, y)]: gate 1 red, gate 1 green, gate 2 red, gate 2 green."""
        c2 = np.array([math.sqrt(self.spacing**2 - self.offset**2), self.offset])
        n2 = np.array([-math.sin(self.angle), math.cos(self.angle)])
        r2, g2 = c2 + n2 * self.width2 / 2, c2 - n2 * self.width2 / 2
        return [("red", 0.0, self.width1 / 2), ("green", 0.0, -self.width1 / 2),
                ("red", *map(float, r2)), ("green", *map(float, g2))]

    def start_pose(self, hull_front=HULL_FRONT):
        return -self.start_dist - hull_front, self.start_left, self.start_heading

    def to_dict(self):
        return asdict(self)


def random_course(rng):
    spacing = rng.uniform(*SPACING)
    max_offset = min(MAX_OFFSET, MAX_OFFSET_RATIO * spacing)
    start_dist = rng.uniform(*START_DIST)
    max_left = min(MAX_START_LEFT, 0.6 * (start_dist + HULL_FRONT))
    return Course(rng.uniform(*WIDTH), rng.uniform(*WIDTH), spacing, rng.uniform(-max_offset, max_offset),
                  rng.uniform(-MAX_GATE_2_ANGLE, MAX_GATE_2_ANGLE), start_dist, rng.uniform(-max_left, max_left),
                  rng.uniform(-MAX_START_HEADING, MAX_START_HEADING))


def edge_courses():
    """Every combination of the extreme values that make the course hard."""
    courses = []
    for spacing in SPACING:
        off = min(MAX_OFFSET, MAX_OFFSET_RATIO * spacing)
        for offset in (-off, off):
            for angle in (-MAX_GATE_2_ANGLE, MAX_GATE_2_ANGLE):
                for start_dist, left, heading in (
                        (START_DIST[0], 1.4, -MAX_START_HEADING), (START_DIST[0], -1.4, -MAX_START_HEADING),
                        (START_DIST[1], 2.0, MAX_START_HEADING), (START_DIST[1], -2.0, MAX_START_HEADING)):
                    courses.append(Course(WIDTH[0], WIDTH[0], spacing, offset, angle, start_dist, left, heading, "edge"))
    return courses


def hull_clearance(pose, buoy_xy, hull=(HULL_FRONT, HULL_REAR, HULL_HALF_WIDTH)):
    """Distance [m] from the hull to the surface of a buoy; negative = hit."""
    x, y, yaw = pose
    dx, dy = buoy_xy[0] - x, buoy_xy[1] - y
    lx = math.cos(yaw) * dx + math.sin(yaw) * dy
    ly = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ox = max(lx - hull[0], -hull[1] - lx)
    oy = abs(ly) - hull[2]
    dist = math.hypot(max(ox, 0), max(oy, 0)) if max(ox, oy) > 0 else max(ox, oy)
    return dist - BUOY_RADIUS


def score(course, trajectory, finished, time_limit, max_run_out=6.0, hull=(HULL_FRONT, HULL_REAR, HULL_HALF_WIDTH)):
    """
    trajectory: [(t, x, y, yaw)] ground truth in the course frame, real size. hull: front, rear, half width. finished: the task reported success.
    Returns {"passed", "reasons", "min_clearance", "gate_offsets", "time"}.
    """
    buoys = course.buoys()
    traj = np.array(trajectory)
    reasons = []
    clearance = min(hull_clearance(p[1:4], b[1:3], hull) for p in traj for b in buoys)
    if clearance <= 0:
        reasons.append("buoy strike")
    offsets, crossed_at = [], []
    for i, name in ((0, "gate 1"), (2, "gate 2")):
        red, green = np.array(buoys[i][1:]), np.array(buoys[i + 1][1:])
        center, half = (red + green) / 2, float(np.linalg.norm(red - green)) / 2
        normal = (red - green) / (2 * half)
        direction = np.array([normal[1], -normal[0]])
        rel = traj[:, 1:3] - center
        along, left = rel @ direction, rel @ normal
        idx = [k for k in range(1, len(traj)) if along[k - 1] < 0 <= along[k] and abs(left[k]) < half]
        back = [k for k in range(1, len(traj)) if along[k - 1] >= 0 > along[k] and abs(left[k]) < half]
        if len(idx) != 1 or back:
            reasons.append(f"{name} passed {len(idx)}x forward, {len(back)}x backward")
        if idx:
            offsets.append(round(float(left[idx[0]]), 3))
            crossed_at.append(idx[0])
        if i == 2:
            if along[-1] < hull[1] or along[-1] > max_run_out:
                reasons.append(f"stopped {along[-1]:.1f} m past gate 2")
    if len(crossed_at) == 2 and crossed_at[0] > crossed_at[1]:
        reasons.append("gates in the wrong order")
    tail = traj[traj[:, 0] >= traj[-1, 0] - 1.0]
    if len(tail) > 1 and np.linalg.norm(tail[-1, 1:3] - tail[0, 1:3]) / max(tail[-1, 0] - tail[0, 0], 1e-6) > 0.2:
        reasons.append("still moving at the end")
    if not finished:
        reasons.append("task did not finish")
    if traj[-1, 0] - traj[0, 0] > time_limit:
        reasons.append("over the time limit")
    return {"passed": not reasons, "reasons": reasons, "min_clearance": round(float(clearance), 3),
            "gate_offsets": offsets, "time": round(float(traj[-1, 0] - traj[0, 0]), 1)}


# ---------------------------------------------------------------- Gazebo

VRX_SCALE = 2.7  # VRX's WAM-V is this much larger than our boat, so its course is too
VRX_HULL = (2.5 / VRX_SCALE, 2.6 / VRX_SCALE, 1.25 / VRX_SCALE)  # WAM-V from base_link, in real-size metres
VRX_SPAWN = (-532.0, 162.0, 1.0)  # x, y, yaw where VRX's competition.launch.py puts the boat


def course_to_world(course, xy):
    """Real-size course coordinates -> VRX world coordinates, such that the boat spawns at the course's start."""
    x0, y0, h0 = course.start_pose(VRX_HULL[0])
    turn = VRX_SPAWN[2] - h0
    dx, dy = VRX_SCALE * (xy[0] - x0), VRX_SCALE * (xy[1] - y0)
    return (VRX_SPAWN[0] + math.cos(turn) * dx - math.sin(turn) * dy,
            VRX_SPAWN[1] + math.sin(turn) * dx + math.cos(turn) * dy)


def world_to_course(course, x, y, yaw):
    """Pose in the VRX world -> real-size pose in the course frame."""
    x0, y0, h0 = course.start_pose(VRX_HULL[0])
    turn = VRX_SPAWN[2] - h0
    dx, dy = (x - VRX_SPAWN[0]) / VRX_SCALE, (y - VRX_SPAWN[1]) / VRX_SCALE
    return (x0 + math.cos(turn) * dx + math.sin(turn) * dy, y0 - math.sin(turn) * dx + math.cos(turn) * dy,
            (yaw - turn + math.pi) % (2 * math.pi) - math.pi)


def world_sdf(course, name, wind=1.0, wind_direction=0.0):
    """Gazebo world with calm water and the course's buoys. name must be the file name without .sdf."""
    system = "".join(f'<plugin filename="gz-sim-{f}-system" name="gz::sim::systems::{n}"/>\n' for f, n in (
        ("physics", "Physics"), ("user-commands", "UserCommands"), ("imu", "Imu"), ("scene-broadcaster", "SceneBroadcaster"),
        ("contact", "Contact"), ("navsat", "NavSat"), ("forcetorque", "ForceTorque"), ("magnetometer", "Magnetometer")))
    buoys = ""
    for i, (color, x, y) in enumerate(course.buoys()):
        wx, wy = course_to_world(course, (x, y))
        rgb = "0.9 0.02 0.02 1" if color == "red" else "0.02 0.6 0.1 1"
        shape = f"<geometry><sphere><radius>{BUOY_RADIUS * VRX_SCALE:.3f}</radius></sphere></geometry>"
        buoys += f"""<model name="{color}_buoy_{i}"><static>true</static><pose>{wx:.3f} {wy:.3f} 0.3 0 0 0</pose>
<link name="link"><collision name="c">{shape}</collision><visual name="v">{shape}
<material><ambient>{rgb}</ambient><diffuse>{rgb}</diffuse><emissive>{rgb}</emissive></material></visual></link></model>\n"""
    waves = "".join(f"""params {{ key: "{k}" value {{ type: DOUBLE double_value: {v} }} }}\n""" for k, v in (
        ("direction", 0.0), ("gain", 0.1), ("period", 2.0), ("steepness", 0.0)))
    return f"""<?xml version="1.0"?>
<sdf version="1.9"><world name="{name}">
<physics name="4ms" type="dart"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
{system}<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<scene><sky></sky><grid>false</grid><ambient>1 1 1</ambient><background>0.8 0.8 0.8</background></scene>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
<latitude_deg>-33.724223</latitude_deg><longitude_deg>150.679736</longitude_deg><elevation>0</elevation>
<heading_deg>0</heading_deg></spherical_coordinates>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>0.8 0.8 0.8 1</diffuse>
<specular>0.2 0.2 0.2 1</specular><direction>-0.5 0.1 -0.9</direction></light>
<include><name>Coast Waves</name><uri>coast_waves</uri></include>
{buoys}<plugin filename="libUSVWind.so" name="vrx::USVWind"><wind_obj><name>wamv</name><link_name>wamv/base_link</link_name>
<coeff_vector>.5 .5 .33</coeff_vector></wind_obj><wind_direction>{wind_direction:.1f}</wind_direction>
<wind_mean_velocity>{wind:.2f}</wind_mean_velocity><var_wind_gain_constants>1.0</var_wind_gain_constants>
<var_wind_time_constants>2</var_wind_time_constants><random_seed>19</random_seed><update_rate>10</update_rate>
<topic_wind_speed>/vrx/debug/wind/speed</topic_wind_speed><topic_wind_direction>/vrx/debug/wind/direction</topic_wind_direction></plugin>
<plugin filename="libPublisherPlugin.so" name="vrx::PublisherPlugin">
<message type="gz.msgs.Param" topic="/vrx/wavefield/parameters" every="2.0">{waves}</message></plugin>
</world></sdf>
"""
