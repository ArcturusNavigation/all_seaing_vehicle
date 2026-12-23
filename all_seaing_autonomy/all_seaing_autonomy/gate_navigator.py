"""
Guidance for driving through two red/green gates in a row and stopping (RoboBoat 2027
Autonomous Navigation Demonstration). No ROS in here: `roboboat/nav_demo.py` wraps it in a task
server, and `sim_tests/nav_demo_fast_sim.py` runs the same code in closed loop without ROS.

Specification
    Input, every control tick: time [s]; robot pose (x, y, heading) in any fixed frame, (None, None, heading)
    if only the heading is known (IMU), or None; and the latest camera detections relative to the boat
    (base_link: x forward, y left), as color, bearing and range. That is all it needs. Optional: outline
    points of LiDAR obstacles, used only to not run into them.
    Output: body-frame velocity command (vx, vy, wz) [m/s, m/s, rad/s]. Metres and radians everywhere.

How it works
    BuoyMemory   one track (Kalman filter) per buoy in the fixed frame. A camera gives a good bearing and a
                 rough range (from the size of the box), so the filter triangulates as the boat moves.
                 Detections vote on the color. Buoys stay known when they leave the view.
    Gate         two buoys at a gate's width, red on the left. Its cost says how much of that is
                 confirmed: 0 = red + green, more = a buoy with an unknown or the wrong color.
    GateNavigator  FIND_GATE_1 -> GATE_1 -> FIND_GATE_2 -> GATE_2 -> STOPPING -> DONE (or FAILED).
                 Each gate is a line through its center along its direction. The boat (holonomic) converges
                 sideways to the line while moving along it. Close to the gate it only moves forward while
                 its sideways and heading errors fit the opening; otherwise it waits or backs up.

Fallbacks, from best to worst: red + green pair; pair with a buoy of unknown or wrong color (only nearby and
after a longer look); a single buoy that is seen steadily (passed on its correct side); nothing at all: go
straight ahead and stop at the end of the search distance. A lost position is replaced by dead reckoning.

Usage
    nav = GateNavigator(GateNavigatorConfig())
    cmd = nav.update(t, (x, y, heading), detections=[("red", 0.2, 5.1), ("green", -0.2, 5.0), (None, 1.0, 9.0)])
    Pass detections (an empty list if nothing was seen) and points only when a new message arrived, None
    otherwise, and the age of the detections (from the image stamp) as detection_age.
"""
import math
from collections import deque, namedtuple
from dataclasses import dataclass
from enum import Enum

import numpy as np

from all_seaing_controller.pid_controller import CircularPID, PIDController


@dataclass
class GateNavigatorConfig:
    """Tunables. Defaults are for the real boat; see config/course/nav_demo_*.yaml in all_seaing_bringup."""

    # hull, measured from base_link [m]
    hull_front: float = 0.5
    hull_rear: float = 1.0
    hull_half_width: float = 0.5
    buoy_radius: float = 0.15
    # what counts as a gate [m, deg]; the demo has 6-10 ft wide gates, 25-100 ft apart
    min_gate_width: float = 1.4
    max_gate_width: float = 3.6
    min_same_color_dist: float = 2.0  # buoys of the same color are never closer: the older one was seen wrong
    min_gate_spacing: float = 5.5
    max_gate_spacing: float = 34.0
    max_gate_angle: float = 60.0  # between the direction of travel and the gate's direction
    unsure_gate_angle: float = 20.0  # added to max_gate_angle for gate 2 if only one buoy of gate 1 was seen
    max_gate_bearing: float = 45.0  # between gate 1's direction and the line from gate 1 to gate 2
    max_first_gate_dist: float = 15.0
    real_gate_width: tuple = (1.83, 3.05)  # smallest and largest width in the rules; corrects the measured one
    uncolored_range: float = 8.0  # use buoys without the right color only this close
    second_try_range: float = 15.0  # ... and this close after gate 2 turned out to be a false detection
    # buoy memory
    bearing_sigma: float = 1.5  # [deg]
    range_sigma: float = 0.15  # fraction of the range
    drift_sigma: float = 0.05  # how fast a remembered position gets uncertain [m/sqrt(s)] ...
    drift_sigma_no_position: float = 0.25  # ... while dead reckoning
    assoc_sigma: float = 3.5  # detections within this many sigmas belong to the track
    min_sightings: int = 4  # before a buoy is trusted
    max_missed_images: int = 15  # forget an untrusted buoy after this many images (and 3 s) without it
    max_buoy_sigma: float = 1.0  # position uncertainty of a trusted buoy, sideways to the line of sight [m]
    # Real or false detection? Compare how often a buoy is seen from nearby with how often gate 1's buoys were.
    close_range: float = 8.0  # [m]
    close_bearing: float = 38.0  # [deg] surely in the front camera's view
    solid_ratio: float = 0.45  # a real buoy is seen at least this often, relative to gate 1's
    min_close_images: tuple = (35, 70)  # needed to call it real / false (it may just be hidden for a while)
    max_close_misses: int = 80  # forget a buoy not seen in this many images although it should be in view
    gate_confirm_time: float = 1.0  # a gate has to be the best choice this long [s] ...
    uncolored_confirm_time: float = 2.5  # ... plus this for every buoy without the right color
    detection_latency: float = 0.15  # age of a detection when it arrives [s], if the caller does not know it
    # keep-out: no motion that would bring the hull closer than this to a buoy or a LiDAR obstacle
    avoid_margin: float = 0.12  # [m]
    avoid_lookahead: float = 0.8  # [s]
    avoid_range: float = 6.0  # when going straight, look this far ahead for a free corridor [m]
    # speeds [m/s, rad/s]
    cruise_speed: float = 0.9
    gate_speed: float = 0.6
    search_speed: float = 0.6
    max_lateral_speed: float = 0.5
    max_yaw_rate: float = 0.3
    max_cmd_speed: float = 1.4  # limit of the command after the velocity loop
    # approach geometry [m]
    align_dist: float = 2.5  # lined up from this far before the gate
    funnel_slope: float = 0.8  # allowed sideways error per metre before align_dist
    exit_margin: float = 0.5  # stern this far past gate 1 before turning to gate 2
    stop_margin: float = 1.0  # stern this far past gate 2 when stopping
    # control gains
    lateral_pi: tuple = (0.35, 0.03)  # sideways offset [m] -> velocity [m/s]
    max_lateral_integral: float = 0.1  # largest contribution of the integral term [m/s]
    heading_p: float = 0.6  # heading error [rad] -> yaw rate [rad/s]
    hold_p: float = 0.35  # position error [m] -> velocity [m/s] when holding a position
    speed_ki: float = 0.3  # integral correction of the forward speed
    velocity_gain: tuple = (0.8, 0.8, 1.5)  # velocity error -> acceleration [1/s], for x, y, yaw
    # Boat model of the velocity loop. xdrive_controller.py turns a velocity command v into the force
    # drag_constants * v^2, so small corrections would barely push the boat: _to_body() inverts that.
    drag_constants: tuple = (50.0, 50.0, 200.0)  # same as xdrive_controller's
    inertia: tuple = (35.0, 35.0, 6.0)  # mass, mass, yaw inertia (in the force units of drag_constants)
    latency: float = 0.25  # pose age plus actuation delay that is compensated [s]
    # search and timeouts [s, m, deg]
    sweep_delay: float = 3.0
    sweep_angle: float = 35.0
    sweep_period: float = 16.0
    late_sweep_dist: float = 10.0  # no gate 2 this far past gate 1: look left and right while going on
    position_loss_wait: float = 4.0  # wait this long for a lost position, then go on with dead reckoning
    # With only a front camera, gate 1 can be out of view while gate 2 is in view. Then look left and right before
    # going to a first gate that is farther away than this (gate 2 is at least 9 m from the start).
    look_around_first: bool = False
    sure_first_gate_dist: float = 6.5
    no_detection_wait: float = 14.0  # without a gate 1 this long, go straight ahead
    blind_first_gate_dist: float = 10.0  # going straight, assume gate 1 is behind after this distance
    search_distance: float = 34.0  # stop this far past gate 1 if there is no gate 2
    blocked_time: float = 8.0  # going straight without getting 0.5 m further (wall) for this long: stop
    target_lost_time: float = 3.0  # choose again if the buoys of the target gate are gone this long
    partial_gate_wait: float = 10.0  # wait for the second buoy of a gate this long, then decide
    partial_gate_offset: float = 0.95  # center of a gate from its only visible buoy (fits 6 to 10 ft gates)
    task_timeout: float = 240.0


Command = namedtuple("Command", ["vx", "vy", "wz"])
STOP = Command(0.0, 0.0, 0.0)


class NavState(Enum):
    FIND_GATE_1 = 1
    GATE_1 = 2
    FIND_GATE_2 = 3
    GATE_2 = 4
    STOPPING = 5
    DONE = 6
    FAILED = 7


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def rotation(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def rounded(v):
    return [round(float(c), 3) for c in v]


class BuoyTrack:
    """Position (Kalman filter) and color votes of one buoy."""

    def __init__(self, pos, cov, t):
        self.pos, self.cov = pos, cov
        self.votes = {"red": 0, "green": 0, None: 0}
        self.first_seen = self.last_seen = t
        self.last_image = 0
        self.close_views = deque(maxlen=100)  # was it detected in the last images from nearby? see BuoyMemory
        self.close_misses = 0  # since the last time it was
        self.samples = []  # (origin, unit bearing vector, measured range)

    def add(self, pos, cov, t, color):
        gain = self.cov @ np.linalg.inv(self.cov + cov)
        self.pos = self.pos + gain @ (pos - self.pos)
        self.cov = (np.eye(2) - gain) @ self.cov
        self.votes[color] += 1
        self.last_seen = t

    @property
    def sightings(self):
        return sum(self.votes.values())

    @property
    def color(self):
        """red or green; None if neither was seen regularly and clearly more often than the other."""
        first, second = sorted(("red", "green"), key=self.votes.get, reverse=True)
        clear = self.votes[first] >= max(0.15 * self.sightings, 2 * self.votes[second], 1)
        return first if clear else None

    def color_cost(self, color):
        """0: seen in this color, 1: color unknown, 1.5: seen (almost) only in the other color."""
        if self.votes[color] >= 0.3 * self.sightings:
            return 0.0
        return 1.0 if self.color is None else 1.5


class BuoyMemory:
    """One track per buoy, in the fixed frame, from camera detections."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.tracks = []
        self.images = 0
        self.detection_rate = 0.5  # how often a real buoy nearby is detected, see calibrate_rate()
        self.range_scale = 1.0  # measured / real range, see calibrate_range()
        self.innovations = []  # detected minus remembered position of the trusted buoys in the last image

    def predict(self, dt, position_known):
        sigma = self.cfg.drift_sigma if position_known else self.cfg.drift_sigma_no_position
        for track in self.tracks:
            if np.trace(track.cov) < 2.0:
                track.cov = track.cov + np.eye(2) * sigma**2 * dt

    def update(self, t, pose, detections):
        """pose: of the boat when the detections were made. detections: [(color or None, bearing, range)]"""
        cfg = self.cfg
        origin = np.array(pose[:2])
        self.images += 1
        self.innovations = []
        boxes = []  # (color, bearing, measured range, direction, position, covariance)
        for color, bearing, measured in detections:
            dist = measured / self.range_scale
            axes = rotation(pose[2] + bearing)  # along and across the line of sight
            sigmas = np.array([max(0.15, cfg.range_sigma * dist), max(0.05, math.radians(cfg.bearing_sigma) * dist)])
            boxes.append((color, bearing, measured, axes[:, 0], origin + dist * axes[:, 0],
                          axes @ np.diag(sigmas**2) @ axes.T))

        def distance(box, track):
            d = box[4] - track.pos
            away = math.sqrt(d @ np.linalg.inv(track.cov + box[5]) @ d)
            if away >= cfg.assoc_sigma and np.linalg.norm(d) < 0.5:
                away = 0.99 * cfg.assoc_sigma  # the same buoy, the filter is just too sure of itself
            return away + (1.0 if box[0] is not None and track.color is not None and track.color != box[0] else 0.0)

        # Closest matches first, and two boxes of the same image are two buoys: far away, a gate's buoys are
        # closer together than the ranges are accurate. Only a box in the same direction is a duplicate.
        matches = sorted(((distance(box, track), i, j) for i, box in enumerate(boxes)
                          for j, track in enumerate(self.tracks)), key=lambda m: m[0])
        track_of, bearing_of = {}, {}
        for d, i, j in matches:
            if d >= cfg.assoc_sigma + (1.0 if np.linalg.norm(boxes[i][4] - self.tracks[j].pos) < 0.5 else 0.0):
                continue
            if i in track_of or (j in bearing_of and abs(wrap_angle(boxes[i][1] - bearing_of[j])) > 0.03):
                continue
            track_of[i] = self.tracks[j]
            bearing_of.setdefault(j, boxes[i][1])
        for i, (color, bearing, measured, direction, pos, cov) in enumerate(boxes):
            track = track_of.get(i)
            if track is not None:
                if track.sightings >= cfg.min_sightings:
                    self.innovations.append(pos - track.pos)
                track.add(pos, cov, t, color)
            else:
                track = BuoyTrack(pos, cov, t)
                track.votes[color] += 1
                self.tracks.append(track)
            track.last_image = self.images
            track.samples.append((origin, direction, measured))
        for track in self.tracks:
            d = track.pos - origin
            dist = float(np.linalg.norm(d))
            bearing = abs(wrap_angle(math.atan2(d[1], d[0]) - pose[2]))
            if 1.5 < dist < cfg.close_range and bearing < math.radians(cfg.close_bearing):
                seen = track.last_image == self.images
                track.close_views.append(seen)
                track.close_misses = 0 if seen else track.close_misses + 1
        self.tracks = [b for b in self.tracks if not self._outdated(b, t)]

    def _outdated(self, track, t):
        """Not seen any more, and either never trusted or replaced by a newer track (the pose shifted)."""
        age = t - track.last_seen
        if age > 3.0 and self.images - track.last_image > self.cfg.max_missed_images \
                and track.sightings < self.cfg.min_sightings:
            return True
        if track.close_misses > self.cfg.max_close_misses:
            return True
        # found again somewhere else: there are no two buoys of the same color this close to each other
        if track.color is not None and any(
                b.color == track.color and b.first_seen > track.last_seen and b.sightings >= self.cfg.min_sightings
                and np.linalg.norm(b.pos - track.pos) < self.cfg.min_same_color_dist for b in self.tracks):
            return True
        near = 0.8 * self.cfg.min_gate_width
        return any(b is not track and np.linalg.norm(b.pos - track.pos) < near
                   and (b.sightings, id(b)) > (track.sightings, id(track)) if age <= 1.5 else
                   b is not track and b.sightings >= self.cfg.min_sightings and b.last_seen > track.last_seen + 1.0
                   and np.linalg.norm(b.pos - track.pos) < near for b in self.tracks)

    def solid(self, track, ratio=1.0):
        """True: a real buoy, False: probably a false detection, None: not seen from nearby long enough."""
        for_real, for_false = self.cfg.min_close_images
        n = len(track.close_views)
        if n < for_real:
            return None
        if sum(track.close_views) > ratio * self.cfg.solid_ratio * self.detection_rate * n:
            return True
        return False if n >= for_false else None

    def calibrate_rate(self, positions):
        """Measure detection_rate from the buoys of gate 1."""
        rates = [sum(b.close_views) / len(b.close_views) for b in self.tracks if len(b.close_views) >= self.cfg.min_close_images[0]
                 and min(np.linalg.norm(b.pos - p) for p in positions) < 0.5]
        if rates:
            self.detection_rate = float(np.clip(max(rates), 0.3, 0.8))

    def calibrate_range(self, positions):
        """
        The assumed buoy size may be wrong, and with it every range. Call after passing between the buoys at
        these positions: the bearings alone then give their true place, and so the scale of the ranges.
        Corrects the tracks too. Returns the true places, None for a buoy where the bearings don't suffice.
        """
        gate_tracks = {}  # index in positions -> track
        for track in self.tracks:
            apart = [np.linalg.norm(track.pos - p) for p in positions]
            if len(track.samples) >= 10 and min(apart) < 0.7:
                gate_tracks[int(np.argmin(apart))] = track

        def fit(track, across_weight, along_weight):
            """Place that fits the bearings (across) and the ranges (along the line of sight) best."""
            rows, values = [], []
            for origin, d, measured in track.samples:
                dist = max(measured / self.range_scale, 1.0)
                normal = np.array([-d[1], d[0]])
                rows += [across_weight / dist * normal, along_weight / dist * d]
                values += [rows[-2] @ origin, along_weight / dist * (d @ origin + dist)]
            return np.linalg.lstsq(np.array(rows), np.array(values), rcond=None)[0]

        old_scale, ratios = self.range_scale, []
        for track in gate_tracks.values():
            across = np.array([[-d[1], d[0]] for _, d, _ in track.samples])
            spread = np.linalg.eigvalsh(across.T @ across / len(across))[0]
            if spread < 0.01:
                continue  # all seen from the same direction
            dists = np.linalg.norm(fit(track, 1.0, 0.0) - np.array([o for o, _, _ in track.samples]), axis=1)
            ratios += [(m / d, spread) for (_, _, m), d in zip(track.samples, dists) if d > 1.5]
        if len(ratios) >= 10:
            reliable = [r for r, spread in ratios if spread > 0.5 * max(s for _, s in ratios)]
            self.range_scale = float(np.clip(np.median(reliable), 0.6, 1.6))
        places = [None] * len(positions)
        for i, track in gate_tracks.items():
            place = fit(track, 1.0, 0.2)
            if np.linalg.norm(place - track.pos) < 1.2:
                places[i] = track.pos = place
        for track in self.tracks:  # those seen further ahead were placed with the old scale
            if abs(self.range_scale / old_scale - 1.0) > 0.05 and not any(track.pos is p for p in places):
                recent = track.samples[-20:]
                track.pos = np.mean([o + m / self.range_scale * d for o, d, m in recent], axis=0)
                track.cov = track.cov + 0.25 * np.eye(2)
        return places

    def trusted(self):
        return [b for b in self.tracks if b.sightings >= self.cfg.min_sightings
                and math.sqrt(np.linalg.eigvalsh(b.cov)[0]) < self.cfg.max_buoy_sigma]


class Gate:
    """Gate geometry from its left (red) and right (green) buoy positions."""

    def __init__(self, left, right, cost=0.0, single=None, limits=None, sightings=0):
        self.left, self.right = np.array(left, dtype=float), np.array(right, dtype=float)
        if limits is not None:  # a measured width outside of the rules is a measurement error
            width = float(np.linalg.norm(self.right - self.left))
            grow = (np.clip(width, *limits) / width - 1.0) / 2 * (self.right - self.left)
            self.left, self.right = self.left - grow, self.right + grow
        self.cost = cost  # see BuoyTrack.color_cost; sum of both buoys
        self.sightings = sightings  # of the buoy seen less often
        self.single = single  # the track if only one buoy of the gate is known
        self.center = (self.left + self.right) / 2
        self.width = float(np.linalg.norm(self.right - self.left))
        across = (self.right - self.left) / self.width
        self.dir = np.array([-across[1], across[0]])  # direction of travel, red on the left
        self.normal = -across  # to the left of the direction of travel
        self.heading = math.atan2(self.dir[1], self.dir[0])

    def coords(self, pos):
        """(along, left) of a position: along < 0 before the gate, > 0 after it."""
        d = np.asarray(pos) - self.center
        return float(d @ self.dir), float(d @ self.normal)

    @staticmethod
    def on_line(point, direction, half_width=1.0):
        """A virtual gate: a line to follow, without buoys."""
        normal = np.array([-direction[1], direction[0]])
        return Gate(np.asarray(point) + half_width * normal, np.asarray(point) - half_width * normal, cost=9.0)

    @staticmethod
    def from_single(track, direction, offset):
        normal = np.array([-direction[1], direction[0]])
        if track.color == "red":
            return Gate(track.pos, track.pos - 2 * offset * normal, cost=5.0, single=track)
        return Gate(track.pos + 2 * offset * normal, track.pos, cost=5.0, single=track)


class GateNavigator:
    def __init__(self, cfg=None, log=None):
        """log: optional function(event_name, **fields), called for every decision."""
        self.cfg = cfg or GateNavigatorConfig()
        self.log = log or (lambda event, **fields: None)
        self.memory = BuoyMemory(self.cfg)
        self.points = np.zeros((0, 2))  # LiDAR obstacle outlines, fixed frame
        self.points_time = -math.inf
        self.state = NavState.FIND_GATE_1
        self.reason = ""  # why it failed
        self.gate = None  # current target
        self.gate1 = None
        self.crossings = []  # (sideways offset, measured width) [m] at every gate crossing
        kp, ki = self.cfg.lateral_pi
        self.lateral_pid = PIDController(kp, ki, 0.0)
        self.lateral_pid.set_effort_min(-self.cfg.max_lateral_speed)
        self.lateral_pid.set_effort_max(self.cfg.max_lateral_speed)
        if ki > 0:
            self.lateral_pid.set_integral_min(-self.cfg.max_lateral_integral / ki)
            self.lateral_pid.set_integral_max(self.cfg.max_lateral_integral / ki)
        self.heading_pid = CircularPID(self.cfg.heading_p, 0.0, 0.0)
        self.heading_pid.set_effort_min(-self.cfg.max_yaw_rate)
        self.heading_pid.set_effort_max(self.cfg.max_yaw_rate)
        self.t = None
        self.start_time = None
        self.state_time = None
        self.pose = None
        self.history = deque()  # (t, pose)
        self.velocity = np.zeros(2)  # measured, fixed frame
        self.yaw_rate = 0.0  # measured
        self.wanted = np.zeros(3)  # velocity (fixed frame) and yaw rate the last command aimed for
        self.speed_correction = 0.0
        self.start_line = None
        self.candidate = None
        self.candidate_since = None
        self.partial_since = None
        self.lost_since = None
        self.fix = None  # (time, pose) of the last new position
        self.position_known = False
        self.drift = np.zeros(2)  # velocity error of the dead reckoning
        self.inside_opening = False
        self.ignored = []  # single tracks that turned out not to be part of a gate
        self.hold_point = None
        self.still_since = None
        self.blocked_since = None
        self.blocked_along = 0.0
        self.prev_along = None

    # ---------------------------------------------------------------- main loop

    def update(self, t, pose, detections=None, points=None, detection_age=None):
        """One control tick, see the module description. Returns a Command."""
        dt = 0.0 if self.t is None else t - self.t
        first = self.t is None
        self.t = t
        self._update_pose(pose, dt)
        if first:
            self.start_time = self.state_time = t
            self.hold_point = self.pos.copy()
            self.start_line = Gate.on_line(self.pos, rotation(self.yaw)[:, 0])
        self._update_detections(dt, detections, points, detection_age)
        if self.state in (NavState.DONE, NavState.FAILED):
            return STOP
        if t - self.start_time > self.cfg.task_timeout and self.state != NavState.STOPPING:
            return self._give_up("task timeout", dt)
        return {
            NavState.FIND_GATE_1: self._find_gate_1,
            NavState.GATE_1: self._go_through_gate,
            NavState.FIND_GATE_2: self._find_gate_2,
            NavState.GATE_2: self._go_through_gate,
            NavState.STOPPING: self._stop,
        }[self.state](dt)

    def pause(self):
        """Call instead of update() while the boat isn't driven autonomously: nothing times out or winds up."""
        self.t = None  # the next update() restarts the clocks
        self.speed_correction = 0.0
        self.velocity = np.zeros(2)
        self.yaw_rate = 0.0
        self.pose = self.fix = None
        self.history.clear()
        self.lateral_pid.reset()
        self.heading_pid.reset()
        self.candidate = self.candidate_since = self.partial_since = None
        self.still_since = self.blocked_since = None

    def _update_pose(self, pose, dt):
        """New position: use it. The same one again (the localization is slower or hangs) or none: predict."""
        new = pose is not None and pose[0] is not None and (self.fix is None or tuple(pose) != self.fix[1])
        if new:
            if self.fix is not None and self.pose is not None and self.t - self.fix[0] > 0.5:
                # buoys seen in the meantime were placed with the predicted position: move them along
                shift = np.array(pose[:2]) - (np.array(self.pose[:2]) + self.velocity * dt)
                for track in self.memory.tracks:
                    if track.last_seen > self.fix[0] + 0.3:
                        track.pos = track.pos + shift
            if self.fix is not None and self.t > self.fix[0] and self.pose is not None:
                since = self.t - self.fix[0]
                gain = min(1.0, since / 0.3)
                v = (np.array(pose[:2]) - np.array(self.fix[1][:2])) / since
                if np.linalg.norm(v) < 4 * self.cfg.max_cmd_speed:  # faster is a SLAM correction, not motion
                    self.velocity += gain * (v - self.velocity)
                rate = wrap_angle(pose[2] - self.fix[1][2]) / since
                if abs(rate) < 6 * self.cfg.max_yaw_rate:
                    self.yaw_rate += gain * (rate - self.yaw_rate)
            self.fix = (self.t, tuple(pose))
        else:
            last = self.pose or (0.0, 0.0, 0.0)
            lost = self.fix is None or self.t - self.fix[0] > 0.3
            if lost:  # the boat probably does what it was told to do
                self.velocity += min(1.0, dt / 1.5) * (0.9 * self.wanted[:2] + self.drift - self.velocity)
            if pose is not None and pose[0] is None:  # heading from the IMU
                yaw = pose[2]
                if dt > 0 and self.pose is not None:
                    self.yaw_rate += min(1.0, dt / 0.3) * (wrap_angle(yaw - last[2]) / dt - self.yaw_rate)
            else:
                if lost:
                    self.yaw_rate += min(1.0, dt / 0.7) * (0.8 * self.wanted[2] - self.yaw_rate)
                yaw = last[2] + self.yaw_rate * dt
            pose = (last[0] + self.velocity[0] * dt, last[1] + self.velocity[1] * dt, yaw)
        self.position_known = self.fix is not None and self.t - self.fix[0] < 0.5
        self.pose = tuple(float(p) for p in pose)
        self.history.append((self.t, self.pose))
        while len(self.history) > 1 and self.history[0][0] < self.t - 1.0:
            self.history.popleft()
        # act on where the boat will be when the command takes effect
        self.pos = np.array(self.pose[:2]) + self.cfg.latency * self.velocity
        self.yaw = self.pose[2] + self.cfg.latency * self.yaw_rate

    def _update_detections(self, dt, detections, points, age):
        self.memory.predict(dt, self.position_known)
        stamp = self.t - (self.cfg.detection_latency if age is None else age)
        old = min(self.history, key=lambda h: abs(h[0] - stamp))[1]  # the boat when the detections were made
        if detections is not None:
            self.memory.update(self.t, old, detections)
            if not self.position_known and self.memory.innovations:
                # the remembered buoys don't move, so a common shift of them is the boat's own drift
                shift = np.clip(np.mean(self.memory.innovations, axis=0), -0.5, 0.5)
                self.pose = (self.pose[0] - 0.15 * shift[0], self.pose[1] - 0.15 * shift[1], self.pose[2])
                self.drift = np.clip(self.drift - 0.05 * shift, -0.4, 0.4)
        if points is not None:
            p = np.asarray(points, dtype=float).reshape(-1, 2)
            cfg = self.cfg
            own = (p[:, 0] > -cfg.hull_rear) & (p[:, 0] < cfg.hull_front) & (np.abs(p[:, 1]) < cfg.hull_half_width)
            self.points = p[~own] @ rotation(old[2]).T + old[:2]
            self.points_time = self.t

    def _set_state(self, state):
        self.log("nav_demo_state", state=state.name, previous=self.state.name, reason=self.reason)
        self.state = state
        self.state_time = self.t
        self.candidate = self.candidate_since = self.partial_since = self.blocked_since = self.lost_since = None
        self.prev_along = None
        self.inside_opening = False
        self.lateral_pid.reset()

    def _give_up(self, reason, dt):
        """Stop where the boat is; the task then ends as failed."""
        self.reason = reason
        self.hold_point = self.pos + 0.5 * self.velocity
        self.gate = self.gate or self.start_line
        self._set_state(NavState.STOPPING)
        return self._stop(dt)

    # ---------------------------------------------------------------- choosing gates

    def _pairs(self, direction, uncolored_range=None, unsure=False):
        """
        Every pair of trusted buoys that can be a gate when travelling in a direction. uncolored_range: replaces
        the parameter. unsure: also pairs whose colors don't fit and that need more evidence.
        """
        cfg = self.cfg
        buoys = self.memory.trusted()
        gates = []
        max_angle = cfg.max_gate_angle
        if self.gate1 is not None and self.gate1.cost >= 5.0:  # from a single buoy, or assumed: direction is a guess
            max_angle += cfg.unsure_gate_angle
        for i, a in enumerate(buoys):
            for b in buoys[i + 1:]:
                # far away the width is uncertain
                slack = min(1.0, 0.7 * math.sqrt(max(np.linalg.eigvalsh(a.cov + b.cov))))
                # the size of the buoys, and with it every distance, may be wrong (passing gate 1 can correct it)
                colored = {a.color, b.color} == {"red", "green"}
                narrow_ok = colored and (self.gate1 is None or (self._real(a) and self._real(b)))
                min_width = cfg.min_gate_width * (0.75 if narrow_ok else 1.0)
                if not min_width <= np.linalg.norm(a.pos - b.pos) <= cfg.max_gate_width + slack:
                    continue
                left, right = (a, b) if Gate(a.pos, b.pos).dir @ direction > 0 else (b, a)
                cost = left.color_cost("red") + right.color_cost("green")
                gate = Gate(left.pos, right.pos, cost, limits=cfg.real_gate_width, sightings=min(a.sightings, b.sightings))
                if min(a.sightings, b.sightings) < 0.25 * max(a.sightings, b.sightings):
                    gate.cost += 0.5  # one of them may be a false detection
                if gate.dir @ direction < math.cos(math.radians(max_angle)) or cost >= 3.0:
                    continue  # seen edge-on or from behind
                # colors that don't fit need more evidence, unless there has been nothing better for a while
                stuck = self.state == NavState.FIND_GATE_1 and self.t - self.state_time > 0.6 * cfg.no_detection_wait
                if cost >= 1.0 and not (stuck or unsure) and not (self._real(a) and self._real(b)):
                    continue
                if cost >= 1.0 and np.linalg.norm(gate.center - self.pos) > (uncolored_range or cfg.uncolored_range):
                    continue
                gates.append(gate)
        return gates

    def _real(self, track):
        solid = self.memory.solid(track)
        return track.sightings > 12 if solid is None else solid

    def _singles(self):
        return [b for b in self.memory.trusted()
                if b.color is not None and self.memory.solid(b) is not False
                and (self.memory.solid(b) or not any(b is i for i in self.ignored))]

    def _first_gate(self):
        """Closest gate ahead, unless a single buoy is much closer: then gate 1 still misses a buoy."""
        cfg = self.cfg
        ahead = self.start_line.dir

        def dist(p):
            return float(np.linalg.norm(p - self.pos))

        gates = [g for g in self._pairs(ahead) if g.coords(self.pos)[0] < 0 and dist(g.center) < cfg.max_first_gate_dist]
        gate = min(gates, key=lambda g: dist(g.center) + 3.0 * g.cost, default=None)
        singles = [b for b in self._singles() if dist(b.pos) < cfg.max_first_gate_dist
                   and (b.pos - self.pos) @ ahead > 0.4 * dist(b.pos)]
        single = min(singles, key=lambda b: dist(b.pos), default=None)
        if single is not None and (gate is None or dist(single.pos) < dist(gate.center) - cfg.max_gate_width):
            # it may be half of a gate whose colors are wrong: moving to its side could hide the other half, so look on
            if self.state == NavState.FIND_GATE_1 and any(
                    min(np.linalg.norm(single.pos - p) for p in (g.left, g.right)) < 0.8
                    for g in self._pairs(ahead, unsure=True)):
                return gate
            return Gate.from_single(single, ahead, cfg.partial_gate_offset)
        return gate

    def _second_gate_plausible(self, p):
        """Can gate 2 be here, as seen from gate 1?"""
        cfg, g1 = self.cfg, self.gate1
        dist = float(np.linalg.norm(p - g1.center))
        return (cfg.min_gate_spacing < dist < cfg.max_gate_spacing
                and g1.coords(p)[0] > dist * math.cos(math.radians(cfg.max_gate_bearing)))

    def _second_gate(self):
        """Gate past gate 1 at a plausible place; a single buoy there if there is no pair."""
        cfg, g1 = self.cfg, self.gate1

        def dist(p):
            return float(np.linalg.norm(p - g1.center))

        plausible = self._second_gate_plausible
        gates = [g for g in self._pairs(g1.dir) if plausible(g.center)]
        if gates:
            # a pair seen far less often than another one farther away is made of false detections
            best = max(g.sightings for g in gates if g.cost == min(h.cost for h in gates))
            gates = [g for g in gates if g.sightings > 0.2 * best]
            return min(gates, key=lambda g: dist(g.center) + 6.0 * g.cost)
        # a single buoy beside or behind the boat was passed already; only one that is the target now can be there
        searching = self.state == NavState.FIND_GATE_2
        singles = [Gate.from_single(b, g1.dir, cfg.partial_gate_offset) for b in self._singles() if plausible(b.pos)]
        singles = [g for g in singles if not searching or g.coords(self.pos)[0] < -cfg.hull_front - 0.5]
        return min(singles, key=lambda g: dist(g.single.pos), default=None)

    def _same(self, a, b):
        # estimates of a far gate still move
        near = 0.8 + 0.08 * float(np.linalg.norm(a.center - self.pos))
        return (a.single is None) == (b.single is None) and np.linalg.norm(a.center - b.center) < near

    def _confirm(self, gate):
        """True once the same gate has been the choice long enough for how certain it is."""
        if gate is None:
            self.candidate = self.candidate_since = None
            return False
        if self.candidate is None or not self._same(gate, self.candidate):
            self.candidate_since = self.t
        self.candidate = gate
        needed = self.cfg.gate_confirm_time
        if gate.single is None:
            needed += self.cfg.uncolored_confirm_time * gate.cost
        return self.t - self.candidate_since >= needed

    def _target(self, gate, state=None):
        self.gate = gate
        self.partial_since = None
        self.log("nav_demo_gate", state=(state or self.state).name, left=rounded(gate.left), right=rounded(gate.right),
                 width=round(gate.width, 3), cost=gate.cost, single=gate.single is not None)
        if state is not None:
            self._set_state(state)

    def _refresh_gate(self):
        """Follow the buoys of the target gate, and change to a better gate if one shows up."""
        cfg = self.cfg
        gate = self.gate
        along, _ = gate.coords(self.pos)
        committed = along > -cfg.hull_front - 0.3
        reference = self.start_line.dir if self.state == NavState.GATE_1 else self.gate1.dir
        same = [g for g in self._pairs(reference) if self._same(g, gate)]
        if gate.single is None and same:
            self.gate = min(same, key=lambda g: g.cost + float(np.linalg.norm(g.center - gate.center)))
        elif gate.single is not None:
            tracks = self.memory.trusted()
            if tracks and not any(b is gate.single for b in tracks):  # forgotten and found again
                nearest = min(tracks, key=lambda b: np.linalg.norm(b.pos - gate.single.pos))
                if nearest.color is not None and np.linalg.norm(nearest.pos - gate.single.pos) < 0.5 * cfg.min_gate_width + 0.3:
                    gate.single = nearest
            self.gate = Gate.from_single(gate.single, reference, cfg.partial_gate_offset)
        gone = gate.single is None and any(
            all(np.linalg.norm(b.pos - p) > 1.0 for b in self.memory.trusted()) for p in (gate.left, gate.right))
        if gone and not committed:
            # one of its buoys turned out to be somewhere else: go on with the same gate at its right place
            moved = [g for g in self._pairs(reference) if g.cost <= gate.cost and np.linalg.norm(g.center - gate.center) < 1.5
                     and min(np.linalg.norm(g.left - gate.left), np.linalg.norm(g.right - gate.right)) < 0.6]
            if moved:
                self.lost_since = None
                return self._target(min(moved, key=lambda g: g.cost))
            self.lost_since = self.t if self.lost_since is None else self.lost_since
            if self.t - self.lost_since > cfg.target_lost_time:  # its buoys were moved or forgotten: choose again
                self._set_state(NavState.FIND_GATE_1 if self.state == NavState.GATE_1 else NavState.FIND_GATE_2)
                return
        else:
            self.lost_since = None
        if committed and gate.single is None:
            return
        new = self._first_gate() if self.state == NavState.GATE_1 else self._second_gate()
        if new is None or self._same(new, self.gate) or \
                (committed and np.linalg.norm(new.center - self.gate.center) > cfg.max_gate_width):
            self.candidate = self.candidate_since = None
            return
        nearer = self.state == NavState.GATE_1 and \
            np.linalg.norm(new.center - self.pos) < np.linalg.norm(self.gate.center - self.pos)
        if (new.cost < self.gate.cost or (nearer and new.cost <= self.gate.cost)) and self._confirm(new):
            self._target(new)

    # ---------------------------------------------------------------- states

    def _find_gate_1(self, dt):
        cfg = self.cfg
        gate = self._first_gate()
        waited = self.t - self.state_time
        if cfg.look_around_first and waited < cfg.sweep_period and gate is not None \
                and np.linalg.norm(gate.center - self.pos) > cfg.sure_first_gate_dist:
            angle = math.radians(cfg.sweep_angle) * math.sin(2 * math.pi * waited / cfg.sweep_period)
            return self._hold(self.hold_point, self.start_line.heading + angle, dt)
        if self._confirm(gate):
            self._target(gate, NavState.GATE_1)
            return self._go_through_gate(dt)
        if waited < cfg.no_detection_wait:
            return self._hold(self.hold_point, self.start_line.heading + self._sweep(waited), dt)
        # nothing to see: go straight ahead, and take it from there
        travelled, _ = self.start_line.coords(self.pos)
        if travelled > cfg.blind_first_gate_dist:
            self.gate1 = Gate.on_line(self.start_line.center + 0.5 * travelled * self.start_line.dir, self.start_line.dir)
            self.log("nav_demo_gate_1_assumed", position=rounded(self.gate1.center))
            self._set_state(NavState.FIND_GATE_2)
            return self._find_gate_2(dt)
        return self._go_straight(self.start_line, dt)

    def _find_gate_2(self, dt):
        gate = self._second_gate()
        if self._confirm(gate):
            self._target(gate, NavState.GATE_2)
            return self._go_through_gate(dt)
        if self.gate1.coords(self.pos)[0] > self.cfg.search_distance:
            return self._give_up("gate 2 not found within search_distance", dt)
        late = self.gate1.coords(self.pos)[0] - self.cfg.late_sweep_dist
        if late > 0 and gate is None and self.gate1.cost < 9.0:
            sweep = math.radians(self.cfg.sweep_angle) * math.sin(2 * math.pi * late / (self.cfg.sweep_period * self.cfg.search_speed))
            return self._go_straight(self.gate1, dt, sweep)
        return self._go_straight(self.gate1, dt)

    def _go_straight(self, line, dt, sweep=0.0):
        """Follow a line at search speed, around whatever is in the way."""
        along, left = line.coords(self.pos)
        lateral = self._lateral_command(left - self._free_offset(line, along, left, math.inf), dt)
        cmd = self._command(line, self.cfg.search_speed, lateral, line.heading + sweep, dt)
        if self.blocked_since is None or along > self.blocked_along + 0.5:
            self.blocked_since, self.blocked_along = self.t, along
        elif self.t - self.blocked_since > self.cfg.blocked_time:
            return self._give_up("way ahead is blocked", dt)
        return cmd

    def _go_through_gate(self, dt):
        cfg = self.cfg
        self._refresh_gate()
        if self.state in (NavState.FIND_GATE_1, NavState.FIND_GATE_2):  # lost it
            return self._hold(self.pos, self.gate.heading, dt)
        gate = self.gate
        along, left = gate.coords(self.pos)
        inside = abs(left) < gate.width / 2
        if self.prev_along is not None and self.prev_along < 0 <= along and inside:
            self.crossings.append((left, gate.width))
            self.log("nav_demo_crossing", state=self.state.name, offset=round(left, 3), width=round(gate.width, 3))
        self.prev_along = along

        if self.state == NavState.GATE_1 and along > cfg.hull_rear + cfg.exit_margin and inside:
            self.gate1 = self._final_gate(gate)
            self.memory.calibrate_rate([gate.left, gate.right])
            if self.position_known and gate.single is None:
                left, right = self.memory.calibrate_range([gate.left, gate.right])
                if left is not None and right is not None \
                        and cfg.min_gate_width < np.linalg.norm(left - right) < cfg.max_gate_width \
                        and Gate(left, right).dir @ gate.dir > 0.7:
                    self.gate1 = Gate(left, right, gate.cost)  # its direction is where to look for gate 2
                self.log("nav_demo_range_scale", scale=round(self.memory.range_scale, 3))
            self._set_state(NavState.FIND_GATE_2)
            return self._find_gate_2(dt)
        if self.state == NavState.GATE_2 and along > cfg.hull_rear + cfg.stop_margin and inside:
            self.hold_point = gate.center + (along + 0.5 * cfg.gate_speed) * gate.dir
            self._set_state(NavState.STOPPING)
            return self._stop(dt)

        self.inside_opening = along > -cfg.hull_front and inside  # bow is through: only forward from here
        if not self.position_known and self.fix is not None and not self.inside_opening \
                and self.t - self.fix[0] < cfg.position_loss_wait:
            return self._to_body(np.zeros(2), self.yaw, dt)

        # blend from facing the direction of travel (far away) to facing the gate (from align_dist on)
        near = float(np.clip((along + 2 * cfg.align_dist) / cfg.align_dist, 0.0, 1.0))
        offset = 0.0 if near >= 1.0 else self._free_offset(gate, along, left, -along - 1.0)
        lateral = self._lateral_command(left - offset, dt)
        speed = cfg.cruise_speed + near * (cfg.gate_speed - cfg.cruise_speed)
        heading = gate.heading + (1.0 - near) * math.atan2(lateral, speed)

        clear = gate.width / 2 - cfg.hull_half_width - cfg.buoy_radius  # free space on each side when centered
        ok = float(np.clip(0.6 * clear, 0.1, 0.35))
        in_opening = self.inside_opening or (along > -cfg.hull_front - 0.2 and abs(left) < 1.3 * ok)
        if not in_opening:
            allowed = ok + cfg.funnel_slope * max(0.0, -along - cfg.align_dist)
            heading_error = abs(wrap_angle(gate.heading - self.yaw))
            speed *= float(np.clip(2.0 - 2.0 * abs(left - offset) / allowed, 0.0, 1.0))
            if near >= 1.0:
                speed *= float(np.clip(2.0 - heading_error / math.radians(6.0), 0.0, 1.0))
            if abs(left) > 1.2 * allowed and along > -0.8 * cfg.align_dist:
                speed = -0.6 * cfg.gate_speed  # too close and not lined up
            elif gate.single is not None and along > -cfg.align_dist:
                if not self._single_is_gate():
                    self.ignored.append(gate.single)
                    self.log("nav_demo_buoy_ignored", position=rounded(gate.single.pos))
                    self._set_state(NavState.FIND_GATE_1 if self.state == NavState.GATE_1 else NavState.FIND_GATE_2)
                    return self._hold(self.pos, gate.heading, dt)
                if self.t - self.partial_since < cfg.partial_gate_wait:
                    speed = float(np.clip(-cfg.align_dist - along, -0.5, 0.0))
            if along > -cfg.hull_front - cfg.buoy_radius - 0.3 and abs(left) > gate.width / 2:
                # beside the gate: get clear of its outer buoy before backing up past it
                clear_at = gate.width / 2 + cfg.hull_half_width + cfg.buoy_radius + 0.4
                lateral = math.copysign(cfg.max_lateral_speed, left) if abs(left) < clear_at else 0.0
        return self._command(gate, speed, lateral, heading, dt)

    def _final_gate(self, gate):
        """The gate just passed: if its second buoy was only seen on the way, now its true direction is known."""
        if gate.single is None:
            return gate
        cfg = self.cfg
        gates = [Gate(a.pos, b.pos) for a in self.memory.trusted() for b in self.memory.trusted()
                 if cfg.min_gate_width < np.linalg.norm(a.pos - b.pos) < cfg.max_gate_width]
        gates = [g for g in gates if g.dir @ gate.dir > 0.5 and abs(g.coords(self.pos)[1]) < g.width / 2
                 and np.linalg.norm(g.center - gate.center) < 1.2]
        return min(gates, key=lambda g: np.linalg.norm(g.center - gate.center), default=gate)

    def _single_is_gate(self):
        """While waiting for the second buoy: False once it is clear that the single one is a false detection."""
        if self.partial_since is None:
            self.partial_since = self.t
        if self.t - self.partial_since < self.cfg.partial_gate_wait:
            return self.memory.solid(self.gate.single, 0.5) is not False  # give up early only if it is clear
        return self._real(self.gate.single)

    def _real_gate_ahead(self):
        """There is a better gate ahead than the one just passed as the last one: that was a false detection."""
        passed = self.gate
        if self.reason or passed is None or self.gate1 is None:
            return False
        used = [passed.single.pos] if passed.single is not None else [passed.left, passed.right]
        for gate in self._pairs(self.gate1.dir, uncolored_range=self.cfg.second_try_range):
            if gate.coords(self.pos)[0] < -1.0 and self._second_gate_plausible(gate.center) \
                    and min(np.linalg.norm(b - u) for b in (gate.left, gate.right) for u in used) > 1.0 \
                    and (gate.cost < 1.5 if passed.single is not None else gate.cost == 0.0
                         and gate.sightings > 1.5 * passed.sightings):
                return True
        return False

    def _stop(self, dt):
        if self._real_gate_ahead():
            self.log("nav_demo_gate_was_false", center=rounded(self.gate.center))
            if self.gate.single is not None:
                self.ignored.append(self.gate.single)
            self._set_state(NavState.FIND_GATE_2)
            return self._find_gate_2(dt)
        if np.linalg.norm(self.velocity) > 0.12:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.t
        if (self.still_since is not None and self.t - self.still_since > 1.5) or self.t - self.state_time > 20.0:
            self._set_state(NavState.FAILED if self.reason else NavState.DONE)
            return STOP
        return self._hold(self.hold_point, self.gate.heading, dt)

    # ---------------------------------------------------------------- control

    def _sweep(self, waited):
        """Heading offset [rad] while looking for gate 1: nothing at first, then slowly left and right."""
        if waited < self.cfg.sweep_delay:
            return 0.0
        phase = 2 * math.pi * (waited - self.cfg.sweep_delay) / self.cfg.sweep_period
        return math.radians(self.cfg.sweep_angle) * math.sin(phase)

    def _obstacles(self):
        """Buoys (with their radius) and fresh LiDAR outline points: [(position, radius)]."""
        buoys = [b.pos for b in self.memory.trusted() if self.memory.solid(b) is not False]
        if self.state in (NavState.GATE_1, NavState.GATE_2, NavState.STOPPING) and self.gate.single is None \
                and self.gate.cost < 9.0:  # the gate's own buoys, with the corrected width
            own = [self.gate.left, self.gate.right]
            buoys = own + [p for p in buoys if min(np.linalg.norm(p - o) for o in own) > 0.6]
        obstacles = [(p, self.cfg.buoy_radius) for p in buoys]
        if self.t - self.points_time < 1.0:
            obstacles += [(p, 0.0) for p in self.points if np.linalg.norm(p - self.pos) < self.cfg.avoid_range + 2.0]
        return obstacles

    def _free_offset(self, line, along, left, until):
        """Offset from a line closest to it (and to the boat) where the next metres are free of obstacles."""
        cfg = self.cfg
        near = []
        for p, radius in self._obstacles():
            a, side = line.coords(p)
            if along - cfg.hull_rear < a < along + min(cfg.avoid_range, until):
                near.append((side, radius + cfg.hull_half_width + 2 * cfg.avoid_margin))
        if not near:
            return 0.0
        options = [o for o in np.arange(-4.0, 4.01, 0.1) if all(abs(o - side) > keep for side, keep in near)]
        return float(min(options, key=lambda o: abs(o) + 0.5 * abs(o - left), default=0.0))

    def _lateral_command(self, left, dt):
        """Velocity to the left [m/s] that brings the boat onto the line."""
        if abs(left) > 1.0:
            self.lateral_pid.integral = 0.0  # it corrects steady offsets; don't wind up during the approach
        self.lateral_pid.update(left, dt)
        return self.lateral_pid.get_effort()

    def _command(self, gate, speed, lateral, heading, dt):
        """Body-frame command for a velocity along/left of a gate's line and a heading."""
        # the boat's real speed for a command is uncertain (thruster deadband, drag): correct it
        self.speed_correction = float(np.clip(
            self.speed_correction + self.cfg.speed_ki * (speed - float(self.velocity @ gate.dir)) * dt, -0.3, 0.5))
        if speed <= 0.05:
            self.speed_correction = 0.0
        return self._to_body((speed + self.speed_correction) * gate.dir + lateral * gate.normal, heading, dt)

    def _hold(self, point, heading, dt):
        v = self.cfg.hold_p * (np.asarray(point) - self.pos)
        norm = float(np.linalg.norm(v))
        if norm > self.cfg.gate_speed:
            v = v * self.cfg.gate_speed / norm
        self.speed_correction = 0.0
        return self._to_body(v, heading, dt)

    def _avoid(self, v):
        """Remove the part of a body-frame velocity that would bring the hull too close to an obstacle."""
        cfg = self.cfg
        to_body = rotation(-self.yaw)
        low, high = np.array([-cfg.hull_rear, -cfg.hull_half_width]), np.array([cfg.hull_front, cfg.hull_half_width])
        for pos, radius in self._obstacles():
            p = to_body @ (pos - self.pos)
            if np.linalg.norm(p) > 4.0:
                continue
            now = p - np.clip(p, low, high)  # from the closest point of the hull
            ahead = p - v * cfg.avoid_lookahead
            soon = ahead - np.clip(ahead, low, high)
            dist = float(np.linalg.norm(now))
            if dist < 1e-6 or np.linalg.norm(soon) - radius > cfg.avoid_margin:
                continue
            towards = now / dist
            if self.inside_opening:  # between the buoys: only keep the distance sideways, don't stop there
                towards = np.array([0.0, np.sign(p[1])])
            v = v - max(0.0, float(v @ towards)) * towards
            if dist - radius < 0.5 * cfg.avoid_margin:
                v = v - 0.15 * towards
        return v

    def _to_body(self, v, heading, dt):
        """Velocity loop: command that makes the boat reach a fixed-frame velocity and a heading."""
        self.heading_pid.set_setpoint(heading)
        self.heading_pid.update(self.yaw, dt)
        to_body = rotation(-self.yaw)
        wanted = np.append(self._avoid(to_body @ v), self.heading_pid.get_effort())
        self.wanted = np.append(to_body.T @ wanted[:2], wanted[2])
        measured = np.append(to_body @ self.velocity, self.yaw_rate)
        drag = np.array(self.cfg.drag_constants)
        force = drag * wanted * np.abs(wanted) \
            + np.array(self.cfg.inertia) * np.array(self.cfg.velocity_gain) * (wanted - measured)
        cmd = np.sign(force) * np.sqrt(np.abs(force) / drag)
        limits = np.array([self.cfg.max_cmd_speed, self.cfg.max_cmd_speed, 2 * self.cfg.max_yaw_rate])
        return Command(*(float(x) for x in np.clip(cmd, -limits, limits)))
