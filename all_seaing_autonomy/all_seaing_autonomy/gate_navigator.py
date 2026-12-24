"""
Guidance for driving through two red/green gates in a row and stopping (RoboBoat 2027 Autonomous Navigation
Demonstration). No ROS in here: roboboat/nav_demo.py wraps it, sim_tests/nav_demo_fast_sim.py tests it.

Everything is relative to the boat (base_link: x forward, y left; metres, radians). There is no odometry, map or
fixed frame. Inputs are the camera detections (color, bearing, range) and, if there is one, the gyro's yaw rate.
Output is a body velocity (vx, vy, wz).

Every tick:
1. Buoys: move the ones seen lately by the boat's own motion (its commands and the yaw rate), then correct them with
   the new detections. If they keep moving differently than expected, that is drift (current, uneven thrusters).
2. Gate: the nearest pair of buoys at a gate's width, red on the left. A buoy whose partner isn't seen also counts, as
   a gate on its correct side. Close to a gate, stay with it until it is behind the stern. Stop after the second.
3. Drive: sideways onto the gate's center line and turned along it; forward only while the sideways error is small
   enough for the distance that is left. Without any gate, go straight ahead, and stop after search_distance.
"""
import math
from collections import namedtuple
from dataclasses import dataclass

import numpy as np


@dataclass
class GateNavigatorConfig:
    """Tunables. The boat's values are in config/course/nav_demo_*.yaml in all_seaing_bringup."""

    # speeds [m/s, rad/s]
    speed: float = 0.5  # towards and through a gate
    search_speed: float = 0.8  # straight ahead without a gate ...
    slow_speed: float = 0.3  # ... and while there is something that may become one
    max_lateral_speed: float = 0.4
    max_yaw_rate: float = 0.3
    # control
    lateral_gain: float = 0.8  # sideways error [m] -> velocity [m/s]
    yaw_gain: float = 0.8  # heading error [rad] -> yaw rate [rad/s]
    pass_dist: float = 0.3  # no more waiting or backing up this close to a gate [m]
    tolerance: float = 0.08  # sideways error in a gate that doesn't slow the boat down [m] ...
    center_dist: float = 1.0  # lined up this far before a gate [m]: its buoys leave the front camera's view
    funnel: float = 0.25  # ... how much larger it can be per metre before the gate ...
    strictness: float = 6.0  # ... and how fast the boat slows down beyond it [1/m]
    # gates [m]
    gate_width: tuple = (1.2, 4.0)  # wider than the rules (1.8-3.0), as the ranges are rough
    half_gate: float = 1.0  # from a buoy to the center of its gate if the other buoy isn't seen
    min_spacing: float = 5.5  # gate 2 is at least this far from gate 1
    single_cost: float = 4.0  # prefer a pair up to this much farther than a single buoy
    align_range: tuple = (5.0, 10.0)  # head for a gate's center beyond the second, along its direction within the first
    min_cos: float = -0.3  # of the angle between a gate's direction and the way to it: not from behind
    commit_dist: float = 3.0  # this close, stay with this gate
    blind_dist: float = 1.3  # this close, its buoys can be out of view
    clear_dist: float = 2.0  # it is passed when it is this far behind base_link; more than the stern
    look_around: bool = False  # for only one camera: at the start, without a gate within first_gate_dist, ...
    look_time: float = 16.0  # ... look left and right this long [s] ...
    look_angle: float = 0.9  # ... and this far [rad]
    first_gate_dist: float = 9.0  # gate 2 is farther than this from the start
    max_turned: float = 0.15  # don't go straight ahead while turned more than this [rad]
    search_distance: float = 42.0  # stop after going straight without a gate this far
    # buoys
    memory: float = 3.0  # forget a buoy not seen for this long [s]
    min_sightings: int = 3  # before a buoy counts in a pair ...
    single_sightings: int = 5  # ... or alone
    min_seen: float = 0.2  # it also has to be in this fraction of the images: false detections flicker
    bearing_gain: float = 0.5  # how much one detection corrects a buoy's bearing ...
    range_gain: float = 0.35  # ... and its range, which is rougher
    drift_gain: float = 0.02  # how fast the drift follows what the buoys within drift_range [m] show
    drift_range: float = 6.0
    max_drift: float = 0.3  # [m/s]
    # xdrive_controller.py turns a velocity command v into the force drag * v^2, so small corrections would barely
    # push the boat. _drive() commands the force that brings the boat to the wanted velocity.
    drag_constants: tuple = (50.0, 50.0, 200.0)  # same as xdrive_controller's
    inertia: tuple = (35.0, 35.0, 6.0)  # mass, mass, yaw inertia (in the force units of drag_constants)
    response: tuple = (1.5, 1.5, 2.0)  # how fast the velocity should follow [1/s]
    lag: float = 0.3  # delay of the thrusters [s]
    stop_time: float = 4.0  # the boat glides this long at the end [s]


Command = namedtuple("Command", ["vx", "vy", "wz"])


def clamp(value, limit):
    return min(max(value, -limit), limit)


def polar(bearing, dist):
    return dist * np.array([math.cos(bearing), math.sin(bearing)])


def left_of(direction):
    return np.array([-direction[1], direction[0]])


class Buoy:
    def __init__(self, bearing, dist):
        self.pos = polar(bearing, dist)
        self.red = 0.0  # 1: always seen red ... -1: always green
        self.last_seen = 0.0
        self.sightings, self.images, self.missed = 0, 0, 0  # images with it, since its first, since its last


class GateNavigator:
    def __init__(self, config=None, log=None):
        self.cfg = config or GateNavigatorConfig()
        self.log = log or (lambda event, **data: None)
        self.done = False
        self.gates_passed = 0
        self.last_t = None
        # motion
        self.vel = np.zeros(3)  # what the commands so far should lead to
        self.moving = np.zeros(3)  # the same when the thrusters have acted
        self.drift = np.zeros(2)  # velocity on top of that
        self.yaw_rate = 0.0
        self.turned = 0.0  # heading relative to the last gate's direction, or to the start
        self.travelled = math.inf  # since the last gate
        self.searched = 0.0  # distance without a gate
        self.looking = 0.0  # time since the start
        self.stopping = None  # time since the end
        # what is around the boat
        self.buoys = []
        self.gate = None  # (center, direction) of the gate the boat is committed to
        self.gate_seen = 0.0  # last time one of its buoys was seen
        self.half_width = self.cfg.half_gate

    def update(self, t, detections=None, yaw_rate=None, age=0.0):
        """
        t: time [s]. detections: [(color "red"/"green"/None, bearing, range)] of a new image, None if there is none.
        yaw_rate: gyro, None if there is none. age: of the image [s]. Returns the velocity Command.
        """
        dt = 0.0 if self.last_t is None else clamp(t - self.last_t, 0.5)
        self.last_t = t
        self._move(dt, yaw_rate)
        if detections is not None:
            self._see(detections, age)
        if self.stopping is not None:
            self.stopping += dt
            self.done = self.stopping > self.cfg.stop_time
            return self._drive(np.zeros(2), 0.0, dt)
        gate = self._find_gate()
        # with one camera, gate 1 can be out of view at the start while gate 2 is in view: look for a near one first
        self.looking += dt
        if (self.gates_passed == 0 and self.looking < self.cfg.look_time
                and self.cfg.look_around and (gate is None or np.linalg.norm(gate[0]) > self.cfg.first_gate_dist)):
            angle = self.cfg.look_angle * math.sin(2 * math.pi * self.looking / self.cfg.look_time)
            return self._drive(np.zeros(2), angle - self.turned, dt)
        if gate is None:  # straight ahead
            speed = self.cfg.slow_speed if self.buoys else self.cfg.search_speed
            if abs(self.turned) > self.cfg.max_turned:  # face ahead first
                speed = 0.0
            self.searched += speed * dt
            if self.searched > self.cfg.search_distance:
                self._stop("no gate found")
            return self._drive(np.array([speed, 0.0]), -self.turned, dt)
        self.searched = 0.0
        center, direction = gate
        ahead, error = center @ direction, center @ left_of(direction)
        if abs(error) < self.cfg.half_gate:  # between the buoys
            if self.gate is None and ahead < self.cfg.commit_dist:
                self.gate_seen = t
            if ahead < self.cfg.commit_dist:
                self.gate = gate
            if ahead < -self.cfg.clear_dist:
                self._passed(center, direction)
        return self._drive(self._velocity(ahead, error, direction), math.atan2(direction[1], direction[0]), dt)

    def _passed(self, center, direction):
        self.gates_passed += 1
        self.log("gate_passed", number=self.gates_passed)
        self.gate, self.buoys = None, [b for b in self.buoys if (b.pos - center) @ direction > 2.0]
        self.travelled, self.turned = self.cfg.clear_dist, -math.atan2(direction[1], direction[0])
        if self.gates_passed == 2:
            self._stop("finished")

    def _stop(self, reason):
        self.log("stop", reason=reason, gates_passed=self.gates_passed)
        self.stopping = 0.0

    # ---------------------------------------------------------------- buoys

    def _move(self, dt, yaw_rate):
        """The boat has moved, so everything around it moves the other way."""
        self.moving += (self.vel - self.moving) * min(1.0, dt / self.cfg.lag)
        self.yaw_rate = self.moving[2] if yaw_rate is None else yaw_rate
        angle, step = self.yaw_rate * dt, (self.moving[:2] + self.drift) * dt
        self.turned += angle
        self.travelled += np.linalg.norm(step)
        turn = np.array([[math.cos(angle), math.sin(angle)], [-math.sin(angle), math.cos(angle)]])
        for buoy in self.buoys:
            buoy.pos = turn @ (buoy.pos - step)
        if self.gate is not None:
            self.gate = turn @ (self.gate[0] - step), turn @ self.gate[1]

    def _see(self, detections, age):
        """Correct the buoys with the detections of one image; the nearest matches belong together."""
        cfg, t = self.cfg, self.last_t
        for buoy in self.buoys:
            buoy.images += 1
            buoy.missed += 1
        seen, matches = [], []
        for color, bearing, dist in detections:
            x, y = polar(bearing, dist) - (self.moving[:2] + self.drift) * age  # the boat has moved since the image
            seen.append((color, math.atan2(y, x) - self.yaw_rate * age, math.hypot(x, y)))
        for i, (_, bearing, dist) in enumerate(seen):
            for buoy in self.buoys:
                r = np.linalg.norm(buoy.pos)
                sideways = r * abs(math.remainder(math.atan2(buoy.pos[1], buoy.pos[0]) - bearing, 2 * math.pi))
                if sideways < 0.6 + 0.05 * r and abs(dist - r) < 0.5 + 0.35 * r:
                    matches.append((sideways + 0.3 * abs(dist - r), i, buoy))
        match = {}
        for _, i, buoy in sorted(matches, key=lambda m: m[0]):
            if i not in match and buoy not in match.values():
                match[i] = buoy
        for i, (color, bearing, dist) in enumerate(seen):
            buoy = match.get(i)
            if buoy is None:
                buoy = Buoy(bearing, dist)
                buoy.images, buoy.last_seen = 1, t
                self.buoys.append(buoy)
            buoy.sightings += 1
            r, b = np.linalg.norm(buoy.pos), math.atan2(buoy.pos[1], buoy.pos[0])
            off = math.remainder(bearing - b, 2 * math.pi)
            if buoy.sightings > 5 and r < cfg.drift_range:  # it moved differently than expected
                self.drift -= cfg.drift_gain * r * off / max(t - buoy.last_seen, 0.1) * left_of(polar(b, 1.0))
                self.drift *= min(1.0, cfg.max_drift / max(np.linalg.norm(self.drift), 1e-6))
            first = 1 / buoy.sightings  # average the first ones
            buoy.pos = polar(b + max(cfg.bearing_gain, first) * off, r + max(cfg.range_gain, first) * (dist - r))
            buoy.red += max(0.1, first) * ({"red": 1, "green": -1}.get(color, 0) - buoy.red)
            buoy.last_seen, buoy.missed = t, 0
        # forget new ones sooner, but none within a few images
        self.buoys = [b for b in self.buoys if b.missed <= 4
                      or t - b.last_seen < (cfg.memory if b.sightings >= cfg.min_sightings else 1.0)]

    # ---------------------------------------------------------------- gate

    def _find_gate(self):
        """(center, direction) of the gate to drive through, None if there is none."""
        cfg = self.cfg
        buoys = [b for b in self.buoys if b.sightings >= max(cfg.min_sightings, cfg.min_seen * b.images)]
        pairs = []  # (center, direction, half width)
        for left in buoys:
            for right in buoys:
                across = left.pos - right.pos
                width = np.linalg.norm(across)
                if cfg.gate_width[0] < width < cfg.gate_width[1] and left.red - right.red > -1:  # not green - red
                    pairs.append(((left.pos + right.pos) / 2, -left_of(across) / width, width / 2))
        if self.gate is not None:
            gate = self._update_gate(buoys, pairs)
            if gate is not None:
                return gate
            self.gate = None  # it was a false detection

        best, best_cost = None, math.inf
        for center, normal, half_width in pairs:
            dist = np.linalg.norm(center)
            if center[0] < 0 or normal @ center < cfg.min_cos * dist or self.travelled + dist < cfg.min_spacing:
                continue
            if dist < best_cost:
                # far away the ranges are too rough for the gate's direction: go to its center
                near = min(max((cfg.align_range[1] - dist) / (cfg.align_range[1] - cfg.align_range[0]), 0.0), 1.0)
                direction = near * normal + (1 - near) * center / dist
                best, best_cost = (center, direction / np.linalg.norm(direction)), dist
                self.half_width = half_width
        for buoy in buoys:
            dist = np.linalg.norm(buoy.pos)
            if (buoy.pos[0] < 0 or abs(buoy.red) < 0.3 or buoy.sightings <= cfg.single_sightings
                    or self.travelled + dist < cfg.min_spacing or dist + cfg.single_cost > best_cost):
                continue
            # gate 2 faces about the same way as gate 1; of gate 1 only the way to it is known
            direction = polar(-self.turned, 1.0) if self.gates_passed else buoy.pos / dist
            center = buoy.pos - math.copysign(cfg.half_gate, buoy.red) * left_of(direction)
            if not self.gates_passed:
                direction = center / np.linalg.norm(center)
            best, best_cost, self.half_width = (center, direction), dist + cfg.single_cost, cfg.half_gate
        return best

    def _update_gate(self, buoys, pairs):
        """The gate the boat is committed to, corrected by its buoys. None if they are gone but should be in view."""
        center, direction = self.gate
        near = [(np.linalg.norm(c - center), c, n, w) for c, n, w in pairs if n @ direction > 0.3]
        pair = min(near, key=lambda p: p[0], default=None)
        if pair is not None and pair[0] < 2.0:
            self.gate_seen, self.half_width = self.last_t, pair[3]
            return pair[1], pair[2]
        across = self.half_width * left_of(direction)
        offsets = [b.pos - post for b in buoys for post in (center + across, center - across)]
        offset = min(offsets, key=np.linalg.norm, default=None)
        if offset is not None and np.linalg.norm(offset) < 0.7:
            self.gate_seen = self.last_t
            return center + offset, direction
        if center @ direction < self.cfg.blind_dist or self.last_t < self.gate_seen + self.cfg.memory:
            return self.gate
        return None

    # ---------------------------------------------------------------- control

    def _velocity(self, ahead, error, direction):
        """Along the gate's center line and towards it. ahead: distance to the gate, error: line to the left [m]."""
        cfg = self.cfg
        forward = cfg.speed
        if ahead > cfg.pass_dist or abs(error) > cfg.half_gate:  # not in the gate yet: slow down, wait or back up
            allowed = cfg.tolerance + cfg.funnel * max(ahead - cfg.center_dist, 0.0)
            forward = cfg.speed * min(max(1.0 - cfg.strictness * (abs(error) - allowed), -0.5), 1.0)
        return forward * direction + clamp(cfg.lateral_gain * error, cfg.max_lateral_speed) * left_of(direction)

    def _drive(self, velocity, turn, dt):
        """Command for a velocity over ground [m/s] while turning by `turn` [rad]."""
        cfg = self.cfg
        wanted = np.append(velocity - self.drift, clamp(cfg.yaw_gain * turn, cfg.max_yaw_rate))
        acc = np.array(cfg.response) * (wanted - self.vel)
        force = np.array(cfg.inertia) * acc / np.array(cfg.drag_constants) + self.vel * np.abs(self.vel)
        self.vel = self.vel + acc * dt
        return Command(*(float(c) for c in np.sign(force) * np.sqrt(np.abs(force))))
