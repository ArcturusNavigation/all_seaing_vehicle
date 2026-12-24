#!/usr/bin/env python3
"""
Monte Carlo test of the Autonomous Navigation Demonstration guidance (gate_navigator.py) at the
size of the real boat and course, without ROS or Gazebo (about 1 s per run and CPU core).

What is simulated, with new random values each run (see Conditions):
- Boat: 3-DOF, quadratic drag, x-drive thrust allocation and output smoothing as in
  xdrive_controller.py (vehicle.launch.py parameters), motors updated at 7 Hz as in
  thrust_commander.py, actuation delay, ESC deadband, wrong drag constants, uneven thrusters, current.
- Camera boxes as bearing + range from the box size: limited view and range, missed frames, blackouts, noise,
  wrong or unknown colors, ghosts, wrong assumed buoy size, latency.
- Gyro: noise and bias. There is no position: the guidance doesn't use any.
- Persistent faults (FAULTS), on top of the random conditions, for the whole run: --faults picks how many
  runs get one or two of them.
- "blind" runs: no detections at all, on courses that are straight ahead. The boat should go straight,
  through both gates, and stop at the end of the search distance.

Usage (after sourcing the workspace):
    python3 nav_demo_fast_sim.py --runs 500 [--seed 0] [--edge 1] [--faults 0.5] [--out results.jsonl]
    python3 nav_demo_fast_sim.py --replay SEED [--edge-index I] [--plot run.png]    # one run in detail
"""
import argparse
import json
import math
import multiprocessing as mp
import os
import sys
from collections import Counter, deque
from dataclasses import asdict, dataclass

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from nav_demo_course import Course, edge_courses, random_course, score

from all_seaing_autonomy.gate_navigator import GateNavigator, GateNavigatorConfig

DT = 1 / 60
CONTROL_EVERY = 2  # 30 Hz task loop
TIME_LIMIT = 240.0
# vehicle.launch.py, x-drive controller. Order: FR, BL, FL, BR
THRUSTER_XY = np.array([[0.27, -0.27], [-0.27, 0.27], [0.27, 0.27], [-0.27, -0.27]])
THRUSTER_ANGLE = math.radians(67.5)
DRAG = np.array([50.0, 50.0, 200.0])
SMOOTHING = 0.8
THRUST = 40.0
BUOY_RADIUS = 0.15


@dataclass
class Conditions:
    """Random physical and sensing conditions of one run."""
    mass: float
    drag_scale: list  # real drag / drag constant of the controller, per axis
    thruster_gain: list
    deadband: float  # of the [-1, 1] thruster command (ESC: +-25 us of 400)
    delay: float
    current: list
    fov: float
    max_range: float
    detect_prob: float
    range_scale: float  # measured / real range: the assumed buoy size is off
    range_noise: float  # fraction of the range
    bearing_noise: float
    wrong_color: float
    ghosts: int  # false camera detections with a color
    blackout_rate: float  # per buoy and second
    latency: float
    faults: list


# persistent faults; "buoy" ones hit one random buoy
FAULTS = {
    "buoy_uncolored": "one buoy is never labeled red or green",
    "buoy_wrong_color": "one buoy is always labeled in the other color",
    "buoy_unseen": "one buoy is never detected by anything",
    "red_as_other": "most red detections have another color (glare: seen as yellow)",
    "camera_bearing": "detections are rotated (camera calibration), up to 3 deg",
    "sensor_yaw": "sensor frame is rotated against the hull, up to 6 deg",
    "weak_thruster": "one thruster gives 20-50 %",
    "strong_current": "0.15 m/s",
    "low_battery": "all thrusters give 45-60 %",
    "command_loss": "motor commands freeze for 0.5-1.5 s now and then",
    "wrong_buoy_size": "assumed buoy height is off by 20-30 %",
    "narrow_view": "only the front camera, 80 deg",
    "no_gyro": "no yaw rate for the whole run",
    "slow_perception": "detections at 2 Hz and 0.4 s old",
    # detections that are missing for long or depend on the distance
    "two_unseen": "one buoy of each gate is never detected",
    "long_dropout": "one buoy is missing for 10-40 s at a time, seen for 3-8 s in between",
    "all_dropout": "nothing is detected for 5-15 s at a time, seen for 5-10 s in between",
    "low_rate": "every buoy is missed in 75-90 % of the images",
    "short_range": "buoys are only detected within 3-7 m",
    "color_range": "one color is only detected within 3-7 m",
    "buoy_range": "one buoy is only detected within 2-5 m",
    "near_limit": "buoys closer than 1.5-4 m are not detected",
    "partly_hidden": "a buoy's box is too small for 2-8 s at a time: it looks 1.3-2.5 times as far",
    # false detections: the range follows from the box size, so it can be anything
    "false_flicker": "random boxes in 10-30 % of the images, of any size, anywhere in view",
    "false_fixed": "2-4 things near the course look like buoys, of any size, in most images",
    "false_on_boat": "something on the boat or the lens looks like a buoy: always the same box",
    "double_boxes": "half of the buoys' boxes come with a second one of another size (reflection)",
}


def random_conditions(rng, faults):
    current = 0.15 if "strong_current" in faults else rng.uniform(0, 0.08)
    angle = rng.uniform(-math.pi, math.pi)
    gain = rng.uniform(0.45, 0.6) if "low_battery" in faults else rng.uniform(0.6, 1.15)
    gains = gain * rng.uniform(0.9, 1.1, 4)
    if "weak_thruster" in faults:
        gains[rng.integers(4)] *= rng.uniform(0.2, 0.5)
    return Conditions(
        mass=rng.uniform(25, 45), drag_scale=list(rng.uniform(0.6, 1.5, 3)), thruster_gain=list(gains),
        deadband=rng.uniform(0.03, 0.07), delay=rng.uniform(0.05, 0.25),
        current=[current * math.cos(angle), current * math.sin(angle)],
        fov=math.radians(80 if "narrow_view" in faults else rng.uniform(100, 270)), max_range=rng.uniform(8, 20),
        detect_prob=rng.uniform(0.4, 0.95),
        range_scale=1 + rng.choice([-1, 1]) * (rng.uniform(0.2, 0.3) if "wrong_buoy_size" in faults else rng.uniform(0, 0.12)),
        range_noise=rng.uniform(0.03, 0.12), bearing_noise=math.radians(rng.uniform(0.2, 1.0)),
        wrong_color=rng.uniform(0, 0.08), ghosts=int(rng.integers(0, 3)),
        blackout_rate=rng.uniform(0, 0.06),
        latency=0.4 if "slow_perception" in faults else rng.uniform(0.03, 0.25), faults=list(faults))


class Boat:
    def __init__(self, pose, cond, rng):
        self.pose, self.vel, self.c, self.rng = np.array(pose, float), np.zeros(3), cond, rng
        fx, fy = THRUST * math.sin(THRUSTER_ANGLE), THRUST * math.cos(THRUSTER_ANGLE)
        dist = np.linalg.norm(THRUSTER_XY, axis=1)
        loc = np.arctan2(abs(THRUSTER_XY[:, 0]), abs(THRUSTER_XY[:, 1]))
        torque = THRUST * dist * np.sin(THRUSTER_ANGLE + loc)
        self.B = np.array([[fx] * 4, [fy, fy, -fy, -fy], [torque[0], -torque[1], -torque[2], torque[3]]])
        self.B_pinv = np.linalg.pinv(self.B)  # least-norm solution = what xdrive_controller's optimizer finds
        self.smooth, self.motor = np.zeros(4), np.zeros(4)
        self.queue = deque()
        self.next_pwm = 0.0
        self.lost_until = 0.0
        self.inertia = cond.mass * (1.2**2 + 0.8**2) / 12

    def step(self, t, cmd):
        cmd = np.array(cmd)
        if "command_loss" in self.c.faults and t > self.lost_until and self.rng.random() < 0.08 * DT:
            self.lost_until = t + self.rng.uniform(0.5, 1.5)
        u = self.B_pinv @ (DRAG * np.sign(cmd) * cmd**2)
        u = u / max(1.0, np.max(np.abs(u)))
        self.smooth = SMOOTHING * self.smooth + (1 - SMOOTHING) * u
        if t >= self.next_pwm:
            if t >= self.lost_until:
                self.queue.append((t + self.c.delay, self.smooth.copy()))
            self.next_pwm += 1 / 7
        while self.queue and self.queue[0][0] <= t:
            self.motor = self.queue.popleft()[1]
        eff = np.where(np.abs(self.motor) < self.c.deadband, 0.0, self.motor) * np.array(self.c.thruster_gain)
        yaw = self.pose[2]
        R = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
        water = self.vel.copy()
        water[:2] -= R.T @ np.array(self.c.current)
        drag = DRAG * np.array(self.c.drag_scale) * (np.abs(water) * water + 0.05 * water)
        force = self.B @ eff - drag
        acc = force / np.array([self.c.mass, self.c.mass, self.inertia])
        acc[:2] += self.vel[2] * np.array([self.vel[1], -self.vel[0]])
        self.vel += acc * DT
        self.pose[:2] += R @ self.vel[:2] * DT
        self.pose[2] += self.vel[2] * DT


class Sensors:
    """Detections relative to the boat, and the yaw rate."""

    def __init__(self, course, cond, rng):
        self.c, self.rng, self.faults = cond, rng, cond.faults
        self.buoys = course.buoys()
        self.gyro_bias = rng.normal(0, 0.003)
        self.blackout = [0.0] * len(self.buoys)
        self.all_blackout = 0.0
        self.bad_buoy = int(rng.integers(len(self.buoys)))
        self.bearing_bias = rng.choice([-1, 1]) * math.radians(3) * rng.uniform(0.3, 1) \
            if "camera_bearing" in self.faults else 0.0
        end = max(b[1] for b in self.buoys)

        # false detections are to the side of the course: they aren't real obstacles for the scoring
        def aside():
            return float(rng.uniform(-3, end)), float(rng.choice([-1, 1]) * rng.uniform(5, 9))

        self.ghosts = [(str(rng.choice(["red", "green"])), *aside()) for _ in range(cond.ghosts)]

        extra = self.extra = np.random.default_rng(rng.integers(2**32))  # for the faults below
        faults, n = self.faults, len(self.buoys)
        self.unseen = {self.bad_buoy} if "buoy_unseen" in faults else set()
        if "two_unseen" in faults:
            self.unseen = {int(extra.integers(2)), 2 + int(extra.integers(2))}
        self.far, self.near = [math.inf] * n, 0.0
        short, bad_color = extra.uniform(3, 7), extra.choice(["red", "green"])
        for i, (color, _, _) in enumerate(self.buoys):
            if "short_range" in faults or ("color_range" in faults and color == bad_color):
                self.far[i] = short
            if "buoy_range" in faults and i == self.bad_buoy:
                self.far[i] = extra.uniform(2, 5)
        if "near_limit" in faults:
            self.near = extra.uniform(1.5, 4)
        self.rate = extra.uniform(0.1, 0.25) if "low_rate" in faults else 1.0
        self.gone = {"long_dropout": [0.0, 0.0], "all_dropout": [0.0, 0.0], "partly_hidden": [0.0, 0.0]}  # from, until
        self.hidden_buoy, self.hidden_scale = 0, 1.0
        self.flicker = extra.uniform(1, 3)
        self.false_fixed = []  # (color, x, y, size factor)
        if "false_fixed" in faults:
            for _ in range(int(extra.integers(2, 5))):
                _, x, y = self.buoys[int(extra.integers(n))]
                angle, d = extra.uniform(-math.pi, math.pi), extra.uniform(2, 6)
                self.false_fixed.append((str(extra.choice(["red", "green"])), x + d * math.cos(angle),
                                         y + d * math.sin(angle), math.exp(extra.uniform(-1.1, 1.1))))
        self.on_boat = (str(extra.choice(["red", "green"])), extra.uniform(-0.5, 0.5) * cond.fov, extra.uniform(0.5, 8))

    def is_gone(self, fault, t, away, back):
        """Whether a fault that comes and goes is active; new times (uniform within away and back) when it ends."""
        if fault not in self.faults:
            return False
        start, end = self.gone[fault]
        if t >= end:
            start = t + self.extra.uniform(*back) * (0.5 if end == 0 else 1)
            self.gone[fault] = [start, start + self.extra.uniform(*away)]
            self.hidden_buoy = int(self.extra.integers(len(self.buoys)))
            self.hidden_scale = self.extra.uniform(1.3, 2.5)
        return t >= start

    def yaw_rate(self, true_rate):
        """Gyro [rad/s], None if there is none."""
        return None if "no_gyro" in self.faults else true_rate + self.gyro_bias + self.rng.normal(0, 0.01)

    def detect(self, t, pose, dt):
        """Detections of one image, relative to the boat."""
        c, rng, faults = self.c, self.rng, self.faults
        if rng.random() < 0.05 * dt:
            self.all_blackout = t + rng.uniform(0.5, 2.5)
        R = np.array([[math.cos(pose[2]), -math.sin(pose[2])], [math.sin(pose[2]), math.cos(pose[2])]])
        if t < self.all_blackout or "blind" in faults or self.is_gone("all_dropout", t, (5, 15), (5, 10)):
            return []
        long_dropout = self.is_gone("long_dropout", t, (10, 40), (3, 8))
        partly_hidden = self.is_gone("partly_hidden", t, (2, 8), (2, 8))
        places = [R.T @ (np.array([x, y]) - pose[:2]) for _, x, y in self.buoys]
        places = [(float(np.linalg.norm(p)), math.atan2(p[1], p[0])) for p in places]

        def look(color, x, y, prob, size=1.0):
            p = R.T @ (np.array([x, y]) - pose[:2])
            dist, bearing = float(np.linalg.norm(p)), math.atan2(p[1], p[0])
            if dist > c.max_range or abs(bearing) > c.fov / 2 or rng.random() > prob * (1 - 0.6 * (dist / c.max_range)**2):
                return
            detections.append((color, bearing + self.bearing_bias + rng.normal(0, c.bearing_noise),
                               size * dist * c.range_scale * max(0.3, 1 + rng.normal(0, c.range_noise))))

        detections = []
        for i, (color, x, y) in enumerate(self.buoys):
            if rng.random() < c.blackout_rate * dt:
                self.blackout[i] = t + rng.uniform(1.0, 4.0)
            bad = i == self.bad_buoy
            dist, bearing = places[i]
            if t < self.blackout[i] or i in self.unseen or (bad and long_dropout) or not self.near < dist < self.far[i] \
                    or (self.rate < 1 and self.extra.random() > self.rate):
                continue
            if any(d < dist and abs(math.remainder(b - bearing, 2 * math.pi)) < BUOY_RADIUS / d for d, b in places):
                continue  # behind another buoy
            if (bad and "buoy_wrong_color" in faults) or rng.random() < c.wrong_color:
                color = "green" if color == "red" else "red"
            if (bad and "buoy_uncolored" in faults) or rng.random() < 0.05 \
                    or (color == "red" and "red_as_other" in faults and rng.random() < 0.8):
                color = None
            size = self.hidden_scale if partly_hidden and i == self.hidden_buoy else 1.0
            look(color, x, y, c.detect_prob, size)
            if "double_boxes" in faults and self.extra.random() < 0.5:
                look(color, x, y, c.detect_prob, size * self.extra.choice([0.6, 1.6]))
        for color, x, y in self.ghosts:
            look(color, x, y, 0.15 * c.detect_prob)
        for color, x, y, size in self.false_fixed:
            look(color, x, y, 0.8, size)
        if "false_flicker" in faults:
            for _ in range(self.extra.poisson(self.flicker * 0.1)):
                detections.append((str(self.extra.choice(["red", "green"])), self.extra.uniform(-0.5, 0.5) * c.fov,
                                   math.exp(self.extra.uniform(math.log(0.5), math.log(20)))))
        if "false_on_boat" in faults and self.extra.random() < 0.9:
            color, bearing, dist = self.on_boat
            detections.append((color, bearing, dist * (1 + self.extra.normal(0, 0.03))))
        return detections


def simulate(course, seed, overrides=None, log=None, faults=()):
    rng = np.random.default_rng([seed, 1])
    cond = random_conditions(rng, faults)
    config = GateNavigatorConfig(**(overrides or {}))
    config.look_around = cond.fov < math.radians(120)  # nav_demo.py: only one camera
    nav = GateNavigator(config, log=log)
    boat, sensors = Boat(course.start_pose(), cond, rng), Sensors(course, cond, rng)
    hull_offset = rng.choice([-1, 1]) * math.radians(6) * rng.uniform(0.3, 1) if "sensor_yaw" in faults else 0.0
    def state():
        return f"{'done' if nav.done else 'gate' if nav.searched == 0 else 'search'}_{nav.gates_passed}"

    history = deque()
    trajectory, cmd, states = [], (0, 0, 0), []
    done_at = None
    frame = 30 if "slow_perception" in faults else 6
    for k in range(int(TIME_LIMIT * 1.05 / DT)):
        t = k * DT
        # the command is relative to the sensors' frame; the thrusters are fixed to the hull
        c, s = math.cos(hull_offset), math.sin(hull_offset)
        boat.step(t, (c * cmd[0] - s * cmd[1], s * cmd[0] + c * cmd[1], cmd[2]))
        history.append((t, boat.pose.copy()))
        while len(history) > 1 and history[1][0] <= t - cond.latency:
            history.popleft()
        if k % 6 == 0:
            trajectory.append((t, *boat.pose))
            states.append(state())
        if k % CONTROL_EVERY == 0:
            detections = sensors.detect(t, history[0][1], frame * DT) if k % frame == 0 else None
            cmd = nav.update(t, detections, sensors.yaw_rate(boat.vel[2]))
        if nav.done:
            done_at = done_at or t
            if t > done_at + 2.0:
                break
    blind = "blind" in faults
    result = score(course, trajectory, blind or nav.gates_passed == 2, TIME_LIMIT, 40.0 if blind else 6.0)
    result.update(seed=seed, state=state(), course=course.to_dict(), conditions=asdict(cond))
    return result, trajectory, states


def make_run(kind, index, seed, fault_ratio):
    """(course, faults) of a run."""
    rng = np.random.default_rng([seed, 0])
    if kind == "blind":  # both gates straight ahead, start roughly lined up
        return Course(rng.uniform(2.6, 3.05), rng.uniform(2.6, 3.05), rng.uniform(7.6, 12), 0.0, 0.0,
                      rng.uniform(2, 4), 0.0, rng.normal(0, 0.005), "blind"), ["blind"]
    if kind.startswith("fault:"):
        return random_course(rng), kind[6:].split("+")
    if kind == "edge_narrow":  # like Gazebo's only camera
        return edge_courses()[index], ["narrow_view"]
    course = edge_courses()[index] if kind == "edge" else random_course(rng)
    faults = []
    if rng.random() < fault_ratio:
        faults = [str(f) for f in rng.choice(list(FAULTS), int(rng.integers(1, 3)), replace=False)]
    return course, faults


def _job(args):
    kind, index, seed, fault_ratio, overrides = args
    course, faults = make_run(kind, index, seed, fault_ratio)
    result, _, _ = simulate(course, seed, overrides, faults=faults)
    result.update(kind=kind, edge_index=index)
    return result


def load_config(path):
    if not path:
        return {}
    with open(path) as f:
        params = yaml.safe_load(f)["/**"]["ros__parameters"]
    names = GateNavigatorConfig.__dataclass_fields__
    return {k: tuple(v) if isinstance(v, list) else v for k, v in params.items() if k in names}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=200, help="random courses")
    parser.add_argument("--edge", type=int, default=1, help="repetitions of the edge-case courses")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--jobs", type=int, default=max(1, mp.cpu_count() - 2), help="parallel processes")
    parser.add_argument("--blind", type=int, default=20, help="runs without any detections")
    parser.add_argument("--faults", type=float, default=0.5, help="fraction of runs with persistent faults")
    parser.add_argument("--per-fault", type=int, default=0, help="also this many runs of every single fault")
    parser.add_argument("--config", help="nav_demo_real.yaml; default: the defaults in GateNavigatorConfig")
    parser.add_argument("--out", help="write one JSON line per run")
    parser.add_argument("--replay", type=int, help="run only this seed, printing the decisions")
    parser.add_argument("--kind", default="random", help="with --replay: random, edge, edge_narrow, blind or fault:<name>")
    parser.add_argument("--edge-index", type=int, default=0, help="with --replay --kind edge or edge_narrow")
    parser.add_argument("--plot", help="with --replay: save a plot here")
    args = parser.parse_args()
    overrides = load_config(args.config)

    if args.replay is not None:
        course, faults = make_run(args.kind, args.edge_index, args.replay, args.faults)
        result, traj, states = simulate(course, args.replay, overrides, log=lambda e, **f: print(e, f), faults=faults)
        print(json.dumps(result, indent=1))
        last = None
        for i, (p, s) in enumerate(zip(traj, states)):
            if s != last or i % 20 == 0:
                print(f"{p[0]:6.1f}s {s:12s} x={p[1]:6.2f} y={p[2]:6.2f} yaw={math.degrees(p[3]):6.1f}")
            last = s
        if args.plot:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
            fig, ax = plt.subplots(figsize=(12, 5))
            xy = np.array(traj)
            ax.plot(xy[:, 1], xy[:, 2], "k-", lw=1)
            for color, x, y in course.buoys():
                ax.add_patch(plt.Circle((x, y), 0.15, color=color))
            ax.set_aspect("equal")
            fig.savefig(args.plot, dpi=120)
        return

    n_edge = len(edge_courses())
    jobs = [("random", 0, args.seed + i) for i in range(args.runs)]
    jobs += [("edge", i, args.seed + 100000 + r * n_edge + i) for r in range(args.edge) for i in range(n_edge)]
    jobs += [("edge_narrow", i, args.seed + 150000 + r * n_edge + i) for r in range(args.edge) for i in range(n_edge)]
    jobs += [("blind", 0, args.seed + 200000 + i) for i in range(args.blind)]
    jobs += [("fault:" + f, 0, args.seed + 300000 + i) for f in FAULTS for i in range(args.per_fault)]
    with mp.Pool(args.jobs) as pool:
        results = pool.map(_job, [(*j, args.faults, overrides) for j in jobs], chunksize=1)
    if args.out:
        with open(args.out, "w") as f:
            f.writelines(json.dumps(r) + "\n" for r in results)
    failed = [r for r in results if not r["passed"]]
    clear = np.array([r["min_clearance"] for r in results])
    times = np.array([r["time"] for r in results])
    print(f"passed {len(results) - len(failed)}/{len(results)}  clearance min {clear.min():.3f} "
          f"p5 {np.percentile(clear, 5):.3f} median {np.median(clear):.3f} m  time median {np.median(times):.0f} max {times.max():.0f} s")
    for kind in dict.fromkeys(r["kind"] for r in results):
        group = [r for r in results if r["kind"] == kind]
        print(f"  {kind:26s} {sum(r['passed'] for r in group)}/{len(group)}")
    print(Counter(reason for r in failed for reason in r["reasons"] if "stopped" not in reason).most_common())
    for r in failed[:25]:
        print(f"  {r['kind']} seed={r['seed']} idx={r['edge_index']} clr={r['min_clearance']} t={r['time']} {r['state']} "
              f"{r['conditions']['faults']} {r['reasons']}")
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
