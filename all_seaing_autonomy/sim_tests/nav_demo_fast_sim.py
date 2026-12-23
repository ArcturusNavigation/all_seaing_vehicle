#!/usr/bin/env python3
"""
Monte Carlo test of the Autonomous Navigation Demonstration guidance (gate_navigator.py) at the
size of the real boat and course, without ROS or Gazebo (about 1 s per run and CPU core).

What is simulated, with new random values each run (see Conditions):
- Boat: 3-DOF, quadratic drag, x-drive thrust allocation and output smoothing as in
  xdrive_controller.py (vehicle.launch.py parameters), motors updated at 7 Hz as in
  thrust_commander.py, actuation delay, ESC deadband, wrong drag constants, uneven thrusters, current.
- Camera boxes as bearing + range from the box size: limited view and range, missed frames, blackouts, noise,
  wrong or unknown colors, ghosts, wrong assumed buoy size, latency. Half of the runs have no LiDAR at all;
  the others give LiDAR outline points (buoys and pool walls) for obstacle avoidance.
- SLAM: pose noise, drift and jumps.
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

from all_seaing_autonomy.gate_navigator import GateNavigator, GateNavigatorConfig, NavState

DT = 1 / 60
CONTROL_EVERY = 2  # 30 Hz task loop
TIME_LIMIT = 240.0
# vehicle.launch.py, x-drive controller. Order: FR, BL, FL, BR
THRUSTER_XY = np.array([[0.27, -0.27], [-0.27, 0.27], [0.27, 0.27], [-0.27, -0.27]])
THRUSTER_ANGLE = math.radians(67.5)
DRAG = np.array([50.0, 50.0, 200.0])
SMOOTHING = 0.8
THRUST = 40.0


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
    lidar: bool
    wrong_color: float
    ghosts: int  # false camera detections with a color
    blackout_rate: float  # per buoy and second
    pose_noise: float
    drift: float  # [m/sqrt(s)]
    jump_rate: float  # SLAM corrections per second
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
    "pose_freeze": "SLAM pose freezes for 1-3 s now and then",
    "wrong_buoy_size": "assumed buoy height is off by 20-30 %",
    "narrow_view": "only the front camera, 80 deg",
    "no_position": "no SLAM or odometry position for the whole run, only the IMU heading",
    "slow_perception": "detections at 2 Hz and 0.4 s old",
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
        lidar=bool(rng.random() < 0.5), wrong_color=rng.uniform(0, 0.08), ghosts=int(rng.integers(0, 3)),
        blackout_rate=rng.uniform(0, 0.06), pose_noise=rng.uniform(0, 0.02),
        drift=rng.uniform(0, 0.03), jump_rate=rng.uniform(0, 0.05),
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
    """Detections relative to the boat and the SLAM pose. self.err is the SLAM frame relative to the truth."""

    def __init__(self, course, cond, rng):
        self.c, self.rng, self.faults = cond, rng, cond.faults
        self.buoys = course.buoys()
        self.err = np.zeros(3)
        self.blackout = [0.0] * len(self.buoys)
        self.all_blackout = 0.0
        self.bad_buoy = int(rng.integers(len(self.buoys)))
        self.bearing_bias = rng.choice([-1, 1]) * math.radians(3) * rng.uniform(0.3, 1) \
            if "camera_bearing" in self.faults else 0.0
        self.frozen_until, self.frozen_pose = 0.0, None
        end = max(b[1] for b in self.buoys)

        # false detections are to the side of the course: they aren't real obstacles for the scoring
        def aside():
            return float(rng.uniform(-3, end)), float(rng.choice([-1, 1]) * rng.uniform(5, 9))

        self.ghosts = [(str(rng.choice(["red", "green"])), *aside()) for _ in range(cond.ghosts)]
        # pool walls: 11 m to each side of gate 1's axis and 8 m behind gate 2
        x = np.arange(-15, end + 8, 0.4)
        y = np.arange(-11, 11, 0.4)
        self.wall = np.vstack([np.c_[x, 0 * x + 11], np.c_[x, 0 * x - 11], np.c_[0 * y + end + 8, y]])

    def to_map(self, xy):
        c, s = math.cos(self.err[2]), math.sin(self.err[2])
        return np.array([c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]]) + self.err[:2]

    def drift(self, dt, pose):
        """Odometry error accumulates from the boat's current pose; a jump is a SLAM correction."""
        step = self.rng.normal(0, 1, 3) * self.c.drift * math.sqrt(dt) * np.array([1, 1, 0.1])
        if self.rng.random() < self.c.jump_rate * dt:
            step += np.append(self.rng.normal(0, 0.08, 2), self.rng.normal(0, math.radians(0.7)))
        before = self.to_map(pose[:2])
        self.err[2] += step[2]
        self.err[:2] += before - self.to_map(pose[:2]) + step[:2]

    def pose_estimate(self, t, pose):
        if "no_position" in self.faults:
            return None, None, pose[2] + self.err[2] + self.rng.normal(0, 0.01)
        if "pose_freeze" in self.faults and t > self.frozen_until and self.rng.random() < 0.08 / 30:
            self.frozen_until = t + self.rng.uniform(1, 3)
        if t < self.frozen_until:
            return self.frozen_pose
        n = self.rng.normal(0, 1, 3) * self.c.pose_noise
        self.frozen_pose = (*(self.to_map(pose[:2]) + n[:2]), pose[2] + self.err[2] + 0.5 * n[2])
        return self.frozen_pose

    def detect(self, t, pose, dt):
        """One sensor frame -> (detections, LiDAR points or None), relative to the boat."""
        c, rng, faults = self.c, self.rng, self.faults
        if rng.random() < 0.05 * dt:
            self.all_blackout = t + rng.uniform(0.5, 2.5)
        R = np.array([[math.cos(pose[2]), -math.sin(pose[2])], [math.sin(pose[2]), math.cos(pose[2])]])
        points = None
        if c.lidar:
            walls = (self.wall - pose[:2]) @ R
            buoys = (np.array([b[1:] for b in self.buoys]) - pose[:2]) @ R
            dist = np.linalg.norm(buoys, axis=1, keepdims=True)
            points = np.vstack([walls, buoys * (1 - 0.15 / dist)])
            points = points[np.linalg.norm(points, axis=1) < 12] + rng.normal(0, 0.03, 2)
        if t < self.all_blackout or "blind" in faults:
            return [], points

        def look(color, x, y, prob):
            p = R.T @ (np.array([x, y]) - pose[:2])
            dist, bearing = float(np.linalg.norm(p)), math.atan2(p[1], p[0])
            if dist > c.max_range or abs(bearing) > c.fov / 2 or rng.random() > prob * (1 - 0.6 * (dist / c.max_range)**2):
                return
            detections.append((color, bearing + self.bearing_bias + rng.normal(0, c.bearing_noise),
                               dist * c.range_scale * max(0.3, 1 + rng.normal(0, c.range_noise))))

        detections = []
        for i, (color, x, y) in enumerate(self.buoys):
            if rng.random() < c.blackout_rate * dt:
                self.blackout[i] = t + rng.uniform(1.0, 4.0)
            bad = i == self.bad_buoy
            if t < self.blackout[i] or (bad and "buoy_unseen" in faults):
                continue
            if (bad and "buoy_wrong_color" in faults) or rng.random() < c.wrong_color:
                color = "green" if color == "red" else "red"
            if (bad and "buoy_uncolored" in faults) or rng.random() < 0.05 \
                    or (color == "red" and "red_as_other" in faults and rng.random() < 0.8):
                color = None
            look(color, x, y, c.detect_prob)
        for color, x, y in self.ghosts:
            look(color, x, y, 0.15 * c.detect_prob)
        return detections, points


def simulate(course, seed, overrides=None, log=None, faults=()):
    rng = np.random.default_rng([seed, 1])
    cond = random_conditions(rng, faults)
    config = GateNavigatorConfig(**(overrides or {}))
    config.look_around_first = cond.fov < math.radians(120)  # nav_demo.py: only one camera
    nav = GateNavigator(config, log=log)
    boat, sensors = Boat(course.start_pose(), cond, rng), Sensors(course, cond, rng)
    hull_offset = rng.choice([-1, 1]) * math.radians(6) * rng.uniform(0.3, 1) if "sensor_yaw" in faults else 0.0
    history = deque()
    trajectory, cmd, states = [], (0, 0, 0), []
    unknown_latency = rng.uniform(0, 0.1)  # not in the image stamp
    done_at = None
    frame = 30 if "slow_perception" in faults else 6
    for k in range(int(TIME_LIMIT * 1.05 / DT)):
        t = k * DT
        # the command is relative to the sensors' frame; the thrusters are fixed to the hull
        c, s = math.cos(hull_offset), math.sin(hull_offset)
        boat.step(t, (c * cmd[0] - s * cmd[1], s * cmd[0] + c * cmd[1], cmd[2]))
        sensors.drift(DT, boat.pose)
        history.append((t, boat.pose.copy()))
        while len(history) > 1 and history[1][0] <= t - cond.latency:
            history.popleft()
        if k % 6 == 0:
            trajectory.append((t, *boat.pose))
            states.append(nav.state.name)
        if k % CONTROL_EVERY == 0:
            detections = sensors.detect(t, history[0][1], frame * DT) if k % frame == 0 else (None, None)
            cmd = nav.update(t, sensors.pose_estimate(t, boat.pose), *detections,
                             detection_age=max(0.0, cond.latency - unknown_latency))
        if nav.state in (NavState.DONE, NavState.FAILED):
            done_at = done_at or t
            if t > done_at + 2.0:
                break
    blind = "blind" in faults
    result = score(course, trajectory, blind or nav.state == NavState.DONE, TIME_LIMIT, 40.0 if blind else 6.0)
    if nav.reason and not blind:
        result["reasons"].append(nav.reason)
    result.update(seed=seed, state=nav.state.name, course=course.to_dict(), conditions=asdict(cond))
    return result, trajectory, states


def make_run(kind, index, seed, fault_ratio):
    """(course, faults) of a run."""
    rng = np.random.default_rng([seed, 0])
    if kind == "blind":  # both gates straight ahead, start roughly lined up
        return Course(rng.uniform(2.6, 3.05), rng.uniform(2.6, 3.05), rng.uniform(7.6, 12), 0.0, 0.0,
                      rng.uniform(2, 4), 0.0, rng.normal(0, 0.005), "blind"), ["blind"]
    if kind.startswith("fault:"):
        return random_course(rng), kind[6:].split("+")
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
    parser.add_argument("--kind", default="random", help="with --replay: random, edge, blind or fault:<name>")
    parser.add_argument("--edge-index", type=int, default=0, help="with --replay --kind edge")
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
