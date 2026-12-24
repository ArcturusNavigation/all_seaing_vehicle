"""
Gazebo (VRX) test of the Autonomous Navigation Demonstration: the real nodes, on random courses, scored against
Gazebo's true boat pose.

Every run starts nav_demo_sim.launch.py on its own world: camera -> color segmentation -> nav_demo -> control_mux
-> xdrive_controller -> thrusters. The harness replaces the keyboard (teleop, then autonomous) and corrupts, at
random or for the whole run (FAULTS), the detected boxes and the velocity commands on their way. Courses, scoring
and pass criteria are those of nav_demo_fast_sim.py; everything is VRX_SCALE larger, see nav_demo_course.py.

Usage (workspace and VRX sourced; about 2.5 min per run and parallel instance):
    python3 nav_demo_gz_harness.py --runs 78 --edge 1 --parallel 4 --out results.jsonl
    python3 nav_demo_gz_harness.py --one random:5 [--gui]      # one run, printing what happens
Exit code 0 if all runs passed. Results are appended, and runs already in --out are skipped.
"""
import argparse
import json
import math
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from nav_demo_course import (VRX_HULL, VRX_SCALE, Course, edge_courses, random_course, score,  # noqa: E402
                             world_sdf, world_to_course)

TIME_LIMIT = 240.0  # sim seconds from autonomous to done
# persistent faults of the detector and the controls
FAULTS = {
    "none": "only the random disturbances",
    "buoy_unseen": "one buoy is never detected",
    "buoy_wrong_color": "one buoy always has the other color",
    "red_missing": "most red boxes are lost (glare)",
    "box_size": "boxes are 25 % too small or large (unknown buoy size)",
    "slow_perception": "2 images per second, 0.4 s late",
    "bearing": "boxes are shifted sideways by 3 deg (calibration)",
    "weak_x": "forward commands act at 65 %",
    "weak_y": "sideways commands act at 60 %",
    "pull": "constant sideways and yaw drift command",
    "command_loss": "commands freeze for 0.5-1.5 s now and then",
    "no_gyro": "no yaw rate",
    "long_dropout": "one buoy is missing for 10-40 s at a time, seen for 3-8 s in between",
    "all_dropout": "nothing is detected for 5-15 s at a time, seen for 5-10 s in between",
    "short_range": "buoys are only detected within 3-7 m",
    "color_range": "one color is only detected within 3-7 m",
    "near_limit": "buoys closer than 1.5-4 m are not detected",
    "partly_hidden": "a buoy's box is too small for 2-8 s at a time: it looks 1.3-2.5 times as far",
    "false_flicker": "random boxes of any size, anywhere, in 20 % of the images",
    "false_fixed": "2-4 things near the course look like buoys, of any size, in most images",
    "false_on_boat": "something on the boat or the lens looks like a buoy: always the same box",
    "blind": "no detections at all; both gates are straight ahead",
}


def make_run(kind, seed):
    """(course, fault) of a run."""
    rng = np.random.default_rng([seed, 7])
    if kind == "edge":
        return edge_courses()[seed % len(edge_courses())], "none"
    if kind in ("random", "clean"):
        fault = "none" if kind == "clean" or rng.random() < 0.4 else str(rng.choice([f for f in FAULTS if f not in ("none", "blind")]))
        return random_course(rng), fault
    if kind == "blind":
        return Course(rng.uniform(2.6, 3.05), rng.uniform(2.6, 3.05), rng.uniform(7.6, 12), 0.0, 0.0,
                      rng.uniform(2, 4), 0.0, rng.normal(0, 0.005), "blind"), "blind"
    return random_course(rng), kind  # a fault's name


def run_one(kind, seed, workdir, domain, gui=False, verbose=False, keep=False):
    """Start the simulation, do one demo run and return its result."""
    course, fault = make_run(kind, seed)
    rng = np.random.default_rng([seed, 8])
    name = f"nav_demo_{kind}_{seed}"
    folder = Path(tempfile.mkdtemp(prefix=name + "_", dir=workdir))
    world = folder / f"{name}.sdf"
    world.write_text(world_sdf(course, name, wind=rng.uniform(0, 2.0), wind_direction=rng.uniform(0, 360)))
    params = folder / "params.yaml"
    params.write_text("/**:\n  ros__parameters:\n    wait_for_auto: true\n"
                      + ("    use_gyro: false\n" if fault == "no_gyro" else ""))
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION=f"nav_demo_{domain}", ROS_LOCALHOST_ONLY="1",
               ROS_LOG_DIR=str(folder / "ros"), ARCTURUS_LOG_DIR=str(folder / "logs"),
               ARCTURUS_LOG_BUFFER_DIR=str(folder / "buffer"), TMPDIR=str(folder))
    log = open(folder / "launch.log", "w")
    sim = subprocess.Popen(
        ["ros2", "launch", "all_seaing_bringup", "nav_demo_sim.launch.py", f"world:={world}", f"params:={params}",
         "harness:=true", "launch_rviz:=false", f"no_gui:={'false' if gui else 'true'}"],
        env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    os.environ.update(env)
    try:
        result = drive(course, fault, rng, name, verbose)
    finally:
        # everything the launch started is in its session: stop it, whatever happened
        for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
            end = time.time() + wait
            while time.time() < end and session_processes(sim.pid):
                for pid in session_processes(sim.pid):
                    try:
                        os.kill(pid, sig)
                    except ProcessLookupError:
                        pass
                time.sleep(1.0)
                sim.poll()
        log.close()
    result.update(kind=kind, seed=seed, fault=fault, course=course.to_dict())
    if result["passed"] and not keep:
        shutil.rmtree(folder, ignore_errors=True)
    else:
        result["folder"] = str(folder)
    return result


def session_processes(sid):
    out = subprocess.run(["ps", "-o", "pid=,stat=", "-s", str(sid)], capture_output=True, text=True).stdout
    return [int(line.split()[0]) for line in out.splitlines() if "Z" not in line.split()[1]]


def drive(course, fault, rng, world_name, verbose):
    """The ROS side of a run: be the keyboard, corrupt boxes and commands, record the truth, send the goal."""
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import Twist
    from rclpy.action import ActionClient
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import Float64

    from all_seaing_interfaces.action import Task
    from all_seaing_interfaces.msg import Heartbeat, LabeledBoundingBox2D, LabeledBoundingBox2DArray
    from tf2_msgs.msg import TFMessage

    RED, GREEN = 1, 2  # color_label_mappings.yaml
    FOCAL, CX = 640 / math.tan(1.3962634 / 2), 640
    truth_topic = f"/world/{world_name}/dynamic_pose/info"
    bridge = subprocess.Popen(["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                               f"{truth_topic}@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    rclpy.init()
    node = Node("nav_demo_harness", parameter_overrides=[Parameter("use_sim_time", value=True)])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    state = {"pose": None, "auto": False, "boxes": 0, "last_twist": Twist(), "frozen": 0.0, "blackout": 0.0,
             "next_box": 0.0, "hidden": [0.0] * 4, "commands": 0, "thrusts": 0}
    trajectory, box_queue = [], []
    buoys = course.buoys()
    bad = int(rng.integers(4))
    side = float(rng.choice([-1, 1]))
    detect_prob, wrong_color = rng.uniform(0.5, 0.95), rng.uniform(0, 0.08)
    ghosts = [(int(rng.choice([RED, GREEN])), rng.uniform(-3, course.spacing), rng.choice([-1, 1]) * rng.uniform(5, 9))
              for _ in range(int(rng.integers(0, 3)))]
    box_pub = node.create_publisher(LabeledBoundingBox2DArray, "bounding_boxes_faulty", 10)
    cmd_pub = node.create_publisher(Twist, "cmd_vel", 10)
    heartbeat_pub = node.create_publisher(Heartbeat, "heartbeat", 10)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def truth_callback(msg):
        # the bridge drops the names. The boat is the only model that isn't static, and models come before their
        # links; until it has spawned the list is empty.
        if msg.transforms:
            pos, q = msg.transforms[0].transform.translation, msg.transforms[0].transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            state["pose"] = world_to_course(course, pos.x, pos.y, yaw)

    limit, bad_label = rng.uniform(3, 7), rng.choice([RED, GREEN])  # short_range, color_range
    near_limit = rng.uniform(1.5, 4)
    periods = {"long_dropout": ((10, 40), (3, 8)), "all_dropout": ((5, 15), (5, 10)), "partly_hidden": ((2, 8), (2, 8))}
    gone = {"from": 0.0, "until": 0.0, "buoy": 0, "size": 1.0}
    on_boat = (int(rng.choice([RED, GREEN])), rng.uniform(100, 1180), rng.uniform(10, 80))  # label, column, half size
    false_fixed = []  # label, x, y, size factor
    for _ in range(int(rng.integers(2, 5)) if fault == "false_fixed" else 0):
        _, x, y = buoys[int(rng.integers(4))]
        angle, d = rng.uniform(-math.pi, math.pi), rng.uniform(2, 6)
        false_fixed.append((int(rng.choice([RED, GREEN])), x + d * math.cos(angle), y + d * math.sin(angle),
                            math.exp(rng.uniform(-1.1, 1.1))))

    def false_box(label, u, r):
        return LabeledBoundingBox2D(label=int(label), min_x=int(u - r), max_x=int(u + r), min_y=int(360 - r),
                                    max_y=int(360 + r))

    def column(x, y):
        """(image column, distance) of a point of the course, None if not in view."""
        px, py, yaw = state["pose"]
        dx, dy = x - px, y - py
        fwd = math.cos(yaw) * dx + math.sin(yaw) * dy - 0.75 / VRX_SCALE
        left = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if fwd < 0.3 or abs(left) > 0.84 * fwd:
            return None
        return CX - FOCAL * left / fwd, math.hypot(fwd, left)

    def boxes_callback(msg):
        t = now()
        state["boxes"] += sum(b.label in (RED, GREEN) for b in msg.boxes)
        if state["pose"] is None or fault == "blind":
            msg.boxes = []
        dt = 1 / 15
        if fault == "slow_perception":
            if t < state["next_box"]:
                return
            state["next_box"], dt = t + 0.5, 0.5
        if rng.random() < 0.05 * dt:
            state["blackout"] = t + rng.uniform(0.5, 2.0)
        out = LabeledBoundingBox2DArray(header=msg.header)
        places = [column(x, y) for _, x, y in buoys] if state["pose"] is not None else [None] * 4
        for i in range(4):
            if rng.random() < 0.04 * dt:
                state["hidden"][i] = t + rng.uniform(1.0, 3.0)
        if fault in periods and t >= gone["until"]:
            away, back = periods[fault]
            gone["from"] = t + rng.uniform(*back)
            gone.update(until=gone["from"] + rng.uniform(*away), buoy=int(rng.integers(4)), size=1 / rng.uniform(1.3, 2.5))
        is_gone = fault in periods and t >= gone["from"]
        if is_gone and fault == "all_dropout":
            msg.boxes = []
        size = 1 + 0.25 * side if fault == "box_size" else 1.0
        shift = side * FOCAL * math.radians(3) if fault == "bearing" else 0.0
        for box in msg.boxes:
            if t < state["blackout"] or box.label not in (RED, GREEN) or rng.random() > detect_prob:
                continue
            u = (box.min_x + box.max_x) / 2
            near = [(abs(p[0] - u), i) for i, p in enumerate(places) if p is not None]
            i = min(near)[1] if near and min(near)[0] < 60 else None
            if i is not None and (t < state["hidden"][i] or (i == bad and fault == "buoy_unseen")):
                continue
            dist = places[i][1] if i is not None else 5.0
            if (is_gone and fault == "long_dropout" and i == bad) or (fault == "near_limit" and dist < near_limit) or \
                    (dist > limit and (fault == "short_range" or (fault == "color_range" and box.label == bad_label))):
                continue
            hidden = gone["size"] if is_gone and fault == "partly_hidden" and i == gone["buoy"] else 1.0
            if fault == "red_missing" and box.label == RED and rng.random() < 0.7:
                continue
            if (i == bad and fault == "buoy_wrong_color") or rng.random() < wrong_color:
                box.label = GREEN if box.label == RED else RED
            v = (box.min_y + box.max_y) / 2
            w, h = ((b - a) * size * hidden * (1 + rng.normal(0, 0.06)) for a, b in ((box.min_x, box.max_x), (box.min_y, box.max_y)))
            u += shift + rng.normal(0, 0.03 * w + 2)
            box.min_x, box.max_x = int(u - w / 2), int(u + w / 2)
            box.min_y, box.max_y = int(v - h / 2), int(v + h / 2)
            out.boxes.append(box)
        if state["pose"] is not None and fault != "blind" and t > state["blackout"]:
            for label, x, y in ghosts:
                place = column(x, y)
                if place is not None and place[1] < 12 and rng.random() < 0.12:
                    out.boxes.append(false_box(label, place[0], FOCAL * 0.15 / place[1]))
            for label, x, y, scale in false_fixed:
                place = column(x, y)
                if place is not None and rng.random() < 0.6:
                    out.boxes.append(false_box(label, place[0], FOCAL * 0.15 / place[1] / scale))
            if fault == "false_flicker" and rng.random() < 0.2:
                out.boxes.append(false_box(rng.choice([RED, GREEN]), rng.uniform(0, 1280), math.exp(rng.uniform(1.6, 5))))
            if fault == "false_on_boat" and rng.random() < 0.9:
                out.boxes.append(false_box(*on_boat))
        box_queue.append((t + (0.4 if fault == "slow_perception" else 0.05), out))

    def thrust_callback(msg):
        state["thrusts"] += abs(msg.data) > 50.0

    def command_callback(msg):
        t = now()
        state["commands"] += abs(msg.linear.x) + abs(msg.linear.y) > 0.1
        if fault == "command_loss" and t > state["frozen"] + 2.0 and rng.random() < 0.08 / 30:
            state["frozen"] = t + rng.uniform(0.5, 1.5)
        if t > state["frozen"]:
            moving = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.angular.z) > 0
            msg.linear.x *= 0.65 if fault == "weak_x" else 1.0
            msg.linear.y *= 0.6 if fault == "weak_y" else 1.0
            if fault == "pull" and moving:
                msg.linear.y += 0.25 * side
                msg.angular.z += 0.05 * side
            state["last_twist"] = msg
        cmd_pub.publish(state["last_twist"])

    def tick():
        t = now()
        while box_queue and box_queue[0][0] <= t:
            box_pub.publish(box_queue.pop(0)[1])
        if state["auto"] and state["pose"] is not None:
            trajectory.append((t, *state["pose"]))

    node.create_subscription(TFMessage, truth_topic, truth_callback, 10)
    node.create_subscription(LabeledBoundingBox2DArray, "bounding_boxes", boxes_callback, 10)
    node.create_subscription(Twist, "cmd_vel_ideal", command_callback, 10)
    node.create_subscription(Float64, "wamv/thrusters/front_right/thrust", thrust_callback, 10)
    node.create_timer(0.03, tick)
    node.create_timer(0.5, lambda: heartbeat_pub.publish(Heartbeat(in_teleop=not state["auto"], e_stopped=False)))
    client = ActionClient(node, Task, "nav_demo")

    def spin_until(condition, wall_timeout):
        end = time.time() + wall_timeout
        while not condition() and time.time() < end:
            executor.spin_once(timeout_sec=0.1)
        return condition()

    def say(*text):
        if verbose:
            print(*text, flush=True)

    result = {"passed": False, "reasons": ["the simulation did not start"], "min_clearance": None, "gate_offsets": [], "time": 0}
    try:
        t0 = time.time()
        if not (spin_until(lambda: state["pose"] is not None and client.server_is_ready(), 90)):
            result["reasons"].append(f"pose {state['pose'] is not None}, server {client.server_is_ready()}")
            return result
        start = now()
        spin_until(lambda: now() > start + 4.0, 30)  # let the boat settle
        say(f"ready after {time.time() - t0:.0f} s, pose {np.round(state['pose'], 2)}, boxes {state['boxes']}")
        goal = client.send_goal_async(Task.Goal())
        spin_until(goal.done, 10)
        if not goal.done() or not goal.result().accepted:
            result["reasons"] = ["goal not accepted"]
            return result
        done = goal.result().get_result_async()
        before = state["pose"]
        start = now()
        spin_until(lambda: now() > start + 2.0, 20)
        moved = math.dist(before[:2], state["pose"][:2])
        state["auto"] = True
        start, wall, last = now(), time.time(), 0.0
        while not done.done() and now() < start + TIME_LIMIT * 1.05 and time.time() < wall + 900:
            executor.spin_once(timeout_sec=0.1)
            if verbose and now() > last + 5:
                last = now()
                say(f"{last - start:6.1f} s  {np.round(state['pose'], 2)}")
        rtf = (now() - start) / max(time.time() - wall, 1e-3)
        end = now()
        spin_until(lambda: now() > end + 3.0, 30)
        finished = done.done() and done.result().status == GoalStatus.STATUS_SUCCEEDED and done.result().result.success
        result = score(course, trajectory, finished or fault == "blind", TIME_LIMIT, 40.0 if fault == "blind" else 6.0, VRX_HULL)
        if moved > 0.5:
            result["passed"] = False
            result["reasons"].append("moved while in teleop")
        if state["commands"] > 100 and max(math.dist(trajectory[0][1:3], p[1:3]) for p in trajectory) < 1.2:
            # not the task's fault: a link between the nodes or to Gazebo is missing. Not a valid test.
            result["passed"], result["invalid"] = False, True
            result["reasons"] = [f"simulator: {state['commands']} commands, {state['thrusts']} thrusts, boat did not move"]
        result["real_time_factor"] = round(rtf, 2)
        result["trajectory"] = [[round(float(v), 2) for v in p] for p in trajectory[::15]]
        return result
    finally:
        os.killpg(bridge.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--runs", type=int, default=20, help="random courses, 60 %% with a persistent fault")
    parser.add_argument("--edge", type=int, default=0, help="repetitions of all edge courses")
    parser.add_argument("--blind", type=int, default=0, help="runs without any detections")
    parser.add_argument("--per-fault", type=int, default=0, help="also this many runs of every fault")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--parallel", type=int, default=3)
    parser.add_argument("--out", default="nav_demo_gz_results.jsonl")
    parser.add_argument("--workdir", default=tempfile.gettempdir(), help="logs; kept only for failed runs")
    parser.add_argument("--domain", type=int, default=80, help="first ROS_DOMAIN_ID")
    parser.add_argument("--one", help="<kind>:<seed>: only this run, in this process")
    parser.add_argument("--gui", action="store_true", help="with --one: show Gazebo")
    parser.add_argument("--keep", action="store_true", help="with --one: keep the logs of a passed run too")
    parser.add_argument("--result", help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.one:
        kind, seed = args.one.rsplit(":", 1)
        result = run_one(kind, int(seed), args.workdir, args.domain, args.gui, verbose=args.result is None, keep=args.keep)
        if args.result:
            Path(args.result).write_text(json.dumps(result))
        else:
            print(json.dumps({k: v for k, v in result.items() if k != "trajectory"}, indent=1))
        sys.stdout.flush()
        os._exit(0 if result["passed"] else 1)  # rclpy's threads can hang a normal exit

    n_edge = len(edge_courses())
    jobs = [("random", args.seed + i) for i in range(args.runs)]
    jobs += [("edge", args.seed * n_edge + i) for i in range(args.edge * n_edge)]
    jobs += [("blind", args.seed + i) for i in range(args.blind)]
    jobs += [(f, args.seed + i) for f in FAULTS if f not in ("none", "blind") for i in range(args.per_fault)]
    out = Path(args.out)
    results = [json.loads(line) for line in out.read_text().splitlines()] if out.exists() else []
    finished = {(r["kind"], r["seed"]) for r in results}
    jobs = [j for j in jobs if j not in finished]
    domains, lock, start_lock = list(range(args.domain, args.domain + args.parallel)), threading.Lock(), threading.Lock()

    def work(job):
        with lock:
            domain = domains.pop()
        with start_lock:  # VRX writes the boat's model to one shared file when it starts
            time.sleep(8)
        path = Path(args.workdir) / f"nav_demo_result_{domain}.json"
        path.unlink(missing_ok=True)
        subprocess.run([sys.executable, __file__, "--one", f"{job[0]}:{job[1]}", "--workdir", args.workdir, "--domain", str(domain),
                        "--result", str(path)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        result = json.loads(path.read_text()) if path.exists() else \
            {"passed": False, "reasons": ["the harness crashed"], "kind": job[0], "seed": job[1], "fault": "?"}
        with lock:
            domains.append(domain)
            results.append(result)
            with open(out, "a") as f:
                f.write(json.dumps(result) + "\n")
            print(f"{sum(r['passed'] for r in results)}/{len(results)}  {job[0]}:{job[1]} {result.get('fault')} "
                  f"{'ok' if result['passed'] else result['reasons']} clearance {result.get('min_clearance')} "
                  f"t {result.get('time')} rtf {result.get('real_time_factor')} {result.get('folder', '')}", flush=True)

    with ThreadPoolExecutor(args.parallel) as pool:
        list(pool.map(work, jobs))
    passed = sum(r["passed"] for r in results)
    print(f"passed {passed}/{len(results)}")
    sys.exit(0 if passed == len(results) else 1)


if __name__ == "__main__":
    main()
