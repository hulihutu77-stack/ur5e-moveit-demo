#!/usr/bin/env python3
"""Compare motion planners: success rate, planning time and path length.
Plans only, nothing is executed."""
import csv
import math
import os
import time
from datetime import datetime
from statistics import mean, median

import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy, PlanRequestParameters
from moveit.core.robot_state import RobotState
from moveit.core.planning_scene import PlanningScene   # noqa: F401  only imported to register the type

from ur_demo.patrol import (
    GROUP, TIP_LINK, load_config, add_obstacles, clear_obstacles, make_pose, go_to_named,
)

# Where the CSV files are saved. Set the environment variable UR_DEMO_RESULTS_DIR to change it.
RESULTS_DIR = os.environ.get("UR_DEMO_RESULTS_DIR", os.path.expanduser("~/ur_demo_results"))


def state_from_positions(robot_model, positions):
    """Build a RobotState from a list of joint positions."""
    state = RobotState(robot_model)
    state.set_joint_group_positions(GROUP, positions)
    state.update()
    return state

# UR joint limits [rad], order: shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3
JOINT_LIMITS = [2 * math.pi, 2 * math.pi, math.pi, 2 * math.pi, 2 * math.pi, 2 * math.pi]

def unwrap_to_seed(positions, seed):
    """The same pose can be reached with angles 2*pi apart. Move each joint to the
    equivalent angle closest to the seed (within the joint limits)."""
    result = []
    for q, s, limit in zip(positions, seed, JOINT_LIMITS):
        while q - s > math.pi and q - 2 * math.pi >= -limit:
            q -= 2 * math.pi
        while q - s < -math.pi and q + 2 * math.pi <= limit:
            q += 2 * math.pi
        result.append(q)
    return result

def solve_joint_goal(psm, robot_model, pose, seed_positions, attempts=20, ik_timeout=0.1):
    """Find a collision-free joint solution for an end-effector pose.
    The first try starts from the seed (the start state), which usually gives the
    solution closest to it. If that fails, try again from random states."""
    with psm.read_only() as scene:
        state = RobotState(robot_model)
        for i in range(attempts):
            if i == 0:
                state.set_joint_group_positions(GROUP, seed_positions)
            else:
                state.set_to_random_positions()
            if not state.set_from_ik(GROUP, pose, TIP_LINK, ik_timeout):
                continue
            unwrapped = unwrap_to_seed(list(state.get_joint_group_positions(GROUP)), seed_positions)
            state.set_joint_group_positions(GROUP, unwrapped)
            state.update()
            if not scene.is_state_colliding(
                robot_state=state, joint_model_group_name=GROUP, verbose=False
            ):
                return state
    return None


def resolve_endpoint(spec, seed_positions, ctx):
    """spec can be a list of joint positions, the home state, or a target name.
    Returns a RobotState, or None if no valid state is found."""
    # 1. Joint positions given directly
    if isinstance(spec, list):
        state = state_from_positions(ctx["robot_model"], [float(x) for x in spec])
        with ctx["psm"].read_only() as scene:
            if scene.is_state_colliding(
                robot_state=state, joint_model_group_name=GROUP, verbose=True
            ):
                ctx["logger"].error(f"Joint state {spec} is in collision")
                return None
        return state

    # 2. Named state home
    if spec == ctx["home"]:
        return state_from_positions(ctx["robot_model"], ctx["home_positions"])

    # 3. Target name: solve IK, starting from the seed
    target = ctx["targets_by_name"][spec]
    pose = make_pose(target["position"], target.get("orientation", ctx["default_orientation"]))
    state = solve_joint_goal(ctx["psm"], ctx["robot_model"], pose, seed_positions)
    if state is None:
        ctx["logger"].error(f"No collision-free IK solution for '{spec}'")
    return state


def make_params(robot, pipeline, planner_id, planning_time):
    """Start from benchmark.plan_request_params in moveit_py.yaml."""
    params = PlanRequestParameters(robot, "benchmark")
    params.planning_pipeline = pipeline
    params.planner_id = planner_id
    params.planning_time = planning_time
    params.planning_attempts = 1
    return params


def joint_distance(a, b):
    return math.sqrt(sum((y - x) ** 2 for x, y in zip(a, b)))


def trajectory_metrics(trajectory):
    """Return (joint-space path length [rad], trajectory duration [s], number of points)."""
    points = trajectory.get_robot_trajectory_msg().joint_trajectory.points
    length = 0.0
    for a, b in zip(points[:-1], points[1:]):
        length += joint_distance(a.positions, b.positions)
    last = points[-1].time_from_start
    return length, last.sec + last.nanosec * 1e-9, len(points)


def main():
    rclpy.init()
    logger = get_logger("ur_demo.benchmark")

    bench = load_config("benchmark.yaml")
    targets_cfg = load_config("targets.yaml")
    scene_cfg = load_config("scene.yaml")
    home = targets_cfg["home_state"]

    ur = MoveItPy(node_name="moveit_py")
    arm = ur.get_planning_component(GROUP)
    psm = ur.get_planning_scene_monitor()
    robot_model = ur.get_robot_model()
    time.sleep(3.0)

    add_obstacles(psm, scene_cfg["frame_id"], scene_cfg.get("obstacles", []), logger)

    # ===== Move to home first and read its joint positions =====
    if not go_to_named(ur, arm, logger, home):
        logger.error("Could not reach the home state, stopping")
        clear_obstacles(psm)
        rclpy.shutdown()
        return
    with psm.read_only() as scene:
        home_positions = list(scene.current_state.get_joint_group_positions(GROUP))

    ctx = {
        "home": home,
        "home_positions": home_positions,
        "robot_model": robot_model,
        "psm": psm,
        "logger": logger,
        "default_orientation": targets_cfg.get("default_orientation", [1.0, 0.0, 0.0, 0.0]),
        # targets from targets.yaml and benchmark.yaml together
        "targets_by_name": {t["name"]: t
                            for t in targets_cfg["targets"] + bench.get("targets", [])},
    }

    # ===== Main loop =====
    rows = []
    reps = bench["repetitions"]
    for task in bench["tasks"]:
        # Start is solved near home, goal near the start; all planners use the same pair
        start = resolve_endpoint(task["start"], home_positions, ctx)
        if start is None:
            logger.error(f"Skipping task '{task['label']}': no start state")
            continue
        start_pos = list(start.get_joint_group_positions(GROUP))
        goal = resolve_endpoint(task["goal"], start_pos, ctx)
        if goal is None:
            logger.error(f"Skipping task '{task['label']}': no goal state")
            continue
        goal_pos = list(goal.get_joint_group_positions(GROUP))
        direct = joint_distance(start_pos, goal_pos)
        fmt = lambda p: "[" + ", ".join(f"{x:.2f}" for x in p) + "]"
        logger.info(f"Task {task['label']}: start {fmt(start_pos)} -> goal {fmt(goal_pos)}")
        logger.info(f"##### Task {task['label']}: direct joint distance {direct:.2f} rad #####")

        for planner in bench["planners"]:
            params = make_params(ur, planner["pipeline"], planner["planner_id"],
                                 bench["planning_time"])
            logger.info(f"===== {task['label']} / {planner['label']} =====")
            for rep in range(reps):
                arm.set_start_state(robot_state=start)
                arm.set_goal_state(robot_state=goal)

                t0 = time.perf_counter()
                try:
                    result = arm.plan(single_plan_parameters=params)
                except Exception as e:
                    logger.error(f"plan() raised: {e}")
                    result = None
                plan_time = time.perf_counter() - t0

                row = {"task": task["label"], "planner": planner["label"], "rep": rep,
                       "success": bool(result), "plan_time": round(plan_time, 4),
                       "direct_dist": round(direct, 4),
                       "path_length": "", "duration": "", "n_points": ""}
                if result:
                    try:
                        length, duration, n = trajectory_metrics(result.trajectory)
                        row.update(path_length=round(length, 4),
                                   duration=round(duration, 3), n_points=n)
                    except Exception as e:
                        logger.warn(f"Could not compute metrics: {e}")
                rows.append(row)
                logger.info(f"  rep {rep + 1}/{reps}: "
                            f"{'OK  ' if row['success'] else 'FAIL'} {plan_time:.3f}s")

    clear_obstacles(psm)

    if not rows:
        logger.error("No results collected")
        rclpy.shutdown()
        return

    # ===== Save CSV =====
    os.makedirs(RESULTS_DIR, exist_ok=True)
    path = os.path.join(RESULTS_DIR, f"benchmark_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    logger.info(f"Results saved to {path}")

    # ===== Summary =====
    logger.info(f"{'task':<15}{'planner':<12}{'success':>9}{'median t':>10}"
                f"{'mean len':>10}{'detour':>8}")
    for task in bench["tasks"]:
        for planner in bench["planners"]:
            sel = [r for r in rows
                   if r["task"] == task["label"] and r["planner"] == planner["label"]]
            if not sel:
                continue
            ok = [r for r in sel if r["success"]]
            lengths = [r["path_length"] for r in ok if r["path_length"] != ""]
            t_med = f"{median(r['plan_time'] for r in ok):.3f}s" if ok else "-"
            l_mean = f"{mean(lengths):.2f}" if lengths else "-"
            detour = f"{mean(lengths) / sel[0]['direct_dist']:.2f}" \
                if lengths and sel[0]["direct_dist"] > 0 else "-"
            logger.info(f"{task['label']:<15}{planner['label']:<12}"
                        f"{len(ok):>4}/{len(sel):<4}{t_med:>10}{l_mean:>10}{detour:>8}")

    rclpy.shutdown()


if __name__ == "__main__":
    main()