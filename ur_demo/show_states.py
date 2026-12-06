#!/usr/bin/env python3
"""把机械臂依次移动到 benchmark.yaml 里某个任务的起点和终点，停下来方便在 RViz 里查看。
同时检查：起点到终点的关节空间直线路径上，有多少个姿态会碰撞。"""
import time

import rclpy
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState  # noqa: F401  只为注册类型
from moveit.core.planning_scene import PlanningScene  # noqa: F401

from ur_demo.patrol import (
    GROUP, load_config, add_obstacles, clear_obstacles, plan_and_execute, go_to_named,
)
from ur_demo.benchmark import state_from_positions

TASK = "free_space"   # 要查看哪个任务
PAUSE = 15.0             # 在起点和终点各停多少秒
N_CHECK = 50             # 直线路径上检查多少段


def straight_line_check(psm, robot_model, start, goal, n=N_CHECK):
    """沿关节空间直线均匀取 n+1 个姿态，返回会碰撞的那些点的编号。"""
    colliding = []
    with psm.read_only() as scene:
        for i in range(n + 1):
            t = i / n
            q = [s + t * (g - s) for s, g in zip(start, goal)]
            state = state_from_positions(robot_model, q)
            if scene.is_state_colliding(
                robot_state=state, joint_model_group_name=GROUP, verbose=False
            ):
                colliding.append(i)
    return colliding


def go_to_joints(robot, arm, logger, robot_model, positions):
    """用默认规划器（OMPL）规划并执行，走到给定的关节角度。"""
    arm.set_start_state_to_current_state()
    arm.set_goal_state(robot_state=state_from_positions(robot_model, positions))
    ok, _ = plan_and_execute(robot, arm, logger)
    return ok


def main():
    rclpy.init()
    logger = get_logger("ur_demo.show_states")

    bench = load_config("benchmark.yaml")
    targets_cfg = load_config("targets.yaml")
    scene_cfg = load_config("scene.yaml")
    home = targets_cfg["home_state"]
    task = next(t for t in bench["tasks"] if t["label"] == TASK)

    ur = MoveItPy(node_name="moveit_py")
    arm = ur.get_planning_component(GROUP)
    psm = ur.get_planning_scene_monitor()
    robot_model = ur.get_robot_model()
    time.sleep(3.0)

    add_obstacles(psm, scene_cfg["frame_id"], scene_cfg.get("obstacles", []), logger)
    go_to_named(ur, arm, logger, home)
    with psm.read_only() as scene:
        home_positions = list(scene.current_state.get_joint_group_positions(GROUP))

    # 起点、终点：可以是关节角度列表，也可以是 home
    start = home_positions if task["start"] == home else [float(x) for x in task["start"]]
    goal = home_positions if task["goal"] == home else [float(x) for x in task["goal"]]

    # ① 直线检查
    hits = straight_line_check(psm, robot_model, start, goal)
    if hits:
        logger.info(f"[{TASK}] straight joint-space line: {len(hits)}/{N_CHECK + 1} "
                    f"states in collision (points {hits[0]} to {hits[-1]})")
    else:
        logger.info(f"[{TASK}] straight joint-space line: no collision")

    # ② 走到起点，停下
    if go_to_joints(ur, arm, logger, robot_model, start):
        logger.info(f"[{TASK}] at START, pausing {PAUSE:.0f}s")
        time.sleep(PAUSE)
        # ③ 走到终点（OMPL 规划，可以看它怎么绕），停下
        if go_to_joints(ur, arm, logger, robot_model, goal):
            logger.info(f"[{TASK}] at GOAL, pausing {PAUSE:.0f}s")
            time.sleep(PAUSE)

    go_to_named(ur, arm, logger, home)
    clear_obstacles(psm)
    rclpy.shutdown()


if __name__ == "__main__":
    main()