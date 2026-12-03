#!/usr/bin/env python3
"""从 YAML 读取目标点，依次巡航；失败时跳过，最后输出汇总。"""
import os
import time

import yaml
import rclpy
from rclpy.logging import get_logger
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState  # noqa: F401  只为注册类型，plan() 需要
from moveit.core.planning_scene import PlanningScene  # noqa: F401

# ===== 机器人相关的名字 =====
GROUP = "ur_manipulator"
TIP_LINK = "tool0"
CONTROLLER = "joint_trajectory_controller"
PACKAGE = "ur_demo"


def load_config(file_name="targets.yaml"):
    """从本包安装后的 config 目录读取 YAML，返回字典。"""
    path = os.path.join(get_package_share_directory(PACKAGE), "config", file_name)
    with open(path) as f:
        return yaml.safe_load(f)


def plan_and_execute(robot, arm, logger, sleep_time=0.5):
    """规划并执行。返回 (是否成功, 规划耗时秒数)。"""
    start = time.perf_counter()
    plan_result = arm.plan()
    plan_time = time.perf_counter() - start

    if not plan_result:
        logger.error(f"Planning failed after {plan_time:.2f}s")
        return False, plan_time

    logger.info(f"Planning succeeded in {plan_time:.2f}s, executing")
    robot.execute(plan_result.trajectory, controllers=[CONTROLLER])
    time.sleep(sleep_time)
    return True, plan_time


def go_to_named(robot, arm, logger, name):
    """移动到 SRDF 里的预设姿态。"""
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name=name)
    ok, _ = plan_and_execute(robot, arm, logger)
    return ok


def make_pose(frame_id, position, orientation):
    """用列表形式的位置和四元数，构造一个 PoseStamped。"""
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.pose.position.x = position[0]
    pose.pose.position.y = position[1]
    pose.pose.position.z = position[2]
    pose.pose.orientation.x = orientation[0]
    pose.pose.orientation.y = orientation[1]
    pose.pose.orientation.z = orientation[2]
    pose.pose.orientation.w = orientation[3]
    return pose


def go_to_target(robot, arm, logger, frame_id, target):
    """移动到一个目标点。返回 (是否成功, 规划耗时)。"""
    pose = make_pose(frame_id, target["position"], target["orientation"])
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=pose, pose_link=TIP_LINK)
    return plan_and_execute(robot, arm, logger)


def main():
    rclpy.init()
    logger = get_logger("ur_demo.patrol")

    cfg = load_config()
    frame_id = cfg["frame_id"]
    home = cfg["home_state"]
    default_orientation = cfg.get("default_orientation", [1.0, 0.0, 0.0, 0.0])

    ur = MoveItPy(node_name="moveit_py")
    arm = ur.get_planning_component(GROUP)
    logger.info("MoveItPy instance created")
    time.sleep(3.0)  # 等待与控制器的连接建立

    # ===== 开始：回到预设姿态 =====
    logger.info(f"Resetting to '{home}'")
    if not go_to_named(ur, arm, logger, home):
        logger.error("Could not reach the home state, stopping")
        rclpy.shutdown()
        return

    # ===== 依次巡航 =====
    results = []
    for target in cfg["targets"]:
        name = target.get("name", "unnamed")
        target.setdefault("orientation", default_orientation)
        logger.info(f"----- Target: {name} -----")
        try:
            ok, plan_time = go_to_target(ur, arm, logger, frame_id, target)
        except Exception as e:  # 一个点出错（比如 YAML 写错）不影响后面的点
            logger.error(f"Target '{name}' raised an error: {e}")
            ok, plan_time = False, 0.0
        results.append((name, ok, plan_time))

    # ===== 结束：回到预设姿态 =====
    logger.info(f"Resetting to '{home}'")
    go_to_named(ur, arm, logger, home)

    # ===== 汇总 =====
    n_ok = 0
    for name, ok, plan_time in results:
        if ok:
            n_ok += 1
    logger.info(f"===== Summary: {n_ok}/{len(results)} targets reached =====")
    for name, ok, plan_time in results:
        status = "OK  " if ok else "FAIL"
        logger.info(f"  [{status}] {name:<12} planning {plan_time:.2f}s")

    rclpy.shutdown()


if __name__ == "__main__":
    main()