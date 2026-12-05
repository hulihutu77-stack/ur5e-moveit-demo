#!/usr/bin/env python3
"""里程碑 4：在有障碍物的场景中巡航。规划前预检查目标，最后输出汇总。"""
import os
import time

import yaml
import rclpy
from rclpy.logging import get_logger
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from moveit.planning import MoveItPy
from moveit.core.robot_state import RobotState  # noqa: F401  只为注册类型
from moveit.core.planning_scene import PlanningScene  # noqa: F401

# ===== 机器人相关的名字 =====
GROUP = "ur_manipulator"
TIP_LINK = "tool0"
CONTROLLER = "joint_trajectory_controller"
PACKAGE = "ur_demo"

SHAPE_TYPES = {
    "box": SolidPrimitive.BOX,
    "sphere": SolidPrimitive.SPHERE,
    "cylinder": SolidPrimitive.CYLINDER,
}


def load_config(file_name):
    """从本包安装后的 config 目录读取 YAML，返回字典。"""
    path = os.path.join(get_package_share_directory(PACKAGE), "config", file_name)
    with open(path) as f:
        return yaml.safe_load(f)


# ---------- 规划场景 ----------

def add_obstacles(psm, frame_id, obstacles, logger):
    """把 YAML 里的每个障碍物作为一个独立的碰撞物体加入场景。"""
    with psm.read_write() as scene:
        for ob in obstacles:
            collision_object = CollisionObject()
            collision_object.header.frame_id = frame_id
            collision_object.id = ob["name"]

            shape = SolidPrimitive()
            shape.type = SHAPE_TYPES[ob.get("type", "box")]
            shape.dimensions = [float(d) for d in ob["dimensions"]]

            pose = Pose()
            pose.position.x = float(ob["position"][0])
            pose.position.y = float(ob["position"][1])
            pose.position.z = float(ob["position"][2])
            pose.orientation.w = 1.0

            collision_object.primitives.append(shape)
            collision_object.primitive_poses.append(pose)
            collision_object.operation = CollisionObject.ADD
            scene.apply_collision_object(collision_object)
            logger.info(f"Added obstacle '{ob['name']}'")
        scene.current_state.update()


def clear_obstacles(psm):
    with psm.read_write() as scene:
        scene.remove_all_collision_objects()
        scene.current_state.update()


def precheck(psm, pose, logger, attempts=10, ik_timeout=0.1):
    """规划前检查目标：返回 'ok'、'unreachable' 或 'collision'。机械臂不会动。

    同一个末端位姿可能有多组 IK 解，所以换不同的起始猜测多试几次，
    只要找到一组不碰撞的解就算通过。
    """
    with psm.read_only() as scene:
        robot_state = scene.current_state
        original = robot_state.get_joint_group_positions(GROUP)

        status = "unreachable"          # 默认：一组解都没找到
        for i in range(attempts):
            if i > 0:
                robot_state.set_to_random_positions()   # 换一个随机的起始猜测
            if not robot_state.set_from_ik(GROUP, pose, TIP_LINK, ik_timeout):
                continue                                # 这次没解出来，再试
            robot_state.update()
            colliding = scene.is_state_colliding(
                robot_state=robot_state, joint_model_group_name=GROUP, verbose=False
            )
            if colliding:
                status = "collision"    # 找到了解，但这组会碰撞，继续找别的解
                continue
            status = "ok"               # 找到一组不碰撞的解
            break

        robot_state.set_joint_group_positions(GROUP, original)
        robot_state.update()
    return status


# ---------- 运动 ----------

def plan_and_execute(robot, arm, logger, max_tries=5, sleep_time=0.5):
    """规划并执行，失败时重新规划（RRT 是随机的，重试常常能成功）。
    返回 (是否成功, 所有尝试的总规划耗时)。"""
    total_time = 0.0
    for attempt in range(1, max_tries + 1):
        start = time.perf_counter()
        plan_result = arm.plan()
        total_time += time.perf_counter() - start

        if plan_result:
            logger.info(f"Planning succeeded on attempt {attempt} "
                        f"({total_time:.2f}s total), executing")
            robot.execute(plan_result.trajectory, controllers=[CONTROLLER])
            time.sleep(sleep_time)
            return True, total_time

        logger.warn(f"Planning attempt {attempt}/{max_tries} failed")

    logger.error(f"Planning failed after {max_tries} attempts ({total_time:.2f}s)")
    return False, total_time


def go_to_named(robot, arm, logger, name):
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name=name)
    ok, _ = plan_and_execute(robot, arm, logger)
    return ok


def make_pose(position, orientation):
    pose = Pose()
    pose.position.x = float(position[0])
    pose.position.y = float(position[1])
    pose.position.z = float(position[2])
    pose.orientation.x = float(orientation[0])
    pose.orientation.y = float(orientation[1])
    pose.orientation.z = float(orientation[2])
    pose.orientation.w = float(orientation[3])
    return pose


def go_to_pose(robot, arm, logger, frame_id, pose):
    stamped = PoseStamped()
    stamped.header.frame_id = frame_id
    stamped.pose = pose
    arm.set_start_state_to_current_state()
    arm.set_goal_state(pose_stamped_msg=stamped, pose_link=TIP_LINK)
    return plan_and_execute(robot, arm, logger)


# ---------- 主流程 ----------

def main():
    rclpy.init()
    logger = get_logger("ur_demo.patrol")

    targets_cfg = load_config("targets.yaml")
    scene_cfg = load_config("scene.yaml")
    frame_id = targets_cfg["frame_id"]
    home = targets_cfg["home_state"]
    default_orientation = targets_cfg.get("default_orientation", [1.0, 0.0, 0.0, 0.0])

    ur = MoveItPy(node_name="moveit_py")
    arm = ur.get_planning_component(GROUP)
    psm = ur.get_planning_scene_monitor()
    logger.info("MoveItPy instance created")
    time.sleep(3.0)

    # ===== 布置场景 =====
    add_obstacles(psm, scene_cfg["frame_id"], scene_cfg.get("obstacles", []), logger)

    # ===== 开始：回到预设姿态 =====
    logger.info(f"Resetting to '{home}'")
    if not go_to_named(ur, arm, logger, home):
        logger.error("Could not reach the home state, stopping")
        clear_obstacles(psm)
        rclpy.shutdown()
        return

    # ===== 依次巡航 =====
    results = []
    for target in targets_cfg["targets"]:
        name = target.get("name", "unnamed")
        orientation = target.get("orientation", default_orientation)
        logger.info(f"----- Target: {name} -----")
        try:
            pose = make_pose(target["position"], orientation)

            check_start = time.perf_counter()
            status = precheck(psm, pose, logger)
            check_time = time.perf_counter() - check_start

            if status != "ok":
                logger.warn(f"Skipping '{name}': {status} (checked in {check_time:.3f}s)")
                results.append((name, f"SKIP-{status}", check_time))
                continue

            ok, plan_time = go_to_pose(ur, arm, logger, frame_id, pose)
            results.append((name, "OK" if ok else "FAIL", plan_time))
        except Exception as e:
            logger.error(f"Target '{name}' raised an error: {e}")
            results.append((name, "ERROR", 0.0))

    # ===== 结束：回到预设姿态，清理场景 =====
    logger.info(f"Resetting to '{home}'")
    go_to_named(ur, arm, logger, home)
    # time.sleep(15.0)  # 留 15 秒观察 RViz, 别那么快清除障碍物
    clear_obstacles(psm)

    # ===== 汇总 =====
    n_ok = 0
    for _, status, _ in results:
        if status == "OK":
            n_ok += 1
    logger.info(f"===== Summary: {n_ok}/{len(results)} targets reached =====")
    for name, status, t in results:
        logger.info(f"  [{status:<17}] {name:<14} {t:.3f}s")

    rclpy.shutdown()


if __name__ == "__main__":
    main()