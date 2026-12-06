#!/usr/bin/env python3
"""Move through a list of targets in a scene with obstacles.
Each target is pre-checked before planning; a summary is printed at the end."""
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
from moveit.core.robot_state import RobotState  # noqa: F401  only imported to register the type
from moveit.core.planning_scene import PlanningScene  # noqa: F401

# ===== Robot-specific names =====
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
    """Load a YAML file from the installed config folder of this package."""
    path = os.path.join(get_package_share_directory(PACKAGE), "config", file_name)
    with open(path) as f:
        return yaml.safe_load(f)


# ---------- Planning scene ----------

def add_obstacles(psm, frame_id, obstacles, logger):
    """Add each obstacle from the YAML file as its own collision object."""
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
    """Check a target before planning. Returns 'ok', 'unreachable' or 'collision'.
    The arm does not move.

    One end-effector pose can have several IK solutions, so try a few different
    start guesses. The target passes as soon as one solution is collision-free.
    """
    with psm.read_only() as scene:
        robot_state = scene.current_state
        original = robot_state.get_joint_group_positions(GROUP)

        status = "unreachable"          # default: no IK solution found
        for i in range(attempts):
            if i > 0:
                robot_state.set_to_random_positions()   # try another random start guess
            if not robot_state.set_from_ik(GROUP, pose, TIP_LINK, ik_timeout):
                continue                                # no solution this time, try again
            robot_state.update()
            colliding = scene.is_state_colliding(
                robot_state=robot_state, joint_model_group_name=GROUP, verbose=False
            )
            if colliding:
                status = "collision"    # solution found but in collision, keep looking
                continue
            status = "ok"               # collision-free solution found
            break

        robot_state.set_joint_group_positions(GROUP, original)
        robot_state.update()
    return status


# ---------- Motion ----------

def plan_and_execute(robot, arm, logger, max_tries=5, sleep_time=0.5):
    """Plan and execute. If planning fails, try again (RRT is random, so a retry
    often works). Returns (success, total planning time over all attempts)."""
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


# ---------- Main ----------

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

    # ===== Set up the scene =====
    add_obstacles(psm, scene_cfg["frame_id"], scene_cfg.get("obstacles", []), logger)

    # ===== Start: go to the named home state =====
    logger.info(f"Resetting to '{home}'")
    if not go_to_named(ur, arm, logger, home):
        logger.error("Could not reach the home state, stopping")
        clear_obstacles(psm)
        rclpy.shutdown()
        return

    # ===== Visit the targets one by one =====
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

    # ===== End: go back home and clear the scene =====
    logger.info(f"Resetting to '{home}'")
    go_to_named(ur, arm, logger, home)
    # time.sleep(15.0)  # keep the obstacles for 15 s to look at them in RViz
    clear_obstacles(psm)

    # ===== Summary =====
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