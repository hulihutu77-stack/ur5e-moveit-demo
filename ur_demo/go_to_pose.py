#!/usr/bin/env python3
import time

import rclpy
from rclpy.logging import get_logger
from geometry_msgs.msg import PoseStamped
from moveit.planning import MoveItPy
# 占位
from moveit.core.robot_state import RobotState
from moveit.core.planning_scene import PlanningScene


# ===== 机器人相关的名字，换机器人时只改这里 =====
GROUP = "ur_manipulator"                 # 规划组名（SRDF 的 <group name>）
BASE_FRAME = "base_link"                 # 基座坐标系（chain 的 base_link）
TIP_LINK = "tool0"                       # 末端连杆（chain 的 tip_link）
NAMED_STATE = "home"                     # 换成你在 SRDF 里记下的一个预设姿态
CONTROLLER = "joint_trajectory_controller"  # 模拟硬件下实际运行的控制器


def plan_and_execute(robot, arm, logger, sleep_time=1.0):
    """规划并执行，返回是否成功。"""
    logger.info("Planning trajectory")
    plan_result = arm.plan()
    if not plan_result:
        logger.error("Planning failed")
        return False
    logger.info("Executing plan")
    robot.execute(plan_result.trajectory, controllers=[CONTROLLER])
    time.sleep(sleep_time)
    return True


def go_to_named(robot, arm, logger, name):
    """移动到 SRDF 里的预设姿态。"""
    logger.info(f"Going to named state: {name}")
    arm.set_start_state_to_current_state()
    arm.set_goal_state(configuration_name=name)
    return plan_and_execute(robot, arm, logger)


def go_to_pose(robot, arm, logger, x, y, z, qx=1.0, qy=0.0, qz=0.0, qw=0.0):
    """让末端移动到指定位姿。默认朝向是末端朝下。"""
    logger.info(f"Going to pose: ({x}, {y}, {z})")
    arm.set_start_state_to_current_state()

    pose_goal = PoseStamped()
    pose_goal.header.frame_id = BASE_FRAME
    pose_goal.pose.position.x = x
    pose_goal.pose.position.y = y
    pose_goal.pose.position.z = z
    pose_goal.pose.orientation.x = qx
    pose_goal.pose.orientation.y = qy
    pose_goal.pose.orientation.z = qz
    pose_goal.pose.orientation.w = qw

    arm.set_goal_state(pose_stamped_msg=pose_goal, pose_link=TIP_LINK)
    return plan_and_execute(robot, arm, logger)


def main():
    rclpy.init()
    logger = get_logger("ur_demo")

    ur = MoveItPy(node_name="moveit_py")
    arm = ur.get_planning_component(GROUP)
    logger.info("MoveItPy instance created")
    time.sleep(3.0)  # 等待与控制器的连接建立, 否则 Error: Action client not connected

    # 第一步：先去预设姿态（最不容易出错，用来确认整条链路是通的）
    go_to_named(ur, arm, logger, NAMED_STATE)

    # 第二步：再试末端位姿
    go_to_pose(ur, arm, logger, 0.4, 0.2, 0.4)
    go_to_pose(ur, arm, logger, 0.4, -0.2, 0.4)

    rclpy.shutdown()


if __name__ == "__main__":
    main()