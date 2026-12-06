import os
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

from launch.conditions import IfCondition

UR_TYPE = "ur5e"   # 改成实验室的型号，必须和终端 1 里 ur_control 的 ur_type 一致


def generate_launch_description():
    ur_description_dir = get_package_share_directory("ur_description")
    ur_demo_dir = get_package_share_directory("ur_demo")

    moveit_config = (
        MoveItConfigsBuilder(robot_name="ur", package_name="ur_moveit_config")
        # URDF：显式从 ur_description 加载
        .robot_description(
            file_path=os.path.join(ur_description_dir, "urdf", "ur.urdf.xacro"),
            mappings={"ur_type": UR_TYPE, "name": UR_TYPE},
        )
        # SRDF：照抄 UR 官方 launch 的写法
        .robot_description_semantic(Path("srdf") / "ur.srdf.xacro", {"name": UR_TYPE})
        # 我们自己的 moveit_py 配置
        .moveit_cpp(file_path=os.path.join(ur_demo_dir, "config", "moveit_py.yaml"))
        .to_moveit_configs()
    )

    script_arg = DeclareLaunchArgument(
        "scripts",
        default_value="patrol",
        description="Which scripts to run: patrol or go_to_pose",
    )

    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="true",
        description="Start RViz?",
    )

    with open(os.path.join(ur_demo_dir, "config", "ompl_planners.yaml")) as f:
        ompl_planners = yaml.safe_load(f)

    moveit_py_node = Node(
        package="ur_demo",
        executable=LaunchConfiguration("scripts"),
        output="screen",
        parameters=[moveit_config.to_dict(), ompl_planners],
    )

# RViz 节点, 启动 RViz
    rviz_config = os.path.join(ur_demo_dir, "config", "ur_demo.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        # 配置文件存在就用它，第一次还没保存过就用 RViz 默认界面
        arguments=["-d", rviz_config] if os.path.exists(rviz_config) else [],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )


    return LaunchDescription([script_arg, rviz_arg, moveit_py_node, rviz_node])