# UR5e motion planning with MoveIt 2 (simulation)

A small ROS 2 project where a simulated UR5e arm moves through a list of target points while avoiding obstacles. 
It uses ROS 2 Jazzy and the Python interface of MoveIt 2 (moveit_py). I also compared five motion planners on two simple tasks.

![patrol](media/patrol.gif)

## Patrol demo (`patrol.py`)

- Targets and obstacles (a table and a pillar) are set in YAML files.
- **Target pre-check:** Each target is checked before planning. The target will be skipped if the arm can't reach it, or it is inside an obstacle.
- If planning fails, it tries again a few times. If it still fails, it skips that target and moves on.
- At the end it prints a short summary: which targets were reached and how long planning took.

`targets.yaml` has one target that is out of reach and one inside the pillar on purpose, to test the skipping.

## Planner comparison (`benchmark.py`)

Two tasks, with start and goal fixed as joint positions:

- `free_space`: A straight path from start to goal that doesn't hit anything.
- `around_pillar`: the start is right next to the pillar and the goal is on the other side. The straight path goes through the pillar, so the arm has to go around it.

![around_pillar](media/around_pillar.gif)

*The `around_pillar` task: the arm has to get from one side of the pillar to the other. The motion shown is one executed RRTConnect plan.*

Each of the five planners planned each task 20 times (planning only, nothing executed), with a 2 s time limit per plan. Everything runs in simulation with default parameters.

| Planner | free_space success | around_pillar success | around_pillar planning time (median) |
|---|---|---|---|
| RRTConnect | 20/20 | 13/20 | 0.024 s |
| RRTstar | 20/20 | 9/20 | 2.008 s |
| PRM | 20/20 | 15/20 | 0.024 s |
| CHOMP | 20/20 | 0/20 | - |
| Pilz PTP | 20/20 | 0/20 | - |

![benchmark](media/benchmark_final.png)

- **free_space:** With nothing in the way, all five planners succeed. Pilz is the fastest (about 1 ms).
- **around_pillar:** With the pillar in the way, Pilz and CHOMP fail every time. Pilz failed because it only moves in a straight line and doesn't avoid obstacles. CHOMP, with default parameters, also couldn't push the path out of the pillar.
- The three OMPL planners find a way around most of the time. RRTstar always uses the full 2 s and has the lowest success rate.

## Problems I ran into

- **Planning kept timing out, and the log was full of "table hits upper arm".** The joint angles from IK sometimes had an extra full turn (2π). To get there, the planner had to rotate the arm a full circle, right through the table. Fixed by picking the equivalent angle closest to the start.
- **The same task gave different results from run to run.** For the same end-effector position, IK can return a different arm posture each time, and the task gets easier or harder with it. In the end I fixed start and goal as joint positions.

## How to run

Requirements: Ubuntu 24.04, ROS 2 Jazzy, MoveIt 2 built from source (for moveit_py), and the Universal Robots ROS 2 packages (from apt).

```bash
# Get the code into a ROS 2 workspace
mkdir -p ~/ws_ur/src
cd ~/ws_ur/src
git clone https://github.com/<your-username>/ur5e-moveit-demo.git ur_demo

# Install dependencies and build
cd ~/ws_ur
source /opt/ros/jazzy/setup.bash
source ~/ws_moveit/install/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash

# Terminal 1: UR driver with mock hardware (the IP is not used)
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=ur5e robot_ip:=yyy.yyy.yyy.yyy \
  use_mock_hardware:=true initial_joint_controller:=joint_trajectory_controller launch_rviz:=false

# Terminal 2 (same sources as above): run a script, patrol by default
ros2 launch ur_demo ur_moveit_py.launch.py
ros2 launch ur_demo ur_moveit_py.launch.py script:=benchmark rviz:=false
ros2 launch ur_demo ur_moveit_py.launch.py script:=show_states
```

- `patrol`: the patrol demo
- `benchmark`: the planner comparison. Results are saved to `~/ur_demo_results/` (or the folder in `UR_DEMO_RESULTS_DIR`). Plot a result with `python3 scripts/plot_benchmark.py <file>.csv`
- `show_states`: moves the arm to the start and goal of a task, and checks whether the straight path between them hits anything
