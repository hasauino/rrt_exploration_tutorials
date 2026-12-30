# rrt_exploration_tutorials

Simulation for the [rrt_exploration](https://github.com/hasauino/rrt_exploration) package: one or more TurtleBot3s with a 2D lidar in Gazebo, with SLAM ([slam_toolbox](https://github.com/SteveMacenski/slam_toolbox)) and navigation ([Nav2](https://nav2.org)) already running.

| Branch | ROS version |
|---|---|
| `main`, `lyrical` | ROS 2 Lyrical, Gazebo Jetty |
| `kinetic` | ROS 1 Kinetic and Indigo, Gazebo Classic, Kobuki robot |

## Install

You need a ROS 2 Lyrical workspace. Clone this branch into `src`:

```sh
git clone -b lyrical https://github.com/hasauino/rrt_exploration_tutorials.git src/rrt_exploration_tutorials
```

Install the dependencies and build. With `rosdep`:

```sh
rosdep install --from-paths src --ignore-src -y
colcon build --packages-select rrt_exploration_tutorials
source install/setup.bash
```

With [pixi](https://pixi.sh) and [RoboStack](https://robostack.github.io), add the dependencies to your workspace instead of using `rosdep`:

```sh
pixi add ros-lyrical-ros-gz ros-lyrical-navigation2 ros-lyrical-nav2-bringup ros-lyrical-slam-toolbox \
  ros-lyrical-nav2-minimal-tb3-sim ros-lyrical-turtlebot3-gazebo ros-lyrical-xacro
```

This version has only been tested on macOS (Apple Silicon) with RoboStack.

## Run

### One robot

```sh
ros2 launch rrt_exploration_tutorials simulation.launch.py
```

Gazebo and RViz open, and the map appears once Nav2 is active. Click **Nav2 Goal** in RViz, then click and drag on the map to send the robot somewhere. Goals in unexplored space work too.

To let the robot explore by itself, install [rrt_exploration](https://github.com/hasauino/rrt_exploration) and run this in another terminal:

```sh
ros2 launch rrt_exploration single_robot.launch.py use_sim_time:=true
```

| Argument | Default | Description |
|---|---|---|
| `world` | `house` | One of the worlds below, or a path to an SDF file |
| `namespace` | none | Namespace for the robot, for example `robot_1` |
| `headless` | `False` | Run Gazebo without its window |
| `use_rviz` | `True` | Start RViz |
| `params_file` | `params/nav2_params.yaml` | Nav2 parameters |
| `x_pose`, `y_pose`, `yaw` | set by the world | Start pose. The map origin is where the robot starts |

### Several robots

```sh
ros2 launch rrt_exploration_tutorials multi_simulation.launch.py
```

Each robot has its own SLAM and Nav2 in a namespace. The robots share their scans, so they all build the same map. No map merging is needed. To explore:

```sh
ros2 launch rrt_exploration multi_robot.launch.py use_sim_time:=true
```

| Argument | Default | Description |
|---|---|---|
| `world` | `large_house` | `large_house` or `house` |
| `robots` | `robot_1,robot_2` | Namespaces of the robots, up to three |
| `headless`, `use_rviz`, `params_file` | | As above |

If you change `robots`, pass the same value to `multi_robot.launch.py`. The start poses, and your own worlds, go in `WORLDS` in [multi_simulation.launch.py](launch/multi_simulation.launch.py). SLAM is told the exact start poses, because it needs them to combine the scans.

### Worlds

| World | Description |
|---|---|
| `house` | Six connected rooms with furniture, about 15 x 10 m |
| `large_house` | Ten furnished rooms along a corridor, 30 x 20 m, for several robots |
| `depot` | One 30 x 15 m hall with shelves and crates. Downloads its model on the first run |
| `sandbox` | Small arena with nine pillars, good for quick tests |

All of them are closed, so the robot cannot drive outside. In `depot` only the floor and outer walls are solid: the lidar sees the crates and shelves and Nav2 avoids them, but a robot you drive by hand can pass through them.

If you use your own world, make sure it is closed too, and that it loads the Gazebo sensors system, which the lidar needs.

## Interface

These names are relative to `namespace`. Frame names have no prefix; with a namespace, transforms are on `/<namespace>/tf`.

| Name | Type |
|---|---|
| `scan` | `sensor_msgs/msg/LaserScan` |
| `map` | `nav_msgs/msg/OccupancyGrid` |
| `global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` |
| `odom` | `nav_msgs/msg/Odometry` |
| `navigate_to_pose` | `nav2_msgs/action/NavigateToPose` |
| `compute_path_to_pose` | `nav2_msgs/action/ComputePathToPose` |

## Troubleshooting

**`Library not loaded: libabsl_...` from `parameter_bridge` (RoboStack):** the bridge was built against a different Abseil version than the one installed. With `ros-lyrical-ros-gz-bridge` 3.0.10 this fixes it:

```sh
pixi add 'libabseil=20260526.*'
```

**RViz closes by itself on macOS:** the simulation keeps running. Open RViz again, adding `-r __ns:=/<namespace>` if you use a namespace:

```sh
ros2 run rviz2 rviz2 -d $(ros2 pkg prefix --share rrt_exploration_tutorials)/rviz/exploration.rviz \
  --ros-args -p use_sim_time:=true -r /tf:=tf -r /tf_static:=tf_static
```

## License

MIT, see [LICENSE](LICENSE), except for these files. They are modified copies of files from [Nav2](https://github.com/ros-navigation) and are under Apache 2.0, see [LICENSE.Apache-2.0](LICENSE.Apache-2.0):

- `params/nav2_params.yaml`
- `rviz/exploration.rviz` and `rviz/multi_exploration.rviz`
- `urdf/turtlebot3_waffle.sdf.xacro`
