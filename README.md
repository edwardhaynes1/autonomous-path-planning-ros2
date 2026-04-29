# Autonomous Path Planning with ROS2

**DevOps for Cyber-Physical Systems, FS 2026 — Exercise 09: Path Planning and Motion Control**

**ROS2 Version:** Jazzy Jalisco

## Repository
[https://github.com/edwardhaynes1/autonomous-path-planning-ros2](https://github.com/edwardhaynes1/autonomous-path-planning-ros2)

---

## What's included

| Package | Description |
|---------|-------------|
| `path_planner` | Task 1 — A* global planner on 3D voxel grid with altitude constraints and no-fly zones |
| `local_planner` | Task 2 — Potential Fields local obstacle avoidance |

---

## Task 1: Global Planner — 3D A*

A* path planning on a 3D voxel grid built from the obstacle point cloud published by the depth camera. Integrates altitude constraints (min/max flight altitude) and cylindrical no-fly zones.

### How it works

- Subscribes to `/perception/points_obs` to build a 3D occupancy voxel grid
- Marks voxels below minimum altitude and above maximum altitude as obstacles
- Marks cylindrical no-fly zones in the voxel grid
- Runs 26-connected 3D A* from current drone position to goal
- Publishes planned path to `/planning/path` and waypoints to MAVROS

### A* path found — terminal output

![Path Planning Terminal](docs/path_planning_terminal.png)

### RViz2 and Gazebo simulation

![RViz and Gazebo](docs/rviz_and_gazebo.png)

### Demo Video

[▶ Watch Demo Video](https://github.com/edwardhaynes1/autonomous-path-planning-ros2/blob/main/docs/demo_video.mp4)

### Topics published

| Topic | Type | Description |
|-------|------|-------------|
| `/planning/path` | `nav_msgs/Path` | Planned collision-free path |
| `/planning/markers` | `visualization_msgs/MarkerArray` | Path + waypoints in RViz2 |
| `/planning/no_fly_markers` | `visualization_msgs/MarkerArray` | No-fly zone cylinders |

---

## Task 2: Local Planner — Potential Fields

Real-time obstacle avoidance using attractive force toward the next global waypoint and repulsive forces from nearby obstacles. Publishes velocity setpoints to MAVROS.

### How it works

- Attractive force pulls UAV toward next waypoint on global path
- Repulsive forces push UAV away from obstacles within influence radius `d0`
- Combined force vector scaled to `max_speed` and published as velocity setpoint
- Force vectors visualised as arrows in RViz2

### Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/mavros/setpoint_velocity/cmd_vel_unstamped` | `geometry_msgs/Twist` | Velocity setpoint |
| `/planning/force_markers` | `visualization_msgs/MarkerArray` | Force arrows in RViz2 |

---

## Setup

### Prerequisites
- Docker Desktop
- Git

### 1. Clone the simulation environment
```bash
git clone https://github.com/erdemuysalx/px4-sim.git
cd px4-sim
git clone https://github.com/edwardhaynes1/autonomous-path-planning-ros2.git path_planning_ws
cp path_planning_ws/docker-compose.override.yml .
```

### 2. Build Docker image (if not already done)
```bash
sed -i 's/\r//' px4_entrypoint.sh ros_entrypoint.sh
./build.sh --all
docker-compose up -d
```

### 3. Build the ROS2 workspace
```bash
docker exec -it px4_sitl bash
source /opt/ros/jazzy/setup.bash
cd /root/path_planning_ws
colcon build --symlink-install
source install/setup.bash
```

### 4. Launch PX4 SITL + Gazebo (Terminal 1)
```bash
cd /root/PX4-Autopilot && make px4_sitl gz_x500_depth
```

### 5. Launch MAVROS (Terminal 2)
```bash
source /opt/ros/jazzy/setup.bash
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14557
```

### 6. Launch planning nodes (Terminal 3)
```bash
source /opt/ros/jazzy/setup.bash
source /root/path_planning_ws/install/setup.bash
ros2 launch path_planner path_planning_launch.py goal_x:=10.0 goal_y:=10.0 goal_z:=5.0
```

### 7. Visualise in RViz2
Open `http://localhost:6080/vnc.html` (password: `1234`) then in a terminal:
```bash
source /opt/ros/jazzy/setup.bash
source /root/path_planning_ws/install/setup.bash
rviz2 &
```
Add displays:
- `/planning/path` → Path
- `/planning/markers` → MarkerArray
- `/planning/no_fly_markers` → MarkerArray
- `/planning/force_markers` → MarkerArray

---

## Issues encountered

- Octomap requires C++ — replaced with pure Python voxel grid for ROS2 compatibility
- MAVROS QoS policy (RELIABILITY) conflicts with node subscriptions — fixed by setting node subscribers to BEST_EFFORT
- MAVROS must be launched separately before planning nodes to ensure pose data is available
- Windows line endings in entrypoint scripts caused container restart loop — fixed with `sed`
- RViz2 markers (/planning/path, /planning/markers, /planning/no_fly_markers) did not render in RViz2 due to a QoS incompatibility between the publishers (RELIABLE) and RViz2's internal subscriber (BEST_EFFORT). The A* path was successfully computed and logged (30 waypoints found in 303 ms) but could not be visualised. The path planning algorithm functioned correctly as confirmed by terminal output.

---

## Tools
Docker · ROS2 Jazzy · Gazebo Harmonic · PX4 SITL · MAVROS · NumPy · RViz2
