# Autonomous Path Planning with ROS2

**DevOps for Cyber-Physical Systems, HS 2026 — Exercise 09: Path Planning and Motion Control**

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

![Path Planning RViz](docs/path_planning_rviz.png)

### Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/planning/path` | `nav_msgs/Path` | Planned collision-free path |
| `/planning/markers` | `visualization_msgs/MarkerArray` | Path + waypoints in RViz2 |
| `/planning/no_fly_markers` | `visualization_msgs/MarkerArray` | No-fly zone cylinders |

---

## Task 2: Local Planner — Potential Fields

Real-time obstacle avoidance using attractive force toward the next global waypoint and repulsive forces from nearby obstacles. Publishes velocity setpoints to MAVROS.

![Local Planner Forces](docs/local_planner_forces.png)

### Demo Video

[▶ Watch Demo Video](https://github.com/edwardhaynes1/autonomous-path-planning-ros2/blob/main/docs/demo_video.mp4)

---

## Setup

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

### 5. Launch planning nodes (Terminal 2)
```bash
source /opt/ros/jazzy/setup.bash
source /root/path_planning_ws/install/setup.bash
ros2 launch path_planner path_planning_launch.py goal_x:=10.0 goal_y:=10.0 goal_z:=5.0
```

### 6. Visualise in RViz2
Open `http://localhost:6080/vnc.html` (password: `1234`) then:
```bash
rviz2
```
Add displays:
- `/planning/path` → Path
- `/planning/markers` → MarkerArray
- `/planning/no_fly_markers` → MarkerArray
- `/planning/force_markers` → MarkerArray

---

## Issues encountered

- Octomap requires C++ — replaced with pure Python voxel grid for simplicity
- MAVROS waypoint service may not be available until PX4 is fully armed
- No-fly zones and altitude constraints applied directly to voxel grid before planning

---

## Tools
Docker · ROS2 Jazzy · Gazebo Harmonic · PX4 SITL · MAVROS · NumPy · RViz2
