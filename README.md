# Turtle Bot Navigation via ArUco

A ROS 2 Jazzy workspace (`proj_pkg`) implementing ArUco marker coordinate averaging, 2D occupancy-grid A* path planning, closed-loop waypoint tracking for TurtleBot in Gazebo simulation, and a UDP bridge for an ESP32 differential-drive robot.

---

## System Architecture

### Pipeline Data Flow

```text
/aruco/detections (std_msgs/String, JSON)
        │
        ▼
  ┌──────────┐   /positions (std_msgs/Float64MultiArray)
  │   calc   │ ───────────────────────────────────────────┐
  └──────────┘                                            ▼
                                                    ┌───────────┐
                                                    │  A_star   │
                                                    └───────────┘
                                                          │  /final_waypoints (std_msgs/String, JSON)
                                                          ▼
[Gazebo Sim / TurtleBot3] ── /odom (nav_msgs/Odometry) ─▶ ┌────────────┐
        ▲                                                 │ go_to_goal │
        └──── /cmd_vel (geometry_msgs/TwistStamped) ──────┘
                                 │
                                 ▼
                           ┌─────────────┐
                           │ esp32_robot │ ◄──► UDP :5005 (192.168.4.1)
                           └─────────────┘
```

### Node Contracts

| Executable (`console_script`) | Node Name | Subscribes | Publishes | Implemented Behavior |
| :--- | :--- | :--- | :--- | :--- |
| `calc` (`proj_pkg/calc.py`) | `aruco_averager` → `positions_publisher` | `/aruco/detections` (`std_msgs/String`) | `/positions` (`std_msgs/Float64MultiArray`) | Collects 5 samples each for IDs `0` (remaps incoming ID `5` → `0`), `1`, `2`, `3`, `4`, computes mean `(x, y)` coordinates, and publishes the 10-element vector at `1.0 Hz`. |
| `A_star` (`proj_pkg/A_star.py`) | `astar_planner` | `/positions` (`std_msgs/Float64MultiArray`) | `/final_waypoints` (`std_msgs/String`) | Builds a `6000 × 6000` grid (`grid_offset = 3000`, `1 mm/cell`) with `160 × 160` (`half_step = 80`) obstacle blocks, runs 8-connected A* (`step = 40`, Manhattan heuristic, goal threshold `≤ 80`), downsamples to at most 5 waypoints, publishes JSON waypoints once, and displays a Matplotlib plot. |
| `go_to_goal` (`proj_pkg/go_to_goal.py`) | `go_to_goal` | `/final_waypoints` (`std_msgs/String`), `/odom` (`nav_msgs/Odometry`) | `/cmd_vel` (`geometry_msgs/TwistStamped`) | Anchors waypoint offsets to `data[0]`, steps `wp_index` every `5.0 s`, and runs a `20 Hz` proportional controller (`K_LINEAR = 1.0`, `K_ANGULAR = 0.5`, `MAX_LINEAR = 0.5`, `MAX_ANGULAR = 0.5`, `GOAL_TOLERANCE = 0.1`, `MAX_HEADING_ERROR = 45°`). |
| `esp32_robot` (`proj_pkg/esp32_robot.py`) | `esp32_robot` | `/cmd_vel` (`geometry_msgs/TwistStamped`) | `/odom` (`nav_msgs/Odometry`), `/imu/data` (`sensor_msgs/Imu`), TF `odom → base_link` | Converts `(linear.x, angular.z)` to differential-drive wheel PWMs (`150–200`, clamped `[-250, 250]`), communicates over UDP (`192.168.4.1:5005` / local port `5005`) at `20 Hz`, integrates RPM + IMU yaw odometry, and logs status at `1.0 Hz`. |

---

## Directory Structure

```text
module2_turtlebot_aruco_nav/
├── .gitignore
├── README.md
└── src/
    └── proj_pkg/
        ├── package.xml
        ├── setup.cfg
        ├── setup.py
        ├── resource/
        │   └── proj_pkg
        ├── test/
        │   ├── test_copyright.py
        │   ├── test_flake8.py
        │   └── test_pep257.py
        └── proj_pkg/
            ├── __init__.py
            ├── A_star.py
            ├── calc.py
            ├── esp32_robot.py
            └── go_to_goal.py
```

---

## Dependencies

Declared in `src/proj_pkg/package.xml` and imported by the Python modules:

- **ROS 2 Packages**: `rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf2_ros`
- **Simulation (for Gazebo execution)**: `turtlebot3_gazebo`, `ros_gz`
- **Python Libraries**: `numpy`, `matplotlib`

---

## Build & Run Instructions

### 1. Build the Workspace

```bash
source /opt/ros/jazzy/setup.bash
cd module2_turtlebot_aruco_nav
colcon build --symlink-install
source install/setup.bash
```

*(If a separate Python virtual environment is active in `PATH`, deactivate it or pass `--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`.)*

### 2. Launch the Simulation & Pipeline

Run each command in a sourced terminal (`source /opt/ros/jazzy/setup.bash && source install/setup.bash`):

1. **Start TurtleBot3 Gazebo Simulation**:
   ```bash
   export TURTLEBOT3_MODEL=burger
   ros2 launch turtlebot3_gazebo empty_world.launch.py
   ```
2. **Start Marker Coordinate Aggregation (`calc`)**:
   ```bash
   ros2 run proj_pkg calc
   ```
3. **Start the A\* Path Planner (`A_star`)**:
   ```bash
   ros2 run proj_pkg A_star
   ```
4. **Start the Waypoint Go-To-Goal Controller (`go_to_goal`)**:
   ```bash
   ros2 run proj_pkg go_to_goal
   ```
5. *(Optional)* **Start the ESP32 UDP Hardware Bridge (`esp32_robot`)**:
   ```bash
   ros2 run proj_pkg esp32_robot
   ```

### 3. Input / Output Topic Formats

- **Input on `/aruco/detections`** (`std_msgs/msg/String`, JSON):
  ```json
  {
    "markers": [
      {"id": 0, "x": 0.0, "y": 0.0},
      {"id": 1, "x": 2.0, "y": 1.5},
      {"id": 2, "x": 0.8, "y": 0.5},
      {"id": 3, "x": 1.2, "y": 0.8},
      {"id": 4, "x": 1.5, "y": 1.2}
    ]
  }
  ```
  - ID `0` (or `5`, automatically remapped to `0`): Start position
  - ID `1`: Goal position
  - IDs `2`, `3`, `4`: Obstacle positions
- **Published on `/positions`** (`std_msgs/msg/Float64MultiArray`):
  `[start_x, start_y, end_x, end_y, obs1_x, obs1_y, obs2_x, obs2_y, obs3_x, obs3_y]`
- **Published on `/final_waypoints`** (`std_msgs/msg/String`, JSON):
  `[{"x": 0.0, "y": 0.0}, ..., {"x": 2.0, "y": 1.48}]`
