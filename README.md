# TurtleBot ArUco-Guided Navigation & Trajectory Planning

A ROS 2 Jazzy workspace (`proj_pkg`) implementing ArUco-based environment parsing, grid-based A* path planning, and waypoint-following closed-loop navigation for a TurtleBot in Gazebo simulation (with an optional UDP bridge for ESP32 differential-drive hardware).

---

## Project Overview & Objectives

This project automates goal-directed TurtleBot navigation across a workspace populated with fiducial markers representing the robot start pose, goal pose, and static obstacles:

1. **Marker Coordinate Aggregation (`calc`)**: Collects multiple samples per ArUco marker ID from `/aruco/detections`, averages noisy detections, and publishes a consolidated coordinate vector to `/positions`.
2. **Global Path Planning (`A_star`)**: Maps the averaged start, goal, and obstacle coordinates onto a 2D occupancy grid, computes an 8-connected A* path, downsamples the path into waypoints, publishes them as JSON to `/final_waypoints`, and renders a Matplotlib path visualization.
3. **Trajectory / Waypoint Tracking (`go_to_goal`)**: Subscribes to `/final_waypoints` and `/odom`, sequences through waypoints on a 5-second interval relative to the initial start marker, and publishes `geometry_msgs/msg/TwistStamped` velocity commands to `/cmd_vel`.
4. **Optional Hardware Bridge (`esp32_robot`)**: Bridges `/cmd_vel` (`TwistStamped`) to a physical ESP32 differential-drive robot over UDP (`192.168.4.1:5005`) while publishing `/odom`, `/imu/data`, and `odom -> base_link` TF.

---

## System Architecture & Directory Structure

### Pipeline Data Flow

```text
[External Camera / ArUco Detector (Unavailable)]
        │  std_msgs/String (JSON) on /aruco/detections
        ▼
  ┌──────────┐   std_msgs/Float64MultiArray on /positions
  │   calc   │ ──────────────────────────────────────────┐
  └──────────┘                                           ▼
                                                   ┌───────────┐
                                                   │  A_star   │
                                                   └───────────┘
                                                         │  std_msgs/String (JSON) on /final_waypoints
                                                         ▼
[Gazebo Sim / TurtleBot3] ── nav_msgs/Odometry (/odom) ─▶ ┌────────────┐
        ▲                                                 │ go_to_goal │
        └──── geometry_msgs/TwistStamped (/cmd_vel) ──────┘
                                 │ (optional physical hardware)
                                 ▼
                           ┌─────────────┐
                           │ esp32_robot │ ◄──► UDP :5005 (ESP32)
                           └─────────────┘
```

### Node Contracts

| Node (`console_script`) | Subscribes | Publishes | Notes |
| :--- | :--- | :--- | :--- |
| `calc` (`proj_pkg/calc.py`) | `/aruco/detections` (`std_msgs/String`) | `/positions` (`std_msgs/Float64MultiArray`) | Collects 5 samples each for IDs `0` (or `5` -> `0`), `1`, `2`, `3`, `4` |
| `A_star` (`proj_pkg/A_star.py`) | `/positions` (`std_msgs/Float64MultiArray`) | `/final_waypoints` (`std_msgs/String`) | 6000×6000 grid (`grid_offset=3000`), step `40`, downsamples to ≤5 waypoints, blocks on `plt.show()` |
| `go_to_goal` (`proj_pkg/go_to_goal.py`) | `/final_waypoints` (`std_msgs/String`), `/odom` (`nav_msgs/Odometry`) | `/cmd_vel` (`geometry_msgs/msg/TwistStamped`) | 20 Hz control loop; advances waypoint index every 5.0 s |
| `esp32_robot` (`proj_pkg/esp32_robot.py`) | `/cmd_vel` (`geometry_msgs/msg/TwistStamped`) | `/odom` (`nav_msgs/Odometry`), `/imu/data` (`sensor_msgs/Imu`), TF | Optional UDP bridge (`192.168.4.1:5005`) |

### Directory Structure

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

## Prerequisites & Verified Dependencies

Verified in the development environment:

- **ROS 2**: Jazzy (`rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf2_ros`, `colcon`)
- **Simulation**: Gazebo Sim `8.15.0`, `ros_gz`, `turtlebot3_gazebo` (`2.3.7`)
- **Python 3 (`3.12.3`)**:
  - `numpy` (`1.26.4`)
  - `matplotlib` (`3.6.3`)
  - `opencv` (`python3-opencv` `4.6.0`, `cv2.aruco` available)

---

## Build & Launch Instructions

### 1. Build the Workspace

> **Note:** If a separate Python virtualenv (such as one containing NumPy 2.x) is active in your `PATH`, pass `-DPython3_EXECUTABLE=/usr/bin/python3` or deactivate the virtualenv so ROS 2 Jazzy builds cleanly against system Python.

```bash
source /opt/ros/jazzy/setup.bash
cd module2_turtlebot_aruco_nav
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

### 2. Run the Simulation & Navigation Pipeline

1. **Start TurtleBot3 Gazebo Simulation** (in Terminal 1):
   ```bash
   source /opt/ros/jazzy/setup.bash
   export TURTLEBOT3_MODEL=burger   # or waffle / waffle_pi
   ros2 launch turtlebot3_gazebo empty_world.launch.py
   ```

2. **Start the ArUco Averager (`calc`)** (in Terminal 2):
   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 run proj_pkg calc
   ```

3. **Start the A\* Path Planner (`A_star`)** (in Terminal 3):
   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 run proj_pkg A_star
   ```

4. **Start the Go-To-Goal Controller (`go_to_goal`)** (in Terminal 4):
   ```bash
   source /opt/ros/jazzy/setup.bash
   source install/setup.bash
   ros2 run proj_pkg go_to_goal
   ```

5. *(Optional)* **Provide Marker Detections on `/aruco/detections`**:
   Once your external camera / ArUco publisher is running (or for offline testing via `ros2 topic pub`), `calc` expects JSON strings in the following schema:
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
   *(ID `5` is automatically remapped to internal Start ID `0`; ID `1` is Goal; IDs `2`, `3`, `4` are Obstacles.)*

---

## Known Limitations & Missing Components

- **Missing Camera Control & ArUco Detection Module:** The camera capture and ArUco marker detection node that publishes JSON payloads to `/aruco/detections` is **not available** in this workspace. Without an external publisher on `/aruco/detections`, `calc` will block waiting for 5 samples per marker ID (`0`/`5`, `1`, `2`, `3`, `4`).
- **Interactive Matplotlib Blocking in `A_star.py`:** After computing and publishing `/final_waypoints`, `A_star.py` calls `plt.show()`, which pauses the node until the plot window is closed. Running in headless environments requires a display or closing the plot manually.
- **Fixed 5-Second Waypoint Stepping:** `go_to_goal.py` steps through `waypoints_list` on a fixed 5.0-second timer (`timer_5s_callback`) rather than advancing immediately upon reaching intermediate waypoints, and interprets waypoint offsets relative to the first waypoint (`cam_x0`, `cam_y0`).
- **TwistStamped `/cmd_vel`:** Both `go_to_goal.py` and `esp32_robot.py` publish/subscribe `geometry_msgs/msg/TwistStamped` (the ROS 2 Jazzy TurtleBot3 convention) rather than unstamped `Twist`.
