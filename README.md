# Autonomous Navigation and SLAM in Isaac Sim using ROS2

## Overview

This project implements an autonomous navigation system for a TurtleBot3 robot inside NVIDIA Isaac Sim using ROS2, SLAM Toolbox, Nav2, and custom Python nodes for map analysis and autonomous target selection.

The system is capable of:

* Simulating a mobile robot in Isaac Sim
* Generating maps using SLAM Toolbox
* Processing LIDAR data
* Publishing autonomous navigation goals
* Avoiding obstacles using occupancy grid analysis
* Monitoring robot movement in real time
* Visualizing robot position and velocity

The project was developed as part of a Bachelor's Degree thesis focused on robotic simulation and autonomous navigation systems.

---

# Technologies Used

* NVIDIA Isaac Sim
* ROS2 Humble
* TurtleBot3
* SLAM Toolbox
* Nav2
* RViz2
* Python
* OpenCV
* NumPy
* Matplotlib

---

# Project Architecture

```text
Isaac Sim
   ↓
ROS2 Bridge
   ↓
/scan
   ↓
SLAM Toolbox
   ↓
/map
   ↓
Custom Map Analyzer
   ↓
/clicked_point
   ↓
Nav2
   ↓
/cmd_vel
   ↓
Robot Movement
```

---

# Project Development Stages

The project was developed in two major stages.

## Stage 1 — Initial ROS2 and Isaac Sim Integration

The first stage focused on:

* Verifying ROS2 communication
* Publishing and subscribing to topics
* Testing TurtleBot3 movement
* Configuring Isaac Sim scenes
* Validating robot control inside the simulator

Two initial scripts were used during this phase:

### `turtlebot_3_scene_setup.py`

This script:

* Creates a simulation world
* Adds a TurtleBot3 Burger robot
* Configures physics and friction
* Uses Dynamic Control API
* Sends direct wheel velocity commands
* Prints robot position in real time

Purpose:

* Initial Isaac Sim validation
* Robot movement verification
* Physics testing
* Basic motion control

### `turtlebot_3_move_1_m.py`

This script:

* Moves the robot approximately 1 meter forward
* Tests wheel velocity control
* Validates coordinate tracking
* Monitors robot pose during simulation

Purpose:

* Basic navigation testing
* Odometry verification
* Motion consistency validation

These scripts were used before implementing SLAM and autonomous navigation.

---

## Stage 2 — SLAM and Autonomous Navigation

After validating ROS2 communication and robot control, the project evolved into a complete autonomous navigation pipeline.

This stage introduced:

* SLAM Toolbox
* Nav2
* Occupancy grid analysis
* Autonomous target selection
* Obstacle detection
* Autonomous exploration
* Real-time monitoring tools

The final implementation uses:

* `analyzerbeta.py`
* `status_plotter.py`
* SLAM Toolbox
* Nav2
* RViz2

---

# Main Components

## 1. Isaac Sim Environment

The simulation environment uses the `Simple Room` scene inside Isaac Sim.

The scene configuration includes:

* TurtleBot3 Burger robot
* RTX LIDAR sensor
* ROS2 Bridge extension
* Physics configuration
* Ground plane and collision system

The robot is configured to publish ROS2 topics directly from Isaac Sim.

### ROS2 Bridge Configuration

The following Isaac Sim extensions must be enabled:

* ROS2 Bridge
* OmniGraph
* RTX LIDAR

Important simulation nodes configured inside OmniGraph:

* ROS2 Context
* Clock Publisher
* TF Publisher
* Joint State Publisher
* LIDAR Scan Publisher
* Odometry Publisher

Published topics include:

* `/scan`
* `/odom`
* `/tf`
* `/clock`
* `/joint_states`

These topics are required for SLAM Toolbox and Nav2 integration.

---

## SLAM Toolbox Configuration

SLAM Toolbox is responsible for generating the occupancy grid map from LIDAR scans.

The system subscribes to:

* `/scan`
* `/tf`
* `/odom`

The generated map is published on:

* `/map`
* `/map_metadata`

Launch command:

```bash
ros2 launch slam_toolbox online_async_launch.py
```

RViz2 can be used to visualize:

* LIDAR scans
* Occupancy grid map
* TF transforms
* Robot trajectory

---

## Nav2 Configuration

Nav2 was configured for autonomous navigation and path planning.

Main functionalities:

* Global planning
* Local planning
* Obstacle avoidance
* Goal following
* Velocity command generation

Launch command:

```bash
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True
```

Nav2 uses:

* `/map`
* `/odom`
* `/tf`
* `/clicked_point`

Velocity commands are published on:

* `/cmd_vel`

---

## RViz2 Visualization

RViz2 was used to:

* Visualize the generated SLAM map
* Monitor robot position
* Visualize LIDAR scans
* Send manual navigation goals
* Validate autonomous navigation

Common displays used:

* Map
* LaserScan
* TF
* RobotModel
* Path
* Odometry

---

## 1. Isaac Sim Environment

The simulation environment contains:

* TurtleBot3 robot
* RTX LIDAR sensor
* ROS2 bridge
* Simulated environment for mapping and navigation

Isaac Sim publishes:

* `/scan`
* `/odom`
* `/tf`
* `/clock`

These topics are used by ROS2 nodes for localization and navigation.

---

## 2. SLAM Toolbox

SLAM Toolbox receives LIDAR data from Isaac Sim and generates an occupancy grid map in real time.

Published topics:

* `/map`
* `/map_metadata`

The map is later analyzed by the custom autonomous exploration node.

---

## 3. Nav2 Navigation Stack

Nav2 is responsible for:

* Path planning
* Local obstacle avoidance
* Velocity generation
* Goal following

The navigation target is sent using the `/clicked_point` topic.

---

## 4. Analyzerbeta Node

The `analyzerbeta.py` node represents the final autonomous exploration implementation.

Features:

* Reads occupancy grid maps
* Detects free areas using OpenCV
* Extracts contours from the map
* Computes candidate target points
* Checks trajectories using Bresenham line validation
* Publishes autonomous navigation goals

This node enables autonomous exploration without manual interaction.

---

## 5. Status Plotter

The `status_plotter.py` node provides:

* Real-time robot position graphs
* Velocity monitoring
* Map image export
* Navigation debugging tools

Graphs include:

* X/Y position over time
* Linear velocity
* Angular velocity

---

# Repository Structure

```text
ros2_ws/
└── src/
    └── autonomous_navigation/
        ├── analyzerbeta.py
        ├── status_plotter.py
        ├── map_analyzer_bresenham.py
        ├── map_analyzer_obstacle_check.py
        ├── map_analyzer_obstacle_avoidance.py
        ├── launch/
        ├── config/
        └── README.md
```

---

# Installation Guide

## 1. Install ROS2 Humble

Official installation guide:

[https://docs.ros.org/en/humble/Installation.html](https://docs.ros.org/en/humble/Installation.html)

---

## 2. Install NVIDIA Isaac Sim

Official Isaac Sim installation guide:

[https://docs.isaacsim.omniverse.nvidia.com/](https://docs.isaacsim.omniverse.nvidia.com/)

Enable:

* ROS2 Bridge
* RTX LIDAR
* TurtleBot3 assets

---

## 3. Install Required ROS2 Packages

```bash
sudo apt update
sudo apt install ros-humble-nav2-bringup
sudo apt install ros-humble-slam-toolbox
sudo apt install ros-humble-turtlebot3*
sudo apt install python3-opencv
sudo apt install python3-pip
```

Install Python dependencies:

```bash
pip install numpy matplotlib pillow
```

---

# Workspace Setup

Create a ROS2 workspace:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
colcon build
```

Source the workspace:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

---

# Running the Project

## Terminal 1 — Start Isaac Sim

```bash
./isaac-sim.sh
```

Load:

* TurtleBot3 scene
* RTX LIDAR
* ROS2 bridge

---

## Terminal 2 — Source ROS2

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
```

---

## Terminal 3 — Start SLAM Toolbox

```bash
ros2 launch slam_toolbox online_async_launch.py
```

---

## Terminal 4 — Start Nav2

```bash
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=True
```

---

## Terminal 5 — Start Autonomous Exploration

```bash
ros2 run autonomous_navigation analyzerbeta
```

---

## Terminal 6 — Start Status Plotter

```bash
ros2 run autonomous_navigation status_plotter
```

---

# Topics Used

| Topic            | Description             |
| ---------------- | ----------------------- |
| `/scan`          | LIDAR data              |
| `/odom`          | Robot odometry          |
| `/map`           | Occupancy grid map      |
| `/clicked_point` | Navigation target       |
| `/cmd_vel`       | Robot velocity commands |
| `/tf`            | Coordinate transforms   |
| `/clock`         | Simulation time         |

---

# Autonomous Navigation Logic

The autonomous navigation system works as follows:

1. The robot receives LIDAR scans.
2. SLAM Toolbox generates an occupancy map.
3. The analyzer node processes the map.
4. OpenCV extracts valid free-space contours.
5. Candidate target points are generated.
6. Bresenham trajectory validation checks for obstacles.
7. The best navigation target is selected.
8. Nav2 computes the path.
9. The robot moves autonomously.

---

# Obstacle Detection

Obstacle avoidance is implemented using occupancy grid processing.

Occupied cells:

* Value `100` = obstacle
* Value `0` = free space
* Value `-1` = unknown space

Trajectory validation uses a Bresenham line algorithm to detect collisions between the robot and target points.

---

# Visualization

The project includes live visualization tools:

* RViz2
* Real-time Matplotlib graphs
* Map image generation
* Velocity monitoring

Generated plots help evaluate:

* Navigation quality
* Robot trajectory
* Localization stability
* SLAM performance

---

# Future Improvements

Possible future developments:

* Multi-robot exploration
* AI-based obstacle classification
* Semantic SLAM
* Improved path planning
* Dynamic obstacle handling
* GPU-accelerated map analysis
* Real robot deployment

---

# Author

Alexandru Dragoș Munteanu

Bachelor's Degree Project

Faculty of Automatic Control and Computers

National University of Science and Technology POLITEHNICA Bucharest

---

# License

This project is intended for academic and research purposes.
