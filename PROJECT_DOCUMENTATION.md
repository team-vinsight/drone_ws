# S500 Drone 3D Navigation System

> **Version**: 2.0.0  
> **Last Updated**: 2026-01-08  
> **ROS2 Distribution**: Humble Hawksbill  
> **Target Platforms**: RTX 3050 Laptop (Development) | Jetson Orin NX 16GB (Production)

---

## Table of Contents

1. [System Overview](#system-overview)
2. [Quick Start Guide](#quick-start-guide)
3. [System Architecture](#system-architecture)
4. [Package Reference](#package-reference)
5. [Node Reference](#node-reference)
6. [Message & Service API](#message--service-api)
7. [Topic Reference](#topic-reference)
8. [TF Tree](#tf-tree)
9. [Configuration Reference](#configuration-reference)
10. [Launch System](#launch-system)
11. [Hardware Configuration](#hardware-configuration)
12. [Dependencies](#dependencies)
13. [Safety & Operational Limits](#safety--operational-limits)
14. [Troubleshooting](#troubleshooting)
15. [Development Guide](#development-guide)

---

## System Overview

This project implements a **complete 3D autonomous navigation system** for an S500 quadcopter drone designed for GPS-denied indoor environments. The system leverages visual SLAM for localization, real-time 3D mapping, AI-powered obstacle detection, and reactive motion planning.

### Design Philosophy

| Principle | Implementation |
|-----------|----------------|
| **Safety First** | Multi-layer collision avoidance, geofencing, emergency stop |
| **Modular Architecture** | Separate packages for perception, navigation, mission |
| **Real-time Performance** | Optimized for 30Hz camera, 20Hz control loop |
| **Indoor Operation** | Visual SLAM (no GPS), depth-based obstacle detection |

### Key Capabilities

| Capability | Technology | Status | Package |
|------------|------------|--------|---------|
| Visual Odometry | ORB-SLAM3 (RGB-D) | ✅ Active | `orbslam3` |
| 3D Mapping | RTAB-Map + OctoMap | ✅ Active | `rtabmap_slam` |
| AI Object Detection | YOLOv8 + CUDA | ✅ Active | `drone_perception_ai` |
| Depth Fusion | RGB-D 3D Positioning | ✅ Active | `drone_perception_ai` |
| Path Planning | Look-Then-Move FSM | ✅ Active | `drone_navigation` |
| Position Control | MAVROS Setpoints | ✅ Active | `drone_navigation` |
| Mission Management | State Machine | ✅ Active | `drone_mission` |
| Flight Control | PX4 via MAVROS | ✅ Active | External |

### System Components Summary

```
┌─────────────────────────────────────────────────────────────────────┐
│                    S500 DRONE NAVIGATION STACK                       │
├─────────────────────────────────────────────────────────────────────┤
│  MISSION LAYER          │  drone_mission                            │
│  ├─ State Machine       │  Flight phase management (Idle→Fly→Land) │
│  ├─ Waypoint Manager    │  Mission queue and execution             │
│  └─ Safety Monitor      │  Battery, geofence, failsafe             │
├─────────────────────────────────────────────────────────────────────┤
│  NAVIGATION LAYER       │  drone_navigation                         │
│  ├─ Unified Planner     │  Look-Then-Move state machine            │
│  ├─ Position Controller │  MAVROS setpoint interface               │
│  ├─ Collision Monitor   │  Depth-based emergency stop              │
│  └─ Recovery Behaviors  │  Stuck detection and recovery            │
├─────────────────────────────────────────────────────────────────────┤
│  PERCEPTION LAYER       │  drone_perception_ai + orbslam3          │
│  ├─ ORB-SLAM3           │  Visual odometry (RGB-D)                 │
│  ├─ RTAB-Map            │  3D mapping and loop closure             │
│  ├─ YOLO Detector       │  Real-time object detection              │
│  ├─ Depth Fusion        │  3D obstacle positioning                 │
│  └─ Obstacle Tracker    │  Multi-object tracking                   │
├─────────────────────────────────────────────────────────────────────┤
│  HARDWARE INTERFACE     │  OrbbecSDK + MAVROS                      │
│  ├─ Orbbec Gemini 2L    │  RGB-D camera driver                     │
│  └─ MAVROS              │  PX4 flight controller interface         │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Quick Start Guide

### Prerequisites

```bash
# Install ROS2 dependencies
sudo apt install ros-humble-rtabmap-ros ros-humble-octomap \
  ros-humble-mavros ros-humble-mavros-extras

# Install Python dependencies
pip3 install ultralytics opencv-python numpy

# Source workspace
source ~/drone_ws/install/setup.bash
```

### Launch Commands

```bash
# 1. Full System (Development - Laptop with USB)
ros2 launch drone_bringup full_system.launch.py

# 2. Full System (Production - Jetson with UART)
ros2 launch drone_bringup full_system.launch.py env:=jetson

# 3. SLAM + Mapping Only (No Navigation)
ros2 launch orbslam3 system.launch.py

# 4. Full System without MAVROS (Testing)
ros2 launch drone_bringup full_system.launch.py mavros:=false

# 5. Headless Mode (No Visualization)
ros2 launch drone_bringup full_system.launch.py rviz:=false ai_perception:=false
```

### Verify System Health

```bash
# Check all nodes are running
ros2 node list

# Expected nodes:
#   /orbslam3_rgbd
#   /rtabmap
#   /unified_planner
#   /position_controller
#   /state_machine
#   /safety_monitor
#   /yolo_detector
#   /depth_fusion
#   /obstacle_tracker
#   /mavros

# Check odometry is publishing
ros2 topic hz /odom

# Check camera is streaming
ros2 topic hz /camera/color/image_raw
```

---

## System Architecture

### High-Level Data Flow

```mermaid
flowchart TD
    subgraph Hardware
        CAM[Orbbec Gemini 2L<br/>RGB-D Camera]
        PX4[PX4 Autopilot<br/>Flight Controller]
    end

    subgraph Perception ["Perception Layer"]
        SLAM[ORB-SLAM3<br/>Visual Odometry]
        RTAB[RTAB-Map<br/>3D Mapping]
        YOLO[YOLO Detector<br/>Object Detection]
        DEPTH[Depth Fusion<br/>3D Positioning]
        TRACK[Obstacle Tracker<br/>Motion Prediction]
    end

    subgraph Navigation ["Navigation Layer"]
        PLAN[Unified Planner<br/>Path Planning]
        POS[Position Controller<br/>Setpoint Generation]
        COLL[Collision Monitor<br/>Safety Layer]
        REC[Recovery Behaviors<br/>Stuck Handling]
    end

    subgraph Mission ["Mission Layer"]
        SM[State Machine<br/>Flight Phases]
        WP[Waypoint Manager<br/>Mission Queue]
        SAFE[Safety Monitor<br/>Failsafe Logic]
    end

    CAM -->|RGB + Depth| SLAM
    CAM -->|RGB + Depth| RTAB
    CAM -->|RGB| YOLO
    CAM -->|Depth| DEPTH
    
    SLAM -->|/odom| RTAB
    SLAM -->|/odom| PLAN
    YOLO -->|detections| DEPTH
    DEPTH -->|3D obstacles| TRACK
    TRACK -->|threat level| PLAN
    
    RTAB -->|octomap| PLAN
    PLAN -->|/cmd_position| POS
    COLL -->|/emergency_stop| POS
    REC -->|recovery commands| PLAN
    
    SM -->|flight commands| POS
    WP -->|waypoints| PLAN
    SAFE -->|failsafe| SM
    
    POS -->|setpoints| MAVROS[MAVROS]
    MAVROS -->|MAVLink| PX4
```

### State Machine Diagram

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ARMING: arm command
    ARMING --> ARMED: armed confirmed
    ARMED --> TAKING_OFF: takeoff command
    TAKING_OFF --> HOVERING: altitude reached
    HOVERING --> NAVIGATING: waypoint received
    NAVIGATING --> HOVERING: waypoint reached
    NAVIGATING --> RETURNING: return command
    HOVERING --> RETURNING: return command
    RETURNING --> HOVERING: home reached
    HOVERING --> LANDING: land command
    LANDING --> LANDED: ground contact
    LANDED --> IDLE: disarm

    ARMING --> EMERGENCY: failure
    ARMED --> EMERGENCY: failure
    TAKING_OFF --> EMERGENCY: failure
    HOVERING --> EMERGENCY: failure
    NAVIGATING --> EMERGENCY: failure
    RETURNING --> EMERGENCY: failure
    LANDING --> EMERGENCY: failure
    
    EMERGENCY --> LANDED: emergency land complete
```

### Unified Planner State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> ROTATING_TO_WAYPOINT: new waypoint
    ROTATING_TO_WAYPOINT --> CHECKING_PATH: facing target
    CHECKING_PATH --> MOVING_FORWARD: path clear
    CHECKING_PATH --> AVOIDING_OBSTACLE: obstacle detected
    MOVING_FORWARD --> IDLE: waypoint reached
    MOVING_FORWARD --> AVOIDING_OBSTACLE: obstacle detected
    AVOIDING_OBSTACLE --> WAITING_FOR_CLEAR: blocked
    AVOIDING_OBSTACLE --> ROTATING_TO_WAYPOINT: found alternate
    WAITING_FOR_CLEAR --> CHECKING_PATH: obstacle cleared
    WAITING_FOR_CLEAR --> RECOVERY: timeout
    RECOVERY --> IDLE: recovery complete
```

---

## Package Reference

### drone_bringup

| Property | Value |
|----------|-------|
| **Purpose** | System launch files for complete autonomous drone |
| **Version** | 1.0.0 |
| **License** | MIT |

**Contents:**
- `launch/full_system.launch.py` - Master launch file for all components

**Dependencies:** `orbslam3`, `orbbec_camera`, `rtabmap_slam`, `drone_navigation`, `drone_mission`, `mavros`

---

### drone_interfaces

| Property | Value |
|----------|-------|
| **Purpose** | Custom message and service definitions |
| **Version** | 1.0.0 |
| **License** | MIT |

**Messages:**
| Message | Description |
|---------|-------------|
| `DroneState` | Current drone state with position, velocity, battery |
| `MissionStatus` | Mission execution status and progress |
| `Waypoint` | Single navigation waypoint definition |

**Services:**
| Service | Description |
|---------|-------------|
| `AddWaypoint` | Add waypoint to mission queue |
| `ExecuteMission` | Start/pause/abort mission |
| `SetMode` | Set drone flight mode |

---

### drone_mission

| Property | Value |
|----------|-------|
| **Purpose** | Mission layer - state machine and waypoint management |
| **Version** | 1.0.0 |
| **License** | MIT |

**Nodes:**
| Node | Description |
|------|-------------|
| `state_machine_node` | Flight phase management |
| `waypoint_manager_node` | Mission queue handling |
| `safety_monitor_node` | Failsafe monitoring |

---

### drone_navigation

| Property | Value |
|----------|-------|
| **Purpose** | Navigation layer - planning and collision avoidance |
| **Version** | 1.0.0 |
| **License** | MIT |

**Nodes:**
| Node | Description |
|------|-------------|
| `unified_planner_node` | Look-Then-Move path planning |
| `position_controller_node` | MAVROS setpoint interface |
| `collision_monitor_node` | Depth-based collision detection |
| `recovery_behaviors_node` | Stuck recovery strategies |
| `global_planner_node` | A* global path planning |
| `local_planner_node` | DWA local planning |
| `simple_planner_node` | Direct point-to-point |

---

### drone_perception_ai

| Property | Value |
|----------|-------|
| **Purpose** | AI-enhanced perception for obstacle detection |
| **Version** | 1.0.0 |
| **License** | MIT |

**Nodes:**
| Node | Description |
|------|-------------|
| `yolo_detector_node` | YOLOv8 object detection |
| `depth_fusion_node` | RGB-D 3D positioning |
| `obstacle_tracker_node` | Multi-object tracking |

---

### orbslam3

| Property | Value |
|----------|-------|
| **Purpose** | ROS2 wrapper for ORB-SLAM3 visual SLAM |
| **Version** | 1.0.0 |
| **Author** | Haebeom Jung |

**Executables:**
| Executable | Mode | Description |
|------------|------|-------------|
| `rgbd` | RGB-D | Depth camera SLAM |
| `mono` | Monocular | Single camera SLAM |
| `stereo` | Stereo | Dual camera SLAM |

---

## Node Reference

### Perception Nodes

#### orbslam3_rgbd

| Property | Value |
|----------|-------|
| **Package** | `orbslam3` |
| **Executable** | `rgbd` |
| **Purpose** | Visual odometry using ORB-SLAM3 RGB-D mode |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RGB image |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth image |

**Publications:**
| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | 30 Hz | Visual odometry |
| `/orbslam3/tracking_state` | `std_msgs/Int32` | 30 Hz | Tracking status |

**Arguments:**
```bash
ros2 run orbslam3 rgbd <vocabulary_path> <config_path> <enable_viewer>
```

---

#### yolo_detector

| Property | Value |
|----------|-------|
| **Package** | `drone_perception_ai` |
| **Executable** | `yolo_detector_node.py` |
| **Purpose** | Real-time object detection using YOLOv8 |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/camera/color/image_raw` | `sensor_msgs/Image` | RGB image input |

**Publications:**
| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/yolo/detections` | `std_msgs/Float32MultiArray` | 30 Hz | Raw detections |
| `/yolo/detection_image` | `sensor_msgs/Image` | 30 Hz | Annotated image |
| `/yolo/markers` | `visualization_msgs/MarkerArray` | 30 Hz | RViz markers |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `model_path` | string | `yolov8n.pt` | YOLO model file |
| `device` | string | `cuda` | Inference device |
| `confidence_threshold` | float | `0.5` | Detection threshold |
| `publish_rate` | float | `30.0` | Output rate (Hz) |
| `visualize` | bool | `true` | Enable visualization |

---

#### depth_fusion

| Property | Value |
|----------|-------|
| **Package** | `drone_perception_ai` |
| **Executable** | `depth_fusion_node.py` |
| **Purpose** | Combine YOLO detections with depth for 3D positioning |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth image |
| `/yolo/detections` | `std_msgs/Float32MultiArray` | 2D detections |

**Publications:**
| Topic | Type | Description |
|-------|------|-------------|
| `/obstacles/positions` | `geometry_msgs/PoseArray` | 3D obstacle positions |
| `/obstacles/markers` | `visualization_msgs/MarkerArray` | RViz visualization |
| `/obstacle_danger` | `std_msgs/Bool` | Danger zone alert |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `min_depth` | float | `0.2` | Minimum valid depth (m) |
| `max_depth` | float | `10.0` | Maximum valid depth (m) |
| `danger_distance` | float | `1.0` | Red zone threshold (m) |
| `warning_distance` | float | `2.0` | Yellow zone threshold (m) |

---

### Navigation Nodes

#### unified_planner

| Property | Value |
|----------|-------|
| **Package** | `drone_navigation` |
| **Executable** | `unified_planner_node.py` |
| **Purpose** | Look-Then-Move navigation with obstacle avoidance |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Navigation goal |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth for clearance |
| `/threat_level` | `std_msgs/Float32` | AI threat assessment |
| `/obstacle_danger` | `std_msgs/Bool` | Obstacle alert |
| `/emergency_stop` | `std_msgs/Bool` | Emergency halt |

**Publications:**
| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_position` | `geometry_msgs/PoseStamped` | Position command |
| `/cmd_yaw` | `std_msgs/Float32` | Yaw command (degrees) |
| `/planner_state` | `std_msgs/String` | Current FSM state |
| `/waypoint_reached` | `std_msgs/Bool` | Goal completion |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_velocity` | float | `0.5` | Maximum speed (m/s) |
| `min_velocity` | float | `0.1` | Minimum speed (m/s) |
| `yaw_tolerance` | float | `10.0` | Yaw alignment threshold (°) |
| `yaw_rate` | float | `0.3` | Rotation rate (rad/s) |
| `waypoint_tolerance` | float | `0.5` | Goal reached threshold (m) |
| `danger_distance` | float | `1.0` | Emergency stop zone (m) |
| `warning_distance` | float | `2.0` | Slow down zone (m) |
| `control_rate` | float | `10.0` | Control loop rate (Hz) |

---

#### position_controller

| Property | Value |
|----------|-------|
| **Package** | `drone_navigation` |
| **Executable** | `position_controller_node.py` |
| **Purpose** | Interface between planner and MAVROS |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/cmd_position` | `geometry_msgs/PoseStamped` | Target position |
| `/cmd_yaw` | `std_msgs/Float32` | Target yaw |
| `/emergency_stop` | `std_msgs/Bool` | Emergency flag |
| `/mavros/state` | `mavros_msgs/State` | FCU state |

**Publications:**
| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | 20 Hz | Position setpoint |
| `/waypoint_reached` | `std_msgs/Bool` | Event | Goal completion |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_velocity` | float | `0.5` | Max velocity (m/s) |
| `max_acceleration` | float | `0.25` | Max acceleration (m/s²) |
| `position_tolerance` | float | `0.1` | Position error (m) |
| `yaw_tolerance` | float | `0.1` | Yaw error (rad) |
| `setpoint_rate` | float | `20.0` | Publish rate (Hz) |

---

#### collision_monitor

| Property | Value |
|----------|-------|
| **Package** | `drone_navigation` |
| **Executable** | `collision_monitor_node.py` |
| **Purpose** | Real-time collision detection and emergency stop |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth image |
| `/odom` | `nav_msgs/Odometry` | Current pose |

**Publications:**
| Topic | Type | Description |
|-------|------|-------------|
| `/emergency_stop` | `std_msgs/Bool` | Emergency halt signal |
| `/closest_obstacle` | `std_msgs/Float32` | Distance to nearest (m) |
| `/safe_direction` | `geometry_msgs/PoseStamped` | Escape direction |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `min_distance` | float | `0.5` | Emergency stop threshold (m) |
| `warning_distance` | float | `1.5` | Slow down threshold (m) |
| `check_rate` | float | `10.0` | Monitoring rate (Hz) |

---

### Mission Nodes

#### state_machine

| Property | Value |
|----------|-------|
| **Package** | `drone_mission` |
| **Executable** | `state_machine_node.py` |
| **Purpose** | Manage flight phases and MAVROS mode transitions |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/mavros/state` | `mavros_msgs/State` | FCU state |
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/emergency_stop` | `std_msgs/Bool` | Emergency flag |
| `/waypoint_reached` | `std_msgs/Bool` | Navigation complete |
| `/drone_command` | `std_msgs/String` | High-level commands |

**Publications:**
| Topic | Type | Description |
|-------|------|-------------|
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | Setpoints |
| `/drone_state` | `drone_interfaces/DroneState` | Current state |

**Services Used:**
| Service | Type | Description |
|---------|------|-------------|
| `/mavros/cmd/arming` | `mavros_msgs/CommandBool` | Arm/disarm |
| `/mavros/set_mode` | `mavros_msgs/SetMode` | Set flight mode |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `takeoff_altitude` | float | `1.5` | Takeoff height (m) |
| `home_position_tolerance` | float | `0.5` | Home reached (m) |

---

#### safety_monitor

| Property | Value |
|----------|-------|
| **Package** | `drone_mission` |
| **Executable** | `safety_monitor_node.py` |
| **Purpose** | Monitor system health and trigger failsafes |

**Subscriptions:**
| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Position monitoring |
| `/mavros/battery` | `sensor_msgs/BatteryState` | Battery level |
| `/mavros/state` | `mavros_msgs/State` | FCU connection |

**Publications:**
| Topic | Type | Description |
|-------|------|-------------|
| `/emergency_stop` | `std_msgs/Bool` | Emergency signal |
| `/safety_warning` | `std_msgs/String` | Warning messages |
| `/drone_command` | `std_msgs/String` | Failsafe commands |

**Parameters:**
| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `low_battery_threshold` | float | `20.0` | Return home (%) |
| `critical_battery_threshold` | float | `10.0` | Force land (%) |
| `odom_timeout` | float | `1.0` | Odometry timeout (s) |
| `geofence_radius` | float | `50.0` | Max distance from home (m) |
| `geofence_height` | float | `30.0` | Max altitude (m) |

---

## Message & Service API

### DroneState.msg

```
std_msgs/Header header

# Flight state enum
uint8 IDLE = 0
uint8 ARMING = 1
uint8 ARMED = 2
uint8 TAKING_OFF = 3
uint8 HOVERING = 4
uint8 NAVIGATING = 5
uint8 RETURNING = 6
uint8 LANDING = 7
uint8 LANDED = 8
uint8 EMERGENCY = 9

uint8 state

# Position and velocity
geometry_msgs/Pose pose
geometry_msgs/Twist velocity

# System status
float32 battery_percent      # 0-100
bool connected_to_fc
bool odometry_valid
bool mapping_active

# Safety flags
bool emergency_stop
bool geofence_ok
bool low_battery
```

---

### MissionStatus.msg

```
std_msgs/Header header

# Mission state enum
uint8 IDLE = 0
uint8 PLANNING = 1
uint8 EXECUTING = 2
uint8 PAUSED = 3
uint8 COMPLETED = 4
uint8 ABORTED = 5
uint8 FAILED = 6

uint8 status

# Progress tracking
int32 current_waypoint_index
int32 total_waypoints
geometry_msgs/PoseStamped current_target
float32 distance_to_waypoint
float32 estimated_time_remaining
string error_message
```

---

### Waypoint.msg

```
# Position in local frame (meters)
geometry_msgs/Point position

# Orientation
float32 yaw                  # radians (NaN = don't care)

# Behavior
float32 hold_time            # seconds (0 = fly through)
float32 speed                # m/s (0 = use default)

# Waypoint type enum
uint8 NAVIGATE = 0
uint8 TAKEOFF = 1
uint8 LAND = 2
uint8 HOVER = 3

uint8 waypoint_type
```

---

### AddWaypoint.srv

```
# Request
drone_interfaces/Waypoint waypoint
---
# Response
bool success
string message
int32 waypoint_index
```

---

### ExecuteMission.srv

```
# Request
uint8 COMMAND_START = 0
uint8 COMMAND_PAUSE = 1
uint8 COMMAND_RESUME = 2
uint8 COMMAND_ABORT = 3
uint8 COMMAND_CLEAR = 4

uint8 command
---
# Response
bool success
string message
```

---

### SetMode.srv

```
# Request
string mode      # "arm", "disarm", "takeoff", "land", "offboard", "hold"
float32 param    # Optional (e.g., altitude for takeoff)
---
# Response
bool success
string message
```

---

## Topic Reference

### Complete Topic Map

```
┌─────────────────────────────────────────────────────────────────────────────────┐
│                              ROS2 TOPIC ARCHITECTURE                             │
├─────────────────────────────────────────────────────────────────────────────────┤
│                                                                                  │
│  CAMERA TOPICS (orbbec_camera)                                                  │
│  ├── /camera/color/image_raw         [sensor_msgs/Image]          @ 30 Hz      │
│  ├── /camera/depth/image_raw         [sensor_msgs/Image]          @ 30 Hz      │
│  ├── /camera/color/camera_info       [sensor_msgs/CameraInfo]     @ 30 Hz      │
│  ├── /camera/depth/camera_info       [sensor_msgs/CameraInfo]     @ 30 Hz      │
│  └── /camera/point_cloud             [sensor_msgs/PointCloud2]    @ 30 Hz      │
│                                                                                  │
│  SLAM TOPICS (orbslam3 + rtabmap)                                               │
│  ├── /odom                           [nav_msgs/Odometry]          @ 30 Hz      │
│  ├── /orbslam3/tracking_state        [std_msgs/Int32]             @ 30 Hz      │
│  ├── /rtabmap/cloud_map              [sensor_msgs/PointCloud2]    On demand    │
│  ├── /rtabmap/octomap_binary         [octomap_msgs/Octomap]       @ 1 Hz       │
│  └── /rtabmap/grid_map               [nav_msgs/OccupancyGrid]     @ 1 Hz       │
│                                                                                  │
│  AI PERCEPTION TOPICS (drone_perception_ai)                                     │
│  ├── /yolo/detections                [std_msgs/Float32MultiArray] @ 30 Hz      │
│  ├── /yolo/detection_image           [sensor_msgs/Image]          @ 30 Hz      │
│  ├── /obstacles/positions            [geometry_msgs/PoseArray]    @ 10 Hz      │
│  ├── /obstacles/markers              [visualization_msgs/MarkerArray]          │
│  ├── /obstacle_danger                [std_msgs/Bool]              @ 10 Hz      │
│  └── /threat_level                   [std_msgs/Float32]           @ 10 Hz      │
│                                                                                  │
│  NAVIGATION TOPICS (drone_navigation)                                           │
│  ├── /goal_pose                      [geometry_msgs/PoseStamped]  On demand    │
│  ├── /cmd_position                   [geometry_msgs/PoseStamped]  @ 10 Hz      │
│  ├── /cmd_yaw                        [std_msgs/Float32]           @ 10 Hz      │
│  ├── /planner_state                  [std_msgs/String]            @ 10 Hz      │
│  ├── /waypoint_reached               [std_msgs/Bool]              Event        │
│  ├── /closest_obstacle               [std_msgs/Float32]           @ 10 Hz      │
│  ├── /safe_direction                 [geometry_msgs/PoseStamped]  @ 10 Hz      │
│  └── /emergency_stop                 [std_msgs/Bool]              @ 10 Hz      │
│                                                                                  │
│  MISSION TOPICS (drone_mission)                                                 │
│  ├── /drone_state                    [drone_interfaces/DroneState]@ 1 Hz       │
│  ├── /mission_status                 [drone_interfaces/MissionStatus]          │
│  ├── /mission_path                   [nav_msgs/Path]              On update    │
│  ├── /drone_command                  [std_msgs/String]            On demand    │
│  └── /safety_warning                 [std_msgs/String]            Event        │
│                                                                                  │
│  MAVROS TOPICS                                                                   │
│  ├── /mavros/state                   [mavros_msgs/State]          @ 1 Hz       │
│  ├── /mavros/local_position/pose     [geometry_msgs/PoseStamped]  @ 30 Hz      │
│  ├── /mavros/setpoint_position/local [geometry_msgs/PoseStamped]  @ 20 Hz      │
│  ├── /mavros/battery                 [sensor_msgs/BatteryState]   @ 1 Hz       │
│  └── /mavros/imu/data                [sensor_msgs/Imu]            @ 200 Hz     │
│                                                                                  │
└─────────────────────────────────────────────────────────────────────────────────┘
```

---

## TF Tree

### Transform Hierarchy

```
                                    world
                                      │
                                      │ (static - identity)
                                      ▼
                                     map
                                      │
                                      │ (rtabmap - map→odom correction)
                                      ▼
                                     odom
                                      │
                                      │ (orbslam3 - visual odometry)
                                      ▼
                                  base_link
                                      │
                       ┌──────────────┴──────────────┐
                       │                             │
              (camera_joint)                  (imu_link - optional)
                       │
                       ▼
                  camera_link
                       │
              (optical_joint)
                       ▼
            camera_color_optical_frame
                       │
              (depth alignment)
                       ▼
            camera_depth_optical_frame
```

### Frame Definitions

| Frame | Parent | Publisher | Description |
|-------|--------|-----------|-------------|
| `world` | - | Static | World origin |
| `map` | `world` | `rtabmap` | Map frame (loop closure corrected) |
| `odom` | `map` | `rtabmap` | Odometry frame |
| `base_link` | `odom` | `orbslam3` | Drone body frame |
| `camera_link` | `base_link` | `robot_state_publisher` | Camera mount |
| `camera_color_optical_frame` | `camera_link` | `orbbec_camera` | RGB optical |

| `camera_color_optical_frame` | `camera_link` | `orbbec_camera` | RGB optical |
| `camera_depth_optical_frame` | `camera_link` | `orbbec_camera` | Depth optical |

**Note on Coordinate Conventions:**
- **Drone Body (`base_link`)**: Follows REP-103 (X=Forward, Y=Left, Z=Up).
- **Camera Optical**: Follows Computer Vision standard (Z=Forward, X=Right, Y=Down).
- **RViz Consequence**: You will see the Red axis of the drone body aligned with the Blue axis of the camera optical frame. This is **correct** and expected behavior.


---

## Configuration Reference

### ORB-SLAM3 Configuration

**File:** `src/orbslam3_ros2/config/rgb-d/Orbbec_Gemini2_Performance.yaml`

| Parameter | Value | Description |
|-----------|-------|-------------|
| `Camera.width` | 640 | Image width |
| `Camera.height` | 400 | Image height |
| `Camera.fps` | 30 | Frame rate |
| `Camera1.fx` | 302.68 | Focal length X |
| `Camera1.fy` | 303.76 | Focal length Y |
| `Camera1.cx` | 317.69 | Principal point X |
| `Camera1.cy` | 195.80 | Principal point Y |
| `ORBextractor.nFeatures` | 1000 | Features per frame |
| `RGBD.DepthMapFactor` | 1000.0 | Depth scale (mm→m) |

### AI Perception Configuration

**File:** `src/drone_perception_ai/config/perception.yaml`

| Section | Parameter | Value | Description |
|---------|-----------|-------|-------------|
| **Model** | `path` | `yolov8n.pt` | YOLOv8 nano model |
| **Model** | `device` | `cuda` | GPU acceleration |
| **Detection** | `confidence_threshold` | 0.5 | Min detection score |
| **Depth** | `danger_distance` | 1.0 m | Emergency zone |
| **Depth** | `warning_distance` | 2.0 m | Caution zone |
| **Tracking** | `max_track_age` | 1.0 s | Track timeout |
| **Tracking** | `min_hits` | 3 | Confirm threshold |
| **Camera** | `fx, fy` | 380.0 | Focal length |
| **Camera** | `cx, cy` | 320, 200 | Principal point |

---

## Launch System

### full_system.launch.py

**Location:** `src/drone_bringup/launch/full_system.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `env` | `laptop` | Environment: `laptop` (USB) or `jetson` (UART) |
| `rviz` | `true` | Launch RViz visualization |
| `mavros` | `true` | Launch MAVROS for PX4 |
| `ai_perception` | `true` | Launch YOLO AI perception |
| `slam` | `true` | Launch ORB-SLAM3 and RTAB-Map |

**Launch Groups:**

| Group | Nodes |
|-------|-------|
| Perception | `orbbec_camera`, `orbslam3`, `rtabmap`, `point_cloud_xyzrgb` |
| AI Perception | `yolo_detector`, `depth_fusion`, `obstacle_tracker` |
| Navigation | `unified_planner`, `position_controller`, `recovery_behaviors`, `collision_monitor` |
| Mission | `state_machine`, `waypoint_manager`, `safety_monitor` |
| Control | `mavros` |
| Visualization | `rviz2` |

### system.launch.py (SLAM Only)

**Location:** `src/orbslam3_ros2/launch/system.launch.py`

| Argument | Default | Description |
|----------|---------|-------------|
| `orbslam_viz` | `false` | ORB-SLAM3 Pangolin viewer |
| `rtabmap_viz` | `false` | RTAB-Map visualizer |
| `rviz` | `true` | RViz visualization |
| `mapping` | `true` | Enable RTAB-Map mapping |

---

## Hardware Configuration

### Drone Specifications

| Component | Model | Specifications |
|-----------|-------|----------------|
| **Frame** | Holybro S500 V2 | 500mm wheelbase, 480g frame |
| **Flight Controller** | Pixhawk (PX4) | FMUv5/v6, STM32F7/H7 |
| **Companion Computer** | Jetson Orin NX 16GB | 100 TOPS AI, 8-core ARM |
| **Depth Camera** | Orbbec Gemini 2L | 640x400 @ 30fps, 0.2-10m |
| **Battery** | 4S LiPo | 5000-6000mAh recommended |
| **Motors** | 2212-2216 | With 9-10" propellers |

### Connection Diagram

```
┌─────────────────────────────────────────────────────────────────┐
│                      HARDWARE CONNECTIONS                        │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   ┌─────────────────┐                    ┌─────────────────┐    │
│   │  Orbbec Gemini  │───── USB 3.0 ─────▶│   Jetson Orin   │    │
│   │      2L         │                    │       NX        │    │
│   └─────────────────┘                    └────────┬────────┘    │
│                                                   │              │
│                                          UART (TELEM2)           │
│                                           921600 baud            │
│                                                   │              │
│                                                   ▼              │
│                                          ┌─────────────────┐    │
│                                          │    Pixhawk      │    │
│                                          │      PX4        │    │
│                                          └────────┬────────┘    │
│                                                   │              │
│                                              PWM (x4)            │
│                                                   │              │
│                           ┌───────────────────────┼───────────┐ │
│                           ▼           ▼           ▼           ▼ │
│                       ┌──────┐    ┌──────┐    ┌──────┐    ┌──────┐
│                       │Motor1│    │Motor2│    │Motor3│    │Motor4│
│                       └──────┘    └──────┘    └──────┘    └──────┘
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

### MAVROS Connection Configuration

| Environment | FCU URL | Baud Rate |
|-------------|---------|-----------|
| Laptop (USB) | `serial:///dev/ttyACM0` | 57600 |
| Jetson (UART) | `serial:///dev/ttyTHS1` | 921600 |

---

## Dependencies

### System Dependencies

```bash
# ROS2 packages
sudo apt install \
  ros-humble-rtabmap-ros \
  ros-humble-octomap \
  ros-humble-octomap-msgs \
  ros-humble-mavros \
  ros-humble-mavros-extras \
  ros-humble-cv-bridge \
  ros-humble-image-transport \
  ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs

# Python packages
pip3 install \
  ultralytics \
  opencv-python \
  numpy \
  scipy
```

### Build Dependencies

| Package | Dependency | Notes |
|---------|------------|-------|
| `orbslam3` | ORB-SLAM3 library | Must be built separately |
| `orbslam3` | Pangolin | Visualization library |
| `orbslam3` | OpenCV 4.5.4+ | Required version |
| `orbbec_camera` | OrbbecSDK | Camera driver |

### Package Dependencies Graph

```
drone_bringup
├── orbslam3
│   └── orbbec_camera
├── rtabmap_slam
├── drone_navigation
│   ├── drone_interfaces
│   └── mavros_msgs
├── drone_mission
│   ├── drone_interfaces
│   └── mavros_msgs
├── drone_perception_ai
│   └── cv_bridge
└── mavros
```

---

## Safety & Operational Limits

### Hard Limits

| Parameter | Value | Enforcement |
|-----------|-------|-------------|
| **Max Velocity** | 0.5 m/s | position_controller |
| **Max Acceleration** | 0.25 m/s² | position_controller |
| **Emergency Stop Distance** | 0.5 m | collision_monitor |
| **Geofence Radius** | 50 m | safety_monitor |
| **Geofence Height** | 30 m | safety_monitor |
| **Critical Battery** | 10% | safety_monitor (force land) |
| **Low Battery** | 20% | safety_monitor (return home) |

### Camera Specifications

| Parameter | Value | Notes |
|-----------|-------|-------|
| **Depth Range** | 0.2 - 10.0 m | Gemini 2L specification |
| **Resolution** | 640 × 400 | RGB and Depth |
| **Frame Rate** | 30 Hz | Both streams |
| **FOV (Horizontal)** | ~70° | Approximately |

### Safety Features

| Feature | Node | Behavior |
|---------|------|----------|
| **Emergency Stop** | `collision_monitor` | Halt on obstacle < 0.5m |
| **Battery Failsafe** | `safety_monitor` | Auto-land at 10% |
| **Geofence** | `safety_monitor` | Emergency at boundary |
| **Odometry Timeout** | `safety_monitor` | Emergency if no odom > 1s |
| **Recovery Behaviors** | `recovery_behaviors` | Backup, rotate, ascend |

---

## Troubleshooting

### Common Issues

#### No Odometry Output

**Symptoms:** `/odom` topic not publishing, drone won't navigate

**Solutions:**
1. Check camera is publishing: `ros2 topic hz /camera/color/image_raw`
2. Verify ORB-SLAM3 tracking: Check Pangolin window (if enabled)
3. Ensure adequate lighting and texture in environment
4. Check camera calibration file matches actual camera

#### MAVROS Not Connecting

**Symptoms:** `/mavros/state` shows `connected: false`

**Solutions:**
1. Verify serial port: `ls /dev/ttyACM*` or `ls /dev/ttyTHS*`
2. Check baud rate matches PX4 configuration
3. Verify PX4 is configured for MAVLink on TELEM2
4. Check permissions: `sudo chmod 666 /dev/ttyACM0`

#### AI Detection Not Working

**Symptoms:** No detections published, YOLO errors

**Solutions:**
1. Verify CUDA is available: `python3 -c "import torch; print(torch.cuda.is_available())"`
2. Check YOLOv8 model exists: `ls ~/drone_ws/yolov8n.pt`
3. Install ultralytics: `pip3 install ultralytics`

#### Drone Not Moving

**Symptoms:** Goals received but no movement

**Solutions:**
1. Check MAVROS mode: Must be in OFFBOARD
2. Verify arming status: `ros2 topic echo /mavros/state`
3. Check setpoints publishing: `ros2 topic hz /mavros/setpoint_position/local`
4. Ensure safety checks pass: Check `/emergency_stop`

#### "Landing..." Log Spam
**Symptoms:** State machine repeatedly prints "Landing..." every 0.5s.
**Cause:** `safety_monitor` publishing "land" command on every loop when battery is low.
**Solution:** Logic update in `safety_monitor_node.py` (v1.1) now throttles commands, publishing only on state transitions.


### Diagnostic Commands

```bash
# Check all nodes are running
ros2 node list

# Monitor odometry rate
ros2 topic hz /odom

# Check emergency stop status
ros2 topic echo /emergency_stop

# View planner state
ros2 topic echo /planner_state

# Check closest obstacle
ros2 topic echo /closest_obstacle

# Monitor MAVROS state
ros2 topic echo /mavros/state

# Check TF tree
ros2 run tf2_tools view_frames
```

---

## Development Guide

### Building the Workspace

```bash
cd ~/drone_ws
colcon build --symlink-install

# Build specific package
colcon build --packages-select drone_navigation

# Clean build
rm -rf build install log
colcon build --symlink-install
```

### Running Tests

```bash
# Run all tests
colcon test

# Run specific package tests
colcon test --packages-select drone_navigation

# View test results
colcon test-result --verbose
```

### Adding a New Node

1. Create Python script in `scripts/` directory
2. Add to `CMakeLists.txt`:
   ```cmake
   install(PROGRAMS
     scripts/your_node.py
     DESTINATION lib/${PROJECT_NAME}
   )
   ```
3. Add to launch file if needed
4. Rebuild: `colcon build --packages-select <package_name>`

### Code Style

- Python: PEP 8, type hints encouraged
- Docstrings for all public functions
- Node parameters for all tunable values

---

## Version History

| Version | Date | Changes |
|---------|------|---------|
| 2.0.0 | 2026-01-08 | Industrial-grade documentation overhaul |
| 1.0.0 | 2026-01-07 | Initial documentation |

---

*S500 Drone 3D Navigation System - Industrial Documentation v2.0.0*
