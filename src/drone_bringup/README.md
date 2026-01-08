# drone_bringup

> System bringup package for the S500 Drone 3D Navigation System

## Overview

This package provides the master launch file that brings up all components of the autonomous drone system, including perception, navigation, mission control, and visualization.

## Contents

```
drone_bringup/
├── CMakeLists.txt
├── package.xml
└── launch/
    └── full_system.launch.py    # Master system launch
```

## Launch Files

### full_system.launch.py

Launches the complete autonomous drone system with all subsystems.

**Usage:**
```bash
# Development (Laptop with USB connection to Pixhawk)
ros2 launch drone_bringup full_system.launch.py

# Production (Jetson with UART connection to Pixhawk)
ros2 launch drone_bringup full_system.launch.py env:=jetson

# Testing without flight controller
ros2 launch drone_bringup full_system.launch.py mavros:=false

# Minimal visualization
ros2 launch drone_bringup full_system.launch.py rviz:=false ai_perception:=false
```

**Arguments:**

| Argument | Default | Options | Description |
|----------|---------|---------|-------------|
| `env` | `laptop` | `laptop`, `jetson` | Target environment |
| `rviz` | `true` | `true`, `false` | Enable RViz visualization |
| `mavros` | `true` | `true`, `false` | Enable MAVROS for PX4 |
| `ai_perception` | `true` | `true`, `false` | Enable YOLO AI perception |
| `slam` | `true` | `true`, `false` | Enable ORB-SLAM3 + RTAB-Map |

**Launched Components:**

| Category | Nodes |
|----------|-------|
| **Perception** | `orbbec_camera`, `orbslam3_rgbd`, `rtabmap`, `point_cloud_xyzrgb` |
| **AI Perception** | `yolo_detector`, `depth_fusion`, `obstacle_tracker` |
| **Navigation** | `unified_planner`, `position_controller`, `recovery_behaviors`, `collision_monitor` |
| **Mission** | `state_machine`, `waypoint_manager`, `safety_monitor` |
| **Control** | `mavros` |
| **Visualization** | `rviz2` |

## Dependencies

- `orbslam3`
- `orbbec_camera`
- `rtabmap_slam`
- `rtabmap_util`
- `drone_navigation`
- `drone_mission`
- `mavros`
- `rviz2`

## Environment Configurations

### Laptop (Development)
- MAVROS connects via USB: `/dev/ttyACM0` @ 57600 baud
- Full visualization enabled
- All debug outputs available

### Jetson (Production)  
- MAVROS connects via UART: `/dev/ttyTHS1` @ 921600 baud
- Optimized for embedded performance
- GPU acceleration for YOLO

## Quick Verification

After launching, verify the system is healthy:

```bash
# Check all nodes are running
ros2 node list | grep -E "(orbslam|planner|state_machine|mavros)"

# Verify odometry
ros2 topic hz /odom

# Check for emergency conditions
ros2 topic echo /emergency_stop --once
```

## Related Packages

- [drone_navigation](../drone_navigation/README.md) - Navigation stack
- [drone_mission](../drone_mission/README.md) - Mission management
- [drone_perception_ai](../drone_perception_ai/README.md) - AI perception
- [orbslam3](../orbslam3_ros2/README.md) - Visual SLAM
