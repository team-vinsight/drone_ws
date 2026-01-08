# drone_navigation

> Navigation layer for autonomous drone - global/local planners and collision avoidance

## Overview

This package implements the navigation stack for the S500 drone, featuring:
- **Unified Planner** - Look-Then-Move state machine for forward-facing camera
- **Position Controller** - MAVROS setpoint interface
- **Collision Monitor** - Real-time depth-based collision detection
- **Recovery Behaviors** - Stuck detection and recovery strategies

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                      NAVIGATION LAYER                            │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   ┌─────────────────┐    ┌─────────────────┐                   │
│   │ Unified Planner │◄───│ Collision       │                   │
│   │ (Path Planning) │    │ Monitor         │                   │
│   └────────┬────────┘    └─────────────────┘                   │
│            │                      ▲                              │
│            │                      │ /camera/depth               │
│            ▼                      │                              │
│   ┌─────────────────┐    ┌─────────────────┐                   │
│   │   Position      │    │    Recovery     │                   │
│   │   Controller    │    │    Behaviors    │                   │
│   └────────┬────────┘    └─────────────────┘                   │
│            │                                                     │
│            ▼                                                     │
│     /mavros/setpoint_position/local                             │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

## Contents

```
drone_navigation/
├── CMakeLists.txt
├── package.xml
├── drone_navigation/
│   └── __init__.py
└── scripts/
    ├── unified_planner_node.py       # Main navigation FSM
    ├── position_controller_node.py   # MAVROS interface
    ├── collision_monitor_node.py     # Safety collision detection
    ├── recovery_behaviors_node.py    # Stuck recovery
    ├── global_planner_node.py        # A* planning (optional)
    ├── local_planner_node.py         # DWA planning (optional)
    └── simple_planner_node.py        # Direct point-to-point
```

---

## Nodes

### unified_planner_node (Primary)

Look-Then-Move navigation designed for forward-facing camera constraints.

**State Machine:**
```
IDLE → ROTATING_TO_WAYPOINT → CHECKING_PATH → MOVING_FORWARD → IDLE
                                    ↓
                            AVOIDING_OBSTACLE
                                    ↓
                            WAITING_FOR_CLEAR
                                    ↓
                               RECOVERY
```

**Algorithm:**
1. **ROTATE** - Turn to face the target waypoint
2. **CHECK** - Verify forward path is clear using depth data
3. **MOVE** - Advance toward waypoint while monitoring obstacles
4. **AVOID** - If obstacle detected, find alternate direction
5. **RECOVER** - If stuck, execute recovery behaviors

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/goal_pose` | `geometry_msgs/PoseStamped` | Navigation goal |
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth for clearance |
| `/threat_level` | `std_msgs/Float32` | AI threat assessment |
| `/obstacle_danger` | `std_msgs/Bool` | Danger zone alert |
| `/emergency_stop` | `std_msgs/Bool` | Emergency halt |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_position` | `geometry_msgs/PoseStamped` | Position command |
| `/cmd_yaw` | `std_msgs/Float32` | Yaw command (degrees) |
| `/planner_state` | `std_msgs/String` | Current FSM state |
| `/waypoint_reached` | `std_msgs/Bool` | Goal completion |
| `/planner_markers` | `visualization_msgs/MarkerArray` | RViz debug |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_velocity` | float | 0.5 | Maximum speed (m/s) |
| `min_velocity` | float | 0.1 | Minimum speed (m/s) |
| `yaw_tolerance` | float | 10.0 | Yaw alignment threshold (°) |
| `yaw_rate` | float | 0.3 | Rotation rate (rad/s) |
| `waypoint_tolerance` | float | 0.5 | Goal reached threshold (m) |
| `danger_distance` | float | 1.0 | Emergency stop zone (m) |
| `warning_distance` | float | 2.0 | Slow down zone (m) |
| `control_rate` | float | 10.0 | Control loop rate (Hz) |

---

### position_controller_node

Interface between planner and MAVROS for setpoint generation.

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/cmd_position` | `geometry_msgs/PoseStamped` | Target position |
| `/cmd_yaw` | `std_msgs/Float32` | Target yaw (degrees) |
| `/emergency_stop` | `std_msgs/Bool` | Emergency flag |
| `/mavros/state` | `mavros_msgs/State` | FCU state |

**Publications:**

| Topic | Type | Rate | Description |
|-------|------|------|-------------|
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | 20 Hz | Setpoints |
| `/waypoint_reached` | `std_msgs/Bool` | Event | Goal completion |

**Services Provided:**

| Service | Description |
|---------|-------------|
| (async) Arm drone | Via `/mavros/cmd/arming` |
| (async) Set offboard | Via `/mavros/set_mode` |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `max_velocity` | float | 0.5 | Max velocity (m/s) |
| `max_acceleration` | float | 0.25 | Max acceleration (m/s²) |
| `position_tolerance` | float | 0.1 | Position error threshold (m) |
| `yaw_tolerance` | float | 0.1 | Yaw error threshold (rad) |
| `setpoint_rate` | float | 20.0 | Publish rate (Hz) |

---

### collision_monitor_node

Real-time collision detection using depth camera.

**Algorithm:**
1. Analyze central region of depth image (forward-facing)
2. Calculate 5th percentile depth (closest obstacles)
3. Trigger emergency stop if below threshold
4. Compute safe escape direction when needed

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/camera/depth/image_raw` | `sensor_msgs/Image` | Depth data |
| `/odom` | `nav_msgs/Odometry` | Current pose |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/emergency_stop` | `std_msgs/Bool` | Halt signal |
| `/closest_obstacle` | `std_msgs/Float32` | Distance (m) |
| `/safe_direction` | `geometry_msgs/PoseStamped` | Escape direction |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `min_distance` | float | 0.5 | Emergency stop (m) |
| `warning_distance` | float | 1.5 | Slow down (m) |
| `check_rate` | float | 10.0 | Monitor rate (Hz) |
| `fov_horizontal` | float | 1.22 | Camera FOV (rad) |

---

### recovery_behaviors_node

Handles stuck situations with recovery strategies.

**Recovery Sequence:**
1. **BACKUP** - Move backwards slowly
2. **ROTATE** - Turn to find clear direction  
3. **ASCEND** - Climb to avoid low obstacles
4. **RETURN_TO_SAFE** - Go to last known good position

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current pose |
| `/is_stuck` | `std_msgs/Bool` | Stuck notification |
| `/path_valid` | `std_msgs/Bool` | Path status |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_position` | `geometry_msgs/PoseStamped` | Recovery commands |
| `/recovery_status` | `std_msgs/String` | Current behavior |
| `/recovery_active` | `std_msgs/Bool` | Recovery in progress |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `backup_distance` | float | 0.5 | Backup amount (m) |
| `backup_speed` | float | 0.2 | Backup speed (m/s) |
| `ascend_height` | float | 0.5 | Climb amount (m) |
| `max_recovery_attempts` | int | 3 | Before operator alert |
| `safe_position_interval` | float | 5.0 | Recording interval (s) |

---

## Usage

### Launch with Full System

```bash
ros2 launch drone_bringup full_system.launch.py
```

### Individual Nodes

```bash
# Unified planner (main navigation)
ros2 run drone_navigation unified_planner_node.py

# Position controller
ros2 run drone_navigation position_controller_node.py

# Collision monitor
ros2 run drone_navigation collision_monitor_node.py

# Recovery behaviors
ros2 run drone_navigation recovery_behaviors_node.py
```

### Sending Navigation Goals

```bash
# Via RViz 2D Goal Pose tool (publishes to /goal_pose)

# Via command line
ros2 topic pub /goal_pose geometry_msgs/PoseStamped "{
  header: {frame_id: 'odom'},
  pose: {
    position: {x: 2.0, y: 1.0, z: 1.5},
    orientation: {w: 1.0}
  }
}"
```

### Monitoring Navigation State

```bash
# Current planner state
ros2 topic echo /planner_state

# Closest obstacle distance
ros2 topic echo /closest_obstacle

# Emergency stop status
ros2 topic echo /emergency_stop
```

---

## Look-Then-Move Algorithm

The unified planner uses a Look-Then-Move approach optimized for forward-facing cameras:

```
┌─────────────────────────────────────────────────────────────────┐
│                    LOOK-THEN-MOVE NAVIGATION                     │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   1. ROTATE TO FACE TARGET                                      │
│      ┌─────┐                    ┌─────┐                         │
│      │ 🤖  │ ────────────────► │  🎯  │   Waypoint             │
│      │ ↻   │                    └─────┘                         │
│      └─────┘                                                     │
│      Turn until yaw error < 10°                                 │
│                                                                  │
│   2. CHECK FORWARD PATH                                         │
│      ┌─────┐   [depth scan]                                     │
│      │ 🤖→ │ ════════════════►                                 │
│      └─────┘                                                     │
│      Analyze depth image for obstacles                          │
│                                                                  │
│   3. MOVE FORWARD                                               │
│      ┌─────┐                    ┌─────┐                         │
│      │     │ ──────────────────►│  🎯  │                        │
│      └─────┘                    └─────┘                         │
│      Advance while monitoring depth                             │
│                                                                  │
│   4. REPEAT UNTIL GOAL REACHED                                  │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

---

## Dependencies

- `rclcpp` / `rclpy`
- `std_msgs`
- `geometry_msgs`
- `nav_msgs`
- `sensor_msgs`
- `visualization_msgs`
- `tf2_ros`
- `tf2_geometry_msgs`
- `octomap_msgs`
- `drone_interfaces`
- `mavros_msgs`
