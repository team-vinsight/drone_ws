# drone_mission

> Mission layer for autonomous drone operations - state machine and waypoint management

## Overview

This package implements the mission-level control for the drone navigation system, including:
- **Flight state management** - Idle, Arming, Takeoff, Navigate, Land
- **Waypoint queue processing** - Mission planning and execution
- **Safety monitoring** - Battery, geofence, and system health

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                       MISSION LAYER                              │
├─────────────────────────────────────────────────────────────────┤
│                                                                  │
│   ┌─────────────────┐    ┌─────────────────┐                   │
│   │  State Machine  │◄───│ Safety Monitor  │                   │
│   │  (Flight Phase) │    │ (Failsafe)      │                   │
│   └────────┬────────┘    └─────────────────┘                   │
│            │                                                     │
│            ▼                                                     │
│   ┌─────────────────┐                                           │
│   │Waypoint Manager │                                           │
│   │ (Mission Queue) │                                           │
│   └────────┬────────┘                                           │
│            │                                                     │
│            ▼                                                     │
│     To Navigation Layer (/goal_pose)                            │
│                                                                  │
└─────────────────────────────────────────────────────────────────┘
```

## Contents

```
drone_mission/
├── CMakeLists.txt
├── package.xml
├── drone_mission/
│   └── __init__.py
└── scripts/
    ├── state_machine_node.py      # Flight phase management
    ├── waypoint_manager_node.py   # Mission queue handling
    └── safety_monitor_node.py     # Failsafe monitoring
```

---

## Nodes

### state_machine_node

Manages drone flight phases and MAVROS mode transitions.

**State Machine:**
```
IDLE → ARMING → ARMED → TAKING_OFF → HOVERING → NAVIGATING → RETURNING → LANDING → LANDED
                                         ↓
                                     EMERGENCY
```

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/mavros/state` | `mavros_msgs/State` | FCU connection status |
| `/odom` | `nav_msgs/Odometry` | Current position |
| `/emergency_stop` | `std_msgs/Bool` | Emergency signal |
| `/waypoint_reached` | `std_msgs/Bool` | Navigation complete |
| `/drone_command` | `std_msgs/String` | High-level commands |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | Position setpoints |
| `/drone_state` | `drone_interfaces/DroneState` | Current state |

**Services Used:**

| Service | Description |
|---------|-------------|
| `/mavros/cmd/arming` | Arm/disarm the drone |
| `/mavros/set_mode` | Set flight mode (OFFBOARD) |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `takeoff_altitude` | float | 1.5 | Takeoff height (m) |
| `home_position_tolerance` | float | 0.5 | Home reached threshold (m) |

**Commands:**
The node accepts string commands on `/drone_command`:
- `arm` - Arm the motors
- `disarm` - Disarm the motors
- `takeoff` - Take off to configured altitude
- `land` - Land at current position
- `return` - Return to home position

---

### waypoint_manager_node

Manages waypoint queue for mission execution.

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Current position |
| `/waypoint_reached` | `std_msgs/Bool` | Waypoint completion |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/goal_pose` | `geometry_msgs/PoseStamped` | Current goal |
| `/mission_path` | `nav_msgs/Path` | Full mission path |
| `/mission_status` | `drone_interfaces/MissionStatus` | Mission progress |

**Services Provided:**

| Service | Type | Description |
|---------|------|-------------|
| `/add_waypoint` | `AddWaypoint` | Add waypoint to queue |
| `/execute_mission` | `ExecuteMission` | Start/pause/abort |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `default_altitude` | float | 1.5 | Default flight altitude (m) |
| `default_speed` | float | 0.5 | Default waypoint speed (m/s) |
| `waypoint_tolerance` | float | 0.3 | Waypoint reached distance (m) |

---

### safety_monitor_node

Monitors system health and triggers failsafes.

**Features:**
- **Throttled Commands**: Prevents log/network flooding by publishing failsafe commands (e.g., "land") only on state transitions.
- **Fail-safe Initialization**: Assumes critical state until valid data is received.
- **Multi-layered Safety**: Checks battery, geofence, odometry, and connection status.

**Subscriptions:**

| Topic | Type | Description |
|-------|------|-------------|
| `/odom` | `nav_msgs/Odometry` | Position for geofence |
| `/mavros/battery` | `sensor_msgs/BatteryState` | Battery level |
| `/mavros/state` | `mavros_msgs/State` | FCU connection |

**Publications:**

| Topic | Type | Description |
|-------|------|-------------|
| `/emergency_stop` | `std_msgs/Bool` | Emergency halt signal |
| `/safety_warning` | `std_msgs/String` | Warning messages |
| `/drone_command` | `std_msgs/String` | Failsafe commands |

**Parameters:**

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `low_battery_threshold` | float | 20.0 | RTH trigger (%) |
| `critical_battery_threshold` | float | 10.0 | Force land (%) |
| `odom_timeout` | float | 1.0 | Odometry timeout (s) |
| `geofence_radius` | float | 50.0 | Max distance from home (m) |
| `geofence_height` | float | 30.0 | Max altitude (m) |
| `check_rate` | float | 2.0 | Safety check rate (Hz) |

**Failsafe Actions:**

| Condition | Action |
|-----------|--------|
| Battery < 20% | Return to home |
| Battery < 10% | Force landing |
| Geofence breach | Emergency stop |
| Odometry timeout | Emergency stop |

---

## Usage

### Launch with Full System

```bash
ros2 launch drone_bringup full_system.launch.py
```

### Individual Nodes

```bash
# State machine
ros2 run drone_mission state_machine_node.py

# Waypoint manager  
ros2 run drone_mission waypoint_manager_node.py

# Safety monitor
ros2 run drone_mission safety_monitor_node.py
```

### Creating a Mission

```python
import rclpy
from rclpy.node import Node
from drone_interfaces.srv import AddWaypoint, ExecuteMission
from drone_interfaces.msg import Waypoint
from geometry_msgs.msg import Point

class MissionPlanner(Node):
    def __init__(self):
        super().__init__('mission_planner')
        self.add_wp_client = self.create_client(AddWaypoint, '/add_waypoint')
        self.exec_client = self.create_client(ExecuteMission, '/execute_mission')
    
    def add_waypoint(self, x, y, z):
        request = AddWaypoint.Request()
        request.waypoint.position = Point(x=x, y=y, z=z)
        request.waypoint.waypoint_type = Waypoint.NAVIGATE
        return self.add_wp_client.call_async(request)
    
    def start_mission(self):
        request = ExecuteMission.Request()
        request.command = ExecuteMission.Request.COMMAND_START
        return self.exec_client.call_async(request)

# Usage
planner = MissionPlanner()
planner.add_waypoint(2.0, 0.0, 1.5)
planner.add_waypoint(2.0, 2.0, 1.5)
planner.add_waypoint(0.0, 2.0, 1.5)
planner.start_mission()
```

---

## Dependencies

- `rclpy`
- `std_msgs`
- `geometry_msgs`
- `nav_msgs`
- `drone_interfaces`
- `mavros_msgs`
