# drone_interfaces

> Custom ROS2 message and service definitions for the S500 Drone Navigation System

## Overview

This package defines the custom message and service types used for inter-node communication in the drone navigation stack. It provides standardized interfaces for drone state, mission status, and waypoint management.

## Contents

```
drone_interfaces/
├── CMakeLists.txt
├── package.xml
├── msg/
│   ├── DroneState.msg       # Current drone state
│   ├── MissionStatus.msg    # Mission execution status
│   └── Waypoint.msg         # Navigation waypoint
└── srv/
    ├── AddWaypoint.srv      # Add waypoint to queue
    ├── ExecuteMission.srv   # Control mission execution
    └── SetMode.srv          # Set flight mode
```

---

## Messages

### DroneState.msg

Comprehensive drone state information published by the state machine.

```python
# Header
std_msgs/Header header

# Flight state enumeration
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
bool connected_to_fc         # Flight controller connection
bool odometry_valid          # SLAM tracking OK
bool mapping_active          # RTAB-Map running

# Safety flags
bool emergency_stop          # Emergency halt active
bool geofence_ok            # Within geofence
bool low_battery            # Battery warning
```

**Usage Example:**
```python
from drone_interfaces.msg import DroneState

def state_callback(msg: DroneState):
    if msg.state == DroneState.NAVIGATING:
        print(f"Navigating at ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f})")
    if msg.low_battery:
        print(f"Low battery: {msg.battery_percent:.1f}%")
```

---

### MissionStatus.msg

Mission execution status and progress information.

```python
std_msgs/Header header

# Mission state enumeration
uint8 IDLE = 0
uint8 PLANNING = 1
uint8 EXECUTING = 2
uint8 PAUSED = 3
uint8 COMPLETED = 4
uint8 ABORTED = 5
uint8 FAILED = 6

uint8 status

# Progress
int32 current_waypoint_index    # 0-based index
int32 total_waypoints           # Total in queue
geometry_msgs/PoseStamped current_target
float32 distance_to_waypoint    # meters
float32 estimated_time_remaining # seconds
string error_message            # Error details if failed
```

**Usage Example:**
```python
from drone_interfaces.msg import MissionStatus

def status_callback(msg: MissionStatus):
    if msg.status == MissionStatus.EXECUTING:
        print(f"Waypoint {msg.current_waypoint_index + 1}/{msg.total_waypoints}")
        print(f"Distance: {msg.distance_to_waypoint:.2f}m, ETA: {msg.estimated_time_remaining:.1f}s")
```

---

### Waypoint.msg

Definition of a single navigation waypoint.

```python
# Position in local frame (meters)
geometry_msgs/Point position

# Yaw angle (radians, NaN = maintain current)
float32 yaw

# Behavior at waypoint
float32 hold_time    # seconds to hover (0 = fly through)
float32 speed        # m/s (0 = use default)

# Waypoint type enumeration
uint8 NAVIGATE = 0   # Standard navigation
uint8 TAKEOFF = 1    # Takeoff to altitude
uint8 LAND = 2       # Land at position
uint8 HOVER = 3      # Hover in place

uint8 waypoint_type
```

**Usage Example:**
```python
from drone_interfaces.msg import Waypoint
from geometry_msgs.msg import Point
import math

# Create a waypoint at (5, 3, 2) facing north
wp = Waypoint()
wp.position = Point(x=5.0, y=3.0, z=2.0)
wp.yaw = 0.0  # North (0 radians)
wp.hold_time = 2.0  # Hover for 2 seconds
wp.speed = 0.3  # Move at 0.3 m/s
wp.waypoint_type = Waypoint.NAVIGATE
```

---

## Services

### AddWaypoint.srv

Add a waypoint to the mission queue.

```python
# Request
drone_interfaces/Waypoint waypoint
---
# Response
bool success
string message
int32 waypoint_index    # Assigned queue index
```

**Usage Example:**
```python
from drone_interfaces.srv import AddWaypoint
from drone_interfaces.msg import Waypoint

client = node.create_client(AddWaypoint, '/add_waypoint')

request = AddWaypoint.Request()
request.waypoint = Waypoint()
request.waypoint.position.x = 5.0
request.waypoint.position.y = 3.0
request.waypoint.position.z = 2.0
request.waypoint.waypoint_type = Waypoint.NAVIGATE

future = client.call_async(request)
# Wait for response...
if future.result().success:
    print(f"Added waypoint at index {future.result().waypoint_index}")
```

---

### ExecuteMission.srv

Control mission execution state.

```python
# Request
uint8 COMMAND_START = 0    # Start mission
uint8 COMMAND_PAUSE = 1    # Pause at current position
uint8 COMMAND_RESUME = 2   # Resume from pause
uint8 COMMAND_ABORT = 3    # Abort and hold
uint8 COMMAND_CLEAR = 4    # Clear waypoint queue

uint8 command
---
# Response
bool success
string message
```

**Usage Example:**
```python
from drone_interfaces.srv import ExecuteMission

client = node.create_client(ExecuteMission, '/execute_mission')

# Start mission
request = ExecuteMission.Request()
request.command = ExecuteMission.Request.COMMAND_START
future = client.call_async(request)
```

---

### SetMode.srv

Set the drone flight mode.

```python
# Request
string mode      # "arm", "disarm", "takeoff", "land", "offboard", "hold"
float32 param    # Optional parameter (e.g., altitude for takeoff)
---
# Response
bool success
string message
```

**Usage Example:**
```python
from drone_interfaces.srv import SetMode

client = node.create_client(SetMode, '/set_mode')

# Takeoff to 2 meters
request = SetMode.Request()
request.mode = "takeoff"
request.param = 2.0  # Altitude in meters
future = client.call_async(request)
```

---

## Dependencies

- `std_msgs`
- `geometry_msgs`
- `builtin_interfaces`

## Building

```bash
cd ~/drone_ws
colcon build --packages-select drone_interfaces
source install/setup.bash
```

## Using in Other Packages

Add to your `package.xml`:
```xml
<depend>drone_interfaces</depend>
```

Add to your `CMakeLists.txt`:
```cmake
find_package(drone_interfaces REQUIRED)
ament_target_dependencies(your_node drone_interfaces)
```

Python import:
```python
from drone_interfaces.msg import DroneState, MissionStatus, Waypoint
from drone_interfaces.srv import AddWaypoint, ExecuteMission, SetMode
```
