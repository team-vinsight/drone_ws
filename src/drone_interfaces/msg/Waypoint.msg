# Waypoint.msg
# A single waypoint for drone navigation

# Position in local frame (meters)
geometry_msgs/Point position

# Yaw angle (radians, optional - NaN means don't care)
float32 yaw

# Hover time at waypoint (seconds, 0 = fly through)
float32 hold_time

# Speed to reach this waypoint (m/s, 0 = use default)
float32 speed

# Waypoint type
uint8 NAVIGATE = 0    # Normal navigation
uint8 TAKEOFF = 1     # Takeoff to this altitude
uint8 LAND = 2        # Land at this position
uint8 HOVER = 3       # Hover in place

uint8 waypoint_type
