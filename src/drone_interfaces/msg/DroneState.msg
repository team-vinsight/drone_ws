# DroneState.msg
# Current state of the drone

std_msgs/Header header

# Flight state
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

# Position (in odom frame)
geometry_msgs/Pose pose

# Velocity
geometry_msgs/Twist velocity

# Battery percentage (0-100)
float32 battery_percent

# Connection status
bool connected_to_fc
bool odometry_valid
bool mapping_active

# Safety flags
bool emergency_stop
bool geofence_ok
bool low_battery
