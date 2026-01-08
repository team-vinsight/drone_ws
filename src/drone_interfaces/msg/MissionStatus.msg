# MissionStatus.msg
# Status of the current mission

std_msgs/Header header

# Mission state
uint8 IDLE = 0
uint8 PLANNING = 1
uint8 EXECUTING = 2
uint8 PAUSED = 3
uint8 COMPLETED = 4
uint8 ABORTED = 5
uint8 FAILED = 6

uint8 status

# Current waypoint index (0-based)
int32 current_waypoint_index

# Total waypoints in mission
int32 total_waypoints

# Current target pose
geometry_msgs/PoseStamped current_target

# Distance to current waypoint (meters)
float32 distance_to_waypoint

# Estimated time to completion (seconds)
float32 estimated_time_remaining

# Error message if failed
string error_message
