# Selected avoidance plan, not the available left/right clearance candidates.
# Each publisher owns its source and plan_id. Stream while a plan is known.
std_msgs/Header header
string source
string plan_id
# selected, active, completed, cancelled
string phase
# left or right; positive lateral_distance_m in metres.
string side
float32 lateral_distance_m
int32 route_version
int32 waypoint_index
# Left/right and lateral distance refer to the robot heading at plan selection.
