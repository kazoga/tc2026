# Navigator's actual control decision; stream at the control timer rate.
# This is a report, not permission to move. The final mux and odometry are separate.
std_msgs/Header header
# tracking, obstacle_stop, target_reached, input_stale, waiting_input, road_blocked
string state
# For input_stale: comma-separated stale input names.
string reason
float32 commanded_linear_x
float32 commanded_angular_z
