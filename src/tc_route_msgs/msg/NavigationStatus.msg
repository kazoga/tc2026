# Navigator's actual control decision; stream at the control timer rate.
# This is a report, not permission to move. The final mux and odometry are separate.
std_msgs/Header header
# tracking, obstacle_stop, target_reached, input_stale, waiting_input, road_blocked
string state
# input_stale: comma-separated stale input names, or follower_timeout.
# waiting_input: missing input, follower state, or manual_resume_required.
string reason
float32 commanded_linear_x
float32 commanded_angular_z
