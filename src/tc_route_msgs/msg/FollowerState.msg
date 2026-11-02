# tc_route_msgs/msg/FollowerState.msg
# route_follower ノードが現在の追従状態を通知する。
# 状態・経路世代・有効目標を同一周期で通知する制御入力。
#
# 配信様式: stream (20 Hz, route_follower の control_rate_hz)
# 配信元: route_follower
# QoS例外: RELIABLE / VOLATILE / depth=10。状態遷移と目標を制御入力として配送する。
# キュー内の遅延はnavigatorの発行時刻検査で拒否する。

std_msgs/Header header

int32 route_version
string state
int32 active_waypoint_index
string active_waypoint_label

float32 active_target_distance_m
float32 segment_length_m

int32 avoidance_attempt_count
string last_stagnation_reason

bool front_blocked
float32 front_clearance_m
float32 left_offset_m
float32 right_offset_m

# 同一周期の状態・経路世代と対応する走行目標。
# target_validはRUNNING/AVOIDINGで目標を持つ場合だけtrue。
# header.stampはheartbeatの発行時刻、target.header.stampは指令発行時刻。
bool target_valid
geometry_msgs/PoseStamped target
# followerが最後にmanual_start=Trueを受理したROS時刻。未受理は0。
builtin_interfaces/Time manual_start_stamp
