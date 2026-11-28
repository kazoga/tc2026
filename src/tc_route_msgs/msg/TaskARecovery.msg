# 配信様式: latch（変更時配信）
# 配信元: route_manager /task_a_recovery
# QoS: RELIABLE / TRANSIENT_LOCAL / KEEP_LAST depth=1
# header.stampは状態変更の配信時刻。周期的なheartbeatではない。
std_msgs/Header header
bool enabled
bool available
uint32 route_version
string entry_label
int32 exit_index
string exit_label
# not_attempted / failed。新規走行で初期化する。
string outcome
# none / waiting_for_stop / ready / unconfirmed
string recovery_state
bool entered
bool past_exit
string reason
