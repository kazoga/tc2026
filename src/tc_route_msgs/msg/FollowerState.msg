# tc_route_msgs/msg/FollowerState.msg
# route_follower ノードが現在の追従状態を通知する。
# 状態・経路世代・有効目標を同一周期で通知する制御入力。
#
# 配信様式: stream (20 Hz, route_follower の control_rate_hz)
# 配信元: route_follower
# QoS例外: RELIABLE / VOLATILE / depth=10。状態遷移と目標を制御入力として配送する。
# キュー内の遅延はnavigatorの発行時刻検査で拒否する。

std_msgs/Header header

# 進捗情報
int32 route_version              # ルートバージョン番号
string state                     # FollowerStatus の名称
bool gpt_test_mode               # 通常回避1回失敗で最終回復へ進む試験設定。ノード再起動でfalse。
int32 active_waypoint_index      # 現在追従しているウェイポイントのインデックス
string active_waypoint_label     # 現在追従しているウェイポイントのラベル

# 距離情報
float32 active_target_distance_m  # 現在地とアクティブターゲットのユークリッド距離 [m]
float32 segment_length_m          # 直前ウェイポイントから現在ウェイポイントまでの距離 [m]

# 回避・滞留
int32 avoidance_attempt_count    # 現在ウェイポイントでの回避試行回数
string last_stagnation_reason    # 直近の滞留理由ラベル

# 障害物ヒント
bool front_blocked               # ObstacleAvoidanceHint の多数決による前方遮蔽判定
float32 front_clearance_m        # ObstacleAvoidanceHint から得た前方余裕距離 [m]
float32 left_offset_m            # ObstacleAvoidanceHint サンプルの左オフセット中央値 [m]
float32 right_offset_m           # ObstacleAvoidanceHint サンプルの右オフセット中央値 [m]

# 同じ周期・経路世代における障害物判断。空のclassは現在の判定対象がないことを表す。
string obstacle_class           # cone/pole/grass/fixed/robot/person/unknown
float32 obstacle_confidence     # モデルの自己申告。未取得は-1
string obstacle_rationale       # 分類の理由、または判定不能の理由
string obstacle_phase           # none/classifying/waiting/avoiding/retry_wait/sensor_wait/no_space/queue_hold/replanning/queue_rechecking/recovery_planning/recovery_plan_ready/recovery_wait/recovery_executing/recovery_local_wait/recovery_local_avoiding/recovery_returning
float32 obstacle_wait_remaining_sec  # 次の判断までの秒数。期限なし・対象外は-1
float32 obstacle_stop_elapsed_sec
bool obstacle_signal_queue

# 同一周期の状態・経路世代と対応する走行目標。
# target_validはRUNNING/AVOIDING/ALIGNING_STOPで目標を持つ場合だけtrue。
# ALIGNING_STOPは停止点の方位合わせであり、目標XYへ向かう並進は禁止。
# header.stampはheartbeatの発行時刻、target.header.stampは指令発行時刻。
bool target_valid
geometry_msgs/PoseStamped target
# followerが最後にmanual_start=Trueを受理したROS時刻。未受理は0。
builtin_interfaces/Time manual_start_stamp
