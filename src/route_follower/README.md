# route_follower パッケージ README

## 概要
`route_follower` は `route_manager` から配信される `/active_route` を追従し、
現在の状態・経路世代・走行目標を `/follower_state` にまとめて配信する経路追従ノードです。ROS 2
ラッパ層 (`route_follower_node.py`) とロジック中核 (`follower_core.py`) を分離し、滞留検知と
`/report_stuck` サービス呼び出しを統合しています。

## 主な機能
- `/active_route` 受信時に `FollowerCore` へ適用。通常ルートは `start_immediately` に従い、`require_manual_start=true` は新しい開始入力を待つ。
- `/localization/pose_enu`・`/obstacle_avoidance_hint`・`/sig_recog`・`/manual_start` を購読し、追従状態や滞留判定に利用。
- `FollowerCore.tick()` の結果を `/active_target` と `/follower_state` へ出力し、滞留統計も Publish。
- 滞留検知時に `/report_stuck` を呼び出し、`decision_code` や `offset_hint` を反映して走行継続・スキップ・失敗を判定。
- `/follower_state` を制御周期で配信し、`/active_target` は表示用の目標として `resend_interval_sec` ごとに再送。

## 起動方法
```bash
ros2 launch route_follower route_follower.launch.py \
  arrival_threshold:=0.6 \
  control_rate_hz:=20.0 \
  resend_interval_sec:=1.0 \
  start_immediately:=true \
  target_frame:=map
```

- launch 引数はノードパラメータへそのまま反映される。
- `param_file` で YAML (`params/default.yaml`) を差し替えることも可能。

## 外部インタフェース
### 購読トピック
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/active_route` | `tc_route_msgs/Route` | 追従対象ルート。`Route.version` と `start_index` を `FollowerCore` に転送。 | RELIABLE / TRANSIENT_LOCAL |
| `/localization/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | 現在姿勢。2D yaw を算出して `FollowerCore` へ投入。 | RELIABLE / VOLATILE |
| `/obstacle_avoidance_hint` | `tc_route_msgs/ObstacleAvoidanceHint` | 障害物回避ヒント。最新値を統計化し滞留判定に利用。 | BEST_EFFORT / VOLATILE |
| `/road_blocked` | `std_msgs/Bool` | 道路封鎖入力。Coreで最新状態を保持する。 | RELIABLE / VOLATILE |
| `/manual_start` | `std_msgs/Bool` | TRUE 受信で開始・停止点からの再開を要求。FALSE は開始入力の解除であり、走行停止ではない。 | RELIABLE / VOLATILE |
| `/sig_recog` | `std_msgs/Int32` | 信号認識結果（1=GO, 2=NOGO 等）。 | RELIABLE / VOLATILE |

### 配信トピック
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/avoidance_status` | `tc_route_msgs/AvoidanceStatus` | 採用した局所回避のID、開始時のロボット正面を基準とする左右・横移動距離、active/completed/cancelled。制御周期で配信し、音声案内に使用。 | RELIABLE / VOLATILE |
| `/active_target` | `geometry_msgs/PoseStamped` | 表示・互換用のターゲット Pose。`target_frame` を frame_id に設定。単独では走行を許可しない。 | RELIABLE / VOLATILE |
| `/recog_flag` | `std_msgs/Int32` | 信号認識の実行制御。 | RELIABLE / VOLATILE |
| `/follower_state` | `tc_route_msgs/FollowerState` | 状態・route_version・有効な目標・開始入力の受信時刻・滞留統計を制御周期で配信。 | RELIABLE / VOLATILE |

`/follower_state.header.stamp` は各周期の発行時刻で、navigator が通信の鮮度を確認する。
`target_valid` は `RUNNING` または `AVOIDING` で、同じ周期に目標がある場合だけ true となる。
`target` はその目標の PoseStamped で、状態・経路世代と同一メッセージ内で対応する。
その他の状態や目標がない周期では `target_valid=false`、`target` は初期値とする。

`target.header.stamp` は指令の発行時刻であり、同じ目標の再送では更新しない。
経路世代・ウェイポイント・位置の変更、または新しい `manual_start=true` の受信により更新する。
`manual_start_stamp` は follower が最後に true を受信した ROS 時刻を保持する。初期値は0で、false では変更しない。
これらにより navigator は通信の復帰と利用者の新しい開始操作を区別する。

### サービスクライアント
| 名称 | 型 | 説明 |
|------|----|------|
| `/report_stuck` | `tc_route_msgs/srv/ReportStuck` | 滞留判定時に呼び出し。現在 index やオフセット履歴を送信し、再計画方針を受け取る。 |

## パラメータ
| 名称 | 型 | 既定値 | 概要 |
|------|----|--------|------|
| `arrival_threshold` | double | `0.6` | Waypoint 到達判定距離[m]。 |
| `control_rate_hz` | double | `20.0` | `FollowerCore.tick()` を呼ぶ周期[Hz]。0 以下の場合は 20Hz に補正。 |
| `resend_interval_sec` | double | `1.0` | `/active_target` 再送周期[s]。内部で `republish_target_hz = 1.0 / resend_interval_sec` を設定。 |
| `start_immediately` | bool | `false` | 通常ルート受信後に自動で RUNNING へ遷移するか。`require_manual_start=true` のルートには適用しない。 |
| `target_frame` | string | `"map"` | Publish する Pose の frame_id。 |
| `avoid_back_offset_m` | double | ノード単独 `0.5`、同梱YAML `0.75` | 回避の起点を現在姿勢から後方へずらす距離[m]。0以上の有限値。YAMLで指定する。 |

Coreの回避幅は `avoid_min_offset_m=0.35`、`avoid_max_offset_m=5.0`、
前進距離は `avoid_forward_clearance_m=2.0` が既定で、この3値はROSパラメータとして公開しない。
幾何設定は有限・非負、最低幅は全体上限以下、前進距離は正であることを検査する。
不正な `avoid_back_offset_m` は起動時に拒否する。設定を訂正して再起動する。

## 状態管理・処理フロー
### Follower 状態遷移
`FollowerCore` は以下の状態を持ち、`/follower_state.state` に文字列として出力します。

| 状態 | 説明 |
|------|------|
| `IDLE` | ルート未適用、または明示開始待ち。`start_immediately=false` および `require_manual_start=true` は新しいmanual_startを待つ。 |
| `RUNNING` | 通常追従中。 |
| `WAITING_STOP` | 停止属性のある点に到達して待機。manual_startで再開し、信号停止はsig_recog=1でも再開。 |
| `STAGNATION_DETECTED` | 滞留を検知し、局所回避や待機準備を実施。 |
| `AVOIDING` | 回避サブゴール（横オフセットなど）を実行中。 |
| `WAITING_REROUTE` | `/report_stuck` 応答待ち。サービス結果に応じて再開または失敗判定。 |
| `FINISHED` | 最終 Waypoint へ到達。 |
| `ERROR` | frame_id 不一致など致命的エラー。 |

### `/report_stuck` 呼び出しフロー
1. `FollowerCore` が滞留を検知すると `WAITING_REROUTE` に遷移し、ノード側で `/report_stuck` を非同期呼び出しする。
2. リクエストには `route_version`・`current_index`・`current_wp_label`・現在 Pose・ヒント統計などを含める。
3. 応答が `DECISION_REPLAN` や `DECISION_SKIP` の場合は `offset_hint` や skip 指示を `FollowerCore` に反映する。
4. `DECISION_FAILED` の場合は `notify_reroute_failed()` を呼び出し `ERROR` へ遷移してオペレータ介入を要求する。

## 動作確認手順
1. `route_manager` を起動し、`/active_route` と `/report_stuck` が利用可能な状態にする。
2. 本ノードを起動後、`ros2 topic echo /follower_state` で状態遷移を監視する。
3. `/manual_start` に `std_msgs/Bool data:true` を Publish し、`WAITING_STOP` から再開できることを確認する。
4. `/report_stuck` を `ros2 service call` 等で模擬し、`decision_code` に応じたログと状態変化を確認する。

## デバッグのヒント
- `/active_route` の `header.frame_id` が `target_frame` と異なる場合は `ERROR` へ遷移する。空文字は自動補完される。
- `/obstacle_avoidance_hint` が届かない場合は滞留判定統計が十分に貯まらず、`front_blocked_majority` が False のままになる。
- `/report_stuck` が利用できない状態で滞留するとリトライ待ちとなり、ログに "not ready" が出力される。サービス起動順を確認する。


## 停止・回避の制約

WAITING_STOPやFINISHEDは位置・状態の判定であり、実測速度ゼロの確認結果ではありません。
非走行状態では `target_valid=false` を配信し、navigator は保持目標と制御積分を破棄してゼロ指令を出力します。
通信途絶も navigator の期限監視で目標を失効させ、通信の復帰だけでは再始動しません。
利用者は状態通知の復帰を確認してから、新しい `manual_start=true` で再開します。
ERROR・FINISHED は開始入力だけでRUNNINGへ戻らないため、手動モードで停止を確認し、
開始点を設定して `require_manual_start=true` の新しい経路を適用してから開始します。
manual_start=falseは走行停止ではありません。車輪停止と制動距離は実機での確認が必要です。

`tests/test_target_state_publish.py` は状態・世代・目標の対応、非走行状態での目標失効、
heartbeatと指令時刻の分離、開始入力の受信確認と同じ目標の再発行を模擬入力で確認します。

左右それぞれの回避横幅は `min(Waypoint許容幅, 全体上限, ヒント幅)` とする。
Waypoint幅・ヒント幅が0以下またはNaN／無限大の場合、その側は候補にしない。
実効横幅が最低幅0.35 m未満なら候補を拒否し、最低幅へ切り上げない。0.35 mちょうどは採用可能。
片側だけ成立する場合はその側、両側成立する場合は横幅が小さい側、同値では左を選ぶ。
前方閉塞を伴う滞留で両側が成立しなければ、回避目標を生成せず `no_space` の再計画待ちへ進む。
manual_startだけではこの待機を解除せず、経路更新を待つ。再計画失敗・期限切れではERRORとなる。
幅の制限は回避開始時のロボット正面に対する生成目標の横成分に適用する。
車体の旋回領域や実際の通行可能性は、この幅判定だけでは確認できない。

`tests/test_avoidance_bounds.py` で左右の0・負・非有限値、最低幅境界、各上限、
片側選択、両側不可時の待機、幾何設定の不正値を模擬入力で確認する。実機走行での幅・停止確認は別途必要。

## 選択したウェイポイントからの開始

`Route.require_manual_start=true` を受信すると、完走・エラー状態を含めてIDLEへ戻り、
`start_index` を最初の目標に設定する。以前のmanual_start・sig_recog入力と回避状態は破棄する。
`start_immediately=true` でも、新しいmanual_startを受けるまで目標を配信しない。
開始後は選択点そのものへ向かい、停止線・信号等の属性を通常どおり処理する。
