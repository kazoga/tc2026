# route_manager パッケージ README

## 概要
`route_manager` は `route_planner` が提供する `/get_route`・`/update_route` サービスを利用し、
経路データの取得・配信・状態管理を統括する経路管理ノードです。ROS 2 ノード層
(`route_manager_node.py`) とコアロジック (`manager_core.py` / `manager_fsm.py`) を分割し、
非同期 FSM で経路要求と再計画を制御します。

## 主な機能
- 起動直後に `/get_route` を呼び出し、初期ルートと PNG 画像を取得。
- `/active_route` を **TRANSIENT_LOCAL** QoS で配信し、再起動後も最新ルートを取得可能にする。
- `/route_state`・`/manager_status` で FSM 状態・再計画判断・ルートバージョンを通知。
- `/mission_info` に start / goal / checkpoint の要求条件を Publish。
- `/report_stuck` で滞留報告を受け取り、`/update_route`・shift・skip を段階的に判断。
- 再計画結果を `ReportStuck.Response` の `decision_code`・`offset_hint`・`note` へ反映。

## 起動方法
### launch を用いた起動
```bash
ros2 launch route_manager route_manager.launch.py \
  start_label:=START \
  goal_label:=GOAL \
  checkpoint_labels:="['P1','P2']"
```

- `start_label` / `goal_label` はルートをスライスするラベル（未指定時は先頭〜末尾）。
- `checkpoint_labels` は YAML 既定値に追加で通過させたいラベルを配列で指定。
- 起動直後は `/get_route` 接続を待ち、接続後に FSM から初期要求が送出される。

## 外部インタフェース
### Publisher
| 名称 | 型 | 説明 | QoS |
|------|----|------|-----|
| `/avoidance_status` | `tc_route_msgs/AvoidanceStatus` | SHIFT採用時のロボット正面を基準とする左右と横移動成分。選択後selected、対応versionの追従開始でactive、対象WP通過でcompleted、経路置換でcancelled。5 Hzの監視用配信。 | RELIABLE / VOLATILE / depth=10 |
| `/active_route` | `tc_route_msgs/Route` | 現在有効なルート。`Route.version` は `(major % 100) * 100 + (minor % 100)` で管理。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/route_state` | `tc_route_msgs/RouteState` | 現在 index・ラベル・ステータスを通知。 | RELIABLE / VOLATILE / depth=10 |
| `/mission_info` | `tc_route_msgs/MissionInfo` | 現在の start / goal / checkpoint を配信。 | RELIABLE / TRANSIENT_LOCAL / depth=1 |
| `/manager_status` | `tc_route_msgs/ManagerStatus` | FSM 状態と再計画判断結果を通知。 | RELIABLE / VOLATILE / depth=10 |

### Service Client
| 名称 | 型 | 説明 |
|------|----|------|
| `/get_route` | `tc_route_msgs/srv/GetRoute` | 初期ルート取得。plannerのmajor版を受け取り、managerのmajor/minor表現へ変換。 |
| `/update_route` | `tc_route_msgs/srv/UpdateRoute` | 滞留時の再計画。成功時に部分ルートを差し替え、`Route.version` を進める。 |

### Service Server
| 名称 | 型 | 説明 |
|------|----|------|
| `/report_stuck` | `tc_route_msgs/srv/ReportStuck` | `route_follower` からの滞留通報を受け付け、再計画方針と `offset_hint` を返す。 |
| `/select_route_start` | `tc_route_msgs/srv/SelectRouteStart` | 停止・手動モードを確認して既存ルートの開始点を変更し、明示開始待ちにする。 |

### Subscription

| 名称 | 型 | 用途 | QoS |
| --- | --- | --- | --- |
| `/follower_state` | `tc_route_msgs/FollowerState` | 世代を照合して進捗・完了・SHIFTの採用状態を反映。開始点設定時の経路反映も確認する。 | RELIABLE / VOLATILE / depth=10 |
| `/drive_mode_status` | `tc_route_msgs/DriveModeStatus` | 開始点設定時の手動モード・最終出力・自律復帰待ちを確認する。 | RELIABLE / VOLATILE / depth=10 |
| `odom` | `nav_msgs/Odometry` | 開始点設定時の実速度を確認する。共通bringupでは `/ypspur_ros/odom` へremapする。 | RELIABLE / VOLATILE / depth=10 |
| `/localization/pose_enu` | `geometry_msgs/PoseWithCovarianceStamped` | 開始点設定時の座標系と現在地からの距離を確認する。 | RELIABLE / VOLATILE / depth=10 |

滞留の詳細は `/report_stuck` 要求から取得します。単独起動で開始点選択を使う場合も、
`odom` を実際の車輪オドメトリへremapしてください。

## パラメータ
| 名称 | 型 | 既定値 | 概要 |
|------|----|--------|------|
| `start_label` | string | `""` | 初期ルート要求時の開始ラベル。空文字で先頭から開始。 |
| `goal_label` | string | `""` | 初期ルート要求時の終了ラベル。空文字で末尾まで。 |
| `checkpoint_labels` | string[] | `[]` | 追加で通過させたいチェックポイント一覧。 |
| `planner_timeout_sec` | double | `5.0` | `/update_route` 呼び出し時のサービス待機タイムアウト。 |
| `planner_retry_count` | int | `2` | `/update_route` が失敗した場合の再試行回数。 |
| `planner_connect_timeout_sec` | double | `10.0` | `/get_route` 接続待ちの打ち切り時間。 |
| `state_publish_rate_hz` | double | `1.0` | `/route_state` 再送タイマーの周期。 |
| `image_encoding_check` | bool | `false` | 予約パラメータ。現行処理には使わない。 |
| `report_stuck_timeout_sec` | double | `5.0` | `/report_stuck` 処理の許容待ち時間（拡張用）。 |
| `offset_step_max_m` | double | `1.0` | Shift 回避で適用する横方向オフセットの上限値[m]。 |

## 状態管理・処理フロー
### FSM 状態遷移
`manager_fsm.py` に実装された FSM は以下の状態遷移を持ちます。

| FSM 状態 | 説明 |
| --- | --- |
| `IDLE` | 起動直後・ルート未取得 |
| `REQUESTING` | `/get_route` 応答待ち |
| `ACTIVE` | ルート配信中。開始点選択後の明示開始待ちを含む。 |
| `WAITING_REROUTE` | 滞留中で再計画待ち |
| `UPDATING` | `/update_route` 応答待ち |
| `COMPLETED` | ルート完走（followerから完了通報） |
| `ERROR` | サービス失敗・例外 |

`/manager_status.state` はCoreが保持する運用状態であり、上表のFSM状態名とは異なります。
`idle`、`running`、`holding`、`completed` はそれぞれ `/route_state.status` の
`STATUS_IDLE`、`STATUS_RUNNING`、`STATUS_HOLDING`、`STATUS_COMPLETED` へ変換します。
`decision` は `update` / `replan_first` / `shift` / `skip` / `failed` / `start_selected` / `none`
などの判断を示します。開始点選択後はFSMが `ACTIVE`、運用状態が `idle` であり、
同じ世代のfollowerから `RUNNING` を受けると運用状態を `running` にします。
FSMの内部状態変化すべてを外部状態として発行する設計ではありません。

`route_manager` は起動直後に初期ルートを要求します。通常ルートの開始タイミングは
`route_follower` の `start_immediately` が決めます。開始点を選択したルートは
`require_manual_start=true` とし、このパラメータにかかわらず新しい `/manual_start=true` を待ちます。

### `/report_stuck` に対する再計画フロー
1. Core が滞留報告を受理し、ルートバージョン・現在 index・滞留理由を検証する。
2. 通常の可変区間では `/update_route` を試す。固定区間ではplanner更新を省略する。
3. `/update_route` が失敗した場合は `offset_step_max_m` を上限とした左右オフセット提示（shift）を試みる。
4. それでも走行不能な場合は次ウェイポイントのスキップ（skip）を試行し、部分ルートを再配信する。
5. すべて失敗した場合は `decision_code=FAILED` とし、`note` に原因を格納する。
6. `offset_hint` には follower が採用すべき横方向オフセット量（m）を設定する。

`ROAD_BLOCKED` は別分岐で、固定区間は現行経路を再配信し、可変区間はplanner再計画だけを試します。
この場合はshift／skipを行いません。[詳細設計](docs/route_manager_詳細設計書_phase3.md)を参照してください。

## 動作確認手順
1. `route_planner` を起動し、`/get_route` `/update_route` サービスが利用可能であることを確認する。
2. 上記コマンドで `route_manager` を起動し、初期ルート取得後に `/active_route` が Publish されることを確認する。
3. 隔離した模擬環境で、実際のroute_version・index・labelに合わせて `/report_stuck` を呼び出す。
   ```bash
   ros2 service call /report_stuck tc_route_msgs/srv/ReportStuck \
     "{route_version: 100, current_index: 5, current_wp_label: 'W5',
        current_pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.0}}},
        reason_code: 1, reason_detail: 'front_blocked', avoid_trial_count: 2, last_hint_blocked: true,
        last_applied_offset_m: 0.5}"
   ```
   応答の `decision_code` や `offset_hint` を `/manager_status` と合わせて確認する。
4. `/route_state` や `/manager_status` を `ros2 topic echo` で監視し、FSM 状態遷移が意図どおりであることを確認する。

## デバッグのヒント
- `/manager_status` の `decision` が `skip` の場合、Core がローカルに経路をスライスして再配信している。
- `/update_route` が連続で失敗する場合は、`route_planner` 側の閉塞ノード指定や YAML 設定を確認する。
- `planner_connect_timeout_sec` を短く設定すると、`/get_route` サービスが未起動のまま一定時間経過した場合に `ERROR` へ遷移する。

## 操作者による開始点の選択

`select_route_start` (`tc_route_msgs/srv/SelectRouteStart`) は表示したルートの
`expected_route_version` と0始まりの `waypoint_index` を受け取る。
停止・手動モード・受信鮮度・座標系・30 m以内の距離を検証し、全ウェイポイントと
属性を保持したまま `start_index` を変更する。再計画と直列化し、処理中は拒否する。
新しい世代のルートに `require_manual_start=true` を付け、managerはidle、
FSMはACTIVEで待機する。完走後も選択できる。古い世代の進捗・滞留報告は受理しない。

`drive_mode_status`、`odom`、`localization/pose_enu`、`follower_state` を購読する。
`resume_guard.ResumePolicy` が受理条件を保持し、`ResumeGuard` が受信状態と停止継続時間を管理する。
運用時は以下の固定値を使用し、ROSパラメータとしての変更は提供しない。

| 条件 | 値・境界 |
| --- | --- |
| 各入力の受信間隔・検査時の受信経過 | 1秒以内。超過後の停止サンプルでは停止継続時間を再計測する。 |
| 各入力の計測時刻 | 過去1秒以内、未来0.2秒以内。 |
| 出力・実測の並進速度 | 絶対値0.03 m/s以下。odomはx・y両方を確認する。 |
| 出力・実測の角速度 | 絶対値0.03 rad/s以下。 |
| 停止継続 | 上記の速度条件が両入力で0.5秒以上。 |
| 現在地から選択点までの距離 | 有効な同一座標系のENU位置で30 m以内。 |

手動モードかつ自律復帰待ちでないこと、followerに同じルート世代が反映されていることも要求する。
このサービスは開始点設定のみで、車体停止・走行開始・接続経路の探索を行わない。

操作者は手動モードで停止し、最新ルート上の開始点を選ぶ。成功後は返却された世代が
followerへ反映されてIDLEになることを確認し、周囲・選択点までの経路を確認してから開始する。
拒否理由に従って入力・停止状態を復旧し、ルートが更新された場合は候補を再取得する。
通信のタイムアウト時は設定が反映済みの可能性があるため、配信ルートと世代を確認してから再操作する。
距離・速度の閾値はサービスの受理条件であり、経路の通行可能性や実機停止精度の保証ではない。
