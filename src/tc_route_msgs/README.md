# tc_route_msgs パッケージ README

## 概要
`tc_route_msgs` は経路計画・走行系で共通利用するメッセージ／サービス型を定義する
インタフェース専用パッケージです。ルートバージョン管理、滞留理由（`reason_code` / `reason_detail`）、
経路封鎖判定用フラグなどを定義し、
`route_manager`・`route_planner`・`route_follower`・`obstacle_monitor`・`robot_navigator` など
複数ノード間のデータ交換を統一します。

## 主な機能
- 経路データ (`Route`・`Waypoint`) と状態通知 (`RouteState`・`ManagerStatus`) のメッセージ定義。
- ミッション設定 (`MissionInfo`) やフォロワ状態 (`FollowerState`) の共有メッセージ定義。
- `/get_route`・`/update_route`・`/report_stuck`・`/select_route_start` 向けサービス定義。
- 障害物回避候補 (`ObstacleAvoidanceHint`)、採用計画 (`AvoidanceStatus`)、制御結果 (`NavigationStatus`) の定義。
- AI エージェントの回避助言 (`AvoidanceAdvice`) と、その要求用 action (`RequestAvoidanceAdvice`) の定義。

## 起動方法
本パッケージはノードを持たず、`colcon build` により他パッケージと同時にビルドされます。
インタフェースの確認には以下を利用してください。
```bash
ros2 interface show tc_route_msgs/msg/Route
ros2 interface show tc_route_msgs/srv/ReportStuck
ros2 interface show tc_route_msgs/action/RequestAvoidanceAdvice
```

## 外部インタフェース
本パッケージはトピックやサービスサーバを提供しませんが、以下のメッセージ／サービス型を
他パッケージが使用します。

### メッセージ定義
| 名称 | 概要 | 主な利用ノード |
|------|------|---------------|
| `Route` | 経路全体。`version`・`route_image`・`Waypoint[]`、開始点 `start_index`、明示開始待ち `require_manual_start` を保持。 | `route_manager`, `route_planner`, `route_follower`, `robot_navigator` |
| `Waypoint` | 個別経路点。`label`・`pose`・停止/スキップフラグを含む。 | `route_planner`, `route_follower` |
| `RouteState` | 進行中ルートの概要（現在 index・status）。 | `route_manager`, 監視 UI |
| `TaskARecovery` | A退出後の再開点・経路世代・未達状態・停止確認状態。変更時にTRANSIENT_LOCALで配信。 | `route_manager`, `robot_console` |
| `ManagerStatus` | FSM 状態と再計画判断 (`decision`) を通知。 | `route_manager`, `route_follower` |
| `MissionInfo` | start/goal/チェックポイントの情報。 | `route_manager`, `robot_console` |
| `FollowerState` | 同一周期の状態・経路世代・有効目標・開始受理時刻・滞留統計・採用中の障害物判断と待機残秒・GPTテストモード実値。 | `route_follower`, `robot_navigator`, 監視 UI |
| `ObstacleAvoidanceHint` | 前方閉塞・左右オフセットのヒント。 | `obstacle_monitor`, `robot_navigator`, `route_follower` |
| `DriveModeStatus` | 自律/手動モード、入力鮮度、出力元、復帰待ち状態。 | `drive_mode_manager`, `robot_console` |
| `ActiveTargetLlh` | 現在の目標のLLH表示情報。 | `geo_pose_converter`, `robot_console` |
| `MotionLimits` | ドライバが確認した速度・加減速度上限とstamp。 | `ypspur_ros2`, `robot_navigator` |
| `NavigationStatus` | navigatorの制御判断、停止理由、発行した線速度・角速度。 | `robot_navigator`, `robot_voice` |
| `AvoidanceStatus` | 採用した回避計画のID・状態・左右・横移動成分。 | `route_follower`, `route_manager`, `robot_voice` |
| `AvoidanceAdvice` | AI エージェントが返した回避方向・オフセット・待機時間。 | `avoidance_advisor`, `route_follower` |

### サービス定義
| 名称 | 概要 | リクエスト主要項目 | 主な利用ノード |
|------|------|------------------|---------------|
| `GetRoute` | 初期ルートを取得。応答で `Route` を返す。 | `start_label`・`goal_label`・`checkpoint_labels`。 | `route_manager` → `route_planner` |
| `UpdateRoute` | 滞留時の部分ルート差し替え。 | `prev_index`・`current_index`・`route_version`・`reason`。 | `route_manager` ↔ `route_planner` |
| `ReportStuck` | 滞留報告と再計画結果返却。 | `route_version`・`current_index`・`reason_code`・`reason_detail`・`avoid_trial_count`。 | `route_follower` → `route_manager` |
| `SelectRouteStart` | 既存ルートの開始点を設定して明示開始待ちにする。走行中も受け付ける。応答は成否・理由・処理後の世代。 | `expected_route_version`・0始まりの `waypoint_index`。 | `robot_console` → `route_manager` |

`/resume_task_a_exit`も`SelectRouteStart`を使う。こちらは固定されたA退出点だけを受け付け、
停止・距離・世代を検査して経路を適用し、目標解除と停止応答を確認する。
`TaskARecovery`の時刻は状態変更時刻であり、鮮度は同じ経路世代の`FollowerState`などから確認する。
サービス成功だけでは発進せず、明示開始を必要とする。詳細は[route_manager](../route_manager/README.md)を参照する。

### action 定義
| 名称 | 概要 | goal 主要項目 | 主な利用ノード |
|------|------|--------------|---------------|
| `RequestAvoidanceAdvice` | 停止中に回避の助言を要求する。result で `AvoidanceAdvice` と採否を返す。 | `waypoint_left_open_m`・`waypoint_right_open_m`・`front_clearance_m`・`min_offset_m`・`max_offset_m`。 | `route_follower` → `avoidance_advisor` |

## パラメータ
- 本パッケージが公開するパラメータはありません。

## 状態管理・処理フロー
- `Route.version` は `route_manager` が `(major % 100) * 100 + (minor % 100)` で符号化し、`/active_route` 配信の世代管理に利用します。
- `RouteState.status` は `STATUS_IDLE`～`STATUS_ERROR` の定数で表します。manager内部FSMの状態文字列とは表現が異なります。
- `ReportStuck.Response.decision_code` は `route_manager` の再計画・シフト・スキップ判断に一致し、
  `offset_hint` は判断結果の横オフセット量です。follower は記録のみ行い、新しい経路の配信で追従を再開します。
- `ObstacleAvoidanceHint.front_clearance_m` は `robot_navigator`・`route_follower` の減速／停止条件に利用されます。
- `AvoidanceAdvice` は提案値です。`action=ACTION_UNKNOWN`、`advice_valid=false`、確信度不足のいずれでも `route_follower` は従来の回避へ退避します。採用する場合も waypoint の開放幅・ヒント幅・新鮮な実測空き幅・大域上限でクランプした範囲内に限ります。
- `RequestAvoidanceAdvice` は待機上限を client 側が持ちます。cancel された goal に対して server は起動中の外部プロセスを終了します。
- `MotionLimits`は`header`と、線/角速度上限、線加速度、線減速度、角加速度を保持します。
  既定の`/motion_limits`はRELIABLE / VOLATILE / depth=1の継続配信で、latchedな設定通知ではありません。
  `robot_navigator`はドライバの能力が要求値以上で、stampと受信がともに新しい場合だけ採用します。
  詳細は[ナビゲータの制動と入力監視](../robot_navigator/README.md)を参照してください。

## 開始点・制御状態・回避計画の契約

`Route.require_manual_start=true` は、followerへ開始待ちを指示する。`start_immediately=true` でも
新しい `/manual_start=true` を必要とし、navigatorは保持目標を破棄する。開始点設定は全ウェイポイント・
停止属性・投影設定を保持し、経路の世代を更新する。停止や走行開始を依頼するサービスではない。
要求時の走行モード・速度値・受信鮮度・距離の検証条件は [route_manager](../route_manager/README.md) を参照する。

`NavigationStatus.state` は `tracking`、`obstacle_stop`、`target_reached`、`input_stale`、
`waiting_input`、`road_blocked`。`input_stale` の `reason` は途絶入力名をカンマで区切るか、
followerの受信・発行期限切れを示す `follower_timeout` とする。
`waiting_input` には非走行状態、世代不一致、明示再開待ち `manual_resume_required` などを通知する。
速度はnavigatorが出した指令であり、最終mux出力や実測車輪速度ではない。

`FollowerState.obstacle_phase=recovery_plan_ready` はGPT回答保持中で、obstacle_wait_remaining_secは実行可能時刻までの秒数を表す。
`FollowerState`のobstacle_class・obstacle_confidence・obstacle_rationaleは採用中の認識、
obstacle_phaseは判定・待機・回避・再試行などの段階、obstacle_signal_queueは待機列区間を表す。
obstacle_wait_remaining_secは次の判断までの秒数で、期限なし・対象外は-1、
obstacle_stop_elapsed_secは同じ停止確認からの経過秒数である。分類対象なしは空のclassとnoneのphase、
確信度未取得は-1とする。確信度はモデルの自己申告である。これらは表示用であり走行認可に使わない。

`FollowerState` はnavigatorの走行目標を認可する制御入力である。`header.stamp` は各周期の
発行時刻、`target.header.stamp` は目標指令の発行時刻であり、同じ目標の継続中は後者を保つ。
`target_valid` は `RUNNING` / `AVOIDING` / `ALIGNING_STOP` で目標がある場合だけtrueとする。
`ALIGNING_STOP` の目標は停止点の登録方位への旋回専用で、navigatorは目標XYへの並進を行わない。
目標のframeは対応する `Route.header.frame_id` と一致させる。
`manual_start_stamp` はfollowerが最後に `manual_start=true` を受け取ったROS時刻で、
未受信なら0とする。同じ地点への再開でも、新しい開始受理時刻以降の目標stampを発行する。
非走行状態・経路不一致・不正目標ではnavigatorは保持目標を破棄する。
ERRORや入力途絶からの復旧は、最新状態の受信後に行った開始操作と新しい目標の両方を要求する。
`/active_target` は表示・座標変換用の互換出力であり、この検査を迂回する制御入力にはしない。
期限・復旧操作の詳細は [robot_navigator](../robot_navigator/README.md#目標の有効期限と異常復旧) に記載する。
送受信ノードは同じ定義から生成した型を使用し、関連パッケージを再ビルドして再起動する。

`AvoidanceStatus.source` と `plan_id` の組で計画を識別する。各配信プロセスは起動ごとのIDと
連番を用いる。`phase` は `selected`／`active`／`completed`／`cancelled`、`side` は
`left`／`right`、`lateral_distance_m` は採用時のロボット正面を基準とする正の横移動成分である。
通行可能幅、障害物距離、走行済み距離を表すものではない。managerのSHIFTは `selected` で配信し、
対応世代のfollowerが追従を始めると `active` にする。followerの局所回避は `active` から配信する。
状態・案内用の揮発性ストリームであり、走行許可の制御入力として使わない。

## 動作確認手順
1. `colcon build` 後、`ros2 interface show tc_route_msgs/msg/ManagerStatus` などで定義内容を確認する。
2. `ros2 interface proto tc_route_msgs/msg/Route` を用いてテストデータを生成し、Publish/Service 呼び出しの型整合を確認する。
3. `route_manager`・`route_planner`・`route_follower` 間で通信ログを収集し、定義どおりのフィールドが送受信されているか検証する。

## デバッグのヒント
- `ros2 interface show` で実際の定義を確認し、生成コードと送受信側の型を揃えてください。
- メッセージ拡張時は `route_manager`・`route_planner` など関連パッケージの README と docs を同時に更新すること。
- `front_clearance_m=inf` は送信側の点数不足でも生じます。観測正常を意味する値ではないため、入力scanと前方抽出条件を確認します。
