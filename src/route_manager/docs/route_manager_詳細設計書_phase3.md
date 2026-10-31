# route_manager 詳細設計書

## 構成

route_manager_nodeがROS入出力、manager_coreが経路・再計画判断、manager_fsmが非同期状態遷移を担当する。
初期経路はget_route、可変ブロックの再計画はupdate_routeをroute_plannerへ要求する。
走行開始はroute_followerのmanual_start／start_immediatelyで制御する。

## インタフェースと世代

active_routeとmission_infoはRELIABLE / TRANSIENT_LOCAL / depth 1、
route_stateとmanager_statusは継続配信する。
follower_stateを購読して同じルート世代の進捗・完了を反映し、report_stuckで滞留の詳細を受ける。
開始点設定用にdrive_mode_status、odom、localization/pose_enuも購読する。
採用したSHIFTはavoidance_statusで選択・追従開始・完了・取消を継続通知する。
型・設定の一覧は[README](../README.md)を参照する。

plannerのRoute.versionはmajor版。managerはmajor/minorを持ち、公開値を
`(major % 100) * 100 + (minor % 100)` とする。plannerへはmajorだけを渡す。
初期major=1は公開値100である。ローカルなshift・skip・再配信はminorを進める。
report_stuckの世代とindex/labelを照合し、別世代の経路へ判断を適用しない。

## 状態と再計画

FSMはIDLE、REQUESTING、ACTIVE、WAITING_REROUTE、UPDATING、COMPLETED、ERRORを持つ。
followerのFINISHEDを受けてCOMPLETEDへ移るが、車輪速度ゼロを認定する処理ではない。

| 滞留条件 | 判断 |
| --- | --- |
| 通常・可変区間 | planner更新を試し、失敗時に理由に応じてshift、skipを試す |
| 通常・固定区間 | planner更新を省略し、shift、skipを試す |
| ROAD_BLOCKED・固定区間 | 現在経路を再配信する |
| ROAD_BLOCKED・可変区間 | planner更新のみ。shift／skipで封鎖を抜けない |

shiftはFRONT_BLOCKED、AVOIDANCE_FAILED、理由未分類の条件で検討する。
全候補が失敗したらfailedを返す。道路封鎖の固定区間再配信は、その道路が通れることの検証ではない。

ReportStuckの要求はcurrent_pose（PoseStamped）、reason_code／reason_detail、
route_version、current_index、current_wp_label、回避試行・hint・適用オフセットを持つ。
応答はdecision_code、waiting_deadline、offset_hint、noteである。
[サービス定義](../../tc_route_msgs/srv/ReportStuck.srv)を正とする。

## 開始点設定

`select_route_start` は利用者が選んだ0始まりのindexと表示時のルート世代を受ける。
`resume_guard.py` の不変な `ResumePolicy` が時間・速度・距離の受理閾値を保持し、
`ResumeGuard` が停止継続・手動モード・入力と計測時刻の鮮度・座標系・距離を検証する。
既定は受信1秒、計測時刻の過去1秒／未来0.2秒、並進0.03 m/s・角速度0.03 rad/s以下、
停止0.5秒以上、距離30 m以内であり、境界値は受理する。受信間隔が1秒を超えると
停止継続時間を再計測する。ノードは既定ポリシーを使い、ROSパラメータへの公開は行わない。
FSMの再計画処理とはロックで直列化し、処理中の要求は拒否する。条件を満たした場合は
全ウェイポイント・停止属性・投影設定を保持して世代を進め、start_indexと
require_manual_startを設定する。経路接続の探索や車体停止は行わない。

Coreの運用状態はidle、FSMはACTIVEとなる。followerはIDLEへ戻り、古い開始入力を破棄する。
navigatorは保持目標を破棄してゼロ速度を発行する。同世代のfollowerがRUNNINGになり、
ルート発行時刻以降の目標が届くまでnavigatorは新しい目標を受理しない。
完走後にも開始点を設定できる。別世代の進捗・滞留通知は状態を更新しない。

拒否時は理由を返して経路を変更しない。タイムアウトでは適用済みの可能性を残すため、
操作者はactive_routeとfollowerの世代を確認する。成功後も開始点までの経路を確認し、
新しいmanual_startを送る操作が必要である。GUIでの表示・操作は
[画面仕様](../../robot_console/docs/robot_console_gui_screen_function_design.md)を参照する。

## 回避計画の通知

SHIFT採用時にロボット姿勢から横移動成分の左右と距離を求め、計画IDとともにselectedで通知する。
対応世代のfollowerがRUNNING／AVOIDINGならactive、対象点通過またはFINISHEDならcompleted、
IDLE／ERRORまたは経路置換ならcancelledとする。通知は速度指令を生成しない。
局所回避の通知はroute_followerが別source・plan_idで発行する。

## 実行・確認

planner接続待ち、サービスtimeout・retry、状態配信周期はノードパラメータで設定する。
FSM状態とroute_state.statusの表現は異なるため、文字列をそのまま相互代用しない。
異常応答、世代不一致、固定／可変、各滞留理由、停止属性を伴うskipを確認する。
経路・projection・LLH付帯情報が更新後も維持されることを確認する。
`tests/test_manager_selected_start.py` は世代・index・停止条件・鮮度・座標系・距離・古い進捗の拒否を対象とする。
`tests/test_resume_guard_boundaries.py` は時刻・速度・距離の境界、非有限値の拒否、入力断後の停止再計測を対象とする。
`tests/test_resume_service.py` はROSサービスでの開始点反映、
`tests/test_shift_voice_reporting.py` はSHIFTの左右・距離・採用・完了・取消を対象とする。
これらの模擬入力による確認は、実機停止精度や選択点までの通行可能性の検証とは別である。
