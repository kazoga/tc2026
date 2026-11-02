# route_follower 詳細設計書

## 構成と入出力

route_follower_nodeがROS通信、follower_coreが追従状態・回避・滞留判定を担当する。
active_routeを受信し、pose_enu、obstacle_avoidance_hint、manual_start、sig_recog、road_blockedを読む。
active_target、follower_state、採用回避計画のavoidance_status、信号認識の実行を切り替えるrecog_flagを配信する。
滞留報告はtc_route_msgs/srv/ReportStuckを使用する。
QoSと起動設定は[README](../README.md)を参照する。

## 状態と停止属性

IDLE、RUNNING、WAITING_STOP、STAGNATION_DETECTED、AVOIDING、WAITING_REROUTE、FINISHED、ERRORを持つ。
start_immediately=falseはmanual_start待ちとなる。
Route.require_manual_start=trueはstart_immediatelyの設定にかかわらずIDLEへ戻す。
start_indexを最初の目標とし、古いmanual_start・sig_recog・回避状態を破棄する。
新しいmanual_startを受信して初めてRUNNINGへ移り、選択点の停止・信号属性も通常どおり適用する。
到達半径の既定は0.6 m。停止属性に到達するとWAITING_STOPへ移り、manual_startで再開する。
信号停止ではsig_recog=1も再開条件となる。
通常制御周期は20 Hz、表示用active_targetの再送間隔は既定1秒。

WAITING_STOP／FINISHEDは車輪速度の停止確認ではない。
follower_stateは非走行状態をtarget_valid=falseとして通知する。
navigatorは非走行状態・ERROR・通信途絶で保持目標と制御積分を破棄し、ゼロ指令を出力する。
通信途絶・異常後は、状態通知の復帰を確認した後の新しいmanual_startで再開する。
ERROR／FINISHEDからは、手動モードでの停止確認、開始点の設定によるrequire_manual_start経路の適用、
新しいmanual_startが必要となる。
manual_start=falseでRUNNINGを停止する機能もない。

## 滞留と回避

位置履歴の進捗距離・速度が閾値を下回る状態の継続から滞留を検出する。
ヒントの閉塞多数決と左右幅の統計、経路の左右許容幅から回避候補を作る。
L字の横シフト点と前進点をキューへ積み、試行失敗・再滞留ではreport_stuckへ進む。
再計画待ちには期限を持ち、失敗時はERRORとなる。

左右別に `min(Waypoint許容幅, avoid_max_offset_m, ヒント幅)` を実効横幅とする。
Waypoint幅・ヒント幅は正の有限値だけを採用する。0・負値・NaN・無限大の側は回避不可とする。
実効横幅が `avoid_min_offset_m`（既定0.35 m）以上の側だけを候補にし、最低幅への切上げは行わない。
候補が1つならその側、2つなら横幅が小さい側、同値なら左を選ぶ。生成する横成分は各上限を超えない。
前方閉塞を伴う滞留で候補がなければ `no_space` としてWAITING_REROUTEへ進み、回避サブゴールを生成しない。
この状態はmanual_startでは解除せず、経路更新で追従へ戻る。再計画失敗・期限切れではERRORとなる。
前方閉塞が確認されていない場合は通常の監視を継続する。
横成分は回避開始時のロボット正面を基準とする。旋回を含む車体領域と通行可能性の検証は別途必要。
回避後の経路復帰では停止属性を持つ点のスキップを抑制する。

採用した局所回避は、起動ごとのIDと計画連番、採用時のロボット正面を基準とする左右・横移動成分、
対象ルート世代・indexをavoidance_statusへ配信する。状態はactive、サブゴール消化後のcompleted、
経路置換や失敗によるcancelledである。左右の空き候補とは区別し、音声等の監視に使用する。

## メッセージと設定

Waypointの幅フィールドはleft_open／right_open、停止属性はline_stop／signal_stopである。
ROS型の正本は[Waypoint.msg](../../tc_route_msgs/msg/Waypoint.msg)、
[ReportStuck.srv](../../tc_route_msgs/srv/ReportStuck.srv)、
[FollowerState.msg](../../tc_route_msgs/msg/FollowerState.msg)とする。
ReportStuck.current_poseはPoseStampedである。

follower_stateは状態、route_version、target_valid、targetを同一周期のスナップショットとして送る。
RUNNING／AVOIDINGで目標がある周期だけtarget_valid=trueとし、targetへPoseとtarget_frameを格納する。
それ以外ではtarget_valid=false、targetは初期値とする。active_target単体は走行許可として使用しない。
header.stampは各heartbeatの発行時刻、target.header.stampは指令の発行時刻である。
同じ指令の再送ではtarget.header.stampを保持し、経路世代・ウェイポイント・位置の変更で更新する。
manual_start=true受信時はmanual_start_stampへROS時刻を記録し、次の目標を同じ地点でも新しい指令として発行する。
manual_start_stampの初期値は0で、falseでは変更しない。非走行状態にも受信時刻を載せるが、目標は有効にしない。
navigatorはfreshな同世代の状態・目標と、異常復旧後の開始入力の受信確認を組み合わせて再開を判定する。

Core内の閾値とROSから指定できるパラメータは同一ではない。
ノードが宣言する値はroute_follower_node.pyとlaunch、ロジックの初期値はFollowerCore.__init__を参照する。
回避の幾何設定は `validate_avoidance_parameters()` で検査する。
最低横幅・最大横幅・後方距離は0以上の有限値、前進距離は正の有限値とし、最低横幅が最大横幅を超える設定は拒否する。
最低・最大横幅を両方0にしたCore設定では回避を生成しない。Coreの設定を直接変更した場合も回避開始前に再検査する。
ROSから変更できる回避幾何パラメータは `avoid_back_offset_m` で、不正値は起動時に拒否する。
利用者は設定を訂正して再起動する。

## 確認方法

初回開始、停止点・信号停止、manual_startの消費、閉塞継続、回避不能、
世代更新、サービス未接続・失敗・期限切れを確認する。
状態だけでなく、active_targetと下流cmd_velを併せて確認する。
幅0・最低幅未満・境界値、未観測ヒント、待機中の入力も含める。
`tests/test_follower_selected_start.py` は完走／ERRORからの選択、古い開始入力の破棄、
start_immediatelyより優先する開始待ちを対象とする。
`tests/test_avoidance_reporting.py` は採用した左右・横移動成分と完了／取消を対象とする。
`tests/test_target_state_publish.py` は同一周期の状態・目標、非走行状態での失効、
heartbeatと指令時刻の区別、manual_start受信時刻と再発行を対象とする。
`tests/test_avoidance_bounds.py` は幅・ヒントの非有限値、最低幅の直前と一致、WP・全体・ヒント上限、
片側の候補選択、両側不可での再計画待ち、幾何パラメータの検査を対象とする。
実機の車輪停止・実走行での回避幅は、このロジック単体の確認範囲に含まれない。
