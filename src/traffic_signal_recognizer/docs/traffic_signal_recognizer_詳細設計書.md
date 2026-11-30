# traffic_signal_recognizer 詳細設計書

## 1. 目的とスコープ

`traffic_signal_recognizer` はROS 2の信号横断可否判定パッケージである。

YOLO モデルのロードと画像推論は `yolo_detector` に任せ、本パッケージは
`vision_msgs/msg/Detection2DArray` から GO/STOP を判定する。ROS通信と判定ロジックは分離する。

## 2. 外部 interface と topic 方針

認識ノードは画像を配信せず、`road_blockage_detector` と対になる形で認識結果のみを
`tc_perception_msgs/msg/PerceptionOverlay` として配信する。画像への重畳は表示側
（`robot_console` の `ConsoleCore`）が行う。

| Topic | Type | 方向 | 用途 |
| --- | --- | --- | --- |
| `/recog_flag` | `std_msgs/msg/Int32` | Subscribe | `1` の間だけ信号認識を有効化する。 |
| `/sig_recog` | `std_msgs/msg/Int32` | Publish | 信号認識結果。`1=GO`, `2=STOP` を既定とする。 |
| `/perception/traffic_signal/overlay` | `tc_perception_msgs/msg/PerceptionOverlay` | Publish | 検出矩形と判定結果。表示側が画像へ重畳するために使う。 |

`route_follower` はsignal stopウェイポイントの登録方位合わせと車輪停止確認を終え、
`WAITING_STOP` の間だけ `/recog_flag=1` をpublishする。待機後の `/sig_recog==1` を
方位・停止条件と併せて停止解除に使う。走行側の条件は
[停止点での方位合わせ](../../route_follower/README.md#停止点での方位合わせ)を参照する。
本ノードは有効化中の信号判定を担い、車体の方位や停止完了を判定しない。
フロントカメラは 1 台のみであり、認識ノードごとに重畳画像を配信すると同一フレームの
画像が複数系統流れる。判定ノードは認識データを送り、表示側は `/usb_cam/image_raw` を共用する。
YOLO自体の確認用detection_imageは別途配信される。

## 3. ノード構成

| ファイル | 役割 |
| --- | --- |
| `traffic_signal_recognizer_node.py` | ROS 2 の parameter、subscriber、publisher を担当する。 |
| `signal_recognition_core.py` | ROS 非依存の GO/STOP 判定ロジックを担当する。 |

`traffic_signal_recognizer_node.py` は thin node とし、判定状態や連続 green 判定は
`TrafficSignalRecognitionCore` に閉じ込める。

## 4. 外部 I/F

### 4.1 Subscribe

| パラメータ | 既定値 | 型 | 用途 |
| --- | --- | --- | --- |
| `recog_flag_topic` | `/recog_flag` | `std_msgs/msg/Int32` | 信号認識の有効化フラグ。 |
| `detections_topic` | `/perception/traffic_signal/detections` | `vision_msgs/msg/Detection2DArray` | YOLO 信号検出結果。 |

### 4.2 Publish

| パラメータ | 既定値 | 型 | 用途 |
| --- | --- | --- | --- |
| `sig_recog_topic` | `/sig_recog` | `std_msgs/msg/Int32` | GO/STOP 判定結果。 |
| `overlay_topic` | `/perception/traffic_signal/overlay` | `tc_perception_msgs/msg/PerceptionOverlay` | 検出矩形と判定結果。 |

起動時は無効とし、`/recog_flag`による有効・無効の切替時に判定履歴を初期化する。
同じ有効値の再受信では履歴を消さない。無効中の検出結果は無視する。
既定では無効化時も`/sig_recog`と`overlay_topic`を配信しない。
`publish_stop_when_disabled=true`の場合だけ、有効から無効へ切り替わる際にSTOPを1回配信する。
重畳データは配信しないため、表示側は鮮度低下により未受信として扱う。

`overlay_topic` は表示用であり取りこぼしを許容できるため BEST_EFFORT で配信し、
`road_blockage_detector` 側と QoS を揃える。制御経路へ渡す `/sig_recog` は既定
（RELIABLE）のままとする。

### 4.3 フレームの紐付け
`PerceptionOverlay.header` には、判定根拠となった元画像フレームの `stamp` / `frame_id` を
そのまま引き継ぐ。`yolo_detector` が `Detection2DArray.header` へ元画像の header を複製して
いるため、本ノードはそれを転記するだけでよい。

認識は生画像より低いレートで動作するため、生画像の全フレームに対して結果が対応する
とは限らない。表示側は直近の結果を保持して描画する前提で実装する（保持時間や
同期判定の扱いは `robot_console` 側の責務）。

`OverlayDetection.adopted`は各矩形の最大スコアが`confidence_threshold`以上かを示す。
既知クラスか、GO/STOPの代表候補に選ばれたかは表さない。
検出配列に残っている閾値未満の矩形も重畳データへ転記する。

### 4.4 画像 topic の位置づけ
- `/perception/traffic_signal/detection_image` は `yolo_detector_traffic_signal` が publish する YOLO 生検出の確認用画像である。
- 本ノードは画像を publish しない。判定後の重畳表示は `robot_console` が生画像へ描画する。
- 制御判断の正本は `/sig_recog` とする。

## 5. パラメータ

| 名称 | 既定値 | 説明 |
| --- | --- | --- |
| `confidence_threshold` | `0.8` | 判定対象とする最小 confidence。 |
| `judge_count` | `3` | GO 判定に必要な連続 green 回数。 |
| `go_status` | `1` | GO として publish する値。 |
| `stop_status` | `2` | STOP として publish する値。 |
| `unknown_class_id` | `99` | 未検出時に内部的に扱う class id。 |
| `green_class_ids` | `[1]` | green とみなす class id。 |
| `red_class_ids` | `[0]` | red とみなす class id。 |
| `green_class_names` | `['green']` | green とみなす class name。 |
| `red_class_names` | `['red']` | red とみなす class name。 |
| `off_class_ids` | `[2]` | 赤・青とも消灯とみなす class id。 |
| `off_class_names` | `['mid']` | 消灯とみなす class name。 |
| `class_names` | `['red', 'green', 'mid']` | `Detection2D.results[].hypothesis.class_id` から class name を復元するための対応表。 |
| `hold_go` | `false` | 一度 GO 判定した後に GO を保持するか。 |
| `publish_stop_when_disabled` | `false` | 有効から無効へ切り替わる際、STOPを1回配信するか。 |
| `overlay_topic` | `/perception/traffic_signal/overlay` | 認識結果の出力 topic。 |

## 6. 判定仕様

1. `Detection2DArray` 内の各 `Detection2D` から、最も score が高い `results` を取り出す。
2. `confidence_threshold` 未満の候補は破棄する。
3. `green_class_ids` / `green_class_names` 、`red_class_ids` / `red_class_names`、`off_class_ids` / `off_class_names` に一致する候補だけを既知信号として扱う。
4. 1 フレーム内の既知信号候補のうち、最も score が高い候補を採用する。
5. 採用候補が green の場合は `True`、red、mid または未検出の場合は `False` を履歴へ追加する。
6. 直近 `judge_count` 回がすべて green の場合に `go_status` を publish する。
7. それ以外は `stop_status` を publish する。

連続回数は検出メッセージの受信回数で数える。同一stampの重複検査、履歴の時間失効、
画像途絶時のSTOP配信は行わない。空の検出メッセージは未検出として履歴を中断するが、
メッセージが届かない場合は履歴と判定を更新しない。
同梱PyTorch推論ノードは1回の画像受信を一度だけ処理するが、送信元が同じstampの画像を
繰り返し配信した場合まで排除する契約ではない。
複数の灯器を追跡・関連付けたり、進行方向に合う灯器を選んだりする処理はない。
赤・青・消灯が同時に検出された場合も、既知候補の最大スコアで決める。


信号待ちでは `hold_go=false` とし、`mid`（赤・青とも消灯）は STOP として green の連続判定を
途切れさせる。GO に戻るには green が 3 回連続で必要である。未検出の `unknown` と消灯の
`mid` は区別し、重畳データの `status_note` に「消灯 (mid)」を載せる。
点滅の消灯区間もこの状態に含まれ得るため、mid だけでは点滅や故障を断定しない。
本判定は信号待ちからの発進許可に用い、横断開始後の状態管理は上位の走行制御が担当する。
`hold_go=true` は一度出した GO を保持する設定であり、信号待ちの既定運用では使用しない。

## 7. 認識結果の出力

`/perception/traffic_signal/overlay` には以下を載せる。本ノードは画像を扱わない。

- 検出矩形（中心座標と大きさ）。
- class name と score。
- 各矩形の最大スコアが`confidence_threshold`以上かを表す`adopted`。
- `decision`（`sig_recog` と同じ値）と `decision_text`（`GO` / `STOP`）。

描画内容の決定は表示側の責務とする。`robot_console` は採用した検出を太線、採用外を
細線で描き分け、判定結果は画像へ焼き込まずチップとして表示する。走行中に運転者が
読むのは判定そのものであり、画像内の小さな文字では数 m 離れた位置から判読できない
ためである。

配信は運用確認用であり、制御判断の正本は `/sig_recog` とする。

## 8. 起動構成

| launch | 内容 |
| --- | --- |
| `traffic_signal_recognizer.launch.py` | 判定ノード単体を起動する。 |
| `traffic_signal_perception.launch.py` | 信号用 `yolo_detector` インスタンスと判定ノードをまとめて起動する。 |

`traffic_signal_perception.launch.py` では、信号用 `yolo_detector` も `/recog_flag` を購読し、
`/recog_flag==1` の間だけ推論を行う。これにより、信号停止地点以外で不要な推論を走らせない。

統合 launch のモデルは `tc2026_best_yolov8.pt`、入力は幅 640×高さ 480 固定であり、
縮小・切り出し・余白追加を行わない。推論タイマーは既定0.2秒、CPU演算スレッド数は4である。
5 Hzは設定上の上限であり、推論処理時間と画像受信周期によって出力頻度は低下する。
無効中もモデルを保持し、画像受信のBGR変換と判定ノードの生存診断は続く。
カメラや他の走行処理を`/recog_flag`で停止することはない。
両子ノードは同じ`python_executable`を使用する。隣接仮想環境の自動探索とROS overlayの
適用条件は[README](../README.md)に示す。

## 9. road_blockage_detector との対応関係
`traffic_signal_recognizer` と `road_blockage_detector` は、YOLO 推論層の後段で意味判定を行う対になるパッケージとして扱う。

| 項目 | traffic_signal_recognizer | road_blockage_detector |
| ---- | ---- | ---- |
| YOLO 入力 | `/perception/traffic_signal/detections` | `/perception/road_blockage/detections` |
| raw 画像入力 | なし（画像を扱わない） | なし（画像を扱わない） |
| 制御出力 | `/sig_recog` | `/road_blocked` |
| 認識結果 | `/perception/traffic_signal/overlay` | `/perception/road_blockage/overlay` |
| YOLO 生検出画像 | `/perception/traffic_signal/detection_image` | `/perception/road_blockage/detection_image` |

`/perception/*/detection_image` は YOLO 推論結果の確認用である。後段判定結果の確認は
`/perception/*/overlay` を `robot_console` が生画像へ重畳した表示で行う。

## 10. テスト方針

ROS 非依存の `TrafficSignalRecognitionCore` を pytest で優先的に確認する。

- green が `judge_count` 回連続した場合に GO となること。
- red、mid または未検出では STOP を維持すること。
- mid を既知の消灯として保持し、青の連続判定を中断すること。
- confidence 閾値未満の候補を無視すること。
- `hold_go=true` の場合、一度 GO になった後に GO を保持すること。

`tests/test_mid_ros.py` は隔離した ROS プロセスで、green 3 回、mid、green 3 回の
判定出力と、消灯の重畳データ・元画像 header を確認する。
保存走行画像を用いる推論評価の範囲は[yolo_detector詳細設計書](../../yolo_detector/docs/yolo_detector_詳細設計書.md)9.3節に示す。
認識から発進までの実機閉ループ走行は未確認である。
