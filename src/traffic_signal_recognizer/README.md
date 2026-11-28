# traffic_signal_recognizer パッケージ README

## 概要
`traffic_signal_recognizer` は、`yolo_detector` が publish する信号検出結果
`vision_msgs/msg/Detection2DArray` を入力として、信号横断可否を `/sig_recog` へ publish する
ROS 2 パッケージです。YOLO モデルのロードと画像推論は行わず、GO/STOP 判定と、表示側が
画像へ重畳するための認識結果の配信を担当します。画像の購読・配信は行いません。

## 主な機能
- `/recog_flag==1` の間だけ信号判定を有効化。
- YOLO の red / green / mid 検出結果から、既定では 3 回連続 green で GO と判定。
- `/sig_recog` に `1=GO`, `2=STOP` を publish。
- `/perception/traffic_signal/overlay` に検出矩形と判定結果を `PerceptionOverlay` で publish。
- `traffic_signal_perception.launch.py` により、信号用 `yolo_detector` と判定ノードをまとめて起動可能。

## ノード構成
| ファイル | 役割 |
| --- | --- |
| `traffic_signal_recognizer_node.py` | ROS 2 parameter、subscriber、publisher を担当。 |
| `signal_recognition_core.py` | ROS 非依存の GO/STOP 判定ロジックを担当。 |

## 起動方法
### 判定ノード単体
すでに `/perception/traffic_signal/detections` が publish されている場合に使用します。
生画像は表示側で使用し、判定ノードは購読しません。

```bash
ros2 launch traffic_signal_recognizer traffic_signal_recognizer.launch.py
```

### yolo_detector と合わせた信号認識
信号用 PyTorch YOLO と `traffic_signal_recognizer` を同時に起動します。

```bash
ros2 launch traffic_signal_recognizer traffic_signal_perception.launch.py \
  image_topic:=/usb_cam/image_raw
```

この PC の隣接仮想環境と ROS オーバーレイを使う場合は、ワークスペース直下で次を実行します。
事前に `yolo_detector` と `traffic_signal_recognizer` をビルドしてください。

```bash
bash src/yolo_detector/yolo_detector/run_traffic_signal_perception.sh
```

このスクリプトは ROS と install/setup.bash、隣接する `.venv` を読み込み、
推論・判定の両子ノードのPythonを`python_executable`引数で指定します。カメラは別途起動し、
終了は `Ctrl+C` です。依存や install が無い場合は起動できません。
通常の launch も、ワークスペース内の `src/yolo_detector/yolo_detector/.venv/bin/python`
があれば使用し、無ければ起動元のPythonを使います。隣接するvision_msgs overlayは
信号用の子ノードへ渡します。`python_executable` を明示すればその環境を使用します。
ICPのみ・ICP＋RTK自動切替の自律走行launchには本launchが含まれます。
`cpu_threads`はPyTorchのCPU演算スレッド数で既定4、画像は幅640×高さ480固定です。
`detection_interval`は既定0.2秒です。5 Hzはタイマー設定であり、実際の出力周期は
処理時間と画像入力に依存します。GPU・NPUへ切り替える実装はありません。
認識無効中もノードとモデルは保持され、カメラ配信や生存診断は継続します。

`traffic_signal_perception.launch.py` では、YOLO 推論と判定ノードの両方が `/recog_flag` を参照します。
動作確認時は別ターミナルで以下を publish し、認識を有効化します。

```bash
ros2 topic pub /recog_flag std_msgs/msg/Int32 "{data: 1}" -r 1
```

## 認識系パッケージのみでの動作確認
`route_follower` や実機カメラを起動せず、`yolo_detector` の静止画配信と信号認識 launch だけで確認します。

1. 静止画を `/usb_cam/image_raw` へ publish します。

```bash
ros2 launch yolo_detector camera_simulator_node.launch.py \
  frame_image_path:=<image_path> \
  frame_width:=640 \
  frame_height:=480 \
  frame_ratio:=10.0
```

2. 別ターミナルで信号認識一式を起動します。

```bash
ros2 launch traffic_signal_recognizer traffic_signal_perception.launch.py \
  image_topic:=/usb_cam/image_raw
```

`traffic_signal_perception.launch.py` の既定 `model_path` は
`share/yolo_detector/models/tc2026_best_yolov8.pt` です。付属モデルを使う場合は
`model_path` の指定を省略できます。YOLOv8 の 3 クラスモデルを使用し、
入力は幅 640×高さ 480 固定、空間的なリサイズや余白追加は行いません。別モデルを指定する場合、相対パスは実行時の
カレントディレクトリ基準で解釈されます。

3. 別ターミナルで `/recog_flag` を有効化します。

```bash
ros2 topic pub /recog_flag std_msgs/msg/Int32 "{data: 1}" -r 1
```

4. 出力を確認します。

```bash
ros2 topic echo /sig_recog
ros2 topic hz /perception/traffic_signal/detections
ros2 topic echo /perception/traffic_signal/overlay
```

`/perception/traffic_signal/detection_image` は YOLO 生検出の確認用画像です。
GO/STOP 判定後の重畳表示は `robot_console` が `/usb_cam/image_raw` へ
`/perception/traffic_signal/overlay` を重ねて描画します。

## ROS インタフェース
### Subscribe
| パラメータ | 既定値 | 型 | 説明 |
| --- | --- | --- | --- |
| `recog_flag_topic` | `/recog_flag` | `std_msgs/msg/Int32` | `1` の間だけ信号認識を有効化。 |
| `detections_topic` | `/perception/traffic_signal/detections` | `vision_msgs/msg/Detection2DArray` | YOLO 信号検出結果。 |

### Publish
| パラメータ | 既定値 | 型 | 説明 |
| --- | --- | --- | --- |
| `sig_recog_topic` | `/sig_recog` | `std_msgs/msg/Int32` | 信号判定結果。既定値は `1=GO`, `2=STOP`。 |
| `overlay_topic` | `/perception/traffic_signal/overlay` | `tc_perception_msgs/msg/PerceptionOverlay` | 検出矩形と判定結果。表示側が画像へ重畳するために使う。BEST_EFFORT で配信。 |

`PerceptionOverlay.header` には判定根拠となった元画像フレームの `stamp` / `frame_id` を
引き継ぎます。`yolo_detector` が `Detection2DArray.header` へ元画像の header を複製して
いるため、本ノードはそれを転記するだけで紐付けが成立します。認識は `/recog_flag` が
無効の間は重畳データを配信しないため、表示側では鮮度が低下して未受信扱いになります。
`/sig_recog`は既定では無効中に配信しません。`publish_stop_when_disabled=true`なら
有効から無効へ切り替わったときだけSTOPを1回配信します。

## パラメータ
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
| `hold_go` | `false` | 一度 GO 判定した後に GO を保持するか。 |
| `publish_stop_when_disabled` | `false` | 有効から無効へ切り替わる際、STOPを1回配信するか。 |
| `class_names` | `['red', 'green', 'mid']` | class idから表示名・判定用の名前を復元する表。 |


信号待ちでは `hold_go=false` とし、`mid`（赤・青とも消灯）は STOP として green の連続判定を
途切れさせる。GO に戻るには green が 3 回連続で必要である。未検出の `unknown` と消灯の
`mid` は区別し、重畳データの `status_note` に「消灯 (mid)」を載せる。
点滅の消灯区間もこの状態に含まれ得るため、mid だけでは点滅や故障を断定しない。
本判定は信号待ちからの発進許可に用い、横断開始後の状態管理は上位の走行制御が担当する。
`hold_go=true` は一度出した GO を保持する設定であり、信号待ちの既定運用では使用しない。

画像や検出結果の配信が途絶した場合、判定履歴は時間で消えず、STOPも自動配信しない。
新しい検出メッセージで更新し、有効・無効の切替で履歴を初期化する。
複数の信号がある場合は最大スコアの既知候補で判定し、自車の進路に対応する灯器を選ぶ処理はない。
詳細な判定と異常時の動作は[詳細設計書](docs/traffic_signal_recognizer_詳細設計書.md)を参照する。

## 開発・テスト
ROS 非依存ロジックは `tests/test_signal_recognition_core.py` で確認します。

```bash
cd <ros2_ws>
pytest src/traffic_signal_recognizer/tests
colcon build --symlink-install --packages-select traffic_signal_recognizer
colcon build --packages-select traffic_signal_recognizer
```

## トラブルシューティング
- `/sig_recog` が publish されない場合は、`/recog_flag` が `1` で publish されているか確認してください。
- `/perception/traffic_signal/detections` が流れない場合は、`traffic_signal_perception.launch.py` の `model_path` と `/recog_flag` を確認してください。
- GO 判定が出にくい場合は、モデルの class id / class name と `green_class_ids`、`red_class_ids`、`confidence_threshold` の対応を確認してください。
