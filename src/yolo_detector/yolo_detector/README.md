# YOLOv8 5 Hz サンプル

## 概要

`yolov8_5hz_sample_node.py` は付属の信号認識モデルを CPU で実行する ROS 2 Jazzy 向けの
サンプルである。最新画像を 0.2 秒周期で検知し、検出結果と重畳画像を配信する。
元の `yolo_node.py` と統合 launch はこのサンプルを起動しない。
閲覧用の操作要約は [PDF](YOLOv8_5Hzサンプル説明.pdf) にもまとめている。

## 前提

- 同じ階層の `.venv/` を使用する。
- モデルは `../models/tc2026_best_yolov8.pt`。クラスは `0: red`、`1: green`、`2: mid`（赤・青とも消灯）である。
- ROS 依存は `rclpy`、`sensor_msgs`、`cv_bridge`、`vision_msgs` である。
- Python の依存はワークスペース直下の [requirements.txt](../../../requirements.txt) で管理する。

確認済みの組み合わせは Python 3.12、Ultralytics 8.3.233、PyTorch 2.5.1 CPU、
torchvision 0.20.1、NumPy 1.26.4 である。
この PC では推論ライブラリとローカルの `vision_msgs` オーバーレイを `.venv/` 内に配置している。
起動スクリプトが ROS、仮想環境、オーバーレイを自動で読み込む。
仮想環境は Git 管理対象外であり、リポジトリの clone だけでは再現されない。
別環境では ROS 依存と requirements.txt の Python 依存を導入する。

起動時のモデル読み込みはローカルファイルのみを使用する。自動ダウンロードや pip install は行わない。

## 起動と終了

ワークスペース直下で実行する。ソースから起動するため colcon build は不要である。

```bash
bash src/yolo_detector/yolo_detector/run_yolov8_5hz_sample.sh
```

`/usb_cam/image_raw` が配信されている必要がある。カメラドライバは利用者が別途起動する。
静止画配信や rosbag 再生も入力に使用できる。終了は `Ctrl+C` で行う。

パラメータは起動時に指定する。実行中の動的な変更は反映しない。

```bash
bash src/yolo_detector/yolo_detector/run_yolov8_5hz_sample.sh \
  --ros-args -p image_topic:=/camera/image_raw -p cpu_threads:=1
```

## 入出力と動作

| 方向 | 既定 topic | 型 | QoS |
| --- | --- | --- | --- |
| 入力 | `/usb_cam/image_raw` | `sensor_msgs/msg/Image` | RELIABLE・depth 1 |
| 出力 | `/sample/traffic_signal/detections` | `vision_msgs/msg/Detection2DArray` | RELIABLE・depth 1 |
| 出力 | `/sample/traffic_signal/detection_image` | `sensor_msgs/msg/Image` | BEST_EFFORT・depth 1 |

自動処理は、最新の受信画像の保持、0.2 秒周期の検知、元画像座標での矩形と重畳画像の配信である。
両出力の header は元画像の stamp/frame_id を引き継ぐ。同じ受信メッセージは再検知しない。
入力が 5 Hz 未満の場合、出力も低下する。5 Hz はタイマー設定であり、
処理に 0.2 秒以上かかる場合の出力周期を保証しない。

入力は幅 640×高さ 480 の 3 チャンネル画像を使用する。BGR 変換後、
空間的なリサイズ・切り出し・余白追加を行わず、モデルへ `(1, 3, 480, 640)` で渡す。
RGB へのチャンネル変換と 0～1 への正規化は行う。異なる寸法のフレームはスキップする。
重畳画像も幅 640×高さ 480 である。入力サイズを変えるパラメータは設けない。
ROS コールバックは 1 スレッドで実行する。`cpu_threads` は ROS のスレッド数ではなく、
PyTorch の CPU 演算スレッド数を指定する。

## パラメータ

| 名前 | 型 | 既定値・用途 |
| --- | --- | --- |
| `model_path` | string | スクリプト基準の `../models/tc2026_best_yolov8.pt` |
| `image_topic` | string | `/usb_cam/image_raw` |
| `detections_topic` | string | `/sample/traffic_signal/detections` |
| `annotated_image_topic` | string | `/sample/traffic_signal/detection_image` |
| `confidence_threshold` | double | `0.8`。範囲 0～1 |
| `cpu_threads` | int | `4`。PyTorch の CPU 演算スレッド数 |
| `max_image_age_sec` | double | `1.0` 秒。受信時点からの経過時間の上限 |

相対パスを明示した場合は実行時のカレントディレクトリを基準とする。

## 異常時と復旧

- モデル・依存の不足、クラス対応の不一致や設定値の不正は起動失敗になる。
- 入力が無い場合、処理済み画像しか無い場合、古い画像しか無い場合は配信しない。
- 画像変換や推論に失敗したフレームはスキップする。エラー表示は最大 5 秒ごとに行う。
- 新しい正常な画像を受信すると、次のタイマーで処理を再開する。
- 空の検出配列は「推論したが検出なし」、配信途絶は「新しい結果なし」を表す。
  サンプル自体は GO/STOP や入力途絶時の停止判断を行わない。

## 統合 launch の起動

既存の YOLO ノードと信号判定ノードをまとめて使う場合は、事前に両パッケージを
ビルドし、次の起動スクリプトを実行する。

```bash
bash src/yolo_detector/yolo_detector/run_traffic_signal_perception.sh
```

ROS・ワークスペースの install・隣接する仮想環境とオーバーレイを自動で読み込む。
YOLO 用 Python を launch 引数で指定する。画像配信と `/recog_flag=1` の配信は利用者が行う。
終了は `Ctrl+C`。モデル・依存の不足は起動失敗となる。
この起動経路は既存の `yolo_node.py` を使い、サンプルとは画像保持・並行処理が異なる。
詳細は [信号認識 README](../../traffic_signal_recognizer/README.md) に記載する。

## 確認と信号判定への接続

利用者は別の ROS 環境を読み込んだ端末で出力周期を確認する。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic hz /sample/traffic_signal/detections
```

5 Hz 以上の画像入力と十分な処理余裕がある場合、出力はおおむね 5 Hz になる。
入力画像の配信側は RELIABLE に対応させる。BEST_EFFORT 配信のみのカメラは接続できない。
重畳画像の購読側は BEST_EFFORT に対応させる。

GO/STOP が必要な場合は、利用者が既存の信号判定ノードを別途起動する。
サンプルは `/recog_flag` を購読せず検知を継続し、信号判定ノード側で判定を有効化する。

```bash
source install/setup.bash
ros2 run traffic_signal_recognizer traffic_signal_recognizer --ros-args \
  --params-file src/traffic_signal_recognizer/params/default.yaml \
  -p detections_topic:=/sample/traffic_signal/detections
```

信号待ちでは `hold_go=false` を使用する。判定ノードは `mid` を消灯として保持し、
STOP として青の連続判定を途切れさせる。再度 GO になるには green が 3 回連続で必要である。
red と未検出も STOP だが、未検出は `unknown` として区別する。
横断開始後の走行状態の管理は上位の走行制御が担当する。

有効化方法は [traffic_signal_recognizer README](../../traffic_signal_recognizer/README.md) を参照する。

自動試験は実モデルと仮想画像、隔離した ROS domain を使用し、矩形のメッセージ化、header、
出力周期、入力停止時の配信停止、不正画像からの復旧を確認する。
実カメラでの信号検出精度と GPU/NPU は未確認である。

この PC の CPU・4 演算スレッド・640×480 で確認したサンプルの値は次のとおりである。
信号の映っていない屋外 rosbag の約 30 秒を用い、モデルの精度は評価していない。

| 項目 | 確認値 |
| --- | --- |
| 通常再生の検知出力 | 4.96 Hz（入力 4.98 Hz） |
| 倍速再生の検知出力 | 5.01 Hz（入力 10.00 Hz） |
| 通常再生の CPU 使用 | 1.05 コア相当、8 コア全体の約 13.1% |
| 通常再生のプロセスメモリ | 最大 RSS 約 387 MiB |

入力停止後に配信が止まり、新しい画像で再開すること、header と 640×480 の出力寸法を
保持することも確認している。測定値はこのサンプルのものであり、統合 launch の
既存 `yolo_node.py` は別の実行構成である。

rosbag でも画像入力と停止・再開の動作を確認できる。サンプルと再生側の両端末で
同じ `ROS_DOMAIN_ID` を設定し、画像 topic のみを選んで再生する。
`<bag_dir>` は利用する rosbag のディレクトリに置き換える。

```bash
source /opt/ros/jazzy/setup.bash
ros2 bag play <bag_dir> --topics /usb_cam/image_raw \
  --playback-duration 30 --disable-keyboard-controls
```

信号が映っていない映像では、出力周期や画像処理の確認はできるが、信号の検出率は評価できない。
信号以外の物体が検出される場合があるため、検出結果だけから信号の存在を保証しない。

既存ノードの運用は [パッケージ README](../README.md) を参照する。
