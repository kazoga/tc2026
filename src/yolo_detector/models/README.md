# YOLO モデル

| ファイル | 用途・形式 | クラス |
| --- | --- | --- |
| `tc2026_best_yolov8.pt` | 信号統合 launch と 5 Hz サンプルの YOLOv8 モデル | `0: red`、`1: green`、`2: mid`（両灯消灯） |
| `traffic_signal_best.pt` | YOLOv5 の信号モデル | `0: red`、`1: green` |
| `best.pt` | 看板検知の PyTorch モデル | モデル内の名前表に従う |
| `best_ncnn_model/` | 看板検知の NCNN モデル | モデル内の名前表または `class_names` に従う |

信号統合launchと5 HzサンプルのYOLOv8入力は幅 640×高さ 480 とし、リサイズ・余白追加を行わない。
`mid` は赤・青とも消灯した状態であり、信号待ちの判定では STOP にする。
学習データ、信号の検出率、誤検出率は本ディレクトリのファイルだけでは保証しない。

`setup.py` はモデルを install/share 配下へ配置する。モデル追加後は `yolo_detector` を
ビルドする。launch の `model_path` で別ファイルを指定する場合は絶対パスを推奨する。
YOLOv5 モデルは現在の Ultralytics YOLOv8 呼び出しでは使用できない。
