# ICP自己位置推定

固定ENU地図にFAST-LIOのIMU座標点群を点・平面ICPで照合する。LIO相対移動で次の姿勢を予測し、地図照合で補正する。`small_gicp` 1.0.1、NumPy、SciPyを使用する。

GNSS系と同じ`/localization/pose_enu`（`geometry_msgs/PoseWithCovarianceStamped`、map座標の制御基準点姿勢）を出力する。実機の基準点は車軸中心、現在の模擬車体は`icart_mini`のmodel原点である。経路追従・停止線処理・速度制御のロジックは共通。GNSS版と同じ`route_directory`を指定し、ウェイポイントの座標・番号・停止属性・道幅をそのまま使う。地図manifestと経路projectionの原点・方位・座標系の一致を起動時に検査する。

## 入出力

|用途|トピック|
|---|---|
|IMU body点群|`/cloud_registered_body`|
|同時刻のLIO姿勢|`/lio/odometry_raw`|
|初期位置待ち・LIO復旧時のGNSS初期値|`/rtk_gps/fix`、`/rtk_gps/rtk_status`|
|利用者が設定する初期位置|`/initialpose`（map座標の制御基準点、Z・傾斜も含む）|
|共通自己位置|`/localization/pose_enu`、TF `map → base_link`|
|診断JSON|`/localization/icp_status`（`std_msgs/String`）|

速度指令・走行許可・経路操作トピックは配信しない。GNSS系とICP系は同時起動せず、起動設定でどちらか一方を選ぶ。共通launchのICPモードはnavigatorの自律指令を既存muxへ接続する。既存のdriver制限、障害物処理、手動切替、指令途絶監視はそのまま使用する。

模擬環境のmodel原点は水平接地時の車軸直下に相当し、真値比較も同じ点を使う。
配信するTFの`base_link`はこの制御基準点であり、SDF内の車体箱link `base_link`とは異なる。
LiDAR/IMU・アンテナの取付値は各環境の基準点から与える。
座標の対応は[共通起動設計](../icart_bringup/docs/共通起動設計.md#目的構成)を参照する。

## 初期位置と追跡

`initialize_from_gnss=true`（既定）のとき、初期位置待ちでは同時刻の新鮮なFIXと方位から初期値を設定する。
起動直後に加え、LIOの連続性が失われて推定姿勢を無効化した後も、その時点のFIX位置から自動で照合し直す。実機共通起動のUM982は `gnss_seed_quality=fix_hdop` を使い、FIX・衛星20以上・0<HDOP<=1・補正齢0〜1.5秒・0<方位標準偏差<=3度を要求する。HDOP換算のNavSatFix共分散は実測誤差として初期候補の判定に使わない。
単独起動の既定 `receiver_covariance` は既知の水平標準偏差0.3 m以下を要求し、受信機由来の共分散がある配信元向けである。どちらも受信時の鮮度と同時刻の位置・品質を確認し、ICP照合が成立してから自己位置を配信する。主アンテナ位置のレバーアームを補正し、高さ・傾斜は地図の車体姿勢アンカーから設定する。地図ZにGNSS高度を直接代入しない。アンテナ間隔の設定値を実測値とみなした選別は行わない。

`initialize_from_gnss:=false`の場合、または利用者が位置を設定したい場合は`/initialpose`を与える。地図座標と取付位置を確認し、ICPで地図との一致を確認してからpose配信を始める。

有効な推定姿勢がある間は地図照合とLIO予測を使う。ICP補正を採用できない点群ではLIOの相対移動を使って推定を続け、診断状態を`LIO_PREDICTION`とする。
この状態の推定姿勢や、利用者が設定した照合待ちの初期値を新しいGNSS値で置き換えない。
LIOそのものが途絶した場合は新しいposeを配信しない。

受理した連続raw LIOのstamp差を`dt`秒とし、次のいずれかでLIOの連続性が失われたと判定する。

- 親フレーム`header.frame_id`の変更。
- `dt > 0.5`秒。位置・向きが変わらなくても、この時刻間隔で失効する。
- 相対並進の大きさが`3 × dt + 0.05` mを超える。
- 相対回転角が`2 × dt + 0.05` radを超える。

この場合は推定を無効化し、診断理由を`lio_discontinuity_wait_gnss_fix`としてpose配信を停止する。
`initialize_from_gnss=false`では`lio_discontinuity_set_initialpose`となる。
不正なLIO姿勢も`invalid_lio_pose`として無効化する。stampが増えないメッセージは採用しない。
ICP照合品質の不採用と、LIO連続性の失効は別の状態である。
復旧時はLIO入力が安定し、同時刻の新鮮なFIXと有効な方位が届くと、現在位置を初期候補にする。
アンテナ位置の補正と地図の高さ・傾斜を適用し、同時刻のLIO・点群とのICP照合が成立してから
`ICP_TRACKING`へ進んでposeを配信する。FIXだけで照合成立や走行開始とはしない。
`initialize_from_gnss=false`、FIX・方位の品質不成立、地図高さが曖昧な場合は
利用者がmap座標の`/initialpose`を与える。手動候補はGNSSで上書きしない。
このノードは開始入力や速度指令を送らない。自己位置の成立を確認して、共通走行側の開始・再開操作を行う。

ICP採用条件は、地図まで0.5 m以内の一致率60%以上、距離中央値0.3 m以下、100対応以上、正規化情報行列の最小/最大固有値比0.0001以上、収束、補正量0.8 m以下・回転8度以下。初期照合の3次元補正量上限は2 m。0.5秒より古い処理結果は採用しない。未採用でも走行側の状態を変更しない。

これらは照合条件であり、絶対位置精度の保証ではない。pose共分散は固定の参考値に未補正時間に応じた増分を加えたもので、測量誤差を推定した共分散ではない。診断には状態、出力の有無、測定時刻、地図補正からの経過時間、照合指標を出す。

## 起動

通常ワークスペースの`install/setup.bash`を読み込んだGUIで「起動・設定」を開き、実行環境「実機」・作業「自律走行」・自己位置「ICP」を選んでプリセットを適用する。「実機・ICP地図照合走行」の設定を確認して一斉起動する。GNSS系から切り替える際は現在の走行を停止し、起動中の構成を終了してから切り替える。

GUIと`icp_route.launch.py`の初期値は共通である。ルート・地図の配置先はワークスペースを基準に示す。
別PCへ移す場合は起動引数の参照先を実際の保存先へ変更する。

|設定|初期設定・配置先|
|---|---|
|記録ルート|`maps/tsukuba2026_registered_5m/route/`：つくば1,525点の間引きルートを採取session付きの形式へ配置したもの|
|地図manifest|`maps/tsukuba2026_base/map_manifest.json`|
|small_gicpディレクトリ|`icp_backend_python_path`で指定する既存のPython拡張配置先。実行PythonのABIとの一致が必要|
|走行設定の保存先|`auto`：ルートの場所に対応した `maps/inagi/runs/日時/session/` または `maps/tsukuba/runs/日時/session/`|

経路データの原本と間引き条件は[つくば2026 間引きルート](../route_planner/routes/tsukuba2026_5m/README.md)を参照する。
Git管理する分割CSVと、`route_directory`へ渡す採取session付きの単一CSV形式は異なる。
`maps/`配下の記録ルート・地図はGit管理外のため、cloneだけでは揃わない。
GNSS系との比較では同じ記録ルートを選ぶ。保存済みの利用者設定があればそちらを優先し、
既存sessionの経路を自動更新しない。保存先が未接続、必要ファイルが不足、地図と経路の投影が
不一致の場合は起動できない。保存先・設定を確認して再度起動する。

```bash
ros2 launch icart_bringup icp_route.launch.py \
  output_root:=auto
```

共通launchは`localization_mode:=icp`またはsessionの同名設定でも選択できる。GNSS系は`gnss`を指定する。
模擬環境でも同じノード・登録処理・品質閾値を使う。模擬センサはFAST-LIOのbody点群とraw LIOへ
接続し、取付設定だけを模擬車体の値に合わせる。設定生成と期限付きの走行評価は
[共通起動](../icart_bringup/README.md)と[模擬評価手順](../obstacle_route_sim/README.md#期限付き自律走行評価)を参照する。
GUIの「運行」で地図読み込み・初期照合と自己位置の配信を確認して「自律走行を開始 / 再開」を操作する。
地図読み込み・初期照合中はposeが出ない。GUIは新鮮なICP診断と自己位置の成立を開始条件にし、
診断の未受信・途絶時も開始を受け付けない。追跡開始後の照合不良は上記のLIO予測として扱う。

small_gicpを通常のPython環境に追加する必要はなく、隔離された既存のPython拡張を`icp_backend_python_path`で指定できる。拡張は実行するPythonのバージョン・CPUに一致する必要がある。

## 地図manifest

つくば2026のベース地図は `/home/nkb/colcon_ws/maps/tsukuba2026_base/` に置く。
RTK FIX拘束付きの3,679,002点のENU点群で、ICPが読む `map_enu_xyz_intensity.npy`、
閲覧用の `map_rtk_constrained_enu.pcd`・`.ply`、初期化用の `base_anchors.npy` を同梱する。
`projection.yaml` は対応ルートと同じ投影、`hardware.yaml` は作図時の取付設定、
`overview.png` は軽量な俯瞰図、`provenance.json` は入力元とファイルのSHA256を示す。
manifest内のファイル参照はこのフォルダを基準とする相対パスで、地図読み込みは実験フォルダに依存しない。
GUIのICP自律走行とCLIの既定地図に使用する。
ワークスペース直下の `maps/` はGit管理対象外で、`COLCON_IGNORE` によりビルド対象からも除外する。
Gitからのcloneだけでは地図は用意されないため、別PCでは地図一式を配置する。
地図一式を別の保存先へ配置する場合は、全ファイルを揃えて `icp_map_manifest` を指定する。
ワークスペースの保存先が変わった場合も参照先を更新する。

JSONの`schema`は1。`projection`に原点緯度・経度・高度、`map_yaw_offset_rad`、`map_frame_id`、`datum`を明示する。`points`と`base_anchors`はそれぞれ`path`・`sha256`を持つ。点群はN×3以上のNPY、アンカーはN×4×4の地図→車軸中心SE3配列。パスはmanifest基準または絶対パス。高さアンカーは初期Z/傾斜の参考であり、XY・yawを記録軌跡へ固定する拘束ではない。アンカーからの水平距離でGNSS初期値を拒否しない。最近傍アンカーの高さ・傾斜を初期値に用い、XY・yawはGNSS値を保つ。高さが曖昧な重複地点ではGNSS初期値を採用しない。

## ルート記録とGNSSとの比較

「実機／ログ記録」はGNSS/LIO融合を使い、既存地図へのICP照合は行わない。
ICPは自律走行で保存済み地図へ自己位置を合わせるために使う。
ログから地図を生成する処理は別機能であり、記録後にFIX拘束・ICP区間接続・ループ閉合を行う。
記録・保存中の挙動は[経路採取](../route_survey/README.md)を参照する。

同じ走行で良好なFIXと正常なICP照合が続く場合、両方式のルートは近くなると期待できる。
FIX表示だけで位置・方位・取付寸法・時刻の誤差が消えるわけではない。
ICP追跡中は現在のRTKへ連続拘束せず、事前にFIX拘束した地図へ照合する。
同じ測位系を地図作成と比較に用いるため、近い結果だけで独立した絶対精度を保証しない。
移動距離に基づく採取時刻は方式ごとに異なり得るため、同番号の点同士だけで比較せず、
ルートの横方向差と同時刻に押した停止点の位置差を比較する。

## 確認済みの数値と範囲

既定地図のオフライン評価では、作図に使っていない同日の3走行のFIX 1,882点について、
ICP姿勢から取付位置を使って換算したアンテナ位置とRTK位置の水平差を集計した。
平均0.0485 m、距離の母分散0.001230 m²、95%点0.1124 m、最大0.2832 m。
GNSS時刻に位置と姿勢を補間し、追加の位置合わせは行っていない。
比較対象はアンテナ位置であり、今回の2種類の記録機能が生成したウェイポイントの直接比較ではない。
同日・同局・部分コースの結果で、別日・独立測量基準に対する絶対精度確認は未実施。
原本は `/media/nkb/TEST/localization_benchmark_20261004/rtk_constrained_map_20261005/summary.csv`。

Core Ultra 7 258Vで6本の実ログから各12秒、合計720枚のFAST-LIO body点群を照合した。
ICP処理は平均3.36 ms、95%点6.69 ms、最大9.99 ms。通常入力の10 Hz周期は100 ms。
既存のオフライン推定位置に小さなずれを与えた初期値で測定しており、
未知位置からの探索・初期化最悪値・全区間の遅延上限を測定したものではない。
FAST-LIO、全ドライバ、GUI、bag保存を同時稼働させた実機負荷は未確認。
記録処理と保存の確認は[route_survey 詳細設計書](../route_survey/docs/route_survey_詳細設計書.md)に示す。

検証は実機DDS・デバイスから隔離して実施する。実機走行は未検証。
実行時に参照地図や走行用ウェイポイントを書き換えない。
