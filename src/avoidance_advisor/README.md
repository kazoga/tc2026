# avoidance_advisor

## 概要

停止時の写真履歴とLiDAR層観測をGPTへ渡し、固定物・人・ロボット・不明の分類を返すaction server。
Codex CLIの保存済みChatGPT認証を使う。分類はGPT-6.1 TerraのFast・low、最終回復はGPT-6.1 SolのFast・mediumを要求する。
固定物は回避提案、人・ロボット・不明は待機提案へ正規化する。静止した人やロボットも待つ。
信号停止点の一つ前の停止線への接近区間では、対象の種類によらず待機提案を60秒に正規化する。人・ロボットと分類された場合だけsignal_wait_queue=trueとする。
列の追越し禁止は走行側が経路条件でも検査する。
通常回避の方向と移動量はroute_followerが最新の観測から決める。最終回復では最大3個の自由点と既存復帰点1個を提案し、走行側で採否を検査する。
固定物の分類とは別にnearby_actor_possibleを返す。直前10秒の近い進行帯に人・ロボットがいて、
通過を確認できなければtrueとし、固定物と分類されても待機を優先する。待機は通常20秒、待機列60秒とする。


## 起動

```bash
colcon build --packages-select avoidance_advisor
source install/setup.bash
codex login status
ros2 launch avoidance_advisor avoidance_advisor.launch.py
```

共通bringupでは層ノードと一緒に既定で起動する。単独起動では画像と数値を一括した
`/obstacle/layer_observation`（ObstacleLayerObservation）とcamera_topic
（既定 /usb_cam/image_raw）を供給する。認証・ネットワーク・利用枠が必要である。
写真とLiDAR画像はクラウドの推論へ送信される。

## 入力と保存

カメラは直前約12秒から最大4枚を時刻順に選び、画像引数で直接添付する。自己位置で補正したscan履歴の画像・数値も添付する。
最新写真は2秒以内、現在の層画像・層数値に寄与した各層の最古の観測は1秒以内、
写真と寄与観測の時刻差は設定内であることを要求する。層画像と数値は同一メッセージから固定する。
新しいscanと混在しても古い点群を採用せず、同じ観測の再配信で有効期限を延長しない。
古い履歴写真は動きの比較に使う。さらに最大35秒前までの履歴から、
現在の近傍反射と空間的に整合し、接近時の外観を見やすい写真と、その約2秒前の写真を最大2枚追加する。
写真は最大6枚で、選択候補は静的な位置対応の仮説であり、物体の同一性の保証ではない。LiDARは層画像と距離・幅の数値であり、生点群全量ではない。
入力不足・古い入力・変換失敗では分類を成立させない。
観測時刻範囲を持たない層数値は採用しない。bag再生では元のscan・点群を層ノードへ入力し、
観測時刻付きの層画像・数値を生成する。

要求ごとの作業ディレクトリに写真、layers.png、observations.json、advice_schema.json、
scan_history.png、必要ならcamera_target_before.png・camera_target.png、classification_instructions.txt、prompt.txt、stdout.txt、stderr.txtを保存する。
request_idでaction結果と照合できる。既定の保存先はOSの一時ディレクトリ配下である。

## 設定

実際の値はparams/default.yamlを正とする。

| 設定 | 既定値 | 動作 |
| --- | --- | --- |
| enabled | true | falseなら要求を拒否する |
| cli_command | Codex exec、Fast、low | {prompt}を要求文、{images}を画像引数へ展開する |
| cli_timeout_sec | 8.0 | CLI起動・通信・推論を含む打切り秒数 |
| workspace_root | 空 | 空ならOSの一時ディレクトリ配下 |
| keep_workspace | true | 要求の入力と結果を保持する |
| min_confidence | 0.5 | 分類採用の確信度下限。較正済みの精度ではない |
| default_wait_sec | 20.0 | 互換設定。分類による待機はmax_wait_secで返す |
| max_wait_sec | 20.0 | 人・ロボット・不明の通常待機提案値 |
| signal_queue_wait_sec | 60.0 | 信号待機列の待機提案値 |
| image_max_age_sec | 35.0 | 履歴写真を採用する最大経過秒数 |
| camera_max_age_sec | 2.0 | 最新写真のヘッダ時刻の最大経過秒数 |
| observation_max_skew_sec | 2.0 | 現在の写真・層画像・層数値の最大時刻差 |
| scan_offset_x_m | 0.075 | scan原点の車体前方位置[m]。取付位置と合わせる |

分類は最大1件を非同期で実行し、取消し・期限超過で子プロセスも終了する。
空出力・拒否・異常終了・低確信度はadvice_valid=falseを返す。
走行側は停止確認から10秒で回答待ちを終え、失敗時も通常20秒・待機列60秒で再評価する。待機列では固定物・不明の場合に回避を検討し、人・ロボットの追越しは抑止する。
このノード単独では走行指令を出さない。

待機列再評価ではprevious_actor_absentを返す。以前の待機対象の退出を新しい観測で確認できた場合だけtrueとする。
RequestAvoidanceAdviceのpurposeはclassify / queue_recheck / recovery、context_jsonは経路・路面・失敗履歴を持つ。
recoveryのresultはrecovery_plan_jsonであり、waypoints、rejoin_index、rationaleを持つ。
terrain_precheck=falseでは路面・scanを参考情報として扱い、未観測や路面支持不足だけで案を断念しない。
復帰indexは、走行側がルート順と進行方向で限定したrejoin_candidatesから選ぶ。
走行側は障害物停止時に同じ進行区間の近いWPへ復帰する。

| 設定 | 既定値 | 動作 |
| --- | --- | --- |
| recovery_model | gpt-6.1-sol | 最終回復のモデル |
| recovery_reasoning_effort | medium | 最終回復の推論強度 |
| recovery_cli_timeout_sec | 28.0 | 最終回復のCLI打切り秒数。Fastを明示する |

## 確認

```bash
python3 -m pytest src/avoidance_advisor/tests
```

分類から待機・回避への遷移はroute_followerの試験で確認する。
ログでの分類・時間評価と、実機での通過成功は別の確認である。
詳細は[詳細設計書](docs/avoidance_advisor_詳細設計書.md)と
[AI助言による障害物回避](../../docs/AI助言による障害物回避.md)を参照する。
