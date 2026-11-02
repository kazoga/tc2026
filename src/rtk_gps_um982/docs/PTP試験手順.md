# PC・GNSS・MID360の時刻配信と確認手順

## 構成

NTP同期は走行の必須条件ではない。未同期・同期喪失・品質低下を理由とする起動待ち、減速、停止は行わない。
PCはchronyで外部NTPへの同期を試み、icart-clock.serviceはNTPの状態と独立してPC時計をsoftware PTPでMID360へ配信する。
外部NTPを利用できない間も、専用LANとptp4lが利用できれば配信を継続する。
GNSSは受信機が送るGGAの測定時分秒とRMCの日付からUTCを構成し、ROSメッセージへ付ける。
USB到着時刻を測定時刻に置き換えない。GNSSのRMCはchrony SOCKへ渡すが、noselectのためPCの同期元には使わない。

```mermaid
flowchart LR
    N[外部NTP・利用可能時] --> C[chrony / PC時計]
    C --> P[icart-clock / ptp4l]
    P --> L[MID360 点群・IMU]
    G[UM982 GGA・RMC] --> U[測定UTCのROSメッセージ]
    L --> F[FAST-LIO・融合]
    U --> F
    P -.診断情報.-> D[GUI状態表示]
```

| 接続・設定 | 値 |
|---|---|
| LiDAR専用NIC | enp0s31f6 |
| PCのLiDAR側IP | 192.168.1.5 |
| MID360 IP | 192.168.1.201 |
| PTP | UDPv4、E2E、domain 0、two-step、software timestamp |
| PTP互換形式 | ptp_minor_version 0 |
| GNSS | stamp_source=gnss_utc、transport_delay_ms=0、time_sync.enabled=true |
| chrony SOCK | /run/chrony/um982.sock、UM98、noselect |
| 外部NTP問い合わせ間隔 | maxpoll 7（最大128秒）。診断の鮮度上限は256秒 |
| 状態ファイル | /run/icart-clock/status.json |

PTPマスターはPCで、ptp4lはPC時計を補正しない。phc2sysは使わない。
専用LANに別のPTPマスターを置かない。GNSSのシリアルを開くノードは1つにする。

## 自動処理とGUI操作

1. PC起動でchronyとicart-clockサービスが起動する。PTPサービスはchronyや外部ネットワークの起動完了を待たない。
2. 専用LANのリンクがあり、ptp4lが利用できれば、NTP未同期でもPTPを配信する。
3. GUIの「起動・設定」で環境「実機」と作業・場所・経路などを選び「一斉起動」する。
4. 共通bringupはGNSS・LiDAR・車輪ドライバ・FAST-LIO・融合・走行制御を、時刻同期の成立を待たずに起動する。
5. 走行は利用者が別の開始操作で行う。NTP状態は走行開始・速度制限・停止の条件に使用しない。

GUIの「ログ記録」はreal_survey→survey→bringup、「自律走行」はrecorded_route→bringupを通る。
ICP自律走行ではicp_routeがrecorded_routeへICP設定を渡す。
時刻診断サービスの終了や状態ファイルの欠落も、共通スタックの終了条件には使用しない。

外部NTPの未選択・応答喪失・誤差拡大、chronycの不在・タイムアウト、パケット時刻診断の異常ではPTP配信を止めない。
専用LANのリンク断ではPTPを停止し、リンク復帰時に自動再開する。ptp4l自身が終了した場合も自動再起動する。
NTPが復旧したときに利用者が走行スタックを再起動する必要はない。
実際のセンサデータ欠落、位置推定の異常、障害物、手動操作の有効化ボタンなどは、それぞれの制御条件に従う。

LiDARが取得を開始した後でもPTPへ同期できる。同期前の取得済みデータの時刻は遡って修正されない。

## 診断値

以下は状態表示と時刻品質調査のための条件であり、走行・PTP配信を制限する条件ではない。

| 対象 | 診断条件 |
|---|---|
| NTP時刻源 | 外部サーバが選択済み（^*）、直近応答成功、Leap status=Normal |
| NTP鮮度 | 2ポーリング周期以内。下限16秒、上限256秒 |
| PC残補正 | 絶対値5 ms以下 |
| NTP推定誤差上限 | 絶対残補正＋root delay/2＋root dispersionが35 ms以下 |
| 点群・IMU | 両方time_type=1、直近5秒内に4秒以上の継続データ |
| 受信継続 | 最新受信から0.2秒以内、受信間隔の最大0.2秒以下 |
| パケット時刻 | カーネル受信時刻との差が−1〜10 ms |
| 逆行 | 過去最大時刻から0.1 ms以下はminor_backwardsへ記録。それ以上は10秒間診断を未成立とする |
| GUIの状態確認 | clock_source=ntp、同じboot ID、状態更新から3秒以内 |

センサデータのタイムスタンプそのものは書き換えない。
状態形式はstatus_version=3、motion_gate_enabled=falseとする。
clock_readyはPC時計の診断、link_readyは専用LAN、ptp_runningは配信プロセスの稼働、packet_readyはパケット時刻の診断を示す。
readyは時計・PTP稼働・パケット時刻の診断結果をまとめた値で、起動許可や走行許可を表さない。
tools_readyとcheck_errorで確認処理の異常を、clock_errorでchronycの実行エラーを確認できる。

## GUI表示

PyQt5 GUIの実機モードでは、診断条件の未成立を全タブ上部へ表示する。1秒周期で状態を確認する。
NTP未成立、PTP配信待ち、点群・IMUの時刻未確認、専用LAN未接続、状態情報の欠落・更新停止を区別する。
一度成立した後の異常は「時刻同期が失われました」と表示し、正常復帰で表示を消す。
NTP状態による起動待ち・減速・停止を行わない旨は警告欄の説明に表示する。
シミュレーションでは表示しない。表示処理は時計や走行指令を変更しない。
状態形式が一致しない場合はサービスの更新を案内する。GUIコード更新の反映にはGUIの再起動が必要。

## 初回導入

走行・位置推定プロセスを停止した状態で、ワークスペースから実行する。
設定の適用には管理者権限が必要。ROSノードとGUIは一般ユーザーで起動する。

```bash
source install/setup.bash
ros2 run rtk_gps_um982 prepare_clock_host --user nkb --output log/clock_setup
sudo bash log/clock_setup/apply-host.sh
sudo bash src/rtk_gps_um982/tools/install_clock_service.sh enp0s31f6 192.168.1.201
```

prepare_clock_hostの出力先は新規ディレクトリを指定する。
apply-hostはchrony設定と権限を準備し、makestepを無効化して時計をslewで補正する。
install_clock_serviceは設定を退避し、RMCをnoselectに設定し、サービスを登録・起動する。
既存のserver/pool/peer行には診断用の問い合わせ間隔としてmaxpollを最大7に設定する。
minpollが7を超える場合も7に揃え、include/confdir/sourcedirの参照先も処理する。
この設定は走行の許可条件ではない。設定の構文検証に失敗した場合は変更を戻す。
第2引数を省略した場合もLiDAR IPは192.168.1.201となる。
以後の通常起動にsudoやPTPの手動起動は不要。

SOCKのアクセス権はchronyの起動時に付与する。RuntimeDirectoryMode=0750と特権ExecStartPostを使用する。
PTP管理ソケットは/run/icart-clockに置く。UFW有効時は専用NIC・LiDAR IPのUDP 319/320を許可する。
このPCではNetworkManagerのchrony dispatcherがネット接続変化時にchronyc onofflineを実行する。

## 導入済みサービスの更新

走行・位置推定を停止し、ワークスペースで実行する。

```bash
sudo bash src/rtk_gps_um982/tools/update_clock_service.sh
```

この操作はPTP・診断コードとサービスの起動順序を更新し、icart-clockだけを再起動する。
chronyの設定・時刻源は維持する。原本は表示される/var/backups/robot-clock-update-*へ保存する。
サービスの稼働と新しい診断形式を確認し、更新に失敗した場合は退避したコード・設定の復元を試みる。
成功判定にNTP同期やセンサ接続は要求しない。コード配置中はPTP配信が一時停止する。
専用LANが接続されていればNTP状態に関係なく配信が再開する。
apply_clock_continuity.shも同じ更新処理を実行する。

ROS側の変更はcolcon buildでicart_bringup、rtk_gps_um982、robot_consoleへ配置し、GUI・共通スタックの次回起動から適用する。
更新後はstatus_version=3とmotion_gate_enabled=falseを確認する。

## ロボットを動かさない確認

```bash
systemctl is-enabled chrony icart-clock
systemctl is-active chrony icart-clock
chronyc -n sources
chronyc tracking
cat /run/icart-clock/status.json
```

サービスのactiveは同期品質を保証しない。NTP未同期時のclock_ready=false、ready=falseは診断結果であり、走行を禁止しない。
ptp_runningは専用LAN接続時にtrueとなることを確認する。
gnss_clock_ready=falseはNTP運用で正常。precision_verified=falseは絶対精度を独立検証していないことを示す。

センサのみ必要な場合は、生成済み実機sessionを指定する。

```bash
ros2 launch icart_bringup clock_sensors.launch.py session_directory:=/path/to/session
```

このlaunchは車輪や融合を起動しない。既存GNSS/Livoxノードとの二重起動を避ける。
生パケット監視はAF_PACKETで行い、ROSドライバのUDP受信ポートを占有しない。

## 精度と確認範囲

NTP未同期時はPC時計のUTCからのずれを保証できない。PTP配信の継続も絶対UTC精度の保証ではない。
GNSSと融合の間は測定時刻順に処理し、0.35秒のバッファとLIO内挿で到着の遅れを扱う。
時刻の不一致による測位データの利用可否は、NTP状態による走行制御とは別に判定する。

手動・自律の起動構成、NTP未同期でのPTP開始、同期喪失・確認処理エラー時の継続、専用LAN復帰時の再開、
GUIの未成立・喪失・復帰・模擬時非表示は自動試験で確認する。
NTP断を伴う実機走行・長時間運用、独立基準による絶対精度は未検証。

連続運用の安定性は未認定である。実機測定で点群タイムスタンプの微小逆行が発生し、
原因（順序入替かLiDAR時計補正か）は未確定である。IMU側では発生していない。
再発しない測定も得ているが、それを安定性の根拠として扱わない。
逆行を許す方向への閾値緩和は行わない。

絶対精度も未認定である。chronyの残補正量はサブmsまで収束するが、これはUSB RMC受信
遅延を含む基準への収束であり、真の偏差ではない。独立NTP源との差はおよそ30〜40 msで、
1 m/sなら3〜4 cmの位置差に相当する。暫定目標の10 ms級を満たしたとは判定しない。
`precision_verified=false` はこの状態を示す。独立基準によるUSB RMC遅延の評価と校正が
必要であり、根拠のない固定補正値は入れない。

## 参照

- [全体構成](../../../docs/時刻同期設計.md)
- [共通起動設計](../../icart_bringup/docs/共通起動設計.md)
- [chronyの監視値](https://chrony-project.org/doc/4.4/chronyc.html)
- [LinuxPTP](https://www.linuxptp.org/documentation/ptp4l/)
- [Livox時刻同期](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html)
