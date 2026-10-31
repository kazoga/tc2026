# GNSS・PC・MID360・FAST-LIOの時刻配信

PCのchronyは外部NTPへの同期を試み、icart-clockはPC時計をsoftware PTPでMID360へ配信する。
NTPの未同期・喪失・品質低下は起動待ち・減速・停止の条件にしない。
GNSSは受信機の測定UTCをメッセージに保持する。USB到着時刻はPC時計の基準に使わない。

```mermaid
flowchart TD
    A[PC起動] --> B[chrony / 外部NTPへの同期を試行]
    A --> C[icart-clock / 専用LAN接続時にPTP配信]
    C --> L[MID360へPC時計を配信]
    D[GUIで一斉起動] --> E[センサ・車輪・位置推定・走行制御]
    B -. 診断情報 .-> W[GUIの状態表示]
    C -. 診断情報 .-> W
```

PTP配信は専用LANのリンクとptp4lが使用可能なら自動開始する。
NTP応答の欠落、品質低下、chronycの応答失敗でもPTP配信を継続する。
専用LAN断ではPTP配信が停止し、リンク復帰後はNTPを待たずに再開する。
GUIの一斉起動はNTP・PTPの同期成立を待たずに進む。走行開始は利用者が操作する。

GNSSはGGAの測定時刻とRMCの日付を使用する。
共通起動ではgnss_utc、transport_delay_ms=0、time_sync.enabled=trueを指定する。
chronyへのRMC入力はnoselect。FAST-LIOとGNSSの融合は測定時刻順の0.35秒バッファを使用する。

点群・IMUのパケット種別、受信差、逆行、受信継続は診断値として扱い、原時刻は書き換えない。
時刻監視はROS起動・速度指令・shutdownを操作しない。状態情報が失われても共通走行系を終了しない。
GUIは実機モードで同期未成立・喪失を表示し、正常復帰で消す。
センサ実データの途絶や自己位置・障害物の判定は、それぞれの制御ノードが担当する。

PC時計とGNSS測定UTCの整合性、融合精度、絶対時刻精度は別途確認する。
NTP状態を走行判定に使わないことは、測定時刻や位置の精度保証を意味しない。
詳細な設定値、初回導入、確認コマンドは
[時刻配信と確認手順](../src/rtk_gps_um982/docs/PTP試験手順.md)を参照する。
