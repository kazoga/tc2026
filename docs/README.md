# ドキュメント案内

現在の構成・操作・制約は、以下の仕様書と各パッケージのREADMEを参照する。
セッションには生成時の設定コピーが保存され、現在のソース設定と同一とは限らない。

## 運用

| 目的 | 文書 |
| --- | --- |
| 全体の構成とデータの流れ | [システム構成](次期システム_アーキテクチャ検討レポート.md) |
| GUIの操作・開始条件 | [操作手順](../src/robot_console/README.md)、[画面仕様](../src/robot_console/docs/robot_console_gui_screen_function_design.md) |
| 記録→地図→ルート→走行 | [現地の操作手順](公園テスト運用.md)、[解析](../src/icart_mapping/README.md) |
| 起動・取付・Joy・保存先 | [共通起動](../src/icart_bringup/README.md)、[実機設定](../src/icart_bringup/docs/実機ハードウェア統合.md) |
| 自己位置推定 | [GNSS/LIO融合](../src/gnss_lio_fusion/README.md)、[ICP](../src/icp_localization/README.md) |
| 時計と同期診断 | [時刻同期](GNSS_FASTLIO時刻同期提案.md) |
| 音声案内 | [robot_voice](../src/robot_voice/README.md) |
| 遠隔観測 | [HTML UIの公開範囲](../src/robot_console/docs/html_ui_access.md) |

## 開発

| 目的 | 文書 |
| --- | --- |
| 環境・検証・成果物の扱い | [開発と検証](development.md) |
| ROSの型・QoS・受信鮮度 | [通信規約](トピック通信規約.md)、[健全性監視](ノード健全性監視設計.md)、[経路メッセージ](../src/tc_route_msgs/README.md) |
| GUI・Core・ROSの責務 | [GUIアーキテクチャ](../src/robot_console/docs/robot_console_gui_architecture_design.md) |
| 経路選択・追従・速度生成 | [manager](../src/route_manager/README.md)、[follower](../src/route_follower/README.md)、[navigator](../src/robot_navigator/README.md) |
| 走行候補領域の抽出・確認の組込み（提案） | [地図作成への組込み設計案](traversable_area_integration.md) |
| 不足点と実装の優先順位 | [改善提案](system_improvements.md) |

## 参照資料と確認範囲

[メーカー資料](references/README.md)と[大会条件の参照先](references/tsukuba_challenge_2026/README.md)は外部仕様の根拠とする。
`reviews/` の資料は、記載された構成・条件・日時での測定結果であり、現在の運用手順や未測定の精度を保証しない。
自動テスト、GUI描画、模擬ROS通信、Gazebo、実機での受入確認を区別する。

bag・地図・session・解析画像はPC内に保存しただけでは遠隔端末へ配信されない。
遠隔の利用者には会話内の画像・本文または指定された共有先で渡す。
接続情報を含むsessionをそのまま公開せず、閲覧版と運用設定の保存範囲を分ける。
