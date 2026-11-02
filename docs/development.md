# 開発と検証

## 実行環境

Ubuntu 24.04、ROS 2 Jazzyと、ROSのaptパッケージを参照できるPython venvを使用する。
初期導入は[ルートREADME](../README.md)を参照する。以下はワークスペース直下で実行する。

```bash
source /opt/ros/jazzy/setup.bash
source <venv>/bin/activate
source install/setup.bash
```

ICPの照合試験には `small_gicp` をimportできる環境が必要である。
専用フォルダにビルドしたPython拡張を使う場合は実際の配置先を追加する。
PythonのABIが実行中のvenvと一致する必要がある。

```bash
export PYTHONPATH="<small_gicp_python_directory>:$PYTHONPATH"
python -c 'import small_gicp'
```

地図生成の専用PythonにはGTSAM・small_gicp・NumPy・SciPyが必要で、GUIの詳細設定または
ジョブ設定で指定する。GUI用venvと同じである必要はない。特定PCの地図や実行環境のパスを
別PCにも存在すると仮定しない。

## 実装の責務

| 領域 | 実装する内容 | 検証する内容 |
| --- | --- | --- |
| Core・純粋ロジック | 状態遷移、入力検査、座標・経路計算 | 異常入力、境界、受信順序、復旧 |
| ROSアダプタ | メッセージ変換、購読・配信 | 型・QoS・名前・計測時刻と受信鮮度 |
| Qt | 表示、明示操作、画面間の受け渡し | 操作可能条件、入力変更後の失効、画面サイズ |
| 起動・記録 | 設定検査、セッション生成、保存先 | コピーの整合、衝突、無効入力時の副作用 |
| 解析 | 保存入力の解決、処理、結果検査 | 元入力保持、中止、途中・改変結果の拒否 |

同じ条件を画面ごとに実装せず、Coreまたは担当パッケージの共通関数へ集約する。
ROSインターフェースを変える場合は型定義・利用側・通信規約を合わせて更新する。

## ビルド

変更したパッケージと、変更したメッセージに依存するパッケージをビルドする。

```bash
colcon build --symlink-install --packages-select <packages>
source install/setup.bash
```

通常installも検証する。通常installはコピーなのでソース変更後に再ビルドが必要である。
symlinkと通常installの生成物を混ぜずに確認するには、別のbuild/install先を使用できる。

```bash
colcon --log-base log/validation/normal-log build \
  --build-base log/validation/normal-build \
  --install-base log/validation/normal-install \
  --packages-select <packages>
```

生成したentry point・launch・config・Pythonモジュールの存在も確認する。
削除したソースの古いコピーが既存installに残る場合は、対象パッケージの生成物を再作成する。

## 自動テスト

```bash
python scripts/run_pytest.py -q
```

`pytest.ini` の各対象を別のPythonプロセスで実行し、ROS/DDS初期化済みのプロセスを
別パッケージのfork試験へ持ち込まない。各対象の上限は600秒で、タイムアウトは失敗とする。
中断・タイムアウト時はプロセス群へSIGTERMを送り、最大5秒後に残る子孫もSIGKILLで回収する。
GUI試験はoffscreen描画とpytest-forkedを使用する。
非同期通信の成功確認は、受信した状態を期限付きで待つ。欠測期間の試験と成功待ちを区別し、
試験を通すために推定器や制御の採用条件を緩めない。

ROS受信を含む試験は実機のgraphから隔離する。Linuxでuser/network namespaceが利用できる場合：

```bash
unshare -Urn bash -c 'ip link set lo up; export ROS_DOMAIN_ID=193 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; python scripts/run_pytest.py -q'
```

domainとLOCALHOSTだけでは同じPCの同domainにあるノードから分離されない。
隔離を要求する試験は、実行条件を満たさずにその検査を無効化しない。
単一パッケージは `python -m pytest src/<package>/tests`、GUIは
`python -m pytest src/robot_console/tools/tests` で実行する。

地形生成試験はNode.jsの依存も必要で、`src/obstacle_route_sim/tools/terrain3d` で `npm ci` を行う。
通常install版で実行するときはその実行先にも導入する。`node_modules` は配布・Git管理の対象にしない。
自動テストは現地での停止距離・測位精度・長時間保存の検証と区別する。

## 文書と成果物

入口は[ドキュメント案内](README.md)。現行仕様は本文を更新し、変更履歴はGitで管理する。
仕様・制約と、改善提案や特定条件での測定結果を区別する。
文書のリンク・名前・必須文書の整合は `python tools/check_docs.py` で検査する。
未決の提案は `docs/notes/` に状態・作成日・対象コミット・決着期限を付けて置く。
`build/`、`install/`、`log/`、`maps/`、`artifacts/`、`output/` のローカル生成物・記録はGit管理しない。
既存の管理済み配布物と `hardware_parts/` の製作用成果物は用途に応じて管理する。
テストには小さな合成データを使い、実測bagや接続情報を埋め込まない。
