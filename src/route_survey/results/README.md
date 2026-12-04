# 回避幅の算出結果

[waypointの回避幅を求める手順](../docs/waypointの回避幅を求める手順.md)の成果物のうち、
文字と図だけで現地の写真を含まないものを置く。区間の説明HTMLは写真を含むため
ここには置かない。

| ファイル | 内容 |
|---|---|
| `tsukuba2026_waypoints.csv` | 回避幅を書き込んだ経路。`tools/build_route.py` の出力から `right_is_open` と `left_is_open` の2列だけが異なる |
| `tsukuba2026_route_widths.png` | 全3,704点の回避幅を、ENU俯瞰図と距離方向の帯で1枚にした図 |
| `tsukuba2026_crossing_constraints.json` | 横断禁止の適用条件。元CSV・区間定義・非幅列のハッシュ、投影の出典、丸め誤差上限を含む |

## 由来

2026年10月4日の手動走行ログ、そのログから作ったグラフSLAM地図、そのログから作った
3,704点の経路に対して、カメラ映像による境界分類とURGの観測からAIが推定した値と、
11/29実験走行のレビューによる左右幅を保存している。幅の出典は横断禁止JSONの
`source_commit` と `source_csv_derivation` に記録する。
33区間の定義は横断所属と描画に使用する。区間表の固定指定列は実行CSVの全幅を表さず、
人の実測値や確認済み値ではない。
区間定義は
[params/tsukuba2026_regions.csv](../params/tsukuba2026_regions.csv)である。
派生CSVには同じ区間定義の横断禁止を適用し、350–370 m、710–730 m、1750–1770 mの
左右幅を0にする。その他の幅・座標・ラベル・停止属性は変更しない。

横断所属は保存済み投影とCSVの緯度経度から復元した弧長で判定する。投影は
`maps/tsukuba2026_base/projection.yaml` の原本出典・SHA256とともにJSONへ保存する。
座標の小数11桁丸めと数値誤差を1点あたり1 µm、3,703辺の弧長誤差を最大0.007406 mと
見積もり、境界判定に0.01 mの余裕を設ける。6境界の最近接点は0.14 m以上離れている。
幾何ハッシュ不一致や境界所属が曖昧な入力は拒否する。記録時刻は復元しない。
`source_commit` は幅データの由来を示す。`source_csv_sha256` は、その経路に現行の
`build_route.py` の停止属性を適用し、横断禁止適用前の幅を保持したCSVのハッシュである。
`source_csv_derivation` に適用条件を記載する。非幅列のハッシュには停止属性も含まれる。

## 検証した範囲

- `tools/build_route.py` を同じ入力で再実行した出力との差分が、幅2列だけであることを
  確認した。
- 20 m間隔の映像に基づくAIの判断と算出値を照合した。利用者による独立確認は未実施である。
- 模擬環境で経路を読み込ませ、走行が破綻しないこと、幅が0より大きい区間で横移動が
  命令され、幅が0の区間で命令されないことを確認した。
- 横断禁止の適用対象37点は幅列だけが異なり、全横断区間が0で、登録済み分割CSVの
  連結が成果CSVと一致することを自動試験で確認する。

**正の幅を持つ区間を含めた全幅の再生成には、元の `region_widths.csv` と
`waypoints_enu.json` が必要である。** 本制約は横断禁止だけを扱う。元の正幅を逆推定して
補間し直す処理は行わず、正幅の区間境界が元上限内であることの照合は未完了である。

**実機の走行では確認していない。** 値は提案であり、衝突余裕の保証ではない。
走行系が読む登録CSVは`src/route_planner/routes/<コース名>/` にあるが、
登録されていることは幅の実機確認を意味しない。利用条件と現地の境界を確認してから使用する。

## 作り直す

横断禁止の検査と描画用ENUの復元、図の生成は次で行う。出力CSVは別ファイルとし、
採用する場合は幅以外の不変性を確認して登録済み分割CSVも同時に更新する。

```bash
python3 src/route_survey/tools/enforce_crossing_widths.py \
  --route src/route_survey/results/tsukuba2026_waypoints.csv \
  --regions src/route_survey/params/tsukuba2026_regions.csv \
  --metadata src/route_survey/results/tsukuba2026_crossing_constraints.json \
  --output log/crossing_constraints/waypoints.csv \
  --geometry-output log/crossing_constraints/waypoints_enu.json
python3 src/route_survey/tools/render_route_widths.py \
  --waypoints-enu log/crossing_constraints/waypoints_enu.json \
  --route src/route_survey/results/tsukuba2026_waypoints.csv \
  --regions src/route_survey/params/tsukuba2026_regions.csv \
  --output src/route_survey/results/tsukuba2026_route_widths.png
```
