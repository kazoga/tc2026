# つくば2026 補正経路の間引き保存版

[位置補正済みのr005経路](../tsukuba2026_r005/README.md)を原本とする、未配備の経路保存版。
原本の左右幅は11/29レビュー値と信号付近22点の局所制約を含む。
固定区間は1,485点（part1: 276点、part2: 1,209点）、課題Aありは1,547点である。
稼働用セットや起動カードはこの保存版へ自動的に切り替わらない。

## 保持する条件

- 採用する行は原本と全列一致する。座標、向き、回避幅、停止・信号・スキップ属性を再計算しない。
- 位置または向きを補正した147点とその前後の点を保持する。
- 停止16点、Eラベル、課題A接続点、向き・幅・スキップ属性の切替両端を保持する。
- 点間隔は5m以下とし、元の折れ線からの偏差は保存済み投影で1µm以下に制限する。
  この値はデータの数値計算上の許容差であり、実車の位置精度を意味しない。
- 元の点列が直線上を折り返す場合は短絡しない。
- 課題Aのグラフ・区間CSV、経路構成、地図投影を原本からそのまま使用する。

`thinning.json` に原本・比較対象の参照とハッシュ、補正点・保護点・除外点のラベル、
最大間隔と偏差を保存する。`snapshot.json` は出力ファイルのハッシュと未配備状態を持つ。
`fixed/waypoints.csv` は `fixed/part1.csv` と `fixed/part2.csv` を順番に連結した経路である。
`survey.json` のウェイポイント列も同じ内容を持つ。

## 再生成と検査

ワークスペースで次を実行する。出力先には存在しないディレクトリを指定する。
`--source` は位置補正済み経路、`--reference` は補正箇所の識別に使う同じラベル列の原本である。
出力の座標と属性は常に `--source` から取得する。

```bash
PYTHONPATH=src/geo_pose_converter python3 src/route_survey/tools/thin_corrected_route.py \
  --source src/route_planner/routes/tsukuba2026_r005 \
  --reference src/route_planner/routes/tsukuba2026_5m \
  --output /tmp/tsukuba2026_r005_thinned_review
python3 -m pytest src/route_survey/tests/test_thin_corrected_route.py \
  src/route_planner/tests/test_r005_widths.py
```

自動試験で原本の不変性、全採用行の一致、折れ線の偏差、補正点と前後点の保持、
信号付近22点の幅、再生成の再現性、上書き拒否を検査する。
通常・課題Aの両構成をRouteBuilderで読み、行番号以外の全属性が原本と一致することを検査する。
実車での追従、回避後の合流、離隔、停止位置は未検証である。
配備時は[共通起動](../../../icart_bringup/README.md#地図と経路の切替復元)に従い、
対応地図と採取sessionを含む新しいセットとして配置する。
