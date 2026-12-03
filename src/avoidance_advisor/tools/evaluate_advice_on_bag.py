#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""記録済み rosbag の停止場面で AI 助言を再現し、応答と判断を記録する評価ツール.

場面の一覧（CSV）で指定した時刻ごとに、走行時に助言へ渡る入力を bag から作り直す。
入力は水平スライス層の画像と構造化テキスト、カメラ画像、障害物ヒントの統計、
左右の採用上限である。`--run-cli` を付けた場合だけ実際の CLI へ問い合わせ、
応答時間・行動・方向・量・分類を記録する。付けない場合は要求文と画像だけを書き出す。
CLI は `--cli` で選ぶ。claude は画像をファイル名で示して読ませ、codex は画像を
`-i` で要求に添付する。

水平スライス層は lidar_layer_slicer の bag 再生ツールと同じ処理で作る。実機では
助言を無効にしており層スライスのノードも起動していないため、bag に層の記録は無い。
障害物ヒントは bag の記録値を使わず、`/scan` から現在の obstacle_monitor の算出で
作り直す。記録時の算出規則が現在と異なる場合でも、現在の構成での助言を評価するためである。

CLI は場面ごとに作業ディレクトリを作って起動する。作業ディレクトリは出力先の下に
置き、リポジトリ内では起動しない。リポジトリの設定や指示を CLI が読み込み、助言と
無関係な指示が混入するためである。CLI を同時に複数起動しない。

場面の CSV は次の列を持つ。bag の配置と場面の時刻は走行ごとに異なるため、
リポジトリには置かず実行時に与える。

    stamp_ns         : 助言を求める時刻（bag の記録時刻 [ns]）
    scene_id         : 場面の識別子
    waypoint_label   : 追従中の waypoint
    left_limit_m     : 左へ採用できる最大オフセット [m]
    right_limit_m    : 右へ採用できる最大オフセット [m]
    expected_class   : 正解の障害物分類（cone / pole / robot / person / grass / unknown）
    expected_action  : 正解の行動（avoid / wait）
    note             : 備考

使い方:
    python3 tools/evaluate_advice_on_bag.py <bag_dir> --scenes <scenes.csv> \
        --output <出力先> [--run-cli] [--limit N]
"""

from __future__ import annotations

from pathlib import Path
from statistics import median
from typing import Dict, List, Optional
import argparse
import csv
import importlib.util
import json
import math
import os
import sys

import cv2
import numpy as np

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_ROOT))
from avoidance_advisor.advice_core import (ACTION_AVOID, ACTION_WAIT, SIDE_LEFT,  # noqa: E402
                                           SIDE_RIGHT, AdvicePolicy, AdviceRequest,
                                           build_prompt, parse_advice)
from avoidance_advisor.cli_core import CliConfig, CliRunner  # noqa: E402

sys.path.insert(0, str(PACKAGE_ROOT.parent / 'obstacle_monitor'))
from obstacle_monitor.obstacle_monitor_node import ObstacleMonitorNode  # noqa: E402

LAYER_IMAGE_NAME = 'layers.png'
CAMERA_IMAGE_NAME = 'camera.png'
# 助言ノードの既定（params/default.yaml）と同じコマンド列。
DEFAULT_CLI_COMMAND = ['claude', '-p', '{prompt}', '--output-format', 'text',
                       '--allowedTools', 'Read']
# 障害物ヒントの統計は route_follower と同じく、直近 5 秒のうち前方閉塞の標本の中央値とする。
HINT_WINDOW_SEC = 5.0
MIN_OFFSET_M = 0.35
# obstacle_monitor の走行時の設定値（params/default.yaml と同じ）。
HINT_ROBOT_WIDTH_M = 0.8
HINT_STOP_DIST_M = 1.0
HINT_MAX_DISTANCE_M = 1.5
HINT_IGNORE_DIST_M = 0.15


def load_replay_module():
    """lidar_layer_slicer の bag 再生ツールを読み込む.

    層の再現処理を複製せず、同じ実装を使う。ツールはパッケージ外のスクリプトのため、
    パスから読み込む。
    """
    path = PACKAGE_ROOT.parent / 'lidar_layer_slicer' / 'tools' / 'replay_bag_layers.py'
    spec = importlib.util.spec_from_file_location('replay_bag_layers', path)
    module = importlib.util.module_from_spec(spec)
    # dataclass の生成時にモジュールの名前空間を引くため、実行前に登録しておく。
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('bag', type=Path, help='rosbag のディレクトリ')
    parser.add_argument('--scenes', type=Path, required=True, help='場面の一覧 CSV')
    parser.add_argument('--output', type=Path, required=True, help='出力先ディレクトリ')
    parser.add_argument('--run-cli', action='store_true', help='実際に CLI へ問い合わせる')
    parser.add_argument('--limit', type=int, default=0, help='評価する場面の最大数（0 は全件）')
    parser.add_argument('--timeout', type=float, default=60.0,
                        help='CLI の応答を待つ上限 [s]。走行時の上限より長くして応答時間を測る')
    parser.add_argument('--accumulate-sec', type=float, default=0.3,
                        help='点群を積算する時間 [s]（層スライスの既定と合わせる）')
    parser.add_argument('--cli', choices=('claude', 'codex'), default='claude',
                        help='問い合わせる CLI')
    parser.add_argument('--model', default='', help='使うモデル（空なら CLI の既定）')
    parser.add_argument('--reasoning-effort', default='',
                        help='codex の推論量（low / medium / high。空なら設定の既定）')
    return parser.parse_args(argv)


def read_scenes(path: Path) -> List[Dict[str, str]]:
    """場面の一覧を読み込む."""
    with path.open(encoding='utf-8', newline='') as handle:
        return list(csv.DictReader(handle))


def hint_from_scan(scan) -> Dict[str, float]:
    """1 回分の `/scan` から、obstacle_monitor と同じ規則で障害物ヒントを作る."""
    ranges = np.asarray(scan.ranges, dtype=np.float64)
    angles = float(scan.angle_min) + np.arange(len(ranges)) * float(scan.angle_increment)
    valid = np.isfinite(ranges) & (ranges >= 0.2) & (np.abs(angles) <= math.pi / 2.0)
    xy = np.stack([ranges[valid] * np.cos(angles[valid]),
                   ranges[valid] * np.sin(angles[valid])], axis=1)
    xy = xy[(xy[:, 0] >= HINT_IGNORE_DIST_M) & (xy[:, 0] <= HINT_MAX_DISTANCE_M)]
    blocked, clearance = ObstacleMonitorNode._is_front_blocked(
        None, xy, HINT_ROBOT_WIDTH_M, HINT_STOP_DIST_M)
    half = HINT_ROBOT_WIDTH_M / 2.0
    return {'front_blocked': bool(blocked), 'front_clearance_m': float(clearance),
            'left_offset_m': ObstacleMonitorNode._calc_avoidance_offset(xy, half, 1.0),
            'right_offset_m': ObstacleMonitorNode._calc_avoidance_offset(xy, half, -1.0)}


def hint_statistics(hints: List[Dict[str, float]]) -> Dict[str, float]:
    """直近のヒントから、follower と同じ規則で統計を作る."""
    blocked = [hint for hint in hints if hint['front_blocked']]
    latest = hints[-1] if hints else None
    return {
        'front_clearance_m': latest['front_clearance_m'] if latest else math.inf,
        'blocked_ratio': (len(blocked) / len(hints)) if hints else 0.0,
        'left_offset_m': float(median(h['left_offset_m'] for h in blocked)) if blocked else 0.0,
        'right_offset_m': float(median(h['right_offset_m'] for h in blocked)) if blocked else 0.0,
    }


def capture_scene(bag: Path, types: Dict[str, str], replay, transform, stamp_ns: int,
                  accumulate_sec: float):
    """指定時刻までの入力を bag から集め、層の観測とカメラ画像・ヒントを返す."""
    wanted = [t for t in (replay.TOPIC_SCAN, replay.TOPIC_IMAGE) if t in types]
    if transform is not None and replay.TOPIC_LIVOX in types:
        wanted.append(replay.TOPIC_LIVOX)
    reader, _ = replay.open_reader(bag)
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    reader.seek(int(stamp_ns - HINT_WINDOW_SEC * 1e9))
    message_types = {topic: get_message(types[topic]) for topic in wanted}

    state = replay.ReplayState()
    hints: List[Dict[str, float]] = []
    accumulate_ns = int(accumulate_sec * 1e9)
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if t_ns > stamp_ns:
            break
        if topic == replay.TOPIC_SCAN:
            state.scan = deserialize_message(data, message_types[topic])
            hints.append(hint_from_scan(state.scan))
        elif topic == replay.TOPIC_IMAGE:
            state.image = replay.image_to_bgr(deserialize_message(data, message_types[topic]))
        elif topic == replay.TOPIC_LIVOX and stamp_ns - t_ns <= accumulate_ns:
            # 積算に使う直近のフレームだけを展開する。点ごとの変換が重いためである。
            message = deserialize_message(data, message_types[topic])
            points = np.asarray([(p.x, p.y, p.z) for p in message.points], dtype=np.float32)
            if points.size:
                rotation, translation = transform
                state.cloud_frames.append((t_ns, points @ rotation.T + translation))
    return state, hints


def cli_command(args: argparse.Namespace, image_names: List[str]) -> List[str]:
    """場面ごとの CLI コマンド列を作る.

    どちらの CLI も複数の値を取るオプション（claude の --allowedTools、codex の -i）が
    後ろの引数を飲み込むため、要求文はサブコマンドの直後に置く。
    """
    if args.cli == 'claude':
        command = list(DEFAULT_CLI_COMMAND)
        if args.model:
            command += ['--model', args.model]
        return command
    command = ['codex', 'exec', '{prompt}', '--skip-git-repo-check', '--ephemeral',
               '-s', 'read-only']
    if args.model:
        command += ['-m', args.model]
    if args.reasoning_effort:
        command += ['-c', f'model_reasoning_effort="{args.reasoning_effort}"']
    for name in image_names:
        command += ['-i', name]
    return command


def side_name(side: int) -> str:
    return {SIDE_LEFT: 'left', SIDE_RIGHT: 'right'}.get(side, 'none')


def action_name(action: int) -> str:
    return {ACTION_AVOID: 'avoid', ACTION_WAIT: 'wait'}.get(action, 'unknown')


def evaluate(args: argparse.Namespace) -> int:
    replay = load_replay_module()
    _, types = replay.open_reader(args.bag)
    buffer = replay.collect_static_transforms(args.bag, types)
    transform = replay.lookup_rigid_transform(buffer, replay.BASE_FRAME, replay.CLOUD_FRAME)
    layer_args = argparse.Namespace(layer_heights=None, layer_thickness=0.10, skip_cloud=False)
    specs = replay.build_layer_specs(layer_args)
    config = replay.ClearanceConfig(forward_range_m=2.0, robot_width_m=0.6, side_margin_m=0.1)
    view = replay.ViewConfig()

    scenes = read_scenes(args.scenes)
    if args.limit > 0:
        scenes = scenes[:args.limit]
    args.output.mkdir(parents=True, exist_ok=True)
    if args.run_cli:
        # 入れ子の Claude Code セッションとして扱われないよう、親の識別用変数は渡さない。
        for name in ('CLAUDECODE', 'CLAUDE_CODE_ENTRYPOINT'):
            os.environ.pop(name, None)
    policy = AdvicePolicy()

    rows = []
    for scene in scenes:
        stamp_ns = int(scene['stamp_ns'])
        scene_dir = args.output / scene['scene_id']
        scene_dir.mkdir(parents=True, exist_ok=True)
        state, hints = capture_scene(args.bag, types, replay, transform, stamp_ns,
                                     args.accumulate_sec)
        observations = replay.observe_scene(state, specs, config)
        stats = hint_statistics(hints)

        files: Dict[str, bytes] = {}
        layer_image = replay.render_layer_set(observations, config, view)
        files[LAYER_IMAGE_NAME] = cv2.imencode('.png', layer_image)[1].tobytes()
        if state.image is not None:
            files[CAMERA_IMAGE_NAME] = cv2.imencode('.png', state.image)[1].tobytes()
        for name, content in files.items():
            (scene_dir / name).write_bytes(content)

        request = AdviceRequest(
            waypoint_label=scene.get('waypoint_label', ''),
            front_clearance_m=stats['front_clearance_m'],
            hint_left_offset_m=stats['left_offset_m'],
            hint_right_offset_m=stats['right_offset_m'],
            min_offset_m=MIN_OFFSET_M,
            max_left_offset_m=float(scene['left_limit_m']),
            max_right_offset_m=float(scene['right_limit_m']),
            context_lines=tuple(replay.layer_context_lines(observations, config)),
        )
        prompt = build_prompt(request, LAYER_IMAGE_NAME,
                              CAMERA_IMAGE_NAME if CAMERA_IMAGE_NAME in files else None)
        (scene_dir / 'prompt.txt').write_text(prompt, encoding='utf-8')

        row = {key: scene.get(key, '') for key in
               ('scene_id', 'waypoint_label', 'expected_class', 'expected_action', 'note')}
        row.update(hint_left_m=round(stats['left_offset_m'], 2),
                   hint_right_m=round(stats['right_offset_m'], 2),
                   blocked_ratio=round(stats['blocked_ratio'], 2))
        if args.run_cli:
            runner = CliRunner(CliConfig(
                command=cli_command(args, list(files.keys())), timeout_sec=args.timeout,
                workspace_root=args.output / 'cli', keep_workspace=True))
            invocation = runner.start(prompt, files=files, request_id=scene['scene_id'])
            invocation.wait(timeout=args.timeout + 10.0)
            result = invocation.result
            advice, reason = (parse_advice(result.stdout, request, policy)
                              if result.status == 'done' else (None, result.status))
            (scene_dir / 'stdout.txt').write_text(result.stdout, encoding='utf-8')
            (scene_dir / 'stderr.txt').write_text(result.stderr, encoding='utf-8')
            row.update(status=result.status, elapsed_s=round(result.elapsed_s, 1),
                       reason=reason)
            if advice is not None:
                row.update(action=action_name(advice.action), side=side_name(advice.side),
                           offset_m=round(advice.offset_m, 2), wait_sec=advice.wait_sec,
                           obstacle_class=advice.obstacle_class,
                           confidence=advice.confidence, rationale=advice.rationale)
            print(f"{scene['scene_id']}: {row.get('status')} {row.get('elapsed_s')}s "
                  f"{row.get('action', '-')} {row.get('side', '')} {row.get('offset_m', '')} "
                  f"{row.get('obstacle_class', '')} (正解 {row['expected_action']} / "
                  f"{row['expected_class']})", flush=True)
        rows.append(row)
        with (args.output / 'results.jsonl').open('a', encoding='utf-8') as handle:
            handle.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(f'{len(rows)} 場面を {args.output} へ書き出した。')
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    if not args.bag.exists():
        print(f'bag が見つからない: {args.bag}')
        return 1
    if not args.scenes.exists():
        print(f'場面の一覧が見つからない: {args.scenes}')
        return 1
    return evaluate(args)


if __name__ == '__main__':
    sys.exit(main())
