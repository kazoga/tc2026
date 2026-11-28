"""固定経路と可変通路グラフの参照を検査し、実機保存対象を列挙する。"""
import csv
from pathlib import Path

import yaml


def route_file(directory, relative):
    """参照先を経路ディレクトリ内の既存ファイルに限定する。"""
    root = Path(directory).resolve()
    if not isinstance(relative, str) or not relative.strip():
        raise ValueError('経路ファイルの相対パスが必要')
    name = Path(relative)
    if name.is_absolute() or '..' in name.parts:
        raise ValueError('経路ファイルは経路内の相対パスが必要')
    path = (root/name).resolve()
    if not path.is_relative_to(root):
        raise ValueError('経路外へのファイル参照は使用できません')
    if not path.is_file():
        raise ValueError(f'経路ファイルがありません: {relative}')
    return path


def inspect_bundle(directory, config_name):
    """読み込む設定、waypoint CSV、グラフ定義CSVを返す。"""
    config = yaml.safe_load(route_file(directory, config_name).read_text())
    if not isinstance(config, dict) or not isinstance(config.get('blocks'), list) or not config['blocks']:
        raise ValueError('経路設定にblocksが必要')
    waypoint_files, graph_files = set(), set()
    for block in config['blocks']:
        if not isinstance(block, dict):
            raise ValueError('経路blockはmappingが必要')
        kind = block.get('type')
        if kind == 'fixed':
            relative = block.get('segment_id')
            route_file(directory, relative)
            waypoint_files.add(relative)
        elif kind == 'variable':
            for key in ('nodes_file', 'edges_file'):
                relative = block.get(key)
                route_file(directory, relative)
                graph_files.add(relative)
            with route_file(directory, block['edges_file']).open(newline='') as stream:
                edges = list(csv.DictReader(stream))
            if not edges:
                raise ValueError('可変経路のedgesが空です')
            for edge in edges:
                relative = edge.get('segment_id') or edge.get('waypoint_list')
                route_file(directory, relative)
                waypoint_files.add(relative)
        else:
            raise ValueError(f'経路block typeが不正です: {kind}')
    if waypoint_files & graph_files:
        raise ValueError('waypointとグラフ定義には別ファイルが必要')
    return config, sorted(waypoint_files), sorted(graph_files)


def task_a_labels(builder, route):
    """A前後の固定経路から、準備停止点と出口後の再開点を一意に決める。"""
    blocks = builder.blocks
    if ([block['type'] for block in blocks] != ['fixed', 'variable', 'fixed']
            or blocks[1]['name'] != 'task_a'
            or blocks[1].get('start') != blocks[1].get('goal')):
        raise ValueError('課題Aは固定前半・同一ゲートへ戻るtask_a・固定後半の構成が必要')
    before = builder.segments[blocks[0]['segment_id']].waypoints
    after = builder.segments[blocks[2]['segment_id']].waypoints
    stops = [wp.label for wp in before if wp.line_stop]
    if not stops or not after:
        raise ValueError('課題Aには進入前の一時停止点と退出後の経路が必要')
    entry, exit_label = stops[-1], after[0].label
    labels = [wp.label for wp in route.waypoints]
    if not entry or not exit_label or labels.count(entry) != 1 or labels.count(exit_label) != 1:
        raise ValueError('課題Aの進入前停止点と退出後再開点は一意のlabelが必要')
    return dict(task_a_entry_label=entry, task_a_exit_label=exit_label)
