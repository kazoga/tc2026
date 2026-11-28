"""記録経路との一致を確認し、課題Aの通路グラフを登録経路へ追加する。"""
import argparse
import csv
from pathlib import Path

from .recorded_route import inspect_recorded_route
from .route_bundle import inspect_bundle, route_file


def register_task_a_route(source, destination):
    """通常経路の座標・順序・属性が一致する場合だけ、A設定一式を追加する。"""
    source, destination = Path(source).resolve(), Path(destination).resolve()
    inspect_recorded_route(destination)
    config, waypoint_files, graph_files = inspect_bundle(source, 'route_config_task_a.yaml')
    blocks = config['blocks']
    if ([block['type'] for block in blocks] != ['fixed', 'variable', 'fixed']
            or blocks[1].get('name') != 'task_a'):
        raise ValueError('課題Aの固定前半・可変経路・固定後半が必要')

    def rows(path):
        with path.open(newline='') as stream:
            return list(csv.DictReader(stream))

    fixed = rows(route_file(source, blocks[0]['segment_id'])) + rows(route_file(source, blocks[2]['segment_id']))
    if fixed != rows(route_file(destination, 'fixed/waypoints.csv')):
        raise ValueError('課題Aの前半・後半と登録済み通常経路の座標・属性・順序が一致しません')
    files = waypoint_files + graph_files + ['route_config_task_a.yaml']
    contents = {name: route_file(source, name).read_bytes() for name in files}
    for name, content in contents.items():
        target = destination/name
        if not target.resolve().is_relative_to(destination):
            raise ValueError('登録先の経路外への参照は使用できません')
        if target.exists() and target.read_bytes() != content:
            raise ValueError(f'登録先に異なるファイルがあります: {name}')
    for name, content in contents.items():
        target = destination/name
        target.parent.mkdir(parents=True, exist_ok=True)
        if not target.exists():
            target.write_bytes(content)
    return dict(directory=str(destination), added_files=len(contents),
                task_a_available=inspect_recorded_route(destination)['task_a_available'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', required=True, type=Path)
    parser.add_argument('--destination', required=True, type=Path)
    args = parser.parse_args()
    print(register_task_a_route(args.source, args.destination))


if __name__ == '__main__':
    main()
