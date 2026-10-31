"""保存bag・地図と記録時セッションの対応を解決する。"""

import json
from pathlib import Path
from typing import Any

import yaml

PathInput = str | Path
SESSION_FILES = ('hardware.yaml', 'projection.yaml', 'station.yaml', 'um982.yaml')


def _path(value: PathInput, label: str, *, relative_to: Path | None = None) -> Path:
    if not isinstance(value, (str, Path)) or not str(value).strip():
        raise ValueError(f'{label}を指定してください')
    path = Path(value).expanduser()
    if relative_to is not None and not path.is_absolute():
        path = relative_to / path
    return path.resolve()


def context_path(bag: PathInput) -> Path:
    """bagに隣接する対応ファイルの名前を返す。"""
    return Path(str(_path(bag, '入力bagフォルダ')) + '.context.json')


def session_for_bag(bag: PathInput) -> Path:
    """contextを優先し、無い場合は記録ディレクトリ内のsessionを使う。"""
    directory = _path(bag, '入力bagフォルダ')
    context = context_path(directory)
    if not context.exists():
        return directory.parent.parent / 'session'
    data = json.loads(context.read_text())
    if not isinstance(data, dict):
        raise ValueError(f'記録設定の対応ファイルが不正です：{context}')
    return _path(data.get('session', ''), '記録時session', relative_to=context.parent)


def session_for_map(manifest: PathInput) -> Path:
    """地図ジョブに保存されたbagをたどり、同じsessionを解決する。"""
    directory = _path(manifest, '地図manifest').parent
    config = json.loads((directory / 'job.json').read_text())
    if not isinstance(config, dict) or not isinstance(config.get('bag'), dict):
        raise ValueError('地図のjob.jsonに入力bagの記録がありません')
    bag = _path(config['bag'].get('directory', ''), '地図作成時のbag', relative_to=directory)
    return session_for_bag(bag)


def session_files(directory: PathInput) -> tuple[Path, dict[str, Any]]:
    """対応する実機sessionと必須設定ファイルの存在を確認する。"""
    root = _path(directory, '記録時session')
    if root.name == 'session.yaml':
        root = root.parent
    try:
        session = yaml.safe_load((root / 'session.yaml').read_text())
    except yaml.YAMLError as error:
        raise ValueError(f'記録時sessionのYAMLが不正です：{root}') from error
    if (not isinstance(session, dict)
            or session.get('environment') not in (None, 'real')
            or session.get('site') not in ('inagi', 'tsukuba')):
        raise ValueError('稲城またはつくばの実機sessionを指定してください')
    for name in SESSION_FILES:
        if not (root / name).is_file():
            raise ValueError('記録時の設定がありません: ' + name)
    return root, session


def map_inputs(bag: PathInput, session: PathInput | None = None) -> dict[str, str]:
    """bagとsessionの対応を確認して地図作成の入力を返す。"""
    from .job import inspect_bag

    bag = _path(bag, '入力bagフォルダ')
    recorded = session_for_bag(bag)
    directory, _ = session_files(recorded if session is None else session)
    inspect_bag(bag)
    if context_path(bag).exists() and recorded != directory:
        raise ValueError('選択したbagと記録時のsessionが一致しません')
    return dict(bag=str(bag), projection=str(directory / 'projection.yaml'),
                hardware=str(directory / 'hardware.yaml'))
