"""場所ごとの記録保存先。既存の記録は再利用しない。"""
from datetime import datetime
from pathlib import Path
from ament_index_python.packages import get_package_prefix


def site_record_root(site):
    names = {'稲城': 'inagi', 'つくば': 'tsukuba'}
    if site not in names:
        raise ValueError('記録する場所（稲城／つくば）を選択してください')
    workspace = Path(get_package_prefix('icart_bringup')).parent.parent
    return workspace / 'maps' / names[site]


def create_record_directory(root):
    root = Path(root).expanduser().resolve()
    root.mkdir(parents=True, exist_ok=True)
    name = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    for suffix in range(10000):
        directory = root / (name if suffix == 0 else f'{name}_{suffix}')
        try:
            directory.mkdir(mode=0o700)
            return directory
        except FileExistsError:
            continue
    raise FileExistsError('新しい記録ディレクトリを作成できません')
