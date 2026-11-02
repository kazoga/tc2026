"""場所ごとの記録保存先。既存の記録は再利用しない。"""
from datetime import datetime
from pathlib import Path
from ament_index_python.packages import get_package_prefix
from .gnss_config import normalize_site


def site_record_root(site):
    site_id = normalize_site(site)
    prefix = Path(get_package_prefix('icart_bringup'))
    # isolated: <workspace>/<install-base>/icart_bringup
    # merged:   <workspace>/<install-base>
    layout_file = prefix/'.colcon_install_layout'
    merged = layout_file.is_file() and layout_file.read_text().strip() == 'merged'
    install_base = prefix.parent if prefix.name == 'icart_bringup' and not merged else prefix
    return install_base.parent / 'maps' / site_id


def resolve_record_root(site, output_root='auto', *, running=False):
    """明示した親ディレクトリを優先し、自動保存だけ場所別にまとめる。"""
    value = str(output_root).strip()
    if value and value != 'auto':
        return Path(value).expanduser().resolve()
    root = site_record_root(site)
    return root/'runs' if running else root


def session_bag_directory(session):
    """起動sessionと同じ記録内へbagをまとめる。単独sessionにも対応する。"""
    directory = Path(session).expanduser().resolve().parent
    root = directory.parent if directory.name == 'session' else directory
    return root/'bags'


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
