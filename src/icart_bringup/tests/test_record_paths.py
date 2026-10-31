from datetime import datetime
from icart_bringup import record_paths
import pytest


@pytest.mark.parametrize('layout, install_name', [('isolated', 'install'), ('merged', 'install'),
                                                ('merged', 'icart_bringup')])
def test_roots_follow_site_and_install_layout(tmp_path, monkeypatch, layout, install_name):
    install = tmp_path/install_name
    install.mkdir()
    (install/'.colcon_install_layout').write_text(layout)
    prefix = install/'icart_bringup' if layout == 'isolated' else install
    monkeypatch.setattr(record_paths, 'get_package_prefix', lambda _: str(prefix))
    assert record_paths.site_record_root('稲城') == tmp_path/'maps/inagi'
    assert record_paths.site_record_root('つくば') == tmp_path/'maps/tsukuba'
    assert record_paths.site_record_root('inagi') == tmp_path/'maps/inagi'
    assert record_paths.site_record_root('tsukuba') == tmp_path/'maps/tsukuba'
    assert record_paths.resolve_record_root('inagi', running=True) == tmp_path/'maps/inagi/runs'
    with pytest.raises(ValueError):
        record_paths.site_record_root('場所を選択')


def test_explicit_root_does_not_require_install_location(tmp_path, monkeypatch):
    monkeypatch.setattr(record_paths, 'get_package_prefix', lambda _: pytest.fail('explicit path has no install dependency'))
    assert record_paths.resolve_record_root('稲城', tmp_path/'custom', running=True) == tmp_path/'custom'


def test_same_time_never_overwrites_record(tmp_path, monkeypatch):
    class FixedTime:
        @staticmethod
        def now():
            return datetime(2026, 10, 31, 11, 0, 0, 123456)
    monkeypatch.setattr(record_paths, 'datetime', FixedTime)
    first = record_paths.create_record_directory(tmp_path)
    (first/'original').write_text('keep')
    second = record_paths.create_record_directory(tmp_path)
    assert first.name == '20261031_110000_123456'
    assert second.name == first.name+'_1'
    assert (first/'original').read_text() == 'keep'
