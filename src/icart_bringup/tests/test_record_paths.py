from datetime import datetime
from icart_bringup import record_paths
import pytest


def test_roots_follow_site(tmp_path, monkeypatch):
    monkeypatch.setattr(record_paths, 'get_package_prefix', lambda _: str(tmp_path/'install/icart_bringup'))
    assert record_paths.site_record_root('稲城') == tmp_path/'maps/inagi'
    assert record_paths.site_record_root('つくば') == tmp_path/'maps/tsukuba'
    with pytest.raises(ValueError):
        record_paths.site_record_root('場所を選択')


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
