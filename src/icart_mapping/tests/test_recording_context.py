"""各画面・CLIが同じ記録設定を使い、壊れた対応付けを拒否する。"""
import json
from pathlib import Path

import pytest
import yaml

from icart_mapping import job
from icart_mapping.recording_context import (
    context_path, map_inputs, session_files, session_for_bag, session_for_map,
)


def create_session(root: Path) -> Path:
    root.mkdir()
    (root / 'session.yaml').write_text(yaml.safe_dump(dict(site='tsukuba', environment='real')))
    for name in ('projection', 'hardware', 'station', 'um982'):
        (root / f'{name}.yaml').write_text('{}')
    return root


def test_bag_and_map_use_same_explicit_or_conventional_session(tmp_path):
    bag = tmp_path / 'record/bags/log'
    assert session_for_bag(bag) == tmp_path / 'record/session'
    bag.parent.mkdir(parents=True)
    session = create_session(tmp_path / 'external_session')
    context_path(bag).write_text(json.dumps(dict(session=str(session))))
    manifest = tmp_path / 'map/map_manifest.json'
    manifest.parent.mkdir()
    (manifest.parent / 'job.json').write_text(json.dumps(dict(bag=dict(directory=str(bag)))))
    assert session_for_bag(bag) == session_for_map(manifest) == session
    assert session_files(session / 'session.yaml')[0] == session
    assert job.resolve_recorded_inputs(dict(bag=str(bag)))['hardware'] == str(session / 'hardware.yaml')


def test_relative_context_is_relative_to_bag_location_not_working_directory(tmp_path, monkeypatch):
    bag = tmp_path / 'bags/log'
    bag.parent.mkdir()
    context_path(bag).write_text(json.dumps(dict(session='../session')))
    monkeypatch.chdir(bag.parent)
    assert session_for_bag(bag) == tmp_path / 'session'


@pytest.mark.parametrize('value', [[], {}, dict(session=''), dict(session=None)])
def test_malformed_context_cannot_fall_back_to_unrelated_settings(tmp_path, value):
    bag = tmp_path / 'log'
    context_path(bag).write_text(json.dumps(value))
    with pytest.raises(ValueError):
        session_for_bag(bag)


def test_explicit_session_must_match_bag_context(tmp_path, monkeypatch):
    bag = tmp_path / 'log'
    correct = create_session(tmp_path / 'correct')
    wrong = create_session(tmp_path / 'wrong')
    context_path(bag).write_text(json.dumps(dict(session=str(correct))))
    monkeypatch.setattr(job, 'inspect_bag', lambda path: {})
    assert map_inputs(bag)['projection'] == str(correct / 'projection.yaml')
    with pytest.raises(ValueError, match='一致しません'):
        map_inputs(bag, wrong)


def test_legacy_module_delegates_to_canonical_apis():
    from icart_mapping import offline, park_workflow, route_generation
    assert park_workflow.main is offline.main
    assert park_workflow.build_route is route_generation.build_route
    assert park_workflow.session_files is session_files
