"""作業モードから実際の起動構成への接続と、保存済みデータの選択。"""
import json
from pathlib import Path
import numpy as np
import pytest
from PyQt5 import QtWidgets
from robot_console.ui_qt.launch_settings_tab import LaunchSettingsTab
from robot_console.core.business_mode import ENVIRONMENTS, DRIVE_MODES, get_preset
from icp_localization.registration import sha256


@pytest.fixture
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_log_mode_never_uses_map_matching():
    assert '実機（ICP）' not in ENVIRONMENTS
    assert DRIVE_MODES == ['ログ記録', '自律走行']
    for method in ('gnss', 'icp'):
        entry = get_preset('実機', 'ログ記録', method)[0]
        assert entry.profile_id == 'icart_real_survey'
        assert entry.overrides['localization_mode'] == 'gnss'


def test_autonomous_method_reaches_launch_plan(app, monkeypatch):
    monkeypatch.setattr(QtWidgets.QMessageBox, 'question', lambda *a, **k: QtWidgets.QMessageBox.Yes)
    tab = LaunchSettingsTab()
    tab._drive_mode_combo.setCurrentText('自律走行')
    for method, profile in [('icp', 'icart_icp_route'), ('gnss', 'icart_recorded_route')]:
        tab._localization_combo.setCurrentIndex(tab._localization_combo.findData(method))
        tab._on_apply_preset_clicked()
        assert tab.plan.ordered_profile_ids == [profile]
        key = 'icp_map_manifest' if method == 'icp' else 'reference_map_manifest'
        assert key in tab._argument_widgets
    tab._drive_mode_combo.setCurrentText('ログ記録')
    assert not tab._localization_combo.isEnabled()
    tab._on_apply_preset_clicked()
    assert not {'localization_mode', 'icp_map_manifest'} & tab._argument_widgets.keys()


def test_saved_map_validation_does_not_accept_damaged_map(app, tmp_path, monkeypatch):
    from robot_console.ui_qt.widgets import saved_map_picker as module
    root = tmp_path/'maps'
    directory = root/'inagi/maps/test'; directory.mkdir(parents=True)
    monkeypatch.setattr(module, 'site_record_root', lambda _: root/'inagi')
    np.save(directory/'map.npy', np.zeros((100, 4)))
    np.save(directory/'anchors.npy', np.eye(4)[None])
    from geo_pose_converter.geo_core import ProjectionConfig
    manifest = directory/'map_manifest.json'
    manifest.write_text(json.dumps(dict(schema=1, projection=vars(ProjectionConfig(36., 140., 20.)),
        points=dict(path='map.npy', sha256=sha256(directory/'map.npy')),
        base_anchors=dict(path='anchors.npy', sha256=sha256(directory/'anchors.npy')))))
    picker = module.SavedMapPicker(); calls=[]; picker.selected.connect(calls.append)
    assert picker.combo.findData(str(manifest)) >= 0
    picker.select(str(manifest)); assert calls == [str(manifest)]
    (directory/'map.npy').write_bytes(b'damaged')
    picker.select(str(manifest)); assert len(calls) == 1
    assert '読込できません' in picker.summary.text()


def test_saved_bag_loads_matching_session_and_site_output(app, tmp_path, monkeypatch):
    from robot_console.ui_qt.map_creation_tab import MapCreationTab
    from icart_bringup import record_paths
    import icart_mapping.park_workflow as workflow
    monkeypatch.setattr(record_paths, 'site_record_root', lambda site: tmp_path/('inagi' if site == '稲城' else 'tsukuba'))
    bag = tmp_path/'tsukuba/20261031/bags/bag_1'; bag.mkdir(parents=True)
    (bag/'metadata.yaml').write_text('test')
    session = bag.parents[1]/'session'
    def inputs(b, s):
        assert str(s) == str(session)
        return dict(bag=b, projection=str(session/'projection.yaml'), hardware=str(session/'hardware.yaml'))
    monkeypatch.setattr(workflow, 'map_inputs', inputs)
    tab = MapCreationTab()
    index = tab.saved_bags.findData(str(bag))
    assert index > 0
    tab.saved_bags.setCurrentIndex(index)
    assert tab.fields['hardware'].text() == str(session/'hardware.yaml')
    assert tab.fields['output_root'].text() == str(tmp_path/'tsukuba/maps')


def test_saved_log_catalog_updates_after_recording_and_keeps_selection(app, tmp_path, monkeypatch):
    from robot_console.ui_qt.map_creation_tab import MapCreationTab
    from icart_bringup import record_paths
    monkeypatch.setattr(record_paths, 'site_record_root', lambda site: tmp_path/('inagi' if site == '稲城' else 'tsukuba'))
    tab = MapCreationTab()
    bag = tmp_path/'inagi/new/bags/completed'; bag.mkdir(parents=True)
    (bag/'metadata.yaml').write_text('test')
    calls=[]
    monkeypatch.setattr(tab, 'select_saved_bag', calls.append)
    assert tab.saved_bags.findData(str(bag)) == -1
    assert tab.notify_saved_bag(str(bag))
    assert tab.saved_bags.currentData() == str(bag)
    assert calls
    tab.refresh_saved_bags()
    assert tab.saved_bags.currentData() == str(bag)


def test_automatic_destination_is_read_only_and_never_emits_an_override(app):
    from robot_console.ui_qt.widgets.bag_card import BagCard
    from robot_console.core.bag_recorder import BagState
    card = BagCard(); card.show()
    card.set_automatic_directory('/maps/inagi/session/bags')
    card.update_state(BagState(state='SAVED', directory='/home/nkb/bags'))
    assert card.directory.isReadOnly()
    assert card.choose.isHidden() and not card.choose.isEnabled()
    assert card.directory.text() == '/maps/inagi/session/bags'
    calls=[]; card.start_requested.connect(calls.append)
    card.start_button.click()
    assert calls == ['']
    card.set_automatic_directory(None)
    assert not card.directory.isReadOnly()
    assert not card.choose.isHidden()


def test_manual_bag_destination_returns_after_automatic_mode(app):
    from robot_console.ui_qt.widgets.bag_card import BagCard
    card = BagCard()
    card.directory.setText('/tmp/user_selected_bags')
    card.set_automatic_directory('/maps/inagi/capture/bags')
    card.set_automatic_directory('/maps/tsukuba/capture/bags')
    card.set_automatic_directory(None)
    assert card.directory.text() == '/tmp/user_selected_bags'
