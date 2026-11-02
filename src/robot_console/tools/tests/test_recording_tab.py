"""記録画面の接続確認、失敗後の保存操作、モードごとの保存先。"""
from pathlib import Path
from types import SimpleNamespace

import pytest
from PyQt5 import QtWidgets

from robot_console.core.bag_recorder import BagState
from robot_console.core.launch_profile import LaunchProfileState
from robot_console.core.snapshot_model import ConsoleSnapshot
from robot_console.ui_qt.recording_tab import RecordingTab
from robot_console.utils import NodeLaunchStatus


@pytest.fixture
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_recording_uses_current_connection_before_start(app, tmp_path):
    session = tmp_path / 'session'
    session.mkdir()
    (session / 'session.yaml').write_text('site: inagi')
    starts = []
    core = SimpleNamespace(
        send_survey_command=lambda command: None,
        build_snapshot=lambda: ConsoleSnapshot(survey_state={'connected': False}),
        bag_recorder=SimpleNamespace(start=starts.append),
    )
    tab = RecordingTab(core=core)
    tab.set_recording_mode('実機', 'ログ記録', '稲城')
    tab.update_snapshot(ConsoleSnapshot(survey_state=dict(
        connected=True, directory=str(tmp_path / 'survey'))))
    tab.bag_card.start_button.click()
    assert starts == []
    assert '接続を待って' in tab.bag_card.status.text()


def test_context_write_failure_keeps_error_and_stop_available(app, tmp_path, monkeypatch):
    session = tmp_path / 'session'
    session.mkdir()
    (session / 'session.yaml').write_text('site: inagi')
    state = BagState(state='RECORDING', output=str(tmp_path / 'bags' / 'capture'))
    snapshot = ConsoleSnapshot(bag_state=state, survey_state=dict(
        connected=True, directory=str(tmp_path / 'survey')))
    stopped = []
    core = SimpleNamespace(
        send_survey_command=lambda command: None,
        build_snapshot=lambda: snapshot,
        bag_recorder=SimpleNamespace(start=lambda path: True, snapshot=lambda: state,
                                     stop=lambda: stopped.append(True)),
    )
    tab = RecordingTab(core=core)
    tab.set_recording_mode('実機', 'ログ記録', '稲城')
    def fail_write(path, *args, **kwargs):
        raise OSError('保存媒体を確認してください')
    monkeypatch.setattr(Path, 'write_text', fail_write)
    tab.start_bag('ignored')
    tab.update_snapshot(snapshot)
    assert '関連付けを保存できません' in tab.bag_card.output.text()
    assert not tab.bag_card.start_button.isEnabled()
    assert not tab.rtk_analysis_button.isEnabled()
    tab.bag_card.stop_button.click()
    assert stopped == [True]


def test_recording_mode_restores_manual_directory_and_preserves_survey_commands(app, tmp_path):
    commands = []
    core = SimpleNamespace(send_survey_command=commands.append)
    tab = RecordingTab(core=core)
    tab.bag_card.directory.setText(str(tmp_path / 'manual'))
    tab.set_recording_mode('実機', 'ログ記録', '稲城')
    tab.update_snapshot(ConsoleSnapshot(survey_state=dict(
        connected=True, directory=str(tmp_path / 'capture' / 'survey'))))
    assert tab.bag_card.directory.text() == str(tmp_path / 'capture' / 'bags')
    assert tab.bag_card.directory.isReadOnly()
    tab.set_recording_mode('実機', '自律走行', '稲城')
    assert tab.bag_card.directory.text() == str(tmp_path / 'manual')
    assert not tab.bag_card.directory.isReadOnly()
    tab.survey_card.command_requested.emit('stop')
    assert commands == ['stop']


@pytest.mark.parametrize('status', [NodeLaunchStatus.STARTING, NodeLaunchStatus.RUNNING,
                                   NodeLaunchStatus.STOPPING])
def test_autonomous_recording_rejects_manual_start_using_fresh_state(app, status):
    starts = []
    snapshot = ConsoleSnapshot(launch_profiles={
        'icart_icp_route': LaunchProfileState('icart_icp_route', status=status)})
    core = SimpleNamespace(send_survey_command=lambda command: None,
                           build_snapshot=lambda: snapshot,
                           bag_recorder=SimpleNamespace(start=starts.append))
    tab = RecordingTab(core=core)
    tab.start_bag('/different-root')
    assert starts == []
    tab.update_snapshot(snapshot)
    assert not tab.bag_card.start_button.isEnabled()
    assert '起動ログ' in tab.bag_card.status.text()
    snapshot.bag_state = BagState(state='RECORDING')
    tab.update_snapshot(snapshot)
    assert tab.bag_card.stop_button.isEnabled()
    snapshot.launch_profiles['icart_icp_route'].status = NodeLaunchStatus.STOPPED
    snapshot.bag_state = BagState(state='SAVED')
    tab.update_snapshot(snapshot)
    assert tab.bag_card.start_button.isEnabled()


def test_explicitly_disabled_autonomous_recording_does_not_block_manual(app):
    starts = []
    snapshot = ConsoleSnapshot(launch_profiles={
        'icart_recorded_route': LaunchProfileState('icart_recorded_route',
            status=NodeLaunchStatus.RUNNING, override_inputs={'record_bag': 'false'})})
    core = SimpleNamespace(send_survey_command=lambda command: None,
                           build_snapshot=lambda: snapshot,
                           bag_recorder=SimpleNamespace(start=starts.append,
                                                        snapshot=lambda: BagState()))
    tab = RecordingTab(core=core)
    tab.update_snapshot(snapshot)
    tab.start_bag('/manual')
    assert starts == ['/manual']
