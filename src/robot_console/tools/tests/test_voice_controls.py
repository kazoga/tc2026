import json
from pathlib import Path
from types import SimpleNamespace

from PyQt5 import QtWidgets
from robot_console.core.console_core import ConsoleCore
from robot_console.core.launch_profile import LaunchProfileState, LaunchProfileStore
from robot_console.ui_qt.widgets.voice_card import VoiceCard
from robot_console.utils import NodeLaunchStatus


PROFILES = Path(__file__).parents[2]/'config/node_launch_profiles.yaml'


def test_voice_commands_update_next_launch_and_live_node(tmp_path):
    core = ConsoleCore(profile_store=LaunchProfileStore(PROFILES), log_directory=str(tmp_path/'log'))
    sent = []
    core.voice_publisher = sent.append
    core.send_voice_command('waypoints_on')
    assert not sent
    assert core.build_snapshot().launch_profiles['robot_voice'].override_inputs['announce_waypoints'] == 'true'
    core.update_voice_status(SimpleNamespace(data=json.dumps({'announce_waypoints': False})))
    core.send_voice_command('waypoints_off')
    core.send_voice_command('test')
    core.send_voice_command('start_robot')
    assert sent == ['waypoints_off', 'test']
    assert core.build_snapshot().voice_state['connected']
    core._voice_received -= 4.
    core.send_voice_command('test')
    assert sent == ['waypoints_off', 'test']
    assert not core.build_snapshot().voice_state['connected']


def test_voice_card_commands_status_disconnect_and_errors():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    card = VoiceCard()
    requests = []
    card.start_requested.connect(lambda: requests.append('start'))
    card.stop_requested.connect(lambda: requests.append('stop'))
    card.command_requested.connect(requests.append)
    assert not card.waypoints.isChecked()
    assert not card.test.isEnabled()
    card.start.click()
    card.waypoints.setChecked(True)
    running = LaunchProfileState('robot_voice', status=NodeLaunchStatus.RUNNING)
    card.update_state(dict(connected=True, backend_ready=True, announce_waypoints=True,
                          last_text='走行を再開します'), running)
    assert requests == ['start', 'waypoints_on']  # status sync sends no commands
    card.test.click(); card.stop.click()
    assert requests == ['start', 'waypoints_on', 'test', 'stop']
    assert not card.start.isEnabled()
    assert '走行を再開します' in card.last_text.text()
    card.update_state(dict(connected=True, error='スピーカー未接続', backend_ready=True), running)
    assert card.test.isEnabled()  # retry after attaching speaker
    assert 'スピーカー' in card.error.text()
    card.update_state(dict(connected=False), LaunchProfileState('robot_voice'))
    assert not card.test.isEnabled()
    assert card.start.isEnabled()
    card.close()


def test_profile_optional_with_working_launch_arguments():
    store = LaunchProfileStore(PROFILES)
    store.load()
    profile = store.get('robot_voice')
    assert profile.startup_group == 'optional'
    assert profile.default_arguments['announce_waypoints'] == 'false'
    assert profile.package == 'robot_voice'


def test_voice_can_start_alongside_integrated_drive_in_both_orders(tmp_path):
    core = ConsoleCore(profile_store=LaunchProfileStore(PROFILES), log_directory=str(tmp_path/'log'))
    launched = []
    core.launch_manager.launch = lambda profile, **kwargs: launched.append(profile.profile_id)
    core._on_launch_status('icart_recorded_route', NodeLaunchStatus.RUNNING, 123, None)
    core.request_launch('robot_voice')
    assert launched == ['robot_voice']
    core._on_launch_status('icart_recorded_route', NodeLaunchStatus.STOPPED, None, None)
    core._on_launch_status('robot_voice', NodeLaunchStatus.RUNNING, 124, None)
    core.request_launch('icart_real_survey', overrides={'site': '稲城'})
    assert launched == ['robot_voice', 'icart_real_survey']
