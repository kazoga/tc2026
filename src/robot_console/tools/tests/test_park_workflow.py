import json
from pathlib import Path

import pytest
from PyQt5 import QtWidgets

from robot_console.ui_qt.park_workflow_tab import ParkWorkflowTab
from robot_console.ui_qt.launch_settings_tab import LaunchSettingsTab
from robot_console.core.snapshot_model import ConsoleSnapshot
from robot_console.core.bag_recorder import BagState
from robot_console.core.freshness import FreshnessLevel


@pytest.fixture
def app():
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication([])


def test_height_is_required_absolute_and_configuration_is_only_prepared(app):
    tab = ParkWorkflowTab(); calls=[]
    tab.prepare_requested.connect(lambda *v:calls.append(v))
    tab._prepare(); assert not calls
    tab.height.setValue(1.12); tab._prepare()
    assert calls[0][0] == 1.12
    settings=LaunchSettingsTab(); changed=[]
    settings.argument_changed.connect(lambda *v:changed.append(v))
    settings.configure_recorded_workflow('icart_real_survey',dict(site='稲城',localization_mode='gnss',master_height_ground_m='1.120'))
    assert settings.plan.ordered_profile_ids == ['icart_real_survey']
    assert settings.state_for('icart_real_survey').override_inputs['master_height_ground_m']=='1.120'
    assert ('icart_real_survey','localization_mode','gnss') in changed


def test_stale_rtk_and_recording_do_not_enable_analysis(app):
    tab=ParkWorkflowTab(); snapshot=ConsoleSnapshot()
    snapshot.gps_state.rtk_state='RTK_FIX'
    snapshot.gps_state.status_freshness=FreshnessLevel.LOST
    snapshot.bag_state=BagState(state='RECORDING',output='/bag')
    tab.update_snapshot(snapshot)
    assert '現在のFIXとは判定しません' in tab.live.text()
    assert not tab.rtk.isEnabled() and not tab.mapping.isEnabled()
    assert tab.stop_record.isEnabled()
    snapshot.bag_state.state='SAVED'
    tab.update_snapshot(snapshot)
    assert tab.paths['bag'].text()=='/bag'
    assert tab.rtk.isEnabled()


def test_map_route_prepare_requires_explicit_preview_confirmation(app):
    tab=ParkWorkflowTab(); selected=[]
    tab.route_requested.connect(lambda *v:selected.append(v))
    tab._apply_route()
    assert not selected and not tab.apply_route.isEnabled()


def test_icp_plan_contains_matching_pair_and_inherited_mount(app):
    settings=LaunchSettingsTab()
    settings.configure_recorded_workflow('icart_icp_route',dict(route_directory='/park/route',
        icp_map_manifest='/park/map/map_manifest.json',antenna_baseline_m='0',master_forward_m=''))
    assert settings.plan.ordered_profile_ids==['icart_icp_route']
    state=settings.state_for('icart_icp_route').override_inputs
    assert state['route_directory']=='/park/route'
    assert state['icp_map_manifest']=='/park/map/map_manifest.json'
    assert state['antenna_baseline_m']=='0'


def test_survey_destination_tracks_site_and_is_read_only(app):
    from icart_bringup.record_paths import site_record_root
    settings = LaunchSettingsTab()
    settings.configure_recorded_workflow('icart_real_survey', dict(site='稲城', output_root='auto'))
    for site in ('稲城', 'つくば'):
        settings._on_argument_changed('icart_real_survey', 'site', site)
        settings._update_config_panel()
        field = settings._argument_widgets['output_root']
        assert field.isReadOnly()
        assert str(site_record_root(site)) in field.text()
        assert settings.state_for('icart_real_survey').override_inputs['output_root'] == 'auto'


def test_logging_never_shows_map_matching_controls(app):
    settings = LaunchSettingsTab()
    settings.configure_recorded_workflow('icart_real_survey', dict(site='稲城', localization_mode='gnss'))
    settings._update_config_panel()
    assert 'icp_map_manifest' not in settings._argument_widgets
    settings._on_argument_changed('icart_real_survey', 'localization_mode', 'icp')
    assert 'icp_map_manifest' not in settings._argument_widgets
    settings._on_argument_changed('icart_real_survey', 'localization_mode', 'gnss')
    assert 'icp_map_manifest' not in settings._argument_widgets
