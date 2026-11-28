import json
from types import SimpleNamespace
from dataclasses import replace
import pytest
from PyQt5 import QtWidgets
from robot_console.core.console_core import ConsoleCore
from robot_console.core.snapshot_model import ConsoleSnapshot
from robot_console.core.icp_readiness import icp_ready
from robot_console.utils import NodeLaunchStatus
from robot_console.ui_qt.widgets.manual_ops_card import ManualOpsCard


def ready_status():
    return dict(state='ICP_TRACKING',has_pose=True,map_correction_age_s=.1,
                reason='icp_ok',metrics=dict(overlap=.95,median_m=.12))


def test_unready_start_is_not_sent_or_queued_and_localization_does_not_start_driving():
    core=ConsoleCore(); sent=[];core.bind_publishers(manual_start=sent.append)
    state=core._launch_states['icart_icp_route']
    core._launch_states['icart_icp_route']=replace(state,status=NodeLaunchStatus.RUNNING)
    core.send_manual_start(True);assert sent==[]
    core.update_icp_status(SimpleNamespace(data=json.dumps(ready_status())))
    assert core.build_snapshot().icp_status['connected']
    assert sent==[]  # 推定成立だけでは、以前拒否した開始要求を実行しない。
    core.send_manual_start(True);assert sent==[True]
    core._icp_status_received-=2
    core.send_manual_start(True);assert sent==[True]


@pytest.mark.parametrize('state',['WAIT_INITIAL_POSE','INITIALIZING','NO_LIO','LIO_PREDICTION'])
def test_start_disabled_before_confirmed_map_matching(state):
    assert not icp_ready(dict(ready_status(),connected=True,state=state))


def test_card_shows_quality_before_start_and_disables_on_stale_status():
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    card=ManualOpsCard();core=ConsoleCore()
    core._launch_states['icart_icp_route']=replace(core._launch_states['icart_icp_route'],status=NodeLaunchStatus.RUNNING)
    snapshot=core.build_snapshot();card.update_localization_check(snapshot)
    assert not card._start_button.isEnabled()
    snapshot.icp_status=dict(ready_status(),connected=True)
    snapshot.localization_state.x_m=1.;snapshot.localization_state.y_m=2.;snapshot.localization_state.yaw_deg=30.
    card.update_localization_check(snapshot)
    assert card._start_button.isEnabled()
    assert '95.0%' in card._icp_check_label.text()
    assert 'X=1.00' in card._icp_check_label.text()
    snapshot.icp_status['connected']=False;card.update_localization_check(snapshot)
    assert not card._start_button.isEnabled()
    assert '情報途絶' in card._icp_check_label.text()


def test_external_icp_staleness_blocks_every_start_without_queueing():
    core = ConsoleCore()
    sent = []
    core.bind_publishers(manual_start=sent.append)
    core.update_icp_status(SimpleNamespace(data=json.dumps(ready_status())))
    core.send_manual_start(True)
    assert sent == [True]
    core._icp_status_received -= 2
    core.send_manual_start(True)
    assert sent == [True]
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    card = ManualOpsCard()
    card.update_localization_check(core.build_snapshot())
    assert not card._start_button.isEnabled()
    core.send_manual_start(False)
    assert sent == [True, False]


def test_rtk_primary_tracking_enables_start_and_disables_when_stale():
    rtk_ready = dict(state='RTK_TRACKING', connected=True, has_pose=True,
                     rtk_age_s=0.1, map_correction_age_s=None, reason='rtk_ok')
    assert icp_ready(rtk_ready)
    assert not icp_ready(dict(rtk_ready, rtk_age_s=0.8))
    assert not icp_ready(dict(rtk_ready, rtk_age_s=None))
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    card = ManualOpsCard()
    core = ConsoleCore()
    core._launch_states['icart_icp_route'] = replace(
        core._launch_states['icart_icp_route'], status=NodeLaunchStatus.RUNNING)
    snapshot = core.build_snapshot()
    snapshot.icp_status = rtk_ready
    card.update_localization_check(snapshot)
    assert card._start_button.isEnabled()
    assert 'RTK優先測位中' in card._icp_check_label.text()
