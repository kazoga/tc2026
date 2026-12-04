from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS
import subprocess,shutil
import pytest
from PyQt5 import QtCore, QtWidgets
from robot_console.core.console_core import ConsoleCore
from robot_console.core.snapshot_model import ConsoleSnapshot,FollowerView
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.gpt_test_mode import gpt_test_view
from robot_console.core.route_adapter import follower_view_from_msg
from robot_console.web.json_codec import build_snapshot_payload
from robot_console.ui_qt.widgets.gpt_test_banner import GptTestBanner


def message(enabled=False):
    return NS(state='IDLE',gpt_test_mode=enabled,active_waypoint_index=0,active_waypoint_label='WP1',
              avoidance_attempt_count=0,front_blocked=False,front_clearance_m=5.,left_offset_m=0.,right_offset_m=0.)


def scene(enabled=False,state='IDLE'):
    return ConsoleSnapshot(follower_state=FollowerView(state=state,gpt_test_mode=enabled,freshness=FreshnessLevel.OK))


def test_mode_is_confirmed_from_follower_not_service_reply():
    core=ConsoleCore();calls=[];starts=[]
    try:
        core.update_follower_state(message());core.gpt_test_mode_client=calls.append
        core.bind_publishers(manual_start=starts.append)
        core.request_gpt_test_mode(True)
        assert calls==[True] and not gpt_test_view(core.build_snapshot())['active']
        core.send_manual_start(True);assert not starts
        core.complete_gpt_test_mode(True,'accepted')
        assert gpt_test_view(core.build_snapshot())['pending']
        core.update_follower_state(message(True))
        view=gpt_test_view(core.build_snapshot())
        assert view['active'] and not view['pending']
        core.request_gpt_test_mode(False);core.complete_gpt_test_mode(False,'走行中')
        assert gpt_test_view(core.build_snapshot())['active']
        assert '走行中' in gpt_test_view(core.build_snapshot())['detail']
    finally:core.shutdown()


def test_unconfirmed_switch_times_out_without_claiming_normal_mode():
    core=ConsoleCore()
    try:
        core.update_follower_state(message(True));core.gpt_test_mode_client=lambda enabled:None
        core.request_gpt_test_mode(False);core.complete_gpt_test_mode(True,'accepted')
        core._gpt_test_request['deadline']=-1.
        view=gpt_test_view(core.build_snapshot())
        assert view['active'] and not view['pending'] and '確認できません' in view['detail']
    finally:core.shutdown()


@pytest.mark.parametrize('freshness',[FreshnessLevel.STALE,FreshnessLevel.LOST])
def test_last_known_test_warning_survives_lost_telemetry(freshness):
    snapshot=scene(True);snapshot.follower_state.freshness=freshness
    v=gpt_test_view(snapshot)
    assert v['active'] and not v['known'] and v['tone']=='danger' and not v['can_change']
    assert '未確認' in v['title']
    assert build_snapshot_payload(snapshot)['gpt_test_mode']==v


def test_old_follower_without_mode_field_is_unknown():
    msg=message();del msg.gpt_test_mode
    snapshot=scene();snapshot.follower_state=replace(follower_view_from_msg(msg),freshness=FreshnessLevel.OK)
    view=gpt_test_view(snapshot)
    assert not view['known'] and not view['can_change'] and '未確認' in view['title']


def test_gui_toggle_sends_request_without_optimistic_switch():
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    bar=GptTestBanner();requests=[];bar.change_requested.connect(requests.append)
    bar.update_snapshot(scene());bar.button.click()
    assert requests==[True] and '通常モード' in bar.title.text()
    bar.update_snapshot(scene(True));assert '本番用ではありません' in bar.title.text()
    bar.button.click();assert requests==[True,False]
    bar.update_snapshot(scene(True,'RUNNING'));assert not bar.button.isEnabled()
    bar.close()


@pytest.mark.parametrize('size', [(1280, 720), (1024, 768)])
def test_test_mode_is_visible_across_tabs_and_on_start_button(size):
    from robot_console.ui_qt.main_window import MainWindow
    app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    w=MainWindow();w.clock_sync_warning._timer.stop()
    w.clock_sync_warning._reader=lambda:(False,'PC時刻の監視情報が届いていません');w.clock_sync_warning.refresh()
    snapshot=scene(True)
    snapshot.task_a_recovery=dict(enabled=True)
    w.update_snapshot(snapshot);w.resize(*size);w.show();app.processEvents()
    assert (w.width(),w.height())==size
    for widget in (w.gpt_test_banner,w.dashboard_tab.manual_ops_card._start_button,
                   w.dashboard_tab.manual_ops_card._clear_button):
        assert w.rect().contains(QtCore.QRect(widget.mapTo(w,QtCore.QPoint()),widget.size()))
    assert 'GPTテスト' in w.windowTitle()
    assert 'GPTテスト走行' in w.dashboard_tab.manual_ops_card._start_button.text()
    for index in range(w.tab_widget.count()):
        w.tab_widget.setCurrentIndex(index);app.processEvents();assert w.gpt_test_banner.isVisible()
    w.update_snapshot(scene(False));assert w.windowTitle()=='Robot Console'
    assert 'GPTテスト' not in w.dashboard_tab.manual_ops_card._start_button.text()
    w.close()


def test_remote_warning_stays_visible_when_fetch_stops():
    node=shutil.which('node')
    if not node:pytest.skip('node unavailable')
    script=Path(__file__).parents[2]/'robot_console/web/static/app.js'
    js="""
const fs=require('fs'),vm=require('vm'),assert=require('assert');
const banner={dataset:{},textContent:''};
const context=vm.createContext({document:{getElementById:id=>id==='gpt-test-alert'?banner:null},
window:{matchMedia:()=>({matches:false})},Date});
vm.runInContext(fs.readFileSync(process.argv[1],'utf8').split('\\ninitMap();')[0],context);
vm.runInContext("renderGptTestMode({active:true,known:true,tone:'danger',title:'GPTテストモード有効',detail:'1回失敗'})",context);
assert(banner.textContent.includes('GPTテストモード有効'));
vm.runInContext('renderDrivingStatus(null,true)',context);
assert(banner.dataset.tone==='danger' && banner.textContent.includes('未確認'));
vm.runInContext("renderGptTestMode({active:false,known:true,tone:'normal',title:'通常モード',detail:''})",context);
assert(banner.dataset.tone==='normal' && banner.textContent.includes('通常モード'));
"""
    r=subprocess.run([node,'-e',js,str(script)],capture_output=True,text=True,timeout=10)
    assert r.returncode==0,r.stderr
