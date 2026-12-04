from dataclasses import replace
from datetime import datetime, timezone
import pytest
from PyQt5 import QtWidgets
from robot_console.core.snapshot_model import ConsoleSnapshot, RouteView, RouteWaypointView, LocalizationStateView, FollowerView
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.nearby_waypoints import nearby_waypoints, waypoint_by_index, heading_text
from robot_console.ui_qt.widgets.route_resume_dialog import RouteResumeDialog


def scene():
    return ConsoleSnapshot(
        route_state=RouteView(route_version=100, geometry_version=100, frame_id='map', waypoints=[
            RouteWaypointView(index=i, label=f'point {i}', x_m=x, y_m=y, line_stop=(i == 1))
            for i, (x, y) in enumerate([(5, 0), (1, 0), (1, 1), (0, 25), (float('nan'), 0)])]),
        localization_state=LocalizationStateView(x_m=0., y_m=0., yaw_deg=0., frame_id='map',
                                                freshness=FreshnessLevel.OK, enu_freshness=FreshnessLevel.OK))


def test_candidates_are_distance_sorted_with_flags_and_direction():
    s = scene()
    cs = nearby_waypoints(s.route_state, s.localization_state, radius=10)
    assert [c.index for c in cs] == [1, 2, 0]
    assert cs[0].attributes == '停止線'
    assert cs[0].heading_deg == 90
    assert heading_text(180, 0) == '西 / 車体と180°差'


@pytest.mark.parametrize('change', [dict(enu_freshness=FreshnessLevel.STALE), dict(frame_id='odom'), dict(x_m=None)])
def test_no_candidates_without_valid_same_frame_pose(change):
    s = scene()
    assert not nearby_waypoints(s.route_state, replace(s.localization_state, **change))


def test_mismatched_geometry_version_is_not_actionable():
    s = scene()
    assert not nearby_waypoints(replace(s.route_state, route_version=101), s.localization_state)


def test_dialog_requires_selection_service_success_and_matching_follower_ack():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    dialog = RouteResumeDialog()
    s = scene()
    calls, starts = [], []
    dialog.select_start_requested.connect(lambda *args: calls.append(args))
    dialog.start_requested.connect(starts.append)
    dialog.update_snapshot(s)
    assert not dialog.apply_button.isEnabled()
    dialog.select_index(1)
    dialog.apply_button.click()
    assert calls == [(100, 1)] and not starts
    assert not dialog.start_button.isEnabled()
    s.route_resume = dict(index=1, pending=False, success=True, version=101, message='設定済み')
    s.route_state = replace(s.route_state, route_version=101, geometry_version=101)
    s.follower_state = FollowerView(state='IDLE', route_version=100, active_waypoint_index=1, updated_at=datetime.now(timezone.utc))
    dialog.update_snapshot(s)
    assert not dialog.start_button.isEnabled()
    s.follower_state = replace(s.follower_state, route_version=101)
    dialog.update_snapshot(s)
    assert dialog.start_button.isEnabled()
    dialog.select_index(0)
    assert not dialog.start_button.isEnabled()
    dialog.select_index(1)
    assert dialog.start_button.isEnabled()
    s.icp_status = dict(state='ICP_TRACKING', connected=False, has_pose=True, map_correction_age_s=.1)
    dialog.update_snapshot(s)
    assert not dialog.start_button.isEnabled()
    dialog._start()
    assert starts == []
    s.icp_status['connected'] = True
    dialog.update_snapshot(s)
    assert dialog.start_button.isEnabled()
    dialog.start_button.click()
    dialog.start_button.click()
    assert starts == [True]
    dialog.close()


@pytest.fixture
def dialog():
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([])
    dialog = RouteResumeDialog()
    yield dialog
    dialog.close()


def test_number_selects_point_outside_nearby_list_and_requires_ack_before_start(dialog):
    s = scene()
    dialog.radius.setCurrentIndex(0)  # 10mの近傍一覧に25m先の3番は現れない。
    dialog.update_snapshot(s)
    assert 3 not in [c.index for c in dialog.candidates]
    calls, starts = [], []
    dialog.select_start_requested.connect(lambda *args: calls.append(args))
    dialog.start_requested.connect(starts.append)
    dialog.number_input.setText('3')
    dialog.number_button.click()
    assert dialog.selected == 3
    assert 'point 3' in dialog.details.text() and '25.00 m' in dialog.details.text()
    dialog.apply_button.click()
    assert calls == [(100, 3)] and not starts
    assert not dialog.start_button.isEnabled()
    s.route_state = replace(s.route_state, route_version=101, geometry_version=101)
    s.route_resume = dict(index=3, pending=False, success=True, version=101, message='設定済み')
    s.follower_state = FollowerView(state='IDLE', route_version=101, active_waypoint_index=3,
                                    updated_at=datetime.now(timezone.utc))
    dialog.update_snapshot(s)
    assert dialog.selected == 3 and dialog.start_button.isEnabled()
    dialog.start_button.click()
    assert starts == [True]


@pytest.mark.parametrize('text', ['', '-1', '5', '235', '1.5', 'WP0608', '9'*100])
def test_invalid_number_does_not_retain_old_selection_or_send_requests(dialog, text):
    dialog.update_snapshot(scene())
    dialog.select_index(1)
    calls = []
    dialog.select_start_requested.connect(lambda *args: calls.append(args))
    dialog.number_input.setText(text)
    dialog.number_button.click()
    assert dialog.selected is None
    assert not dialog.apply_button.isEnabled() and not dialog.start_button.isEnabled()
    assert '0〜4' in dialog.status.text()
    dialog.apply_button.click()
    assert not calls


def test_zero_is_a_valid_start_index(dialog):
    dialog.update_snapshot(scene())
    dialog.number_input.setText('0')
    dialog.number_button.click()
    assert dialog.selected == 0 and dialog.apply_button.isEnabled()


def test_number_selection_remains_available_while_start_request_is_pending(dialog):
    s = scene()
    dialog.update_snapshot(s)
    calls, starts = [], []
    dialog.select_start_requested.connect(lambda *args: calls.append(args))
    dialog.start_requested.connect(starts.append)
    dialog.select_index(1)
    dialog.apply_button.click()
    s.route_resume = dict(index=1, pending=True)
    dialog.update_snapshot(s)
    assert dialog.number_input.isEnabled() and dialog.number_button.isEnabled()
    dialog.number_input.setText('3')
    dialog.number_button.click()
    assert dialog.selected == 3
    assert 'point 3' in dialog.details.text()
    assert not dialog.apply_button.isEnabled() and not dialog.start_button.isEnabled()
    dialog.apply_button.click()
    assert calls == [(100, 1)] and not starts


def test_number_button_explains_missing_route_and_recovers_on_receive(dialog):
    dialog.update_snapshot(ConsoleSnapshot())
    assert dialog.number_input.isEnabled() and dialog.number_button.isEnabled()
    dialog.number_input.setText('3')
    dialog.number_button.click()
    assert 'ルート' in dialog.status.text()
    assert not dialog.apply_button.isEnabled() and not dialog.start_button.isEnabled()
    dialog.update_snapshot(scene())
    dialog.number_button.click()
    assert dialog.selected == 3 and dialog.apply_button.isEnabled()


@pytest.mark.parametrize('pending_visible', [False, True])
def test_editing_during_request_keeps_reply_tracking_but_requires_new_apply(dialog, pending_visible):
    s = scene()
    dialog.update_snapshot(s)
    dialog.number_input.setText('3')
    dialog.number_button.click()
    dialog.apply_button.click()
    if pending_visible:
        s.route_resume = dict(index=3, pending=True)
        dialog.update_snapshot(s)
    dialog.number_button.click()
    assert dialog.selected == 3 and not dialog.apply_button.isEnabled()
    s.route_state = replace(s.route_state, route_version=101, geometry_version=101)
    s.route_resume = dict(index=3, pending=False, success=True, version=101, message='設定済み')
    s.follower_state = FollowerView(state='IDLE', route_version=101, active_waypoint_index=3,
                                    updated_at=datetime.now(timezone.utc))
    dialog.update_snapshot(s)
    assert not dialog._awaiting_result and not dialog.start_button.isEnabled()
    dialog.number_button.click()
    assert dialog.selected == 3 and dialog.apply_button.isEnabled()
    assert not dialog.start_button.isEnabled()


def test_unexpected_success_version_does_not_leave_request_waiting(dialog):
    s = scene()
    dialog.update_snapshot(s)
    dialog.select_index(1)
    dialog.apply_button.click()
    s.route_resume = dict(index=1, expected_version=100, pending=False, success=True,
                         version=102, message='設定済み')
    s.route_state = replace(s.route_state, route_version=102, geometry_version=102)
    dialog.update_snapshot(s)
    assert not dialog._awaiting_result and not dialog.start_button.isEnabled()
    dialog.number_input.setText('1')
    dialog.number_button.click()
    assert dialog.apply_button.isEnabled()


def test_enter_selects_number_without_applying_or_starting(dialog):
    from PyQt5 import QtCore, QtTest
    dialog.update_snapshot(scene())
    calls, starts = [], []
    dialog.select_start_requested.connect(lambda *args: calls.append(args))
    dialog.start_requested.connect(starts.append)
    dialog.number_input.setText('3')
    QtTest.QTest.keyClick(dialog.number_input, QtCore.Qt.Key_Return)
    assert dialog.selected == 3
    assert not calls and not starts


def test_editing_number_clears_previously_confirmed_start(dialog):
    from PyQt5 import QtCore, QtTest
    s = scene()
    dialog.update_snapshot(s)
    dialog.number_input.setText('1')
    dialog.number_button.click()
    dialog.apply_button.click()
    s.route_resume = dict(index=1, pending=False, success=True, version=101, message='設定済み')
    s.route_state = replace(s.route_state, route_version=101, geometry_version=101)
    s.follower_state = FollowerView(state='IDLE', route_version=101, active_waypoint_index=1,
                                   updated_at=datetime.now(timezone.utc))
    dialog.update_snapshot(s)
    assert dialog.start_button.isEnabled()
    QtTest.QTest.keyClick(dialog.number_input, QtCore.Qt.Key_Backspace)
    dialog.update_snapshot(s)
    assert dialog.selected is None and not dialog.start_button.isEnabled()


def test_far_number_can_be_inspected_but_cannot_be_applied(dialog):
    s = scene()
    s.route_state.waypoints[3] = replace(s.route_state.waypoints[3], y_m=100.000001)
    dialog.update_snapshot(s)
    dialog.number_input.setText('3')
    dialog.number_button.click()
    assert dialog.selected == 3
    assert '100 m以内' in dialog.details.text()
    assert not dialog.apply_button.isEnabled()


@pytest.mark.parametrize('distance', [31., 50., 100.])
def test_numbered_start_accepts_extended_distance(dialog, distance):
    s = scene()
    s.route_state.waypoints[3] = replace(s.route_state.waypoints[3], y_m=distance)
    dialog.update_snapshot(s)
    dialog.number_input.setText('3')
    dialog.number_button.click()
    assert dialog.selected == 3 and dialog.apply_button.isEnabled()
    assert dialog.local_map.radius >= distance


@pytest.mark.parametrize('radius', [50, 100])
def test_extended_candidate_range_includes_distant_points(dialog, radius):
    s = scene()
    s.route_state.waypoints[3] = replace(s.route_state.waypoints[3], y_m=float(radius))
    dialog.update_snapshot(s)
    assert 3 not in [c.index for c in dialog.candidates]
    dialog.radius.setCurrentIndex(dialog.radius.findData(radius))
    assert 3 in [c.index for c in dialog.candidates]
    dialog.select_index(3)
    assert dialog.apply_button.isEnabled()


@pytest.mark.parametrize('invalid', ['pose', 'frame', 'version', 'coordinate'])
def test_number_selection_requires_current_valid_route_and_position(dialog, invalid):
    s = scene()
    if invalid == 'pose':
        s.localization_state = replace(s.localization_state, enu_freshness=FreshnessLevel.STALE)
    elif invalid == 'frame':
        s.localization_state = replace(s.localization_state, frame_id='odom')
    elif invalid == 'version':
        s.route_state = replace(s.route_state, route_version=101)
    else:
        s.route_state.waypoints[1] = replace(s.route_state.waypoints[1], x_m=float('nan'))
    dialog.update_snapshot(s)
    dialog.number_input.setText('1')
    dialog.number_button.click()
    assert dialog.selected is None and not dialog.apply_button.isEnabled()


def test_external_route_change_invalidates_number_selection(dialog):
    s = scene()
    dialog.update_snapshot(s)
    dialog.number_input.setText('3')
    dialog.number_button.click()
    s.route_state = replace(s.route_state, route_version=101, geometry_version=101)
    dialog.update_snapshot(s)
    assert dialog.selected is None
    assert not dialog.apply_button.isEnabled() and not dialog.start_button.isEnabled()


def test_previous_success_for_same_number_cannot_acknowledge_a_new_request(dialog):
    s = scene()
    s.route_resume = dict(index=1, pending=False, success=True, version=100, message='前回の設定')
    s.follower_state = FollowerView(state='IDLE', route_version=100, active_waypoint_index=1,
                                   updated_at=datetime.now(timezone.utc))
    dialog.update_snapshot(s)
    dialog.number_input.setText('1')
    dialog.number_button.click()
    dialog.apply_button.click()
    dialog.update_snapshot(s)
    assert not dialog.start_button.isEnabled()
    assert dialog._awaiting_result


def test_waypoint_by_index_does_not_confuse_label_or_nearby_rank():
    s = scene()
    assert waypoint_by_index(s.route_state, s.localization_state, 3).distance_m == 25.
    assert waypoint_by_index(s.route_state, s.localization_state, -1) is None
    assert waypoint_by_index(s.route_state, s.localization_state, 5) is None
