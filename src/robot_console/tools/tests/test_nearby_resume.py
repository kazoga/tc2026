from dataclasses import replace
from datetime import datetime, timezone
import pytest
from PyQt5 import QtWidgets
from robot_console.core.snapshot_model import ConsoleSnapshot, RouteView, RouteWaypointView, LocalizationStateView, FollowerView
from robot_console.core.freshness import FreshnessLevel
from robot_console.core.nearby_waypoints import nearby_waypoints, heading_text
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
