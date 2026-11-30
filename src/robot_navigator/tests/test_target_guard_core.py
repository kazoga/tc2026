"""目標の期限・世代・明示復旧の契約を時計とROSに依存せず検証する。"""
import math

import pytest

from robot_navigator.target_guard_core import TargetGuard


def sample(guard, time=10., **changes):
    values = dict(version=1, state='RUNNING', issued=time, now=time, ros_now=time,
                  target_valid=True, target_stamp=9., manual_start_stamp=0.)
    values.update(changes)
    return guard.receive(**values)


def running():
    guard = TargetGuard()
    guard.route(1, 9.)
    assert sample(guard)
    return guard


@pytest.mark.parametrize('timeout', [0., -1., math.nan, math.inf])
def test_timeout_cannot_be_disabled_or_invalid(timeout):
    with pytest.raises(ValueError):
        TargetGuard(timeout)


def test_startup_requires_matching_route_and_fresh_atomic_target():
    guard = TargetGuard()
    assert not sample(guard)
    guard.route(1, 9.)
    assert sample(guard)
    assert guard.valid and not guard.recovery_required


def test_initial_input_wait_does_not_authorize_or_latch_a_recovery():
    guard = TargetGuard()
    guard.route(1, 9.)
    assert not sample(guard, inputs_ready=False)
    assert not guard.ever_authorized and not guard.recovery_required
    assert sample(guard, 10.1, inputs_ready=True)


def test_input_loss_does_not_accept_start_before_input_recovery():
    guard = running()
    assert not sample(guard, 10.1, inputs_ready=False)
    assert not sample(guard, 10.2, inputs_ready=False,
                      manual_start_stamp=10.15, target_stamp=10.16)
    assert guard.recovery_barrier is None and guard.recovery_required
    assert not sample(guard, 10.3, manual_start_stamp=10.15, target_stamp=10.16)
    assert sample(guard, 10.4, manual_start_stamp=10.35, target_stamp=10.36)


@pytest.mark.parametrize('state', ['IDLE', 'WAITING_STOP', 'STAGNATION_DETECTED',
                                  'WAITING_REROUTE', 'WAITING_OBSTACLE', 'FINISHED',
                                  'ERROR', 'unexpected'])
def test_non_driving_state_revokes_target_immediately(state):
    guard = running()
    assert not sample(guard, 10.1, state=state)
    assert not guard.valid


def test_unchanged_long_segment_target_renews_with_heartbeat():
    guard = running()
    for i in range(1, 100):
        assert sample(guard, 10. + i*.5, target_stamp=9.)
    assert not guard.recovery_required


@pytest.mark.parametrize('state', ['RUNNING', 'AVOIDING', 'ALIGNING_STOP'])
def test_moving_states_can_authorize_target(state):
    guard = running()
    assert sample(guard, 10.1, state=state)


def test_expiry_boundary_requires_fresh_state_then_new_manual_ack_and_target():
    guard = running()
    assert guard.expire(10.999, 10.999)
    assert not guard.expire(11., 11.)
    assert not guard.valid and guard.recovery_required
    # 途絶中の開始操作と、復帰heartbeatだけでは再始動しない。
    assert not sample(guard, 11.1, manual_start_stamp=11.05, target_stamp=11.05)
    assert not sample(guard, 11.2)
    # 復帰確認後の開始と、その開始より新しい指令が両方必要。
    assert not sample(guard, 11.3, manual_start_stamp=11.25)
    assert sample(guard, 11.4, manual_start_stamp=11.25, target_stamp=11.3)
    assert not guard.recovery_required


def test_receive_checks_gap_even_if_control_timer_has_not_run():
    guard = running()
    assert not sample(guard, 11.1)
    assert guard.recovery_required


def test_error_and_old_manual_ack_do_not_resume_on_running():
    guard = running()
    assert not sample(guard, 10.1, state='ERROR')
    assert not sample(guard, 10.2, manual_start_stamp=10.15, target_stamp=10.15)
    assert not sample(guard, 10.3, manual_start_stamp=10.15, target_stamp=10.15)
    assert sample(guard, 10.4, manual_start_stamp=10.35, target_stamp=10.36)


def test_error_during_recovery_requires_another_post_recovery_start():
    guard = running()
    guard.fault('input_stale', 10.1)
    assert not sample(guard, 10.2, state='IDLE', target_valid=False)
    assert not sample(guard, 10.3, state='ERROR', manual_start_stamp=10.25)
    assert not sample(guard, 10.4, manual_start_stamp=10.25, target_stamp=10.35)
    assert not sample(guard, 10.5, manual_start_stamp=10.25, target_stamp=10.35)
    assert sample(guard, 10.6, manual_start_stamp=10.55, target_stamp=10.56)


def test_normal_signal_stop_and_replan_do_not_latch_a_fault():
    guard = running()
    assert not sample(guard, 10.1, state='WAITING_STOP', target_valid=False)
    assert not guard.recovery_required
    assert sample(guard, 10.2, target_stamp=10.15)
    assert not sample(guard, 10.3, state='WAITING_REROUTE', target_valid=False)
    assert guard.route(2, 10.4)
    assert sample(guard, 10.5, version=2, target_stamp=10.45)
    assert not guard.recovery_required


def test_obstacle_wait_stops_without_latching_and_clearance_can_resume_same_target():
    guard = running()
    assert not sample(guard, 10.1, state='WAITING_OBSTACLE', target_valid=False)
    assert not guard.recovery_required
    assert sample(guard, 10.2, target_stamp=9.)


def test_old_route_and_target_cannot_be_used_after_replan():
    guard = running()
    guard.route(2, 10.1)
    assert not guard.valid
    assert not sample(guard, 10.2, version=1)
    assert not sample(guard, 10.3, version=2, target_stamp=9.)
    assert sample(guard, 10.4, version=2, target_stamp=10.1)
    received = guard.received
    assert not sample(guard, 10.5, version=1, issued=10.)
    assert guard.received == received and not guard.recovery_required
    assert sample(guard, 10.6, version=2, target_stamp=10.1)


def test_route_change_does_not_hide_a_heartbeat_dropout():
    guard = running()
    guard.route(2, 10.1)
    assert not guard.expire(11., 11.)
    assert not sample(guard, 11.1, version=2, target_stamp=11.05)
    assert guard.recovery_required
    assert sample(guard, 11.3, version=2, target_stamp=11.25, manual_start_stamp=11.2)


@pytest.mark.parametrize('changes', [dict(issued=9.), dict(issued=11.), dict(issued=math.nan),
    dict(issued=10.), dict(now=math.nan), dict(target_stamp=11.),
    dict(target_stamp=math.nan), dict(target_valid=False)])
def test_bad_stamp_or_invalid_target_revokes_and_latches(changes):
    guard = running()
    assert not sample(guard, 10.1, **changes)
    assert not guard.valid and guard.recovery_required


def test_old_messages_cannot_renew_lease():
    guard = running()
    assert not sample(guard, 10.9, issued=9.)
    assert guard.received == 10.
    assert not guard.expire(11., 11.)


def test_receiving_late_heartbeat_does_not_extend_its_issue_deadline():
    guard = TargetGuard()
    guard.route(1, 9.)
    assert sample(guard, 10., issued=9.01)
    assert not guard.expire(10.02, 10.02)
    assert not guard.valid and guard.recovery_required


def test_route_change_preserves_issue_deadline_of_delayed_heartbeat():
    guard = TargetGuard()
    guard.route(1, 9.)
    assert sample(guard, 10., issued=9.01)
    guard.route(2, 10.005)
    assert not guard.expire(10.02, 10.02)
    assert not sample(guard, 10.03, version=2, target_stamp=10.025)
    assert guard.recovery_required
    assert sample(guard, 10.05, version=2, target_stamp=10.045, manual_start_stamp=10.04)


def test_fresh_state_cannot_roll_back_to_an_older_target():
    guard = running()
    assert sample(guard, 10.1, target_stamp=10.)
    assert not sample(guard, 10.2, target_stamp=9.)
    assert guard.recovery_required and guard.reason == 'target_out_of_order'


def test_future_manual_ack_cannot_authorize_resume():
    guard = running()
    guard.fault('input_stale', 10.1)
    assert not sample(guard, 10.2)
    assert not sample(guard, 10.3, target_stamp=10.25, manual_start_stamp=11.)
    assert guard.recovery_required


def test_alignment_timeout_requires_post_recovery_manual_start_and_fresh_target():
    guard = running()
    assert sample(guard, 10.1, state='ALIGNING_STOP')
    assert not guard.expire(11.2, 11.2)
    assert not sample(guard, 11.3, state='ALIGNING_STOP',
                      manual_start_stamp=11.25, target_stamp=11.25)
    assert guard.reason == 'manual_resume_required'
    assert sample(guard, 11.5, state='ALIGNING_STOP',
                  manual_start_stamp=11.4, target_stamp=11.45)
    assert guard.valid and not guard.recovery_required
