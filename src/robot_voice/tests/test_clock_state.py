import json
import pytest
from robot_voice.voice_node import ntp_state


@pytest.mark.parametrize('ready', [True, False])
def test_ntp_independent_of_lidar_and_aggregate_ready(tmp_path, ready):
    path = tmp_path/'status.json'
    path.write_text(json.dumps(dict(checked_monotonic=10., boot_id='boot', clock_source='ntp',
        clock_ready=ready, ready=False, lidar_ready=False, error='LiDAR disconnected')))
    assert ntp_state(path, 11., 'boot') is ready


@pytest.mark.parametrize('patch,now,boot', [({}, 15., 'boot'), ({}, 9., 'boot'),
    ({}, 11., 'other'), ({'clock_source': 'ptp'}, 11., 'boot'),
    ({'clock_error': 'timeout'}, 11., 'boot'), ({'clock_ready': 'true'}, 11., 'boot')])
def test_invalid_clock_state_is_unknown(tmp_path, patch, now, boot):
    path = tmp_path/'status.json'
    state = dict(checked_monotonic=10., boot_id='boot', clock_source='ntp', clock_ready=True)
    state.update(patch); path.write_text(json.dumps(state))
    assert ntp_state(path, now, boot) is None
