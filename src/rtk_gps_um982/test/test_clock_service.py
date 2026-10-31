from rtk_gps_um982.clock_service import PacketHealth
from rtk_gps_um982 import clock_service
import socket
import itertools
import pytest


def feed(health,start=0.,duration=12.,mode=1,age=.002):
    for i in range(int(duration*100)):
        mono=start+i*.01
        for kind in ('lidar','imu'):
            health.observe((kind,mode,int((1700000000.+mono-age)*1e9)),1700000000.+mono,mono)
    return mono


def test_packet_diagnostics_require_both_streams_and_report_failure():
    h=PacketHealth()
    assert not h.snapshot(0.)[0]
    end=feed(h)
    assert h.snapshot(end)[0]
    assert not h.snapshot(end+.3)[0]
    for mode,age in [(0,.002),(1,.02),(1,-.02)]:
        h=PacketHealth();end=feed(h,mode=mode,age=age)
        assert not h.snapshot(end)[0]


def test_time_backwards_has_holdoff():
    h=PacketHealth();end=feed(h)
    h.observe(('imu',1,int(1700000000.*1e9)),1700000000.+end+.01,end+.01)
    assert not h.snapshot(end+.01)[0]


def test_small_regressions_are_counted_but_cumulative_regression_is_rejected():
    h=PacketHealth();end=feed(h)
    peak=h.previous['lidar']
    for retreat in (7_000, 14_000, 100_000):
        h.observe(('lidar',1,peak-retreat),peak/1e9+.002,end+.001)
        assert h.snapshot(end+.001)[0]
    assert h.snapshot(end+.001)[1]['lidar']['minor_backwards'] == 3
    h.observe(('lidar',1,peak-100_001),peak/1e9+.002,end+.002)
    assert not h.snapshot(end+.002)[0]


def clock_state(clock_ok=False, link=True, **changes):
    state = dict(ready=clock_ok and link, clock_ready=clock_ok, link=link,
                 ptp_ready=link, tools={'ptp4l': True, 'chronyc': True, 'ethtool': True})
    state.update(changes)
    return state


def run_service(tmp_path, monkeypatch, states, packet_ok=True):
    states = iter(states)
    processes = []
    records = []
    check_finished = []

    class Process:
        stopped = False
        def poll(self): return 0 if self.stopped else None
        def terminate(self): self.stopped = True
        def wait(self, **kwargs): return 0

    def start(*args, **kwargs):
        process = Process()
        processes.append(process)
        return process

    def check(*args):
        try:
            state = dict(next(states))
        except StopIteration:
            raise KeyboardInterrupt
        if state.pop('ptp_died', False):
            processes[-1].stopped = True
        for _ in range(state.pop('diagnostic_delay_ticks', 0)):
            next(ticks)
        check_finished.append(next(ticks))
        return state

    def save_status(_, state):
        if state.get('status_version') == 3:
            assert state['checked_monotonic'] >= check_finished[-1]
        records.append(state)

    class Socket:
        def __enter__(self): return self
        def __exit__(self, *args): pass
        def bind(self, *args): pass
        def settimeout(self, *args): pass
        def setsockopt(self, *args): pass
        def recvmsg(self, *args): raise socket.timeout

    ticks = itertools.count()
    monkeypatch.setattr(clock_service, 'check', check)
    monkeypatch.setattr(clock_service.socket, 'socket', lambda *args: Socket())
    monkeypatch.setattr(clock_service.time, 'monotonic', lambda: next(ticks))
    monkeypatch.setattr(clock_service, 'atomic_status', save_status)
    monkeypatch.setattr(clock_service.subprocess, 'Popen', start)
    monkeypatch.setattr(clock_service.signal, 'signal', lambda *args: None)
    monkeypatch.setattr(clock_service.PacketHealth, 'snapshot', lambda self, _: (packet_ok, {
        'lidar': {'ready': packet_ok}, 'imu': {'ready': packet_ok}}))
    with pytest.raises(KeyboardInterrupt):
        clock_service.serve('eth0', '192.0.2.1', tmp_path)
    assert records[-1]['reason'] == 'service stopped'
    assert all(p.stopped for p in processes)  # explicit service shutdown cleans up
    return records[:-1], processes


def test_ptp_starts_without_ntp_and_survives_loss_errors_and_recovery(tmp_path, monkeypatch):
    records, processes = run_service(tmp_path, monkeypatch, [
        clock_state(),  # no NTP at startup
        clock_state(True),
        clock_state(),  # selected source or latest response lost while running
        clock_state(error='chronyc timed out', clock_error='chronyc timed out', diagnostic_delay_ticks=10),
        clock_state(tools={'ptp4l': True, 'chronyc': False, 'ethtool': True},
                    error='chronyc missing', clock_error='chronyc missing'),
        clock_state(True),
    ])
    assert len(processes) == 1  # NTP transitions do not restart local PTP
    assert all(r['ptp_running'] and r['motion_gate_enabled'] is False for r in records)
    assert [r['clock_ready'] for r in records] == [False, True, False, False, False, True]
    assert all(r['status_version'] == 3 for r in records)
    assert records[0]['ready'] is False  # diagnostics remain truthful


def test_packet_diagnostic_failure_does_not_stop_ptp(tmp_path, monkeypatch):
    records, processes = run_service(tmp_path, monkeypatch,
                                    [clock_state(True), clock_state()], packet_ok=False)
    assert len(processes) == 1
    assert all(r['ptp_running'] and not r['packet_ready'] and not r['ready'] for r in records)


def test_ptp_requires_local_link_and_recovers_while_ntp_stays_offline(tmp_path, monkeypatch):
    records, processes = run_service(tmp_path, monkeypatch, [
        clock_state(link=False), clock_state(), clock_state(link=False), clock_state(),
    ])
    assert [r['ptp_running'] for r in records] == [False, True, False, True]
    assert len(processes) == 2


def test_ptp_process_failure_restarts_without_waiting_for_ntp(tmp_path, monkeypatch):
    records, processes = run_service(tmp_path, monkeypatch, [
        clock_state(), clock_state(ptp_died=True),
    ])
    assert len(processes) == 2
    assert all(r['ptp_running'] and not r['clock_ready'] for r in records)
