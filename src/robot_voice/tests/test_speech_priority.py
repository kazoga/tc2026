"""Only waypoint numbers yield; order of arrival never changes that rule."""
import threading
import time

import pytest

from robot_voice.announcement_core import Announcement, SpeechQueue
from robot_voice.audio_player import Cancelled, SpeechPlayer


OTHER_SPEECH = {
    'motion': '障害物のため停止します',
    'avoidance': '右へ約50センチ回避します',
    'mode': '手動操作です',
    'waiting': '信号待ちです',
    'arrival': '目的地に到着しました',
    'fault': '位置情報が途絶えました',
    'clock': '時刻同期が未成立です',
    'test': '音声テストです',
}


def announcement(key, text=None, ttl=5.):
    text = text or OTHER_SPEECH[key]
    return Announcement(key, text, time.monotonic()+ttl, (key, text))


def valid(event, now, **kwargs):
    return now <= event.expires


def wait_for(predicate):
    deadline = time.monotonic()+2.
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.005)
    assert predicate()


@pytest.mark.parametrize('key', OTHER_SPEECH)
@pytest.mark.parametrize('waypoint_first', [True, False])
def test_queued_other_speech_wins_in_both_arrival_orders(key, waypoint_first):
    queue = SpeechQueue()
    number, other = announcement('waypoint', '12'), announcement(key)
    for item in ([number, other] if waypoint_first else [other, number]):
        queue.offer(item)
    assert queue.take(time.monotonic(), valid) == other
    assert queue.take(time.monotonic(), valid) == number


def test_non_waypoints_are_fifo_regardless_of_kind_or_expiry():
    queue = SpeechQueue()
    events = [announcement('clock', ttl=10.), announcement('fault', ttl=4.),
              announcement('motion', ttl=3.)]
    for event in events:
        queue.offer(event)
    assert [queue.take(time.monotonic(), valid) for _ in events] == events


def test_replacement_has_the_arrival_order_of_the_new_event():
    queue = SpeechQueue()
    queue.offer(announcement('mode', '手動操作です'))
    other = announcement('clock')
    replacement = announcement('mode', '自律走行です')
    queue.offer(other)
    queue.offer(replacement)
    assert queue.take(time.monotonic(), valid) == other
    assert queue.take(time.monotonic(), valid) == replacement


class HeldBackend:
    """Keep a chosen utterance in synthesis/playback until released or cancelled."""
    error = ''

    def __init__(self, text, stage):
        self.text, self.stage = text, stage
        self.entered = threading.Event()
        self.release = threading.Event()
        self.active_cancel = None
        self.finished = []

    def hold(self, text, stage, cancel):
        if (text, stage) != (self.text, self.stage):
            return
        self.active_cancel = cancel
        self.entered.set()
        deadline = time.monotonic()+3.
        while not self.release.wait(.005):
            if cancel.is_set():
                raise Cancelled()
            if time.monotonic() > deadline:
                raise RuntimeError('test release timed out')
        if cancel.is_set():
            raise Cancelled()

    def synthesize(self, text, cancel):
        self.hold(text, 'synthesis', cancel)
        return text

    def play(self, text, cancel):
        self.hold(text, 'playback', cancel)
        self.finished.append(text)


@pytest.mark.parametrize('key', OTHER_SPEECH)
@pytest.mark.parametrize('stage', ['synthesis', 'playback'])
def test_every_other_kind_interrupts_an_inflight_waypoint(key, stage):
    backend = HeldBackend('12', stage)
    player = SpeechPlayer(backend, valid)
    try:
        player.submit(announcement('waypoint', '12'))
        assert backend.entered.wait(1.)
        player.submit(announcement(key))
        assert backend.active_cancel.is_set()
        wait_for(lambda: backend.finished == [OTHER_SPEECH[key]])
        wait_for(lambda: not player.snapshot()['playing'])
        assert player.snapshot()['queued'] == 0  # no replay of the interrupted number
    finally:
        player.close()


@pytest.mark.parametrize('key', OTHER_SPEECH)
@pytest.mark.parametrize('stage', ['synthesis', 'playback'])
def test_later_waypoint_never_interrupts_other_speech(key, stage):
    backend = HeldBackend(OTHER_SPEECH[key], stage)
    player = SpeechPlayer(backend, valid)
    try:
        player.submit(announcement(key))
        assert backend.entered.wait(1.)
        player.submit(announcement('waypoint', '12'))
        assert not backend.active_cancel.is_set()
        assert backend.finished == []
        backend.release.set()
        wait_for(lambda: backend.finished == [OTHER_SPEECH[key], '12'])
    finally:
        player.close()


def test_non_waypoint_does_not_interrupt_another_kind():
    backend = HeldBackend(OTHER_SPEECH['clock'], 'playback')
    player = SpeechPlayer(backend, valid)
    try:
        player.submit(announcement('clock'))
        assert backend.entered.wait(1.)
        player.submit(announcement('motion'))
        assert not backend.active_cancel.is_set()
        backend.release.set()
        wait_for(lambda: backend.finished == [OTHER_SPEECH['clock'], OTHER_SPEECH['motion']])
    finally:
        player.close()


def test_only_latest_waiting_number_is_spoken_after_other_speech():
    backend = HeldBackend(OTHER_SPEECH['clock'], 'playback')
    player = SpeechPlayer(backend, valid)
    try:
        player.submit(announcement('clock'))
        assert backend.entered.wait(1.)
        player.submit(announcement('waypoint', '12'))
        player.submit(announcement('waypoint', '13'))
        assert not backend.active_cancel.is_set()
        backend.release.set()
        wait_for(lambda: backend.finished == [OTHER_SPEECH['clock'], '13'])
    finally:
        player.close()


def test_expired_other_speech_cannot_interrupt_a_number():
    backend = HeldBackend('12', 'playback')
    player = SpeechPlayer(backend, valid)
    try:
        player.submit(announcement('waypoint', '12'))
        assert backend.entered.wait(1.)
        player.submit(announcement('motion', ttl=-1.))
        assert not backend.active_cancel.is_set()
        backend.release.set()
        wait_for(lambda: backend.finished == ['12'])
    finally:
        player.close()
