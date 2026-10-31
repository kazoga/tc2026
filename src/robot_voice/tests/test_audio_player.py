import sys
import threading
import time
import wave
import pytest

from robot_voice.announcement_core import Announcement
from robot_voice.audio_player import Cancelled, OpenJTalkBackend, SpeechPlayer


def wait_for(predicate):
    deadline = time.monotonic()+2.
    while not predicate() and time.monotonic() < deadline:
        time.sleep(.01)
    assert predicate()


class Backend:
    error = ''
    def __init__(self):
        self.started = threading.Event()
        self.finished = []

    def synthesize(self, text, cancel):
        return text

    def play(self, text, cancel):
        if text == '12':
            self.started.set()
            if cancel.wait(2.):
                raise Cancelled()
        if text == 'fail':
            raise RuntimeError('speaker disconnected')
        self.finished.append(text)


def event(key, text):
    return Announcement(key, text, time.monotonic()+5., (key, text))


def test_stop_interrupts_number_and_player_survives_output_failure():
    backend = Backend()
    player = SpeechPlayer(backend, lambda *args, **kwargs: True)
    try:
        player.submit(event('waypoint', '12'))
        assert backend.started.wait(1.)
        player.submit(event('motion', '障害物のため停止します'))
        wait_for(lambda: '障害物のため停止します' in backend.finished)
        assert '12' not in backend.finished
        player.submit(event('test', 'fail'))
        wait_for(lambda: player.snapshot()['error'] == 'speaker disconnected')
        assert player.worker.is_alive()
        player.submit(event('test', '音声テストです'))
        wait_for(lambda: player.snapshot()['last_text'] == '音声テストです')
        assert not player.snapshot()['error']
    finally:
        player.close()
    assert not player.worker.is_alive()


def test_disable_cancels_playing_number():
    backend = Backend()
    enabled = [True]
    player = SpeechPlayer(backend, lambda *args, **kwargs: enabled[0])
    try:
        player.submit(event('waypoint', '12'))
        assert backend.started.wait(1.)
        enabled[0] = False
        player.maintain()
        wait_for(lambda: not player.snapshot()['playing'])
        assert not backend.finished
    finally:
        player.close()


@pytest.mark.parametrize('text', ['走行を再開します', '左へ約1.2メートル回避します', '12'])
def test_real_offline_synthesis_and_null_output(tmp_path, text):
    backend = OpenJTalkBackend(device='null', cache=tmp_path)
    if backend.error:
        pytest.skip('optional Open JTalk runtime is not installed')
    filename = backend.synthesize(text)
    with wave.open(str(filename)) as audio:
        assert .1 < audio.getnframes()/audio.getframerate() < 10.
        assert audio.getsampwidth() == 2
    assert backend.synthesize(text) == filename
    backend.play(filename, threading.Event())  # ALSA null sink, no physical speaker


def test_subprocess_cancel_terminates_synthesis_process(tmp_path):
    backend = OpenJTalkBackend(cache=tmp_path)
    cancel = threading.Event(); cancel.set()
    started = time.monotonic()
    with pytest.raises(Cancelled):
        backend._run([sys.executable, '-c', 'import time; time.sleep(20)'], cancel, 30.)
    assert time.monotonic()-started < 1.
