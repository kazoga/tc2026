"""Offline Japanese synthesis and cancellable playback outside the ROS executor."""
import hashlib
import os
from pathlib import Path
import queue
import shutil
import subprocess
import tempfile
import threading
import time
import wave

from .announcement_core import SpeechQueue
from .prepare_runtime import DEFAULT_RUNTIME


class Cancelled(Exception):
    pass


class OpenJTalkBackend:
    def __init__(self, device='default', runtime=DEFAULT_RUNTIME, cache=None):
        runtime = Path(runtime).expanduser()
        self.executable = shutil.which('open_jtalk') or str(runtime/'usr/bin/open_jtalk')
        roots = [Path('/usr/share'), runtime/'usr/share']
        dictionaries = [p for root in roots for p in
            (root/'open_jtalk/dic', root/'open_jtalk/open_jtalk_dic_utf_8-1.11',
             root/'mecab/dic/open-jtalk/naist-jdic')]
        dictionaries += [root/'var/lib/mecab/dic/open-jtalk/naist-jdic'
                         for root in (Path('/'), runtime)]
        self.dictionary = next((p for p in dictionaries if (p/'sys.dic').is_file()), None)
        self.voice = next((p for root in roots for p in root.glob('hts-voice/**/*.htsvoice')), None)
        self.player = shutil.which('aplay')
        self.device = device
        self.env = dict(os.environ)
        libraries = [str(p) for p in (runtime/'usr/lib').glob('*-linux-gnu')]
        if libraries:
            self.env['LD_LIBRARY_PATH'] = os.pathsep.join(libraries + [self.env.get('LD_LIBRARY_PATH', '')])
        self.cache = Path(cache or Path.home()/'.cache/robot_voice/audio')
        self.cache.mkdir(parents=True, exist_ok=True)
        self.error = ''
        if not Path(self.executable).is_file() or not self.dictionary or not self.voice:
            self.error = '日本語音声データ未導入：prepare_voice_runtime を実行してください'
        elif not self.player:
            self.error = '音声出力 aplay が見つかりません'

    def _run(self, arguments, cancel, timeout, input_text=None):
        with tempfile.TemporaryFile() as log, tempfile.TemporaryFile() as incoming:
            if input_text is not None:
                incoming.write((input_text+'\n').encode('utf-8'))
                incoming.seek(0)
            process = subprocess.Popen(arguments, stdin=incoming if input_text is not None else subprocess.DEVNULL,
                                       stdout=log, stderr=log, env=self.env)
            deadline = time.monotonic() + timeout
            try:
                while process.poll() is None:
                    if cancel.wait(.025):
                        raise Cancelled()
                    if time.monotonic() > deadline:
                        raise RuntimeError('音声処理がタイムアウトしました')
                if process.returncode:
                    log.seek(0)
                    raise RuntimeError(log.read(2048).decode('utf-8', errors='replace').strip())
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=.5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=1.)

    def synthesize(self, text, cancel=None):
        if self.error:
            raise RuntimeError(self.error)
        cancel = cancel or threading.Event()
        fingerprint = f'{self.voice}:{self.voice.stat().st_mtime_ns}:1.1:{text}'
        filename = self.cache/(hashlib.sha256(fingerprint.encode()).hexdigest()+'.wav')
        if not filename.exists():
            descriptor, temporary = tempfile.mkstemp(suffix='.wav', dir=self.cache)
            os.close(descriptor)
            try:
                self._run([self.executable, '-x', str(self.dictionary), '-m', str(self.voice),
                           '-r', '1.1', '-ow', temporary], cancel, 15., text)
                with wave.open(temporary) as audio:
                    if audio.getnframes() == 0:
                        raise RuntimeError('音声合成結果が空です')
                Path(temporary).replace(filename)
            finally:
                Path(temporary).unlink(missing_ok=True)
        return filename

    def play(self, filename, cancel):
        self._run([self.player, '-q', '-D', self.device, str(filename)], cancel, 30.)


class SpeechPlayer:
    def __init__(self, backend, valid):
        self.backend = backend
        self.valid = valid
        self.queue = SpeechQueue()
        self.audit = queue.SimpleQueue()
        self.lock = threading.Condition()
        self.closed = False
        self.current = None
        self.cancel = threading.Event()
        self.last_text = ''
        self.error = backend.error
        self.worker = threading.Thread(target=self._work, name='robot-voice-audio', daemon=True)
        self.worker.start()

    def submit(self, event):
        with self.lock:
            if not self.valid(event, time.monotonic()):
                return
            self.queue.offer(event)
            if self.current and (self.current.is_waypoint and not event.is_waypoint or
                                 event.key == self.current.key and event.guard != self.current.guard):
                self.cancel.set()
            self.lock.notify()

    def maintain(self):
        with self.lock:
            now = time.monotonic()
            self.queue.pending = {key: event for key, event in self.queue.pending.items()
                                  if self.valid(event, now)}
            if self.current and not self.valid(self.current, now, playing=True):
                self.cancel.set()

    def snapshot(self):
        with self.lock:
            return dict(playing=self.current.text if self.current else '', last_text=self.last_text,
                        error=self.error, queued=len(self.queue.pending), backend_ready=not self.backend.error)

    def close(self):
        with self.lock:
            self.closed = True
            self.cancel.set()
            self.queue.pending.clear()
            self.lock.notify()
        self.worker.join(timeout=3.)

    def _work(self):
        while True:
            with self.lock:
                if self.closed:
                    return
                event = self.queue.take(time.monotonic(), self.valid)
                if event is None:
                    self.lock.wait(.2)
                    continue
                self.current = event
                self.cancel = threading.Event()
            phase = 'completed'
            try:
                audio = self.backend.synthesize(event.text, self.cancel)
                if self.cancel.is_set() or not self.valid(event, time.monotonic()):
                    raise Cancelled()
                self.audit.put(dict(event=event.key, text=event.text, phase='started'))
                self.backend.play(audio, self.cancel)
                with self.lock:
                    self.last_text = event.text
                    self.error = ''
            except Cancelled:
                phase = 'cancelled'
            except Exception as exc:
                phase = 'error'
                with self.lock:
                    self.error = str(exc)[:500]
            finally:
                self.audit.put(dict(event=event.key, text=event.text, phase=phase))
                with self.lock:
                    self.current = None
