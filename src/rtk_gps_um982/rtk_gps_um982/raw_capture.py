"""Bounded asynchronous capture of exact serial receive chunks, before decoding."""
import base64
import json
from pathlib import Path
import queue
import threading
import time
import uuid


class RawCapture:
    def __init__(self, directory, max_bytes=256*1024*1024):
        self.path = Path(directory).expanduser() / (time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]+'.jsonl')
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.file = self.path.open('x', encoding='utf-8')
        self.max_bytes = max_bytes
        self.written = 0
        self.dropped = 0
        self.error = ''
        self.queue = queue.Queue(maxsize=4096)
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def record(self, data):
        if self.error or self.done.is_set():
            self.dropped += 1
            return
        item = (time.time_ns(), time.monotonic_ns(), bytes(data))
        try:
            self.queue.put_nowait(item)
        except queue.Full:
            self.dropped += 1

    def _run(self):
        try:
            while not self.done.is_set() or not self.queue.empty():
                try:
                    wall, mono, data = self.queue.get(timeout=.2)
                except queue.Empty:
                    self.file.flush()
                    continue
                line = json.dumps(dict(received_unix_ns=wall, received_monotonic_ns=mono,
                                       data_base64=base64.b64encode(data).decode(),
                                       text=data.decode('ascii', errors='replace')), ensure_ascii=True)+'\n'
                if self.written + len(line) > self.max_bytes:
                    self.error = 'capture size limit reached'
                    self.dropped += 1
                    break
                self.file.write(line)
                self.written += len(line)
        except OSError as exc:
            self.error = type(exc).__name__
        finally:
            self.dropped += self.queue.qsize()
            self.file.close()

    def status(self):
        return dict(path=str(self.path), written_bytes=self.written,
                    dropped_chunks=self.dropped, error=self.error)

    def close(self):
        self.done.set()
        self.thread.join(timeout=5)
        self.path.with_suffix('.status.json').write_text(json.dumps(self.status(), indent=2))
