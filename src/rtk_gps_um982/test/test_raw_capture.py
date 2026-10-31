import base64
import json
from rtk_gps_um982.raw_capture import RawCapture
from rtk_gps_um982.ntrip_client import CorrectedUM982Client


def test_exact_bytes_and_receive_path(tmp_path):
    recorder = RawCapture(tmp_path)
    raw = b'$GPGSV,1,1,01\xff*00\r\n'
    class Serial:
        def readline(self):
            return raw
    client = CorrectedUM982Client(port='unused', raw_capture=recorder)
    client._ser = Serial()
    assert client._readline() == '$GPGSV,1,1,01*00'
    recorder.close()
    row = json.loads(recorder.path.read_text())
    assert base64.b64decode(row['data_base64']) == raw
    assert row['received_unix_ns'] > 0
    assert row['received_monotonic_ns'] > 0
    assert recorder.status()['dropped_chunks'] == 0


def test_limit_reports_loss(tmp_path):
    recorder = RawCapture(tmp_path, max_bytes=1)
    recorder.record(b'abc\r\n')
    recorder.close()
    assert recorder.error == 'capture size limit reached'
    assert recorder.dropped == 1
    assert recorder.path.stat().st_size == 0
