"""Drive the service over its stdin/stdout protocol, as index.js does."""
import json
import os
import subprocess
import sys
import time

PY_DIR = os.path.join(os.path.dirname(__file__), '..')


def test_protocol_round_trip(tmp_path):
    env = dict(os.environ, PYTHONPATH=PY_DIR)
    proc = subprocess.Popen([sys.executable, '-u', '-m', 'icm_imu'], cwd=tmp_path, env=env,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        # config and a command in a single write: the command must not be lost
        proc.stdin.write(json.dumps({'cmd': 'config', 'simulate': True, 'outputRate': 10,
                                     'autoCalibrate': False}) + '\n'
                         + json.dumps({'cmd': 'lock_calibration', 'sensor': 'compass', 'locked': True}) + '\n')
        proc.stdin.flush()

        data, status = [], None
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and (len(data) < 5 or status is None):
            msg = json.loads(proc.stdout.readline())  # every stdout line must be valid JSON
            if msg['type'] == 'data':
                data.append(msg)
            elif msg['type'] == 'status':
                status = msg
        assert len(data) >= 5
        assert set(data[-1]) == {'type', 'heading', 'pitch', 'roll', 'rateOfTurn', 'accel'}
        assert 0 <= data[-1]['heading'] < 360
        assert status['imu'] == 'Simulated ICM20948'
        assert status['calibration']['compass']['locked'] is True

        state = json.loads((tmp_path / 'icm20948-state.json').read_text())
        assert state['locked']['compass'] is True

        proc.stdin.close()  # plugin.stop(): service exits when stdin closes
        assert proc.wait(timeout=5) == 0
    finally:
        if proc.poll() is None:
            proc.kill()
