"""ImuDriver reset / hung-chip handling, using the simulated RTIMU."""
import json
import os
import subprocess
import sys
import time

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from icm_imu import service as service_mod  # noqa: E402
from icm_imu import sim_rtimu  # noqa: E402
from icm_imu.boatimu import ImuDriver  # noqa: E402


@pytest.fixture(autouse=True)
def clean_faults():
    sim_rtimu.faults.update(hung=False, compass_spikes=0)
    yield
    sim_rtimu.faults.update(hung=False, compass_spikes=0)


@pytest.fixture
def driver(monkeypatch):
    monkeypatch.setattr(ImuDriver, 'DETECT_INTERVAL', 0)
    monkeypatch.setattr(ImuDriver, 'LOCKUP_AFTER', 0.2)
    d = ImuDriver(sim_rtimu)
    assert d.name == 'Simulated ICM20948' and d.detected_once
    return d


def read_and_check(d):
    data = d.read()
    d.check_health()
    return data


def test_single_failed_read_does_not_reset(driver):
    real = driver.rtimu.IMURead
    driver.rtimu.IMURead = lambda: False
    for _ in range(ImuDriver.READ_FAIL_LIMIT - 1):
        assert driver.read() is False
    driver.rtimu.IMURead = real
    assert driver.read()
    assert driver.resets == 0 and driver.read_failures == 0


def test_repeated_failed_reads_reset_and_record_reason(driver):
    driver.rtimu.IMURead = lambda: False
    for _ in range(ImuDriver.READ_FAIL_LIMIT):
        driver.read()
    assert driver.resets == 1
    assert 'reads failed' in driver.reset_reason
    assert driver.reset_time and abs(driver.reset_time - time.time()) < 5
    assert driver.name == 'Simulated ICM20948'  # chip still answers, so the reset recovered it
    assert driver.read()


def test_compass_spikes_need_consecutive_samples(driver):
    sim_rtimu.faults['compass_spikes'] = ImuDriver.COMPASS_RANGE_LIMIT - 1
    for _ in range(5):
        read_and_check(driver)
    assert driver.resets == 0

    sim_rtimu.faults['compass_spikes'] = ImuDriver.COMPASS_RANGE_LIMIT
    for _ in range(ImuDriver.COMPASS_RANGE_LIMIT):
        read_and_check(driver)
    assert driver.resets == 1 and 'compass out of range' in driver.reset_reason


def test_hung_chip_reports_power_cycle_and_backs_off(driver, monkeypatch):
    sim_rtimu.faults['hung'] = True
    for _ in range(ImuDriver.READ_FAIL_LIMIT):
        driver.read()
    assert driver.resets == 1
    assert driver.error == 'IMU not responding, retrying' and not driver.locked_up

    time.sleep(0.25)  # > LOCKUP_AFTER
    driver.read()
    assert driver.locked_up
    assert 'power-cycle' in driver.error and 'bus 1' in driver.error

    # once hung, detection is only retried every LOCKUP_DETECT_INTERVAL
    attempts = []
    real_rtimu = sim_rtimu.RTIMU
    monkeypatch.setattr(sim_rtimu, 'RTIMU', lambda s: attempts.append(1) or real_rtimu(s))
    for _ in range(20):
        driver.read()
    assert attempts == []

    # power restored: next (slow) retry finds it again
    sim_rtimu.faults['hung'] = False
    driver.imu_detect_time = 0
    assert driver.read() is False  # this call re-detects
    assert attempts == [1]
    assert not driver.locked_up and driver.lost_since is None
    assert 'power-cycle' not in driver.error
    assert driver.read()


def test_never_detected_is_not_called_a_lockup(monkeypatch):
    monkeypatch.setattr(ImuDriver, 'LOCKUP_AFTER', 0)
    sim_rtimu.faults['hung'] = True
    d = ImuDriver(sim_rtimu)
    d.imu_detect_time = 0
    d.read()
    assert d.error == 'No IMU' and not d.locked_up and d.resets == 0


def test_calibration_worker_forks_before_imu_opens(monkeypatch, tmp_path):
    order = []

    class FakeCal:
        ready = False

        def __init__(self):
            order.append('calibration')

        def send(self, *msg):
            pass

    real_driver = service_mod.ImuDriver
    monkeypatch.setattr(service_mod, 'Calibration', FakeCal)
    monkeypatch.setattr(service_mod, 'ImuDriver', lambda *a, **k: order.append('imu') or real_driver(*a, **k))
    service_mod.Service({'simulate': True, 'stateFile': str(tmp_path / 's.json')}, sys.stdout)
    assert order == ['calibration', 'imu']


def test_status_reports_hung_chip_over_protocol(tmp_path):
    """End to end: the error index.js turns into the SignalK plugin error."""
    env = dict(os.environ, PYTHONPATH=os.path.join(os.path.dirname(__file__), '..'),
               ICM_IMU_SIM_HANG_AFTER='1')
    proc = subprocess.Popen([sys.executable, '-u', '-m', 'icm_imu'], cwd=tmp_path, env=env,
                            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    try:
        proc.stdin.write(json.dumps({'cmd': 'config', 'simulate': True, 'autoCalibrate': False}) + '\n')
        proc.stdin.flush()
        deadline = time.monotonic() + ImuDriver.LOCKUP_AFTER + 10
        status = None
        while time.monotonic() < deadline:
            msg = json.loads(proc.stdout.readline())
            if msg['type'] == 'status' and msg.get('lockedUp'):
                status = msg
                break
        assert status, 'never reported the hung chip'
        assert 'power-cycle' in status['error']
        assert status['resets'] == 1 and 'reads failed' in status['lastReset']['reason']
    finally:
        proc.kill()
        proc.wait()
