import math
import os
import queue
import random
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from icm_imu import quaternion, sim_rtimu  # noqa: E402
from icm_imu.boatimu import BoatOrientation, heading_filter  # noqa: E402
from icm_imu.calibration import run_worker  # noqa: E402


def sample(roll, pitch, yaw, t, gyro=(0, 0, 0), bias=(0, 0, 0)):
    q = sim_rtimu.euler2quat(math.radians(roll), math.radians(pitch), math.radians(yaw))
    conj = quaternion.conjugate(q)
    field = [sim_rtimu.FIELD * math.cos(sim_rtimu.INCLINATION), 0,
             sim_rtimu.FIELD * math.sin(sim_rtimu.INCLINATION)]
    compass = [m + b for m, b in zip(quaternion.rotvecquat(field, conj), bias)]
    return {'timestamp': t, 'fusionQPose': q, 'gyro': list(gyro),
            'accel': quaternion.rotvecquat([0, 0, 1], conj), 'compass': compass}


@pytest.mark.parametrize('yaw', [0, 45, 135, 270, 359])
def test_heading_pitch_roll(yaw):
    o = BoatOrientation()
    out = o.process(sample(5, -3, yaw, 0))
    assert out['heading'] == pytest.approx(yaw % 360, abs=1e-6)
    assert out['roll'] == pytest.approx(5, abs=1e-6)
    assert out['pitch'] == pytest.approx(-3, abs=1e-6)


def test_heading_offset_rotates_heading():
    o = BoatOrientation(heading_offset=90)
    out = o.process(sample(0, 0, 10, 0))
    assert out['heading'] == pytest.approx(100, abs=1e-6)


def test_rate_of_turn_from_gyro():
    o = BoatOrientation()
    out = o.process(sample(0, 0, 0, 0, gyro=(0, 0, math.radians(4))))
    assert out['headingrate'] == pytest.approx(4)


def test_level_removes_mounting_tilt():
    o = BoatOrientation()
    o.level(samples=10)
    for i in range(10):
        o.process(sample(7, 4, 30, i * .05))
    assert o.alignment_changed
    out = o.process(sample(7, 4, 30, .6))
    assert out['roll'] == pytest.approx(0, abs=.01)
    assert out['pitch'] == pytest.approx(0, abs=.01)


def test_heading_filter_wraps():
    assert heading_filter(.5, 350, 10) == pytest.approx(0) or heading_filter(.5, 350, 10) == pytest.approx(360)
    assert heading_filter(.5, 10, 350) == pytest.approx(0) or heading_filter(.5, 10, 350) == pytest.approx(360)


def test_simulated_rtimu_runs():
    s = sim_rtimu.Settings('x')
    r = sim_rtimu.RTIMU(s)
    assert r.IMUInit() and r.IMURead()
    data = r.getIMUData()
    assert len(data['fusionQPose']) == 4 and len(data['compass']) == 3


def test_compass_auto_calibration_finds_hard_iron_bias():
    pytest.importorskip('numpy')
    bias = (12.0, -7.0, 4.0)
    rng = random.Random(1)
    in_q, out_q = queue.Queue(), queue.Queue()
    # a slow 720 degree turn while rolling, so sigma points accumulate.
    # Sensor noise matters: the ODR fit backends fail on perfectly clean data.
    for i in range(1440):
        yaw = i * .5
        roll = 15 * math.sin(i / 40)
        s = sample(roll, 0, yaw, i * .05, bias=bias)
        s['compass'] = [c + rng.gauss(0, .2) for c in s['compass']]
        s['fusionQPose'] = quaternion.normalize([c + rng.gauss(0, .001) for c in s['fusionQPose']])
        in_q.put(('sample', {k: s[k] for k in ('accel', 'compass', 'fusionQPose')}))
    threading.Thread(target=run_worker, args=(in_q, out_q, 1, False), daemon=True).start()

    while True:
        msg = out_q.get(timeout=120)
        if msg[0] == 'calibration' and msg[1] == 'compass':
            fit = msg[2]
            break
    assert fit[0][:3] == pytest.approx(bias, abs=1.5)
    assert fit[0][3] == pytest.approx(sim_rtimu.FIELD, abs=2)


# roll/pitch that put each face of the IMU down (accel reads +1 g on that axis)
SIX_FACES = [(0, 0), (180, 0), (90, 0), (-90, 0), (0, 89), (0, -89)]


def accel_worker_messages(poses, bias, samples_per_pose=40):
    rng = random.Random(2)
    in_q, out_q = queue.Queue(), queue.Queue()
    for n, (roll, pitch) in enumerate(poses):
        for i in range(samples_per_pose):
            s = sample(roll, pitch, 30, (n * samples_per_pose + i) * .05)
            s['accel'] = [a + b + rng.gauss(0, .002) for a, b in zip(s['accel'], bias)]
            s['compass'] = [c + rng.gauss(0, .2) for c in s['compass']]
            in_q.put(('sample', {k: s[k] for k in ('accel', 'compass', 'fusionQPose')}))
    threading.Thread(target=run_worker, args=(in_q, out_q, 1, False), daemon=True).start()
    return out_q


def test_guided_six_sides_accel_calibration():
    pytest.importorskip('numpy')
    bias = (.03, -.02, .05)
    out_q = accel_worker_messages(SIX_FACES, bias)
    fit = progress = None
    while fit is None or progress is None or progress['result'] is None:
        msg = out_q.get(timeout=60)
        if msg[0] == 'calibration' and msg[1] == 'accel':
            fit = msg[2]
        elif msg[0] == 'accel_progress':
            progress = msg[1]
    assert all(progress['faces'].values()), progress['faces']
    assert progress['ready']
    assert progress['result']['status'] == 'fitted'
    assert fit[0][:3] == pytest.approx(bias, abs=.01)
    assert fit[0][3] == pytest.approx(1, abs=.02)


def test_boat_motion_does_not_calibrate_accel():
    pytest.importorskip('numpy')
    heel = [(r, p) for r in (-20, -10, 0, 10, 20) for p in (-5, 0, 5)]
    out_q = accel_worker_messages(heel, (0, 0, 0))
    progress = None
    deadline = 5  # several 1 s fit periods
    import time
    end = time.monotonic() + deadline
    while time.monotonic() < end:
        try:
            msg = out_q.get(timeout=.5)
        except queue.Empty:
            continue
        assert not (msg[0] == 'calibration' and msg[1] == 'accel')
        if msg[0] == 'accel_progress':
            progress = msg[1]
    assert progress is not None
    assert progress['faces'] == {'+x': False, '-x': False, '+y': False, '-y': False, '+z': True, '-z': False}
    assert not progress['ready']
