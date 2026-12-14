# Simulated stand-in for the RTIMU module (RTIMULib2 Python binding).
#
# Produces a boat that rolls, pitches and slowly turns, with a hard-iron compass
# bias, so the whole pipeline (fusion output -> orientation -> calibration ->
# SignalK) can be exercised without the MacArthur HAT.  Enable with the plugin's
# "simulate" option or `--simulate` on the command line.
#
# With ICM_IMU_SIM_SIX_SIDES=1 it instead rests on each of its six sides in turn
# (8 s each) with an accelerometer bias, to try the guided six-sides calibration.
#
# Fault injection (to exercise the hung-chip handling):
#   ICM_IMU_SIM_HANG_AFTER=<s>   the chip stops answering <s> seconds after start,
#                                like the real ICM-20948 lock-up (only a power cycle helps)
#   faults['hung'] = True        same, from tests
#   faults['compass_spikes'] = n the next n samples have an out-of-range compass value

import math
import os
import random
import time

from . import quaternion

COMPASS_BIAS = (12.0, -7.0, 4.0)      # hard-iron offset (uT)
FIELD = 48.0                          # earth field strength (uT)
INCLINATION = math.radians(60)        # dip
ACCEL_BIAS = (.03, -.02, .04)         # g, six-sides mode only
SIX_SIDES = [(0, 0), (180, 0), (90, 0), (-90, 0), (0, 89), (0, -89)]  # roll, pitch (deg)

_start = time.monotonic()
_hang_after = os.environ.get('ICM_IMU_SIM_HANG_AFTER')
faults = {'hung': False, 'compass_spikes': 0}


def hung():
    if _hang_after and time.monotonic() - _start >= float(_hang_after):
        faults['hung'] = True
    return faults['hung']


def euler2quat(roll, pitch, yaw):
    qx = quaternion.angvec2quat(roll, [1, 0, 0])
    qy = quaternion.angvec2quat(pitch, [0, 1, 0])
    qz = quaternion.angvec2quat(yaw, [0, 0, 1])
    return quaternion.multiply(quaternion.multiply(qz, qy), qx)


class Settings:
    def __init__(self, name):
        self.name = name
        self.IMUType = 0


class RTIMU:
    def __init__(self, settings):
        self.s = settings
        self.t0 = time.monotonic()
        self.lastq = None
        self.last_t = None
        self.six_sides = os.environ.get('ICM_IMU_SIM_SIX_SIDES') == '1'

    def IMUName(self):
        return 'Null IMU' if hung() else 'Simulated ICM20948'

    def IMUInit(self):
        self.s.IMUType = 99
        return True

    def setSlerpPower(self, p): pass
    def setGyroEnable(self, e): pass
    def setAccelEnable(self, e): pass
    def setCompassEnable(self, e): pass
    def resetFusion(self): pass

    def IMURead(self):
        return not hung()

    def pose(self, t):
        if self.six_sides:
            roll, pitch = SIX_SIDES[int(t // 8) % 6]
            return math.radians(roll), math.radians(pitch), 0
        roll = math.radians(8 * math.sin(2 * math.pi * t / 6) + 5)
        pitch = math.radians(3 * math.sin(2 * math.pi * t / 4))
        yaw = math.radians((t * 6) % 360)  # full circle every minute
        return roll, pitch, yaw

    def getIMUData(self):
        t = time.monotonic() - self.t0
        roll, pitch, yaw = self.pose(t)
        q = euler2quat(roll, pitch, yaw)
        # real fusion output is never exact; the ODR calibration fits fail on noise-free input
        q = quaternion.normalize([c + random.gauss(0, .001) for c in q])
        conj = quaternion.conjugate(q)
        down = quaternion.rotvecquat([0, 0, 1], conj)
        bias = ACCEL_BIAS if self.six_sides else (0, 0, 0)
        accel = [d + b + random.gauss(0, .002) for d, b in zip(down, bias)]
        field = [FIELD * math.cos(INCLINATION), 0, FIELD * math.sin(INCLINATION)]
        mag = quaternion.rotvecquat(field, conj)
        compass = [m + b + random.gauss(0, .2) for m, b in zip(mag, COMPASS_BIAS)]
        if faults['compass_spikes'] > 0:
            faults['compass_spikes'] -= 1
            compass[0] = 5000.0
        if self.lastq is not None:
            dt = t - self.last_t
            dq = quaternion.multiply(quaternion.conjugate(self.lastq), q)
            ang = 2 * math.atan2(math.sqrt(dq[1]**2 + dq[2]**2 + dq[3]**2), dq[0])
            n = math.sqrt(dq[1]**2 + dq[2]**2 + dq[3]**2) or 1
            gyro = [dq[i + 1] / n * ang / dt for i in range(3)] if dt > 0 else [0, 0, 0]
        else:
            gyro = [0, 0, 0]
        self.lastq, self.last_t = q, t
        return {'timestamp': t, 'fusionQPoseValid': True, 'fusionQPose': tuple(q),
                'gyro': tuple(gyro), 'accel': tuple(accel), 'compass': tuple(compass)}
