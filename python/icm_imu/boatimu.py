#   Copyright (C) 2023 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# Ported from pypilot/boatimu.py with the pypilot server/client removed.
#
#   ImuDriver       - RTIMULib2 setup, (re)detection and health checks  (pypilot IMU)
#   BoatOrientation - alignment, heading offset, rates and low-pass      (pypilot BoatIMU.read)

import math
import sys
import time

from . import quaternion, vector


def log(*args):
    print(*args, file=sys.stderr, flush=True)


class ImuDriver:
    # Resetting the ICM-20948 (soft reset + re-setup of its internal compass link) is the
    # most likely way to hang the chip, after which it ignores I2C until power is removed.
    # pypilot resets on the first bad read or compass sample; require a few in a row.
    READ_FAIL_LIMIT = 5        # consecutive IMURead failures before a reset
    COMPASS_RANGE_LIMIT = 3    # consecutive out-of-range compass samples before a reset
    DETECT_INTERVAL = 1        # s between detection attempts
    LOCKUP_AFTER = 10          # s without an answer (after it had worked) = hung chip
    LOCKUP_DETECT_INTERVAL = 30  # s between detection attempts once considered hung

    def __init__(self, rtimu_module, i2c_bus=1, settings_name='RTIMULib'):
        self.RTIMU = rtimu_module
        self.i2c_bus = i2c_bus
        s = rtimu_module.Settings(settings_name)  # writes <settings_name>.ini in cwd
        s.FusionType = 1  # RTQF
        s.I2CBus = i2c_bus
        s.CompassCalValid = False
        s.CompassCalEllipsoidOffset = (0, 0, 0)
        s.CompassCalEllipsoidValid = True

        # ICM-20948: +-2g, +-250 deg/s, 100 Hz (same as pypilot uses for MPU925x)
        # compass noise by rate 10=.043, 20=.033, 40=.024, 80=.017, 100=.015
        rate = 100
        for prefix in ('MPU925x', 'ICM20948'):
            for attr, val in (('AccelFsr', 0), ('GyroFsr', 0),
                              ('GyroAccelSampleRate', rate), ('CompassSampleRate', rate)):
                try:
                    setattr(s, prefix + attr, val)
                except AttributeError:
                    pass

        s.AccelCalValid = True  # updated from calibration later
        s.AccelCalMin = (-1, -1, -1)
        s.AccelCalMax = (1, 1, 1)
        s.GyroBiasValid = False
        s.GyroBias = (0, 0, 0)
        s.KalmanRk, s.KalmanQ = .002, .001
        self.s = s

        self.rtimu = None
        self.name = None
        self.error = 'No IMU'
        self.imu_detect_time = 0
        self.detected_once = False   # the chip has answered at least once
        self.lost_since = None       # monotonic time it stopped answering, after it had worked
        self.locked_up = False
        self.read_failures = 0
        self.compass_out_of_range = 0
        self.reset_reason = None     # why the last reset happened (shown in status)
        self.reset_time = None       # wall clock time of the last reset
        self.resets = 0
        self.compass_calibration_updated = False
        self.lastdata = False
        self.rate = 20
        self.init()

    # --- detection --------------------------------------------------------
    def reset(self, reason):
        """Re-detect and re-initialize the sensor, remembering why."""
        log('resetting IMU:', reason)
        self.reset_reason = reason
        self.reset_time = time.time()
        self.resets += 1
        self.read_failures = 0
        self.compass_out_of_range = 0
        self.imu_detect_time = 0  # try straight away
        self.init()

    def not_responding(self, t0, what):
        """Detection or init failed.  Distinguish 'never found' from 'stopped answering'."""
        self.name = None
        self.s.IMUType = 0
        if not self.detected_once:
            self.error = 'No IMU' if what == 'detect' else 'IMU Failed'
            return
        if self.lost_since is None:
            self.lost_since = t0
            log('ERROR: IMU stopped responding (%s failed), retrying' % what, t0)
        if t0 - self.lost_since >= self.LOCKUP_AFTER:
            if not self.locked_up:
                log('ERROR: IMU has not answered for %ds; it is probably hung and needs '
                    'its power removed' % self.LOCKUP_AFTER)
            self.locked_up = True
            self.error = ('IMU stopped responding on I2C bus %d - fully power-cycle the Pi '
                          '(unplug power) to recover' % self.i2c_bus)
        else:
            self.error = 'IMU not responding, retrying'

    def init(self):
        t0 = time.monotonic()
        self.s.IMUType = 0  # always autodetect
        interval = self.LOCKUP_DETECT_INTERVAL if self.locked_up else self.DETECT_INTERVAL
        if t0 - self.imu_detect_time < interval:  # avoid detecting too often
            return
        self.imu_detect_time = t0

        rtimu = self.RTIMU.RTIMU(self.s)
        if rtimu.IMUName() == 'Null IMU':
            self.not_responding(t0, 'detect')
            return

        log('IMU Name: ' + rtimu.IMUName())
        if not rtimu.IMUInit():
            log('ERROR: IMU Init Failed, no inertial data available', t0)
            self.not_responding(t0, 'init')
            return

        if self.lost_since is not None:
            log('IMU responding again after %.0fs' % (t0 - self.lost_since))
        self.detected_once = True
        self.lost_since = None
        self.locked_up = False
        self.read_failures = 0
        self.compass_out_of_range = 0

        rtimu.setSlerpPower(.01)
        rtimu.setGyroEnable(True)
        rtimu.setAccelEnable(True)
        rtimu.setCompassEnable(True)
        time.sleep(.1)
        self.rtimu = rtimu
        self.name = rtimu.IMUName()

        self.avggyro = [0, 0, 0]
        self.axes_test = [False] * 9
        self.last_axes = False
        self.error = 'IMU not initialized'

    # --- calibration inputs ----------------------------------------------
    def set_gyrobias(self, bias_deg):
        if bias_deg:
            self.s.GyroBias = tuple(map(math.radians, bias_deg))
            self.s.GyroBiasValid = True

    def get_gyrobias(self):
        if not self.s.GyroBiasValid:
            return None
        return list(map(math.degrees, self.s.GyroBias))

    def set_accel_calibration(self, value):
        b, t = value[0][:3], value[0][3]
        self.s.AccelCalValid = True
        self.s.AccelCalMin = b[0] - t, b[1] - t, b[2] - t
        self.s.AccelCalMax = b[0] + t, b[1] + t, b[2] + t

    def set_compass_calibration(self, value):
        self.compass_calibration_updated = True
        self.s.CompassCalEllipsoidValid = True
        self.s.CompassCalEllipsoidOffset = tuple(value[0][:3])
        if self.rtimu:
            self.rtimu.resetFusion()

    # --- reading ----------------------------------------------------------
    def read(self):
        t0 = time.monotonic()
        if not self.s.IMUType:
            self.init()
            return False
        if not self.rtimu.IMURead():
            self.read_failures += 1
            log('failed to read IMU! (%d in a row)' % self.read_failures, t0)
            if self.read_failures >= self.READ_FAIL_LIMIT:
                self.reset('%d reads failed in a row' % self.read_failures)
            return False
        self.read_failures = 0

        data = self.rtimu.getIMUData()
        data['timestamp'] = t0
        if self.compass_calibration_updated:
            data['compass_calibration_updated'] = True
            self.compass_calibration_updated = False
        self.lastdata = list(data['accel']), list(data['gyro']), list(data['compass'])
        return data

    def check_health(self):
        """Sanity checks from pypilot IMU.poll; resets the sensor on persistently bad data."""
        if not self.lastdata:
            return
        accel, gyro, compass = self.lastdata
        self.lastdata = False

        if self.axes_test:  # verify every axis produces changing output
            axes = accel + gyro + compass
            if self.last_axes:
                self.axes_test = list(map(lambda a, b, p: p or (a != b), axes, self.last_axes, self.axes_test))
            self.last_axes = axes
            if not all(self.axes_test):
                self.error = 'IMU waiting on axes'
            else:
                log('IMU all sensor axes verified')
                self.error = ''
                self.axes_test = False

        # sometimes the sensors read very high gyro values and need a software reset
        d = .05 / self.rate
        for i in range(3):
            self.avggyro[i] = (1 - d) * self.avggyro[i] + d * gyro[i]
        # (the averaged gyro already filters out single bad samples)
        if vector.norm(self.avggyro) > .8:  # 55 degrees/s
            log('too high standing gyro bias', gyro, self.avggyro)
            self.reset('gyro bias too high (%.0f deg/s)' % math.degrees(vector.norm(self.avggyro)))
        elif any(abs(x) > 1000 for x in compass):
            self.compass_out_of_range += 1
            log('compass out of range (%d in a row)' % self.compass_out_of_range, compass)
            if self.compass_out_of_range >= self.COMPASS_RANGE_LIMIT:
                self.reset('compass out of range %d samples in a row' % self.compass_out_of_range)
        else:
            self.compass_out_of_range = 0


def heading_filter(lp, a, b):
    if a is False:
        return b
    if b is False:
        return a
    if a - b > 180:
        a -= 360
    elif b - a > 180:
        b -= 360
    result = lp * a + (1 - lp) * b
    if result < 0:
        result += 360
    return result


class BoatOrientation:
    """Turns raw RTIMU fusion output into boat heading/attitude/rates."""

    def __init__(self, alignmentQ=None, heading_offset=0,
                 heading_lowpass=.2, headingrate_lowpass=.2, headingraterate_lowpass=.1):
        self.alignmentQ = quaternion.normalize(alignmentQ or [1, 0, 0, 0])
        self.heading_offset = heading_offset
        self.applied = (None, None)
        self.heading_lowpass_constant = heading_lowpass
        self.headingrate_lowpass_constant = headingrate_lowpass
        self.headingraterate_lowpass_constant = headingraterate_lowpass

        self.alignment_counter = 0
        self.alignment_pose = [0, 0, 0, 0]
        self.alignment_changed = False  # set when alignmentQ changes (to persist it)
        self.reset_alignment = False
        self.lasttimestamp = 0
        self.headingrate = 0
        self.heel = 0
        self.last = {'heading_lowpass': False, 'headingrate_lowpass': 0, 'headingraterate_lowpass': 0}

    def level(self, samples=100):
        """Average the next N samples and treat that pose as level (pypilot alignmentCounter)."""
        self.alignment_counter = samples
        self.alignment_pose = [0, 0, 0, 0]

    def reset_level(self):
        self.alignmentQ = [1, 0, 0, 0]
        self.applied = (None, None)

    def update_alignment(self, q):
        a2 = 2 * math.atan2(q[3], q[0])
        off = self.heading_offset - math.degrees(a2)
        o = quaternion.angvec2quat(math.radians(off), [0, 0, 1])
        self.alignmentQ = quaternion.normalize(quaternion.multiply(q, o))
        self.alignment_changed = True
        self.reset_alignment = True

    def process(self, data):
        if vector.norm(data['accel']) == 0:
            return False

        if self.applied != (self.heading_offset, tuple(self.alignmentQ)):
            self.update_alignment(self.alignmentQ)
            self.applied = (self.heading_offset, tuple(self.alignmentQ))

        aligned = quaternion.normalize(quaternion.multiply(data['fusionQPose'], self.alignmentQ))

        if self.alignment_counter > 0:
            self.alignment_pose = list(map(lambda x, y: x + y, self.alignment_pose, aligned))
            self.alignment_counter -= 1
            if self.alignment_counter == 0:
                pose = quaternion.normalize(self.alignment_pose)
                adown = quaternion.rotvecquat([0, 0, 1], quaternion.conjugate(pose))
                alignment = quaternion.multiply(self.alignmentQ, quaternion.vec2vec2quat([0, 0, 1], adown))
                self.update_alignment(alignment)
                self.applied = (self.heading_offset, tuple(self.alignmentQ))

        out = {}
        out['roll'], out['pitch'], out['heading'] = map(math.degrees, quaternion.toeuler(aligned))
        if out['heading'] < 0:
            out['heading'] += 360

        gyro_q = quaternion.rotvecquat(data['gyro'], data['fusionQPose'])
        ur, vr, out['headingrate'] = map(math.degrees, gyro_q)
        rh = math.radians(out['heading'])
        srh, crh = math.sin(rh), math.cos(rh)
        out['rollrate'] = ur * crh + vr * srh
        out['pitchrate'] = vr * crh - ur * srh

        dt = data['timestamp'] - self.lasttimestamp
        self.lasttimestamp = data['timestamp']
        if .01 < dt < .2:
            out['headingraterate'] = (out['headingrate'] - self.headingrate) / dt
        else:
            out['headingraterate'] = 0
        self.headingrate = out['headingrate']

        out['heel'] = self.heel = out['roll'] * .03 + self.heel * .97

        llp = self.heading_lowpass_constant
        if self.reset_alignment or data.get('compass_calibration_updated'):
            llp = 1
            self.reset_alignment = False
        out['heading_lowpass'] = heading_filter(llp, out['heading'], self.last['heading_lowpass'])

        llp = self.headingrate_lowpass_constant
        out['headingrate_lowpass'] = llp * out['headingrate'] + (1 - llp) * self.last['headingrate_lowpass']
        llp = self.headingraterate_lowpass_constant
        out['headingraterate_lowpass'] = llp * out['headingraterate'] + (1 - llp) * self.last['headingraterate_lowpass']

        for k in self.last:
            self.last[k] = out[k]
        return out
