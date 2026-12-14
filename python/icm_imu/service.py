"""IMU service: reads the ICM-20948 through RTIMULib2 and streams boat
orientation as newline-delimited JSON on stdout for the SignalK plugin.

Protocol (one JSON object per line)

  stdin  <- {"cmd": "config", ...options}            first line, may be repeated
            {"cmd": "level"}                          treat current pose as level
            {"cmd": "reset_level"}
            {"cmd": "reset_calibration", "sensor": "accel"|"compass"|"all"}
            {"cmd": "lock_calibration", "sensor": ..., "locked": bool}
  stdout -> {"type": "data", "heading": deg, "pitch": deg, "roll": deg, "rateOfTurn": deg/s}
            {"type": "status", ...}

Anything written to fd 1 by C code (RTIMULib prints) is redirected to stderr so
it can never corrupt the protocol stream.
"""

import argparse
import json
import os
import select
import sys
import time

from .boatimu import BoatOrientation, ImuDriver, log
from .calibration import DEFAULT_ACCEL_CAL, DEFAULT_COMPASS_CAL, Calibration

DEFAULTS = {
    'i2cBus': 1,
    'imuRate': 20,            # Hz, IMU read / fusion loop (pypilot: 10 or 20)
    'outputRate': 5,          # Hz, messages sent to SignalK
    'headingOffset': 0,       # degrees, rotation of the sensor about vertical
    'autoCalibrate': True,
    'simulate': False,
    'stateFile': 'icm20948-state.json',
    'headingLowpass': .2,
    'headingRateLowpass': .2,
}


class State:
    """Persistent calibration/alignment, replaces pypilot.conf values."""

    def __init__(self, path):
        self.path = path
        self.data = {
            'gyrobias': None,
            'alignmentQ': [1, 0, 0, 0],
            'calibration': {'accel': DEFAULT_ACCEL_CAL, 'compass': DEFAULT_COMPASS_CAL},
            'calibration_time': {'accel': None, 'compass': None},
            'locked': {'accel': False, 'compass': False},
        }
        try:
            with open(path) as f:
                saved = json.load(f)
            for k, v in saved.items():
                if isinstance(v, dict) and isinstance(self.data.get(k), dict):
                    self.data[k].update(v)
                else:
                    self.data[k] = v
            log('loaded state', path)
        except FileNotFoundError:
            pass
        except Exception as e:
            log('failed to load state', path, e)

    def save(self):
        tmp = self.path + '.tmp'
        try:
            with open(tmp, 'w') as f:
                json.dump(self.data, f, indent=1)
            os.replace(tmp, self.path)
        except Exception as e:
            log('failed to save state', self.path, e)


class Service:
    def __init__(self, config, out):
        self.cfg = dict(DEFAULTS)
        self.cfg.update(config)
        self.out = out
        self.state = State(self.cfg['stateFile'])

        if self.cfg['simulate']:
            from . import sim_rtimu as rtimu_module
        else:
            try:
                import RTIMU as rtimu_module
            except ImportError:
                self.send({'type': 'status', 'error': 'RTIMU (RTIMULib2) python module not installed'})
                raise

        # Fork the calibration worker before RTIMULib opens /dev/i2c-N, so the
        # worker doesn't inherit (and hold) the I2C file descriptor.
        self.cal = None
        if self.cfg['autoCalibrate']:
            self.cal = Calibration()
            self.cal.send('current', dict(self.state.data['calibration']))
            self.cal.send('alignment', self.state.data['alignmentQ'])

        self.driver = ImuDriver(rtimu_module, i2c_bus=int(self.cfg['i2cBus']))
        self.driver.rate = self.cfg['imuRate']
        self.driver.set_gyrobias(self.state.data['gyrobias'])
        self.driver.set_accel_calibration(self.state.data['calibration']['accel'])
        self.driver.set_compass_calibration(self.state.data['calibration']['compass'])

        self.orientation = BoatOrientation(self.state.data['alignmentQ'], self.cfg['headingOffset'],
                                           self.cfg['headingLowpass'], self.cfg['headingRateLowpass'])

        self.cal_warnings = ''
        self.cal_log = {'accel': '', 'compass': ''}
        self.field = {}
        self.last_out = None
        self.reads = 0
        self.frequency = 0
        self.stdin_buf = b''
        self.accel_progress = None  # from the calibration worker, for the guided six-sides calibration
        self.last_accel = None
        self.status_due = False  # send status at once after a command or level change

    def send(self, msg):
        self.out.write(json.dumps(msg, separators=(',', ':')) + '\n')
        self.out.flush()

    # --- configuration / commands --------------------------------------
    def apply_config(self, cfg):
        self.cfg.update(cfg)
        self.driver.rate = self.cfg['imuRate']
        self.orientation.heading_offset = self.cfg['headingOffset']
        self.orientation.heading_lowpass_constant = self.cfg['headingLowpass']
        self.orientation.headingrate_lowpass_constant = self.cfg['headingRateLowpass']

    def command(self, msg):
        cmd = msg.get('cmd')
        sensors = ['accel', 'compass'] if msg.get('sensor', 'all') == 'all' else [msg.get('sensor')]
        if cmd == 'config':
            self.apply_config({k: v for k, v in msg.items() if k != 'cmd'})
        elif cmd == 'level':
            self.orientation.level()
        elif cmd == 'reset_level':
            self.orientation.reset_level()
        elif cmd == 'reset_calibration':
            for s in sensors:
                if s not in ('accel', 'compass'):
                    continue
                default = DEFAULT_ACCEL_CAL if s == 'accel' else DEFAULT_COMPASS_CAL
                self.state.data['calibration'][s] = default
                self.state.data['calibration_time'][s] = None
                (self.driver.set_accel_calibration if s == 'accel' else self.driver.set_compass_calibration)(default)
                if self.cal:
                    self.cal.send('current', {s: default})
                    self.cal.send('reset', s)
            self.state.save()
        elif cmd == 'accel_guide_start':
            # forget the stored accel points (not the calibration itself) so the guide starts clean
            self.accel_progress = None
            if self.cal:
                self.cal.send('reset', 'accel')
        elif cmd == 'lock_calibration':
            for s in sensors:
                if s in ('accel', 'compass'):
                    self.state.data['locked'][s] = bool(msg.get('locked', True))
            self.state.save()
        else:
            log('unknown command', msg)

    def poll_stdin(self):
        """Non-blocking read of command lines.  Returns False on EOF (parent gone)."""
        fd = sys.stdin.fileno()
        while select.select([fd], [], [], 0)[0]:
            chunk = os.read(fd, 4096)
            if not chunk:
                return False
            self.stdin_buf += chunk
        while b'\n' in self.stdin_buf:
            line, self.stdin_buf = self.stdin_buf.split(b'\n', 1)
            if line.strip():
                try:
                    msg = json.loads(line)
                    self.command(msg)
                    if msg.get('cmd') != 'config':
                        self.status_due = True
                except Exception as e:
                    log('bad command', line, e)
        return True

    # --- calibration ----------------------------------------------------
    def poll_calibration(self):
        if not self.cal:
            return
        for msg in self.cal.messages():
            kind = msg[0]
            if kind == 'calibration':
                sensor, value = msg[1], msg[2]
                if self.state.data['locked'][sensor]:
                    continue
                log('new', sensor, 'calibration', value)
                self.state.data['calibration'][sensor] = value
                self.state.data['calibration_time'][sensor] = time.time()
                if sensor == 'accel':
                    self.driver.set_accel_calibration(value)
                else:
                    self.driver.set_compass_calibration(value)
                self.state.save()
            elif kind == 'accel_progress':
                self.accel_progress = msg[1]
                self.status_due = True
            elif kind == 'warnings':
                self.cal_warnings = msg[1]
            elif kind == 'log':
                self.cal_log[msg[1]] = msg[2]
            elif kind == 'field':
                self.field = msg[1]

    def status(self):
        cal = self.state.data['calibration']
        o = self.last_out or {}
        warning = self.cal_warnings
        if abs(o.get('pitch', 0)) > 35 or abs(o.get('roll', 0)) > 35:
            warning = (warning + ' alignment warning').strip()
        return {
            'type': 'status',
            'imu': self.driver.name,
            'error': self.driver.error,
            'lockedUp': self.driver.locked_up,
            'resets': self.driver.resets,
            'lastReset': ({'reason': self.driver.reset_reason, 'time': self.driver.reset_time}
                          if self.driver.resets else None),
            'warning': warning,
            'frequency': round(self.frequency, 1),
            'calibrationReady': bool(self.cal and self.cal.ready),
            'calibration': {
                'accel': {'value': cal['accel'], 'time': self.state.data['calibration_time']['accel'],
                          'locked': self.state.data['locked']['accel'], 'log': self.cal_log['accel']},
                'compass': {'value': cal['compass'], 'time': self.state.data['calibration_time']['compass'],
                            'locked': self.state.data['locked']['compass'], 'log': self.cal_log['compass'],
                            'fieldStrength': self.field.get('field_strength'),
                            'inclination': self.field.get('inclination')},
            },
            'aligning': self.orientation.alignment_counter > 0,
            'alignmentQ': [float(v) for v in self.orientation.alignmentQ],
            'accelProgress': self.accel_progress,
            'headingOffset': self.orientation.heading_offset,
        }

    # --- main loop --------------------------------------------------------
    def run(self):
        last_output = last_status = last_gyrobias = last_freq = time.monotonic()
        while True:
            t0 = time.monotonic()
            if not self.poll_stdin():
                log('stdin closed, exiting')
                return

            had_output = self.last_out is not None
            data = self.driver.read()
            if data:
                out = self.orientation.process(data)
                if out:
                    self.reads += 1
                    self.last_out = out
                    self.last_accel = [round(float(v), 4) for v in data['accel']]
                    if self.cal and self.cal.ready:
                        self.cal.send('sample', {'accel': list(data['accel']),
                                                 'compass': list(data['compass']),
                                                 'fusionQPose': list(data['fusionQPose'])})
            elif self.last_out and t0 - last_output > 1:
                self.last_out = None  # stop publishing stale data

            self.driver.check_health()
            self.poll_calibration()

            if self.orientation.alignment_changed:
                self.orientation.alignment_changed = False
                # the first sample applies the saved alignment; don't report before the IMU is up
                if had_output:
                    self.status_due = True
                self.state.data['alignmentQ'] = self.orientation.alignmentQ
                self.state.save()
                if self.cal:
                    self.cal.send('alignment', self.orientation.alignmentQ)

            if t0 - last_gyrobias > 60:  # RTIMULib learns gyro bias; persist it (pypilot does the same)
                last_gyrobias = t0
                self.driver.s.GyroBiasValid = True
                bias = self.driver.get_gyrobias()
                if bias is not None:
                    self.state.data['gyrobias'] = bias
                    self.state.save()

            if t0 - last_freq >= 1:
                self.frequency = self.reads / (t0 - last_freq)
                self.reads = 0
                last_freq = t0

            if self.last_out and self.cfg['outputRate'] > 0 and t0 - last_output >= 1 / self.cfg['outputRate']:
                last_output = t0
                o = self.last_out
                self.send({'type': 'data', 'heading': o['heading_lowpass'], 'pitch': o['pitch'],
                           'roll': o['roll'], 'rateOfTurn': o['headingrate_lowpass'],
                           'accel': self.last_accel})

            if self.status_due or t0 - last_status >= 2:
                self.status_due = False
                last_status = t0
                self.send(self.status())

            period = 1 / self.cfg['imuRate']
            dt = period - (time.monotonic() - t0)
            if dt > 0:
                time.sleep(dt)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--simulate', action='store_true', help='use a simulated IMU')
    parser.add_argument('--config', help='JSON options (otherwise read the first stdin line)')
    args = parser.parse_args(argv)

    # Keep the protocol on a private copy of stdout; send everything else to stderr.
    out = os.fdopen(os.dup(1), 'w', buffering=1)
    os.dup2(2, 1)
    sys.stdout = sys.stderr

    leftover = b''
    if args.config:
        config = json.loads(args.config)
    elif sys.stdin.isatty():
        config = {}
    else:
        # raw reads only: a buffered readline could swallow later command lines
        fd = sys.stdin.fileno()
        while b'\n' not in leftover:
            chunk = os.read(fd, 4096)
            if not chunk:
                break
            leftover += chunk
        line, _, leftover = leftover.partition(b'\n')
        config = json.loads(line) if line.strip() else {}
        config.pop('cmd', None)
    if args.simulate:
        config['simulate'] = True

    service = Service(config, out)
    service.stdin_buf = leftover
    try:
        service.run()
    except KeyboardInterrupt:
        pass
    finally:
        if service.cal:
            service.cal.stop()


if __name__ == '__main__':
    main()
