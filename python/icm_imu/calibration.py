#   Copyright (C) 2020 Sean D'Epagnier
#
# This Program is free software; you can redistribute it and/or
# modify it under the terms of the GNU General Public
# License as published by the Free Software Foundation; either
# version 3 of the License, or (at your option) any later version.

# Automatic accelerometer / compass calibration, ported from
# pypilot/calibration_fit.py CalibrationProcess.  pypilot routes values through
# its server; here the worker talks to the IMU loop over two queues:
#
#   in_q  (IMU loop -> worker):
#       ('sample', {'accel': [..], 'compass': [..], 'fusionQPose': [..]})
#       ('alignment', quaternion)
#       ('current', {'accel': cal, 'compass': cal})   current calibration values
#   out_q (worker -> IMU loop):
#       ('ready',)
#       ('calibration', 'accel'|'compass', value)
#       ('warnings', str)
#       ('log', 'accel'|'compass', str)
#       ('field', {'field_strength': x, 'inclination': y})
#       ('accel_progress', dict)   see accel_progress(); drives the guided six-sides calibration

import math
import multiprocessing
import os
import queue
import sys
import time
import traceback

DEFAULT_ACCEL_CAL = [[0, 0, 0, 1], 1]
DEFAULT_COMPASS_CAL = [[0, 0, 0, 30, 0], [1, 1], 0]

# FitAccel's requirements (calibration_fit.py): points spanning this much on every axis
# and in total.  Only reachable by turning the IMU onto its sides, not on a boat.
ACCEL_MIN_RANGE = 1.2
ACCEL_MIN_SPREAD = 4.5
FACES = ['+x', '-x', '+y', '-y', '+z', '-z']


def accel_progress(points, result=None):
    """Summarise the stored accel sigma points for the guided calibration.

    faces: which of the six faces have a point with that axis reading at least 0.8 g.
    range: max - min per axis; spread: their sum.  ready: FitAccel will attempt a fit."""
    faces = {f: False for f in FACES}
    for p in points:
        for i, axis in enumerate('xyz'):
            if p[i] > .8:
                faces['+' + axis] = True
            elif p[i] < -.8:
                faces['-' + axis] = True
    if points:
        rng = [max(p[i] for p in points) - min(p[i] for p in points) for i in range(3)]
    else:
        rng = [0, 0, 0]
    return {
        'points': len(points),
        'faces': faces,
        'range': rng,
        'spread': sum(rng),
        'minRange': ACCEL_MIN_RANGE,
        'minSpread': ACCEL_MIN_SPREAD,
        'ready': len(points) >= 5 and min(rng) >= ACCEL_MIN_RANGE and sum(rng) >= ACCEL_MIN_SPREAD,
        'result': result,
    }


def run_worker(in_q, out_q, fit_period=30, nice=True):
    if nice:
        try:
            os.nice(19)
        except OSError:
            pass

    while True:
        try:
            from . import calibration_fit as cf
            from . import quaternion, vector
            break
        except Exception as e:  # numpy/scipy may still be installing
            print('calibration: failed to import fit backend', e, file=sys.stderr)
            time.sleep(30)

    out_q.put(('ready',))

    accel_points = cf.SigmaPoints(.05**2, 12, 10)
    compass_points = cf.SigmaPoints(1.1**2, 28, 3)
    norm = [0, 0, 1]
    current = {'accel': DEFAULT_ACCEL_CAL, 'compass': DEFAULT_COMPASS_CAL}
    field_strength = False
    inclination = False
    last_compass_coverage = 0
    warnings = {}
    accel_result = None  # outcome of the last accel fit attempt, for accel_progress

    def debug(sensor):
        def log(*args):
            out_q.put(('log', sensor, ' '.join(str(a) for a in args)))
        return log

    def warnings_update(sensor, warning, value):
        if value:
            if warnings.get(sensor) == warning:
                return
            warnings[sensor] = warning
        else:
            if sensor not in warnings:
                return
            del warnings[sensor]
        out_q.put(('warnings', ' '.join(s + ' ' + w for s, w in warnings.items())))

    while True:
        try:
            t = time.monotonic()
            addedpoint = False
            accel_fit_due = False
            while time.monotonic() - t < fit_period and not accel_fit_due:
                try:
                    msg = in_q.get(timeout=1)
                except queue.Empty:
                    continue
                kind = msg[0]
                if kind == 'sample':
                    p = msg[1]
                    accel_points.AddPoint(p['accel'])
                    if accel_points.Updated():  # a new orientation was recorded
                        progress = accel_progress(accel_points.Points(), accel_result)
                        out_q.put(('accel_progress', progress))
                        # fit straight away rather than at the end of the period, so the
                        # guided calibration doesn't leave the user waiting up to 30 s
                        accel_fit_due = progress['ready']
                    q = quaternion.normalize(p['fusionQPose'])
                    down = quaternion.rotvecquat([0, 0, 1], quaternion.conjugate(q))
                    compass_points.AddPoint(p['compass'], down)
                    addedpoint = True
                elif kind == 'alignment' and msg[1]:
                    q = quaternion.normalize(msg[1])
                    norm = quaternion.rotvecquat([0, 0, 1], q)
                    compass_points.Reset()
                elif kind == 'current':
                    current.update(msg[1])
                elif kind == 'reset':
                    if msg[1] in ('accel', 'all'):
                        accel_points.Reset()
                        accel_result = None
                        out_q.put(('accel_progress', accel_progress([], None)))
                    if msg[1] in ('compass', 'all'):
                        compass_points.Reset()
                        last_compass_coverage = 0

                if accel_points.last_sample:
                    sensor, _down = accel_points.last_sample
                    accel_points.last_sample = False
                    g = vector.norm(vector.sub(sensor, current['accel'][0][:3]))
                    warnings_update('accel', 'warning', abs(g - 1) > .1)

                if compass_points.last_sample:
                    sensor, down = compass_points.last_sample
                    compass_points.last_sample = False
                    value = vector.sub(sensor, current['compass'][0][:3])
                    gauss = vector.norm(value)
                    warn = False
                    d = 1 if field_strength is False else .0001
                    field_strength = (field_strength or 0) * (1 - d) + gauss * d
                    if abs(field_strength - gauss) > 5:
                        warn = True
                    d = 1 if inclination is False else .001
                    angle = cf.safedegasin(vector.dot(value, down) / gauss) if gauss else 0
                    inclination = (inclination or 0) * (1 - d) + angle * d
                    if abs(inclination - angle) > 2:
                        warn = True
                    warnings_update('compass', 'distortions', warn)
                    out_q.put(('field', {'field_strength': field_strength,
                                         'inclination': inclination}))

            if not addedpoint:  # don't bother to run fit if no new data
                continue

            accel_points.RemoveOlder(10 * 60)  # 10 minutes
            ready = accel_progress(accel_points.Points())['ready']
            fit = cf.FitAccel(debug('accel'), accel_points)
            if fit:
                dist = vector.dist(fit[0][:3], current['accel'][0][:3])
                if dist > .01:  # only update when bias changes more than this
                    if dist > .08:  # large accel change invalidates compass points
                        compass_points.Reset()
                        debug('accel')('reset compass from large accel bias')
                    current['accel'] = fit
                    out_q.put(('calibration', 'accel', fit))
                    accel_result = {'status': 'fitted', 'fit': fit, 'time': time.time()}
                else:
                    debug('accel')('calibration distance too small', dist)
                    # keep reporting a fit made since the last reset; later fits just confirm it
                    if not (accel_result and accel_result['status'] == 'fitted'):
                        accel_result = {'status': 'unchanged', 'fit': fit, 'change': dist, 'time': time.time()}
            elif ready:  # enough coverage, but the sphere fit failed or its scale was out of range
                accel_result = {'status': 'failed', 'time': time.time()}
            out_q.put(('accel_progress', accel_progress(accel_points.Points(), accel_result)))

            compass_points.RemoveOlder(20 * 60)  # 20 minutes
            fit = cf.FitCompass(debug('compass'), compass_points, current['compass'][0], norm)
            if fit:
                new_coverage = fit[1][2]
                if new_coverage < last_compass_coverage:
                    debug('compass')('ignoring decreasing coverage')
                else:
                    # pypilot never raises last_compass_coverage here either, so this
                    # guard only matters after a reset; kept for behavioural parity.
                    current['compass'] = fit
                    out_q.put(('calibration', 'compass', fit))
                    field_strength = inclination = False
            else:
                last_compass_coverage = 0
        except Exception as e:
            print(traceback.format_exc(), file=sys.stderr)
            print('calibration: unhandled exception', e, file=sys.stderr)


class Calibration:
    """Owns the background calibration process (low priority)."""

    def __init__(self, fit_period=30):
        ctx = multiprocessing.get_context('fork')
        self.in_q = ctx.Queue(maxsize=400)
        self.out_q = ctx.Queue()
        self.process = ctx.Process(target=run_worker, args=(self.in_q, self.out_q, fit_period),
                                   name='calibration', daemon=True)
        self.process.start()
        self.ready = False

    def send(self, *msg):
        try:
            if msg[0] == 'sample':
                self.in_q.put_nowait(msg)  # drop samples while a fit runs rather than stall the IMU loop
            else:
                self.in_q.put(msg, timeout=1)  # commands (reset, alignment, current) must get through
        except queue.Full:
            print('calibration: queue full, dropped', msg[0], file=sys.stderr)

    def messages(self):
        while True:
            try:
                msg = self.out_q.get_nowait()
            except queue.Empty:
                return
            if msg[0] == 'ready':
                self.ready = True
            yield msg

    def stop(self):
        if self.process.is_alive():
            self.process.terminate()
