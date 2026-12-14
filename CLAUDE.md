# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

SignalK server plugin that reads an **ICM-20948** 9-DOF IMU on a **MacArthur HAT** (Raspberry Pi 5 running SignalK) and publishes `navigation.headingMagnetic`, `navigation.attitude`, `navigation.rateOfTurn` and optionally `navigation.headingTrue`. The IMU processing is extracted from pypilot (https://github.com/pypilot/pypilot, files `pypilot/boatimu.py`, `pypilot/calibration_fit.py`, `pypilot/signalk.py`). License GPL-3.0-or-later because it's derived from pypilot.

## Commands

```bash
# Python tests (need numpy + scipy; RTIMU is NOT needed, tests use the simulator)
python3 -m pytest -q python/tests
python3 -m pytest -q python/tests/test_imu.py::test_level_removes_mounting_tilt

# Plugin test: runs index.js against a fake SignalK app + simulated IMU (Node 18+)
PYTHON=python3 node --test test/

# Both
npm test

# Run the IMU service by hand; prints NDJSON on stdout, logs on stderr
PYTHONPATH=python python3 -m icm_imu --simulate
```

On the dev machine (Fedora, user `ron`) there's no system numpy/scipy; Node v26 is installed. Use the dev server's venv for tests: `PYTHON=$PWD/dev-server/venv/bin/python npm test` (numpy, scipy, pytest). `PYTHON` must be an absolute path, because the plugin starts Python from inside its data directory.

## Architecture

```
index.js (SignalK plugin, Node)  --spawn-->  python -u -m icm_imu  (cwd = app.getDataDirPath())
   stdin  : NDJSON commands  {"cmd":"config"|"level"|"reset_level"|"reset_calibration"|"lock_calibration", ...}
   stdout : NDJSON  {"type":"data", heading/pitch/roll deg, rateOfTurn deg/s}  |  {"type":"status", ...}
   stderr : log lines -> app.debug
```

- **`index.js`**: spawns the Python child with `PYTHONPATH=python/`. The first stdin line is the `config` command built from plugin options. It converts degrees to radians, sends deltas with `app.handleMessage`, and computes `headingTrue` from `navigation.magneticVariation`. It restarts the child with exponential backoff (2 s → 60 s) when it exits. On stop it closes stdin, which makes the service exit, and sends SIGTERM after 2 s. REST routes under `/plugins/signalk-icm20948/`: `GET /status`, `POST /level`, `POST /level/reset`, `POST /calibration/reset?sensor=`, `POST /calibration/lock?sensor=&locked=`, `POST /calibration/accel-guide` (clears the worker's accel points only).
- **Guided six-sides accel calibration**: `FitAccel` only fits when the points from the last 10 min span ≥1.2 g on every axis and ≥4.5 g in total, which a boat never reaches. So the accel calibration stays at its default unless the user does the six-sides procedure. The worker sends `('accel_progress', …)` (faces covered, per-axis range, `ready`, last fit `result`: fitted/unchanged/failed) whenever a new accel sigma point appears and after each fit. It fits immediately, without waiting for the 30 s period, when a new point makes coverage `ready`. The service passes this on as `status.accelProgress`, and the data messages carry the live `accel` vector. A "fitted" result stays until the next reset, so later confirming fits don't replace it. `Calibration.send` drops only `sample` messages when the queue is full; commands block for up to 1 s. Simulator: `ICM_IMU_SIM_SIX_SIDES=1` rests on each side for 8 s, with accel bias (0.03, -0.02, 0.04) g.
- **`python/icm_imu/service.py`**: the main loop at `imuRate` (10 or 20 Hz). It does a non-blocking stdin read, `ImuDriver.read()`, `BoatOrientation.process()`, health checks and calibration messages. It throttles data output to `outputRate`, sends status every 2 s, and saves the gyro bias every 60 s. **Protocol integrity:** `main()` dups the real stdout for the protocol and redirects fd 1 to stderr, because RTIMULib's C code prints to fd 1. Never `print()` to stdout. stdin is read only with raw `os.read`; a buffered readline would swallow commands. `State` stores calibration, alignment, gyro bias and locks in `icm20948-state.json` in the cwd (the plugin data dir), and RTIMULib writes `RTIMULib.ini` there too.
- **`boatimu.py`**: `ImuDriver` is pypilot's `IMU` class without the pypilot client. It sets up RTIMULib2 Settings, re-detects the IMU after failures, and maps the accel calibration to `AccelCalMin/Max` and the compass calibration to `CompassCalEllipsoidOffset`. `BoatOrientation` is pypilot's `BoatIMU.read`: alignment quaternion, heading offset, rates and low-pass filters.
- **`calibration.py`**: pypilot's `CalibrationProcess`, ported to use two multiprocessing Queues instead of pypilot server values. It runs in a forked process at nice 19 and fits every 30 s. The IMU loop uses `put_nowait` and drops samples rather than block. Calibration locks are enforced in `service.py`, not in the worker.
- **`calibration_fit.py`**: pypilot's fitting math, copied verbatim apart from the imports and the backend selection. The backend order is `scipy.optimize` first; override it with `ICM_IMU_FIT_BACKEND`. pypilot itself prefers odrpack.
- **`public/index.html`**: the plugin's web page, a single self-contained file with no CDN because the boat may be offline. The `signalk-webapp` keyword makes the server serve `public/` at `/signalk-icm20948/` and list it under Webapps. `signalk.appIcon` is relative to `public/`. The page polls `GET /status` every second and calls the POST routes. The service sends a status message straight after each command, and after a level completes, so the page updates without waiting for the 2 s status tick. It skips this for the startup `config` command and the first-sample alignment, so a transient "IMU waiting on axes" isn't reported as a plugin error.
- **`sim_rtimu.py`**: a drop-in fake `RTIMU` module (boat rolling and turning at 6°/s, compass hard-iron bias (12, -7, 4) µT). Used by `simulate: true`, `--simulate` and the tests.

## Gotchas

- **ODR fits fail on noise-free input.** The odrpack and scipy.odr fits report "numerical error" when inputs have zero noise. Synthetic test data and the simulator must add noise to the compass *and* to `fusionQPose`. Even with noise, odrpack often stopped early, which is why `scipy.optimize` is the default.
- `SigmaPoints` uses `time.monotonic()` to choose which points to replace, so calibration fits aren't bit-for-bit deterministic.
- `heading_offset` is *added* to the sensor heading. The default is 0; pypilot's default is 90 because of how its own HAT is mounted.
- Only one process can drive the IMU. On the Pi, pypilot (for example under OpenPlotter) must not be using the HAT's IMU at the same time.
- Intentional differences from pypilot: the compass `last_sample` is cleared after use (pypilot never cleared it), the IMU is read in the main loop rather than in a separate realtime process, and the sensor is only reset after several bad reads or compass samples in a row (`ImuDriver.READ_FAIL_LIMIT`, `COMPASS_RANGE_LIMIT`).
- **The real chip can hang** (seen on the Pi, 2026-12-13): after running for a while it stopped answering on I2C entirely (`i2cdetect` empty) until the power was removed. `ImuDriver.not_responding()` reports this as `lockedUp` plus a "power-cycle" error after `LOCKUP_AFTER` s, and retries only every `LOCKUP_DETECT_INTERVAL` s. Every reset records `reset_reason`, which status shows as `lastReset`. What triggered that first hang is unknown. The simulator can fake a hang (`ICM_IMU_SIM_HANG_AFTER`, `sim_rtimu.faults`).
- `Calibration()` must be created *before* `ImuDriver`. The worker is forked, and forking after RTIMULib has opened `/dev/i2c-N` makes the worker hold that descriptor too, so `fuser` shows two processes.

## Project status (handoff for a restart)

Created 2026-12-11. Git repository (branch `main`) since 2026-12-13, public on GitHub at https://github.com/ron-hodgson/signalk-icm20948 (remote `origin`). Not yet published to npm.

Verified:
- The Python tests pass in a venv, including the stdin/stdout protocol round trip.
- Manual simulated run: heading tracks the turn, `level` saves `alignmentQ`.
- `npm test` passes on the dev machine (Node v26, 2026-12-11): both plugin tests (deltas, headingTrue, REST routes, lock persistence, missing-python error) and the Python tests. `npm test` runs both halves with `$PYTHON` (default python3).
- Six-sides guide (2026-12-13): worker unit tests (six faces fit the bias within 0.01 g; boat heel never fits), and an end-to-end run in the dev server with `ICM_IMU_SIM_SIX_SIDES=1` that fitted and saved the simulated bias. The page itself hasn't been clicked through in a browser.
- Web page in the dev server: it is served and listed under Webapps with its icon, and the routes it calls (level, lock) work when called with curl. The buttons have not yet been clicked in a browser.
- Real SignalK server (local dev install, simulated IMU): all three paths are published with `$source` signalk-icm20948, and `/status` and `POST /level` respond. The dev setup is in `dev-server/` in this repo. It is git-ignored and not in the npm package. Run `dev-server/start.sh`, which is `npx signalk-server -c config` on port 3000. The plugin is linked into `config/node_modules` as `file:../..`, so restart the server after code changes. `pythonPath` is the absolute path to `dev-server/venv/bin/python`. If the repo moves, update that path and recreate the venv, because venvs contain absolute paths. signalk-server comes from npm (2.38.0), not from a clone. Security is not enabled there. Its `.npmrc` sets `install-strategy=shallow`. signalk-server looks for the admin UI at `signalk-server/node_modules/@signalk/server-admin-ui`, and a normal hoisted local install gives "Could not handle admin ui root request".

- Hung-chip handling (2026-12-13): 21 Python tests (`test_driver.py` covers the reset thresholds, lock-up, back-off, recovery and fork order) and 3 Node plugin tests pass.

On real hardware (Pi 5 "signalk-aeolus", MacArthur HAT): the ICM-20948 is detected at 0x68 on bus 1 and the plugin runs. Once, before the lock-up handling existed, the chip hung and needed a power cycle; the trigger was not captured.

**Not yet verified:**
1. On real hardware: the sign and axis conventions of real data compared with the simulator, the real calibration behaviour, and whether the new reset thresholds stop the chip hanging.
2. Whether SignalK security requires authentication for the `/plugins/signalk-icm20948/*` REST routes.

Possible next steps:
- PUT handlers for level and calibration, so SignalK apps can trigger them.
- Publishing calibration and status under a SignalK path.
