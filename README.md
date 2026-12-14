# signalk-icm20948

SignalK server plugin that reads the **ICM-20948** 9-DOF IMU on a **MacArthur HAT**
(Raspberry Pi 5) and publishes:

| SignalK path | Source | Units |
|---|---|---|
| `navigation.headingMagnetic` | low-pass filtered fused heading | rad |
| `navigation.attitude` | `{roll, pitch, yaw}` | rad |
| `navigation.rateOfTurn` | low-pass filtered heading rate | rad/s |
| `navigation.headingTrue` *(optional)* | headingMagnetic + `navigation.magneticVariation` | rad |

The IMU processing is extracted from [pypilot](https://github.com/pypilot/pypilot):
RTIMULib2 sensor fusion, boat alignment / heading offset, rate and low-pass
filters, sensor health checks, and pypilot's continuous automatic
compass + accelerometer calibration.

## How it works

```
 SignalK server (node)                          python/icm_imu  (child process)
 ┌──────────────────────────┐  stdin: config,   ┌──────────────────────────────────┐
 │ index.js                 │  level, cal cmds  │ service.py   main loop @ imuRate   │
 │  - spawns python         │ ────────────────▶ │  ImuDriver (RTIMULib2, I2C)       │
 │  - deltas → handleMessage│ ◀──────────────── │  BoatOrientation (alignment,     │
 │  - REST: /plugins/...    │  stdout: NDJSON   │    heading offset, rates, filters)│
 └──────────────────────────┘  data + status    │  Calibration worker (nice 19)     │
                                                └──────────────────────────────────┘
```

Running inside the server means no SignalK access token or websocket is needed
(pypilot's own `signalk.py` has to request a token and stream deltas over a
websocket). The Python process is restarted automatically if it dies.

Files in `python/icm_imu/` and their pypilot origin:

| File | From pypilot |
|---|---|
| `boatimu.py` | `boatimu.py` — `IMU` → `ImuDriver`, `BoatIMU.read` → `BoatOrientation` |
| `calibration_fit.py` | `calibration_fit.py` fitting math (unchanged apart from imports and the backend order) |
| `calibration.py` | `calibration_fit.CalibrationProcess`, with queues instead of the pypilot server |
| `quaternion.py`, `vector.py`, `resolv.py` | same names |
| `service.py` | new: main loop, persistence, stdin/stdout protocol |
| `sim_rtimu.py` | new: simulated IMU for testing without hardware |

Calibration, the level alignment and the learned gyro bias are saved in
`~/.signalk/plugin-config-data/signalk-icm20948/icm20948-state.json`, which replaces
`~/.pypilot/pypilot.conf`.

## Installation on the Pi 5

1. **Enable I2C and check the chip.** It should appear at `0x68` or `0x69`:
   ```sh
   sudo raspi-config nonint do_i2c 0
   sudo apt install i2c-tools
   i2cdetect -y 1
   ```
   Only one program can drive the IMU. Stop pypilot or any other IMU reader that
   uses the HAT's sensor, for example OpenPlotter's pypilot.

2. **Python dependencies and RTIMULib2.** Use the pypilot fork, which has the ICM-20948 driver:
   ```sh
   sudo apt install python3-numpy python3-scipy python3-dev swig build-essential git
   git clone https://github.com/pypilot/RTIMULib2
   cd RTIMULib2/Linux/python
   sudo pip3 install . --break-system-packages
   python3 -c "import RTIMU; print('ok')"
   ```

3. **Give the SignalK user I2C access** (then log out and back in, or reboot):
   ```sh
   sudo usermod -aG i2c $USER
   ```

4. **Install the plugin** into the SignalK server and restart it. Build the package on
   your computer (`npm pack --pack-destination dist`), copy it to the Pi, and install it
   from the SignalK settings folder. Keep the `.tgz` file there: SignalK's package.json
   refers to it, and later App Store installs re-read it.
   ```sh
   scp dist/signalk-icm20948-0.1.0.tgz pi@<pi-address>:~/.signalk/   # from your computer
   cd ~/.signalk && npm install ./signalk-icm20948-0.1.0.tgz           # on the Pi
   sudo systemctl restart signalk
   ```
   To update, copy the new `.tgz`, run `npm install` on it the same way, and restart.
   Enable *ICM-20948 IMU (pypilot)* under **Server → Plugin Config**. If the plugin
   shows an error, turn on its debug log to see the Python process output.

## Setup and calibration

The easiest way is the plugin's web page: in the SignalK Admin UI open **Webapps →
ICM-20948 IMU** (or go to `http://<server>:3000/signalk-icm20948/`). It shows the live
heading, roll, pitch and rate of turn, and has buttons for levelling and for locking or
resetting each calibration. The REST calls below do the same from the command line.

1. **Level:** with the boat level and at rest, press **Level now**, or run:
   `curl -X POST http://localhost:3000/plugins/signalk-icm20948/level`
   This averages 100 samples (about 5 s) and stores that pose as level.
   `POST .../level/reset` clears it.
   *Optional, before mounting:* the accelerometer calibration only runs when the IMU has
   rested on all six sides, which never happens on a boat. The factory calibration is
   usually fine. If you do want it (for example the status shows `accel warning`), use
   **Six-sides calibration** on the web page on the bench, before levelling. It shows
   which sides are recorded and fits as soon as there's enough coverage. Then lock the
   accelerometer calibration. A large accelerometer change resets the compass points, so
   do this before the compass.
2. **Heading offset:** compare the heading with a known heading, then set *Heading
   offset* in the plugin config. The offset is added to the sensor heading.
3. **Compass:** turn the boat through at least 280–360°. The calibration worker fits
   hard-iron offset, field strength and dip every 30 s and applies it automatically.
   The plugin status shows the age of the compass calibration and any warnings
   (`compass distortions`, `accel warning`, `alignment warning`).
4. Optionally lock a good calibration so it isn't replaced:
   `POST .../calibration/lock?sensor=compass` (`&locked=false` to unlock).
   `POST .../calibration/reset?sensor=compass|accel|all` starts over.
   `POST .../calibration/accel-guide` clears the stored accelerometer points, without
   touching the calibration, to start a six-sides calibration.

`GET .../status` returns the latest status (calibration values, field strength,
inclination, fit log) and the latest reading.

If SignalK security is enabled, these REST calls need an authenticated session or token.

## Development

```sh
# Python tests (use a venv with numpy + scipy)
python3 -m pytest -q python/tests

# Plugin test against a fake SignalK app (needs Node 18+)
PYTHON=python3 node --test test/

# Run the IMU service by hand (simulated); prints NDJSON
PYTHONPATH=python python3 -m icm_imu --simulate
```

The least-squares backend can be chosen with `ICM_IMU_FIT_BACKEND`. The options are
`scipy.optimize` (default), `odrpack`, `minpack` and `scipy.odr`. pypilot prefers
odrpack for faster startup on a Pi Zero. In tests with simulated data, odrpack
often stopped with "numerical error" or hit its iteration limit, while
scipy.optimize converged every time.

Differences from pypilot's behaviour:
- pypilot's calibration loop never cleared the compass `last_sample`, so the
  field-strength/inclination check re-ran on the same sample every message.
  This version clears it.
- The IMU is read in the main loop rather than in its own realtime process. The
  loop only reads, fuses and writes JSON, so a Pi 5 keeps up easily.
- pypilot resets the sensor on the first failed read or the first out-of-range
  compass sample. Here it takes 5 failed reads or 3 bad compass samples in a row.
  Resetting soft-resets the ICM-20948, and that is the most likely way to hang it.

## If the IMU stops responding

The ICM-20948 can lock up so that it no longer answers on I2C; `i2cdetect -y 1`
then shows nothing at 0x68. Software can't recover it, and a `reboot` doesn't
either, because the HAT stays powered. When the plugin has had no answer for
10 s from a chip that was working, it reports *"IMU stopped responding on I2C
bus 1 - fully power-cycle the Pi (unplug power) to recover"* as the plugin
error, and from then on it retries only every 30 s.

The plugin status, the web page and `GET .../status` (`resets`, `lastReset`)
show how many times the sensor has been reset and why the last reset happened.
If the chip hangs again, note that reason.

To test this without hardware, set `ICM_IMU_SIM_HANG_AFTER=<seconds>` in the
environment of the SignalK server while running in simulate mode.

## License

GPL-3.0-or-later; the full text is in [LICENSE](LICENSE). This plugin is derived from pypilot, Copyright (C) Sean D'Epagnier.
