/*
 * SignalK plugin: ICM-20948 IMU (MacArthur HAT) using pypilot's IMU processing.
 *
 * The plugin runs python/icm_imu (RTIMULib2 + pypilot fusion post-processing and
 * automatic compass/accel calibration) as a child process and turns its
 * newline-delimited JSON output into SignalK deltas via app.handleMessage.
 *
 * GPL-3.0-or-later (derived from pypilot, Copyright (C) Sean D'Epagnier).
 */

const { spawn } = require('child_process')
const path = require('path')
const readline = require('readline')

const DEG = Math.PI / 180

module.exports = function (app) {
  const plugin = {
    id: 'signalk-icm20948',
    name: 'ICM-20948 IMU (pypilot)',
    description: 'Heading, attitude and rate of turn from an ICM-20948 (e.g. MacArthur HAT) using pypilot IMU processing'
  }

  let options = null
  let child = null
  let stopped = true
  let restartTimer = null
  let killTimer = null
  let backoff = 2000
  let lastStatus = null
  let lastData = null

  plugin.schema = {
    type: 'object',
    properties: {
      pythonPath: {
        type: 'string',
        title: 'Python interpreter',
        description: 'Needs numpy, scipy and the RTIMU module (pypilot RTIMULib2 fork). Use a venv path if you made one.',
        default: 'python3'
      },
      i2cBus: { type: 'number', title: 'I2C bus', default: 1 },
      imuRate: { type: 'number', title: 'IMU loop rate (Hz)', enum: [10, 20], default: 20 },
      outputRate: { type: 'number', title: 'SignalK output rate (Hz)', default: 5 },
      headingOffset: {
        type: 'number',
        title: 'Heading offset (degrees)',
        description: 'Added to the sensor heading to correct for how the HAT is mounted relative to the bow.',
        default: 0
      },
      autoCalibrate: {
        type: 'boolean',
        title: 'Automatic compass/accelerometer calibration',
        description: 'Runs continuously in a low priority process; turn the boat through 360 degrees to calibrate.',
        default: true
      },
      publish: {
        type: 'object',
        title: 'SignalK paths to publish',
        properties: {
          headingMagnetic: { type: 'boolean', title: 'navigation.headingMagnetic', default: true },
          attitude: { type: 'boolean', title: 'navigation.attitude (roll, pitch, yaw)', default: true },
          rateOfTurn: { type: 'boolean', title: 'navigation.rateOfTurn', default: true },
          headingTrue: {
            type: 'boolean',
            title: 'navigation.headingTrue (needs navigation.magneticVariation from another source)',
            default: false
          }
        }
      },
      simulate: {
        type: 'boolean',
        title: 'Simulate the IMU (testing without hardware)',
        default: false
      }
    }
  }

  function withDefaults (opts) {
    const o = Object.assign({
      pythonPath: 'python3',
      i2cBus: 1,
      imuRate: 20,
      outputRate: 5,
      headingOffset: 0,
      autoCalibrate: true,
      simulate: false
    }, opts)
    o.publish = Object.assign({ headingMagnetic: true, attitude: true, rateOfTurn: true, headingTrue: false }, opts && opts.publish)
    return o
  }

  function send (msg) {
    if (child && child.stdin.writable) {
      child.stdin.write(JSON.stringify(msg) + '\n')
      return true
    }
    return false
  }

  function launch () {
    restartTimer = null
    const pyDir = path.join(__dirname, 'python')
    const env = Object.assign({}, process.env, {
      PYTHONPATH: process.env.PYTHONPATH ? pyDir + path.delimiter + process.env.PYTHONPATH : pyDir
    })
    app.debug(`starting ${options.pythonPath} -m icm_imu in ${app.getDataDirPath()}`)
    const proc = spawn(options.pythonPath, ['-u', '-m', 'icm_imu'], {
      cwd: app.getDataDirPath(), // RTIMULib.ini and the calibration state file live here
      env,
      stdio: ['pipe', 'pipe', 'pipe']
    })
    child = proc

    proc.stdin.on('error', () => {}) // EPIPE if the process dies; handled by 'exit'
    send({
      cmd: 'config',
      i2cBus: options.i2cBus,
      imuRate: options.imuRate,
      outputRate: options.outputRate,
      headingOffset: options.headingOffset,
      autoCalibrate: options.autoCalibrate,
      simulate: options.simulate
    })

    readline.createInterface({ input: proc.stdout }).on('line', line => {
      let msg
      try {
        msg = JSON.parse(line)
      } catch (e) {
        app.debug('unparsable output: ' + line)
        return
      }
      if (msg.type === 'data') onData(msg)
      else if (msg.type === 'status') onStatus(msg)
    })
    readline.createInterface({ input: proc.stderr }).on('line', line => app.debug('[imu] ' + line))

    proc.on('error', err => {
      // spawn failures (e.g. ENOENT) emit 'error' without 'exit'; re-enabling the plugin retries
      if (child === proc) child = null
      app.setPluginError(`failed to start ${options.pythonPath}: ${err.message}`)
    })
    proc.on('exit', (code, signal) => {
      if (child === proc) child = null
      if (stopped) return
      app.setPluginError(`IMU process exited (${signal || code}), restarting in ${backoff / 1000}s`)
      restartTimer = setTimeout(launch, backoff)
      backoff = Math.min(backoff * 2, 60000)
    })
  }

  function onData (msg) {
    backoff = 2000
    lastData = msg
    const p = options.publish
    const heading = msg.heading * DEG
    const values = []
    if (p.headingMagnetic) values.push({ path: 'navigation.headingMagnetic', value: heading })
    if (p.attitude) {
      values.push({ path: 'navigation.attitude', value: { roll: msg.roll * DEG, pitch: msg.pitch * DEG, yaw: heading } })
    }
    if (p.rateOfTurn) values.push({ path: 'navigation.rateOfTurn', value: msg.rateOfTurn * DEG })
    if (p.headingTrue) {
      const variation = app.getSelfPath('navigation.magneticVariation.value')
      if (typeof variation === 'number') {
        let t = heading + variation
        t = ((t % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI)
        values.push({ path: 'navigation.headingTrue', value: t })
      }
    }
    if (values.length) app.handleMessage(plugin.id, { updates: [{ values }] })
  }

  function age (t) {
    if (!t) return 'none'
    const s = Date.now() / 1000 - t
    if (s < 120) return `${Math.round(s)}s ago`
    if (s < 7200) return `${Math.round(s / 60)}m ago`
    if (s < 172800) return `${Math.round(s / 3600)}h ago`
    return `${Math.round(s / 86400)}d ago`
  }

  function onStatus (msg) {
    lastStatus = msg
    if (msg.error) {
      app.setPluginError(msg.error)
      return
    }
    const compass = msg.calibration.compass
    let s = `${msg.imu} ${msg.frequency} Hz, compass cal ${age(compass.time)}${compass.locked ? ' (locked)' : ''}`
    if (msg.aligning) s += ', levelling'
    if (msg.warning) s += `, ${msg.warning}`
    if (msg.lastReset) s += `, ${msg.resets} sensor reset${msg.resets === 1 ? '' : 's'} (last: ${msg.lastReset.reason}, ${age(msg.lastReset.time)})`
    app.setPluginStatus(s)
  }

  plugin.start = function (opts) {
    options = withDefaults(opts)
    stopped = false
    backoff = 2000
    app.setPluginStatus('starting IMU process')
    launch()
  }

  plugin.stop = function () {
    stopped = true
    clearTimeout(restartTimer)
    restartTimer = null
    if (child) {
      const proc = child
      child = null
      proc.stdin.end() // service exits when stdin closes
      killTimer = setTimeout(() => proc.kill('SIGTERM'), 2000)
      proc.on('exit', () => clearTimeout(killTimer))
    }
  }

  plugin.registerWithRouter = function (router) {
    const sensorParam = req => {
      const s = req.query.sensor || 'all'
      return ['accel', 'compass', 'all'].includes(s) ? s : null
    }
    const reply = (res, ok) => ok ? res.json({ state: 'COMPLETED' }) : res.status(503).json({ state: 'FAILED', message: 'IMU process not running' })

    router.get('/status', (req, res) => res.json({ status: lastStatus, data: lastData }))
    router.post('/level', (req, res) => reply(res, send({ cmd: 'level' })))
    router.post('/level/reset', (req, res) => reply(res, send({ cmd: 'reset_level' })))
    router.post('/calibration/reset', (req, res) => {
      const sensor = sensorParam(req)
      if (!sensor) return res.status(400).json({ message: 'sensor must be accel, compass or all' })
      reply(res, send({ cmd: 'reset_calibration', sensor }))
    })
    // guided six-sides accelerometer calibration: clears the stored accel points (not the calibration)
    router.post('/calibration/accel-guide', (req, res) => reply(res, send({ cmd: 'accel_guide_start' })))
    router.post('/calibration/lock', (req, res) => {
      const sensor = sensorParam(req)
      if (!sensor) return res.status(400).json({ message: 'sensor must be accel, compass or all' })
      reply(res, send({ cmd: 'lock_calibration', sensor, locked: req.query.locked !== 'false' }))
    })
  }

  return plugin
}
