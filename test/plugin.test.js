// Runs the plugin against a fake SignalK app with the simulated IMU.
// Needs a Python with numpy + scipy: set PYTHON=/path/to/python if not python3.

const { test } = require('node:test')
const assert = require('node:assert')
const fs = require('fs')
const os = require('os')
const path = require('path')

function fakeApp (dataDir) {
  const app = {
    deltas: [],
    status: null,
    error: null,
    selfPaths: {},
    debug: () => {},
    getDataDirPath: () => dataDir,
    getSelfPath: p => app.selfPaths[p],
    handleMessage: (id, delta) => app.deltas.push(delta),
    setPluginStatus: s => { app.status = s },
    setPluginError: e => { app.error = e }
  }
  return app
}

function fakeRouter () {
  const routes = {}
  const add = method => (p, h) => { routes[method + ' ' + p] = h }
  return { routes, get: add('GET'), post: add('POST') }
}

function call (router, route, query = {}) {
  return new Promise(resolve => {
    const res = {
      code: 200,
      status (c) { this.code = c; return this },
      json (body) { resolve({ code: this.code, body }) }
    }
    router.routes[route]({ query }, res)
  })
}

const sleep = ms => new Promise(resolve => setTimeout(resolve, ms))

test('publishes SignalK deltas from the simulated IMU', async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'icm20948-'))
  const app = fakeApp(dataDir)
  app.selfPaths['navigation.magneticVariation.value'] = 0.1
  const plugin = require('..')(app)
  const router = fakeRouter()
  plugin.registerWithRouter(router)

  plugin.start({
    pythonPath: process.env.PYTHON || 'python3',
    simulate: true,
    outputRate: 10,
    publish: { headingTrue: true }
  })
  try {
    for (let i = 0; i < 100 && (app.deltas.length < 5 || !app.status || app.status.startsWith('starting')); i++) {
      await sleep(100)
    }
    assert.strictEqual(app.error, null)
    assert.ok(app.deltas.length >= 5, 'expected deltas')
    assert.match(app.status, /Simulated ICM20948/)

    const values = Object.fromEntries(app.deltas.at(-1).updates[0].values.map(v => [v.path, v.value]))
    const hm = values['navigation.headingMagnetic']
    assert.ok(hm >= 0 && hm < 2 * Math.PI)
    assert.deepStrictEqual(Object.keys(values['navigation.attitude']).sort(), ['pitch', 'roll', 'yaw'])
    assert.strictEqual(values['navigation.attitude'].yaw, hm)
    // simulated boat turns at 6 deg/s
    assert.ok(Math.abs(values['navigation.rateOfTurn'] - 6 * Math.PI / 180) < 0.03, values['navigation.rateOfTurn'])
    const ht = values['navigation.headingTrue']
    const diff = ((ht - hm - 0.1) % (2 * Math.PI) + 3 * Math.PI) % (2 * Math.PI) - Math.PI
    assert.ok(Math.abs(diff) < 1e-9)

    const status = await call(router, 'GET /status')
    assert.strictEqual(status.body.status.imu, 'Simulated ICM20948')

    assert.strictEqual((await call(router, 'POST /level')).code, 200)
    assert.strictEqual((await call(router, 'POST /calibration/reset', { sensor: 'bogus' })).code, 400)
    assert.strictEqual((await call(router, 'POST /calibration/accel-guide')).code, 200)
    assert.strictEqual((await call(router, 'POST /calibration/lock', { sensor: 'compass' })).code, 200)
    await sleep(300)
    const state = JSON.parse(fs.readFileSync(path.join(dataDir, 'icm20948-state.json')))
    assert.strictEqual(state.locked.compass, true)
  } finally {
    plugin.stop()
    await sleep(500)
    fs.rmSync(dataDir, { recursive: true, force: true })
  }
})

test('reports an error and keeps retrying when python is missing', async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'icm20948-'))
  const app = fakeApp(dataDir)
  const plugin = require('..')(app)
  plugin.start({ pythonPath: '/nonexistent/python3' })
  await sleep(300)
  plugin.stop()
  assert.match(app.error, /nonexistent|exited/)
  fs.rmSync(dataDir, { recursive: true, force: true })
})

test('a hung IMU becomes a plugin error asking for a power cycle', async () => {
  const dataDir = fs.mkdtempSync(path.join(os.tmpdir(), 'icm20948-'))
  const app = fakeApp(dataDir)
  const plugin = require('..')(app)
  const saved = process.env.ICM_IMU_SIM_HANG_AFTER
  process.env.ICM_IMU_SIM_HANG_AFTER = '1' // simulated chip stops answering after 1 s
  plugin.start({ pythonPath: process.env.PYTHON || 'python3', simulate: true, autoCalibrate: false })
  try {
    for (let i = 0; i < 200 && !(app.error && /power-cycle/.test(app.error)); i++) await sleep(100)
    assert.match(app.error || '', /stopped responding on I2C bus 1 .*power-cycle/)
  } finally {
    plugin.stop()
    if (saved === undefined) delete process.env.ICM_IMU_SIM_HANG_AFTER
    else process.env.ICM_IMU_SIM_HANG_AFTER = saved
    await sleep(500)
    fs.rmSync(dataDir, { recursive: true, force: true })
  }
})
