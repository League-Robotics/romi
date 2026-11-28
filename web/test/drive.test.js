import { test } from 'node:test';
import assert from 'node:assert/strict';
import { Connection } from '../js/connection.js';
import { DriveStream } from '../js/drive_stream.js';
import { GamepadController, sticksToJog } from '../js/gamepad.js';
import { watchCamera } from '../js/camera.js';
import { FakeServer, FakeTimers, tick } from '../testlib/mock_ws.js';

async function setup(opts = {}) {
  const server = new FakeServer();
  const timers = new FakeTimers();
  const conn = new Connection('ws://x/ws/drive', { WebSocketImpl: server.WebSocket });
  conn.connect();
  await tick();
  const stream = new DriveStream(conn, { rateHz: 20, timers, ...opts });
  return { server, timers, conn, stream };
}
const jogs = (s) => s.messages.filter((m) => m.type === 'jog');

test('jog stream: fixed rate, expiry field in range', async () => {
  const { server, timers, stream } = await setup();
  stream.set(0.2, 0);
  timers.tick(1000);
  const j = jogs(server);
  assert.equal(j.length, 21); // immediate + 20 at 20 Hz
  for (const m of j) {
    assert.equal(m.vx, 0.2); assert.equal(m.omega, 0);
    assert.ok(m.expiry_ms >= 20 && m.expiry_ms <= 1000);
  }
  assert.equal(j[0].expiry_ms, 150); // three periods at 20 Hz
});

test('release stops stream and sends stop', async () => {
  const { server, timers, stream } = await setup();
  stream.set(0.2, 0.5);
  timers.tick(100);
  stream.release();
  const n = jogs(server).length;
  timers.tick(1000);
  assert.equal(jogs(server).length, n);
  assert.deepEqual(server.messages.at(-1), { type: 'stop' });
  assert.equal(stream.active, false);
});

test('socket close aborts stream, no auto-resume on reconnect', async () => {
  const { server, timers, conn, stream } = await setup();
  stream.set(0.2, 0);
  timers.tick(100);
  conn.on('close', () => stream.abort());
  server.dropAll();
  const n = server.messages.length;
  timers.tick(1000);
  assert.equal(server.messages.length, n);
  conn.connect(); await tick();
  timers.tick(1000);
  assert.equal(server.last.sent.length, 0);
  assert.equal(stream.active, false);
});

test('connect is explicit: closing does not reconnect', async () => {
  const { server, conn } = await setup();
  server.dropAll(); await tick();
  assert.equal(server.sockets.length, 1);
  assert.equal(conn.isOpen, false);
  assert.equal(conn.send({ type: 'stop' }), false);
});

test('hello and state messages are dispatched', async () => {
  const { server, conn } = await setup();
  let hello = null; conn.on('hello', (m) => { hello = m; });
  server.push(server.last, { type: 'hello', protocol: 1, expiry_max_ms: 1000, camera: false });
  server.push(server.last, { type: 'state', link: 'connected' });
  assert.equal(hello.camera, false);
  assert.equal(conn.state.link, 'connected');
});

test('joy mode sends joy payloads, not jogs', async () => {
  const { server, timers, stream } = await setup();
  stream.setMode('wpilib');
  stream.set(0.2, 0); // ignored in joy mode
  assert.equal(server.messages.length, 0);
  stream.setJoy([0.5, -0.5], [1, 0]);
  timers.tick(100);
  const m = server.messages;
  assert.ok(m.length >= 2);
  for (const x of m) assert.deepEqual(x, { type: 'joy', axes: [0.5, -0.5], buttons: [1, 0] });
  assert.equal(jogs(server).length, 0);
  stream.release();
  assert.deepEqual(server.messages.at(-1), { type: 'joy', axes: [0, 0], buttons: [0, 0] });
});

test('gamepad: sticks map to jogs and release on neutral', async () => {
  const { server, timers, stream } = await setup();
  let pads = [{ connected: true, axes: [0, -1, 0, 0], buttons: [] }];
  const gp = new GamepadController(stream, { getGamepads: () => pads, timers, pollMs: 50 });
  gp.start();
  timers.tick(200);
  const j = jogs(server);
  assert.ok(j.length > 0);
  assert.ok(j.every((m) => m.vx > 0.29 && m.omega === 0));
  pads = [{ connected: true, axes: [0, 0, 0, 0], buttons: [] }];
  timers.tick(100);
  assert.deepEqual(server.messages.at(-1), { type: 'stop' });
  assert.equal(stream.active, false);
});

test('gamepad disconnect stops the stream', async () => {
  const { server, timers, stream } = await setup();
  let pads = [{ connected: true, axes: [0, -0.8], buttons: [] }];
  const gp = new GamepadController(stream, { getGamepads: () => pads, timers, pollMs: 50 });
  gp.start();
  timers.tick(200);
  assert.equal(stream.active, true);
  pads = [];
  timers.tick(100);
  assert.equal(stream.active, false);
  assert.deepEqual(server.messages.at(-1), { type: 'stop' });
  const n = server.messages.length;
  timers.tick(1000);
  assert.equal(server.messages.length, n);
});

test('gamepad in wpilib mode forwards raw axes and buttons', async () => {
  const { server, timers, stream } = await setup();
  stream.setMode('wpilib');
  const pads = [{ connected: true, axes: [0.1, 0.2], buttons: [{ pressed: true }, { pressed: false }] }];
  const gp = new GamepadController(stream, { getGamepads: () => pads, timers, pollMs: 50 });
  gp.start();
  timers.tick(100);
  assert.deepEqual(server.messages[0], { type: 'joy', axes: [0.1, 0.2], buttons: [1, 0] });
});

test('sticksToJog: deadzone and sign', () => {
  assert.deepEqual(sticksToJog([0.05, 0.05]), { vx: -0, omega: -0 });
  const r = sticksToJog([-1, -1]);
  assert.ok(r.vx > 0 && r.omega > 0); // forward, turn left
});

test('camera: no-camera state on stream failure, live on load', () => {
  const img = {};
  const states = [];
  const w = watchCamera(img, (s) => states.push(s));
  assert.equal(img.src, '/camera.mjpg');
  img.onerror();
  assert.equal(w.state, 'no-camera');
  w.retry();
  img.onload();
  assert.deepEqual(states, ['loading', 'no-camera', 'loading', 'live']);
});
