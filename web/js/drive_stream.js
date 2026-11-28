// Streams jog (or joy) messages at a fixed rate while a control is held.
// Release sends `stop`. No automatic resume: after stop()/close the caller must
// call set() again.
export const DEFAULT_RATE_HZ = 15;

export class DriveStream {
  constructor(conn, { rateHz = DEFAULT_RATE_HZ, mode = 'direct', timers = globalThis } = {}) {
    this.conn = conn;
    this.rateHz = rateHz;
    this.mode = mode;            // 'direct' (jog) | 'wpilib' (joy)
    this.timers = timers;
    this.timer = null;
    this.vx = 0; this.omega = 0;
    this.axes = []; this.buttons = [];
    // about three periods, within the gateway's 20..1000 range
    this.expiryMs = Math.max(20, Math.min(1000, Math.round(3000 / rateHz)));
  }

  get active() { return this.timer !== null; }

  setMode(mode) {
    if (mode === this.mode) return;
    this.release();
    this.mode = mode;
  }

  /** Update the held command (direct mode) and start streaming if needed. */
  set(vx, omega) {
    this.vx = vx; this.omega = omega;
    if (this.mode !== 'direct') return;
    this._start();
  }

  /** Update the joystick state (wpilib mode) and start streaming if needed. */
  setJoy(axes, buttons) {
    this.axes = axes; this.buttons = buttons;
    if (this.mode !== 'wpilib') return;
    this._start();
  }

  _start() {
    if (this.timer !== null) return;
    this._tick();
    this.timer = this.timers.setInterval(() => this._tick(), 1000 / this.rateHz);
  }

  _tick() {
    if (this.mode === 'direct') {
      this.conn.send({ type: 'jog', vx: this.vx, omega: this.omega, expiry_ms: this.expiryMs });
    } else {
      this.conn.send({ type: 'joy', axes: this.axes, buttons: this.buttons });
    }
  }

  _halt() {
    const was = this.timer !== null;
    if (was) { this.timers.clearInterval(this.timer); this.timer = null; }
    this.vx = 0; this.omega = 0;
    return was;
  }

  /** Control released: stop the stream and tell the robot to stop. */
  release() {
    const was = this._halt();
    if (was && this.mode === 'direct') this.conn.send({ type: 'stop' });
    if (was && this.mode === 'wpilib') this.conn.send({ type: 'joy', axes: this.axes.map(() => 0), buttons: this.buttons.map(() => 0) });
  }

  /** Socket closed or page unloading: cancel without sending (nothing to send to). */
  abort() { this._halt(); }
}
