// Gamepad API support: sticks -> jogs (or joy messages in wpilib mode).
export const MAX_VX = 0.3;      // m/s at full stick
export const MAX_OMEGA = 1.5;   // rad/s at full stick
export const DEADZONE = 0.12;

export function deadzone(v, dz = DEADZONE) {
  if (Math.abs(v) < dz) return 0;
  return Math.sign(v) * (Math.abs(v) - dz) / (1 - dz);
}

/** Left stick Y (axes[1], up is negative) = forward, stick X (axes[0]) = turn left when negative. */
export function sticksToJog(axes, { maxVx = MAX_VX, maxOmega = MAX_OMEGA } = {}) {
  const fwd = -deadzone(axes[1] || 0);
  const turn = -deadzone(axes[0] || 0);
  return { vx: fwd * maxVx, omega: turn * maxOmega };
}

export class GamepadController {
  constructor(stream, { getGamepads = () => (globalThis.navigator?.getGamepads?.() ?? []), timers = globalThis, pollMs = 50 } = {}) {
    this.stream = stream;
    this.getGamepads = getGamepads;
    this.timers = timers;
    this.pollMs = pollMs;
    this.timer = null;
    this.connected = false;
    this.moving = false;
  }

  start() {
    if (this.timer === null) this.timer = this.timers.setInterval(() => this.poll(), this.pollMs);
  }
  stop() {
    if (this.timer !== null) { this.timers.clearInterval(this.timer); this.timer = null; }
    this.onDisconnect();
  }

  _pad() {
    for (const p of this.getGamepads()) if (p && p.connected !== false) return p;
    return null;
  }

  poll() {
    const pad = this._pad();
    if (!pad) { if (this.connected) this.onDisconnect(); return; }
    this.connected = true;
    if (this.stream.mode === 'wpilib') {
      this.stream.setJoy(Array.from(pad.axes), pad.buttons.map((b) => (b.pressed ? 1 : 0)));
      this.moving = true;
      return;
    }
    const { vx, omega } = sticksToJog(pad.axes);
    if (vx === 0 && omega === 0) {
      if (this.moving) { this.moving = false; this.stream.release(); }
    } else {
      this.moving = true;
      this.stream.set(vx, omega);
    }
  }

  /** Gamepad unplugged (or controller stopped): stop the stream. */
  onDisconnect() {
    const was = this.connected;
    this.connected = false;
    this.moving = false;
    if (was || this.stream.active) this.stream.release();
  }
}
