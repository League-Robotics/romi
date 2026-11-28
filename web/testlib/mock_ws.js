// In-process mock WebSocket server: FakeServer.WebSocket is a drop-in for the
// browser WebSocket class; the server records every frame a client sends.
export class FakeServer {
  constructor() {
    this.sockets = [];
    const server = this;
    this.WebSocket = class FakeWebSocket {
      constructor(url) {
        this.url = url; this.readyState = 0; this.sent = [];
        server.sockets.push(this);
        queueMicrotask(() => { this.readyState = 1; this.onopen?.(); });
      }
      send(data) { this.sent.push(JSON.parse(data)); }
      close() { if (this.readyState === 3) return; this.readyState = 3; this.onclose?.(); }
    };
  }
  get last() { return this.sockets[this.sockets.length - 1]; }
  get messages() { return this.sockets.flatMap((s) => s.sent); }
  push(socket, obj) { socket.onmessage?.({ data: JSON.stringify(obj) }); }
  dropAll() { for (const s of this.sockets) if (s.readyState === 1) { s.readyState = 3; s.onclose?.(); } }
}

/** Manual timers: tick(ms) advances virtual time and fires due intervals. */
export class FakeTimers {
  constructor() { this.now = 0; this.items = new Map(); this.next = 1; }
  setInterval(fn, ms) { const id = this.next++; this.items.set(id, { fn, ms, due: this.now + ms }); return id; }
  clearInterval(id) { this.items.delete(id); }
  tick(ms) {
    const end = this.now + ms;
    for (;;) {
      let best = null;
      for (const [id, it] of this.items) if (it.due <= end && (!best || it.due < best[1].due)) best = [id, it];
      if (!best) break;
      this.now = best[1].due; best[1].due += best[1].ms; best[1].fn();
    }
    this.now = end;
  }
}

export const tick = () => new Promise((r) => setTimeout(r, 0));
