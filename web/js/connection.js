// WebSocket link to the gateway (/ws/drive). Reconnect is explicit: the page
// calls connect() again; nothing here ever reconnects or resumes driving.
export class Connection {
  constructor(url, { WebSocketImpl = globalThis.WebSocket } = {}) {
    this.url = url;
    this.WebSocketImpl = WebSocketImpl;
    this.ws = null;
    this.listeners = { open: [], close: [], hello: [], state: [], bump: [], error: [], message: [] };
    this.hello = null;
    this.state = null;
  }

  on(event, fn) { this.listeners[event].push(fn); return this; }
  _emit(event, arg) { for (const fn of this.listeners[event]) fn(arg); }

  get isOpen() { return !!this.ws && this.ws.readyState === 1; }

  connect() {
    if (this.ws && this.ws.readyState <= 1) return;
    const ws = new this.WebSocketImpl(this.url);
    this.ws = ws;
    ws.onopen = () => { if (this.ws === ws) this._emit('open'); };
    ws.onclose = () => { if (this.ws === ws) { this.ws = null; this._emit('close'); } };
    ws.onerror = () => {};
    ws.onmessage = (ev) => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch { return; }
      if (!msg || typeof msg.type !== 'string') return;
      if (msg.type === 'hello') this.hello = msg;
      if (msg.type === 'state') this.state = msg;
      this._emit(msg.type in this.listeners ? msg.type : 'message', msg);
    };
  }

  /** Send one JSON object; returns false (and drops it) if the socket is not open. */
  send(obj) {
    if (!this.isOpen) return false;
    this.ws.send(JSON.stringify(obj));
    return true;
  }

  close() {
    const ws = this.ws;
    if (!ws) return;
    this.ws = null;
    try { ws.close(); } catch { /* ignore */ }
    this._emit('close');
  }
}

export function wsUrl(loc = globalThis.location, path = '/ws/drive') {
  const scheme = loc.protocol === 'https:' ? 'wss:' : 'ws:';
  return `${scheme}//${loc.host}${path}`;
}
