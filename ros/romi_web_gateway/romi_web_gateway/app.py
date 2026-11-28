"""aiohttp application: static pages, /ws/drive, /api/*, /camera.mjpg.
Talks to ROS only through a Backend (see backend.py)."""
from __future__ import annotations

import asyncio
import json
import logging
import os
import time
from typing import Any, Dict, Optional

import aiohttp
from aiohttp import web

from . import translate as tr
from .backend import Backend, Timeout, Unavailable

log = logging.getLogger("romi_web_gateway")

HTTP_KEY = web.AppKey("http", aiohttp.ClientSession)
WATCHDOG_KEY = web.AppKey("watchdog", asyncio.Future)

STATE_PERIOD_S = 0.1
WATCHDOG_PERIOD_S = 0.05
ERROR_REPEAT_S = 0.5  # the same error code is sent to a socket at most this often


class Session:
    def __init__(self, ws: web.WebSocketResponse):
        self.ws = ws
        self.last_error: Dict[str, float] = {}

    async def send(self, obj: Dict[str, Any]) -> None:
        if not self.ws.closed:
            try:
                await self.ws.send_str(json.dumps(obj))
            except (ConnectionError, RuntimeError):
                pass

    async def error(self, code: str, message: str) -> None:
        now = time.monotonic()
        if now - self.last_error.get(code, -1e9) < ERROR_REPEAT_S:
            return
        self.last_error[code] = now
        await self.send(tr.error_frame(code, message))


class Gateway:
    def __init__(self, backend: Backend, *, web_root: str = "", camera_url: str = "",
                 max_expiry_ms: int = 1000, claim_lease_s: float = 3.0):
        self.backend = backend
        self.web_root = web_root
        self.camera_url = camera_url
        self.max_expiry_ms = max_expiry_ms
        self.claim_lease_s = claim_lease_s
        self.sessions: set = set()
        self.driver: Optional[Session] = None
        self.token = ""               # gateway's own claim token, "" if none
        self.token_renewed = 0.0
        self.last_jog = 0.0
        self.last_expiry_ms = 0
        self._cleanups: set = set()
        self._lock = asyncio.Lock()   # serialises claim / driver-role changes
        self._bump_loop: Optional[asyncio.AbstractEventLoop] = None

    # ------------------------------------------------------------ driver/claim

    async def _ensure_claim(self) -> Optional[Dict[str, Any]]:
        """Claim or renew the gateway's lease. Returns None on success, else
        the (refused) response."""
        now = time.monotonic()
        if self.token and now - self.token_renewed < self.claim_lease_s / 3.0:
            return None
        res = await self.backend.claim({"owner": "gateway", "lease_s": self.claim_lease_s,
                                        "token": self.token})
        if not res.get("granted"):
            self.token = ""
            return res
        self.token = res["token"]
        self.token_renewed = now
        return None

    async def _release_driver(self, send_stop: bool) -> None:
        """Drop the driver role and the gateway's claim; optionally call /romi/stop."""
        self.driver = None
        token, self.token = self.token, ""
        if send_stop:
            try:
                await self.backend.trigger("stop")
            except (Unavailable, Timeout) as e:
                log.warning("stop on driver release failed: %s", e)
        if token:
            try:
                await self.backend.release(token)
            except (Unavailable, Timeout) as e:
                log.warning("release failed: %s", e)

    async def _jog(self, s: Session, msg: Dict[str, Any]) -> None:
        async with self._lock:
            if self.driver is not None and self.driver is not s:
                await s.error("not_driver", "another socket is driving")
                return
            drive = tr.jog_to_drive(msg, "", self.max_expiry_ms)
            status, _, _ = self.backend.snapshot()
            if status is None or status.get("link") != tr.LINK_CONNECTED:
                await s.error("not_connected", "link to the robot is down")
                return
            if status.get("estop"):
                await s.error("estopped", "robot is emergency-stopped")
                return
            token = msg.get("token")
            if token:
                if not isinstance(token, str):
                    raise tr.BadMessage("token must be a string")
                drive["claim_token"] = token
            else:
                refused = await self._ensure_claim()
                if refused is not None:
                    await s.error("claim_refused", refused.get("message") or
                                  ("robot held by %s" % refused.get("holder", "?")))
                    if self.driver is s:
                        self.driver = None
                    return
                drive["claim_token"] = self.token
            self.driver = s
            self.last_jog = time.monotonic()
            self.last_expiry_ms = drive["expiry_ms"]
            self.backend.publish_drive(drive)

    async def _dispatch(self, s: Session, msg: Dict[str, Any]) -> None:
        kind = msg["type"]
        if kind == "jog":
            await self._jog(s, msg)
        elif kind == "joy":
            self.backend.publish_joy(tr.joy_to_msg(msg))
        elif kind in ("stop", "estop", "estop_clear"):
            res = await self.backend.trigger(kind)
            if not res.get("success", True):
                await s.error("bad_message", res.get("message") or kind + " refused")
        elif kind == "release":
            async with self._lock:
                if self.driver is s:
                    await self._release_driver(send_stop=False)
        else:
            raise tr.BadMessage("unknown message type %r" % kind)

    async def _socket_closed(self, s: Session) -> None:
        self.sessions.discard(s)
        async with self._lock:
            if self.driver is s:
                await self._release_driver(send_stop=True)

    async def watchdog(self) -> None:
        """Drop the driver when its jogs stop arriving (2 x expiry, min 400 ms)."""
        while True:
            await asyncio.sleep(WATCHDOG_PERIOD_S)
            if self.driver is None:
                continue
            async with self._lock:
                if self.driver is None:
                    continue
                if time.monotonic() - self.last_jog > tr.watchdog_timeout_s(self.last_expiry_ms):
                    await self._release_driver(send_stop=True)

    # --------------------------------------------------------------- state

    def state(self, driver: bool = False) -> Dict[str, Any]:
        status, odom, batt = self.backend.snapshot()
        return tr.build_state(status, odom, batt, driver, time.time())

    def _on_bump(self, bump: Dict[str, Any]) -> None:
        frame = tr.bump_frame(bump)
        for s in list(self.sessions):
            asyncio.ensure_future(s.send(frame))

    # ----------------------------------------------------------- websocket

    async def ws_drive(self, request: web.Request) -> web.StreamResponse:
        ws = web.WebSocketResponse(heartbeat=5.0)
        await ws.prepare(request)
        s = Session(ws)
        self.sessions.add(s)
        await s.send(tr.hello(self.max_expiry_ms, bool(self.camera_url)))

        async def pump() -> None:
            while not ws.closed:
                await s.send(self.state(driver=self.driver is s))
                await asyncio.sleep(STATE_PERIOD_S)

        pump_task = asyncio.ensure_future(pump())
        try:
            async for m in ws:
                if m.type != aiohttp.WSMsgType.TEXT:
                    continue
                try:
                    await self._dispatch(s, tr.parse_client_message(m.data))
                except tr.BadMessage as e:
                    await s.error("bad_message", str(e))
                except Unavailable as e:
                    await s.error("not_connected", str(e))
                except Timeout as e:
                    await s.error("not_connected", str(e))
        finally:
            pump_task.cancel()
            # The handler task may itself be cancelled when the client drops
            # the TCP connection; the stop/release must still complete.
            cleanup = asyncio.ensure_future(self._socket_closed(s))
            self._cleanups.add(cleanup)
            cleanup.add_done_callback(self._cleanups.discard)
            await asyncio.shield(cleanup)
        return ws

    # ---------------------------------------------------------------- HTTP

    @staticmethod
    def _json(obj: Dict[str, Any], status: int = 200) -> web.Response:
        return web.json_response(obj, status=status)

    @staticmethod
    def _err(status: int, code: str, message: str) -> web.Response:
        return web.json_response(tr.error_body(code, message), status=status)

    @web.middleware
    async def _errors(self, request: web.Request, handler):
        try:
            return await handler(request)
        except tr.BadMessage as e:
            return self._err(400, "bad_request", str(e))
        except Unavailable as e:
            return self._err(503, "unavailable", str(e))
        except Timeout as e:
            return self._err(504, "timeout", str(e))

    async def _body(self, request: web.Request, required: bool = False) -> Dict[str, Any]:
        if not request.can_read_body:
            if required:
                raise tr.BadMessage("JSON body required")
            return {}
        try:
            body = await request.json()
        except ValueError:
            raise tr.BadMessage("body is not valid JSON")
        if not isinstance(body, dict):
            raise tr.BadMessage("body must be a JSON object")
        return body

    async def api_state(self, request: web.Request) -> web.Response:
        return self._json(self.state(driver=False))

    async def api_claim(self, request: web.Request) -> web.Response:
        req = tr.claim_request(await self._body(request), self.claim_lease_s)
        res = tr.claim_response(await self.backend.claim(req))
        return self._json(res, 200 if res["granted"] else 409)

    async def api_release(self, request: web.Request) -> web.Response:
        body = await self._body(request)
        res = await self.backend.release(tr.claim_request(body, 0)["token"])
        return self._json(tr.trigger_response(res))

    async def _with_claim(self, token: str, call):
        """Run call(token). Without a client token use the gateway's own lease,
        or claim for the duration of the request."""
        if token:
            return await call(token)
        if self.token:
            return await call(self.token)
        res = await self.backend.claim({"owner": "gateway-http", "lease_s": self.claim_lease_s,
                                        "token": ""})
        if not res.get("granted"):
            return self._err(409, "claim_refused", res.get("message") or
                             "robot held by %s" % res.get("holder", "?"))
        tok = res["token"]
        renew = asyncio.ensure_future(self._renew(tok))
        try:
            return await call(tok)
        finally:
            renew.cancel()
            try:
                await self.backend.release(tok)
            except (Unavailable, Timeout):
                pass

    async def _renew(self, tok: str) -> None:
        while True:
            await asyncio.sleep(self.claim_lease_s / 3.0)
            try:
                await self.backend.claim({"owner": "gateway-http", "lease_s": self.claim_lease_s,
                                          "token": tok})
            except (Unavailable, Timeout):
                pass

    async def api_move(self, request: web.Request) -> web.Response:
        body = await self._body(request)
        tr.move_goal(body, "")  # validate before claiming

        async def run(token: str) -> web.Response:
            return self._json(tr.move_result(await self.backend.move(tr.move_goal(body, token))))
        return await self._with_claim(tr._str(body, "token"), run)

    async def api_go_to(self, request: web.Request) -> web.Response:
        body = await self._body(request)
        tr.go_to_goal(body, "")

        async def run(token: str) -> web.Response:
            return self._json(tr.go_to_result(await self.backend.go_to(tr.go_to_goal(body, token))))
        return await self._with_claim(tr._str(body, "token"), run)

    def _trigger(self, name: str):
        async def handler(request: web.Request) -> web.Response:
            return self._json(tr.trigger_response(await self.backend.trigger(name)))
        return handler

    # -------------------------------------------------------------- camera

    async def camera(self, request: web.Request) -> web.StreamResponse:
        def none() -> web.Response:
            return web.Response(status=503, text="no camera", content_type="text/plain")
        if not self.camera_url:
            return none()
        session: aiohttp.ClientSession = request.app[HTTP_KEY]
        try:
            upstream = await session.get(self.camera_url, timeout=aiohttp.ClientTimeout(
                total=None, connect=3, sock_connect=3, sock_read=10))
        except (aiohttp.ClientError, asyncio.TimeoutError, OSError):
            return none()
        try:
            if upstream.status != 200:
                return none()
            resp = web.StreamResponse(status=200, headers={
                "Content-Type": upstream.headers.get("Content-Type", "multipart/x-mixed-replace"),
                "Cache-Control": "no-cache"})
            await resp.prepare(request)
            try:
                async for chunk in upstream.content.iter_any():
                    await resp.write(chunk)
            except (aiohttp.ClientError, asyncio.TimeoutError, ConnectionError):
                pass
            return resp
        finally:
            upstream.release()

    # ----------------------------------------------------------------- app

    async def index(self, request: web.Request) -> web.StreamResponse:
        path = os.path.join(self.web_root, "index.html")
        if not os.path.isfile(path):
            raise web.HTTPNotFound()
        return web.FileResponse(path)

    def make_app(self) -> web.Application:
        app = web.Application(middlewares=[self._errors])
        r = app.router
        r.add_get("/ws/drive", self.ws_drive)
        r.add_get("/api/state", self.api_state)
        r.add_post("/api/claim", self.api_claim)
        r.add_post("/api/release", self.api_release)
        r.add_post("/api/move", self.api_move)
        r.add_post("/api/go_to", self.api_go_to)
        for name in ("stop", "estop", "estop_clear"):
            r.add_post("/api/" + name, self._trigger(name))
        r.add_get("/camera.mjpg", self.camera)
        r.add_get("/", self.index)
        if self.web_root and os.path.isdir(self.web_root):
            r.add_static("/", self.web_root)

        async def on_start(app: web.Application) -> None:
            app[HTTP_KEY] = aiohttp.ClientSession()
            self.backend.set_bump_listener(self._on_bump)
            app[WATCHDOG_KEY] = asyncio.ensure_future(self.watchdog())

        async def on_cleanup(app: web.Application) -> None:
            app[WATCHDOG_KEY].cancel()
            if self.driver is not None:
                await self._release_driver(send_stop=True)
            await app[HTTP_KEY].close()

        app.on_startup.append(on_start)
        app.on_cleanup.append(on_cleanup)
        return app
