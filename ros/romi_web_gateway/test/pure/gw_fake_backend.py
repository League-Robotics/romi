"""A fake Backend for tests of the aiohttp app without ROS."""
import asyncio

from romi_web_gateway.backend import Backend, Unavailable


class FakeBackend(Backend):
    def __init__(self):
        self.status = {"link": 3, "port": "usb", "device_name": "robot-1", "device_uid": "0000abcd",
                       "estop": False, "claimed": False, "claim_owner": "", "flags": 0, "lost_frames": 0}
        self.odom = {"x": 0.12, "y": 0.0, "yaw": 0.01, "vx": 0.2, "omega": 0.0}
        self.battery = 7.31
        self.drives, self.joys, self.calls = [], [], []
        self.holder = None            # (owner, token) of the current lease
        self.refuse_claims = False
        self.down = False
        self.move_result = {"reason": 0, "message": "", "distance": 0.5, "rotation": 0.0}
        self.move_delay = 0.0
        self._bump = None

    def snapshot(self):
        return self.status, self.odom, self.battery

    def set_bump_listener(self, cb):
        self._bump = cb

    def emit_bump(self, kind=0, count=1, peak=10):
        self._bump({"kind": kind, "count": count, "peak": peak})

    def publish_drive(self, drive):
        self.drives.append(dict(drive))

    def publish_joy(self, joy):
        self.joys.append(dict(joy))

    async def claim(self, req):
        if self.down:
            raise Unavailable("down")
        self.calls.append(("claim", dict(req)))
        if self.refuse_claims or (self.holder and self.holder[1] != req["token"]):
            return {"granted": False, "token": "", "lease_expires": 0.0,
                    "holder": self.holder[0] if self.holder else "other", "message": "held"}
        tok = req["token"] or "tok-%d" % len(self.calls)
        self.holder = (req["owner"], tok)
        self.status["claimed"], self.status["claim_owner"] = True, req["owner"]
        return {"granted": True, "token": tok, "lease_expires": 100.0, "holder": req["owner"], "message": ""}

    async def release(self, token):
        self.calls.append(("release", token))
        if self.holder and self.holder[1] == token:
            self.holder = None
            self.status["claimed"], self.status["claim_owner"] = False, ""
            return {"success": True, "message": ""}
        return {"success": False, "message": "bad token"}

    async def trigger(self, name):
        if self.down:
            raise Unavailable("down")
        self.calls.append((name,))
        if name == "estop":
            self.status["estop"] = True
        if name == "estop_clear":
            self.status["estop"] = False
        return {"success": True, "message": ""}

    async def move(self, goal):
        self.calls.append(("move", dict(goal)))
        await asyncio.sleep(self.move_delay)
        return dict(self.move_result)

    async def go_to(self, goal):
        self.calls.append(("go_to", dict(goal)))
        return {"reason": 0, "message": "", "x": goal["x"], "y": goal["y"], "yaw": 0.0}

    def names(self):
        return [c[0] for c in self.calls]
