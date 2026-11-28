"""Pure mapping between the gateway's JSON (docs/design/gateway-api.md) and
ROS message dicts (romi_interfaces). No rclpy, no aiohttp: testable on the host.

ROS message dicts use the field names of the .msg/.srv/.action definitions."""
from __future__ import annotations

import json
import math
from typing import Any, Dict, List, Optional

PROTOCOL = 1
EXPIRY_MIN_MS = 20

LINK_NAMES = {0: "no_robot", 1: "discovering", 2: "configuring",
              3: "connected", 4: "config_rejected"}
LINK_CONNECTED = 3

REASON_NAMES = {0: "done", 1: "stop", 2: "timeout", 3: "estop",
                4: "aborted", 5: "rejected"}
REASON_NAMES_INV = {v: k for k, v in REASON_NAMES.items()}
MODE_BODY, MODE_WHEELS = 0, 1
FRAME_ROBOT, FRAME_WORLD = 0, 1


class BadMessage(ValueError):
    """A client message or request body that cannot be honoured."""


def _num(obj: Dict[str, Any], key: str, default: Optional[float] = 0.0) -> float:
    v = obj.get(key, default)
    if v is None and default is not None:
        v = default
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise BadMessage("field %r must be a finite number" % key)
    return float(v)


def _str(obj: Dict[str, Any], key: str) -> str:
    v = obj.get(key, "")
    if v is None:
        return ""
    if not isinstance(v, str):
        raise BadMessage("field %r must be a string" % key)
    return v


def _bool(obj: Dict[str, Any], key: str) -> bool:
    v = obj.get(key, False)
    if not isinstance(v, bool):
        raise BadMessage("field %r must be a boolean" % key)
    return v


# --------------------------------------------------------------- WebSocket in

def parse_client_message(text: str) -> Dict[str, Any]:
    """Parse one /ws/drive text frame; the result has a string 'type'."""
    try:
        msg = json.loads(text)
    except (ValueError, TypeError):
        raise BadMessage("not valid JSON")
    if not isinstance(msg, dict) or not isinstance(msg.get("type"), str):
        raise BadMessage("message must be an object with a string 'type'")
    return msg


def jog_to_expiry_ms(msg: Dict[str, Any], max_expiry_ms: int = 1000) -> int:
    ms = _num(msg, "expiry_ms", None)
    if not (EXPIRY_MIN_MS <= ms <= 1000):
        raise BadMessage("expiry_ms must be between 20 and 1000")
    return int(min(ms, max_expiry_ms))


def jog_to_drive(msg: Dict[str, Any], token: str, max_expiry_ms: int = 1000) -> Dict[str, Any]:
    """`jog` -> DriveCommand dict. `token` is the claim token to use."""
    return {"vx": _num(msg, "vx", None), "omega": _num(msg, "omega", None),
            "expiry_ms": jog_to_expiry_ms(msg, max_expiry_ms), "claim_token": token}


def joy_to_msg(msg: Dict[str, Any]) -> Dict[str, Any]:
    """`joy` -> sensor_msgs/Joy dict (axes clamped to -1..1, buttons to 0/1)."""
    axes, buttons = msg.get("axes"), msg.get("buttons")
    if not isinstance(axes, list) or not isinstance(buttons, list):
        raise BadMessage("joy needs 'axes' and 'buttons' lists")
    out_axes: List[float] = []
    for a in axes:
        if isinstance(a, bool) or not isinstance(a, (int, float)) or not math.isfinite(a):
            raise BadMessage("joy axes must be finite numbers")
        out_axes.append(max(-1.0, min(1.0, float(a))))
    out_buttons: List[int] = []
    for b in buttons:
        if isinstance(b, bool):
            b = int(b)
        if not isinstance(b, (int, float)):
            raise BadMessage("joy buttons must be 0 or 1")
        out_buttons.append(1 if b else 0)
    return {"axes": out_axes, "buttons": out_buttons}


def watchdog_timeout_s(expiry_ms: int) -> float:
    """Silence allowed before the driver is dropped: 2 x expiry, minimum 400 ms."""
    return max(2.0 * expiry_ms / 1000.0, 0.4)


# --------------------------------------------------------------- WebSocket out

def hello(max_expiry_ms: int, camera: bool) -> Dict[str, Any]:
    return {"type": "hello", "protocol": PROTOCOL,
            "expiry_max_ms": max_expiry_ms, "camera": bool(camera)}


def error_frame(code: str, message: str) -> Dict[str, Any]:
    return {"type": "error", "code": code, "message": message}


def error_body(code: str, message: str) -> Dict[str, Any]:
    """HTTP error body."""
    return {"error": code, "message": message}


def bump_frame(bump: Dict[str, Any]) -> Dict[str, Any]:
    kind = "skid" if bump.get("kind") == 1 else "impact"
    return {"type": "bump", "kind": kind, "count": int(bump.get("count", 0)),
            "peak": int(bump.get("peak", 0))}


def build_state(status: Optional[Dict[str, Any]], odom: Optional[Dict[str, Any]],
                battery_v: Optional[float], driver: bool, now: float) -> Dict[str, Any]:
    """Compose the `state` object. `status` is a RomiStatus dict, `odom` is a
    dict with x, y, yaw, vx, omega (already flattened by the ROS side)."""
    st = status or {}
    return {
        "type": "state",
        "link": LINK_NAMES.get(st["link"], "no_robot") if "link" in st else "no_robot",
        "device_name": st.get("device_name") if status else None,
        "estop": bool(st["estop"]) if "estop" in st else None,
        "claimed": bool(st["claimed"]) if "claimed" in st else None,
        "claim_owner": st.get("claim_owner") if status else None,
        "driver": bool(driver),
        "battery_v": battery_v,
        "odom": ({k: odom.get(k) for k in ("x", "y", "yaw", "vx", "omega")}
                 if odom else {"x": None, "y": None, "yaw": None, "vx": None, "omega": None}),
        "t": now,
    }


def yaw_from_quaternion(z: float, w: float, x: float = 0.0, y: float = 0.0) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


# ------------------------------------------------------------------ HTTP in/out

def claim_request(body: Dict[str, Any], default_lease_s: float) -> Dict[str, Any]:
    return {"owner": _str(body, "owner") or "http", "lease_s": _num(body, "lease_s", default_lease_s),
            "token": _str(body, "token")}


def claim_response(res: Dict[str, Any]) -> Dict[str, Any]:
    return {"granted": bool(res.get("granted")), "token": res.get("token", ""),
            "lease_expires": float(res.get("lease_expires", 0.0)),
            "holder": res.get("holder", ""), "message": res.get("message", "")}


def move_goal(body: Dict[str, Any], token: str) -> Dict[str, Any]:
    mode = body.get("mode", "body")
    if mode not in ("body", "wheels"):
        raise BadMessage("mode must be 'body' or 'wheels'")
    return {"mode": MODE_WHEELS if mode == "wheels" else MODE_BODY,
            "replace": _bool(body, "replace"),
            "distance": _num(body, "distance"), "rotation": _num(body, "rotation"),
            "left_distance": _num(body, "left_distance"), "right_distance": _num(body, "right_distance"),
            "cruise": _num(body, "cruise"), "timeout": _num(body, "timeout"),
            "claim_token": token}


def go_to_goal(body: Dict[str, Any], token: str) -> Dict[str, Any]:
    frame = body.get("frame", "robot")
    if frame not in ("robot", "world"):
        raise BadMessage("frame must be 'robot' or 'world'")
    return {"frame": FRAME_WORLD if frame == "world" else FRAME_ROBOT,
            "replace": _bool(body, "replace"),
            "x": _num(body, "x"), "y": _num(body, "y"), "speed": _num(body, "speed"),
            "arrive": _num(body, "arrive"), "timeout": _num(body, "timeout"),
            "claim_token": token}


def move_result(res: Dict[str, Any]) -> Dict[str, Any]:
    return {"reason": REASON_NAMES.get(res.get("reason"), "aborted"),
            "message": res.get("message", ""),
            "distance": float(res.get("distance", 0.0)),
            "rotation": float(res.get("rotation", 0.0))}


def go_to_result(res: Dict[str, Any]) -> Dict[str, Any]:
    return {"reason": REASON_NAMES.get(res.get("reason"), "aborted"),
            "message": res.get("message", ""),
            "x": float(res.get("x", 0.0)), "y": float(res.get("y", 0.0)),
            "yaw": float(res.get("yaw", 0.0))}


def trigger_response(res: Dict[str, Any]) -> Dict[str, Any]:
    return {"success": bool(res.get("success")), "message": res.get("message", "")}
