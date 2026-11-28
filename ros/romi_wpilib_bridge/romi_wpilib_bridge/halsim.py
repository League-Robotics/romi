"""HALSim WebSocket protocol layer of the WPILib bridge (no ROS, no RobotPy).

Everything that can be decided without a robot or a network lives here so it is
unit-tested on the host with recorded HALSim JSON (``test/pure``):

* message encode/decode (one JSON object per text frame:
  ``{"type": ..., "device": ..., "data": {...}}``; keys starting with ``<`` are
  sent by the robot program, ``>`` are sent to it, ``<>`` go both ways);
* the channel mapping between WPILib and the Romi (see
  ``docs/design/spec-addenda/wpilib-mapping.md``);
* the resend policy that turns "a motor output holds until changed" into the
  short-lived ``wheel_cmd`` jogs that ``romi_base`` accepts.

``BridgeCore`` is a plain state machine driven by ``on_text`` (frames from the
program), the ``set_*`` methods (state read from ``romi_base``), and
``pending_messages`` / ``drive_tick`` / ``take_led_change`` (what to send out).
The ROS node (``node.py``) owns the sockets, the clock and the claim.
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

# --- message encode / decode -------------------------------------------------

DEVICE_NONE = ""  # DriverStation and RoboRIO messages carry an empty device


@dataclass(frozen=True)
class Message:
    type: str
    device: str
    data: dict


def decode(text: str) -> Message:
    """Parse one HALSim frame. Raises ValueError on anything malformed."""
    try:
        obj = json.loads(text)
    except (TypeError, ValueError) as exc:
        raise ValueError("not JSON: %s" % exc) from exc
    if not isinstance(obj, dict):
        raise ValueError("HALSim frame is not an object")
    typ, dev, data = obj.get("type"), obj.get("device", ""), obj.get("data")
    if not isinstance(typ, str) or not isinstance(data, dict):
        raise ValueError("HALSim frame needs string 'type' and object 'data'")
    return Message(typ, str(dev), data)


def encode(typ: str, device: str, data: dict) -> str:
    return json.dumps({"type": typ, "device": device, "data": data}, separators=(",", ":"))


# --- configuration -----------------------------------------------------------

@dataclass
class BridgeConfig:
    max_wheel_speed: float = 0.5     # m/s at motor output +-1 (placeholder until measured)
    resend_hz: float = 20.0          # wheel_cmd resend rate while enabled
    expiry_factor: float = 3.0       # wheel_cmd expiry = factor * period
    right_motor_inverted: bool = True  # standard Romi programs call setInverted(True) on the right
    left_pwm: int = 0
    right_pwm: int = 1
    autonomous: bool = False         # mode reported to the program when enabled
    test: bool = False

    @property
    def period_s(self) -> float:
        return 1.0 / self.resend_hz

    @property
    def expiry_ms(self) -> int:
        return max(1, int(round(self.expiry_factor * self.period_s * 1000.0)))


@dataclass(frozen=True)
class DriveAction:
    """What the node should do with ``romi_base`` this tick."""
    kind: str                            # "cmd" or "stop"
    left: float = 0.0                    # m/s
    right: float = 0.0
    expiry_ms: int = 0


# Romi on-board DIO assignment (upstream ROMI_ONBOARD_DIO in romi-robot.ts)
DIO_BUTTON_A, DIO_BUTTON_B, DIO_BUTTON_C = 0, 1, 2
DIO_LED_GREEN, DIO_LED_RED, DIO_LED_YELLOW = 1, 2, 3
# romi_interfaces/Leds bits
LED_BIT_YELLOW, LED_BIT_RED, LED_BIT_GREEN = 0x01, 0x02, 0x04
_LED_DIO_BIT = {DIO_LED_YELLOW: LED_BIT_YELLOW, DIO_LED_RED: LED_BIT_RED, DIO_LED_GREEN: LED_BIT_GREEN}

ENCODER_PERIOD_STOPPED = sys.float_info.max  # what WPILib reports for "not moving"
G = 9.80665
_RAD2DEG = 180.0 / math.pi


def _clamp(x: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return lo if x < lo else hi if x > hi else x


@dataclass
class _Encoder:
    side: str                      # "left" or "right"
    reversed_hw: bool = False      # channels given as (B, A)
    reversed_sw: bool = False      # Encoder.setReverseDirection
    baseline: Optional[int] = None  # raw count when the program registered it
    count: int = 0
    period: float = ENCODER_PERIOD_STOPPED
    last_raw: Optional[int] = None
    last_t: Optional[float] = None


class BridgeCore:
    def __init__(self, config: Optional[BridgeConfig] = None):
        self.cfg = config or BridgeConfig()
        # program side
        self.connected = False
        self._pwm: Dict[int, float] = {}
        self._dio_init: Dict[int, bool] = {}
        self._dio_input: Dict[int, bool] = {}
        self._dio_value: Dict[int, bool] = {}
        self._enc: Dict[str, _Encoder] = {}      # keyed by HALSim encoder device id
        self._enc_pins: Dict[str, List[Optional[int]]] = {}
        self._enc_init: Dict[str, bool] = {}
        # robot side
        self.claim_ok = False
        self.link_ok = False
        self.estop = False
        self.operator_enable = True
        self._raw: Dict[str, Optional[int]] = {"left": None, "right": None}
        self._buttons: Tuple[int, int, int] = (0, 0, 0)
        self._imu_t: Optional[float] = None
        self._angle = [0.0, 0.0, 0.0]
        self._rate = [0.0, 0.0, 0.0]
        self._accel = [0.0, 0.0, 0.0]
        self._have_imu = False
        self._joy: Optional[Tuple[List[float], List[bool]]] = None
        # outbound bookkeeping
        self._sent: Dict[Tuple[str, str], dict] = {}
        self._was_enabled = False
        self._last_cmd_t: Optional[float] = None
        self._led_sent: Optional[int] = None
        self._pending_stop = False

    # ---- state derived from both sides --------------------------------------

    @property
    def enabled(self) -> bool:
        return (self.connected and self.claim_ok and self.link_ok
                and not self.estop and self.operator_enable)

    # ---- program connection -------------------------------------------------

    def on_connect(self) -> None:
        self._reset_program_state()
        self.connected = True

    def on_disconnect(self) -> None:
        self.connected = False
        self._reset_program_state()

    def _reset_program_state(self) -> None:
        self._pwm.clear()
        self._dio_init.clear()
        self._dio_input.clear()
        self._dio_value.clear()
        self._enc.clear()
        self._enc_pins.clear()
        self._enc_init.clear()
        self._sent.clear()
        self._angle = [0.0, 0.0, 0.0]  # gyro angle starts at 0 for each program
        self._led_sent = None

    # ---- frames from the program --------------------------------------------

    def on_text(self, text: str) -> None:
        self.on_message(decode(text))

    def on_message(self, msg: Message) -> None:
        d = msg.data
        if msg.type == "PWM":
            self._on_pwm(msg.device, d)
        elif msg.type == "DIO":
            self._on_dio(msg.device, d)
        elif msg.type == "Encoder":
            self._on_encoder(msg.device, d)
        # Everything else (AI, AO, Relay, Solenoid, CTREPCM, dPWM, Accel/Gyro
        # configuration, ...) is the program's own state dump: ignored.

    @staticmethod
    def _chan(device: str) -> Optional[int]:
        try:
            return int(device)
        except ValueError:
            return None

    def _on_pwm(self, device: str, d: dict) -> None:
        ch = self._chan(device)
        if ch is not None and "<speed" in d and isinstance(d["<speed"], (int, float)):
            self._pwm[ch] = _clamp(float(d["<speed"]))

    def _on_dio(self, device: str, d: dict) -> None:
        ch = self._chan(device)
        if ch is None:
            return
        if "<init" in d:
            self._dio_init[ch] = bool(d["<init"])
        if "<input" in d:
            self._dio_input[ch] = bool(d["<input"])
        if "<>value" in d:
            self._dio_value[ch] = bool(d["<>value"])

    def _on_encoder(self, device: str, d: dict) -> None:
        if "<init" in d:
            self._enc_init[device] = bool(d["<init"])
            if not d["<init"]:
                self._enc.pop(device, None)
        pins = self._enc_pins.setdefault(device, [None, None])
        if "<channel_a" in d:
            pins[0] = d["<channel_a"]
        if "<channel_b" in d:
            pins[1] = d["<channel_b"]
        if self._enc_init.get(device) and device not in self._enc:
            enc = self._encoder_for_pins(pins)
            if enc is not None:
                self._enc[device] = enc
        if "<reverse_direction" in d and device in self._enc:
            self._enc[device].reversed_sw = bool(d["<reverse_direction"])

    @staticmethod
    def _encoder_for_pins(pins: Sequence[Optional[int]]) -> Optional[_Encoder]:
        a, b = pins
        if (a, b) == (4, 5):
            return _Encoder("left")
        if (a, b) == (5, 4):
            return _Encoder("left", reversed_hw=True)
        if (a, b) == (6, 7):
            return _Encoder("right")
        if (a, b) == (7, 6):
            return _Encoder("right", reversed_hw=True)
        return None  # unsupported pin combination: ignored (as upstream does)

    # ---- sensor state from romi_base ----------------------------------------

    def set_link(self, ok: bool, estop: bool) -> None:
        self.link_ok, self.estop = ok, estop

    def set_claim(self, ok: bool) -> None:
        self.claim_ok = ok

    def set_encoders(self, now: float, left_raw: int, right_raw: int) -> None:
        self._raw["left"], self._raw["right"] = left_raw, right_raw
        for enc in self._enc.values():
            raw = self._raw[enc.side]
            if raw is None:
                continue
            if enc.baseline is None:
                enc.baseline = raw
            sign = (-1 if enc.reversed_hw else 1) * (-1 if enc.reversed_sw else 1)
            enc.count = sign * _wrap32(raw - enc.baseline)
            if enc.last_raw is not None and enc.last_t is not None:
                delta = _wrap32(raw - enc.last_raw)
                dt = now - enc.last_t
                if delta != 0 and dt > 0:
                    enc.period = dt / abs(delta)
                    enc.last_raw, enc.last_t = raw, now
                elif now - enc.last_t > 0.25:
                    enc.period = ENCODER_PERIOD_STOPPED
                    enc.last_raw, enc.last_t = raw, now
            else:
                enc.last_raw, enc.last_t = raw, now

    def set_imu(self, now: float, gyro_rad_s: Sequence[float], accel_m_s2: Sequence[float]) -> None:
        """Gyro and accelerometer in ROS convention (rad/s, m/s^2).

        Axis mapping follows upstream (romi-gyro.ts / romi-accelerometer.ts):
        gyro Y and Z negated (WPILib yaw is clockwise positive), accel X
        negated; outputs in deg/s and g.
        """
        rate = [gyro_rad_s[0] * _RAD2DEG, -gyro_rad_s[1] * _RAD2DEG, -gyro_rad_s[2] * _RAD2DEG]
        if self._imu_t is not None and now > self._imu_t:
            dt = min(now - self._imu_t, 0.5)
            for i in range(3):
                self._angle[i] += rate[i] * dt
        self._imu_t = now
        self._rate = rate
        self._accel = [-accel_m_s2[0] / G, accel_m_s2[1] / G, accel_m_s2[2] / G]
        self._have_imu = True

    def set_buttons(self, a: int, b: int, c: int) -> None:
        self._buttons = (1 if a else 0, 1 if b else 0, 1 if c else 0)

    def set_joy(self, axes: Sequence[float], buttons: Sequence[int]) -> None:
        self._joy = ([float(x) for x in axes], [bool(x) for x in buttons])

    # ---- frames to the program ----------------------------------------------

    def pending_messages(self) -> List[str]:
        """HALSim frames for state that changed since the last call."""
        if not self.connected:
            return []
        out: List[str] = []

        def emit(typ: str, dev: str, data: dict) -> None:
            if self._sent.get((typ, dev)) != data:
                self._sent[(typ, dev)] = dict(data)
                out.append(encode(typ, dev, data))

        en = self.enabled
        emit("DriverStation", DEVICE_NONE, {
            ">enabled": en, ">autonomous": bool(self.cfg.autonomous and en),
            ">test": bool(self.cfg.test and en), ">estop": self.estop,
            ">fms": False, ">ds": True, ">new_data": True})
        for dev, enc in self._enc.items():
            if enc.baseline is not None:
                emit("Encoder", dev, {">count": enc.count, ">period": enc.period})
        if self._have_imu:
            emit("Gyro", "RomiGyro", {
                ">rate_x": self._rate[0], ">rate_y": self._rate[1], ">rate_z": self._rate[2],
                ">angle_x": self._angle[0], ">angle_y": self._angle[1], ">angle_z": self._angle[2]})
            emit("Accel", "BuiltInAccel", {">x": self._accel[0], ">y": self._accel[1], ">z": self._accel[2]})
        for ch, idx in ((DIO_BUTTON_A, 0), (DIO_BUTTON_B, 1), (DIO_BUTTON_C, 2)):
            if self._dio_init.get(ch) and self._dio_input.get(ch, True):
                emit("DIO", str(ch), {"<>value": bool(self._buttons[idx])})
        if self._joy is not None:
            emit("Joystick", "0", {">axes": self._joy[0], ">buttons": self._joy[1], ">povs": []})
        return out

    # ---- commands to romi_base ----------------------------------------------

    def wheel_speeds(self) -> Tuple[float, float]:
        """Current motor outputs mapped to wheel speeds in m/s."""
        left = self._pwm.get(self.cfg.left_pwm, 0.0)
        right = self._pwm.get(self.cfg.right_pwm, 0.0)
        if self.cfg.right_motor_inverted:
            right = -right
        return left * self.cfg.max_wheel_speed, right * self.cfg.max_wheel_speed

    def drive_tick(self, now: float) -> Optional[DriveAction]:
        """Call at about ``resend_hz``. Returns the command to resend while
        enabled, a single ``stop`` when enabled turns off, else ``None``."""
        en = self.enabled
        if self._was_enabled and not en:
            self._was_enabled = False
            self._last_cmd_t = None
            self._pwm.clear()  # outputs do not carry over a disable
            return DriveAction("stop")
        self._was_enabled = en
        if not en:
            return None
        if self._last_cmd_t is not None and now - self._last_cmd_t < self.cfg.period_s * 0.5:
            return None
        self._last_cmd_t = now
        left, right = self.wheel_speeds()
        return DriveAction("cmd", left, right, self.cfg.expiry_ms)

    def take_led_change(self) -> Optional[Tuple[int, int]]:
        """``(mask, values)`` for ``romi_interfaces/Leds`` when the program
        changed an LED output, else ``None``. LEDs are DIO 1 green, 2 red,
        3 yellow, active high, and only while configured as outputs."""
        values = 0
        known = 0
        for ch, bit in _LED_DIO_BIT.items():
            if self._dio_init.get(ch) and not self._dio_input.get(ch, True):
                known |= bit
                if self._dio_value.get(ch, True):
                    values |= bit
        if not self.connected:
            return None
        state = (known << 8) | values
        if state == self._led_sent or known == 0:
            return None
        self._led_sent = state
        return known, values

    def leds_off(self) -> Tuple[int, int]:
        """Mask/values that switch off every LED the program had turned on."""
        self._led_sent = None
        return LED_BIT_YELLOW | LED_BIT_RED | LED_BIT_GREEN, 0


def _wrap32(x: int) -> int:
    x &= 0xFFFFFFFF
    return x - (1 << 32) if x & 0x80000000 else x
