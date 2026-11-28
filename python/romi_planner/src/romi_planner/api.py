"""Interface of the motion planner (spec 4, 5; UC-001..UC-008).

CONTRACT FILE (sprint 001, ticket 001). Frozen.

Units on this API are explicit in the field names: millimetres, mm/s,
radians, rad/s, milliseconds. ``romi_base`` converts from the SI units of the
ROS interfaces. Outputs are ``romi_proto.messages`` objects in WIRE units.

The planner is a pure state machine. It never reads a clock: ``update``
receives the host monotonic time ``now`` (seconds) with each telemetry frame.
A motion request's timeout starts counting at the first ``update`` after the
``submit``.

Usage by ``romi_base``::

    planner = create_planner(limits)           # romi_planner.planner (ticket 006)
    planner.submit(MoveX(distance_mm=500, rotation_rad=0, cruise_mm_s=200,
                         timeout_ms=10000))   # may raise LimitError
    out = planner.update(fast_telemetry, now)  # on every TLM_FAST
    for cmd in out.commands:                   # Jog, Seg, Stop, Estop
        fut = link.send_seg(cmd) ...           # on a non-OK Ack call
                                               # planner.on_rejected(cmd, status);
                                               # on an OK Ack call planner.on_acked(cmd)
    link.on_seg_done -> planner.on_seg_done(done)
    if out.finished is not None: complete the action with out.finished

``stop`` and ``estop`` requests are immediate: after ``submit(Stop())`` the
very next ``update`` emits the Stop/Estop message first and finishes the
active request (Reason.STOP / Reason.ESTOP).
"""
from __future__ import annotations

import enum
from dataclasses import dataclass, field
from typing import List, Optional, Protocol, Union, runtime_checkable

from romi_link.telemetry import FastTelemetry, SegDone
from romi_proto.messages import Command


class Reason(str, enum.Enum):
    """Why a request finished. Numeric values match the ROS action results
    (``romi_interfaces`` ``REASON_*`` constants)."""

    DONE = "done"            # 0: reached its distance / heading / point
    STOP = "stop"            # 1: ended by a stop request
    TIMEOUT = "timeout"      # 2: ran out of time (planner or 32U4 timeout)
    ESTOP = "estop"          # 3: emergency stop
    ABORTED = "aborted"      # 4: replaced by another request, or link lost
    REJECTED = "rejected"    # 5: refused before anything was sent (limits, claim)

    @property
    def code(self) -> int:
        return _REASON_CODES[self]


_REASON_CODES = {
    Reason.DONE: 0, Reason.STOP: 1, Reason.TIMEOUT: 2,
    Reason.ESTOP: 3, Reason.ABORTED: 4, Reason.REJECTED: 5,
}


class LimitError(ValueError):
    """Raised by ``submit`` when a request exceeds the limits (nothing emitted)."""


@dataclass(frozen=True)
class Limits:
    """Body and yaw limits checked before anything is sent (spec 4)."""

    track_width_mm: float = 141.0
    max_wheel_speed_mm_s: float = 500.0   # placeholder until measured (spec 3.8)
    max_v_mm_s: float = 400.0             # body forward speed
    max_omega_rad_s: float = 4.0          # yaw rate
    max_accel_mm_s2: float = 1000.0       # body linear; also CONFIG wheel_accel
    max_alpha_rad_s2: float = 10.0        # yaw acceleration
    queue_depth: int = 8                  # 32U4 segment queue (spec 5.5, provisional)


# --- requests ------------------------------------------------------------------
# ``replace`` False = chain after what is queued (velocities join, spec 4);
# True = replace the queue and proceed from the current velocity.


@dataclass(frozen=True)
class MoveV:
    """move_v: body velocity for a bounded time. Becomes a JOG."""
    v_x_mm_s: float
    omega_rad_s: float
    duration_ms: int


@dataclass(frozen=True)
class WheelsV:
    """wheels_v: wheel velocities for a bounded time. Becomes a JOG."""
    left_mm_s: float
    right_mm_s: float
    duration_ms: int


@dataclass(frozen=True)
class MoveX:
    """move_x: body displacement (along the heading) and heading change.
    ``cruise_mm_s`` is the peak WHEEL speed of the profile."""
    distance_mm: float
    rotation_rad: float            # counter-clockwise positive
    cruise_mm_s: float
    timeout_ms: int
    replace: bool = False


@dataclass(frozen=True)
class WheelsX:
    """wheels_x: per-wheel travel. ``cruise_mm_s`` is the peak wheel speed."""
    left_mm: float
    right_mm: float
    cruise_mm_s: float
    timeout_ms: int
    replace: bool = False


@dataclass(frozen=True)
class GoToR:
    """go_to_r: target point in the ROBOT frame (x forward, y left)."""
    x_mm: float
    y_mm: float
    speed_mm_s: float
    arrive_mm: float               # arrival tolerance
    timeout_ms: int
    replace: bool = False


@dataclass(frozen=True)
class GoToW:
    """go_to_w: target point in the WORLD frame (the odometry frame)."""
    x_mm: float
    y_mm: float
    speed_mm_s: float
    arrive_mm: float
    timeout_ms: int
    replace: bool = False


@dataclass(frozen=True)
class Stop:
    """Ramp to zero now; not queued behind the current motion."""


@dataclass(frozen=True)
class EStop:
    """Emergency stop: zero output, clear the queue, latch."""


Request = Union[MoveV, WheelsV, MoveX, WheelsX, GoToR, GoToW, Stop, EStop]


@dataclass
class PlannerOutput:
    """Result of one ``update``."""

    commands: List[Command] = field(default_factory=list)  # send in order
    finished: Optional[Reason] = None   # set once, when the active request ends
    message: str = ""                   # human-readable detail for the result


@runtime_checkable
class Planner(Protocol):
    def submit(self, request: Request) -> None:
        """Accept a request. Raises ``LimitError`` if it exceeds the limits."""

    def update(self, telemetry: FastTelemetry, now: float) -> PlannerOutput:
        """Advance on a TLM_FAST frame; ``now`` is host monotonic seconds."""

    def on_seg_done(self, done: SegDone) -> None:
        """A SEG_DONE report (or an inferred one) arrived."""

    def on_acked(self, command: Command) -> None:
        """The 32U4 acknowledged ``command`` (a Seg) with OK, so it is in the
        robot's queue. Additive (ticket 006 reopened): until this call the
        planner never treats the segment as finished by queue-depth inference."""

    def on_rejected(self, command: Command, status: int) -> None:
        """The 32U4 rejected ``command`` with a non-OK Status (for example
        QUEUE_FULL): the planner re-emits it later or fails the request."""

    @property
    def busy(self) -> bool:
        """True while a request is active."""
