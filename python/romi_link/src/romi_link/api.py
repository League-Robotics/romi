"""Interfaces of the link client (spec 3.4, 3.5, 14.2).

CONTRACT FILE (sprint 001, ticket 001). Frozen.

Threading model (DECIDED): a ``LinkClient`` runs its own I/O thread. ``send_*``
methods may be called from any thread and return immediately. Callbacks are
invoked on the client's I/O thread and must not block. ``concurrent.futures``
futures are used for acknowledgements so that ROS nodes (threads), asyncio
(``asyncio.wrap_future``) and tests can all wait on them.

Reliability (spec 14.2): ``send_seg`` and the other non-JOG commands are sent
stop-and-wait and resent with the same seq until acknowledged; the future
resolves with the ``Ack`` (status OK, or a rejection such as QUEUE_FULL that the
caller handles). ``send_jog`` is fire-and-forget (a stream, never resent) and
returns None.

Entry point (ticket 007 provides it in ``romi_link/client.py``)::

    create_link_client(config: LinkConfig,
                       transports: Optional[Dict[str, MessageTransport]] = None
                       ) -> LinkClient

``transports`` maps ``"usb"``/``"uart"`` to message transports; when omitted
the client builds a ``SerialMessageTransport`` for each configured port.
"""
from __future__ import annotations

from concurrent.futures import Future
from dataclasses import dataclass
from typing import Callable, List, Optional, Protocol, Union, runtime_checkable

from romi_proto.messages import (
    Config, Frame, Jog, Message, Seg, TextLine,
)
from romi_link.telemetry import (
    Ack, DeviceAnnounce, FastTelemetry, LinkStatus, SegDone, SlowTelemetry,
)

__all__ = ["LinkConfig", "MessageTransport", "LinkClient", "Incoming"]

Incoming = Union[Frame, TextLine]


@dataclass
class LinkConfig:
    """Settings of the link client. Motion limits sent in CONFIG use wire units."""

    mode: str = "auto"                  # "usb", "uart" or "auto" (spec 3.4)
    usb_port: str = "/dev/ttyACM0"      # device path (or pty path in simulation)
    uart_port: str = "/dev/ttyAMA0"
    usb_baud: int = 115200              # never 1200
    uart_baud: int = 250000
    # CONFIG fields (spec 14.3)
    wheel_accel: int = 1000             # mm/s^2   (starting value, spec 15.4)
    track_width: int = 141000           # micrometres (Romi chassis ~141 mm)
    count_len: int = 152716             # nm per count (70 mm wheel, 1440 counts/rev; starting value)
    tlm_period: int = 20                # ms
    timeout_margin: int = 25            # percent
    # Discovery / liveness
    hello_timeout_s: float = 0.5        # wait for DEVICE: after HELLO
    retry_backoff_s: float = 1.0        # initial retry delay; grows to 5 s
    dead_link_periods: int = 10         # no telemetry for N periods => rediscover


@runtime_checkable
class MessageTransport(Protocol):
    """Message-level view of ONE serial port, so the client logic can be tested
    before the codec exists. ``SerialMessageTransport`` (ticket 007) implements
    it over pyserial and the ``romi_proto`` codec; tests use a scripted fake."""

    name: str                           # "usb" or "uart"

    def open(self) -> None: ...

    def close(self) -> None: ...

    @property
    def is_open(self) -> bool: ...

    def send_text(self, line: str) -> None:
        """Send a text line (``HELLO``); the transport appends ``\\n``."""

    def send_frame(self, message: Message, seq: int) -> None:
        """Encode and send one command frame."""

    def poll(self, timeout: float) -> List[Incoming]:
        """Wait up to ``timeout`` seconds for input; return everything decoded
        so far (possibly empty). Corrupt frames are dropped by the transport,
        which counts them (``crc_errors``)."""

    @property
    def crc_errors(self) -> int: ...


@runtime_checkable
class LinkClient(Protocol):
    """What ``romi_base`` (and the provisioning CLI) use."""

    # Callbacks, set by the user. Invoked on the I/O thread; None = ignore.
    on_fast: Optional[Callable[[FastTelemetry], None]]
    on_slow: Optional[Callable[[SlowTelemetry], None]]
    on_seg_done: Optional[Callable[[SegDone], None]]
    on_status: Optional[Callable[[LinkStatus], None]]

    def start(self) -> None:
        """Begin discovery and connection in the background."""

    def stop(self) -> None:
        """Close the link and join the I/O thread."""

    @property
    def status(self) -> LinkStatus: ...

    # Motion. The planner produces the message objects.
    def send_jog(self, jog: Jog) -> None: ...

    def send_seg(self, seg: Seg) -> "Future[Ack]": ...

    def send_stop(self) -> "Future[Ack]": ...

    def send_estop(self) -> "Future[Ack]": ...

    def send_estop_clear(self) -> "Future[Ack]": ...

    # Other commands
    def set_leds(self, mask: int, values: int) -> "Future[Ack]": ...

    def set_pose(self, x: int, y: int, yaw: int) -> "Future[Ack]":
        """x, y in 0.1 mm, yaw in 0.01 degree."""

    def set_identity(self, uid: int, name: str) -> "Future[Ack]":
        """Provisioning (UC-020). romi_base must be stopped: it holds the port."""
