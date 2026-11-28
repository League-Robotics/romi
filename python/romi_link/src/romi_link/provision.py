"""``romi-provision``: write the device name and UID into the 32U4's EEPROM.

Usage::

    romi-provision --port /dev/ttyACM0 --name robot-1 [--uid 1a2b3c4d]

IMPORTANT: ``romi_base`` must be stopped first. It holds the serial port, and
only one process can talk to the 32U4 at a time (closes the open item in spec
3.5: this tool is what sends ``SET_IDENTITY``; ticket 017 folds that into the
spec).

If ``--uid`` is absent a random non-zero 32-bit UID is generated. After
``SET_IDENTITY`` is acknowledged the tool re-reads the ``DEVICE:`` line with a
fresh ``HELLO`` and confirms that it shows the new name and UID (8 hex digits).
Exit status 0 on a confirmed write, non-zero otherwise.
"""
from __future__ import annotations

import argparse
import secrets
import sys
import time
from typing import Dict, List, Optional

from romi_proto.messages import MAX_NAME, USB_BAUD, UART_BAUD, Status
from romi_link.api import LinkConfig, MessageTransport
from romi_link.client import create_link_client, probe_device
from romi_link.telemetry import LinkState

__all__ = ["main", "provision", "ProvisionError", "random_uid"]

DEFAULT_TIMEOUT_S = 10.0


class ProvisionError(RuntimeError):
    pass


def random_uid() -> int:
    """A random non-zero 32-bit UID."""
    return secrets.randbelow(0xFFFFFFFF) + 1


def _parse_uid(text: str) -> int:
    try:
        uid = int(text, 16)
    except ValueError:
        raise argparse.ArgumentTypeError(f"bad uid {text!r}: expected hex digits")
    if not 0 <= uid <= 0xFFFFFFFF:
        raise argparse.ArgumentTypeError("uid must fit in 32 bits")
    return uid


def _check_name(name: str) -> str:
    if not name or len(name) > MAX_NAME or not name.isascii() or ":" in name \
            or not name.isprintable():
        raise argparse.ArgumentTypeError(
            f"name must be 1..{MAX_NAME} printable ASCII characters without ':'")
    return name


def provision(link: str, port: str, name: str, uid: int, *,
              transports: Optional[Dict[str, MessageTransport]] = None,
              timeout_s: float = DEFAULT_TIMEOUT_S, hello_timeout_s: float = 0.5,
              log=print) -> str:
    """Write ``name``/``uid`` and confirm. Returns the confirmed DEVICE serial.
    Raises :class:`ProvisionError` on any failure."""
    cfg = LinkConfig(mode=link, hello_timeout_s=hello_timeout_s)
    if link == "usb":
        cfg.usb_port = port
    else:
        cfg.uart_port = port
    client = create_link_client(cfg, transports)
    client.start()
    try:
        deadline = time.monotonic() + timeout_s
        while client.status.state is not LinkState.CONNECTED:
            if client.status.state is LinkState.CONFIG_REJECTED:
                raise ProvisionError("robot rejected CONFIG")
            if time.monotonic() > deadline:
                raise ProvisionError(f"no ROMI robot answered on {port}")
            time.sleep(0.02)
        log(f"connected to {client.status.device}")
        try:
            ack = client.set_identity(uid, name).result(timeout=timeout_s)
        except Exception as exc:
            raise ProvisionError(f"SET_IDENTITY failed: {exc!r}") from exc
        if ack.status != Status.OK:
            raise ProvisionError(f"SET_IDENTITY rejected (status {ack.status})")
    finally:
        client.stop()

    # Re-read DEVICE: on a fresh connection to confirm what was stored.
    transports = transports or {}
    tr = transports.get(link)
    if tr is None:
        from romi_link.transport import SerialMessageTransport
        tr = SerialMessageTransport(link, port, USB_BAUD if link == "usb" else UART_BAUD)
    try:
        tr.open()
        dev = probe_device(tr, timeout_s)
    finally:
        tr.close()
    expected = f"{uid:08x}"
    if dev is None:
        raise ProvisionError("no DEVICE: line after SET_IDENTITY")
    if dev.name != name or dev.serial.lower() != expected:
        raise ProvisionError(
            f"verification failed: robot reports name={dev.name!r} serial={dev.serial!r}, "
            f"expected name={name!r} serial={expected!r}")
    log(f"identity confirmed: DEVICE:{dev.role}:{dev.common_name}:{dev.name}:{dev.serial}")
    return dev.serial


def main(argv: Optional[List[str]] = None, *,
         transports: Optional[Dict[str, MessageTransport]] = None) -> int:
    p = argparse.ArgumentParser(
        prog="romi-provision",
        description="Write the device name and UID into the Romi 32U4's EEPROM. "
                    "romi_base MUST be stopped first: it holds the serial port.")
    p.add_argument("--port", required=True, help="serial device, e.g. /dev/ttyACM0")
    p.add_argument("--name", required=True, type=_check_name,
                   help=f"device name, 1..{MAX_NAME} ASCII characters")
    p.add_argument("--uid", type=_parse_uid, default=None,
                   help="32-bit UID in hex; random if absent")
    p.add_argument("--link", choices=("usb", "uart"), default="usb",
                   help="which kind of port --port is (sets the baud rate)")
    p.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S)
    args = p.parse_args(argv)
    uid = args.uid if args.uid is not None else random_uid()
    try:
        provision(args.link, args.port, args.name, uid, transports=transports,
                  timeout_s=args.timeout)
    except ProvisionError as exc:
        print(f"romi-provision: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
