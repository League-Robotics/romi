"""STUB (ticket 001). Ticket 007 replaces this file with the real client."""
from __future__ import annotations

from typing import Dict, Optional

from romi_link.api import LinkClient, LinkConfig, MessageTransport


def create_link_client(
    config: LinkConfig,
    transports: Optional[Dict[str, MessageTransport]] = None,
) -> LinkClient:
    raise NotImplementedError("romi_link.client is implemented by ticket 007")
