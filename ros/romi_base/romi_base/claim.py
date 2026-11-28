"""Claim / lease arbitration (spec 10). Pure Python, no ROS.

A driver asks for control and receives a token and a lease. While the lease is
held, only commands carrying that token are accepted and ``cmd_vel`` is refused.
Renewing (same token) extends the lease; a lease that is not renewed lapses and
the robot may be claimed again. The clock is injected so the logic is testable.
"""
from __future__ import annotations

import secrets
from dataclasses import dataclass
from typing import Callable, Optional


@dataclass(frozen=True)
class ClaimResult:
    granted: bool
    token: str = ""
    expires_at: float = 0.0     # clock time at which the lease lapses
    holder: str = ""            # current holder's owner string ("" if none)
    message: str = ""


class ClaimManager:
    def __init__(self, clock: Callable[[], float], default_lease_s: float = 5.0,
                 max_lease_s: float = 60.0,
                 token_factory: Callable[[], str] = lambda: secrets.token_hex(8)) -> None:
        if default_lease_s <= 0 or max_lease_s < default_lease_s:
            raise ValueError("need 0 < default_lease_s <= max_lease_s")
        self._clock = clock
        self.default_lease_s = default_lease_s
        self.max_lease_s = max_lease_s
        self._token_factory = token_factory
        self._token = ""
        self._owner = ""
        self._expires = 0.0

    # --- state ---------------------------------------------------------------

    def _lapse_if_due(self) -> bool:
        if self._token and self._clock() >= self._expires:
            self._token = ""
            self._owner = ""
            self._expires = 0.0
            return True
        return False

    def poll(self) -> bool:
        """Check the lease against the clock. True exactly once, when the lease
        has just lapsed (the caller stops the robot)."""
        return self._lapse_if_due()

    @property
    def held(self) -> bool:
        self._lapse_if_due()
        return bool(self._token)

    @property
    def owner(self) -> str:
        self._lapse_if_due()
        return self._owner

    @property
    def expires_at(self) -> float:
        self._lapse_if_due()
        return self._expires

    # --- operations ------------------------------------------------------------

    def claim(self, owner: str, lease_s: float = 0.0, token: str = "") -> ClaimResult:
        """New claim (``token`` empty) or renewal (``token`` is the holder's)."""
        self._lapse_if_due()
        lease = lease_s if lease_s and lease_s > 0 else self.default_lease_s
        lease = min(lease, self.max_lease_s)
        now = self._clock()
        if self._token:
            if token and token == self._token:
                self._expires = now + lease
                if owner:
                    self._owner = owner
                return ClaimResult(True, self._token, self._expires, self._owner, "renewed")
            return ClaimResult(False, "", self._expires, self._owner,
                               f"robot is claimed by {self._owner!r}")
        if token:
            return ClaimResult(False, "", 0.0, "",
                               "token is not valid (lease lapsed or never granted); claim again")
        self._token = self._token_factory()
        self._owner = owner or "anonymous"
        self._expires = now + lease
        return ClaimResult(True, self._token, self._expires, self._owner, "granted")

    def release(self, token: str) -> tuple:
        """Give the claim back early. Returns ``(success, message)``."""
        self._lapse_if_due()
        if not self._token:
            return False, "no claim is held"
        if token != self._token:
            return False, "token does not match the lease holder"
        self._token = ""
        self._owner = ""
        self._expires = 0.0
        return True, "released"

    def check(self, token: str) -> tuple:
        """Authorise a command carrying ``token``. Returns ``(ok, reason)``."""
        self._lapse_if_due()
        if not self._token:
            return False, "no claim is held; call /romi/claim first"
        if token != self._token:
            return False, f"robot is claimed by {self._owner!r}; token does not match"
        return True, ""

    def allow_unclaimed(self) -> tuple:
        """Authorise ``cmd_vel``: only while nobody holds the lease."""
        self._lapse_if_due()
        if self._token:
            return False, f"robot is claimed by {self._owner!r}; cmd_vel refused"
        return True, ""
