"""The interface between the web gateway and ROS. The aiohttp side only talks
to a Backend, so it can be tested with a fake one and run against rclpy
(ros_backend.RosBackend) in the container. Dicts use ROS message field names."""
from __future__ import annotations

from typing import Any, Callable, Dict, Optional, Tuple


class Unavailable(Exception):
    """romi_base (a service, action or topic) is not available."""


class Timeout(Exception):
    """A service or action did not answer in time."""


class Backend:
    # Latest (status, odom, battery_v); each None until it has arrived.
    # odom is {"x","y","yaw","vx","omega"} (flattened).
    def snapshot(self) -> Tuple[Optional[Dict[str, Any]], Optional[Dict[str, Any]], Optional[float]]:
        raise NotImplementedError

    def set_bump_listener(self, cb: Callable[[Dict[str, Any]], None]) -> None:
        """cb(bump_dict) is called on the asyncio loop thread for each Bump."""
        raise NotImplementedError

    def publish_drive(self, drive: Dict[str, Any]) -> None:
        raise NotImplementedError

    def publish_joy(self, joy: Dict[str, Any]) -> None:
        raise NotImplementedError

    async def claim(self, req: Dict[str, Any]) -> Dict[str, Any]:
        raise NotImplementedError

    async def release(self, token: str) -> Dict[str, Any]:
        raise NotImplementedError

    async def trigger(self, name: str) -> Dict[str, Any]:
        """name is 'stop', 'estop' or 'estop_clear'."""
        raise NotImplementedError

    async def move(self, goal: Dict[str, Any]) -> Dict[str, Any]:
        raise NotImplementedError

    async def go_to(self, goal: Dict[str, Any]) -> Dict[str, Any]:
        raise NotImplementedError
