"""Entry point: rclpy node + aiohttp server in one process."""
from __future__ import annotations

import asyncio
import os
import sys

from aiohttp import web


def default_web_root() -> str:
    """web/ of the repository (this file is ros/romi_web_gateway/romi_web_gateway/node.py)."""
    env = os.environ.get("ROMI_WEB_ROOT")
    if env:
        return env
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.normpath(os.path.join(here, "..", "..", "..", "web"))


async def serve(gw, host: str, port: int) -> None:
    runner = web.AppRunner(gw.make_app())
    await runner.setup()
    await web.TCPSite(runner, host, port).start()
    try:
        await asyncio.Event().wait()
    finally:
        await runner.cleanup()


def main(args=None) -> None:
    import rclpy
    from .app import Gateway
    from .ros_backend import GatewayNode, RosBackend, start_spinning

    rclpy.init(args=args)
    node = GatewayNode()
    backend = RosBackend(node)
    start_spinning(node)
    gw = Gateway(backend,
                 web_root=node.p("web_root") or default_web_root(),
                 camera_url=node.p("camera_url"),
                 max_expiry_ms=int(node.p("max_expiry_ms")),
                 claim_lease_s=float(node.p("claim_lease_s")))
    node.get_logger().info("web gateway on %s:%d, web_root=%s" % (node.p("host"), node.p("port"), gw.web_root))
    try:
        asyncio.run(serve(gw, node.p("host"), int(node.p("port"))))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main(sys.argv)
