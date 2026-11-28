"""A separate ROS client process that owns the claim: it claims the robot,
renews the lease, optionally starts a long move, prints ``TOKEN <t>`` and
``MOVING`` and then keeps renewing until it is killed (the tests kill it).

usage: owner_proc.py <owner> <lease_s> [<move_distance_m>]
"""
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from romi_interfaces.action import Move
from romi_interfaces.srv import Claim


def main():
    owner, lease = sys.argv[1], float(sys.argv[2])
    dist = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
    rclpy.init()
    node = Node("romi_it_owner")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    cli = node.create_client(Claim, "/romi/claim")
    assert cli.wait_for_service(20.0)

    def claim(token=""):
        fut = cli.call_async(Claim.Request(owner=owner, lease_s=lease, token=token))
        end = time.monotonic() + 10
        while not fut.done() and time.monotonic() < end:
            time.sleep(0.01)
        return fut.result()

    r = claim()
    assert r.granted, r.message
    token = r.token
    print("TOKEN", token, flush=True)
    if dist:
        ac = ActionClient(node, Move, "/romi/move")
        assert ac.wait_for_server(20.0)
        g = Move.Goal()
        g.distance, g.cruise, g.claim_token = dist, 0.2, token
        ac.send_goal_async(g)
        print("MOVING", flush=True)
    while True:
        time.sleep(lease / 3.0)
        claim(token)


main()
