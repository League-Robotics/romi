"""Fixtures of the in-container end-to-end tests (run by scripts/tests.d/70-e2e.sh
inside the ``tester`` container of the compose stack)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "lib"))

import pytest  # noqa: E402
import rclpy  # noqa: E402

import e2e  # noqa: E402


@pytest.fixture(scope="session")
def _stack():
    rclpy.init()
    s = e2e.Stack()
    s.wait_connected(timeout=90)
    yield s
    s.close()
    rclpy.shutdown()


@pytest.fixture
def robot(_stack):
    """The live stack, with every fault cleared, the link up and the wheels at
    rest before the test; claims dropped and faults cleared after it."""
    s = _stack
    s.drop_claims()
    s.sim.faults_clear()
    s.wait_connected(timeout=60)
    e2e.wait_for(lambda: not s.status.last.claimed, 15, "no claim held (a stray lease lapses in <= 5 s)")
    s.settle()
    yield s
    try:
        s.drop_claims()
        s.sim.faults_clear()
    except Exception:  # noqa: BLE001
        pass


@pytest.fixture
def token(robot):
    return robot.keep_claim("e2e", lease=4.0)
