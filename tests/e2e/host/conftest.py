import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

import pytest  # noqa: E402

import stackenv  # noqa: E402


@pytest.fixture(scope="session")
def stack_up():
    """The stack must already be running (scripts/tests.d/70-e2e.sh or sim-up.sh --test)."""
    try:
        stackenv.service_container("robot")
    except AssertionError:
        pytest.skip("the compose stack is not running (scripts/sim-up.sh --test)")


@pytest.fixture
def sim(stack_up):
    s = stackenv.Sim()
    s.command("faults_clear")
    s.settle()
    yield s
    s.close()
