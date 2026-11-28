"""Fixtures for the Pi-logic integration level (spec 16 level 3, second half).

The real Python codec, link client and planner run against ``romi_sim`` (the
real firmware core in real time, over ptys). Run with
``scripts/test-all.sh pi-logic``; needs the built ``romi_sim`` (ROMI_SIM_BIN).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))

from romi_simtools.pytest_plugin import (  # noqa: E402,F401
    romi_sim,
    romi_sim_bench,
    romi_sim_binary,
    romi_sim_factory,
)

from pi_logic_rig import Rig  # noqa: E402
import pytest  # noqa: E402


@pytest.fixture
def rig_factory(romi_sim):
    """``rig_factory(**LinkConfig overrides)`` -> a started :class:`Rig` on the
    default simulator; every rig is stopped at the end of the test."""
    rigs = []

    def make(sim=None, **cfg) -> Rig:
        rig = Rig(sim or romi_sim, **cfg)
        rigs.append(rig)
        return rig.start()

    yield make
    for rig in rigs:
        rig.stop()


@pytest.fixture
def rig(rig_factory):
    r = rig_factory()
    r.wait_connected()
    r.wait_calibrated()
    return r
