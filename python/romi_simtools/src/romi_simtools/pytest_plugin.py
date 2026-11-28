"""pytest fixtures for the simulated robot.

Use in a conftest.py by importing the fixtures (``pytest_plugins`` is only
allowed in the top-level conftest)::

    from romi_simtools.pytest_plugin import (  # noqa: F401
        romi_sim, romi_sim_bench, romi_sim_binary, romi_sim_factory)

Fixtures:

``romi_sim_binary``   session: path of romi_sim (env ROMI_SIM_BIN, else the
                      CMake build dir; built on demand unless ROMI_SIM_AUTOBUILD=0)
``romi_sim_factory``  call ``romi_sim_factory(program="bench", ...)`` to start
                      a simulator with any SimProcess options; all are stopped
                      at the end of the test
``romi_sim``          one started simulator running the firmware core
``romi_sim_bench``    one started simulator running the Hal-probe program
"""
from __future__ import annotations

import os

import pytest

from .sim import SimBinaryNotFound, SimProcess, build_sim, find_sim_binary


@pytest.fixture(scope="session")
def romi_sim_binary():
    try:
        return find_sim_binary()
    except SimBinaryNotFound as first:
        if os.environ.get("ROMI_SIM_AUTOBUILD", "1") == "0":
            pytest.skip(str(first))
        try:
            return build_sim()
        except Exception as err:  # noqa: BLE001
            pytest.skip(f"romi_sim unavailable: {first}; build failed: {err}")


@pytest.fixture
def romi_sim_factory(romi_sim_binary):
    started = []

    def make(**options) -> SimProcess:
        options.setdefault("binary", romi_sim_binary)
        sim = SimProcess(**options)
        started.append(sim)
        return sim.start()

    yield make
    for sim in started:
        sim.cleanup()


@pytest.fixture
def romi_sim(romi_sim_factory):
    return romi_sim_factory()


@pytest.fixture
def romi_sim_bench(romi_sim_factory):
    return romi_sim_factory(program="bench")
