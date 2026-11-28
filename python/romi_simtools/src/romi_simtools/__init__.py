"""Python helper for the simulated robot: start/stop romi_sim, wait for ready,
expose the pty paths, inject faults, read the ground-truth feed, and a pytest
plugin (``romi_simtools.pytest_plugin``). The control channel is documented in
docs/design/sim-control-protocol.md."""
from .sim import (  # noqa: F401
    PtyPort,
    SimBinaryNotFound,
    SimError,
    SimProcess,
    TruthFeed,
    build_sim,
    find_sim_binary,
    repo_root,
)
