# Pull the fixtures in by import: `pytest_plugins` is not allowed in a
# non-top-level conftest, and an import works with or without an installed
# package (the ROS container only has PYTHONPATH).
from romi_simtools.pytest_plugin import (  # noqa: F401
    romi_sim,
    romi_sim_bench,
    romi_sim_binary,
    romi_sim_factory,
)
