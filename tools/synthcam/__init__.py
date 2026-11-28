"""Synthetic MJPEG camera for the simulated robot (spec 15.3)."""
from .server import (  # noqa: F401
    CameraServer, PatternSource, TruthSource, render_pattern, render_truth,
)
