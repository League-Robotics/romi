# RobotPy (WPILib Python) in simulation mode with the HALSim WebSocket
# extension, on Ubuntu 24.04 (arm64 on Apple Silicon = same architecture and
# OS as the Pi). Proof of spec 3.8 "UNVERIFIED: RobotPy installs on arm64
# Ubuntu 24.04"; the working versions are recorded in
# docs/design/spec-addenda/wpilib-mapping.md.
#
# Build:  docker build -t romi-robotpy docker/robotpy
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3 python3-pip python3-venv ca-certificates libatomic1 \
    && rm -rf /var/lib/apt/lists/*

# libatomic1 is required by the WPILib native libraries (without it importing
# wpilib fails with: libatomic.so.1: cannot open shared object file).
# Pinned: these are the versions the container proof ran with.
RUN python3 -m venv /opt/robotpy \
 && /opt/robotpy/bin/pip install --no-cache-dir \
      robotpy==2026.2.2 robotpy-halsim-ws==2026.2.2 robotpy-romi==2026.2.2 \
      websockets pytest

ENV PATH=/opt/robotpy/bin:$PATH
WORKDIR /work
