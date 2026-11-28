# docker/robotpy

RobotPy (WPILib Python) 2026.2.2 with the HALSim WebSocket extension on Ubuntu
24.04 (arm64 on Apple Silicon and the Pi). Versions and findings:
`docs/design/spec-addenda/wpilib-mapping.md`.

    docker build -t romi-robotpy docker/robotpy
    docker run --rm -v "$PWD":/work -w /work/examples/wpilib_sample \
      -e HALSIMWS_HOST=<bridge IP address> -e HALSIMWS_PORT=3300 \
      romi-robotpy robotpy sim --nogui --ws-client

`HALSIMWS_HOST` must be an IP address, not a host name. The proof is
`scripts/test-all.sh wpilib`.
