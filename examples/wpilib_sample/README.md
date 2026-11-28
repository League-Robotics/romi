# wpilib_sample

A RobotPy program for the Romi in simulation mode. `robot.py` drives forward in
teleop and prints sensor values once per second. `record_halsim.py` is a stand-in
for the bridge that records the HALSim frames a program sends.

Run against `romi_wpilib_bridge` (inside the `docker/robotpy` image or any
RobotPy 2026.2.2 install):

    HALSIMWS_HOST=<bridge IP> HALSIMWS_PORT=3300 robotpy sim --nogui --ws-client

See `docs/design/spec-addenda/wpilib-mapping.md` for the channel layout.
