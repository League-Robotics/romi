# Level 4 integration: romi_base against the simulated robot

`scripts/test-all.sh ros-sim` (docker). Everything runs in ONE container:
`romi_sim` (real firmware core, ptys, build/linux), the real `romi_base` node as a
separate process (`ros2 run`/`ros2 launch`), and a pytest rclpy client judged
against the simulator's ground truth (`SimProcess.state()`).

- `rig.py`: the harness (`Rig`: sim + node + client, claim renewal, truth, goals).
- `test_connect.py` link modes, launch file; `test_drive.py` cmd_vel/drive/wheel_cmd,
  stop, estop; `test_move.py` move/go_to; `test_claim.py` arbitration (the owner is a
  separate process, `owner_proc.py`, that the test kills); `test_state.py` republished
  topics vs truth; `test_faults.py` corruption, link drop, stalled wheel.
- Each test gets a fresh simulator and node, and the process uses its own
  `ROS_DOMAIN_ID` so it does not disturb other ROS test processes in the container, and
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` so it cannot hear other containers on the docker
  network (container pids are alike, so the domain alone does not isolate runs).
- Known defects are `xfail` with the reason in the marker (see `-rx` output).
