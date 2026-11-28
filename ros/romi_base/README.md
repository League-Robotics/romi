# romi_base

The ROS 2 node that sits between ROS and the 32U4: a thin `rclpy` layer over the
pure packages `romi_planner` (motion requests to wire segments) and `romi_link`
(serial link, discovery, acknowledgements). Interfaces are the ones settled in
specification section 6 (`ros/romi_interfaces`, frozen); arbitration is section 10.

Run: `ros2 launch romi_base romi_base.launch.py link_mode:=usb usb_port:=/dev/ttyACM0`
(parameters in `config/romi_base.yaml`).

## Layout

- `romi_base/claim.py`: claim/lease logic (pure, injected clock).
- `romi_base/convert.py`: unit conversions and telemetry-to-message values (pure).
- `romi_base/node.py`: the node. Link callbacks (I/O thread) only enqueue events; a
  100 Hz timer drains them in the executor. Action goals block an executor thread,
  so `main` uses a `MultiThreadedExecutor` with 16 threads.
- Tests: `test/pure` (host: `uv run pytest ros/romi_base/test/pure`) and `test/test_node.py`
  (container, against `test/fake_link.py`).

## Interfaces as implemented (all absolute names)

| Name | Type | Notes |
|---|---|---|
| `/romi/cmd_vel` (sub) | `geometry_msgs/Twist` | jog with `cmd_vel_expiry_ms` (250); ONLY while no claim is held |
| `/romi/drive` (sub) | `DriveCommand` | jog; token must match; `expiry_ms` clamped to `max_jog_expiry_ms`, 0 refused |
| `/romi/wheel_cmd` (sub) | `WheelCommand` | wheel jog, m/s; token required |
| `/romi/move` | action `Move` | body and wheel mode, chain or replace, feedback ~10 Hz |
| `/romi/go_to` | action `GoTo` | robot or world frame, chain or replace, feedback ~10 Hz |
| `/romi/claim`, `/romi/release` | `Claim`, `Release` | see below |
| `/romi/stop`, `/romi/estop`, `/romi/estop_clear` | `std_srvs/Trigger` | accepted from anyone, claimed or not |
| `/romi/set_pose` | `SetPose` | m, rad converted to 0.1 mm, 0.01 deg; no claim needed |
| `/romi/leds` (sub) | `Leds` | no claim needed |
| `/romi/play` (sub) | `std_msgs/String` | UNSUPPORTED: the serial protocol has no buzzer command; logged once and ignored |
| `/romi/joy` | `sensor_msgs/Joy` | not used by romi_base (gateway publishes, WPILib bridge consumes) |
| `/romi/odom` + TF `romi/odom` -> `romi/base_link` | `nav_msgs/Odometry`, tf | from TLM_FAST pose; best-effort |
| `/romi/imu` | `sensor_msgs/Imu` | gyro 8.75 mdps/count, accel 0.061 mg/count (`romi_fw/hal.h`); no orientation (covariance[0] = -1) |
| `/romi/joint_states` | `sensor_msgs/JointState` | `left_wheel_joint`, `right_wheel_joint`; rad and rad/s from `wheel_diameter_m`, `counts_per_rev` |
| `/romi/encoders` | `Encoders` | raw counts, measured and reference m/s |
| `/romi/battery` | `sensor_msgs/BatteryState` | voltage only, other fields NaN |
| `/romi/buttons` | `std_msgs/UInt8MultiArray` | `[A, B, C]` |
| `/romi/bump` | `Bump` | one message per increase of the cumulative impact/skid counter in TLM_SLOW (so up to 1 s late); the first slow frame only sets the baseline |
| `/romi/status` | `RomiStatus` | transient-local; published at 2 Hz and on change (link, claim, estop) |

No discrepancies with the spec 6 definitions were found. Notes on how fields are used:

- **Claim.** `claim` with an empty token grants (token chosen by the node, lease clamped to
  `claim_lease_max_s`, default `claim_lease_default_s`); repeating it with the token renews
  (same token); other callers are refused (`granted=false`, `holder` names the owner). A lease
  that is not renewed lapses: the robot is stopped and may be claimed again. `release` also stops.
  Refused topic commands are logged (throttled); refused goals finish with reason REJECTED
  and a message.
- **Goals.** Every goal is accepted, then a refusal (bad token, limits, link down, robot not ready)
  is reported as a result with `reason = REASON_REJECTED` and a message (action status ABORTED).
  DONE completes as SUCCEEDED; any other reason aborts the goal; cancelling a goal stops the robot
  (`REASON_STOP`, status CANCELED). `cruise`/`speed`/`arrive`/`timeout` of 0 take the parameter
  defaults (`timeout` 0 = twice the nominal time plus 2 s). Chained goals complete in order; a
  replace goal, a jog or a stop finishes everything queued with `REASON_ABORTED`/`STOP`. Result
  `distance`/`rotation` are measured from odometry (displacement along the start heading).
  If the link drops, active goals finish `REASON_ABORTED` ("link lost").
- **Limits** (`max_wheel_speed`, `max_v`, `max_omega`, ...) are enforced by the planner before
  anything is sent; a `LimitError` becomes a REJECTED result or a logged refusal.
- **Readiness.** Motion is refused while the link is not CONNECTED, and while the 32U4 reports
  `GYRO_CALIBRATING` (about 0.5 s after connect) instead of starting late.
- **Defaults from the firmware.** `queue_depth` 4 (32U4 segment queue including the one in
  progress), `timeout_margin_pct` 50 (SEG timeout = advisory time x (100 + margin) / 100).
- Stop and estop go through the planner and leave with the next telemetry frame (<= 20 ms);
  they fail with a message while the robot is not connected.

## Parameters

`link_mode` (usb|uart|auto), `usb_port`, `uart_port`, `usb_baud`, `uart_baud`, `tlm_period_ms`,
`dead_link_ms` (1000: telemetry silence that counts as a lost link; the link library's own
default of 200 ms aborted motion on a loaded machine), `timeout_margin_pct`, `track_width_m`, `wheel_diameter_m`, `counts_per_rev`, `max_wheel_speed`,
`max_v`, `max_omega`, `max_accel`, `max_alpha`, `queue_depth`, `default_cruise`,
`default_goto_speed`, `default_arrive`, `claim_lease_default_s`, `claim_lease_max_s`,
`cmd_vel_expiry_ms`, `max_jog_expiry_ms`, `odom_frame`, `base_frame`, `publish_tf`.
Distances are SI. `track_width_m`, `max_accel` and the wheel constants also feed the CONFIG
message sent to the 32U4 (`count_len` = pi x diameter / counts_per_rev).
