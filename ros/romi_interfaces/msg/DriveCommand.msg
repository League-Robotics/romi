# Body-velocity command for a bounded time (spec 4 move_v). Becomes a JOG in
# romi_base: it ramps to the velocity and EXPIRES after expiry_ms, after which
# the robot ramps to zero. Streams of these are joystick driving.
# Topic: /romi/drive
float32 vx            # forward velocity, m/s
float32 omega         # yaw rate, rad/s, counter-clockwise positive
uint32 expiry_ms      # command lifetime, ms (> 0; romi_base clamps to its max)
string claim_token    # token from /romi/claim; rejected unless it matches the lease holder
