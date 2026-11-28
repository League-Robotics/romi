# Wheel-velocity command for a bounded time (spec 4 wheels_v), closed loop on
# each wheel. Used by the WPILib bridge. Becomes a JOG. Topic: /romi/wheel_cmd
float32 left          # left wheel velocity, m/s (positive = forward)
float32 right         # right wheel velocity, m/s
uint32 expiry_ms      # command lifetime, ms
string claim_token    # token from /romi/claim
