# A latched impact or skid event reported by the 32U4 (spec 9). Published once
# per event (when the cumulative count increases). Topic: /romi/bump
uint8 KIND_IMPACT=0   # acceleration the commanded motion does not explain
uint8 KIND_SKID=1     # gyro yaw rate disagrees with the wheels

std_msgs/Header header
uint8 kind
uint32 count          # cumulative count of this kind since the 32U4 booted
int32 peak            # peak magnitude, raw IMU counts (accel for impact, gyro for skid)
