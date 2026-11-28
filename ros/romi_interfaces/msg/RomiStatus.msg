# Link and robot status. Published at about 2 Hz and on every change.
# Topic: /romi/status (latched: transient_local)
uint8 LINK_NO_ROBOT=0         # not connected; romi_base keeps retrying
uint8 LINK_DISCOVERING=1
uint8 LINK_CONFIGURING=2
uint8 LINK_CONNECTED=3
uint8 LINK_CONFIG_REJECTED=4  # 32U4 refused CONFIG; driving is refused

std_msgs/Header header
uint8 link                    # LINK_*
string port                   # "usb", "uart" or ""
string device_name            # name from the 32U4 DEVICE: announcement
string device_uid             # uid as 8 hex digits
bool estop                    # estop latched (flags bit 0)
bool claimed                  # a driver holds the claim lease
string claim_owner            # owner string of the lease holder, "" if none
uint16 flags                  # raw TLM_FAST flags, spec 14.4
uint32 lost_frames            # telemetry frames lost, counted from report seq gaps
