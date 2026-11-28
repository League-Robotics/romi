# Raw wheel encoders from TLM_FAST. Topic: /romi/encoders
std_msgs/Header header
int32 left_count      # accumulated counts, positive = wheel turned forward (wraps at 2^31)
int32 right_count
float32 left_velocity     # measured, m/s
float32 right_velocity
float32 left_reference    # commanded reference velocity, m/s
float32 right_reference
