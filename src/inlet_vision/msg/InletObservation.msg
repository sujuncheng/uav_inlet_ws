# One sample per processed frame. Invalid frames invalidate prior tracking.
std_msgs/Header header
bool camera_ready   # calibration, TF and timestamped pose are available
bool valid
string station
uint8 marker_mask  # U=1, D=2, L=4, R=8
geometry_msgs/Point center  # map, metres
float64 yaw  # angle of board +X (U) in map, radians
float64 rms_px
string reason
