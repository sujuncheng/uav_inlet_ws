# One sample per processed frame. An invalid frame cannot renew a visual check.
std_msgs/Header header
bool camera_ready   # calibration, TF and timestamped pose are available
bool valid          # normal board solution, still subject to the mission's mask checks
bool framing_valid  # only a measured pair/triple can suggest pre-lock XY motion
float64[2] framing_xy  # map XY of base_link that centers the camera view, never a landing setpoint
string station
uint8 marker_mask  # U=1, D=2, L=4, R=8
geometry_msgs/Point center  # map, metres
float64 yaw  # angle of board +X (U) in map, radians
float64 rms_px
string reason
