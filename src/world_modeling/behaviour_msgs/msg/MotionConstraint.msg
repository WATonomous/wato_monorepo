# One backend-owned mapped stop target. No asynchronous wall ID or clear operation.
# An inactive value revokes this target under ExecutionAuthority's generation.
bool active
string context_id
std_msgs/Header header
int64 stop_line_id
geometry_msgs/Point[] stop_line
float64 signed_distance_m
int64 approach_lanelet_id
builtin_interfaces/Time pose_stamp
geometry_msgs/Point front_position
float64 front_offset_m
