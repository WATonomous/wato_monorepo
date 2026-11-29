# A computed immutable preview. Computing this must not mutate the active route.
string id
string session
uint64 epoch
uint64 request_id
uint64 base_revision
uint64 map_revision
int64 start_lanelet_id
int64 goal_lanelet_id
geometry_msgs/Point goal
Lanelet[] lanelets
uint8[] transitions
