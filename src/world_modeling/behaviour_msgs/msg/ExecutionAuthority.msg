# Backend heartbeat; consumers also enforce a steady-clock receipt timeout.
std_msgs/Header header
string session
uint64 epoch
uint64 route_revision
uint64 sequence
bool hold
uint64 constraint_generation
MotionConstraint constraint
# Verified route preference and permitted local detours. Consumers must not let
# an unrelated lane association choose a different governed movement.
int64[] route_lanelet_ids
int64[] detour_lanelet_ids
