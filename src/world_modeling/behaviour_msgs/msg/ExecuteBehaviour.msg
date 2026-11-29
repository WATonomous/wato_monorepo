# ExecuteBehaviour.srv
# Sends lattice planner the message to execute the accurate behaviour and
# the preferred lanelets that the car should be on.

string behaviour
int64[] preferred_lanelet_ids

# Execution identity must match the backend authority at every motion boundary.
std_msgs/Header header
string session
uint64 epoch
uint64 route_revision
uint64 sequence
uint64 constraint_generation
