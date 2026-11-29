# Backend heartbeat; consumers also enforce a steady-clock receipt timeout.
std_msgs/Header header
string session
uint64 epoch
uint64 route_revision
uint64 sequence
bool hold
