# Trajectory represented as an ordered sequence of trajectory points

std_msgs/Header header
TrajectoryPoint[] points

# Preserved from the lattice command and authorized path, never retagged by a later reply.
string session
uint64 epoch
uint64 route_revision
uint64 sequence
