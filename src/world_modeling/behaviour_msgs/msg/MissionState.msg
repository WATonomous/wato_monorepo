uint8 STANDBY=0
uint8 PREPARING_ROUTE=1
uint8 ROUTE_READY=2
uint8 NAVIGATING=3
uint8 REROUTING=4
uint8 STOPPING=5
uint8 STOPPED=6
uint8 GOAL_REACHED=7

std_msgs/Header header
string session
uint64 epoch
uint64 version
uint8 phase
uint16 reason_code
string reason
string action
bool hold
uint64 route_revision
bool has_destination
geometry_msgs/Point destination
bool has_pending_goal
geometry_msgs/Point pending_goal
string candidate_id
geometry_msgs/Point[] candidate_path
geometry_msgs/Point[] committed_path
geometry_msgs/PoseStamped ego
bool commit_pending
bool cleanup_pending
IntersectionDecision decision

# Accepted means validation passed. Completed means the requested effect is acknowledged.
string command_id
bool command_accepted
bool command_completed
string command_reason
