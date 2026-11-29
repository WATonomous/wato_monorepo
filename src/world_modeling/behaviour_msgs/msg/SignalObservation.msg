# Source and association evidence for one observed signal head.
string detection_id
std_msgs/Header source_header
geometry_msgs/TransformStamped source_to_map
geometry_msgs/Point map_position
uint8 association_status
int64 way_id
int64 regulatory_id
int64 candidate_way_id
int64 candidate_regulatory_id
int64 competing_way_id
int64 competing_regulatory_id
float64 distance_m
float64 competing_distance_m
string colour
bool governing
