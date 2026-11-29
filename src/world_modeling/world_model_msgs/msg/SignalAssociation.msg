# A detection-to-map association, evaluated at the detection's source time.
uint8 NOT_EVALUATED=0
uint8 MATCHED=1
uint8 MAP_MISSING=2
uint8 SOURCE_INVALID=3
uint8 TF_UNAVAILABLE=4
uint8 TOO_FAR=5
uint8 AMBIGUOUS=6

uint8 status
std_msgs/Header source_header
geometry_msgs/TransformStamped source_to_map
geometry_msgs/Point map_position
int64 way_id
int64 regulatory_id
float64 distance_m
int64 competing_way_id
float64 competing_distance_m
# Nearest candidates are diagnostics, never accepted ownership.
int64 candidate_way_id
int64 candidate_regulatory_id
int64 competing_regulatory_id
