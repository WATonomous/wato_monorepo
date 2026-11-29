# WorldObject.msg
# A tracked 3D detection with lanelet context, history, and predicted trajectories.
#
# Unified message for all tracked entities. Produced by the prediction node
# (with only detection + predictions populated) and enriched by the world model
# (which fills in header, lanelet_ahead, and history).

std_msgs/Header header

# The 3D detection (pose, bbox, classification, tracking ID)
vision_msgs/Detection3D detection

# Lanelet context: current lanelet + reachable lanelets ahead (empty from perception)
lanelet_msgs/LaneletAhead lanelet_ahead

# Pose transformed at detection.header.stamp. Invalid when source data or TF is
# unavailable; consumers must not interpret the sensor-frame pose as map data.
bool map_pose_valid
geometry_msgs/PoseStamped map_pose

# Matched traffic light way ID (the specific refers linestring; 0 if unmatched)
int64 matched_way_id

# Matched regulatory element (for traffic lights; empty if unmatched)
lanelet_msgs/RegulatoryElement regulatory_element

# Validation and source-time TF evidence for a traffic light map association.
SignalAssociation signal_association

# Historical path (most recent first; empty from perception, populated by world model)
geometry_msgs/PoseStamped[] history

# Predicted future paths
Prediction[] predictions
