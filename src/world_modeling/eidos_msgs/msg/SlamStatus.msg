std_msgs/Header header

# SLAM state enum
uint8 INITIALIZING = 0
uint8 WARMING_UP = 1
uint8 RELOCALIZING = 2
uint8 TRACKING = 3
uint8 state 0

# Current state index in the pose graph
int32 current_state_index 0

# Number of keyframes in the map
int32 num_keyframes 0

# Number of factors in the pose graph
int32 num_factors 0

# Whether a loop closure was recently detected
bool loop_closure_detected false

# Active factor plugins
string[] active_factor_plugins

# Active relocalization plugins
string[] active_relocalization_plugins

# How tracking was started
# INIT_NONE: tracking has not started since the last activation
# INIT_NO_PRIOR_MAP: no prior map, tracking started at the origin (normal SLAM start)
# INIT_RELOCALIZED: a relocalization plugin located the vehicle in the prior map
# INIT_TIMEOUT_IDENTITY: relocalization timed out and tracking started at the prior map's origin
#   (relocalization_timeout_action: identity); the pose is most likely wrong
uint8 INIT_NONE = 0
uint8 INIT_NO_PRIOR_MAP = 1
uint8 INIT_RELOCALIZED = 2
uint8 INIT_TIMEOUT_IDENTITY = 3
uint8 init_source 0

# Whether a prior map is loaded
bool prior_map_loaded false

# True while RELOCALIZING after relocalization_timeout has passed
# (relocalization_timeout_action: wait). Cleared when tracking starts.
bool relocalization_timed_out false

# Relocalization outcome, valid when init_source == INIT_RELOCALIZED
string relocalization_plugin
float64 relocalization_fitness 0.0
int32 relocalization_keyframe -1

# Error counters since the node started
# ISAM2 updates that failed and were rolled back to the previous graph
uint32 optimization_failures 0
# Factors dropped because they named a key that is not in the graph
uint32 dropped_factors 0
# Exceptions caught in the SLAM tick
uint32 tick_exceptions 0
# Message of the latest optimization failure or tick exception
string last_error
# New states that no factor connected to the graph and that were linked to the previous state by a
# weak factor instead of being dropped
uint32 bridged_states 0
# Failed updates after which the previous graph could not be rebuilt either: tracking went on in a new
# graph, and earlier keyframes are no longer optimized
uint32 graph_resets 0

# Tracking health (state == TRACKING)
# True while a factor plugin reports that it can no longer place the vehicle (e.g. failed scan
# matches); slam/pose and slam/odometry are not published meanwhile
bool tracking_lost false
# "<plugin>: <reason>" of each such plugin, separated by "; "
string tracking_lost_reason
# Times the node went back to RELOCALIZING because tracking stayed lost for
# tracking_lost_relocalize_after seconds
uint32 lost_relocalizations 0

# Memory, refreshed about once a second
# Estimated memory of the keyframe data (clouds etc.) held in memory (MB)
float64 keyframe_data_mb 0.0
# Keyframe data entries, in memory or on disk
uint32 keyframe_data_entries 0
# Entries held only on disk (see map.memory_budget_mb)
uint32 keyframe_data_evicted 0
# Resident memory of the whole eidos process (MB)
float64 process_rss_mb 0.0
