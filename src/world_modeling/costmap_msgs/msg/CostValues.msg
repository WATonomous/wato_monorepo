# CostValues.msg
# Fixed cell costs in the costmap (nav_msgs/OccupancyGrid data). Constants only, never published.
# Costs between FREE and LETHAL are drivable but slow the vehicle down.

int8 UNKNOWN=-1
int8 FREE=0
int8 LETHAL=100
