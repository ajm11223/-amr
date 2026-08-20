# Object Tracker 출력: ID/Position/Velocity
std_msgs/Header                   header
uint32                            track_id
int32                             class_id
string                            class_name
geometry_msgs/PoseWithCovariance  pose
geometry_msgs/TwistWithCovariance velocity
bool                              is_dynamic
float32                           age
