# Handoff poses refer to the parcel's bottom centre in station_handoff.
geometry_msgs/PoseStamped pose
unique_identifier_msgs/UUID capture_id
string<=32 calibration_revision
bool valid
# Range: [0, 1].
float32 quality
