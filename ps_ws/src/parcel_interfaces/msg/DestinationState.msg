uint8 STATE_FREE=0
uint8 STATE_RESERVED=1
uint8 STATE_VERIFIED=2
uint8 STATE_UNCERTAIN=3

string<=32 destination_id
string<=32 object_id
uint8 state
bool has_pose
parcel_interfaces/PoseEvidence pose
bool has_top_z
float64 top_z_m
string<=32 top_frame_id
