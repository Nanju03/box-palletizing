uint8 VIEW_UNKNOWN=0
uint8 VIEW_BOTTOM=1
uint8 VIEW_TOP=2
uint8 VIEW_SIDE=3

uint8 STATUS_UNKNOWN=0
uint8 STATUS_LABEL=1
uint8 STATUS_NO_LABEL=2
uint8 STATUS_UNOBSERVABLE=3

string<=32 object_id
uint8 view
uint32 view_seq
unique_identifier_msgs/UUID capture_id
builtin_interfaces/Time stamp
string<=32 camera_id
string<=32 calibration_revision
uint8 status
# Uses ParcelInfo LABEL_* values. N/H/F are valid only for STATUS_LABEL.
uint8 label_candidate
# Range: [0, 1].
float32 confidence
bool has_pose
parcel_interfaces/PoseEvidence pose
