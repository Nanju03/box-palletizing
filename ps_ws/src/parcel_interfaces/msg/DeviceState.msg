uint8 MOTION_UNKNOWN=0
uint8 MOTION_IDLE=1
uint8 MOTION_EXECUTING=2
uint8 MOTION_STOPPING=3
uint8 MOTION_FAULT=4

unique_identifier_msgs/UUID producer_session_id
uint64 state_seq
builtin_interfaces/Time stamp
unique_identifier_msgs/UUID active_request_id
unique_identifier_msgs/UUID active_job_id
uint8 motion_state
bool zone_clear
bool device_ready
bool camera_ready
parcel_interfaces/Fault fault
