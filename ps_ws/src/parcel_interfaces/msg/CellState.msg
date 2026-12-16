uint8 MODE_STOPPED=0
uint8 MODE_RUNNING=1
uint8 MODE_STOPPING=2
uint8 MODE_RECONCILING=3

uint8 STAGE_IDLE=0
uint8 STAGE_FEED=1
uint8 STAGE_INDEX=2
uint8 STAGE_INSPECT=3
uint8 STAGE_HANDOFF=4
uint8 STAGE_PLACE=5
uint8 STAGE_HOLD=6

unique_identifier_msgs/UUID run_id
unique_identifier_msgs/UUID producer_session_id
uint64 state_seq
builtin_interfaces/Time stamp
uint8 mode
parcel_interfaces/SlotState[<=3] slots
unique_identifier_msgs/UUID active_request_id
uint8 stage
string<=160 hold_reason
