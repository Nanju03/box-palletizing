uint8 LABEL_UNKNOWN=0
uint8 LABEL_N=1
uint8 LABEL_H=2
uint8 LABEL_F=3

uint8 DECISION_UNKNOWN=0
uint8 DECISION_CONFIRMED=1
uint8 DECISION_RETRY=2
uint8 DECISION_HOLD=3

string<=32 object_id
string<=16 shape_id
uint8 label
float64[3] size_m
uint8 decision_status
unique_identifier_msgs/UUID[<=12] observation_ids
