uint8 OUTCOME_UNKNOWN=0
uint8 OUTCOME_PLACED=1
uint8 OUTCOME_NO_SUPPLY=2
uint8 OUTCOME_FAILED=3
uint8 OUTCOME_CANCELED=4

string<=32 object_id
parcel_interfaces/SlotRef slot
bool has_bottom
parcel_interfaces/Observation bottom
parcel_interfaces/BottomScan bottom_scan
bool placed
bool arm_clear
uint8 outcome
parcel_interfaces/Fault fault
