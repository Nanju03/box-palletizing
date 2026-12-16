uint8 RECIPIENT_NERO=1
uint8 RECIPIENT_MIO=2
uint8 RECIPIENT_TURNTABLE=3

uint8 OPERATION_UNSPECIFIED=0
uint8 OPERATION_FEED=1
uint8 OPERATION_PICK_PLACE=2
uint8 OPERATION_RELOCATE=3
uint8 OPERATION_HOME=4
uint8 OPERATION_INDEX_NEXT=5
uint8 OPERATION_SPIN_SLOT=6

uint16 ZONE_INPUT=1
uint16 ZONE_SCAN=2
uint16 ZONE_HANDOFF=4
uint16 ZONE_TURN_SWEEP=8
uint16 ZONE_PALLET=16
uint16 ZONE_BUFFER=32
uint16 ZONE_HOLD=64
uint16 ZONE_SUPPLY=128

unique_identifier_msgs/UUID permit_id
parcel_interfaces/RequestKey key
uint8 recipient
uint8 operation
uint16 zone_mask
bool has_slot
parcel_interfaces/SlotRef slot
bool has_occupancy_revision
uint64 expected_occupancy_revision
builtin_interfaces/Time expires_at
