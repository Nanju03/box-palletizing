uint8 STATION_NONE=0
uint8 STATION_INPUT=1
uint8 STATION_SCAN=2
uint8 STATION_HANDOFF=3

string<=32 board_boot_id
uint64 index_seq
# A physical tray has ID 1–3. Zero means the operation refers to no tray.
uint8 slot_id
uint8 station_id
