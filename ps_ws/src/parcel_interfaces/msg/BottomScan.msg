uint8 MODE_UNKNOWN=0
uint8 MODE_IN_TRANSIT=1
uint8 MODE_PAUSE_RETRY=2

uint16 FLAG_BLUR=1
uint16 FLAG_OCCLUDED=2
uint16 FLAG_OUTSIDE_WINDOW=4
uint16 FLAG_NO_VALID_FRAME=8
uint16 FLAG_STALE_FRAME=16
uint16 FLAG_LOW_CONFIDENCE=32

uint8 mode
string<=32 scan_zone_id
uint32 window_seq
builtin_interfaces/Time opened_at
builtin_interfaces/Time closed_at
uint16 captured_frames
uint16 usable_frames
uint16 rejected_flags
