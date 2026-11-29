# One safety event observed during a status window (deduplicated per code + joint).

# Decision constants (same order/values as safety_interfaces::Decision)
uint8 ALLOW=0
uint8 MODIFY=1
uint8 REJECT=2
uint8 SAFE_STOP=3

uint8 decision            # decision requested by the event
uint16 code               # safety_interfaces::EventCode
string code_name          # e.g. POSITION_LIMIT
string joint              # empty if not joint specific
string interface          # command interface the values below refer to (e.g. position)
float64 requested         # reference from the upstream controller (last occurrence)
float64 applied           # value actually written to the hardware in that cycle
uint32 count              # number of cycles with this event in the window
