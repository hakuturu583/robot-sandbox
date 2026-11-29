# Structured execution feedback of the SafetyController, published once per status window
# (and immediately when the decision becomes more severe).

uint8 ALLOW=0
uint8 MODIFY=1
uint8 REJECT=2
uint8 SAFE_STOP=3

std_msgs/Header header
string controller

# Most severe decision within the window
uint8 decision
string decision_name
bool safe_stop_latched

# The external command being executed (recorded by the trusted ingress monitor).
# command_stamp is the header.stamp of that command: use it to correlate with what
# was sent. command_sequence counts all received commands.
bool has_command
builtin_interfaces/Time command_stamp
string command_frame_id   # reserved (not filled by the generic ingress monitor)
uint64 command_sequence
float64 command_age       # [s] time since the latest command was received

# Window statistics
float64 window_duration   # [s]
uint32 cycles
uint32 modify_cycles
uint32 reject_cycles
uint32 safe_stop_cycles

SafetyEvent[] events

# Values written to the hardware at the end of the window for the reported interface
string interface
string[] joint_names
float64[] requested
float64[] applied
