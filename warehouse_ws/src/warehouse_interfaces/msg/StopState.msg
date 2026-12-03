# Explicit stop state. Consumers must check epoch and stamp for freshness.
uint8 CLEAR=0
uint8 LATCHED=1
uint8 CLEARED_PENDING_RESUME=2

builtin_interfaces/Time stamp
uint32 run_epoch
uint32 stop_epoch
string scope               # "all" or a robot id
uint8 state
string reason
