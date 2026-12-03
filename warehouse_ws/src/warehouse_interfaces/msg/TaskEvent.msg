# One accepted transition or audit event, mirrored from the JSON Lines log.
uint32 schema_version
string run_id
uint32 run_epoch
uint64 seq                 # monotonic order assigned by the orchestrator
builtin_interfaces/Time stamp   # simulated time
string event               # e.g. TASK_COMPLETED, ROUTE_REPLANNED
string task_id
string robot_id
string item_id
string station_id
string goal_id
string transfer_id
string reason
string payload_json        # full original record, unmodified
