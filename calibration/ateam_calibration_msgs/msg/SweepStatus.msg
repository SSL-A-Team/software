uint8 STATE_IDLE = 0
uint8 STATE_RUNNING = 1
uint8 STATE_STOPPING = 2
uint8 STATE_DONE = 3
uint8 STATE_FAILED = 4
uint8 STATE_ABORTED = 5

uint8 state
string sweep_id
uint32 point_index
uint32 point_count
string phase                   # e.g. aligning, writing gains, step train, hold, rest
string message
float64 elapsed_s
float64 remaining_s

# the bench robot's telemetry is arriving
bool telemetry_ok
int32 robot_id
