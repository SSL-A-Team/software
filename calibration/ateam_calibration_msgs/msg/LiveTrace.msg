# The last 200 ms of one wheel's current, published at 10 Hz.

int32 robot_id
uint8 wheel
float32 dt_us
float32[] setpoint_ma          # bench applied setpoint, held over each 1 ms
float32[] measured_ma
float32 speed_rads
float32 vcmd_mv
bool armed
bool commutation_locked
