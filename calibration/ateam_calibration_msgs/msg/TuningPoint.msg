# One set of current loop constants, run and measured.

uint8 STATUS_PENDING = 0
uint8 STATUS_OK = 1
uint8 STATUS_ABORTED = 2     # a safety limit tripped; the sweep stops
uint8 STATUS_FAILED = 3      # did not complete: parameters not taken, no telemetry, or stopped
uint8 STATUS_SKIPPED = 4     # constants outside the firmware bounds; not run

uint32 index
uint32 repeat
uint8 status
string reason

CurrentLoopGains gains
CurrentLoopModel model
StepMetrics metrics

# averaged rising step, from 1 ms before the command, one value per trace_dt_us
float32 trace_dt_us
float32[] trace_setpoint_ma
float32[] trace_measured_ma
# averaged falling step (with a step base only), same timing
float32[] trace_fall_setpoint_ma
float32[] trace_fall_measured_ma

# amplitude spectrum of the hold (peak mA per bin)
float32[] spectrum_freq_hz
float32[] spectrum_amp_ma

builtin_interfaces/Time stamp
