# A current loop sweep on one wheel of one robot on the bench.

int32 robot_id
uint8 wheel                    # 0 FL, 1 BL, 2 BR, 3 FR
# 0 runs the wheel free. 1..6 locks commutation at that hall code's step, so the
# rotor aligns and holds still (no back EMF); the sweep aligns it first at low
# current and unlocks at the end.
uint8 commutation_lock_hall

float64 setpoint_ma            # step height; at most 400 free, 800 locked
uint32 step_period_ms          # step train period; on for the second half
uint32 step_cycles             # steps per point
uint32 hold_ms                 # hold at the setpoint after the steps, for noise; 0 skips
uint32 rest_ms                 # off between points
uint32 repeats                 # runs of each point

int32[] filter_lens            # each a power of two, 2..32

uint8 GAIN_MODE_PHASE_MARGIN = 0   # per filter length, Kp for each target from the model
uint8 GAIN_MODE_GRID = 1           # every kp_v_per_a with every pi_zero_hz
uint8 gain_mode
float64[] phase_margin_deg
float64[] kp_v_per_a
float64[] pi_zero_hz           # Ki = Kp * 2 pi zero; 0 puts the zero on the model R/L pole
float64 ilim_v                 # 0 for full scale
float64 anti_jitter_ma

float64 model_inductance_mh    # 0 for the default
float64 model_resistance_ohm   # 0 for the default

float64 abort_current_ma       # 3 frames with a mean above this abort; 0 for 1.5 x setpoint
float64 abort_speed_rads       # 0 for the default: 10 rad/s locked, 150 free

bool restore_gains             # write the wheel's original constants back at the end
string label
