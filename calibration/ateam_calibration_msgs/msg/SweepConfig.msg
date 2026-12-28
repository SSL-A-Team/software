# A current loop sweep on one wheel of one robot on the bench.

int32 robot_id
uint8 wheel                    # 0 FL, 1 BL, 2 BR, 3 FR
# 0 runs the wheel free. 1..6 locks commutation at that hall code's step, so the
# rotor aligns and holds still (no back EMF); the sweep aligns it first at low
# current and unlocks at the end.
uint8 commutation_lock_hall

float64 setpoint_ma            # step top; at most 400 free, 2400 locked
# Step bottom: the bench's STEP_TRAIN runs setpoint_ma for the first half of
# each period and this for the second. 0 steps from off. Above 0 (and below
# setpoint_ma) the falling edge is the loop pulling the current down to the
# base rather than the output turning off, and is measured too; the train runs
# one extra period, since its first rise starts from 0.
float64 step_base_ma
uint32 step_period_ms          # step train period
uint32 step_cycles             # steps per point
# hold at the setpoint after the steps, for noise and the winding resistance;
# 0 skips. Locked above 800 mA a hold of at least 100 ms is required: each
# point's resistance is compared with the sweep's first, and a rise over 10 %
# (about 25 C of copper heating) stops the sweep.
uint32 hold_ms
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
