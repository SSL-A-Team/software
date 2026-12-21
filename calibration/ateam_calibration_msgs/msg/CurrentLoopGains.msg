# A wheel motor's current loop constants as the motor holds them (raw fixed
# point, see MOTOR_CURRENT_PI in robot_parameters.h), and the same in
# physical units. 1 count per count is 2.8 V/A.

int32 kp            # S07F10: Kp = kp / 1024 * 2.8 V/A
int32 ki            # S05F13 per 40 kHz sample: Ki = ki / 8192 * 40000 * 2.8 V/(A s)
int32 ilim          # integrator clamp, output counts (4095 = 25.2 V)
int32 anti_jitter   # current counts (455 = 1 A); 0 disables
int32 filter_len    # current moving average length, 40 kHz samples (2..32, power of two)

float64 kp_v_per_a
float64 ki_v_per_as
float64 pi_zero_hz  # Ki / Kp / 2 pi
float64 ilim_v
float64 anti_jitter_ma
