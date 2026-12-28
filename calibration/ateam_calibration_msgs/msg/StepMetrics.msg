# Measured response of one tuning point. Times are from telemetry at 20 kHz
# (each sample averages two 40 kHz loop samples of the filtered current the
# loop itself sees). NaN where a metric could not be measured.

# step train: rising steps from the step base (0 by default) to the setpoint,
# averaged
uint32 steps
# from the start of the 1 ms sample block in which the motor applied the step
# (its echoed setpoint) to 10 % of the step; includes where in that block the
# motor applied it (up to 1 ms, fixed for a boot)
float64 delay_ms
float64 rise_ms              # 10 to 90 %
float64 overshoot_pct
float64 settle_ms            # from the 10 % crossing until it stays within 5 %
float64 peak_ma
# 0.35 / rise time; a first-order reading of the closed loop bandwidth
float64 bandwidth_hz
# phase margin implied by the overshoot for a second-order loop; NaN with no overshoot
float64 est_phase_margin_deg
# spread of the single-step values around the averaged step
float64 rise_ms_sd
float64 overshoot_pct_sd

# step train with a step base: falling steps from the setpoint to the base,
# averaged; times as above. Not measured from a 0 base (the output turns off).
uint32 fall_steps
float64 fall_delay_ms
float64 fall_ms              # 10 to 90 % of the fall
float64 fall_overshoot_pct   # undershoot below the base, % of the step
float64 fall_settle_ms

# hold at the setpoint
float64 mean_ma
float64 error_ma             # mean minus setpoint
float64 noise_sd_ma          # per 20 kHz sample
float64 noise_sd_1ms_ma      # of 1 ms means
float64 ripple_hz            # largest spectral peak above 20 Hz
float64 ripple_ma            # its amplitude
float64 vcmd_mv              # mean commanded motor voltage
float64 resistance_ohm       # vcmd / mean; the loop resistance in commutation lock
# resistance against the sweep's first measured point; copper rises about
# 0.39 %/C
float64 resistance_rise_pct

float64 max_speed_rads       # largest wheel speed seen during the point
