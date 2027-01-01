# Measured response of one tuning point, from 20 kHz telemetry of the
# loop's filtered current. NaN where not measured.

# averaged rising steps, step base to setpoint
uint32 steps
# from the start of the 1 ms block in which the motor echoed the step to its
# 10 % point; includes up to 1 ms of block phase, fixed for a boot
float64 delay_ms
float64 rise_ms              # 10 to 90 %
float64 overshoot_pct
float64 settle_ms            # from the 10 % crossing until it stays within 5 %
float64 peak_ma
float64 bandwidth_hz         # 0.35 / rise time
float64 est_phase_margin_deg # second-order reading of the overshoot
# spread of single steps around the average
float64 rise_ms_sd
float64 overshoot_pct_sd

# averaged falling steps, setpoint to base; only with a step base above 0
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
float64 resistance_ohm       # vcmd / mean; winding resistance when locked
float64 resistance_rise_pct  # over the sweep's first point; copper is 0.39 %/C

float64 max_speed_rads
