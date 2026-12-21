# First-order model of the current loop: the PI zero against the motor's R/L
# pole, crossover at Kp / L, and a pure delay from the moving average plus
# about 1.5 samples. An estimate for choosing test points, which the measured
# StepMetrics check.

float64 inductance_mh
float64 resistance_ohm
float64 loop_delay_us
float64 plant_pole_hz
float64 crossover_hz
float64 phase_margin_deg
