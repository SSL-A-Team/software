// Copyright 2026 A Team
//
// ateam_calibration_msgs as foxglove_bridge delivers them. Arrays may arrive
// typed or plain, so read them through toArray().

export type NumArray = ArrayLike<number>;

export const WHEEL_NAMES = ["FL", "BL", "BR", "FR"] as const;
export const FILTER_LENS = [2, 4, 8, 16, 32] as const;

export const MAX_FREE_SETPOINT_MA = 400;
export const MAX_LOCKED_SETPOINT_MA = 2400;
// locked above this, the node watches the winding resistance and needs a hold
export const THERMAL_GUARD_ABOVE_MA = 800;

export const TOPIC_STATUS = "/wheel_tuning/status";
export const TOPIC_SWEEP = "/wheel_tuning/sweep";
export const TOPIC_LIVE = "/wheel_tuning/live";
// why the USB bridge is ignoring the robot (std_msgs/String, empty when it is not)
export const TOPIC_LINK_ERROR = "/usb_bridge/error";
export const SRV_START = "/wheel_tuning/start_sweep";
export const SRV_STOP = "/wheel_tuning/stop";
export const SRV_LIST = "/wheel_tuning/list_sweeps";
export const SRV_LOAD = "/wheel_tuning/load_sweep";

export interface CurrentLoopGains {
  kp: number;
  ki: number;
  ilim: number;
  anti_jitter: number;
  filter_len: number;
  kp_v_per_a: number;
  ki_v_per_as: number;
  pi_zero_hz: number;
  ilim_v: number;
  anti_jitter_ma: number;
}

export interface CurrentLoopModel {
  inductance_mh: number;
  resistance_ohm: number;
  loop_delay_us: number;
  plant_pole_hz: number;
  crossover_hz: number;
  phase_margin_deg: number;
}

export interface StepMetrics {
  steps: number;
  delay_ms: number;
  rise_ms: number;
  overshoot_pct: number;
  settle_ms: number;
  peak_ma: number;
  bandwidth_hz: number;
  est_phase_margin_deg: number;
  rise_ms_sd: number;
  overshoot_pct_sd: number;
  // with a step base; absent in older records
  fall_steps?: number;
  fall_delay_ms?: number;
  fall_ms?: number;
  fall_overshoot_pct?: number;
  fall_settle_ms?: number;
  mean_ma: number;
  error_ma: number;
  noise_sd_ma: number;
  noise_sd_1ms_ma: number;
  ripple_hz: number;
  ripple_ma: number;
  vcmd_mv: number;
  resistance_ohm: number;
  resistance_rise_pct?: number;
  max_speed_rads: number;
}

export const POINT_STATUS = ["pending", "ok", "aborted", "failed", "skipped"] as const;

export interface TuningPoint {
  index: number;
  repeat: number;
  status: number;
  reason: string;
  gains: CurrentLoopGains;
  model: CurrentLoopModel;
  metrics: StepMetrics;
  trace_dt_us: number;
  trace_setpoint_ma: NumArray;
  trace_measured_ma: NumArray;
  trace_fall_setpoint_ma?: NumArray;
  trace_fall_measured_ma?: NumArray;
  spectrum_freq_hz: NumArray;
  spectrum_amp_ma: NumArray;
}

export const GAIN_MODE_PHASE_MARGIN = 0;
export const GAIN_MODE_GRID = 1;

export interface SweepConfig {
  robot_id: number;
  wheel: number;
  commutation_lock_hall: number;
  setpoint_ma: number;
  step_base_ma: number;
  step_period_ms: number;
  step_cycles: number;
  hold_ms: number;
  rest_ms: number;
  repeats: number;
  filter_lens: number[];
  gain_mode: number;
  phase_margin_deg: number[];
  kp_v_per_a: number[];
  pi_zero_hz: number[];
  ilim_v: number;
  anti_jitter_ma: number;
  model_inductance_mh: number;
  model_resistance_ohm: number;
  abort_current_ma: number;
  abort_speed_rads: number;
  restore_gains: boolean;
  label: string;
}

export interface SweepResult {
  sweep_id: string;
  label: string;
  saved_path: string;
  config: SweepConfig;
  original_gains: CurrentLoopGains;
  points: TuningPoint[];
  complete: boolean;
}

export const SWEEP_STATES = ["idle", "running", "stopping", "done", "failed", "aborted"] as const;

export interface SweepStatus {
  state: number;
  sweep_id: string;
  point_index: number;
  point_count: number;
  phase: string;
  message: string;
  elapsed_s: number;
  remaining_s: number;
  telemetry_ok: boolean;
  robot_id: number;
}

export interface LiveTrace {
  robot_id: number;
  wheel: number;
  dt_us: number;
  setpoint_ma: NumArray;
  measured_ma: NumArray;
  speed_rads: number;
  vcmd_mv: number;
  armed: boolean;
  commutation_locked: boolean;
}

export interface StartSweepResponse {
  success: boolean;
  reason: string;
  sweep_id: string;
  point_count: number;
  skipped_count: number;
  estimated_duration_s: number;
  plan: TuningPoint[];
}

export interface ListSweepsResponse {
  sweep_ids: string[];
  labels: string[];
  point_counts: NumArray;
}

export function toArray(a: NumArray | undefined): number[] {
  return a ? Array.from(a) : [];
}

export function fmt(v: number | undefined, digits = 1): string {
  if (v === undefined || !Number.isFinite(v)) {
    return "–";
  }
  return v.toFixed(digits);
}

// One past the node's point limit, so an oversized range is still refused by the node.
const MAX_RANGE_VALUES = 401;

// "start:stop" or "start:stop:step" as Python's range: stop is excluded and step
// defaults to 1. Decimals are allowed. Anything else gives no values.
function expandRange(text: string): number[] {
  const parts = text.split(":").map((p) => (p === "" ? NaN : Number(p)));
  const [start, stop, step = 1] = parts;
  if (parts.length > 3 || start === undefined || stop === undefined || step === 0) {
    return [];
  }
  // the tolerance keeps 0.1:0.4:0.1 from including 0.4
  const count = Math.min(Math.ceil((stop - start) / step - 1e-9), MAX_RANGE_VALUES);
  if (!Number.isFinite(count) || count <= 0) {
    return [];
  }
  return Array.from({ length: count }, (_, i) => Number((start + i * step).toPrecision(12)));
}

/** Parse "30, 40 50" or ranges such as "30:60:5" or "0.5:2.5:0.5" into numbers; bad entries are dropped. */
export function parseList(text: string): number[] {
  return text
    .split(/[\s,;]+/)
    .filter((s) => s.length > 0)
    .flatMap((s) => (s.includes(":") ? expandRange(s) : [Number(s)]))
    .filter((v) => Number.isFinite(v));
}
