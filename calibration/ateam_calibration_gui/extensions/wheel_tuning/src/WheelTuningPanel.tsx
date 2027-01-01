// Copyright 2026 A Team
//
// Wheel current loop tuning panel, a front end for the ateam_calibration
// wheel_tuning node: set up, dry run, run and stop sweeps, and view results.
// It computes nothing itself, so a bag of /wheel_tuning/sweep replays the view.

import { Immutable, MessageEvent, PanelExtensionContext } from "@lichtblick/suite";
import { CSSProperties, ReactElement, ReactNode, useCallback, useEffect, useLayoutEffect, useMemo, useState } from "react";
import { createRoot } from "react-dom/client";

import { Chart, Series } from "./Chart";
import {
  FILTER_LENS,
  GAIN_MODE_GRID,
  GAIN_MODE_PHASE_MARGIN,
  LiveTrace,
  ListSweepsResponse,
  MAX_FREE_SETPOINT_MA,
  MAX_LOCKED_SETPOINT_MA,
  THERMAL_GUARD_ABOVE_MA,
  POINT_STATUS,
  SRV_LIST,
  SRV_LOAD,
  SRV_START,
  SRV_STOP,
  StartSweepResponse,
  SWEEP_STATES,
  SweepConfig,
  SweepResult,
  SweepStatus,
  TOPIC_LINK_ERROR,
  TOPIC_LIVE,
  TOPIC_STATUS,
  TOPIC_SWEEP,
  TuningPoint,
  WHEEL_NAMES,
  fmt,
  parseList,
  toArray,
} from "./types";
import {
  Button,
  Collapsible,
  Field,
  Grid,
  Input,
  Section,
  Select,
  Tabs,
  ThemeContext,
  makeTheme,
  rowStyle,
} from "./ui";

// The match image's tuning (firmware motor-controller/bin/wheel-torque/main.c).
const MATCH_TUNING = { filter_len: 8, kp: 421, ki: 225 };

const FILTER_COLORS: Record<number, string> = {
  32: "#1f77b4",
  16: "#ff7f0e",
  8: "#2ca02c",
  4: "#d62728",
  2: "#9467bd",
};
const OVERLAY_COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b", "#e377c2", "#17becf"];

interface FormState {
  robotId: string;
  wheel: number;
  lockHall: number;
  setpointMa: string;
  stepBaseMa: string;
  stepPeriodMs: string;
  stepCycles: string;
  holdMs: string;
  restMs: string;
  repeats: string;
  filterLens: number[];
  gainMode: number;
  phaseMargins: string;
  kps: string;
  zeros: string;
  ilimV: string;
  antiJitterMa: string;
  modelLmH: string;
  modelROhm: string;
  abortCurrentMa: string;
  abortSpeedRads: string;
  restoreGains: boolean;
  label: string;
}

// Known motors: the constants behind the current loop model (L and R).
const MOTORS = [
  // L from the firmware comments, R the loop resistance measured locked at 800 mA
  { name: "Nanotec DF45 50 W (DF45M024053-A2)", inductanceMh: "0.33", resistanceOhm: "0.88" },
];

const DEFAULT_L_MH = 0.33;
const RANGE_HINT = "list, or start:stop:step as arange (stop excluded)";

const DEFAULT_FORM: FormState = {
  robotId: "",
  wheel: 0,
  lockHall: 1,
  setpointMa: "800",
  stepBaseMa: "0",
  stepPeriodMs: "20",
  stepCycles: "20",
  holdMs: "300",
  restMs: "1000",
  repeats: "1",
  filterLens: [16, 8],
  gainMode: GAIN_MODE_PHASE_MARGIN,
  phaseMargins: "45, 55, 65",
  kps: "0.5, 1, 2",
  zeros: "",
  ilimV: "0",
  antiJitterMa: "0",
  modelLmH: "0",
  modelROhm: "0",
  abortCurrentMa: "0",
  abortSpeedRads: "0",
  restoreGains: true,
  label: "",
};

type SummaryX = "kp_v_per_a" | "model_pm";
type SummaryY =
  | "overshoot_pct"
  | "est_phase_margin_deg"
  | "rise_ms"
  | "bandwidth_hz"
  | "settle_ms"
  | "noise_sd_1ms_ma"
  | "noise_sd_ma"
  | "ripple_ma"
  | "error_ma"
  | "delay_ms"
  | "fall_ms";

// model crossover (Hz) for Kp (V/A); it depends on nothing else but L
const crossover = (kp: number, inductanceMh: number) => (kp * 1000) / (2 * Math.PI * inductanceMh);

// The current loop model, as ateam_controls_analysis.current_loop has it: the
// moving average plus about 1.5 samples of delay at 40 kHz.
const loopDelayS = (n: number) => ((n - 1) / 2 + 1.5) / 40000;
const kpForMargin = (pm: number, n: number, lMh: number) => (((90 - pm) * Math.PI) / 180) * (lMh / 1000) / loopDelayS(n);
const marginForKp = (kp: number, n: number, lMh: number) => 90 - ((kp / (lMh / 1000)) * loopDelayS(n) * 180) / Math.PI;
const EQUIVALENTS_SHOWN = 8;

const SUMMARY_X: Record<SummaryX, { label: string; get: (p: TuningPoint) => number }> = {
  kp_v_per_a: { label: "Kp (V/A) / model crossover (Hz)", get: (p) => p.gains.kp_v_per_a },
  model_pm: { label: "model phase margin (deg)", get: (p) => p.model.phase_margin_deg },
};
const SUMMARY_Y: Record<SummaryY, string> = {
  overshoot_pct: "overshoot (%)",
  est_phase_margin_deg: "phase margin from overshoot (deg)",
  rise_ms: "rise 10-90 (ms)",
  bandwidth_hz: "bandwidth 0.35/rise (Hz)",
  settle_ms: "settling 5% (ms)",
  noise_sd_1ms_ma: "noise sd of 1 ms means (mA)",
  noise_sd_ma: "noise sd per sample (mA)",
  ripple_ma: "largest ripple (mA)",
  error_ma: "steady error (mA)",
  delay_ms: "motor applying step to 10% (ms)",
  fall_ms: "fall 10-90 (ms)",
};

function buildConfig(f: FormState, defaultRobot: number): SweepConfig {
  const num = (s: string, d = 0) => (s.trim() === "" ? d : Number(s));
  return {
    robot_id: f.robotId.trim() === "" ? defaultRobot : Math.trunc(Number(f.robotId)),
    wheel: f.wheel,
    commutation_lock_hall: f.lockHall,
    setpoint_ma: num(f.setpointMa),
    step_base_ma: num(f.stepBaseMa),
    step_period_ms: Math.trunc(num(f.stepPeriodMs)),
    step_cycles: Math.trunc(num(f.stepCycles)),
    hold_ms: Math.trunc(num(f.holdMs)),
    rest_ms: Math.trunc(num(f.restMs)),
    repeats: Math.max(1, Math.trunc(num(f.repeats, 1))),
    filter_lens: [...f.filterLens].sort((a, b) => b - a),
    gain_mode: f.gainMode,
    phase_margin_deg: f.gainMode === GAIN_MODE_PHASE_MARGIN ? parseList(f.phaseMargins) : [],
    kp_v_per_a: f.gainMode === GAIN_MODE_GRID ? parseList(f.kps) : [],
    pi_zero_hz: parseList(f.zeros),
    ilim_v: num(f.ilimV),
    anti_jitter_ma: num(f.antiJitterMa),
    model_inductance_mh: num(f.modelLmH),
    model_resistance_ohm: num(f.modelROhm),
    abort_current_ma: num(f.abortCurrentMa),
    abort_speed_rads: num(f.abortSpeedRads),
    restore_gains: f.restoreGains,
    label: f.label,
  };
}

// Points that ran the same constants (the sweep's repeats), in plan order.
function groupRepeats(points: readonly TuningPoint[]): TuningPoint[][] {
  const groups = new Map<string, TuningPoint[]>();
  for (const p of points) {
    const g = p.gains;
    const key = `${g.filter_len}/${g.kp}/${g.ki}/${g.ilim}/${g.anti_jitter}`;
    const list = groups.get(key);
    if (list) {
      list.push(p);
    } else {
      groups.set(key, [p]);
    }
  }
  return [...groups.values()];
}

// Mean and sample sd (NaN with fewer than two values).
function meanSd(v: number[]): { mean: number; sd: number; n: number } {
  const n = v.length;
  if (n === 0) {
    return { mean: NaN, sd: NaN, n };
  }
  const mean = v.reduce((a, b) => a + b, 0) / n;
  const sd = n > 1 ? Math.sqrt(v.reduce((a, b) => a + (b - mean) ** 2, 0) / (n - 1)) : NaN;
  return { mean, sd, n };
}

function statusName(p: TuningPoint): string {
  return POINT_STATUS[p.status] ?? String(p.status);
}

interface Column {
  label: string;
  // shown without "all columns"
  core?: boolean;
  cell: (p: TuningPoint) => ReactNode;
}

const COLUMNS: readonly Column[] = [
  { label: "#", core: true, cell: (p) => p.index },
  { label: "rep", cell: (p) => p.repeat + 1 },
  { label: "N", core: true, cell: (p) => <span style={{ color: FILTER_COLORS[p.gains.filter_len] }}>{p.gains.filter_len}</span> },
  {
    label: "kP/kI",
    core: true,
    cell: (p) => {
      const g = p.gains;
      const match = g.filter_len === MATCH_TUNING.filter_len && g.kp === MATCH_TUNING.kp && g.ki === MATCH_TUNING.ki;
      return `${g.kp}/${g.ki}${match ? " (match)" : ""}`;
    },
  },
  { label: "Kp (V/A)", cell: (p) => fmt(p.gains.kp_v_per_a, 2) },
  { label: "zero (Hz)", cell: (p) => fmt(p.gains.pi_zero_hz, 0) },
  { label: "model fc (Hz)", cell: (p) => fmt(p.model.crossover_hz, 0) },
  { label: "model PM (deg)", cell: (p) => fmt(p.model.phase_margin_deg, 0) },
  {
    label: "rise (ms)",
    core: true,
    cell: (p) =>
      `${fmt(p.metrics.rise_ms, 2)}${Number.isFinite(p.metrics.rise_ms_sd) ? `±${fmt(p.metrics.rise_ms_sd, 2)}` : ""}`,
  },
  { label: "BW (Hz)", cell: (p) => fmt(p.metrics.bandwidth_hz, 0) },
  { label: "overshoot (%)", core: true, cell: (p) => fmt(p.metrics.overshoot_pct, 0) },
  { label: "PM (deg)", core: true, cell: (p) => fmt(p.metrics.est_phase_margin_deg, 0) },
  { label: "settle (ms)", core: true, cell: (p) => fmt(p.metrics.settle_ms, 1) },
  { label: "delay (ms)", cell: (p) => fmt(p.metrics.delay_ms, 2) },
  { label: "fall (ms)", cell: (p) => fmt(p.metrics.fall_ms, 2) },
  { label: "noise (mA)", core: true, cell: (p) => fmt(p.metrics.noise_sd_1ms_ma, 1) },
  { label: "sample noise (mA)", cell: (p) => fmt(p.metrics.noise_sd_ma, 1) },
  {
    label: "ripple (mA@Hz)",
    cell: (p) =>
      Number.isFinite(p.metrics.ripple_hz) ? `${fmt(p.metrics.ripple_ma, 1)}@${fmt(p.metrics.ripple_hz, 0)}` : "–",
  },
  { label: "error (mA)", cell: (p) => fmt(p.metrics.error_ma, 1) },
  { label: "R (ohm)", cell: (p) => fmt(p.metrics.resistance_ohm, 3) },
  { label: "R rise (%)", core: true, cell: (p) => fmt(p.metrics.resistance_rise_pct, 1) },
  { label: "status", core: true, cell: (p) => `${statusName(p)}${p.reason ? `: ${p.reason}` : ""}` },
];

type PlotTab = "spectrum" | "fall" | "summary";

// the form fields edited as text
type TextKey = { [K in keyof FormState]: FormState[K] extends string ? K : never }[keyof FormState];

function WheelTuningPanel({ context }: { context: PanelExtensionContext }): ReactElement {
  const [renderDone, setRenderDone] = useState<(() => void) | undefined>();
  const [dark, setDark] = useState(false);
  const [status, setStatus] = useState<SweepStatus | undefined>();
  const [sweep, setSweep] = useState<SweepResult | undefined>();
  const [live, setLive] = useState<LiveTrace | undefined>();

  const [form, setForm] = useState<FormState>(DEFAULT_FORM);
  const [plan, setPlan] = useState<{ config: string; resp: StartSweepResponse } | undefined>();
  const [confirmed, setConfirmed] = useState(false);
  const [message, setMessage] = useState<{ text: string; error: boolean } | undefined>();
  const [linkError, setLinkError] = useState("");
  const [busy, setBusy] = useState(false);


  const [selected, setSelected] = useState<number[]>([]);
  const [summaryX, setSummaryX] = useState<SummaryX>("kp_v_per_a");
  const [summaryY, setSummaryY] = useState<SummaryY>("overshoot_pct");
  const [saved, setSaved] = useState<ListSweepsResponse | undefined>();
  const [savedChoice, setSavedChoice] = useState("");
  const [motor, setMotor] = useState(0);
  const [allColumns, setAllColumns] = useState(false);
  const [tab, setTab] = useState<PlotTab>("summary");

  useLayoutEffect(() => {
    context.onRender = (renderState, done) => {
      setRenderDone(() => done);
      if (renderState.colorScheme) {
        setDark(renderState.colorScheme === "dark");
      }
      const frame = renderState.currentFrame as Immutable<MessageEvent[]> | undefined;
      if (!frame) {
        return;
      }
      for (const ev of frame) {
        if (ev.topic === TOPIC_LINK_ERROR) {
          setLinkError((ev.message as { data: string }).data);
        } else if (ev.topic === TOPIC_STATUS) {
          setStatus(ev.message as SweepStatus);
        } else if (ev.topic === TOPIC_SWEEP) {
          setSweep(ev.message as SweepResult);
        } else if (ev.topic === TOPIC_LIVE) {
          setLive(ev.message as LiveTrace);
        }
      }
    };
    context.watch("currentFrame");
    context.watch("colorScheme");
    context.subscribe([{ topic: TOPIC_STATUS }, { topic: TOPIC_SWEEP }, { topic: TOPIC_LIVE }, { topic: TOPIC_LINK_ERROR }]);
  }, [context]);

  useEffect(() => {
    renderDone?.();
  }, [renderDone]);

  const canCall = context.callService !== undefined;
  const call = useCallback(
    async <T,>(service: string, request: unknown): Promise<T | undefined> => {
      if (!context.callService) {
        setMessage({ text: "This data source cannot call services; connect through foxglove_bridge.", error: true });
        return undefined;
      }
      try {
        return (await context.callService(service, request)) as T;
      } catch (e) {
        const text = String(e).includes("has not been advertised")
          ? `The wheel_tuning node is not reachable (${service} is not available). It may still be starting: wait a ` +
            "few seconds and try again. If it stays like this, check the launch terminal for a wheel_tuning_node " +
            "error and that wheel_tuning.launch.py is still running."
          : `${service}: ${String(e)}`;
        setMessage({ text, error: true });
        return undefined;
      }
    },
    [context],
  );

  const defaultRobot = status?.robot_id ?? -1;
  const config = useMemo(() => buildConfig(form, defaultRobot), [form, defaultRobot]);
  const configKey = JSON.stringify(config);
  const planValid = plan !== undefined && plan.config === configKey && plan.resp.success;
  const running = status !== undefined && (status.state === 1 || status.state === 2);
  const locked = form.lockHall !== 0;
  const setpointCeiling = locked ? MAX_LOCKED_SETPOINT_MA : MAX_FREE_SETPOINT_MA;

  const update = <K extends keyof FormState>(key: K, value: FormState[K]) => {
    setForm((f) => ({ ...f, [key]: value }));
    setConfirmed(false);
  };

  const dryRun = async () => {
    setBusy(true);
    const resp = await call<StartSweepResponse>(SRV_START, { config, dry_run: true });
    setBusy(false);
    if (!resp) {
      return;
    }
    setPlan({ config: configKey, resp });
    setMessage(
      resp.success
        ? {
            text: `${resp.point_count} points to run, ${resp.skipped_count} outside the firmware bounds, about ${fmt(resp.estimated_duration_s, 0)} s`,
            error: false,
          }
        : { text: resp.reason, error: true },
    );
  };

  const start = async () => {
    setBusy(true);
    const resp = await call<StartSweepResponse>(SRV_START, { config, dry_run: false });
    setBusy(false);
    setConfirmed(false);
    if (resp) {
      setMessage(resp.success ? { text: `started ${resp.sweep_id}`, error: false } : { text: resp.reason, error: true });
      if (resp.success) {
        setSelected([]);
      }
    }
  };

  const stop = async () => {
    const resp = await call<{ success: boolean; message: string }>(SRV_STOP, {});
    if (resp) {
      setMessage({ text: resp.message, error: false });
    }
  };

  const refreshSaved = async () => {
    const resp = await call<ListSweepsResponse>(SRV_LIST, {});
    if (resp) {
      setSaved(resp);
      setSavedChoice((c) => (resp.sweep_ids.includes(c) ? c : resp.sweep_ids[0] ?? ""));
    }
  };

  // list saved sweeps once the node is up, and again when a sweep finishes
  const nodeUp = status !== undefined;
  useEffect(() => {
    if (canCall && nodeUp) {
      void refreshSaved();
    }
  }, [canCall, nodeUp, sweep?.sweep_id, sweep?.complete]);

  const loadSaved = async () => {
    const resp = await call<{ success: boolean; reason: string }>(SRV_LOAD, { sweep_id: savedChoice });
    if (resp) {
      setMessage(resp.success ? { text: `loaded ${savedChoice}`, error: false } : { text: resp.reason, error: true });
      setSelected([]);
    }
  };

  // ---------------------------------------------------------------- derived plots

  const points = sweep?.points ?? [];
  const measured = points.filter((p) => p.status === 1);

  // the node keeps publishing its last frames after the telemetry stops
  const telemetryOk = status?.telemetry_ok === true;
  const liveSeries: Series[] = useMemo(() => {
    if (!live || !telemetryOk) {
      return [];
    }
    const m = toArray(live.measured_ma);
    const sp = toArray(live.setpoint_ma);
    const t = m.map((_, i) => (i * live.dt_us) / 1000 - (m.length * live.dt_us) / 1000);
    return [
      { name: "setpoint", color: "#888", x: t, y: sp, dashed: true },
      { name: "measured", color: "#1f77b4", x: t, y: m },
    ];
  }, [live, telemetryOk]);

  // With rows selected, overlay those; otherwise every measured point,
  // coloured by filter length, so the plots are never empty after a sweep.
  const overlayAll = selected.length === 0;

  const buildSteps = (fall: boolean): Series[] => {
    const meas = (p: TuningPoint) => toArray(fall ? p.trace_fall_measured_ma : p.trace_measured_ma);
    const sp = (p: TuningPoint) => toArray(fall ? p.trace_fall_setpoint_ma : p.trace_setpoint_ma);
    const out: Series[] = [];
    if (overlayAll) {
      const seen = new Set<number>();
      for (const p of measured) {
        const y = meas(p);
        if (y.length === 0) {
          continue;
        }
        const x = y.map((_, i) => (i * p.trace_dt_us) / 1000 - 1);
        if (out.length === 0) {
          out.push({ name: "setpoint", color: "#888", x, y: sp(p), dashed: true });
        }
        const n = p.gains.filter_len;
        out.push({ name: `N=${n}`, color: FILTER_COLORS[n] ?? "#888", x, y, width: 1, noLegend: seen.has(n) });
        seen.add(n);
      }
      return out;
    }
    for (const [k, idx] of selected.entries()) {
      const p = points[idx];
      const y = p ? meas(p) : [];
      if (!p || y.length === 0) {
        continue;
      }
      const x = y.map((_, i) => (i * p.trace_dt_us) / 1000 - 1);
      if (out.length === 0) {
        out.push({ name: "setpoint", color: "#888", x, y: sp(p), dashed: true });
      }
      out.push({
        name: `#${p.index} N${p.gains.filter_len} ${p.gains.kp}/${p.gains.ki}`,
        color: OVERLAY_COLORS[k % OVERLAY_COLORS.length]!,
        x,
        y,
      });
    }
    return out;
  };
  const stepSeries: Series[] = useMemo(() => buildSteps(false), [selected, points, measured, overlayAll]);
  const fallSeries: Series[] = useMemo(() => buildSteps(true), [selected, points, measured, overlayAll]);
  const hasFalls = fallSeries.some((s) => s.name !== "setpoint");

  const spectrumSeries: Series[] = useMemo(() => {
    if (overlayAll) {
      const seen = new Set<number>();
      return measured
        .filter((p) => p.spectrum_freq_hz.length > 0)
        .map((p) => {
          const n = p.gains.filter_len;
          const s: Series = {
            name: `N=${n}`,
            color: FILTER_COLORS[n] ?? "#888",
            x: toArray(p.spectrum_freq_hz),
            y: toArray(p.spectrum_amp_ma),
            width: 1,
            noLegend: seen.has(n),
          };
          seen.add(n);
          return s;
        });
    }
    return (
      selected
        .map((idx, k) => {
          const p = points[idx];
          return p
            ? {
                name: `#${p.index} N${p.gains.filter_len}`,
                color: OVERLAY_COLORS[k % OVERLAY_COLORS.length]!,
                x: toArray(p.spectrum_freq_hz),
                y: toArray(p.spectrum_amp_ma),
              }
            : undefined;
        })
        .filter((s): s is NonNullable<typeof s> => s !== undefined)
    );
  }, [selected, points, measured, overlayAll]);

  const summarySeries: Series[] = useMemo(() => {
    const out: Series[] = [];
    const getX = SUMMARY_X[summaryX].get;
    for (const n of FILTER_LENS) {
      const groups = groupRepeats(measured.filter((p) => p.gains.filter_len === n));
      const pts = groups
        .map((g) => {
          const ys = g.map((p) => p.metrics[summaryY] ?? NaN).filter(Number.isFinite);
          return { x: getX(g[0]!), ...meanSd(ys) };
        })
        .filter((q) => q.n > 0)
        .sort((a, b) => a.x - b.x);
      if (pts.length > 0) {
        out.push({
          name: `N=${n}`,
          color: FILTER_COLORS[n]!,
          x: pts.map((q) => q.x),
          y: pts.map((q) => q.mean),
          yErr: pts.map((q) => q.sd),
          n: pts.map((q) => q.n),
          mode: "both",
        });
      }
    }
    // the model's own prediction, where it has one for this axis pair
    const lMh = measured[0]?.model.inductance_mh;
    const xs = out.flatMap((q) => q.x).filter(Number.isFinite);
    const ends = xs.length > 0 ? [Math.min(...xs), Math.max(...xs)] : [];
    if (ends.length > 0 && summaryX === "model_pm" && summaryY === "est_phase_margin_deg") {
      out.push({ name: "model (y = x)", color: "#888", x: ends, y: ends, dashed: true });
    }
    if (ends.length > 0 && lMh && summaryX === "kp_v_per_a" && summaryY === "bandwidth_hz") {
      out.push({ name: "model crossover", color: "#888", x: ends, y: ends.map((kp) => crossover(kp, lMh)), dashed: true });
    }
    return out;
  }, [measured, summaryX, summaryY]);

  // the model crossover depends only on Kp and L, so it can share Kp's axis
  const inductanceMh = measured[0]?.model.inductance_mh;
  const crossoverHz = useMemo(
    () => (inductanceMh ? (kp: number) => crossover(kp, inductanceMh) : undefined),
    [inductanceMh],
  );

  const toggle = (idx: number) =>
    setSelected((s) => (s.includes(idx) ? s.filter((i) => i !== idx) : [...s, idx].slice(-8)));

  // what the entered phase margins are as Kp at each filter length, or the reverse
  const byMargin = form.gainMode === GAIN_MODE_PHASE_MARGIN;
  const lMh = Number(form.modelLmH) || DEFAULT_L_MH;
  const entered = parseList(byMargin ? form.phaseMargins : form.kps);
  const equivalents =
    entered.length === 0
      ? []
      : [...form.filterLens]
          .sort((a, b) => b - a)
          .map((n) => ({
            n,
            text:
              entered
                .slice(0, EQUIVALENTS_SHOWN)
                .map((v) => (byMargin ? kpForMargin(v, n, lMh).toFixed(2) : marginForKp(v, n, lMh).toFixed(0)))
                .join(", ") + (entered.length > EQUIVALENTS_SHOWN ? `, … (${entered.length} values)` : ""),
          }));

  const t = useMemo(() => makeTheme(dark), [dark]);
  const stateName = status ? SWEEP_STATES[status.state] ?? String(status.state) : "no status";
  const progress = status && status.point_count > 0 ? status.point_index / status.point_count : 0;
  const columns = allColumns ? COLUMNS : COLUMNS.filter((c) => c.core);
  const plotTab: PlotTab = tab === "fall" && !hasFalls ? "summary" : tab;

  const cell: CSSProperties = { textAlign: "right", padding: "2px 5px", whiteSpace: "nowrap" };
  const head: CSSProperties = { ...cell, position: "sticky", top: 0, background: t.surface, borderBottom: `1px solid ${t.border}` };
  const column: CSSProperties = { display: "flex", flexDirection: "column", gap: 8 };

  const text = (key: TextKey, label: string, hint?: string, placeholder?: string) => (
    <Field label={label} hint={hint}>
      <Input value={form[key]} placeholder={placeholder} onChange={(e) => update(key, e.target.value)} />
    </Field>
  );

  const sweepForm = (
    <Section title="Sweep">
      <div style={column}>
        <Grid>
          <Field label="wheel">
            <Select value={form.wheel} onChange={(e) => update("wheel", Number(e.target.value))}>
              {WHEEL_NAMES.map((w, i) => (
                <option key={w} value={i}>
                  {w}
                </option>
              ))}
            </Select>
          </Field>
          <Field label="rotor">
            <Select value={form.lockHall} onChange={(e) => update("lockHall", Number(e.target.value))}>
              <option value={0}>free</option>
              {[1, 2, 3, 4, 5, 6].map((h) => (
                <option key={h} value={h}>
                  locked, hall {h}
                </option>
              ))}
            </Select>
          </Field>
          {text(
            "setpointMa",
            "setpoint (mA)",
            `max ${setpointCeiling}${locked && Number(form.setpointMa) > THERMAL_GUARD_ABOVE_MA ? ", needs a hold" : ""}`,
          )}
        </Grid>

        <div style={rowStyle}>
          <span style={{ color: t.muted }}>filter N</span>
          {FILTER_LENS.map((n) => (
            <label key={n} style={{ color: FILTER_COLORS[n], display: "flex", gap: 3, alignItems: "center" }}>
              <input
                type="checkbox"
                checked={form.filterLens.includes(n)}
                onChange={(e) =>
                  update("filterLens", e.target.checked ? [...form.filterLens, n] : form.filterLens.filter((v) => v !== n))
                }
              />
              {n}
            </label>
          ))}
        </div>

        <div style={{ display: "grid", gridTemplateColumns: "minmax(170px, 1fr) minmax(220px, 2fr)", gap: 8, alignItems: "start" }}>
          <Field label="gains from">
            <Select value={form.gainMode} onChange={(e) => update("gainMode", Number(e.target.value))}>
              <option value={GAIN_MODE_PHASE_MARGIN}>model phase margins</option>
              <option value={GAIN_MODE_GRID}>Kp grid</option>
            </Select>
          </Field>
          {form.gainMode === GAIN_MODE_PHASE_MARGIN
            ? text("phaseMargins", "phase margins (deg)", RANGE_HINT)
            : text("kps", "Kp (V/A)", RANGE_HINT)}
        </div>
        <span style={{ color: t.muted }}>
          model: PM = 90° − (Kp / L) · delay · 180/π, delay = ((N − 1)/2 + 1.5) / 40 kHz,
          L = {lMh} mH
        </span>
        {equivalents.length > 0 && (
          <div>
            <span style={{ color: t.muted }}>{byMargin ? "gives Kp (V/A)" : "gives phase margin (deg)"}</span>
            {equivalents.map((e) => (
              <div key={e.n}>
                <span style={{ color: FILTER_COLORS[e.n] }}>N={e.n}</span>: {e.text}
              </div>
            ))}
          </div>
        )}

        <details>
          <summary style={{ cursor: "pointer", color: t.muted }}>advanced</summary>
          <div style={{ ...column, marginTop: 8 }}>
            <div style={{ ...rowStyle, alignItems: "flex-end" }}>
              <Field label="motor">
                <Select value={motor} onChange={(e) => setMotor(Number(e.target.value))}>
                  {MOTORS.map((m, i) => (
                    <option key={m.name} value={i}>
                      {m.name}
                    </option>
                  ))}
                </Select>
              </Field>
              <Button
                onClick={() => {
                  const m = MOTORS[motor]!;
                  update("modelLmH", m.inductanceMh);
                  update("modelROhm", m.resistanceOhm);
                }}
              >
                Load motor constants
              </Button>
            </div>
            <Grid>
              {text("stepBaseMa", "step base (mA)", Number(form.stepBaseMa) > 0 ? "rise and fall" : "0: from off")}
              {text("stepPeriodMs", "step period (ms)")}
              {text("stepCycles", "steps")}
              {text("holdMs", "hold (ms)")}
              {text("restMs", "rest (ms)")}
              {text("repeats", "repeats")}
              {text("zeros", "PI zeros (Hz)", undefined, "on R/L pole")}
              {text("robotId", "robot", undefined, String(defaultRobot))}
              {text("abortCurrentMa", "abort (mA)", "0: 1.5 x setpoint")}
              {text("abortSpeedRads", "abort (rad/s)", "0: 10 locked, 150 free")}
              {text("modelLmH", "model L (mH)", "0: 0.33")}
              {text("modelROhm", "model R (ohm)", "0: 0.88")}
              {text("ilimV", "ilim (V)")}
              {text("antiJitterMa", "anti-jitter (mA)")}
              {text("label", "record label")}
            </Grid>
            <label style={{ display: "flex", gap: 4, alignItems: "center" }}>
              <input type="checkbox" checked={form.restoreGains} onChange={(e) => update("restoreGains", e.target.checked)} />
              restore the wheel's constants after
            </label>
          </div>
        </details>

        <div style={{ ...rowStyle, borderTop: `1px solid ${t.border}`, paddingTop: 8 }}>
          <Button disabled={busy || !canCall} onClick={() => void dryRun()}>
            Check plan
          </Button>
          <label style={{ display: "flex", gap: 4, alignItems: "center" }}>
            <input type="checkbox" checked={confirmed} disabled={!planValid || running} onChange={(e) => setConfirmed(e.target.checked)} />
            {locked ? "wheel is locked and clear" : "wheel is clear to spin"}
          </label>
          <Button
            variant="primary"
            disabled={busy || !planValid || !confirmed || running || !canCall}
            onClick={() => void start()}
            style={{ marginLeft: "auto" }}
          >
            Run sweep
          </Button>
        </div>
      </div>
    </Section>
  );

  const planTable = plan && plan.config === configKey && plan.resp.plan.length > 0 && (
    <Section
      title="Plan"
      aside={`${plan.resp.point_count} to run, ${plan.resp.skipped_count} skipped, ~${fmt(plan.resp.estimated_duration_s, 0)} s`}
    >
      <div style={{ maxHeight: 220, overflow: "auto" }}>
        <table style={{ borderCollapse: "collapse", width: "100%" }}>
          <thead>
            <tr>
              {["N", "kP", "kI", "Kp (V/A)", "zero (Hz)", "model fc (Hz)", "model PM (deg)", ""].map((h) => (
                <th key={h} style={head}>
                  {h}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {plan.resp.plan.map((p) => (
              <tr key={p.index} style={{ opacity: p.status === 4 ? 0.5 : 1 }}>
                <td style={{ ...cell, color: FILTER_COLORS[p.gains.filter_len] }}>{p.gains.filter_len}</td>
                <td style={cell}>{p.gains.kp}</td>
                <td style={cell}>{p.gains.ki}</td>
                <td style={cell}>{fmt(p.gains.kp_v_per_a, 2)}</td>
                <td style={cell}>{fmt(p.gains.pi_zero_hz, 0)}</td>
                <td style={cell}>{fmt(p.model.crossover_hz, 0)}</td>
                <td style={cell}>{fmt(p.model.phase_margin_deg, 0)}</td>
                <td style={{ ...cell, textAlign: "left" }}>{p.status === 4 ? `skipped: ${p.reason}` : ""}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
    </Section>
  );

  const savedSweeps = (
    <Collapsible title="Saved sweeps">
      <Select value={savedChoice} onChange={(e) => setSavedChoice(e.target.value)}>
        {(saved?.sweep_ids ?? []).map((id, i) => (
          <option key={id} value={id}>
            {id} {saved?.labels[i] ? `(${saved.labels[i]})` : ""} · {saved?.point_counts[i] ?? 0} points
          </option>
        ))}
      </Select>
      <div style={rowStyle}>
        <Button variant="primary" disabled={!canCall || !savedChoice || running} onClick={() => void loadSaved()}>
          Load
        </Button>
        <Button disabled={!canCall} onClick={() => void refreshSaved()}>
          Refresh
        </Button>
      </div>
    </Collapsible>
  );

  const resultsTable = (
    <Section
      title={sweep ? `${sweep.sweep_id}${sweep.label ? ` · ${sweep.label}` : ""}${sweep.complete ? "" : " · running"}` : "no sweep yet"}
      aside={
        sweep && (
          <span style={rowStyle}>
            <span>
              original {sweep.original_gains.kp}/{sweep.original_gains.ki} N{sweep.original_gains.filter_len} · {measured.length}{" "}
              measured · click rows to compare (up to 8)
            </span>
            <label style={{ display: "flex", gap: 4, alignItems: "center" }}>
              <input type="checkbox" checked={allColumns} onChange={(e) => setAllColumns(e.target.checked)} />
              all columns
            </label>
          </span>
        )
      }
    >
      <div style={{ maxHeight: 420, overflow: "auto" }}>
        <table style={{ borderCollapse: "collapse", width: "100%" }}>
          <thead>
            <tr>
              {columns.map((c) => (
                <th key={c.label} style={{ ...head, textAlign: c.label === "status" ? "left" : "right" }}>
                  {c.label}
                </th>
              ))}
            </tr>
          </thead>
          <tbody>
            {points.map((p, idx) => {
              const sel = selected.indexOf(idx);
              return (
                <tr
                  key={idx}
                  onClick={() => toggle(idx)}
                  title={p.reason}
                  style={{ cursor: "pointer", background: sel >= 0 ? t.selected : undefined, opacity: p.status === 4 ? 0.5 : 1 }}
                >
                  {columns.map((c, i) => (
                    <td
                      key={c.label}
                      style={{
                        ...cell,
                        // the row's overlay colour marks a picked point
                        borderLeft: i === 0 && sel >= 0 ? `3px solid ${OVERLAY_COLORS[sel % OVERLAY_COLORS.length]}` : undefined,
                        textAlign: c.label === "status" ? "left" : "right",
                      }}
                    >
                      {c.cell(p)}
                    </td>
                  ))}
                </tr>
              );
            })}
          </tbody>
        </table>
      </div>
    </Section>
  );

  const plots = (
    <div style={{ border: `1px solid ${t.border}`, borderRadius: 4, padding: 10, background: t.surface }}>
      <Tabs<PlotTab>
        tabs={[
          { key: "summary", label: "Across the sweep" },
          { key: "spectrum", label: "Hold spectrum" },
          ...(hasFalls ? [{ key: "fall" as const, label: "Falling step" }] : []),
        ]}
        active={plotTab}
        onChange={setTab}
      />
      {plotTab === "summary" && (
        <>
          <div style={{ ...rowStyle, marginBottom: 8 }}>
            <Select style={{ width: "auto" }} value={summaryY} onChange={(e) => setSummaryY(e.target.value as SummaryY)}>
              {Object.entries(SUMMARY_Y).map(([k, v]) => (
                <option key={k} value={k}>
                  {v}
                </option>
              ))}
            </Select>
            <span>against</span>
            <Select style={{ width: "auto" }} value={summaryX} onChange={(e) => setSummaryX(e.target.value as SummaryX)}>
              {Object.entries(SUMMARY_X).map(([k, v]) => (
                <option key={k} value={k}>
                  {v.label}
                </option>
              ))}
            </Select>
            <span style={{ color: t.muted }}>
              {(sweep?.config.repeats ?? 1) > 1 ? "mean ± 1 sd across repeats · " : ""}
              model reference: PM (OS) vs model PM, or BW vs Kp
            </span>
          </div>
          <Chart
            series={summarySeries}
            xLabel={SUMMARY_X[summaryX].label}
            xSecondary={summaryX === "kp_v_per_a" ? crossoverHz : undefined}
            yLabel={SUMMARY_Y[summaryY]}
            height={260}
            dark={dark}
          />
        </>
      )}
      {plotTab === "spectrum" && (
        <Chart
          title={overlayAll ? "all points" : "selected"}
          series={spectrumSeries}
          xLabel="frequency (Hz)"
          yLabel="amplitude (mA)"
          height={260}
          logX
          logY
          xRange={[20, 10000]}
          dark={dark}
        />
      )}
      {plotTab === "fall" && (
        <Chart
          title={overlayAll ? "all points" : "selected"}
          series={fallSeries}
          xLabel="time from the motor applying the step (ms)"
          yLabel="current (mA)"
          height={260}
          dark={dark}
        />
      )}
    </div>
  );

  return (
    <ThemeContext.Provider value={t}>
      <div
        style={{
          height: "100%",
          display: "flex",
          flexDirection: "column",
          colorScheme: dark ? "dark" : "light", // native scrollbars and checkboxes
          accentColor: t.accent,
          background: t.bg,
          color: t.fg,
          fontSize: 12,
          fontFamily: "Inter, sans-serif",
        }}
      >
        {/* stays put while the body scrolls, so STOP is always in reach */}
        <div style={{ borderBottom: `1px solid ${t.border}`, padding: 8 }}>
          <div style={{ ...rowStyle, gap: 16 }}>
            <b style={{ fontSize: 14 }}>Wheel current loop tuning</b>
            <span>
              robot {status?.robot_id ?? "?"} · telemetry{" "}
              <span style={{ color: status?.telemetry_ok ? t.ok : t.danger }}>{status?.telemetry_ok ? "ok" : "none"}</span>
            </span>
            <span>
              {stateName}
              {status?.phase ? ` · ${status.phase}` : ""}
              {running ? ` · point ${status.point_index + 1}/${status.point_count} · ${fmt(status.remaining_s, 0)} s left` : ""}
            </span>
            {running && (
              <div style={{ width: 160, height: 8, borderRadius: 4, border: `1px solid ${t.border}` }}>
                <div style={{ width: `${progress * 100}%`, height: "100%", background: t.accent }} />
              </div>
            )}
            {status?.message && !running && <span style={{ color: t.muted }}>{status.message}</span>}
            <Button variant="danger" onClick={() => void stop()} style={{ marginLeft: "auto", padding: "6px 22px" }}>
              STOP
            </Button>
          </div>
          {!canCall && (
            <div style={{ color: t.danger, marginTop: 6 }}>
              This data source cannot call services. Connect to foxglove_bridge (ws://localhost:8765) to run sweeps; recorded results
              still display.
            </div>
          )}
          {canCall && status === undefined && (
            <div style={{ color: t.danger, marginTop: 6 }}>
              Waiting for the wheel_tuning node. If this stays, check the launch terminal: wheel_tuning.launch.py may
              have stopped or failed to start.
            </div>
          )}
          {linkError !== "" && <div style={{ color: t.danger, marginTop: 6 }}>{linkError}</div>}
          {message && <div style={{ color: message.error ? t.danger : t.muted, marginTop: 6 }}>{message.text}</div>}
        </div>

        <div style={{ flex: 1, overflow: "auto", padding: 8, display: "flex", gap: 8, flexWrap: "wrap", alignItems: "flex-start" }}>
          <div style={{ ...column, flex: "1 1 560px", minWidth: 300 }}>
            {sweepForm}
            {planTable}
            {resultsTable}
            {savedSweeps}
          </div>
          <div style={{ ...column, flex: "1 1 520px", minWidth: 420 }}>
            <Section>
              {liveSeries.length === 0 ? (
                <span style={{ color: t.muted }}>live current: no telemetry</span>
              ) : (
                <Chart
                  title={`live: robot ${live?.robot_id ?? "?"} ${live ? WHEEL_NAMES[live.wheel] ?? "" : ""}${
                    live?.armed ? " · armed" : ""
                  }${live?.commutation_locked ? " · locked" : ""} · ${fmt(live?.speed_rads, 1)} rad/s · ${fmt(live?.vcmd_mv, 0)} mV`}
                  series={liveSeries}
                  xLabel="time (ms)"
                  yLabel="current (mA)"
                  height={150}
                  dark={dark}
                />
              )}
            </Section>
            <Section title="Step response" aside={overlayAll ? "all points" : "selected rows"}>
              <Chart
                series={stepSeries}
                xLabel="time from the motor applying the step (ms)"
                yLabel="current (mA)"
                height={260}
                dark={dark}
              />
            </Section>
            {plots}
          </div>
        </div>
      </div>
    </ThemeContext.Provider>
  );
}

export function initWheelTuningPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<WheelTuningPanel context={context} />);
  return () => {
    root.unmount();
  };
}
