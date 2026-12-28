// Copyright 2026 A Team
//
// Wheel current loop tuning panel.
//
// Front end for the ateam_calibration wheel_tuning node: set up a sweep of
// current loop constants and filter lengths in physical units (the node does
// the fixed point conversion and the bounds, and the panel shows both before
// anything runs), dry run it to see the plan, run and stop it, and look at the
// results: per point step response, spectrum and metrics, and the metrics
// across the sweep against the model.
//
// The panel computes nothing itself. Everything goes through the node's
// services and topics, so a bag of /wheel_tuning/sweep replays the same view.

import { Immutable, MessageEvent, PanelExtensionContext } from "@lichtblick/suite";
import { CSSProperties, ReactElement, useCallback, useEffect, useLayoutEffect, useMemo, useState } from "react";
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
  PreviewGainsResponse,
  SRV_LIST,
  SRV_LOAD,
  SRV_PREVIEW,
  SRV_START,
  SRV_STOP,
  StartSweepResponse,
  SWEEP_STATES,
  SweepConfig,
  SweepResult,
  SweepStatus,
  TOPIC_LIVE,
  TOPIC_STATUS,
  TOPIC_SWEEP,
  TuningPoint,
  WHEEL_NAMES,
  fmt,
  parseList,
  toArray,
} from "./types";

// The match image's current loop tuning (firmware motor-controller/bin/wheel-torque/main.c):
// marked in the results table.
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

type SummaryX = "kp_v_per_a" | "model_pm" | "model_fc";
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

const SUMMARY_X: Record<SummaryX, { label: string; get: (p: TuningPoint) => number }> = {
  kp_v_per_a: { label: "Kp (V/A)", get: (p) => p.gains.kp_v_per_a },
  model_pm: { label: "model phase margin (deg)", get: (p) => p.model.phase_margin_deg },
  model_fc: { label: "model crossover (Hz)", get: (p) => p.model.crossover_hz },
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
  const [busy, setBusy] = useState(false);

  const [calc, setCalc] = useState({ kp: "2.07", zero: "", n: 8 });
  const [calcResp, setCalcResp] = useState<PreviewGainsResponse | undefined>();

  const [selected, setSelected] = useState<number[]>([]);
  const [summaryX, setSummaryX] = useState<SummaryX>("kp_v_per_a");
  const [summaryY, setSummaryY] = useState<SummaryY>("overshoot_pct");
  const [saved, setSaved] = useState<ListSweepsResponse | undefined>();
  const [savedChoice, setSavedChoice] = useState("");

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
        if (ev.topic === TOPIC_STATUS) {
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
    context.subscribe([{ topic: TOPIC_STATUS }, { topic: TOPIC_SWEEP }, { topic: TOPIC_LIVE }]);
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
        setMessage({ text: `${service}: ${String(e)}`, error: true });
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

  const convert = async () => {
    const resp = await call<PreviewGainsResponse>(SRV_PREVIEW, {
      kp_v_per_a: Number(calc.kp),
      pi_zero_hz: calc.zero.trim() === "" ? 0 : Number(calc.zero),
      ilim_v: Number(form.ilimV) || 0,
      anti_jitter_ma: Number(form.antiJitterMa) || 0,
      filter_len: calc.n,
      model_inductance_mh: Number(form.modelLmH) || 0,
      model_resistance_ohm: Number(form.modelROhm) || 0,
    });
    setCalcResp(resp);
  };

  const refreshSaved = async () => {
    const resp = await call<ListSweepsResponse>(SRV_LIST, {});
    if (resp) {
      setSaved(resp);
      setSavedChoice(resp.sweep_ids[0] ?? "");
    }
  };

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

  const liveSeries: Series[] = useMemo(() => {
    if (!live) {
      return [];
    }
    const m = toArray(live.measured_ma);
    const sp = toArray(live.setpoint_ma);
    const t = m.map((_, i) => (i * live.dt_us) / 1000 - (m.length * live.dt_us) / 1000);
    return [
      { name: "setpoint", color: "#888", x: t, y: sp, dashed: true },
      { name: "measured", color: "#1f77b4", x: t, y: m },
    ];
  }, [live]);

  // With rows selected, overlay those; otherwise every measured point,
  // coloured by filter length, so the plots are never empty after a sweep.
  const overlayAll = selected.length === 0;

  // rising steps, and with a step base the falling ones, from one builder
  const buildSteps = (fall: boolean): Series[] => {
    const meas = (p: TuningPoint) => toArray(fall ? p.trace_fall_measured_ma : p.trace_measured_ma);
    const sp = (p: TuningPoint) => toArray(fall ? p.trace_fall_setpoint_ma : p.trace_setpoint_ma);
    const out: Series[] = [];
    if (overlayAll) {
      const seen = new Set<number>();
      let first = true;
      measured.forEach((p) => {
        const y = meas(p);
        if (y.length === 0) {
          return;
        }
        const x = y.map((_, i) => (i * p.trace_dt_us) / 1000 - 1);
        if (first) {
          out.push({ name: "setpoint", color: "#888", x, y: sp(p), dashed: true });
          first = false;
        }
        const n = p.gains.filter_len;
        out.push({ name: `N=${n}`, color: FILTER_COLORS[n] ?? "#888", x, y, width: 1, noLegend: seen.has(n) });
        seen.add(n);
      });
      return out;
    }
    selected.forEach((idx, k) => {
      const p = points[idx];
      const y = p ? meas(p) : [];
      if (!p || y.length === 0) {
        return;
      }
      const x = y.map((_, i) => (i * p.trace_dt_us) / 1000 - 1);
      if (!out.some((q) => q.name === "setpoint")) {
        out.push({ name: "setpoint", color: "#888", x, y: sp(p), dashed: true });
      }
      out.push({
        name: `#${p.index} N${p.gains.filter_len} ${p.gains.kp}/${p.gains.ki}`,
        color: OVERLAY_COLORS[k % OVERLAY_COLORS.length]!,
        x,
        y,
      });
    });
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
    const ref =
      (summaryX === "model_pm" && summaryY === "est_phase_margin_deg") ||
      (summaryX === "model_fc" && summaryY === "bandwidth_hz");
    if (ref && out.length > 0) {
      const xs = out.flatMap((s) => s.x).filter(Number.isFinite);
      const lo = Math.min(...xs);
      const hi = Math.max(...xs);
      out.push({ name: "model (y = x)", color: "#888", x: [lo, hi], y: [lo, hi], dashed: true });
    }
    return out;
  }, [measured, summaryX, summaryY]);

  const toggle = (idx: number) =>
    setSelected((s) => (s.includes(idx) ? s.filter((i) => i !== idx) : [...s, idx].slice(-8)));

  // ---------------------------------------------------------------- styles

  const fg = dark ? "#ddd" : "#222";
  const border = dark ? "#555" : "#ccc";
  const section: CSSProperties = { border: `1px solid ${border}`, borderRadius: 4, padding: 8, marginBottom: 8 };
  const input: CSSProperties = { width: 70, background: "transparent", color: fg, border: `1px solid ${border}` };
  const wide: CSSProperties = { ...input, width: 140 };
  const row: CSSProperties = { display: "flex", gap: 8, alignItems: "center", flexWrap: "wrap", marginBottom: 4 };
  const th: CSSProperties = { textAlign: "right", padding: "2px 6px", borderBottom: `1px solid ${border}`, whiteSpace: "nowrap" };
  const td: CSSProperties = { textAlign: "right", padding: "1px 6px", whiteSpace: "nowrap" };
  const field = (label: string, el: ReactElement) => (
    <label style={{ display: "flex", gap: 4, alignItems: "center" }}>
      <span>{label}</span>
      {el}
    </label>
  );

  const stateName = status ? SWEEP_STATES[status.state] ?? String(status.state) : "no status";
  const progress = status && status.point_count > 0 ? status.point_index / status.point_count : 0;

  return (
    <div style={{ padding: 8, height: "100%", overflow: "auto", color: fg, fontSize: 12, fontFamily: "sans-serif" }}>
      {/* ---------------------------------------------------------------- header */}
      <div style={{ ...section, display: "flex", gap: 12, alignItems: "center", flexWrap: "wrap" }}>
        <b>Wheel current loop tuning</b>
        <span>
          robot {status?.robot_id ?? "?"} · telemetry{" "}
          <span style={{ color: status?.telemetry_ok ? "#2ca02c" : "#d62728" }}>
            {status?.telemetry_ok ? "ok" : "none"}
          </span>
        </span>
        <span>
          {stateName}
          {status?.phase ? ` · ${status.phase}` : ""}
          {running ? ` · point ${status.point_index + 1}/${status.point_count} · ${fmt(status.remaining_s, 0)} s left` : ""}
        </span>
        {running && (
          <div style={{ width: 160, height: 8, border: `1px solid ${border}` }}>
            <div style={{ width: `${progress * 100}%`, height: "100%", background: "#1f77b4" }} />
          </div>
        )}
        {status?.message && !running && <span>{status.message}</span>}
        <button
          onClick={() => void stop()}
          style={{ marginLeft: "auto", background: "#d62728", color: "white", fontWeight: "bold", border: "none", padding: "4px 14px" }}
        >
          STOP
        </button>
      </div>
      {!canCall && (
        <div style={{ ...section, color: "#d62728" }}>
          This data source cannot call services. Connect to foxglove_bridge (ws://localhost:8765) to run sweeps;
          recorded results still display.
        </div>
      )}
      {message && (
        <div style={{ ...section, color: message.error ? "#d62728" : fg }}>{message.text}</div>
      )}

      <div style={{ display: "flex", gap: 8, flexWrap: "wrap", alignItems: "flex-start" }}>
        {/* ---------------------------------------------------------------- setup */}
        <div style={{ flex: "1 1 380px", minWidth: 340 }}>
          <div style={section}>
            <b>Sweep</b>
            <div style={row}>
              {field(
                "robot",
                <input style={input} placeholder={String(defaultRobot)} value={form.robotId} onChange={(e) => update("robotId", e.target.value)} />,
              )}
              {field(
                "wheel",
                <select value={form.wheel} onChange={(e) => update("wheel", Number(e.target.value))}>
                  {WHEEL_NAMES.map((w, i) => (
                    <option key={w} value={i}>
                      {w}
                    </option>
                  ))}
                </select>,
              )}
              {field(
                "rotor",
                <select value={form.lockHall} onChange={(e) => update("lockHall", Number(e.target.value))}>
                  <option value={0}>free</option>
                  {[1, 2, 3, 4, 5, 6].map((h) => (
                    <option key={h} value={h}>
                      locked, hall {h}
                    </option>
                  ))}
                </select>,
              )}
            </div>
            <div style={row}>
              {field("setpoint mA", <input style={input} value={form.setpointMa} onChange={(e) => update("setpointMa", e.target.value)} />)}
              <span style={{ opacity: 0.7 }}>
                max {setpointCeiling}
                {locked && Number(form.setpointMa) > THERMAL_GUARD_ABOVE_MA ? "; heating guard on, needs a hold" : ""}
              </span>
              {field("step base mA", <input style={input} value={form.stepBaseMa} onChange={(e) => update("stepBaseMa", e.target.value)} />)}
              <span style={{ opacity: 0.7 }}>{Number(form.stepBaseMa) > 0 ? "node timed, rise and fall" : "0: from off"}</span>
              {field("step period ms", <input style={input} value={form.stepPeriodMs} onChange={(e) => update("stepPeriodMs", e.target.value)} />)}
              {field("steps", <input style={input} value={form.stepCycles} onChange={(e) => update("stepCycles", e.target.value)} />)}
            </div>
            <div style={row}>
              {field("hold ms", <input style={input} value={form.holdMs} onChange={(e) => update("holdMs", e.target.value)} />)}
              {field("rest ms", <input style={input} value={form.restMs} onChange={(e) => update("restMs", e.target.value)} />)}
              {field("repeats", <input style={input} value={form.repeats} onChange={(e) => update("repeats", e.target.value)} />)}
            </div>
            <div style={row}>
              <span>filter N</span>
              {FILTER_LENS.map((n) => (
                <label key={n} style={{ color: FILTER_COLORS[n] }}>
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
            <div style={row}>
              <label>
                <input type="radio" checked={form.gainMode === GAIN_MODE_PHASE_MARGIN} onChange={() => update("gainMode", GAIN_MODE_PHASE_MARGIN)} />
                model phase margins (deg)
              </label>
              <input style={wide} value={form.phaseMargins} disabled={form.gainMode !== GAIN_MODE_PHASE_MARGIN} onChange={(e) => update("phaseMargins", e.target.value)} />
            </div>
            <div style={row}>
              <label>
                <input type="radio" checked={form.gainMode === GAIN_MODE_GRID} onChange={() => update("gainMode", GAIN_MODE_GRID)} />
                Kp grid (V/A)
              </label>
              <input style={wide} value={form.kps} disabled={form.gainMode !== GAIN_MODE_GRID} onChange={(e) => update("kps", e.target.value)} />
            </div>
            <div style={row}>
              {field(
                "PI zeros Hz",
                <input style={wide} placeholder="blank: on R/L pole" value={form.zeros} onChange={(e) => update("zeros", e.target.value)} />,
              )}
            </div>
            <details>
              <summary>limits, model and integrator</summary>
              <div style={row}>
                {field("abort mA", <input style={input} placeholder="1.5 x sp" value={form.abortCurrentMa} onChange={(e) => update("abortCurrentMa", e.target.value)} />)}
                {field("abort rad/s", <input style={input} value={form.abortSpeedRads} onChange={(e) => update("abortSpeedRads", e.target.value)} />)}
                <span style={{ opacity: 0.7 }}>0: defaults (10 locked, 150 free)</span>
              </div>
              <div style={row}>
                {field("model L mH", <input style={input} value={form.modelLmH} onChange={(e) => update("modelLmH", e.target.value)} />)}
                {field("R ohm", <input style={input} value={form.modelROhm} onChange={(e) => update("modelROhm", e.target.value)} />)}
                <span style={{ opacity: 0.7 }}>0: 0.33 mH, 0.88 ohm</span>
              </div>
              <div style={row}>
                {field("ilim V", <input style={input} value={form.ilimV} onChange={(e) => update("ilimV", e.target.value)} />)}
                {field("anti-jitter mA", <input style={input} value={form.antiJitterMa} onChange={(e) => update("antiJitterMa", e.target.value)} />)}
              </div>
            </details>
            <div style={row}>
              <label>
                <input type="checkbox" checked={form.restoreGains} onChange={(e) => update("restoreGains", e.target.checked)} />
                restore the wheel's constants after
              </label>
              {field("label", <input style={wide} value={form.label} onChange={(e) => update("label", e.target.value)} />)}
            </div>
            <div style={row}>
              <button disabled={busy || !canCall} onClick={() => void dryRun()}>
                Check plan
              </button>
              <label>
                <input type="checkbox" checked={confirmed} disabled={!planValid || running} onChange={(e) => setConfirmed(e.target.checked)} />
                {locked ? "wheel is locked and clear" : "wheel is clear to spin"}
              </label>
              <button
                disabled={busy || !planValid || !confirmed || running || !canCall}
                onClick={() => void start()}
                style={{ fontWeight: "bold" }}
              >
                Run sweep
              </button>
            </div>
          </div>

          {plan && plan.config === configKey && plan.resp.plan.length > 0 && (
            <div style={section}>
              <b>Plan</b> ({plan.resp.point_count} to run, {plan.resp.skipped_count} skipped, ~{fmt(plan.resp.estimated_duration_s, 0)} s)
              <div style={{ maxHeight: 220, overflow: "auto" }}>
                <table style={{ borderCollapse: "collapse" }}>
                  <thead>
                    <tr>
                      {["N", "kP", "kI", "Kp V/A", "zero Hz", "model fc Hz", "model PM", ""].map((h) => (
                        <th key={h} style={th}>
                          {h}
                        </th>
                      ))}
                    </tr>
                  </thead>
                  <tbody>
                    {plan.resp.plan.map((p) => (
                      <tr key={p.index} style={{ opacity: p.status === 4 ? 0.5 : 1 }}>
                        <td style={{ ...td, color: FILTER_COLORS[p.gains.filter_len] }}>{p.gains.filter_len}</td>
                        <td style={td}>{p.gains.kp}</td>
                        <td style={td}>{p.gains.ki}</td>
                        <td style={td}>{fmt(p.gains.kp_v_per_a, 2)}</td>
                        <td style={td}>{fmt(p.gains.pi_zero_hz, 0)}</td>
                        <td style={td}>{fmt(p.model.crossover_hz, 0)}</td>
                        <td style={td}>{fmt(p.model.phase_margin_deg, 0)}</td>
                        <td style={{ ...td, textAlign: "left" }}>{p.status === 4 ? `skipped: ${p.reason}` : ""}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}

          <div style={section}>
            <b>Gain converter</b> (physical units to the motor's fixed point)
            <div style={row}>
              {field("Kp V/A", <input style={input} value={calc.kp} onChange={(e) => setCalc({ ...calc, kp: e.target.value })} />)}
              {field("zero Hz", <input style={input} placeholder="R/L pole" value={calc.zero} onChange={(e) => setCalc({ ...calc, zero: e.target.value })} />)}
              {field(
                "N",
                <select value={calc.n} onChange={(e) => setCalc({ ...calc, n: Number(e.target.value) })}>
                  {FILTER_LENS.map((n) => (
                    <option key={n} value={n}>
                      {n}
                    </option>
                  ))}
                </select>,
              )}
              <button disabled={!canCall} onClick={() => void convert()}>
                Convert
              </button>
            </div>
            {calcResp && (
              <div>
                <div style={{ color: calcResp.in_bounds ? "#2ca02c" : "#d62728" }}>
                  {calcResp.in_bounds ? "in bounds" : `out of bounds: ${calcResp.reason}`}
                </div>
                <div>
                  MOTOR_CURRENT_PI [wheel, {calcResp.gains.kp}, {calcResp.gains.ki}, {calcResp.gains.ilim}, {calcResp.gains.anti_jitter},{" "}
                  {calcResp.gains.filter_len}]
                </div>
                <div>
                  Kp {fmt(calcResp.gains.kp_v_per_a, 3)} V/A ({fmt(calcResp.kp_quantization_pct, 2)}%), Ki {fmt(calcResp.gains.ki_v_per_as, 0)} V/(A s) (
                  {fmt(calcResp.ki_quantization_pct, 2)}%), zero {fmt(calcResp.gains.pi_zero_hz, 0)} Hz
                </div>
                <div>
                  model: crossover {fmt(calcResp.model.crossover_hz, 0)} Hz, phase margin {fmt(calcResp.model.phase_margin_deg, 0)} deg, loop delay{" "}
                  {fmt(calcResp.model.loop_delay_us, 0)} us
                </div>
              </div>
            )}
          </div>

          <div style={section}>
            <b>Saved sweeps</b>
            <div style={row}>
              <button disabled={!canCall} onClick={() => void refreshSaved()}>
                Refresh
              </button>
              <select value={savedChoice} onChange={(e) => setSavedChoice(e.target.value)}>
                {(saved?.sweep_ids ?? []).map((id, i) => (
                  <option key={id} value={id}>
                    {id} {saved?.labels[i] ? `(${saved.labels[i]})` : ""} · {saved?.point_counts[i] ?? 0} points
                  </option>
                ))}
              </select>
              <button disabled={!canCall || !savedChoice || running} onClick={() => void loadSaved()}>
                Load
              </button>
            </div>
          </div>
        </div>

        {/* ---------------------------------------------------------------- results */}
        <div style={{ flex: "2 1 520px", minWidth: 420 }}>
          <div style={section}>
            <Chart
              title={`live: robot ${live?.robot_id ?? "?"} ${live ? WHEEL_NAMES[live.wheel] ?? "" : ""}${live?.armed ? " · armed" : ""}${
                live?.commutation_locked ? " · locked" : ""
              } · ${fmt(live?.speed_rads, 1)} rad/s · ${fmt(live?.vcmd_mv, 0)} mV`}
              series={liveSeries}
              xLabel="time (ms)"
              yLabel="current (mA)"
              height={180}
              dark={dark}
            />
          </div>

          <div style={section}>
            <b>
              {sweep ? `${sweep.sweep_id}${sweep.label ? ` · ${sweep.label}` : ""}${sweep.complete ? "" : " · running"}` : "no sweep yet"}
            </b>
            {sweep && (
              <span style={{ marginLeft: 8, opacity: 0.8 }}>
                original {sweep.original_gains.kp}/{sweep.original_gains.ki} N{sweep.original_gains.filter_len} · {measured.length} measured ·
                click rows to compare (up to 8)
              </span>
            )}
            <div style={{ maxHeight: 260, overflow: "auto" }}>
              <table style={{ borderCollapse: "collapse" }}>
                <thead>
                  <tr>
                    {[
                      "#",
                      "rep",
                      "N",
                      "kP/kI",
                      "Kp V/A",
                      "zero Hz",
                      "model fc",
                      "model PM",
                      "rise ms",
                      "BW Hz",
                      "OS %",
                      "PM (OS)",
                      "settle ms",
                      "delay ms",
                      "fall ms",
                      "sd 1ms",
                      "sd",
                      "ripple",
                      "err mA",
                      "R ohm",
                      "R +%",
                      "status",
                    ].map((h) => (
                      <th key={h} style={th}>
                        {h}
                      </th>
                    ))}
                  </tr>
                </thead>
                <tbody>
                  {points.map((p, idx) => {
                    const m = p.metrics;
                    const sel = selected.indexOf(idx);
                    return (
                      <tr
                        key={idx}
                        onClick={() => toggle(idx)}
                        style={{
                          cursor: "pointer",
                          background: sel >= 0 ? (dark ? "#334" : "#e8eefc") : undefined,
                          opacity: p.status === 4 ? 0.5 : 1,
                        }}
                      >
                        <td style={{ ...td, color: sel >= 0 ? OVERLAY_COLORS[sel % OVERLAY_COLORS.length] : undefined }}>{p.index}</td>
                        <td style={td}>{p.repeat + 1}</td>
                        <td style={{ ...td, color: FILTER_COLORS[p.gains.filter_len] }}>{p.gains.filter_len}</td>
                        <td style={td}>
                          {p.gains.kp}/{p.gains.ki}
                          {p.gains.filter_len === MATCH_TUNING.filter_len &&
                          p.gains.kp === MATCH_TUNING.kp &&
                          p.gains.ki === MATCH_TUNING.ki
                            ? " (match)"
                            : ""}
                        </td>
                        <td style={td}>{fmt(p.gains.kp_v_per_a, 2)}</td>
                        <td style={td}>{fmt(p.gains.pi_zero_hz, 0)}</td>
                        <td style={td}>{fmt(p.model.crossover_hz, 0)}</td>
                        <td style={td}>{fmt(p.model.phase_margin_deg, 0)}</td>
                        <td style={td}>
                          {fmt(m.rise_ms, 2)}
                          {Number.isFinite(m.rise_ms_sd) ? `±${fmt(m.rise_ms_sd, 2)}` : ""}
                        </td>
                        <td style={td}>{fmt(m.bandwidth_hz, 0)}</td>
                        <td style={td}>{fmt(m.overshoot_pct, 0)}</td>
                        <td style={td}>{fmt(m.est_phase_margin_deg, 0)}</td>
                        <td style={td}>{fmt(m.settle_ms, 1)}</td>
                        <td style={td}>{fmt(m.delay_ms, 2)}</td>
                        <td style={td}>{fmt(m.fall_ms, 2)}</td>
                        <td style={td}>{fmt(m.noise_sd_1ms_ma, 1)}</td>
                        <td style={td}>{fmt(m.noise_sd_ma, 1)}</td>
                        <td style={td}>
                          {Number.isFinite(m.ripple_hz) ? `${fmt(m.ripple_ma, 1)}@${fmt(m.ripple_hz, 0)}` : "–"}
                        </td>
                        <td style={td}>{fmt(m.error_ma, 1)}</td>
                        <td style={td}>{fmt(m.resistance_ohm, 3)}</td>
                        <td style={td}>{fmt(m.resistance_rise_pct, 1)}</td>
                        <td style={{ ...td, textAlign: "left" }} title={p.reason}>
                          {statusName(p)}
                          {p.reason ? `: ${p.reason}` : ""}
                        </td>
                      </tr>
                    );
                  })}
                </tbody>
              </table>
            </div>
          </div>

          <div style={{ display: "flex", gap: 8, flexWrap: "wrap" }}>
            <div style={{ ...section, flex: "1 1 300px" }}>
              <Chart
                title={overlayAll ? "step response, all points (click rows to pick)" : "step response, selected"}
                series={stepSeries} xLabel="time from the motor applying the step (ms)" yLabel="current (mA)" dark={dark} />
            </div>
            {hasFalls && (
              <div style={{ ...section, flex: "1 1 300px" }}>
                <Chart
                  title={overlayAll ? "falling step, all points" : "falling step, selected"}
                  series={fallSeries} xLabel="time from the motor applying the step (ms)" yLabel="current (mA)" dark={dark} />
              </div>
            )}
            <div style={{ ...section, flex: "1 1 300px" }}>
              <Chart
                title={overlayAll ? "hold spectrum, all points" : "hold spectrum, selected"}
                series={spectrumSeries}
                xLabel="frequency (Hz)"
                yLabel="amplitude (mA)"
                logX
                logY
                xRange={[20, 10000]}
                dark={dark}
              />
            </div>
          </div>

          <div style={section}>
            <div style={row}>
              <b>Across the sweep</b>
              <select value={summaryY} onChange={(e) => setSummaryY(e.target.value as SummaryY)}>
                {Object.entries(SUMMARY_Y).map(([k, v]) => (
                  <option key={k} value={k}>
                    {v}
                  </option>
                ))}
              </select>
              <span>against</span>
              <select value={summaryX} onChange={(e) => setSummaryX(e.target.value as SummaryX)}>
                {Object.entries(SUMMARY_X).map(([k, v]) => (
                  <option key={k} value={k}>
                    {v.label}
                  </option>
                ))}
              </select>
              <span style={{ opacity: 0.7 }}>
                {(sweep?.config.repeats ?? 1) > 1 ? "mean ± 1 sd across repeats · " : ""}
                model reference: PM (OS) vs model PM, or BW vs model crossover
              </span>
            </div>
            <Chart series={summarySeries} xLabel={SUMMARY_X[summaryX].label} yLabel={SUMMARY_Y[summaryY]} height={260} dark={dark} />
          </div>
        </div>
      </div>
    </div>
  );
}

export function initWheelTuningPanel(context: PanelExtensionContext): () => void {
  const root = createRoot(context.panelElement);
  root.render(<WheelTuningPanel context={context} />);
  return () => {
    root.unmount();
  };
}
