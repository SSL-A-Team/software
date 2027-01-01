// Copyright 2026 A Team
//
// A small SVG chart (lines, markers, linear or log axes, legend, hover
// readout), to avoid a charting dependency.

import { ReactElement, useEffect, useId, useMemo, useRef, useState } from "react";

import { makeTheme } from "./ui";

export interface Series {
  name: string;
  color: string;
  x: number[];
  y: number[];
  mode?: "line" | "markers" | "both";
  dashed?: boolean;
  width?: number;
  // half height of a vertical error bar at each point (e.g. 1 sd)
  yErr?: number[];
  // count behind each point, shown in the hover readout
  n?: number[];
  // leave out of the legend (e.g. the 2nd..nth trace of a group)
  noLegend?: boolean;
}

export interface ChartProps {
  title?: string;
  series: Series[];
  xLabel: string;
  yLabel: string;
  // a second reading of the x axis, shown under each tick and in the readout
  xSecondary?: (x: number) => number;
  height?: number;
  logX?: boolean;
  logY?: boolean;
  xRange?: [number, number];
  yRange?: [number, number];
  dark?: boolean;
}

const MARGIN = { left: 56, right: 12, top: 22, bottom: 34 };

function niceTicks(lo: number, hi: number, count = 6): number[] {
  if (!(hi > lo)) {
    return [lo];
  }
  const raw = (hi - lo) / count;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= raw) ?? raw;
  const ticks: number[] = [];
  for (let t = Math.ceil(lo / step) * step; t <= hi + step * 1e-9; t += step) {
    ticks.push(Math.abs(t) < step * 1e-9 ? 0 : t);
  }
  return ticks;
}

function logTicks(lo: number, hi: number): number[] {
  const ticks: number[] = [];
  for (let e = Math.floor(Math.log10(lo)); e <= Math.ceil(Math.log10(hi)); e++) {
    const v = 10 ** e;
    if (v >= lo * 0.999 && v <= hi * 1.001) {
      ticks.push(v);
    }
  }
  return ticks.length >= 2 ? ticks : niceTicks(lo, hi);
}

function tickLabel(v: number): string {
  const a = Math.abs(v);
  if (a >= 10000) {
    return `${(v / 1000).toFixed(0)}k`;
  }
  if (a >= 100 || v === 0) {
    return v.toFixed(0);
  }
  if (a >= 1) {
    return Number(v.toFixed(2)).toString();
  }
  return Number(v.toPrecision(2)).toString();
}

function extent(values: number[], log: boolean): [number, number] {
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of values) {
    if (Number.isFinite(v) && (!log || v > 0)) {
      lo = Math.min(lo, v);
      hi = Math.max(hi, v);
    }
  }
  if (!Number.isFinite(lo)) {
    return log ? [1, 10] : [0, 1];
  }
  if (lo === hi) {
    return log ? [lo / 2, hi * 2] : [lo - 1, hi + 1];
  }
  if (!log) {
    const pad = (hi - lo) * 0.05;
    return [lo - pad, hi + pad];
  }
  return [lo, hi];
}

export function Chart(props: ChartProps): ReactElement {
  const { series, xLabel, xSecondary, yLabel, title, logX = false, logY = false, dark = false } = props;
  const height = props.height ?? 220;
  const ref = useRef<HTMLDivElement>(null);
  const [width, setWidth] = useState(400);
  const [hoverX, setHoverX] = useState<number | undefined>();
  const clipId = `plot-${useId().replace(/:/g, "")}`;

  useEffect(() => {
    const el = ref.current;
    if (!el) {
      return undefined;
    }
    const obs = new ResizeObserver((entries) => {
      const w = entries[0]?.contentRect.width;
      if (w !== undefined && w > 0) {
        setWidth(w);
      }
    });
    obs.observe(el);
    return () => obs.disconnect();
  }, []);

  const { fg, grid } = makeTheme(dark);

  const { xr, yr } = useMemo(() => {
    const xs = series.flatMap((s) => s.x);
    const ys = series.flatMap((s) =>
      s.yErr
        ? s.y.flatMap((y, i) => {
            const e = s.yErr![i] ?? 0;
            return Number.isFinite(e) && e > 0 ? [y - e, y + e] : [y];
          })
        : s.y,
    );
    return {
      xr: props.xRange ?? extent(xs, logX),
      yr: props.yRange ?? extent(ys, logY),
    };
  }, [series, props.xRange, props.yRange, logX, logY]);

  const plotW = Math.max(10, width - MARGIN.left - MARGIN.right);
  const plotH = Math.max(10, height - MARGIN.top - MARGIN.bottom - (xSecondary ? 12 : 0));
  const tx = (v: number) => {
    const [a, b] = logX ? [Math.log10(xr[0]), Math.log10(xr[1])] : xr;
    const u = logX ? Math.log10(v) : v;
    return MARGIN.left + ((u - a) / (b - a)) * plotW;
  };
  const ty = (v: number) => {
    const [a, b] = logY ? [Math.log10(yr[0]), Math.log10(yr[1])] : yr;
    const u = logY ? Math.log10(v) : v;
    return MARGIN.top + plotH - ((u - a) / (b - a)) * plotH;
  };
  const valid = (x: number, y: number) =>
    Number.isFinite(x) && Number.isFinite(y) && (!logX || x > 0) && (!logY || y > 0);

  const xTicks = logX ? logTicks(xr[0], xr[1]) : niceTicks(xr[0], xr[1]);
  const yTicks = logY ? logTicks(yr[0], yr[1]) : niceTicks(yr[0], yr[1], 5);

  const paths = series.map((s, si) => {
    const mode = s.mode ?? "line";
    let d = "";
    let pen = false;
    const markers: ReactElement[] = [];
    for (let i = 0; i < s.x.length; i++) {
      const x = s.x[i]!;
      const y = s.y[i]!;
      if (!valid(x, y)) {
        pen = false;
        continue;
      }
      const px = tx(x);
      const py = ty(y);
      if (mode !== "markers") {
        d += `${pen ? "L" : "M"}${px.toFixed(1)},${py.toFixed(1)}`;
        pen = true;
      }
      if (mode !== "line") {
        markers.push(<circle key={i} cx={px} cy={py} r={3} fill={s.color} />);
      }
      const e = s.yErr?.[i];
      if (e !== undefined && Number.isFinite(e) && e > 0) {
        const lo = logY ? Math.max(y - e, yr[0]) : y - e;
        const y0 = ty(lo);
        const y1 = ty(y + e);
        markers.push(
          <g key={`e${i}`} stroke={s.color} strokeWidth={1.2}>
            <line x1={px} x2={px} y1={y0} y2={y1} />
            <line x1={px - 4} x2={px + 4} y1={y0} y2={y0} />
            <line x1={px - 4} x2={px + 4} y1={y1} y2={y1} />
          </g>,
        );
      }
    }
    return (
      <g key={si}>
        {d && (
          <path
            d={d}
            fill="none"
            stroke={s.color}
            strokeWidth={s.width ?? 1.5}
            strokeDasharray={s.dashed ? "5,4" : undefined}
          />
        )}
        {markers}
      </g>
    );
  });

  // hover readout: nearest sample of each series to the cursor's x
  let readout: ReactElement | undefined;
  if (hoverX !== undefined) {
    const lines: string[] = [];
    let xv: number | undefined;
    for (const s of series) {
      let best = -1;
      let bestD = Infinity;
      for (let i = 0; i < s.x.length; i++) {
        const dd = Math.abs(tx(s.x[i]!) - hoverX);
        if (dd < bestD && valid(s.x[i]!, s.y[i]!)) {
          bestD = dd;
          best = i;
        }
      }
      if (best >= 0 && bestD < 30) {
        xv = s.x[best];
        const e = s.yErr?.[best];
        const n = s.n?.[best];
        const err = e !== undefined && Number.isFinite(e) && e > 0 ? ` ± ${tickLabel(e)}` : "";
        const count = n !== undefined && n > 1 ? ` (n=${n})` : "";
        lines.push(`${s.name}: ${tickLabel(s.y[best]!)}${err}${count}`);
      }
    }
    if (xv !== undefined && lines.length > 0) {
      const left = hoverX > width / 2;
      readout = (
        <g>
          <line x1={hoverX} x2={hoverX} y1={MARGIN.top} y2={MARGIN.top + plotH} stroke={grid} />
          <text
            x={left ? hoverX - 6 : hoverX + 6}
            y={MARGIN.top + 12}
            fill={fg}
            fontSize={11}
            textAnchor={left ? "end" : "start"}
          >
            <tspan>{`${xLabel}: ${tickLabel(xv)}${xSecondary ? ` / ${tickLabel(xSecondary(xv))}` : ""}`}</tspan>
            {lines.slice(0, 8).map((l, i) => (
              <tspan key={i} x={left ? hoverX - 6 : hoverX + 6} dy={13}>
                {l}
              </tspan>
            ))}
          </text>
        </g>
      );
    }
  }

  return (
    <div ref={ref} style={{ width: "100%" }}>
      <svg
        width={width}
        height={height}
        onMouseMove={(e) => {
          const r = e.currentTarget.getBoundingClientRect();
          setHoverX(e.clientX - r.left);
        }}
        onMouseLeave={() => setHoverX(undefined)}
        style={{ display: "block" }}
      >
        {title && (
          <text x={MARGIN.left} y={14} fill={fg} fontSize={12} fontWeight="bold">
            {title}
          </text>
        )}
        {xTicks.map((t) => (
          <g key={`x${t}`}>
            <line x1={tx(t)} x2={tx(t)} y1={MARGIN.top} y2={MARGIN.top + plotH} stroke={grid} />
            <text x={tx(t)} y={MARGIN.top + plotH + 14} fill={fg} fontSize={10} textAnchor="middle">
              {tickLabel(t)}
            </text>
            {xSecondary && (
              <text x={tx(t)} y={MARGIN.top + plotH + 26} fill={fg} fontSize={10} textAnchor="middle" opacity={0.7}>
                {tickLabel(xSecondary(t))}
              </text>
            )}
          </g>
        ))}
        {yTicks.map((t) => (
          <g key={`y${t}`}>
            <line x1={MARGIN.left} x2={MARGIN.left + plotW} y1={ty(t)} y2={ty(t)} stroke={grid} />
            <text x={MARGIN.left - 4} y={ty(t) + 3} fill={fg} fontSize={10} textAnchor="end">
              {tickLabel(t)}
            </text>
          </g>
        ))}
        <text
          x={MARGIN.left + plotW / 2}
          y={height - 4}
          fill={fg}
          fontSize={11}
          textAnchor="middle"
        >
          {xLabel}
        </text>
        <text
          transform={`translate(12,${MARGIN.top + plotH / 2}) rotate(-90)`}
          fill={fg}
          fontSize={11}
          textAnchor="middle"
        >
          {yLabel}
        </text>
        <clipPath id={clipId}>
          <rect x={MARGIN.left} y={MARGIN.top} width={plotW} height={plotH} />
        </clipPath>
        <g clipPath={`url(#${clipId})`}>{paths}</g>
        <g>
          {series.filter((s) => !s.noLegend).slice(0, 10).map((s, i) => (
            <g key={i} transform={`translate(${MARGIN.left + 8 + (i % 5) * 110},${MARGIN.top + 6 + Math.floor(i / 5) * 13})`}>
              <rect width={10} height={3} y={-3} fill={s.color} />
              <text x={14} fill={fg} fontSize={10}>
                {s.name}
              </text>
            </g>
          ))}
        </g>
        {readout}
      </svg>
    </div>
  );
}
