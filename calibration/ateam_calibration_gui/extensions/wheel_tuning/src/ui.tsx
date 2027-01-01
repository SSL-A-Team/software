// Copyright 2026 A Team
//
// The panel's look: colours, and the few building blocks the layout uses.

import {
  ButtonHTMLAttributes,
  CSSProperties,
  InputHTMLAttributes,
  ReactElement,
  ReactNode,
  SelectHTMLAttributes,
  createContext,
  useContext,
} from "react";

export interface Theme {
  dark: boolean;
  fg: string;
  muted: string;
  border: string;
  grid: string;
  bg: string;
  surface: string;
  selected: string;
  accent: string;
  danger: string;
  ok: string;
}

// Lichtblick's own light and dark palettes (its app theme), so the panel matches
// the app around it.
export function makeTheme(dark: boolean): Theme {
  const accent = "#EF833A";
  const selected = "rgba(239, 131, 58, 0.18)";
  return dark
    ? { dark, fg: "#e1e1e4", muted: "#a7a6af", border: "#585861", grid: "#3b3b44", bg: "#15151a", surface: "#27272b", selected, accent, danger: "#f54966", ok: "#92c353" }
    : { dark, fg: "#393939", muted: "#6f6d79", border: "#D6d6d6", grid: "#e0e0e0", bg: "#f4f4f5", surface: "#ffffff", selected, accent, danger: "#db3553", ok: "#107c10" };
}

// one height for text boxes, drop downs and buttons, so rows line up
const CONTROL_HEIGHT = 28;

export const ThemeContext = createContext<Theme>(makeTheme(false));
export const useTheme = (): Theme => useContext(ThemeContext);

function useInputStyle(): CSSProperties {
  const t = useTheme();
  return {
    width: "100%",
    minWidth: 0,
    boxSizing: "border-box",
    height: CONTROL_HEIGHT,
    margin: 0,
    padding: "0 6px",
    background: t.bg,
    color: t.fg,
    border: `1px solid ${t.border}`,
    borderRadius: 4,
    font: "inherit",
  };
}

export function Input(props: InputHTMLAttributes<HTMLInputElement>): ReactElement {
  return <input {...props} style={{ ...useInputStyle(), ...props.style }} />;
}

export function Select(props: SelectHTMLAttributes<HTMLSelectElement>): ReactElement {
  return <select {...props} style={{ ...useInputStyle(), ...props.style }} />;
}

export const rowStyle: CSSProperties = { display: "flex", gap: 8, alignItems: "center", flexWrap: "wrap" };

export function Section({ title, aside, children }: { title?: ReactNode; aside?: ReactNode; children: ReactNode }): ReactElement {
  const t = useTheme();
  return (
    <div style={{ border: `1px solid ${t.border}`, borderRadius: 4, padding: 10, background: t.surface }}>
      {(title != undefined || aside != undefined) && (
        <div style={{ ...rowStyle, marginBottom: 8 }}>
          {title != undefined && <b style={{ fontSize: 13 }}>{title}</b>}
          {aside != undefined && <span style={{ marginLeft: "auto", color: t.muted }}>{aside}</span>}
        </div>
      )}
      {children}
    </div>
  );
}

/** A section that starts closed. */
export function Collapsible({ title, children }: { title: string; children: ReactNode }): ReactElement {
  const t = useTheme();
  return (
    <details style={{ border: `1px solid ${t.border}`, borderRadius: 4, padding: 10, background: t.surface }}>
      <summary style={{ cursor: "pointer", fontWeight: "bold" }}>{title}</summary>
      <div style={{ display: "flex", flexDirection: "column", gap: 8, marginTop: 8 }}>{children}</div>
    </details>
  );
}

export function Grid({ children, min = 140 }: { children: ReactNode; min?: number }): ReactElement {
  return (
    <div style={{ display: "grid", gridTemplateColumns: `repeat(auto-fit, minmax(${min}px, 1fr))`, gap: 8, alignItems: "start" }}>
      {children}
    </div>
  );
}

/** A labelled control, label above, optional hint below. */
export function Field({ label, hint, children }: { label: string; hint?: ReactNode; children: ReactNode }): ReactElement {
  const t = useTheme();
  return (
    <label style={{ display: "flex", flexDirection: "column", gap: 2, minWidth: 0 }}>
      <span style={{ color: t.muted }}>{label}</span>
      {children}
      {hint != undefined && <span style={{ color: t.muted, fontSize: 11 }}>{hint}</span>}
    </label>
  );
}

export function Button({
  variant = "default",
  style,
  ...props
}: ButtonHTMLAttributes<HTMLButtonElement> & { variant?: "default" | "primary" | "danger" }): ReactElement {
  const t = useTheme();
  const fill = variant === "primary" ? t.accent : variant === "danger" ? t.danger : undefined;
  return (
    <button
      {...props}
      style={{
        height: CONTROL_HEIGHT,
        padding: "0 12px",
        borderRadius: 4,
        border: `1px solid ${fill ?? t.border}`,
        background: fill ?? t.surface,
        color: fill ? "#fff" : t.fg,
        fontWeight: fill ? "bold" : "normal",
        cursor: props.disabled ? "default" : "pointer",
        opacity: props.disabled ? 0.45 : 1,
        font: "inherit",
        ...style,
      }}
    />
  );
}

export function Tabs<K extends string>({
  tabs,
  active,
  onChange,
}: {
  tabs: readonly { key: K; label: string }[];
  active: K;
  onChange: (key: K) => void;
}): ReactElement {
  const t = useTheme();
  return (
    <div style={{ display: "flex", gap: 4, borderBottom: `1px solid ${t.border}`, marginBottom: 8 }}>
      {tabs.map((tab) => (
        <button
          key={tab.key}
          onClick={() => {
            onChange(tab.key);
          }}
          style={{
            padding: "4px 12px",
            background: "none",
            border: "none",
            borderBottom: `2px solid ${tab.key === active ? t.accent : "transparent"}`,
            color: tab.key === active ? t.fg : t.muted,
            cursor: "pointer",
            font: "inherit",
          }}
        >
          {tab.label}
        </button>
      ))}
    </div>
  );
}
