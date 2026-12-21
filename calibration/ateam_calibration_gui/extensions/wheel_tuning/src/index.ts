// Copyright 2026 A Team
//
// Lichtblick extension: wheel current loop tuning panel. See README.md.

import { ExtensionContext } from "@lichtblick/suite";

import { initWheelTuningPanel } from "./WheelTuningPanel";

export function activate(extensionContext: ExtensionContext): void {
  extensionContext.registerPanel({ name: "wheel-tuning", initPanel: initWheelTuningPanel });
}
