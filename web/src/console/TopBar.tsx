import type { CameraMode, FlightTelemetryFrame, ScenarioSummary } from "../types/telemetry";

interface TopBarProps {
  connected: boolean;
  frame: FlightTelemetryFrame | null;
  scenarios: ScenarioSummary[];
  cameraMode: CameraMode;
  onCameraModeChange: (mode: CameraMode) => void;
  onLoadScenario: (id: string) => void;
  onTogglePause: () => void;
  onTimeWarpChange: (factor: number) => void;
  onToggleControlMode: () => void;
}

const WARP_PRESETS = [1, 2, 5, 10, 20];

export function TopBar({
  connected,
  frame,
  scenarios,
  cameraMode,
  onCameraModeChange,
  onLoadScenario,
  onTogglePause,
  onTimeWarpChange,
  onToggleControlMode,
}: TopBarProps) {
  const isManual = frame?.pilot.control_mode === "MANUAL";
  const paused = frame?.paused ?? false;
  const warp = frame?.time_warp ?? 1;

  return (
    <header className="topbar">
      <div className="brand">
        <span className="brand-dot" data-connected={connected ? "1" : "0"} />
        <span className="brand-title">LEFTSEAT</span>
        <span className="brand-sub">C172P AUTONOMY CONSOLE</span>
      </div>

      <div className="topbar-controls">
        <select
          className="scenario-select"
          value={frame?.scenario_id ?? "airborne_bay_cruise"}
          onChange={(e) => onLoadScenario(e.target.value)}
          aria-label="Select Flight Scenario"
        >
          {scenarios.map((s) => (
            <option key={s.id} value={s.id}>
              {s.name}
            </option>
          ))}
        </select>

        <button type="button" className="ctrl-btn" onClick={onTogglePause}>
          {paused ? "▶ RESUME" : "⏸ PAUSE"}
        </button>

        <div className="warp-group" aria-label="Time Warp">
          {WARP_PRESETS.map((w) => (
            <button
              type="button"
              key={w}
              className={`warp-btn ${Math.abs(warp - w) < 0.25 ? "warp-active" : ""}`}
              onClick={() => onTimeWarpChange(w)}
            >
              {w}×
            </button>
          ))}
        </div>

        <div className="cam-group" aria-label="Camera Mode">
          {(["chase", "cockpit", "orbit", "tower"] as CameraMode[]).map((m) => (
            <button
              type="button"
              key={m}
              className={`warp-btn ${cameraMode === m ? "warp-active" : ""}`}
              onClick={() => onCameraModeChange(m)}
            >
              {m.toUpperCase()}
            </button>
          ))}
        </div>

        <button
          type="button"
          className={isManual ? "engage-btn engage-recover" : "engage-btn engage-manual"}
          onClick={onToggleControlMode}
        >
          {isManual ? "✦ ENGAGE LEFTSEAT" : "🕹 MANUAL TAKEOVER"}
        </button>

        <div className="sim-clock">
          <span>T+{(frame?.sim_time_s ?? 0).toFixed(1)}s</span>
        </div>
      </div>
    </header>
  );
}
