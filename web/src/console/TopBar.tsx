import type { ReplayManifestEntry } from "../types/replay";
import type { CameraMode, FlightTelemetryFrame, ScenarioSummary } from "../types/telemetry";
import { formatClock } from "./ReplayTimelineBar";

export type AppMode = "live-wasm" | "live-server" | "replay";

interface TopBarProps {
  mode: AppMode;
  hostingPages: boolean;
  connected: boolean;
  fallbackFromServer?: boolean;
  frame: FlightTelemetryFrame | null;
  scenarios: ScenarioSummary[];
  replays: ReplayManifestEntry[];
  activeReplayId: string;
  replayDurationS: number;
  cameraMode: CameraMode;
  onModeChange: (mode: AppMode) => void;
  onCameraModeChange: (mode: CameraMode) => void;
  onLoadScenario: (id: string) => void;
  onSelectReplay: (id: string) => void;
  onTogglePause: () => void;
  onTimeWarpChange: (factor: number) => void;
  onToggleControlMode: () => void;
}

const WARP_PRESETS = [1, 2, 5, 10, 20];
const CAMERA_MODES: readonly CameraMode[] = ["chase", "cockpit", "orbit", "tower"];

export function TopBar({
  mode,
  hostingPages,
  connected,
  fallbackFromServer = false,
  frame,
  scenarios,
  replays,
  activeReplayId,
  replayDurationS,
  cameraMode,
  onModeChange,
  onCameraModeChange,
  onLoadScenario,
  onSelectReplay,
  onTogglePause,
  onTimeWarpChange,
  onToggleControlMode,
}: TopBarProps) {
  const isReplay = mode === "replay";
  const isManual = !isReplay && frame?.pilot.control_mode === "MANUAL";
  const paused = frame?.paused ?? false;
  const warp = frame?.time_warp ?? 1;

  return (
    <header className="topbar">
      <div className="brand">
        <span
          className="brand-dot"
          data-connected={isReplay ? "replay" : connected ? "1" : "0"}
        />
        <span className="brand-title">LEFTSEAT</span>
        <span className="brand-sub">
          {isReplay
            ? "3D FLIGHT REPLAYS (LSRB v5)"
            : mode === "live-wasm" || fallbackFromServer
              ? "WASM C++20/DAL-A LIVE SIM"
              : "NATIVE SERVER LIVE SIM"}
        </span>

        <div className="mode-switch-group" role="tablist" aria-label="Console Source Mode">
          <button
            type="button"
            role="tab"
            aria-selected={mode === "live-wasm" || (mode === "live-server" && fallbackFromServer)}
            className={`warp-btn ${
              mode === "live-wasm" || (mode === "live-server" && fallbackFromServer)
                ? "warp-active"
                : ""
            }`}
            onClick={() => onModeChange("live-wasm")}
          >
            LIVE (WASM)
          </button>
          {!hostingPages && (
            <button
              type="button"
              role="tab"
              aria-selected={mode === "live-server" && !fallbackFromServer}
              className={`warp-btn ${
                mode === "live-server" && !fallbackFromServer ? "warp-active" : ""
              }`}
              onClick={() => onModeChange("live-server")}
            >
              LIVE (SERVER)
            </button>
          )}
          <button
            type="button"
            role="tab"
            aria-selected={mode === "replay"}
            className={`warp-btn ${mode === "replay" ? "warp-active" : ""}`}
            onClick={() => onModeChange("replay")}
          >
            3D REPLAYS
          </button>
        </div>
      </div>

      <div className="topbar-controls">
        {isReplay ? (
          <select
            className="scenario-select replay-select"
            value={activeReplayId}
            onChange={(e) => onSelectReplay(e.target.value)}
            aria-label="Select Flight Replay"
          >
            {replays.map((r) => (
              <option key={r.id} value={r.id}>
                [{r.category}] {r.title} ({r.checkride_score.toFixed(0)}/100)
              </option>
            ))}
          </select>
        ) : (
          <select
            className="scenario-select"
            value={frame?.scenario_id ?? scenarios[0]?.id ?? "airborne_bay_cruise"}
            onChange={(e) => onLoadScenario(e.target.value)}
            aria-label="Select Flight Scenario"
          >
            {scenarios.map((s) => (
              <option key={s.id} value={s.id}>
                {s.name}
              </option>
            ))}
          </select>
        )}

        <button type="button" className="ctrl-btn" onClick={onTogglePause}>
          {paused ? "▶ RESUME" : "⏸ PAUSE"}
        </button>

        <div className="warp-group" aria-label={isReplay ? "Playback Speed" : "Time Warp"}>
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
          {CAMERA_MODES.map((m) => (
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

        {!isReplay ? (
          <button
            type="button"
            className={isManual ? "engage-btn engage-recover" : "engage-btn engage-manual"}
            onClick={onToggleControlMode}
          >
            {isManual ? "✦ ENGAGE LEFTSEAT" : "🕹 MANUAL TAKEOVER"}
          </button>
        ) : (
          <a
            className="ctrl-btn repo-link-btn"
            href="https://github.com/alpine-0x/leftseat"
            target="_blank"
            rel="noreferrer"
          >
            GitHub ↗
          </a>
        )}

        <div className="sim-clock">
          {isReplay ? (
            <span>
              {formatClock(frame?.sim_time_s ?? 0)} / {formatClock(replayDurationS)}
            </span>
          ) : (
            <span>T+{(frame?.sim_time_s ?? 0).toFixed(1)}s</span>
          )}
        </div>
      </div>
    </header>
  );
}
