import type { ReplayManifestEntry } from "../types/replay";
import type { CameraMode, FlightTelemetryFrame, ScenarioSummary } from "../types/telemetry";
import { formatClock } from "./ReplayTimelineBar";

export type AppMode = "live" | "replay";

interface TopBarProps {
  mode: AppMode;
  staticReplayOnly: boolean;
  connected: boolean;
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

export function TopBar({
  mode,
  staticReplayOnly,
  connected,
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
          {staticReplayOnly
            ? "C172P 3D REPLAY SHOWCASE"
            : isReplay
              ? "3D FLIGHT REPLAY PLAYER"
              : "C172P AUTONOMY CONSOLE"}
        </span>

        {!staticReplayOnly && (
          <div className="mode-switch-group" role="tablist" aria-label="Console Source Mode">
            <button
              type="button"
              role="tab"
              aria-selected={mode === "live"}
              className={`warp-btn ${mode === "live" ? "warp-active" : ""}`}
              onClick={() => onModeChange("live")}
            >
              LIVE SIM
            </button>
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
        )}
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
