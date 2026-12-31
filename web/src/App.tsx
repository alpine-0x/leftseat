import { useCallback, useState } from "react";
import { SixPackPanel } from "./cockpit/SixPackPanel";
import { SwitchPanel } from "./cockpit/SwitchPanel";
import { ChaosPanel } from "./console/ChaosPanel";
import { CheckrideCard } from "./console/CheckrideCard";
import { MindViewPanel } from "./console/MindViewPanel";
import { RadioLogPanel } from "./console/RadioLogPanel";
import { ReplayInfoPanel } from "./console/ReplayInfoPanel";
import { ReplayTimelineBar } from "./console/ReplayTimelineBar";
import { TopBar, type AppMode } from "./console/TopBar";
import { useManualControls } from "./hooks/useManualControls";
import { useReplayPlayer } from "./hooks/useReplayPlayer";
import { useTelemetrySocket } from "./hooks/useTelemetrySocket";
import { WorldScene } from "./scene3d/WorldScene";
import type { CameraMode } from "./types/telemetry";

const STATIC_REPLAY_ONLY = import.meta.env.VITE_STATIC_REPLAY === "true";

function getInitialMode(): AppMode {
  if (STATIC_REPLAY_ONLY) return "replay";
  if (typeof window !== "undefined") {
    const params = new URLSearchParams(window.location.search);
    if (params.get("mode") === "replay" || params.has("replay")) {
      return "replay";
    }
  }
  return "live";
}

export function App() {
  const [mode, setMode] = useState<AppMode>(getInitialMode);
  const [cameraMode, setCameraMode] = useState<CameraMode>("chase");

  const isReplay = mode === "replay";
  const live = useTelemetrySocket(!isReplay);
  const replay = useReplayPlayer(isReplay);

  const frame = isReplay ? replay.frame : live.frame;
  const world = isReplay ? replay.world : live.world;
  const trail = isReplay ? replay.trail : live.trail;
  const isManual = !isReplay && frame?.pilot.control_mode === "MANUAL";

  const manualAxes = useManualControls(
    isManual,
    frame?.actuators.throttle ?? 0.65,
    live.sendManualInput
  );

  const handleModeChange = useCallback((nextMode: AppMode) => {
    if (STATIC_REPLAY_ONLY) return;
    setMode(nextMode);
    if (nextMode === "live" && typeof window !== "undefined") {
      const url = new URL(window.location.href);
      url.searchParams.delete("mode");
      url.searchParams.delete("replay");
      window.history.replaceState(null, "", url.toString());
    }
  }, []);

  const handleSelectReplay = useCallback(
    (replayId: string) => {
      void replay.selectReplay(replayId);
      if (typeof window !== "undefined") {
        const url = new URL(window.location.href);
        url.searchParams.set("replay", replayId);
        if (!STATIC_REPLAY_ONLY) {
          url.searchParams.set("mode", "replay");
        }
        window.history.replaceState(null, "", url.toString());
      }
    },
    [replay]
  );

  const handleToggleControlMode = () => {
    if (isReplay) return;
    void live.setControlMode(isManual ? "AUTONOMOUS" : "MANUAL");
  };

  const handleTogglePause = () => {
    if (isReplay) {
      replay.togglePaused();
    } else {
      void live.setPaused(!(live.frame?.paused ?? false));
    }
  };

  const handleTimeWarpChange = (factor: number) => {
    if (isReplay) {
      replay.setPlaybackSpeed(factor);
    } else {
      void live.setTimeWarp(factor);
    }
  };

  return (
    <div className="app-shell">
      <TopBar
        mode={mode}
        staticReplayOnly={STATIC_REPLAY_ONLY}
        connected={live.connected}
        frame={frame}
        scenarios={live.scenarios}
        replays={replay.manifest}
        activeReplayId={replay.activeReplayId}
        replayDurationS={replay.durationS}
        cameraMode={cameraMode}
        onModeChange={handleModeChange}
        onCameraModeChange={setCameraMode}
        onLoadScenario={(id) => void live.loadScenario(id)}
        onSelectReplay={handleSelectReplay}
        onTogglePause={handleTogglePause}
        onTimeWarpChange={handleTimeWarpChange}
        onToggleControlMode={handleToggleControlMode}
      />

      {isManual && (
        <div className="manual-banner">
          <span>
            <strong>MANUAL CONTROL ACTIVE</strong> — Keyboard: <code>W/S</code> Pitch ·{" "}
            <code>A/D</code> Roll · <code>Q/E</code> Rudder · <code>R/F</code> Throttle ·{" "}
            <code>1-4</code> Flaps · <code>B</code> Brakes
            {manualAxes.gamepadConnected ? ` · Gamepad: ${manualAxes.gamepadName}` : ""}
          </span>
          <button
            type="button"
            className="engage-btn engage-recover"
            onClick={() => void live.setControlMode("AUTONOMOUS")}
          >
            ✦ ENGAGE LEFTSEAT (AUTO UPSET RECOVERY)
          </button>
        </div>
      )}

      {isReplay && replay.error && (
        <div className="replay-error-banner" role="alert">
          <span className="replay-error-text">Replay Error: {replay.error}</span>
          <button
            type="button"
            className="ctrl-btn"
            onClick={replay.clearError}
            aria-label="Dismiss Replay Error"
          >
            ✕ Dismiss
          </button>
        </div>
      )}

      {isReplay && replay.archive && (
        <ReplayTimelineBar
          startTimeS={replay.startTimeS}
          currentTimeS={replay.currentTimeS}
          durationS={replay.durationS}
          paused={replay.paused}
          highlights={replay.archive.meta.highlights}
          onSeek={replay.seek}
          onStepSeconds={replay.stepSeconds}
          onTogglePause={replay.togglePaused}
          onRestart={replay.restart}
        />
      )}

      <main className="console-layout">
        {/* Left/Center primary column: 3D World + C172P Cockpit Panel */}
        <section className="left-column">
          <div className="scene-container">
            <WorldScene
              frame={frame}
              world={world}
              trail={trail}
              cameraMode={cameraMode}
            />
          </div>

          <div className="cockpit-dock">
            {frame ? (
              <>
                <SixPackPanel
                  instruments={frame.instruments}
                  actuators={frame.actuators}
                  pilot={frame.pilot}
                />
                <SwitchPanel
                  actuators={frame.actuators}
                  isManual={isManual}
                  readOnly={isReplay}
                  onSendManual={live.sendManualInput}
                />
              </>
            ) : (
              <div className="panel-card loading-card">
                {isReplay ? (
                  replay.error ? (
                    <span className="replay-error-text">Replay Error: {replay.error}</span>
                  ) : (
                    <span>Decompressing .flightreplay.json.gz telemetry archive...</span>
                  )
                ) : (
                  <div className="offline-prompt">
                    <span>Connecting to LeftSeat 60 Hz Telemetry WebSocket...</span>
                    <button
                      type="button"
                      className="ctrl-btn"
                      onClick={() => setMode("replay")}
                    >
                      ▶ Watch Static 3D Flight Replays Instead
                    </button>
                  </div>
                )}
              </div>
            )}
          </div>
        </section>

        {/* Right telemetry sidebar: Mind View, Chaos / Replay Brief, Checkride Card, ATC Log */}
        <aside className="right-sidebar">
          {frame ? (
            <>
              <MindViewPanel
                pilot={frame.pilot}
                events={frame.events}
                glideRingPoints={frame.glide_footprint_ring.length}
                grossWeightLbs={frame.gross_weight_lbs}
                cgXIn={frame.cg_x_in}
                propWindmilling={frame.prop_windmilling}
              />
              {isReplay && replay.archive ? (
                <ReplayInfoPanel
                  meta={replay.archive.meta}
                  activeFaults={frame.active_faults}
                  onSeek={replay.seek}
                  onLoadLocalFile={(file) => void replay.loadLocalFile(file)}
                />
              ) : (
                <ChaosPanel
                  activeFaults={frame.active_faults}
                  onInjectChaos={(t) => void live.injectChaos(t)}
                />
              )}
              <CheckrideCard checkride={frame.checkride} />
              <RadioLogPanel
                comFreqMhz={frame.actuators.com_freq_mhz}
                squawkCode={frame.actuators.squawk_code}
                activeTraconSector={frame.pilot.active_tracon_sector}
                entries={frame.radio_log}
              />
            </>
          ) : (
            <div className="panel-card loading-card">
              {isReplay
                ? replay.loading
                  ? "Loading static 3D flight replay..."
                  : replay.error ?? "Select a flight replay above."
                : "Awaiting live C172P telemetry..."}
            </div>
          )}
        </aside>
      </main>
    </div>
  );
}

export default App;
