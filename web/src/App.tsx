import { useCallback, useState } from "react";
import { GfcScoreboard } from "./cockpit/GfcScoreboard";
import { SixPackPanel } from "./cockpit/SixPackPanel";
import { SwitchPanel } from "./cockpit/SwitchPanel";
import { ChaosPanel } from "./console/ChaosPanel";
import { CheckrideCard } from "./console/CheckrideCard";
import { MindViewPanel } from "./console/MindViewPanel";
import { RadioLogPanel } from "./console/RadioLogPanel";
import { ReplayInfoPanel } from "./console/ReplayInfoPanel";
import { ReplayTimelineBar } from "./console/ReplayTimelineBar";
import { TopBar, type AppMode } from "./console/TopBar";
import { useLiveTransport, type LiveTransportKind } from "./hooks/useLiveTransport";
import { useManualControls } from "./hooks/useManualControls";
import { useReplayPlayer } from "./hooks/useReplayPlayer";
import { WorldScene } from "./scene3d/WorldScene";
import type { CameraMode } from "./types/telemetry";

const HOSTING_PAGES =
  import.meta.env.VITE_HOSTING_MODE === "pages" ||
  import.meta.env.VITE_STATIC_REPLAY === "true";

function getInitialMode(): AppMode {
  if (typeof window !== "undefined") {
    const params = new URLSearchParams(window.location.search);
    if (params.get("mode") === "replay" || params.has("replay")) {
      return "replay";
    }
    if (!HOSTING_PAGES && params.get("mode") === "server") {
      return "live-server";
    }
    if (params.get("mode") === "wasm") {
      return "live-wasm";
    }
  }
  return HOSTING_PAGES ? "live-wasm" : "live-server";
}

export function App() {
  const [mode, setMode] = useState<AppMode>(getInitialMode);
  const [cameraMode, setCameraMode] = useState<CameraMode>("chase");

  const isReplay = mode === "replay";
  const requestedTransport: LiveTransportKind =
    mode === "live-server" && !HOSTING_PAGES ? "server" : "wasm";

  const live = useLiveTransport(isReplay ? "disabled" : "live", requestedTransport);
  const replay = useReplayPlayer(isReplay);

  const frame = isReplay ? replay.frame : live.frame;
  const world = isReplay ? replay.world : live.world;
  const isManual = !isReplay && frame?.pilot.control_mode === "MANUAL";

  const manualAxes = useManualControls(
    isManual,
    frame?.actuators.throttle ?? 0.65,
    live.sendLscb
  );

  const handleModeChange = useCallback((nextMode: AppMode) => {
    if (HOSTING_PAGES && nextMode === "live-server") {
      setMode("live-wasm");
      return;
    }
    setMode(nextMode);
    if (typeof window !== "undefined") {
      const url = new URL(window.location.href);
      if (nextMode === "replay") {
        url.searchParams.set("mode", "replay");
      } else {
        url.searchParams.delete("replay");
        if (nextMode === "live-wasm") {
          url.searchParams.set("mode", "wasm");
        } else {
          url.searchParams.delete("mode");
        }
      }
      window.history.replaceState(null, "", url.toString());
    }
  }, []);

  const handleSelectReplay = useCallback(
    (replayId: string) => {
      void replay.selectReplay(replayId);
      if (typeof window !== "undefined") {
        const url = new URL(window.location.href);
        url.searchParams.set("replay", replayId);
        url.searchParams.set("mode", "replay");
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
        hostingPages={HOSTING_PAGES}
        connected={live.connected}
        fallbackFromServer={live.fallbackFromServer}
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
                  onToggleEsp={(enabled) => void live.setEspEnabled(enabled)}
                />
              </>
            ) : (
              <div className="panel-card loading-card">
                {isReplay ? (
                  replay.error ? (
                    <span className="replay-error-text">Replay Error: {replay.error}</span>
                  ) : (
                    <span>Decompressing LSRB v5 .flightreplay.bin.gz archive...</span>
                  )
                ) : (
                  <div className="offline-prompt">
                    <span>
                      {live.workerError
                        ? `WASM Worker unavailable (${live.workerError})`
                        : live.activeTransport === "wasm"
                          ? "Initializing in-browser C++20 / JSBSim WASM worker..."
                          : "Connecting to LeftSeat Binary WebSocket (/ws/telemetry)..."}
                    </span>
                    <button
                      type="button"
                      className="ctrl-btn"
                      onClick={() => handleModeChange("replay")}
                    >
                      ▶ Watch 3D Flight Replays Instead
                    </button>
                  </div>
                )}
              </div>
            )}
          </div>
        </section>

        {/* Right telemetry sidebar: GFC/FCC Scoreboard, Mind View, Chaos / Replay Brief, Checkride Card, ATC Log */}
        <aside className="right-sidebar">
          {frame ? (
            <>
              <GfcScoreboard fcc={frame.pilot.fcc} isManual={isManual} />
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
                  ? "Loading LSRB v5 3D flight replay..."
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
