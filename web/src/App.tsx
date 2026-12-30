import { useState } from "react";
import { SixPackPanel } from "./cockpit/SixPackPanel";
import { SwitchPanel } from "./cockpit/SwitchPanel";
import { ChaosPanel } from "./console/ChaosPanel";
import { CheckrideCard } from "./console/CheckrideCard";
import { MindViewPanel } from "./console/MindViewPanel";
import { RadioLogPanel } from "./console/RadioLogPanel";
import { TopBar } from "./console/TopBar";
import { useManualControls } from "./hooks/useManualControls";
import { useTelemetrySocket } from "./hooks/useTelemetrySocket";
import { WorldScene } from "./scene3d/WorldScene";
import type { CameraMode } from "./types/telemetry";

export function App() {
  const {
    connected,
    frame,
    world,
    scenarios,
    trail,
    loadScenario,
    setControlMode,
    setTimeWarp,
    setPaused,
    injectChaos,
    sendManualInput,
  } = useTelemetrySocket();

  const [cameraMode, setCameraMode] = useState<CameraMode>("chase");
  const isManual = frame?.pilot.control_mode === "MANUAL";

  const manualAxes = useManualControls(
    isManual,
    frame?.actuators.throttle ?? 0.65,
    sendManualInput
  );

  const handleToggleControlMode = () => {
    void setControlMode(isManual ? "AUTONOMOUS" : "MANUAL");
  };

  const handleTogglePause = () => {
    void setPaused(!(frame?.paused ?? false));
  };

  return (
    <div className="app-shell">
      <TopBar
        connected={connected}
        frame={frame}
        scenarios={scenarios}
        cameraMode={cameraMode}
        onCameraModeChange={setCameraMode}
        onLoadScenario={(id) => void loadScenario(id)}
        onTogglePause={handleTogglePause}
        onTimeWarpChange={(f) => void setTimeWarp(f)}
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
            onClick={() => void setControlMode("AUTONOMOUS")}
          >
            ✦ ENGAGE LEFTSEAT (AUTO UPSET RECOVERY)
          </button>
        </div>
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
                <SixPackPanel instruments={frame.instruments} actuators={frame.actuators} />
                <SwitchPanel
                  actuators={frame.actuators}
                  isManual={isManual}
                  onSendManual={sendManualInput}
                />
              </>
            ) : (
              <div className="panel-card loading-card">
                Connecting to LeftSeat 60 Hz Telemetry WebSocket...
              </div>
            )}
          </div>
        </section>

        {/* Right telemetry sidebar: Mind View, Chaos Panel, Checkride Card, ATC Log */}
        <aside className="right-sidebar">
          {frame ? (
            <>
              <MindViewPanel
                pilot={frame.pilot}
                events={frame.events}
                glideRingPoints={frame.glide_footprint_ring.length}
              />
              <ChaosPanel
                activeFaults={frame.active_faults}
                onInjectChaos={(t) => void injectChaos(t)}
              />
              <CheckrideCard checkride={frame.checkride} />
              <RadioLogPanel
                comFreqMhz={frame.actuators.com_freq_mhz}
                entries={frame.radio_log}
              />
            </>
          ) : (
            <div className="panel-card loading-card">Awaiting live C172P telemetry...</div>
          )}
        </aside>
      </main>
    </div>
  );
}

export default App;
