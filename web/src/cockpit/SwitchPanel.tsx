import {
  FUEL_SELECTORS,
  MAGNETO_POSITIONS,
  type ActuatorsSnapshot,
  type FlapDetentDeg,
  type ManualInputPayload,
} from "../types/telemetry";

interface SwitchPanelProps {
  actuators: ActuatorsSnapshot;
  isManual: boolean;
  readOnly?: boolean;
  onSendManual: (payload: ManualInputPayload) => void;
  onToggleEsp?: (enabled: boolean) => void;
}

type BooleanSwitchKey =
  | "parking_brake"
  | "master_bat"
  | "master_alt"
  | "avionics_master"
  | "pitot_heat"
  | "carb_heat"
  | "beacon_light"
  | "nav_lights"
  | "strobe_lights"
  | "taxi_light"
  | "landing_light";

const FLAP_DETENTS: readonly FlapDetentDeg[] = [0, 10, 20, 30];

export function SwitchPanel({
  actuators,
  isManual,
  readOnly = false,
  onSendManual,
  onToggleEsp,
}: SwitchPanelProps) {
  const send = (payload: ManualInputPayload) => {
    if (readOnly) return;
    onSendManual({ takeover: !isManual, ...payload });
  };

  const espEnabled = actuators.esp_enabled ?? true;
  const starterLockout = actuators.starter_crank_lockout ?? false;

  const toggleBtn = (label: string, key: BooleanSwitchKey, active: boolean, accent = "on") => (
    <button
      type="button"
      key={label}
      className={`cockpit-toggle ${active ? `toggle-${accent}` : ""}`}
      disabled={readOnly}
      onClick={() => send({ [key]: !active })}
      title={
        readOnly
          ? `${label}: ${active ? "ON" : "OFF"} (Replay)`
          : isManual
            ? `Toggle ${label}`
            : `Click to take manual control & toggle ${label}`
      }
    >
      <span className="toggle-led" />
      <span>{label}</span>
    </button>
  );

  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>C172P SWITCHES & ENGINE LEVERS</span>
        <span className="badge-row">
          {starterLockout && (
            <span className="annun annun-amber" title="Starter crank active — avionics bus isolated">
              AVIONICS LOCKOUT
            </span>
          )}
          <span className="subtle-tag">
            XPDR {String(actuators.squawk_code).padStart(4, "0")} ·{" "}
            {readOnly
              ? "RECORDED REPLAY"
              : isManual
                ? "INTERACTIVE (MANUAL)"
                : "DRIVEN BY LEFTSEAT"}
          </span>
        </span>
      </div>

      {/* Electrical, Lighting & Garmin ESP switches */}
      <div className="switch-grid">
        {toggleBtn("BAT", "master_bat", actuators.master_bat, "red")}
        {toggleBtn("ALT", "master_alt", actuators.master_alt, "red")}
        {toggleBtn("AVIONICS", "avionics_master", actuators.avionics_master, "cyan")}
        {toggleBtn("PITOT HT", "pitot_heat", actuators.pitot_heat, "amber")}
        {toggleBtn("CARB HT", "carb_heat", actuators.carb_heat, "amber")}
        {toggleBtn("BEACON", "beacon_light", actuators.beacon_light, "on")}
        {toggleBtn("NAV", "nav_lights", actuators.nav_lights, "on")}
        {toggleBtn("STROBE", "strobe_lights", actuators.strobe_lights, "on")}
        {toggleBtn("TAXI", "taxi_light", actuators.taxi_light, "on")}
        {toggleBtn("LAND", "landing_light", actuators.landing_light, "on")}
        {toggleBtn("PRK BRK", "parking_brake", actuators.parking_brake, "amber")}
        <button
          type="button"
          className={`cockpit-toggle ${espEnabled ? "toggle-cyan" : ""}`}
          disabled={readOnly}
          onClick={() => {
            if (readOnly) return;
            if (onToggleEsp) {
              onToggleEsp(!espEnabled);
            } else {
              onSendManual({ esp_enabled: !espEnabled });
            }
          }}
          title="Garmin Electronic Stability & Protection (Manual Mode Envelope Guard)"
        >
          <span className="toggle-led" />
          <span>ESP</span>
        </button>
      </div>

      {/* Analog levers: Throttle, Mixture, Flaps */}
      <div className="lever-row">
        <label className="lever-item">
          <span>THROTTLE {(actuators.throttle * 100).toFixed(0)}%</span>
          <input
            type="range"
            min={0}
            max={1}
            step={0.01}
            value={actuators.throttle}
            disabled={readOnly}
            onChange={(e) => send({ throttle: Number(e.target.value) })}
          />
        </label>
        <label className="lever-item">
          <span>MIXTURE {(actuators.mixture * 100).toFixed(0)}%</span>
          <input
            type="range"
            min={0}
            max={1}
            step={0.01}
            value={actuators.mixture}
            disabled={readOnly}
            onChange={(e) => send({ mixture: Number(e.target.value) })}
          />
        </label>
        <div className="lever-item">
          <span>FLAPS {actuators.flaps_detent_deg}°</span>
          <div className="segmented-btn">
            {FLAP_DETENTS.map((d) => (
              <button
                type="button"
                key={d}
                disabled={readOnly}
                className={actuators.flaps_detent_deg === d ? "seg-active" : ""}
                onClick={() => send({ flaps_detent_deg: d })}
              >
                {d}°
              </button>
            ))}
          </div>
        </div>
      </div>

      {/* Magnetos & Fuel selector */}
      <div className="selector-row">
        <div className="selector-group">
          <span className="selector-label">MAGNETOS</span>
          <div className="segmented-btn">
            {MAGNETO_POSITIONS.map((pos) => (
              <button
                type="button"
                key={pos}
                disabled={readOnly}
                className={actuators.magneto_switch === pos ? "seg-active" : ""}
                onClick={() => send({ magneto_switch: pos })}
              >
                {pos === "RIGHT" ? "R" : pos === "LEFT" ? "L" : pos}
              </button>
            ))}
          </div>
        </div>
        <div className="selector-group">
          <span className="selector-label">FUEL VALVE</span>
          <div className="segmented-btn">
            {FUEL_SELECTORS.map((pos) => (
              <button
                type="button"
                key={pos}
                disabled={readOnly}
                className={actuators.fuel_selector === pos ? "seg-active" : ""}
                onClick={() => send({ fuel_selector: pos })}
              >
                {pos}
              </button>
            ))}
          </div>
        </div>
      </div>

      {/* Flight Control Deflection Bars */}
      <div className="surface-bars">
        <div className="sbar">
          <span>AIL {actuators.aileron >= 0 ? "+" : ""}{actuators.aileron.toFixed(2)}</span>
          <div className="sbar-track">
            <div
              className="sbar-thumb"
              style={{ left: `${50 + actuators.aileron * 46}%` }}
            />
          </div>
        </div>
        <div className="sbar">
          <span>ELE {actuators.elevator >= 0 ? "+" : ""}{actuators.elevator.toFixed(2)}</span>
          <div className="sbar-track">
            <div
              className="sbar-thumb"
              style={{ left: `${50 + actuators.elevator * 46}%` }}
            />
          </div>
        </div>
        <div className="sbar">
          <span>RUD {actuators.rudder >= 0 ? "+" : ""}{actuators.rudder.toFixed(2)}</span>
          <div className="sbar-track">
            <div
              className="sbar-thumb"
              style={{ left: `${50 + actuators.rudder * 46}%` }}
            />
          </div>
        </div>
      </div>
    </div>
  );
}
