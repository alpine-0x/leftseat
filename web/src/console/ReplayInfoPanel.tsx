import { useRef } from "react";
import type { ReplayMetadata } from "../types/replay";
import type { ActiveFaultsSnapshot } from "../types/telemetry";
import { formatClock } from "./ReplayTimelineBar";

interface ReplayInfoPanelProps {
  meta: ReplayMetadata;
  activeFaults: ActiveFaultsSnapshot;
  onSeek: (simTimeS: number) => void;
  onLoadLocalFile: (file: File) => void;
}

export function ReplayInfoPanel({
  meta,
  activeFaults,
  onSeek,
  onLoadLocalFile,
}: ReplayInfoPanelProps) {
  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const activeFaultBadges: string[] = [];
  if (activeFaults.engine_seized) activeFaultBadges.push("ENGINE SEIZED");
  if (activeFaults.vacuum_pump_failed) activeFaultBadges.push("VACUUM FAILED");
  if (activeFaults.pitot_blocked) activeFaultBadges.push("PITOT BLOCKED");
  if (activeFaults.carb_ice) {
    activeFaultBadges.push(`CARB ICE ${(activeFaults.carb_ice_fraction * 100).toFixed(0)}%`);
  }
  if (activeFaults.alternator_failed) activeFaultBadges.push("ALT FAILED");
  if (activeFaults.coastal_fog) activeFaultBadges.push("COASTAL FOG");
  if (activeFaults.runway_incursion) activeFaultBadges.push("RWY INCURSION");
  if (activeFaults.static_port_blocked) activeFaultBadges.push("STATIC BLOCKED");
  if (activeFaults.oil_pump_failed) activeFaultBadges.push("OIL PUMP FAILED");
  if (activeFaults.flaps_inoperable) activeFaultBadges.push("FLAPS JAMMED");
  if (activeFaults.microburst_active) activeFaultBadges.push("MICROBURST");
  if (activeFaults.crosswind_gale) activeFaultBadges.push("22KT XWIND GALE");
  if (activeFaults.gps_failed) activeFaultBadges.push("GPS FAILED");
  if (activeFaults.waas_lpv_degraded) activeFaultBadges.push("WAAS DEGRADED");
  if (activeFaults.deny_bravo_active) activeFaultBadges.push("CLASS B DENIED");
  if (activeFaults.airframe_ice_active) activeFaultBadges.push("WING ICE");
  if (activeFaults.fuel_leak_active) activeFaultBadges.push("FUEL LEAK");
  if (activeFaults.thunderstorm_cell_active) activeFaultBadges.push("54 dBZ THUNDERSTORM");
  if (activeFaults.freezing_rain_active) activeFaultBadges.push("FREEZING RAIN (FZRA)");
  if (activeFaults.blizzard_snow_active) activeFaultBadges.push("BLIZZARD SNOW");
  if (activeFaults.extreme_heatwave_active) activeFaultBadges.push("+44°C HEATWAVE");
  if (activeFaults.arctic_deep_freeze_active) activeFaultBadges.push("-20°C ARCTIC FREEZE");
  if (
    activeFaults.wet_runway_active &&
    !activeFaults.blizzard_snow_active &&
    !activeFaults.freezing_rain_active &&
    !activeFaults.arctic_deep_freeze_active
  ) {
    activeFaultBadges.push("WET / CONTAM RUNWAY");
  }
  if (activeFaults.fault_fcc_lane_a) activeFaultBadges.push("FCC LANE A FAULT");
  if (activeFaults.fault_fcc_lane_b) activeFaultBadges.push("FCC LANE B FAULT");
  if (activeFaults.fault_fcc_lane_c) activeFaultBadges.push("FCC LANE C FAULT");

  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>REPLAY FLIGHT BRIEF</span>
        <span className="mode-pill pill-cyan">{meta.category.toUpperCase()}</span>
      </div>

      <div className="replay-brief-title">{meta.title}</div>
      <div className="replay-brief-sub">{meta.subtitle}</div>
      <p className="replay-brief-desc">{meta.description}</p>

      <div className="mind-kv-grid">
        <div>
          <label>ROUTE</label>
          <strong>
            {meta.departure_icao} RWY {meta.departure_runway} → {meta.destination_icao} RWY{" "}
            {meta.destination_runway}
          </strong>
        </div>
        <div>
          <label>FINAL OUTCOME</label>
          <strong>{meta.outcome}</strong>
        </div>
        <div>
          <label>DURATION / FRAMES</label>
          <strong>
            {formatClock(meta.duration_s)} ({meta.frame_count} f)
          </strong>
        </div>
        <div>
          <label>SEED / CHECKRIDE</label>
          <strong>
            #{meta.seed} · {meta.checkride_score.toFixed(0)}/100
          </strong>
        </div>
      </div>

      <div>
        <span className="section-mini-label">ACTIVE SIM FAULTS AT CURRENT TIMESTAMP</span>
        <div className="flag-strip">
          {activeFaultBadges.length > 0 ? (
            activeFaultBadges.map((b) => (
              <span key={b} className="status-flag flag-red">
                {b}
              </span>
            ))
          ) : (
            <span className="status-flag flag-green">ALL SYSTEMS NOMINAL</span>
          )}
        </div>
      </div>

      {meta.highlights.length > 0 && (
        <div>
          <span className="section-mini-label">KEY MOMENTS (CLICK TO JUMP)</span>
          <div className="replay-brief-marks">
            {meta.highlights.map((h, idx) => (
              <button
                type="button"
                key={`${h.label}-${idx}`}
                className={`highlight-pill hl-${h.kind}`}
                onClick={() => onSeek(Math.max(0, h.sim_time_s - 1.5))}
              >
                <span className="hl-time">{formatClock(h.sim_time_s)}</span>
                <span>{h.label}</span>
              </button>
            ))}
          </div>
        </div>
      )}

      <div className="replay-upload-row">
        <input
          ref={fileInputRef}
          type="file"
          accept=".gz,.bin,.flightreplay.bin.gz"
          style={{ display: "none" }}
          onChange={(e) => {
            const f = e.target.files?.[0];
            if (f) onLoadLocalFile(f);
            e.target.value = "";
          }}
        />
        <button
          type="button"
          className="clear-faults-btn"
          onClick={() => fileInputRef.current?.click()}
        >
          📂 LOAD LOCAL .flightreplay.bin.gz
        </button>
      </div>
    </div>
  );
}
