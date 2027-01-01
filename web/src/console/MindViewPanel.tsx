import type { PilotMindSnapshot } from "../types/telemetry";

interface MindViewPanelProps {
  pilot: PilotMindSnapshot;
  events: string[];
  glideRingPoints: number;
  grossWeightLbs: number;
  cgXIn: number;
  propWindmilling?: boolean;
}

export function MindViewPanel({
  pilot,
  events,
  glideRingPoints,
  grossWeightLbs,
  cgXIn,
  propWindmilling = false,
}: MindViewPanelProps) {
  const v = pilot.voter;
  const activeFlags = [
    pilot.unusual_attitude_recovery_active && { label: "UA RECOVERY", cls: "flag-amber" },
    pilot.pitot_fault_detected && { label: "PITOT FAULT VOTED", cls: "flag-amber" },
    pilot.partial_panel_active && { label: "PARTIAL PANEL IMC", cls: "flag-red" },
    pilot.electrical_load_shed_active && { label: "ELEC LOAD SHED", cls: "flag-amber" },
    pilot.inflight_carb_ice_detected && { label: "CARB ICE CLEARING", cls: "flag-amber" },
    pilot.engine_failure_detected && { label: "ENGINE OUT GLIDE", cls: "flag-red" },
    propWindmilling && { label: "WINDMILLING GLIDE", cls: "flag-amber" },
    pilot.efato_turnback_rejected && { label: "EFATO TURNBACK REJECTED", cls: "flag-cyan" },
    pilot.weather_diversion_active && {
      label: `DIVERTING → ${pilot.diversion_airport_icao ?? "ALT"}`,
      cls: "flag-amber",
    },
    pilot.ils_approach_active && { label: "ILS AUTOLAND", cls: "flag-cyan" },
    pilot.cruise_mixture_leaned && { label: "PEAK-EGT LEANED", cls: "flag-green" },
    pilot.static_port_fault_detected && { label: "STATIC PORT BLOCKED", cls: "flag-amber" },
    pilot.low_oil_pressure_inflight_detected && { label: "LOW OIL DIVERSION", cls: "flag-red" },
    pilot.flaps_inoperable_detected && { label: "FLAPS INOPERABLE", cls: "flag-amber" },
    pilot.water_ditching_active && { label: "WATER DITCHING", cls: "flag-red" },
    pilot.electrical_blackout_detected && { label: "ELEC BLACKOUT", cls: "flag-red" },
    pilot.active_procedure_id && { label: `IFR ${pilot.active_procedure_id}`, cls: "flag-cyan" },
    pilot.lpv_downgraded_to_lnav && { label: "LPV → LNAV DOWNGRADE", cls: "flag-amber" },
    pilot.holding_active && {
      label: `HOLD ${pilot.holding_fix || ""} (${pilot.holding_entry_type || "ACTIVE"})`.trim(),
      cls: "flag-amber",
    },
    pilot.missed_approach_hold_active && { label: "MISSED APPROACH HOLD", cls: "flag-amber" },
    pilot.airspace_reroute_active && { label: "3D A* BRAVO REROUTE", cls: "flag-amber" },
    pilot.bravo_cleared && { label: "CLASS B CLEARED", cls: "flag-green" },
    pilot.airframe_icing_detected && {
      label: pilot.icing_escape_active ? "AIRFRAME ICING ESCAPE" : "AIRFRAME ICING DETECTED",
      cls: "flag-red",
    },
    pilot.mountain_wave_escape_active && { label: "MOUNTAIN WAVE ESCAPE", cls: "flag-amber" },
    pilot.fuel_balance_active && { label: "FUEL BALANCING", cls: "flag-cyan" },
    pilot.field_ops_mode !== "NORMAL" && { label: pilot.field_ops_mode, cls: "flag-cyan" },
    !pilot.wb_within_envelope && { label: "W&B REJECTED", cls: "flag-red" },
    pilot.radar_vectors_active && {
      label: `TRACON VECTORS${pilot.vector_heading_mag_deg !== null ? ` HDG ${Math.round(pilot.vector_heading_mag_deg).toString().padStart(3, "0")}°` : ""}${pilot.vector_alt_msl_ft !== null ? ` ${Math.round(pilot.vector_alt_msl_ft)}FT` : ""}`,
      cls: "flag-cyan",
    },
    pilot.assigned_taxi_route.length > 0 && {
      label: `TAXI VIA ${pilot.assigned_taxi_route.join(", ")}`,
      cls: "flag-cyan",
    },
    pilot.traffic_avoidance_active && {
      label: `FAR 91.113 AVOID ${pilot.traffic_threat_callsign}${pilot.traffic_cpa_nm !== null ? ` (CPA ${pilot.traffic_cpa_nm.toFixed(2)}nm)` : ""}`,
      cls: "flag-red",
    },
    pilot.ground_traffic_yield_active && {
      label: `GND TRAFFIC YIELD${pilot.traffic_threat_callsign ? ` (${pilot.traffic_threat_callsign})` : ""}`,
      cls: "flag-amber",
    },
    pilot.storm_avoidance_active && { label: "4D NEXRAD STORM AVOID", cls: "flag-red" },
    pilot.turbulence_va_mode_active && { label: "SEVERE TURB Va MODE", cls: "flag-amber" },
    pilot.cold_temp_corr_active && { label: "AIM 7-3-1 COLD ALT CORR", cls: "flag-cyan" },
    pilot.thermal_cooling_climb_active && { label: "CHT/OIL COOLING CLIMB", cls: "flag-amber" },
    pilot.antiskid_active && { label: "TALPA ANTI-SKID BRAKING", cls: "flag-cyan" },
    pilot.cold_warmup_hold_active && { label: "COLD OIL WARMUP HOLD", cls: "flag-cyan" },
  ].filter(Boolean) as { label: string; cls: string }[];

  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>LEFTSEAT MIND VIEW (ZERO-CHEAT)</span>
        <span className={`mode-pill ${pilot.control_mode === "MANUAL" ? "pill-amber" : "pill-cyan"}`}>
          {pilot.control_mode}
        </span>
      </div>

      {/* Phase & Mission Status */}
      <div className="mind-kv-grid">
        <div>
          <label>PHASE</label>
          <strong>{pilot.phase}</strong>
        </div>
        <div>
          <label>CHECKLIST</label>
          <strong>{pilot.active_checklist || "—"}</strong>
        </div>
        <div>
          <label>ROUTE</label>
          <strong>
            {pilot.departure_icao} → {pilot.diversion_airport_icao ?? pilot.destination_icao} RWY{" "}
            {pilot.diversion_runway_id ?? pilot.destination_runway_id}
          </strong>
        </div>
        <div>
          <label>OUTCOME / WP</label>
          <strong>
            {pilot.outcome === "IN_PROGRESS" ? pilot.active_waypoint || "IN PROGRESS" : pilot.outcome}
          </strong>
        </div>
      </div>

      {/* Active Behavior Tree Path */}
      <div className="bt-path-box">
        <span className="section-mini-label">BEHAVIOR TREE ACTIVE PATH</span>
        <div className="bt-crumbs">
          {pilot.bt_active_path.map((node, idx) => (
            <span key={`${node}-${idx}`} className="bt-crumb">
              {idx > 0 && <span className="bt-sep">›</span>}
              <span className={idx === pilot.bt_active_path.length - 1 ? "bt-leaf" : ""}>{node}</span>
            </span>
          ))}
        </div>
      </div>

      {activeFlags.length > 0 && (
        <div className="flag-strip">
          {activeFlags.map((f) => (
            <span key={f.label} className={`status-flag ${f.cls}`}>
              {f.label}
            </span>
          ))}
        </div>
      )}

      {/* Fault-Isolating Sensor Voter */}
      <div className="voter-box">
        <span className="section-mini-label">SENSOR FUSION & FAULT VOTER (60 HZ)</span>
        <div className="voter-grid">
          <div>
            <label>PITOT IAS</label>
            <strong className={v.pitot_blocked ? "txt-red" : ""}>
              {v.raw_pitot_ias_kt.toFixed(1)} kt {v.pitot_blocked ? "(REJECTED)" : ""}
            </strong>
          </div>
          <div>
            <label>AERO V_hat</label>
            <strong className={v.pitot_blocked ? "txt-green" : ""}>{v.aero_ias_kt.toFixed(1)} kt</strong>
          </div>
          <div>
            <label>GPS-WIND</label>
            <strong>{v.gps_wind_ias_kt.toFixed(1)} kt</strong>
          </div>
          <div>
            <label>VOTED IAS</label>
            <strong className="txt-cyan">{v.estimated_ias_kt.toFixed(1)} kt</strong>
          </div>
          <div>
            <label>ATTITUDE SOURCE</label>
            <strong className={v.vacuum_gyro_failed ? "txt-amber" : "txt-green"}>
              {v.vacuum_gyro_failed ? "ELECTRIC TC + GPS" : "VACUUM AI/DG"}
            </strong>
          </div>
          <div>
            <label>NAV POSITION</label>
            <strong
              className={
                v.nav_position_source && v.nav_position_source !== "GPS"
                  ? "txt-amber"
                  : "txt-green"
              }
            >
              {v.nav_position_source || "GPS"}
            </strong>
          </div>
          <div>
            <label>GLIDE RING</label>
            <strong>
              {glideRingPoints > 0
                ? `${pilot.emergency_landing_site_id || "ACTIVE"} (${glideRingPoints} pts)`
                : "ON GROUND"}
            </strong>
          </div>
          <div>
            <label>WEIGHT & CG</label>
            <strong className={!pilot.wb_within_envelope ? "txt-red" : ""}>
              {Math.round(grossWeightLbs)} lb · {cgXIn.toFixed(1)}&quot;
            </strong>
          </div>
          {pilot.fcc && (
            <>
              <div>
                <label>DAL-A FCC</label>
                <strong
                  className={
                    pilot.fcc.redundancy_mode === "SIMPLEX_MON"
                      ? "txt-red"
                      : pilot.fcc.redundancy_mode === "DEGRADED_DUPLEX"
                        ? "txt-amber"
                        : "txt-green"
                  }
                >
                  {pilot.fcc.redundancy_mode} · LANE {pilot.fcc.active_lane}
                </strong>
              </div>
              <div>
                <label>ADAHRS 1/2/3</label>
                <strong
                  className={
                    pilot.fcc.adahrs_health_mask !== 0x07 ? "txt-amber" : "txt-green"
                  }
                >
                  {pilot.fcc.adahrs_ssm.join(" / ")}
                </strong>
              </div>
            </>
          )}
          {(pilot.traffic_alert_level !== "NONE" || pilot.active_tracon_sector) && (
            <>
              <div>
                <label>TRACON SECTOR</label>
                <strong className="txt-cyan">{pilot.active_tracon_sector || "UNCONTROLLED"}</strong>
              </div>
              <div>
                <label>ADS-B CPA</label>
                <strong
                  className={
                    pilot.traffic_alert_level === "RA"
                      ? "txt-red"
                      : pilot.traffic_alert_level === "TA"
                        ? "txt-amber"
                        : ""
                  }
                >
                  {pilot.traffic_cpa_nm !== null
                    ? `${pilot.traffic_alert_level} · ${pilot.traffic_cpa_nm.toFixed(2)} nm / ${Math.round(pilot.traffic_cpa_time_s ?? 0)}s`
                    : pilot.traffic_alert_level}
                </strong>
              </div>
            </>
          )}
        </div>
      </div>

      {/* Executive Event Stream */}
      <div className="events-box">
        <span className="section-mini-label">EXECUTIVE EVENTS</span>
        <div className="events-list">
          {events.length === 0 ? (
            <div className="muted-line">Awaiting events...</div>
          ) : (
            events
              .slice(-8)
              .reverse()
              .map((ev, i) => (
                <div key={`${ev}-${i}`} className="event-line">
                  • {ev}
                </div>
              ))
          )}
        </div>
      </div>
    </div>
  );
}
