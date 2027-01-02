import { getTouchdownKind, type CheckrideSnapshot } from "../types/telemetry";

interface CheckrideCardProps {
  checkride: CheckrideSnapshot;
}

export function CheckrideCard({ checkride }: CheckrideCardProps) {
  const milestones = [
    ["Cold & Dark", checkride.started_cold_and_dark],
    ["Engine Start", checkride.engine_started],
    ["Run-Up (R/L/CH)", checkride.runup_mag_right_checked && checkride.runup_mag_left_checked && checkride.runup_carb_heat_checked],
    ["Takeoff", checkride.took_off],
    ["Runway Landing", checkride.landed_on_runway],
    ["Exit Runway", checkride.exited_runway],
    ["Shutdown", checkride.shutdown_secured],
  ] as const;

  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>FAA CHECKRIDE & POH REPORT CARD</span>
        <span className={`mode-pill ${checkride.passed ? "pill-green" : "pill-red"}`}>
          {checkride.passed ? "PASSING" : "VIOLATION"} · {checkride.score.toFixed(0)}/100
        </span>
      </div>

      <div className="checkride-metrics">
        <div>
          <label>MAX IAS</label>
          <strong>{checkride.max_ias_kt.toFixed(1)} kt</strong>
        </div>
        <div>
          <label>LOAD G</label>
          <strong>
            {checkride.min_load_factor_g.toFixed(2)} / {checkride.max_load_factor_g.toFixed(2)}
          </strong>
        </div>
        <div>
          <label>TAXI CL RMS</label>
          <strong>{checkride.taxi_centerline_rms_m.toFixed(2)} m</strong>
        </div>
        <div>
          <label>TAXI MAX</label>
          <strong>{checkride.taxi_max_straight_kt.toFixed(1)} kt</strong>
        </div>
      </div>

      <div className="milestone-row">
        {milestones.map(([name, done]) => (
          <span key={name} className={`milestone-chip ${done ? "ms-done" : ""}`}>
            {done ? "✓" : "○"} {name}
          </span>
        ))}
      </div>

      {checkride.touchdowns.length > 0 && (
        <div className="touchdown-box">
          {checkride.touchdowns.slice(0, 2).map((td, idx) => {
            const tdKind = getTouchdownKind(td.runway_end_id);
            return (
              <div key={idx} className="td-line">
                {tdKind === "OFF_FIELD" ? (
                  <>
                    TD OFF-FIELD: <strong>{td.sink_rate_fpm.toFixed(0)} fpm</strong> · Crab{" "}
                    {td.crab_deg.toFixed(1)}° (Emergency Forced Landing)
                  </>
                ) : tdKind === "WATER_DITCHING" ? (
                  <>
                    TD WATER DITCHING: <strong>{td.sink_rate_fpm.toFixed(0)} fpm</strong> · Crab{" "}
                    {td.crab_deg.toFixed(1)}° (Emergency Water Ditching)
                  </>
                ) : (
                  <>
                    TD RWY {td.runway_end_id}: <strong>{td.sink_rate_fpm.toFixed(0)} fpm</strong> ·{" "}
                    CL {td.cross_m >= 0 ? "+" : ""}
                    {td.cross_m.toFixed(1)}m · Crab {td.crab_deg.toFixed(1)}°
                  </>
                )}
              </div>
            );
          })}
        </div>
      )}

      {checkride.violations.length > 0 ? (
        <div className="violations-list">
          {checkride.violations.slice(-4).map((v, i) => (
            <div key={`${v.code}-${i}`} className="violation-line">
              <span className="viol-badge">{v.severity}</span> {v.code}: {v.message}
            </div>
          ))}
        </div>
      ) : (
        <div className="muted-line">Zero POH / FAA ACS violations recorded.</div>
      )}
    </div>
  );
}
