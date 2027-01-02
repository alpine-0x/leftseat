import type { FccActiveLane, FccStatusSnapshot } from "../types/telemetry";

interface GfcScoreboardProps {
  fcc?: FccStatusSnapshot;
  isManual: boolean;
}

export function GfcScoreboard({ fcc, isManual }: GfcScoreboardProps) {
  const redund = fcc?.redundancy_mode ?? "TRIPLEX";
  const activeLane = fcc?.active_lane ?? "A";
  const laneMask = fcc?.lane_health_mask ?? 0x0f;
  const adahrsMask = fcc?.adahrs_health_mask ?? 0x07;
  const ssm = fcc?.adahrs_ssm ?? ["NO", "NO", "NO"];

  const redundLabel =
    redund === "TRIPLEX"
      ? "TRIPLEX"
      : redund === "DEGRADED_DUPLEX"
        ? "DEGRADED DUPLEX"
        : "MON SIMPLEX";
  const redundPill =
    redund === "TRIPLEX"
      ? "pill-green"
      : redund === "DEGRADED_DUPLEX"
        ? "pill-amber"
        : "pill-red";

  const lanes: { id: FccActiveLane; bit: number }[] = [
    { id: "A", bit: 0 },
    { id: "B", bit: 1 },
    { id: "C", bit: 2 },
    { id: "MON", bit: 3 },
  ];

  return (
    <div className="panel-card gfc-scoreboard">
      <div className="panel-header">
        <span>GFC-500 & DAL-A TRIPLEX FCC</span>
        <span className={`mode-pill ${redundPill}`}>{redundLabel}</span>
      </div>

      {/* GFC-500 FMA: Lateral + Vertical Active / Armed + AP / FD / ESP */}
      <div className="gfc-fma-strip">
        <div className="gfc-fma-cell">
          <label>LAT</label>
          <strong className={fcc?.gfc_lat_mode && fcc.gfc_lat_mode !== "NONE" ? "txt-green" : "muted-line"}>
            {fcc?.gfc_lat_mode ?? "NONE"}
          </strong>
          {fcc?.gfc_lat_armed && fcc.gfc_lat_armed !== "NONE" && (
            <span className="gfc-armed">{fcc.gfc_lat_armed}</span>
          )}
        </div>
        <div className="gfc-fma-cell">
          <label>AP / FD</label>
          <strong className={isManual ? "txt-amber" : "txt-cyan"}>
            {isManual ? "MANUAL" : "AP ON"}
          </strong>
          <span className={fcc?.fd_active ? "gfc-fd-on" : "gfc-armed"}>
            {fcc?.fd_active ? "FD V-BAR" : "FD OFF"}
          </span>
        </div>
        <div className="gfc-fma-cell">
          <label>VERT</label>
          <strong className={fcc?.gfc_vert_mode && fcc.gfc_vert_mode !== "NONE" ? "txt-green" : "muted-line"}>
            {fcc?.gfc_vert_mode ?? "NONE"}
          </strong>
          {fcc?.gfc_vert_armed && fcc.gfc_vert_armed !== "NONE" && (
            <span className="gfc-armed">{fcc.gfc_vert_armed}</span>
          )}
        </div>
        <div className="gfc-fma-cell">
          <label>ESP</label>
          <strong
            className={
              fcc?.esp_intervening
                ? "txt-red"
                : fcc?.esp_enabled
                  ? "txt-cyan"
                  : "muted-line"
            }
          >
            {fcc?.esp_intervening ? "INTERVENE" : fcc?.esp_enabled ? "ARMED" : "OFF"}
          </strong>
        </div>
      </div>

      {/* Triplex FCC Lanes A / B / C / MON + ADAHRS 1/2/3 SSM */}
      <div className="fcc-health-row">
        <div className="fcc-pill-group">
          <span className="section-mini-label">FCC LANES</span>
          <div className="fcc-pills">
            {lanes.map((ln) => {
              const healthy = (laneMask & (1 << ln.bit)) !== 0;
              const isControlling = activeLane === ln.id;
              return (
                <span
                  key={ln.id}
                  className={`fcc-pill ${
                    !healthy
                      ? "fcc-pill-fault"
                      : isControlling
                        ? "fcc-pill-active"
                        : "fcc-pill-ok"
                  }`}
                >
                  {ln.id}
                  {isControlling ? "★" : ""}
                </span>
              );
            })}
          </div>
        </div>

        <div className="fcc-pill-group">
          <span className="section-mini-label">ADAHRS SSM</span>
          <div className="fcc-pills">
            {[0, 1, 2].map((ch) => {
              const healthy = (adahrsMask & (1 << ch)) !== 0;
              const chSsm = ssm[ch] ?? "NO";
              const cls =
                !healthy || chSsm === "FT" || chSsm === "FW"
                  ? "fcc-pill-fault"
                  : chSsm === "NCD"
                    ? "fcc-pill-warn"
                    : "fcc-pill-ok";
              return (
                <span key={ch} className={`fcc-pill ${cls}`}>
                  {ch + 1}:{chSsm}
                </span>
              );
            })}
          </div>
        </div>
      </div>
    </div>
  );
}
