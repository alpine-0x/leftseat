import type { RadioLogSnapshot, TraconSectorId } from "../types/telemetry";

interface RadioLogPanelProps {
  comFreqMhz: number;
  squawkCode: number;
  activeTraconSector: TraconSectorId;
  entries: RadioLogSnapshot[];
}

export function RadioLogPanel({
  comFreqMhz,
  squawkCode,
  activeTraconSector,
  entries,
}: RadioLogPanelProps) {
  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>ATC / CTAF RADIO LOG</span>
        <span className="subtle-tag">
          COM1 {comFreqMhz.toFixed(3)} · XPDR {String(squawkCode).padStart(4, "0")}
          {activeTraconSector ? ` · ${activeTraconSector}` : ""}
        </span>
      </div>
      <div className="radio-list">
        {entries.length === 0 ? (
          <div className="muted-line">No radio transmissions yet.</div>
        ) : (
          entries
            .slice(-10)
            .reverse()
            .map((e, idx) => (
              <div key={`${e.sim_time_s}-${idx}`} className="radio-entry">
                <span className={`radio-dir ${e.direction === "TX" ? "dir-tx" : "dir-rx"}`}>
                  {e.direction}
                </span>
                <span className="radio-meta">
                  [{e.sim_time_s.toFixed(0)}s · {e.freq_mhz.toFixed(2)}] {e.sender}:
                </span>{" "}
                <span className="radio-text">{e.phraseology}</span>
              </div>
            ))
        )}
      </div>
    </div>
  );
}
