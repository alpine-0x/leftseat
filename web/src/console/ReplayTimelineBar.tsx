import type { ReplayHighlight } from "../types/replay";

interface ReplayTimelineBarProps {
  startTimeS?: number;
  currentTimeS: number;
  durationS: number;
  paused: boolean;
  highlights: ReplayHighlight[];
  onSeek: (simTimeS: number) => void;
  onStepSeconds: (deltaS: number) => void;
  onTogglePause: () => void;
  onRestart: () => void;
}

export function formatClock(seconds: number): string {
  const safe = Math.max(0, Number.isFinite(seconds) ? seconds : 0);
  const totalTenths = Math.round(safe * 10);
  const mins = Math.floor(totalTenths / 600);
  const secs = Math.floor((totalTenths % 600) / 10);
  const tenths = totalTenths % 10;
  return `${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}.${tenths}`;
}

export function ReplayTimelineBar({
  startTimeS = 0,
  currentTimeS,
  durationS,
  paused,
  highlights,
  onSeek,
  onStepSeconds,
  onTogglePause,
  onRestart,
}: ReplayTimelineBarProps) {
  const safeMin = Math.max(0, startTimeS);
  const safeMax = Math.max(safeMin + 0.1, durationS);
  const safeSpan = safeMax - safeMin;

  return (
    <div className="replay-timeline-bar">
      <div className="replay-transport">
        <button
          type="button"
          className="ctrl-btn"
          onClick={onRestart}
          title="Restart Replay"
        >
          ⏮
        </button>
        <button
          type="button"
          className="ctrl-btn"
          onClick={() => onStepSeconds(-5)}
          title="Rewind 5 seconds (Left Arrow)"
        >
          −5s
        </button>
        <button
          type="button"
          className="ctrl-btn replay-play-btn"
          onClick={onTogglePause}
          title="Play / Pause (Space)"
        >
          {paused ? "▶ PLAY" : "⏸ PAUSE"}
        </button>
        <button
          type="button"
          className="ctrl-btn"
          onClick={() => onStepSeconds(5)}
          title="Forward 5 seconds (Right Arrow)"
        >
          +5s
        </button>
        <span className="replay-timecode">
          {formatClock(currentTimeS)} / {formatClock(durationS)}
        </span>
      </div>

      <div className="replay-scrubber-wrap">
        <input
          type="range"
          className="replay-scrubber"
          min={safeMin}
          max={safeMax}
          step={0.1}
          value={Math.min(safeMax, Math.max(safeMin, currentTimeS))}
          onChange={(e) => onSeek(Number(e.target.value))}
          aria-label="Replay Timeline Scrubber"
        />
        <div className="replay-markers-layer" aria-hidden="true">
          {highlights.map((h, idx) => {
            const pct = Math.max(0, Math.min(100, ((h.sim_time_s - safeMin) / safeSpan) * 100));
            return (
              <span
                key={`${h.label}-${idx}`}
                className={`replay-marker-dot marker-${h.kind}`}
                style={{ left: `${pct}%` }}
                title={`${formatClock(h.sim_time_s)} — ${h.label}`}
              />
            );
          })}
        </div>
      </div>

      {highlights.length > 0 && (
        <div className="replay-highlight-pills">
          {highlights.map((h, idx) => {
            const isNear = Math.abs(currentTimeS - h.sim_time_s) < 6.0;
            return (
              <button
                type="button"
                key={`${h.label}-${idx}`}
                className={`highlight-pill hl-${h.kind} ${isNear ? "hl-active" : ""}`}
                onClick={() => onSeek(Math.max(safeMin, h.sim_time_s - 1.5))}
                title={`Jump to ${formatClock(h.sim_time_s)} — ${h.label}`}
              >
                <span className="hl-time">{formatClock(h.sim_time_s)}</span>
                <span>{h.label}</span>
              </button>
            );
          })}
        </div>
      )}
    </div>
  );
}
