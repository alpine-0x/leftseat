import type { ReplayHighlight } from "../types/replay";

interface ReplayTimelineBarProps {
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
  const safe = Math.max(0, seconds);
  const mins = Math.floor(safe / 60);
  const secs = Math.floor(safe % 60);
  const tenths = Math.floor((safe - Math.floor(safe)) * 10);
  return `${String(mins).padStart(2, "0")}:${String(secs).padStart(2, "0")}.${tenths}`;
}

export function ReplayTimelineBar({
  currentTimeS,
  durationS,
  paused,
  highlights,
  onSeek,
  onStepSeconds,
  onTogglePause,
  onRestart,
}: ReplayTimelineBarProps) {
  const safeDuration = Math.max(0.1, durationS);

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
          min={0}
          max={safeDuration}
          step={0.1}
          value={Math.min(safeDuration, Math.max(0, currentTimeS))}
          onChange={(e) => onSeek(Number(e.target.value))}
          aria-label="Replay Timeline Scrubber"
        />
        <div className="replay-markers-layer" aria-hidden="true">
          {highlights.map((h, idx) => {
            const pct = Math.max(0, Math.min(100, (h.sim_time_s / safeDuration) * 100));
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
                onClick={() => onSeek(Math.max(0, h.sim_time_s - 1.5))}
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
