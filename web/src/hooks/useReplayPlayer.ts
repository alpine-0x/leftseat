import { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  buildTrailUpToTime,
  findFrameBracket,
  interpolateTelemetryFrame,
} from "../replay/replayInterpolator";
import {
  decodeReplayArrayBuffer,
  fetchReplayArchive,
  fetchReplayManifest,
} from "../replay/replayLoader";
import type { FlightReplayArchive, ReplayManifestEntry } from "../types/replay";
import type { FlightTelemetryFrame, WorldData } from "../types/telemetry";

export interface ReplayPlayerState {
  loading: boolean;
  error: string | null;
  manifest: ReplayManifestEntry[];
  activeReplayId: string;
  archive: FlightReplayArchive | null;
  frame: FlightTelemetryFrame | null;
  world: WorldData | null;
  trail: [number, number, number][];
  currentTimeS: number;
  durationS: number;
  paused: boolean;
  playbackSpeed: number;
  selectReplay: (replayId: string) => Promise<void>;
  loadLocalFile: (file: File) => Promise<void>;
  seek: (simTimeS: number) => void;
  stepSeconds: (deltaS: number) => void;
  setPaused: (paused: boolean) => void;
  togglePaused: () => void;
  setPlaybackSpeed: (speed: number) => void;
  restart: () => void;
}

function getInitialReplayParam(): string | null {
  if (typeof window === "undefined") return null;
  const params = new URLSearchParams(window.location.search);
  return params.get("replay");
}

export function useReplayPlayer(active: boolean): ReplayPlayerState {
  const [loading, setLoading] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [manifest, setManifest] = useState<ReplayManifestEntry[]>([]);
  const [activeReplayId, setActiveReplayId] = useState<string>("");
  const [archive, setArchive] = useState<FlightReplayArchive | null>(null);
  const [currentTimeS, setCurrentTimeS] = useState(0);
  const [paused, setPaused] = useState(false);
  const [playbackSpeed, setPlaybackSpeedState] = useState(2);

  const cacheRef = useRef<Map<string, FlightReplayArchive>>(new Map());
  const manifestRef = useRef<ReplayManifestEntry[]>([]);
  const durationRef = useRef<number>(0);
  const currentTimeRef = useRef<number>(0);
  const pausedRef = useRef<boolean>(false);
  const speedRef = useRef<number>(2);
  const loadTokenRef = useRef<number>(0);

  manifestRef.current = manifest;
  pausedRef.current = paused;
  speedRef.current = playbackSpeed;

  const durationS = useMemo(() => {
    if (!archive || archive.frames.length === 0) return 0;
    return archive.frames[archive.frames.length - 1].sim_time_s;
  }, [archive]);
  durationRef.current = durationS;

  const activateArchive = useCallback((arc: FlightReplayArchive) => {
    const startT = arc.frames[0]?.sim_time_s ?? 0;
    setArchive(arc);
    setActiveReplayId(arc.meta.id);
    currentTimeRef.current = startT;
    setCurrentTimeS(startT);
    setPaused(false);
    setError(null);
  }, []);

  const selectReplay = useCallback(
    async (replayId: string) => {
      const entry = manifestRef.current.find((m) => m.id === replayId);
      if (!entry) return;

      const cached = cacheRef.current.get(entry.id);
      if (cached) {
        activateArchive(cached);
        return;
      }

      const token = ++loadTokenRef.current;
      setLoading(true);
      setError(null);
      try {
        const arc = await fetchReplayArchive(entry.file);
        if (token !== loadTokenRef.current) return;
        cacheRef.current.set(entry.id, arc);
        activateArchive(arc);
      } catch (err) {
        if (token !== loadTokenRef.current) return;
        setError(err instanceof Error ? err.message : String(err));
      } finally {
        if (token === loadTokenRef.current) {
          setLoading(false);
        }
      }
    },
    [activateArchive]
  );

  const loadLocalFile = useCallback(
    async (file: File) => {
      const token = ++loadTokenRef.current;
      setLoading(true);
      setError(null);
      try {
        const buf = await file.arrayBuffer();
        const arc = await decodeReplayArrayBuffer(buf);
        if (token !== loadTokenRef.current) return;
        cacheRef.current.set(arc.meta.id, arc);
        setManifest((prev) => {
          if (prev.some((e) => e.id === arc.meta.id)) return prev;
          return [
            {
              id: arc.meta.id,
              title: arc.meta.title,
              subtitle: arc.meta.subtitle,
              description: arc.meta.description,
              category: arc.meta.category,
              file: file.name,
              size_bytes: file.size,
              duration_s: arc.meta.duration_s,
              frame_count: arc.meta.frame_count,
              departure_icao: arc.meta.departure_icao,
              destination_icao: arc.meta.destination_icao,
              outcome: arc.meta.outcome,
              checkride_passed: arc.meta.checkride_passed,
              checkride_score: arc.meta.checkride_score,
            },
            ...prev,
          ];
        });
        activateArchive(arc);
      } catch (err) {
        if (token !== loadTokenRef.current) return;
        setError(err instanceof Error ? err.message : String(err));
      } finally {
        if (token === loadTokenRef.current) {
          setLoading(false);
        }
      }
    },
    [activateArchive]
  );

  // Load manifest on first activation of Replay Mode
  useEffect(() => {
    if (!active) return;
    if (manifestRef.current.length > 0 && archive) return;

    let cancelled = false;
    const init = async () => {
      setLoading(true);
      setError(null);
      try {
        const man = await fetchReplayManifest();
        if (cancelled) return;
        setManifest(man.replays);
        manifestRef.current = man.replays;
        if (man.replays.length === 0) {
          setError("Replay manifest contains no recordings.");
          setLoading(false);
          return;
        }
        const requested = getInitialReplayParam();
        const chosen =
          (requested && man.replays.find((r) => r.id === requested)) || man.replays[0];
        const arc = await fetchReplayArchive(chosen.file);
        if (cancelled) return;
        cacheRef.current.set(chosen.id, arc);
        activateArchive(arc);
      } catch (err) {
        if (cancelled) return;
        setError(err instanceof Error ? err.message : String(err));
      } finally {
        if (!cancelled) setLoading(false);
      }
    };

    void init();
    return () => {
      cancelled = true;
    };
  }, [active, archive, activateArchive]);

  // Smooth 60 FPS playback loop
  useEffect(() => {
    if (!active || !archive) return;
    let rafId = 0;
    let lastMs = performance.now();

    const tick = (nowMs: number) => {
      const dtS = Math.min(0.1, Math.max(0, (nowMs - lastMs) / 1000));
      lastMs = nowMs;

      if (!pausedRef.current && durationRef.current > 0) {
        const nextT = currentTimeRef.current + dtS * speedRef.current;
        if (nextT >= durationRef.current) {
          currentTimeRef.current = durationRef.current;
          setCurrentTimeS(durationRef.current);
          setPaused(true);
        } else {
          currentTimeRef.current = nextT;
          setCurrentTimeS(nextT);
        }
      }
      rafId = window.requestAnimationFrame(tick);
    };

    rafId = window.requestAnimationFrame(tick);
    return () => {
      window.cancelAnimationFrame(rafId);
    };
  }, [active, archive]);

  const seek = useCallback(
    (simTimeS: number) => {
      const minT = archive?.frames[0]?.sim_time_s ?? 0;
      const maxT = durationRef.current;
      const clamped = Math.max(minT, Math.min(maxT, simTimeS));
      currentTimeRef.current = clamped;
      setCurrentTimeS(clamped);
    },
    [archive]
  );

  const stepSeconds = useCallback(
    (deltaS: number) => {
      seek(currentTimeRef.current + deltaS);
    },
    [seek]
  );

  const togglePaused = useCallback(() => {
    setPaused((prev) => {
      if (prev && currentTimeRef.current >= durationRef.current - 0.05 && durationRef.current > 0) {
        const startT = archive?.frames[0]?.sim_time_s ?? 0;
        currentTimeRef.current = startT;
        setCurrentTimeS(startT);
      }
      return !prev;
    });
  }, [archive]);

  const setPlaybackSpeed = useCallback((speed: number) => {
    setPlaybackSpeedState(Math.max(0.25, Math.min(20, speed)));
  }, []);

  const restart = useCallback(() => {
    const startT = archive?.frames[0]?.sim_time_s ?? 0;
    currentTimeRef.current = startT;
    setCurrentTimeS(startT);
    setPaused(false);
  }, [archive]);

  // Replay keyboard shortcuts: Space (play/pause), Left/Right (±5s, Shift ±15s)
  useEffect(() => {
    if (!active || !archive) return;
    const onKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      if (
        target &&
        (target.tagName === "INPUT" ||
          target.tagName === "SELECT" ||
          target.tagName === "TEXTAREA" ||
          target.isContentEditable)
      ) {
        return;
      }
      if (e.code === "Space") {
        e.preventDefault();
        togglePaused();
      } else if (e.code === "ArrowRight") {
        e.preventDefault();
        stepSeconds(e.shiftKey ? 15 : 5);
      } else if (e.code === "ArrowLeft") {
        e.preventDefault();
        stepSeconds(e.shiftKey ? -15 : -5);
      }
    };
    window.addEventListener("keydown", onKeyDown);
    return () => window.removeEventListener("keydown", onKeyDown);
  }, [active, archive, stepSeconds, togglePaused]);

  const frame: FlightTelemetryFrame | null = useMemo(() => {
    if (!archive || archive.frames.length === 0) return null;
    const { indexA, indexB, alpha } = findFrameBracket(archive.frames, currentTimeS);
    const interpolated = interpolateTelemetryFrame(
      archive.frames[indexA],
      archive.frames[indexB],
      alpha
    );
    return {
      ...interpolated,
      paused,
      time_warp: playbackSpeed,
    };
  }, [archive, currentTimeS, paused, playbackSpeed]);

  const trail = useMemo(() => {
    if (!archive || archive.frames.length === 0) return [];
    return buildTrailUpToTime(archive.frames, currentTimeS, 1200);
  }, [archive, currentTimeS]);

  return {
    loading,
    error,
    manifest,
    activeReplayId,
    archive,
    frame,
    world: archive?.world ?? null,
    trail,
    currentTimeS,
    durationS,
    paused,
    playbackSpeed,
    selectReplay,
    loadLocalFile,
    seek,
    stepSeconds,
    setPaused,
    togglePaused,
    setPlaybackSpeed,
    restart,
  };
}
