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
import { MAX_TRAIL_POINTS, sharedTelemetryStore } from "../store/telemetryStore";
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
  startTimeS: number;
  currentTimeS: number;
  durationS: number;
  paused: boolean;
  playbackSpeed: number;
  selectReplay: (replayId: string) => Promise<void>;
  loadLocalFile: (file: File) => Promise<void>;
  clearError: () => void;
  seek: (simTimeS: number) => void;
  stepSeconds: (deltaS: number) => void;
  setPaused: (paused: boolean) => void;
  togglePaused: () => void;
  setPlaybackSpeed: (speed: number) => void;
  restart: () => void;
}

const TIMELINE_UI_INTERVAL_MS = 80; // ~12.5 Hz React timeline updates while 3D/Six-Pack run at 60/120 FPS

function getInitialReplayParam(): string | null {
  if (typeof window === "undefined") return null;
  const params = new URLSearchParams(window.location.search);
  return params.get("replay");
}

function syncStoreTrail(frames: readonly FlightTelemetryFrame[], simTimeS: number): [number, number, number][] {
  const trail = buildTrailUpToTime(frames, simTimeS, MAX_TRAIL_POINTS);
  const store = sharedTelemetryStore;
  const count = Math.min(MAX_TRAIL_POINTS, trail.length);
  store.trailHead = 0;
  store.trailCount = count;
  for (let i = 0; i < count; i++) {
    const pt = trail[i];
    store.trailRing[i * 3] = pt[0];
    store.trailRing[i * 3 + 1] = pt[1];
    store.trailRing[i * 3 + 2] = pt[2];
  }
  store.trailVersion++;
  return trail;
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
  const archiveRef = useRef<FlightReplayArchive | null>(null);
  const durationRef = useRef<number>(0);
  const currentTimeRef = useRef<number>(0);
  const pausedRef = useRef<boolean>(false);
  const speedRef = useRef<number>(2);
  const loadTokenRef = useRef<number>(0);
  const lastUiSyncMsRef = useRef<number>(0);
  const lastTrailIndexRef = useRef<number>(-1);

  manifestRef.current = manifest;
  archiveRef.current = archive;
  pausedRef.current = paused;
  speedRef.current = playbackSpeed;

  const startTimeS = useMemo(() => {
    if (!archive || archive.frames.length === 0) return 0;
    return archive.frames[0].sim_time_s;
  }, [archive]);

  const durationS = useMemo(() => {
    if (!archive || archive.frames.length === 0) return 0;
    return archive.frames[archive.frames.length - 1].sim_time_s;
  }, [archive]);
  durationRef.current = durationS;

  const pushSampleToStore = useCallback((arc: FlightReplayArchive, tS: number, nowMs: number) => {
    if (arc.frames.length === 0) return;
    const br = findFrameBracket(arc.frames, tS);
    const interp = interpolateTelemetryFrame(
      arc.frames[br.indexA],
      arc.frames[br.indexB],
      br.alpha
    );
    interp.paused = pausedRef.current;
    interp.time_warp = speedRef.current;
    if (br.indexA !== lastTrailIndexRef.current) {
      lastTrailIndexRef.current = br.indexA;
      syncStoreTrail(arc.frames, arc.frames[br.indexA].sim_time_s);
    }
    sharedTelemetryStore.ingestFrameObject(interp, nowMs);
  }, []);

  const activateArchive = useCallback(
    (arc: FlightReplayArchive) => {
      const startT = arc.frames[0]?.sim_time_s ?? 0;
      archiveRef.current = arc;
      lastTrailIndexRef.current = -1;
      setArchive(arc);
      setActiveReplayId(arc.meta.id);
      currentTimeRef.current = startT;
      setCurrentTimeS(startT);
      pausedRef.current = false;
      setPaused(false);
      setError(null);
      sharedTelemetryStore.resetSessionData();
      sharedTelemetryStore.setWorld(arc.world);
      pushSampleToStore(arc, startT, performance.now());
    },
    [pushSampleToStore]
  );

  const clearError = useCallback(() => {
    setError(null);
  }, []);

  const selectReplay = useCallback(
    async (replayId: string) => {
      const entry = manifestRef.current.find((m) => m.id === replayId);
      if (!entry) return;

      const token = ++loadTokenRef.current;
      const cached = cacheRef.current.get(entry.id);
      if (cached) {
        setLoading(false);
        activateArchive(cached);
        return;
      }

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
        const newEntry: ReplayManifestEntry = {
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
        };
        setManifest((prev) => {
          const next = prev.some((e) => e.id === arc.meta.id)
            ? prev.map((e) => (e.id === arc.meta.id ? newEntry : e))
            : [newEntry, ...prev];
          manifestRef.current = next;
          return next;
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

  // Load manifest on first activation of Replay Mode (or re-push world to store on mode switch)
  useEffect(() => {
    if (!active) return;
    if (manifestRef.current.length > 0 && archiveRef.current) {
      sharedTelemetryStore.setWorld(archiveRef.current.world);
      lastTrailIndexRef.current = -1;
      pushSampleToStore(archiveRef.current, currentTimeRef.current, performance.now());
      return;
    }

    let cancelled = false;
    const token = ++loadTokenRef.current;
    const init = async () => {
      setLoading(true);
      setError(null);
      try {
        const man = await fetchReplayManifest();
        if (cancelled || token !== loadTokenRef.current) return;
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
        if (cancelled || token !== loadTokenRef.current) return;
        cacheRef.current.set(chosen.id, arc);
        activateArchive(arc);
      } catch (err) {
        if (cancelled || token !== loadTokenRef.current) return;
        setError(err instanceof Error ? err.message : String(err));
      } finally {
        if (!cancelled && token === loadTokenRef.current) setLoading(false);
      }
    };

    void init();
    return () => {
      cancelled = true;
    };
  }, [active, activateArchive, pushSampleToStore]);

  // Zero-GC 60/120 FPS playback loop feeding sharedTelemetryStore; throttled React UI timeline updates
  useEffect(() => {
    if (!active || !archive) return;
    let rafId = 0;
    let lastMs = performance.now();

    const tick = (nowMs: number) => {
      const dtS = Math.min(0.1, Math.max(0, (nowMs - lastMs) / 1000));
      lastMs = nowMs;

      if (!pausedRef.current && durationRef.current > 0) {
        let nextT = currentTimeRef.current + dtS * speedRef.current;
        let hitEnd = false;
        if (nextT >= durationRef.current) {
          nextT = durationRef.current;
          hitEnd = true;
        }
        currentTimeRef.current = nextT;
        pushSampleToStore(archive, nextT, nowMs);

        if (hitEnd || nowMs - lastUiSyncMsRef.current >= TIMELINE_UI_INTERVAL_MS) {
          lastUiSyncMsRef.current = nowMs;
          setCurrentTimeS(nextT);
          if (hitEnd) {
            pausedRef.current = true;
            setPaused(true);
          }
        }
      }
      rafId = window.requestAnimationFrame(tick);
    };

    rafId = window.requestAnimationFrame(tick);
    return () => {
      window.cancelAnimationFrame(rafId);
    };
  }, [active, archive, pushSampleToStore]);

  const seek = useCallback(
    (simTimeS: number) => {
      const arc = archiveRef.current;
      const minT = arc?.frames[0]?.sim_time_s ?? 0;
      const maxT = durationRef.current;
      const clamped = Math.max(minT, Math.min(maxT, simTimeS));
      currentTimeRef.current = clamped;
      lastTrailIndexRef.current = -1;
      setCurrentTimeS(clamped);
      if (arc) {
        pushSampleToStore(arc, clamped, performance.now());
      }
    },
    [pushSampleToStore]
  );

  const stepSeconds = useCallback(
    (deltaS: number) => {
      seek(currentTimeRef.current + deltaS);
    },
    [seek]
  );

  const togglePaused = useCallback(() => {
    const wasPaused = pausedRef.current;
    if (wasPaused && currentTimeRef.current >= durationRef.current - 0.05 && durationRef.current > 0) {
      const startT = archiveRef.current?.frames[0]?.sim_time_s ?? 0;
      currentTimeRef.current = startT;
      lastTrailIndexRef.current = -1;
      setCurrentTimeS(startT);
    }
    const nextPaused = !wasPaused;
    pausedRef.current = nextPaused;
    setPaused(nextPaused);
    if (archiveRef.current) {
      pushSampleToStore(archiveRef.current, currentTimeRef.current, performance.now());
    }
  }, [pushSampleToStore]);

  const setPlaybackSpeed = useCallback((speed: number) => {
    setPlaybackSpeedState(Math.max(0.25, Math.min(20, speed)));
  }, []);

  const restart = useCallback(() => {
    const startT = archiveRef.current?.frames[0]?.sim_time_s ?? 0;
    currentTimeRef.current = startT;
    lastTrailIndexRef.current = -1;
    pausedRef.current = false;
    setCurrentTimeS(startT);
    setPaused(false);
    if (archiveRef.current) {
      pushSampleToStore(archiveRef.current, startT, performance.now());
    }
  }, [pushSampleToStore]);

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

  const bracket = useMemo(() => {
    if (!archive || archive.frames.length === 0) return null;
    return findFrameBracket(archive.frames, currentTimeS);
  }, [archive, currentTimeS]);

  const frame: FlightTelemetryFrame | null = useMemo(() => {
    if (!archive || !bracket) return null;
    const interpolated = interpolateTelemetryFrame(
      archive.frames[bracket.indexA],
      archive.frames[bracket.indexB],
      bracket.alpha
    );
    return {
      ...interpolated,
      paused,
      time_warp: playbackSpeed,
    };
  }, [archive, bracket, paused, playbackSpeed]);

  const trailKeyIndex = bracket?.indexA ?? -1;
  const trail = useMemo(() => {
    if (!archive || archive.frames.length === 0 || trailKeyIndex < 0) return [];
    const anchorTime = archive.frames[trailKeyIndex].sim_time_s;
    return buildTrailUpToTime(archive.frames, anchorTime, MAX_TRAIL_POINTS);
  }, [archive, trailKeyIndex]);

  return {
    loading,
    error,
    manifest,
    activeReplayId,
    archive,
    frame,
    world: archive?.world ?? null,
    trail,
    startTimeS,
    currentTimeS,
    durationS,
    paused,
    playbackSpeed,
    selectReplay,
    loadLocalFile,
    clearError,
    seek,
    stepSeconds,
    setPaused,
    togglePaused,
    setPlaybackSpeed,
    restart,
  };
}
