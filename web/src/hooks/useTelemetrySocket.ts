import { useCallback, useEffect, useRef, useState } from "react";
import type {
  ChaosType,
  FlightTelemetryFrame,
  ScenarioSummary,
  WorldData,
} from "../types/telemetry";

export interface TelemetrySocketState {
  connected: boolean;
  frame: FlightTelemetryFrame | null;
  world: WorldData | null;
  scenarios: ScenarioSummary[];
  trail: [number, number, number][];
  sendWsCommand: (cmd: Record<string, unknown>) => void;
  loadScenario: (scenarioId: string) => Promise<void>;
  setControlMode: (mode: "AUTONOMOUS" | "MANUAL") => Promise<{ ua_recovery_armed?: boolean }>;
  setTimeWarp: (factor: number) => Promise<void>;
  setPaused: (paused: boolean) => Promise<void>;
  injectChaos: (chaosType: ChaosType) => Promise<void>;
  sendManualInput: (payload: Record<string, unknown>) => void;
  clearTrail: () => void;
}

const MAX_TRAIL_POINTS = 1200;

function wsUrlForPath(path: string): string {
  const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${window.location.host}${path}`;
}

export function useTelemetrySocket(enabled = true): TelemetrySocketState {
  const [connected, setConnected] = useState(false);
  const [frame, setFrame] = useState<FlightTelemetryFrame | null>(null);
  const [world, setWorld] = useState<WorldData | null>(null);
  const [scenarios, setScenarios] = useState<ScenarioSummary[]>([]);
  const [trail, setTrail] = useState<[number, number, number][]>([]);

  const wsRef = useRef<WebSocket | null>(null);
  const lastTrailTimeRef = useRef<number>(-10);
  const lastScenarioRef = useRef<string>("");

  const fetchWorld = useCallback(async () => {
    try {
      const res = await fetch("/api/world");
      if (res.ok) {
        const data = (await res.json()) as WorldData;
        setWorld(data);
      }
    } catch {
      // retry on next reconnect
    }
  }, []);

  const fetchScenarios = useCallback(async () => {
    try {
      const res = await fetch("/api/scenarios");
      if (res.ok) {
        const data = (await res.json()) as { scenarios: ScenarioSummary[] };
        setScenarios(data.scenarios);
      }
    } catch {
      // ignore offline transient
    }
  }, []);

  useEffect(() => {
    if (!enabled) {
      setConnected(false);
      wsRef.current?.close();
      wsRef.current = null;
      return;
    }

    void fetchScenarios();
    void fetchWorld();

    let alive = true;
    let reconnectTimer: number | null = null;

    const connect = () => {
      if (!alive) return;
      const ws = new WebSocket(wsUrlForPath("/ws/telemetry"));
      wsRef.current = ws;

      ws.onopen = () => {
        if (!alive) return;
        setConnected(true);
        void fetchWorld();
      };

      ws.onmessage = (ev) => {
        if (!alive) return;
        try {
          const parsed = JSON.parse(ev.data as string) as FlightTelemetryFrame & {
            type?: string;
          };
          if (parsed.type === "error") return;
          setFrame(parsed);

          if (parsed.scenario_id !== lastScenarioRef.current) {
            lastScenarioRef.current = parsed.scenario_id;
            lastTrailTimeRef.current = -10;
            setTrail([]);
            void fetchWorld();
          }

          if (
            parsed.sim_time_s < lastTrailTimeRef.current - 1.0 ||
            parsed.sim_time_s - lastTrailTimeRef.current >= 0.45
          ) {
            if (parsed.sim_time_s < lastTrailTimeRef.current - 1.0) {
              setTrail([[parsed.lat_deg, parsed.lon_deg, parsed.alt_msl_ft]]);
            } else {
              setTrail((prev) => {
                const next: [number, number, number][] = [
                  ...prev,
                  [parsed.lat_deg, parsed.lon_deg, parsed.alt_msl_ft],
                ];
                return next.length > MAX_TRAIL_POINTS
                  ? next.slice(next.length - MAX_TRAIL_POINTS)
                  : next;
              });
            }
            lastTrailTimeRef.current = parsed.sim_time_s;
          }
        } catch {
          // ignore malformed frame
        }
      };

      ws.onclose = () => {
        if (!alive) return;
        setConnected(false);
        wsRef.current = null;
        reconnectTimer = window.setTimeout(connect, 1200);
      };

      ws.onerror = () => {
        ws.close();
      };
    };

    connect();
    return () => {
      alive = false;
      if (reconnectTimer !== null) window.clearTimeout(reconnectTimer);
      wsRef.current?.close();
    };
  }, [enabled, fetchScenarios, fetchWorld]);

  const sendWsCommand = useCallback((cmd: Record<string, unknown>) => {
    const ws = wsRef.current;
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(cmd));
    }
  }, []);

  const loadScenario = useCallback(
    async (scenarioId: string) => {
      await fetch("/api/scenario", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ scenario_id: scenarioId }),
      });
      setTrail([]);
      lastTrailTimeRef.current = -10;
      await fetchWorld();
    },
    [fetchWorld]
  );

  const setControlMode = useCallback(async (mode: "AUTONOMOUS" | "MANUAL") => {
    const res = await fetch("/api/control/mode", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode }),
    });
    if (res.ok) {
      return (await res.json()) as { ua_recovery_armed?: boolean };
    }
    return {};
  }, []);

  const setTimeWarp = useCallback(async (factor: number) => {
    await fetch("/api/control/time", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ time_warp: factor }),
    });
  }, []);

  const setPaused = useCallback(async (paused: boolean) => {
    await fetch("/api/control/time", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ paused }),
    });
  }, []);

  const injectChaos = useCallback(async (chaosType: ChaosType) => {
    await fetch("/api/chaos", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ chaos_type: chaosType }),
    });
  }, []);

  const sendManualInput = useCallback(
    (payload: Record<string, unknown>) => {
      const ws = wsRef.current;
      if (ws && ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ type: "manual_input", payload }));
      } else {
        void fetch("/api/control/manual", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(payload),
        });
      }
    },
    []
  );

  const clearTrail = useCallback(() => {
    setTrail([]);
    lastTrailTimeRef.current = -10;
  }, []);

  return {
    connected,
    frame,
    world,
    scenarios,
    trail,
    sendWsCommand,
    loadScenario,
    setControlMode,
    setTimeWarp,
    setPaused,
    injectChaos,
    sendManualInput,
    clearTrail,
  };
}
