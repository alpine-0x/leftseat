import { useCallback, useEffect, useRef, useState } from "react";
import {
  LSCB_OP_INJECT_CHAOS,
  LSCB_OP_LOAD_SCENARIO,
  LSCB_OP_MANUAL_INPUT,
  LSCB_OP_SET_ESP,
  LSCB_OP_SET_MODE,
  LSCB_OP_SET_TIME,
  LSCB_PACKET_BYTES,
  decodeLsfbFrame,
  decodeLswbWorld,
  encodeLscbCommand,
  type LscbCommandInput,
} from "../protocol/binaryCodec";
import { U, sharedTelemetryStore } from "../store/telemetryStore";
import {
  isFlapDetentDeg,
  isFuelSelector,
  isMagnetoPosition,
  type ChaosType,
  type ControlMode,
  type FlightTelemetryFrame,
  type ManualInputPayload,
  type ScenarioSummary,
  type WorldData,
} from "../types/telemetry";
import type { WorkerInMessage, WorkerOutMessage } from "../workers/wasmSimWorker";

export type LiveTransportKind = "wasm" | "server";
export type LiveTransportMode = "live" | "disabled";

export interface LiveTransportState {
  activeTransport: LiveTransportKind;
  fallbackFromServer: boolean;
  connected: boolean;
  workerError: string | null;
  frame: FlightTelemetryFrame | null;
  world: WorldData | null;
  scenarios: ScenarioSummary[];
  trail: [number, number, number][];
  sendLscb: (cmd: LscbCommandInput) => void;
  loadScenario: (scenarioId: string) => Promise<void>;
  setControlMode: (mode: ControlMode) => Promise<{ ua_recovery_armed?: boolean }>;
  setTimeWarp: (factor: number) => Promise<void>;
  setPaused: (paused: boolean) => Promise<void>;
  setEspEnabled: (enabled: boolean) => Promise<void>;
  injectChaos: (chaosType: ChaosType) => Promise<void>;
  sendManualInput: (payload: ManualInputPayload) => void;
  clearTrail: () => void;
}

function wsUrlForPath(path: string): string {
  const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
  return `${proto}//${window.location.host}${path}`;
}

function resolveWorkerBaseUrl(): string {
  const rawBase = import.meta.env.BASE_URL || "./";
  if (typeof window === "undefined") return rawBase;
  return new URL(rawBase, window.location.href).href;
}

export function manualPayloadToLscb(payload: ManualInputPayload): LscbCommandInput {
  const switches: LscbCommandInput["switches"] = {};
  let hasSwitch = false;
  const checkBool = (key: keyof NonNullable<LscbCommandInput["switches"]>) => {
    if (typeof payload[key] === "boolean") {
      switches[key] = payload[key];
      hasSwitch = true;
    }
  };
  checkBool("parking_brake");
  checkBool("master_bat");
  checkBool("master_alt");
  checkBool("avionics_master");
  checkBool("pitot_heat");
  checkBool("carb_heat");
  checkBool("beacon_light");
  checkBool("nav_lights");
  checkBool("strobe_lights");
  checkBool("taxi_light");
  checkBool("landing_light");
  checkBool("primer_locked");

  return {
    cmd_opcode: LSCB_OP_MANUAL_INPUT,
    takeover: Boolean(payload.takeover),
    esp_enabled: typeof payload.esp_enabled === "boolean" ? payload.esp_enabled : undefined,
    aileron: typeof payload.aileron === "number" ? payload.aileron : undefined,
    elevator: typeof payload.elevator === "number" ? payload.elevator : undefined,
    rudder: typeof payload.rudder === "number" ? payload.rudder : undefined,
    elevator_trim: typeof payload.elevator_trim === "number" ? payload.elevator_trim : undefined,
    left_brake: typeof payload.left_brake === "number" ? payload.left_brake : undefined,
    right_brake: typeof payload.right_brake === "number" ? payload.right_brake : undefined,
    throttle: typeof payload.throttle === "number" ? payload.throttle : undefined,
    mixture: typeof payload.mixture === "number" ? payload.mixture : undefined,
    kollsman_inhg: typeof payload.kollsman_inhg === "number" ? payload.kollsman_inhg : undefined,
    com_freq_mhz: typeof payload.com_freq_mhz === "number" ? payload.com_freq_mhz : undefined,
    nav_freq_mhz: typeof payload.nav_freq_mhz === "number" ? payload.nav_freq_mhz : undefined,
    obs_deg: typeof payload.obs_deg === "number" ? payload.obs_deg : undefined,
    flaps_detent_deg: isFlapDetentDeg(payload.flaps_detent_deg)
      ? payload.flaps_detent_deg
      : undefined,
    fuel_selector:
      isFuelSelector(payload.fuel_selector) || typeof payload.fuel_selector === "number"
        ? payload.fuel_selector
        : undefined,
    magneto_switch:
      isMagnetoPosition(payload.magneto_switch) || typeof payload.magneto_switch === "number"
        ? payload.magneto_switch
        : undefined,
    primer_stroke_count:
      typeof payload.primer_stroke_count === "number" ? payload.primer_stroke_count : undefined,
    switches: hasSwitch ? switches : undefined,
  };
}

export function useLiveTransport(
  mode: LiveTransportMode,
  requestedTransport: LiveTransportKind
): LiveTransportState {
  const enabled = mode === "live";
  const [activeTransport, setActiveTransport] = useState<LiveTransportKind>(requestedTransport);
  const [fallbackFromServer, setFallbackFromServer] = useState(false);
  const [connected, setConnected] = useState(false);
  const [workerError, setWorkerError] = useState<string | null>(null);
  const [, setPanelTick] = useState(0);
  const [world, setWorld] = useState<WorldData | null>(null);
  const [scenarios, setScenarios] = useState<ScenarioSummary[]>([]);

  const wsRef = useRef<WebSocket | null>(null);
  const workerRef = useRef<Worker | null>(null);
  const clientSeqRef = useRef(0);
  const lscbScratchRef = useRef(new Uint8Array(LSCB_PACKET_BYTES));
  const lastWorldSeqRef = useRef(-1);
  const scenariosRef = useRef<ScenarioSummary[]>([]);
  scenariosRef.current = scenarios;

  // Sync requested transport changes
  useEffect(() => {
    setActiveTransport(requestedTransport);
    setFallbackFromServer(false);
    setWorkerError(null);
  }, [requestedTransport]);

  // Subscribe to throttled telemetry store updates (~12.5 Hz) and world updates
  useEffect(() => {
    if (!enabled) return;
    const unsubPanel = sharedTelemetryStore.subscribePanel(() => {
      setPanelTick((v) => v + 1);
    });
    const unsubWorld = sharedTelemetryStore.subscribeWorld(() => {
      const w = sharedTelemetryStore.world;
      setWorld(w);
      if (w?.scenario_catalog && w.scenario_catalog.length > 0) {
        setScenarios(w.scenario_catalog);
      }
    });
    return () => {
      unsubPanel();
      unsubWorld();
    };
  }, [enabled]);

  const fetchServerWorld = useCallback(async () => {
    try {
      const res = await fetch("/api/world.bin");
      if (res.ok) {
        const buf = await res.arrayBuffer();
        const w = decodeLswbWorld(buf);
        lastWorldSeqRef.current = w.world_seq ?? 0;
        sharedTelemetryStore.setWorld(w);
      }
    } catch {
      // ignore transient offline fetch
    }
  }, []);

  const fetchServerScenarios = useCallback(async () => {
    try {
      const res = await fetch("/api/scenarios.bin");
      if (res.ok) {
        const buf = await res.arrayBuffer();
        const w = decodeLswbWorld(buf);
        if (w.scenario_catalog && w.scenario_catalog.length > 0) {
          setScenarios(w.scenario_catalog);
        }
      }
    } catch {
      // fallback to catalog inside /api/world.bin
    }
  }, []);

  // Active transport lifecycle (Server binary WS or WASM Web Worker)
  useEffect(() => {
    if (!enabled) {
      setConnected(false);
      wsRef.current?.close();
      wsRef.current = null;
      if (workerRef.current) {
        workerRef.current.postMessage({ type: "stop" } satisfies WorkerInMessage);
        workerRef.current.terminate();
        workerRef.current = null;
      }
      return;
    }

    sharedTelemetryStore.resetSessionData();
    lastWorldSeqRef.current = -1;

    if (activeTransport === "server") {
      let alive = true;
      let openedOnce = false;
      let reconnectTimer: number | null = null;
      let initialFallbackTimer: number | null = null;

      void fetchServerScenarios();
      void fetchServerWorld();

      const triggerWasmFallback = () => {
        if (!alive) return;
        wsRef.current?.close();
        wsRef.current = null;
        setFallbackFromServer(true);
        setActiveTransport("wasm");
      };

      const connect = () => {
        if (!alive) return;
        const ws = new WebSocket(wsUrlForPath("/ws/telemetry"));
        ws.binaryType = "arraybuffer";
        wsRef.current = ws;

        if (!openedOnce) {
          initialFallbackTimer = window.setTimeout(() => {
            if (alive && !openedOnce) {
              triggerWasmFallback();
            }
          }, 1800);
        }

        ws.onopen = () => {
          if (!alive) return;
          openedOnce = true;
          if (initialFallbackTimer !== null) {
            window.clearTimeout(initialFallbackTimer);
            initialFallbackTimer = null;
          }
          setConnected(true);
          void fetchServerWorld();
        };

        ws.onmessage = (ev) => {
          if (!alive) return;
          if (ev.data instanceof ArrayBuffer) {
            const bytes = new Uint8Array(ev.data);
            if (
              bytes.byteLength >= 4 &&
              bytes[0] === 0x4c &&
              bytes[1] === 0x53 &&
              bytes[2] === 0x57 &&
              bytes[3] === 0x42
            ) {
              const w = decodeLswbWorld(bytes);
              lastWorldSeqRef.current = w.world_seq ?? 0;
              sharedTelemetryStore.setWorld(w);
              return;
            }
            decodeLsfbFrame(bytes, sharedTelemetryStore);
            const wSeq = sharedTelemetryStore.uints[U.WORLD_SEQ];
            if (wSeq !== lastWorldSeqRef.current) {
              lastWorldSeqRef.current = wSeq;
              void fetchServerWorld();
            }
          }
        };

        ws.onclose = () => {
          if (!alive) return;
          setConnected(false);
          wsRef.current = null;
          if (!openedOnce) {
            triggerWasmFallback();
          } else {
            reconnectTimer = window.setTimeout(connect, 1200);
          }
        };

        ws.onerror = () => {
          ws.close();
        };
      };

      connect();
      return () => {
        alive = false;
        if (initialFallbackTimer !== null) window.clearTimeout(initialFallbackTimer);
        if (reconnectTimer !== null) window.clearTimeout(reconnectTimer);
        wsRef.current?.close();
        wsRef.current = null;
      };
    }

    // LIVE (WASM) Web Worker
    let alive = true;
    setConnected(false);
    setWorkerError(null);

    const worker = new Worker(new URL("../workers/wasmSimWorker.ts", import.meta.url), {
      type: "module",
    });
    workerRef.current = worker;

    worker.onmessage = (ev: MessageEvent<WorkerOutMessage>) => {
      if (!alive) return;
      const msg = ev.data;
      if (msg.type === "ready") {
        setConnected(true);
        setWorkerError(null);
      } else if (msg.type === "world") {
        const w = decodeLswbWorld(msg.buffer);
        lastWorldSeqRef.current = msg.worldSeq;
        sharedTelemetryStore.setWorld(w);
      } else if (msg.type === "frame") {
        decodeLsfbFrame(msg.buffer, sharedTelemetryStore);
      } else if (msg.type === "error") {
        setConnected(false);
        setWorkerError(msg.message);
      }
    };

    worker.onerror = (err) => {
      if (!alive) return;
      setConnected(false);
      setWorkerError(err.message || "WASM Worker error");
    };

    worker.postMessage({
      type: "init",
      baseUrl: resolveWorkerBaseUrl(),
    } satisfies WorkerInMessage);

    return () => {
      alive = false;
      worker.postMessage({ type: "stop" } satisfies WorkerInMessage);
      worker.terminate();
      workerRef.current = null;
    };
  }, [enabled, activeTransport, fetchServerScenarios, fetchServerWorld]);

  const sendLscb = useCallback((cmd: LscbCommandInput) => {
    const seq = ++clientSeqRef.current;
    const pkt = encodeLscbCommand({ ...cmd, client_seq: seq }, lscbScratchRef.current);

    if (workerRef.current) {
      const copy = pkt.slice();
      workerRef.current.postMessage(
        { type: "lscb", buffer: copy.buffer } satisfies WorkerInMessage,
        [copy.buffer]
      );
      return;
    }

    const ws = wsRef.current;
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(pkt);
    }
  }, []);

  const loadScenario = useCallback(
    async (scenarioId: string) => {
      const idx = scenariosRef.current.findIndex((s) => s.id === scenarioId);
      const scenarioIndex = idx >= 0 ? (scenariosRef.current[idx].index ?? idx) : 0;
      sharedTelemetryStore.resetSessionData();
      sendLscb({
        cmd_opcode: LSCB_OP_LOAD_SCENARIO,
        scenario_index: scenarioIndex,
      });
    },
    [sendLscb]
  );

  const setControlMode = useCallback(
    async (mode: ControlMode) => {
      sendLscb({
        cmd_opcode: LSCB_OP_SET_MODE,
        control_mode: mode,
      });
      return {};
    },
    [sendLscb]
  );

  const setTimeWarp = useCallback(
    async (factor: number) => {
      sendLscb({
        cmd_opcode: LSCB_OP_SET_TIME,
        time_warp: factor,
      });
    },
    [sendLscb]
  );

  const setPaused = useCallback(
    async (paused: boolean) => {
      sendLscb({
        cmd_opcode: LSCB_OP_SET_TIME,
        paused,
      });
    },
    [sendLscb]
  );

  const setEspEnabled = useCallback(
    async (espEnabled: boolean) => {
      sendLscb({
        cmd_opcode: LSCB_OP_SET_ESP,
        esp_enabled: espEnabled,
      });
    },
    [sendLscb]
  );

  const injectChaos = useCallback(
    async (chaosType: ChaosType) => {
      sendLscb({
        cmd_opcode: LSCB_OP_INJECT_CHAOS,
        chaos: chaosType,
      });
    },
    [sendLscb]
  );

  const sendManualInput = useCallback(
    (payload: ManualInputPayload) => {
      sendLscb(manualPayloadToLscb(payload));
    },
    [sendLscb]
  );

  const clearTrail = useCallback(() => {
    sharedTelemetryStore.clearTrail();
  }, []);

  const frame = enabled && sharedTelemetryStore.hasFrame ? sharedTelemetryStore.liveFrame : null;

  return {
    activeTransport,
    fallbackFromServer,
    connected,
    workerError,
    frame,
    world,
    scenarios,
    trail: [],
    sendLscb,
    loadScenario,
    setControlMode,
    setTimeWarp,
    setPaused,
    setEspEnabled,
    injectChaos,
    sendManualInput,
    clearTrail,
  };
}
