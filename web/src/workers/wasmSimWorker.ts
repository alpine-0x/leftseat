/// <reference lib="webworker" />

interface WasmModule {
  HEAPU8: Uint8Array;
  ccall?: (
    ident: string,
    returnType: "number" | "string" | "boolean" | null,
    argTypes: ("string" | "number")[],
    args: (string | number)[]
  ) => unknown;
  _malloc?: (size: number) => number;
  _free?: (ptr: number) => void;
  stringToUTF8?: (str: string, outPtr: number, maxBytesToWrite: number) => void;
  lengthBytesUTF8?: (str: string) => number;
  _leftseat_wasm_init?: (dataDirPtr: number) => number;
  _leftseat_wasm_apply_lscb?: (ptr: number, len: number) => number;
  _leftseat_wasm_step?: (dtS: number) => number;
  _leftseat_wasm_get_lsfb_ptr?: () => number;
  _leftseat_wasm_get_lsfb_len?: () => number;
  _leftseat_wasm_get_lswb_ptr?: () => number;
  _leftseat_wasm_get_lswb_len?: () => number;
  _leftseat_wasm_get_world_seq?: () => number;
}

type WasmFactory = (opts: { locateFile: (path: string) => string }) => Promise<WasmModule>;

export type WorkerInMessage =
  | { type: "init"; baseUrl: string }
  | { type: "lscb"; buffer: ArrayBuffer }
  | { type: "stop" };

export type WorkerOutMessage =
  | { type: "ready" }
  | { type: "world"; buffer: ArrayBuffer; worldSeq: number }
  | { type: "frame"; buffer: ArrayBuffer }
  | { type: "error"; message: string };

let mod: WasmModule | null = null;
let lscbHeapPtr = 0;
let lastWorldSeq = -1;
let tickTimer: ReturnType<typeof setInterval> | null = null;
let running = false;

function postWorldIfChanged(m: WasmModule): void {
  const worldSeq = m._leftseat_wasm_get_world_seq ? m._leftseat_wasm_get_world_seq() : 0;
  if (worldSeq === lastWorldSeq) return;
  const ptr = m._leftseat_wasm_get_lswb_ptr ? m._leftseat_wasm_get_lswb_ptr() : 0;
  const len = m._leftseat_wasm_get_lswb_len ? m._leftseat_wasm_get_lswb_len() : 0;
  if (ptr > 0 && len > 0) {
    lastWorldSeq = worldSeq;
    const copy = m.HEAPU8.slice(ptr, ptr + len);
    const msg: WorkerOutMessage = { type: "world", buffer: copy.buffer, worldSeq };
    self.postMessage(msg, [copy.buffer]);
  }
}

function postTelemetryFrame(m: WasmModule): void {
  const ptr = m._leftseat_wasm_get_lsfb_ptr ? m._leftseat_wasm_get_lsfb_ptr() : 0;
  const len = m._leftseat_wasm_get_lsfb_len ? m._leftseat_wasm_get_lsfb_len() : 0;
  if (ptr > 0 && len >= 544) {
    const copy = m.HEAPU8.slice(ptr, ptr + len);
    const msg: WorkerOutMessage = { type: "frame", buffer: copy.buffer };
    self.postMessage(msg, [copy.buffer]);
  }
}

function applyLscbBuffer(m: WasmModule, buf: ArrayBuffer): void {
  if (!m._leftseat_wasm_apply_lscb || buf.byteLength < 64) return;
  if (lscbHeapPtr === 0 && m._malloc) {
    lscbHeapPtr = m._malloc(64);
  }
  if (lscbHeapPtr === 0) return;
  m.HEAPU8.set(new Uint8Array(buf, 0, 64), lscbHeapPtr);
  m._leftseat_wasm_apply_lscb(lscbHeapPtr, 64);
}

async function initWasm(baseUrl: string): Promise<void> {
  const normBase = baseUrl.endsWith("/") ? baseUrl : `${baseUrl}/`;
  const wasmJsUrl = `${normBase}wasm/leftseat_wasm.js`;
  const imported = (await import(/* @vite-ignore */ wasmJsUrl)) as { default?: WasmFactory } | WasmFactory;
  const factory: WasmFactory | undefined =
    typeof imported === "function" ? imported : imported?.default;
  if (typeof factory !== "function") {
    throw new Error(`Failed to load LeftSeatWasm factory from ${wasmJsUrl}`);
  }

  const instance = await factory({
    locateFile: (path: string) => `${normBase}wasm/${path}`,
  });
  mod = instance;

  if (instance.ccall) {
    const rc = instance.ccall("leftseat_wasm_init", "number", ["string"], ["/data"]) as number;
    if (rc !== 0) {
      throw new Error(`leftseat_wasm_init('/data') failed with code ${rc}`);
    }
  } else if (instance._leftseat_wasm_init && instance._malloc && instance.stringToUTF8) {
    const bytes = instance.lengthBytesUTF8 ? instance.lengthBytesUTF8("/data") + 1 : 16;
    const strPtr = instance._malloc(bytes);
    instance.stringToUTF8("/data", strPtr, bytes);
    const rc = instance._leftseat_wasm_init(strPtr);
    instance._free?.(strPtr);
    if (rc !== 0) {
      throw new Error(`leftseat_wasm_init('/data') failed with code ${rc}`);
    }
  } else {
    throw new Error("leftseat_wasm_init ABI symbol not found in WASM module");
  }

  if (instance._malloc) {
    lscbHeapPtr = instance._malloc(64);
  }

  running = true;
  self.postMessage({ type: "ready" } satisfies WorkerOutMessage);
  postWorldIfChanged(instance);
  postTelemetryFrame(instance);

  let lastMs = performance.now();
  tickTimer = setInterval(() => {
    if (!running || !mod) return;
    const nowMs = performance.now();
    const dtS = Math.min(0.05, Math.max(1 / 120, (nowMs - lastMs) / 1000));
    lastMs = nowMs;

    mod._leftseat_wasm_step?.(dtS);
    postWorldIfChanged(mod);
    postTelemetryFrame(mod);
  }, 16);
}

self.onmessage = (ev: MessageEvent<WorkerInMessage>) => {
  const msg = ev.data;
  if (msg.type === "init") {
    void initWasm(msg.baseUrl).catch((err) => {
      const out: WorkerOutMessage = {
        type: "error",
        message: err instanceof Error ? err.message : String(err),
      };
      self.postMessage(out);
    });
  } else if (msg.type === "lscb") {
    if (mod) {
      applyLscbBuffer(mod, msg.buffer);
    }
  } else if (msg.type === "stop") {
    running = false;
    if (tickTimer !== null) {
      clearInterval(tickTimer);
      tickTimer = null;
    }
  }
};
