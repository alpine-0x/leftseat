import { useEffect, useRef, useState } from "react";
import { LSCB_OP_MANUAL_INPUT, type LscbCommandInput } from "../protocol/binaryCodec";
import { S, sharedTelemetryStore } from "../store/telemetryStore";

export interface ManualAxesState {
  aileron: number;
  elevator: number;
  rudder: number;
  throttle: number;
  left_brake: number;
  right_brake: number;
  gamepadConnected: boolean;
  gamepadName: string;
}

export function applyDeadzone(value: number, dz = 0.06): number {
  if (Math.abs(value) <= dz) return 0;
  const sign = value < 0 ? -1 : 1;
  return (sign * (Math.abs(value) - dz)) / (1 - dz);
}

/**
 * Keyboard + HTML5 Gamepad manual flight controller.
 * Active when `enabled` (MANUAL mode), streaming smooth 64-byte LSCB yoke/rudder/throttle/brakes at 30 Hz.
 * Keyboard bindings:
 *   W / ArrowUp   : Pitch down (-elevator)
 *   S / ArrowDown : Pitch up   (+elevator)
 *   A / ArrowLeft : Roll left  (-aileron)
 *   D / ArrowRight: Roll right (+aileron)
 *   Q / E         : Rudder left / right
 *   R / F         : Throttle increase / decrease
 *   B             : Toe brakes
 *   1 / 2 / 3 / 4 : Flaps 0 / 10 / 20 / 30 deg
 */
export function useManualControls(
  enabled: boolean,
  currentThrottle: number,
  onSendLscb: (cmd: LscbCommandInput) => void
): ManualAxesState {
  const keysRef = useRef<Set<string>>(new Set());
  const throttleRef = useRef<number>(currentThrottle);
  const axesRef = useRef<{ aileron: number; elevator: number; rudder: number }>({
    aileron: 0,
    elevator: 0,
    rudder: 0,
  });
  const cmdScratchRef = useRef<LscbCommandInput>({
    cmd_opcode: LSCB_OP_MANUAL_INPUT,
    aileron: 0,
    elevator: 0,
    rudder: 0,
    left_brake: 0,
    right_brake: 0,
    throttle: undefined,
  });

  const [state, setState] = useState<ManualAxesState>({
    aileron: 0,
    elevator: 0,
    rudder: 0,
    throttle: currentThrottle,
    left_brake: 0,
    right_brake: 0,
    gamepadConnected: false,
    gamepadName: "",
  });

  // Keep throttle synced with live telemetry whenever keyboard R/F is not actively held
  useEffect(() => {
    if (!keysRef.current.has("KeyR") && !keysRef.current.has("KeyF")) {
      throttleRef.current = currentThrottle;
    }
  }, [enabled, currentThrottle]);

  useEffect(() => {
    const isTextEntryTarget = (target: EventTarget | null): boolean => {
      if (target instanceof HTMLSelectElement || target instanceof HTMLTextAreaElement) {
        return true;
      }
      if (target instanceof HTMLInputElement) {
        return !["range", "checkbox", "radio", "button"].includes(target.type);
      }
      return false;
    };

    const onKeyDown = (e: KeyboardEvent) => {
      if (isTextEntryTarget(e.target)) {
        return;
      }
      const code = e.code;
      if (
        enabled &&
        (code === "ArrowUp" ||
          code === "ArrowDown" ||
          code === "ArrowLeft" ||
          code === "ArrowRight")
      ) {
        e.preventDefault();
      }
      keysRef.current.add(code);

      if (!enabled) return;
      if (code === "Digit1") onSendLscb({ cmd_opcode: LSCB_OP_MANUAL_INPUT, flaps_detent_deg: 0 });
      if (code === "Digit2") onSendLscb({ cmd_opcode: LSCB_OP_MANUAL_INPUT, flaps_detent_deg: 10 });
      if (code === "Digit3") onSendLscb({ cmd_opcode: LSCB_OP_MANUAL_INPUT, flaps_detent_deg: 20 });
      if (code === "Digit4") onSendLscb({ cmd_opcode: LSCB_OP_MANUAL_INPUT, flaps_detent_deg: 30 });
    };

    const onKeyUp = (e: KeyboardEvent) => {
      keysRef.current.delete(e.code);
    };

    const onBlur = () => {
      keysRef.current.clear();
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    window.addEventListener("blur", onBlur);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
      window.removeEventListener("blur", onBlur);
    };
  }, [enabled, onSendLscb]);

  useEffect(() => {
    if (!enabled) return;

    const dt = 1 / 30;
    const timer = window.setInterval(() => {
      const keys = keysRef.current;
      let targetAil = 0;
      let targetEle = 0;
      let targetRud = 0;
      let brake = keys.has("KeyB") ? 0.85 : 0;
      let throttleCommanded = false;

      if (!keys.has("KeyR") && !keys.has("KeyF") && sharedTelemetryStore.hasFrame) {
        throttleRef.current = sharedTelemetryStore.scalars[S.ACT_THROTTLE];
      }

      if (keys.has("KeyA") || keys.has("ArrowLeft")) targetAil -= 0.72;
      if (keys.has("KeyD") || keys.has("ArrowRight")) targetAil += 0.72;
      if (keys.has("KeyW") || keys.has("ArrowUp")) targetEle -= 0.65;
      if (keys.has("KeyS") || keys.has("ArrowDown")) targetEle += 0.65;
      if (keys.has("KeyQ")) targetRud -= 0.7;
      if (keys.has("KeyE")) targetRud += 0.7;
      if (keys.has("KeyR")) {
        throttleRef.current = Math.min(1, throttleRef.current + 0.55 * dt);
        throttleCommanded = true;
      }
      if (keys.has("KeyF")) {
        throttleRef.current = Math.max(0, throttleRef.current - 0.55 * dt);
        throttleCommanded = true;
      }

      let gpConnected = false;
      let gpName = "";
      const pads = navigator.getGamepads ? navigator.getGamepads() : [];
      const pad = pads ? Array.from(pads).find((p) => p && p.connected) : null;
      if (pad) {
        gpConnected = true;
        gpName = pad.id.slice(0, 32);
        const gx = applyDeadzone(pad.axes[0] ?? 0);
        const gy = applyDeadzone(pad.axes[1] ?? 0);
        const gr = applyDeadzone(pad.axes[2] ?? 0);
        if (Math.abs(gx) > 0.01) targetAil = gx;
        if (Math.abs(gy) > 0.01) targetEle = gy;
        if (Math.abs(gr) > 0.01) targetRud = gr;
        if (pad.axes.length > 3) {
          const thrAxis = pad.axes[3] ?? 0;
          if (Math.abs(thrAxis) > 0.05) {
            throttleRef.current = Math.max(0, Math.min(1, (1 - thrAxis) * 0.5));
            throttleCommanded = true;
          }
        }
        if (pad.buttons[0]?.pressed) brake = 0.85;
      }

      const alpha = gpConnected ? 0.55 : 0.35;
      axesRef.current.aileron += (targetAil - axesRef.current.aileron) * alpha;
      axesRef.current.elevator += (targetEle - axesRef.current.elevator) * alpha;
      axesRef.current.rudder += (targetRud - axesRef.current.rudder) * alpha;

      const cmd = cmdScratchRef.current;
      cmd.aileron = axesRef.current.aileron;
      cmd.elevator = axesRef.current.elevator;
      cmd.rudder = axesRef.current.rudder;
      cmd.left_brake = brake;
      cmd.right_brake = brake;
      cmd.throttle = throttleCommanded ? throttleRef.current : undefined;
      onSendLscb(cmd);

      setState((prev) => {
        if (
          prev.gamepadConnected === gpConnected &&
          prev.gamepadName === gpName &&
          Math.abs(prev.aileron - axesRef.current.aileron) < 0.01 &&
          Math.abs(prev.elevator - axesRef.current.elevator) < 0.01 &&
          Math.abs(prev.rudder - axesRef.current.rudder) < 0.01 &&
          Math.abs(prev.throttle - throttleRef.current) < 0.01 &&
          prev.left_brake === brake
        ) {
          return prev;
        }
        return {
          aileron: Number(axesRef.current.aileron.toFixed(3)),
          elevator: Number(axesRef.current.elevator.toFixed(3)),
          rudder: Number(axesRef.current.rudder.toFixed(3)),
          throttle: Number(throttleRef.current.toFixed(3)),
          left_brake: brake,
          right_brake: brake,
          gamepadConnected: gpConnected,
          gamepadName: gpName,
        };
      });
    }, 33);

    return () => window.clearInterval(timer);
  }, [enabled, onSendLscb]);

  return state;
}
