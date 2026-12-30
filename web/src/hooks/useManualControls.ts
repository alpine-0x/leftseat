import { useEffect, useRef, useState } from "react";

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
 * Active when `enabled` (MANUAL mode), streaming smooth yoke/rudder/throttle/brakes at 30 Hz.
 * Keyboard bindings:
 *   W / ArrowDown : Pitch down (-elevator)
 *   S / ArrowUp   : Pitch up   (+elevator)
 *   A / ArrowLeft : Roll left  (-aileron)
 *   D / ArrowRight: Roll right (+aileron)
 *   Q / E         : Rudder left / right
 *   R / F         : Throttle increase / decrease
 *   B             : Toe brakes
 *   1 / 2 / 3 / 4 : Flaps 0 / 10 / 20 / 30 deg
 */
export function useManualControls(
  enabled: boolean,
  initialThrottle: number,
  onSendManual: (payload: Record<string, unknown>) => void
): ManualAxesState {
  const keysRef = useRef<Set<string>>(new Set());
  const throttleRef = useRef<number>(initialThrottle);
  const axesRef = useRef<{ aileron: number; elevator: number; rudder: number }>({
    aileron: 0,
    elevator: 0,
    rudder: 0,
  });

  const [state, setState] = useState<ManualAxesState>({
    aileron: 0,
    elevator: 0,
    rudder: 0,
    throttle: initialThrottle,
    left_brake: 0,
    right_brake: 0,
    gamepadConnected: false,
    gamepadName: "",
  });

  useEffect(() => {
    if (!enabled) {
      throttleRef.current = initialThrottle;
    }
  }, [enabled, initialThrottle]);

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (
        e.target instanceof HTMLInputElement ||
        e.target instanceof HTMLSelectElement ||
        e.target instanceof HTMLTextAreaElement
      ) {
        return;
      }
      const code = e.code;
      keysRef.current.add(code);

      if (!enabled) return;
      if (code === "Digit1") onSendManual({ flaps_detent_deg: 0 });
      if (code === "Digit2") onSendManual({ flaps_detent_deg: 10 });
      if (code === "Digit3") onSendManual({ flaps_detent_deg: 20 });
      if (code === "Digit4") onSendManual({ flaps_detent_deg: 30 });
    };

    const onKeyUp = (e: KeyboardEvent) => {
      keysRef.current.delete(e.code);
    };

    window.addEventListener("keydown", onKeyDown);
    window.addEventListener("keyup", onKeyUp);
    return () => {
      window.removeEventListener("keydown", onKeyDown);
      window.removeEventListener("keyup", onKeyUp);
    };
  }, [enabled, onSendManual]);

  useEffect(() => {
    if (!enabled) return;

    const dt = 1 / 30;
    const timer = window.setInterval(() => {
      const keys = keysRef.current;
      let targetAil = 0;
      let targetEle = 0;
      let targetRud = 0;
      let brake = keys.has("KeyB") ? 0.85 : 0;

      if (keys.has("KeyA") || keys.has("ArrowLeft")) targetAil -= 0.72;
      if (keys.has("KeyD") || keys.has("ArrowRight")) targetAil += 0.72;
      if (keys.has("KeyW") || keys.has("ArrowUp")) targetEle -= 0.65; // push nose down
      if (keys.has("KeyS") || keys.has("ArrowDown")) targetEle += 0.65; // pull nose up
      if (keys.has("KeyQ")) targetRud -= 0.7;
      if (keys.has("KeyE")) targetRud += 0.7;
      if (keys.has("KeyR")) throttleRef.current = Math.min(1, throttleRef.current + 0.55 * dt);
      if (keys.has("KeyF")) throttleRef.current = Math.max(0, throttleRef.current - 0.55 * dt);

      // Poll HTML5 Gamepad API if connected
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
        if (Math.abs(gy) > 0.01) targetEle = gy; // stick pull (+y) -> +elevator nose up
        if (Math.abs(gr) > 0.01) targetRud = gr;
        if (pad.axes.length > 3) {
          const thrAxis = pad.axes[3] ?? 0;
          if (Math.abs(thrAxis) > 0.05) {
            throttleRef.current = Math.max(0, Math.min(1, (1 - thrAxis) * 0.5));
          }
        }
        if (pad.buttons[0]?.pressed) brake = 0.85;
      }

      // Smooth spring return for keyboard yoke feel
      const alpha = gpConnected ? 0.55 : 0.35;
      axesRef.current.aileron += (targetAil - axesRef.current.aileron) * alpha;
      axesRef.current.elevator += (targetEle - axesRef.current.elevator) * alpha;
      axesRef.current.rudder += (targetRud - axesRef.current.rudder) * alpha;

      const payload = {
        aileron: Number(axesRef.current.aileron.toFixed(3)),
        elevator: Number(axesRef.current.elevator.toFixed(3)),
        rudder: Number(axesRef.current.rudder.toFixed(3)),
        throttle: Number(throttleRef.current.toFixed(3)),
        left_brake: brake,
        right_brake: brake,
      };
      onSendManual(payload);

      setState({
        ...payload,
        gamepadConnected: gpConnected,
        gamepadName: gpName,
      });
    }, 33);

    return () => window.clearInterval(timer);
  }, [enabled, onSendManual]);

  return state;
}
