"""Total Energy Control System (TECS) longitudinal flight controller.

Coordinates Throttle (specific total energy rate) and Elevator/Pitch (specific
energy balance rate) simultaneously so altitude/glidepath and airspeed never fight,
with hard 1.25*Vs low-speed envelope protection and Engine-Out Priority Mode.
"""

from __future__ import annotations

from dataclasses import dataclass

from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import G_MPS2, KT_TO_MPS, M_PER_FT
from leftseat.pilot.estimator import EstimatedState


def stall_speed_kias(flaps_deg: float) -> float:
    """C172P 1G power-off stall speed Vs (KIAS) interpolated across 0..30 deg flaps."""
    f = max(0.0, min(30.0, flaps_deg))
    # Vs1 (0 deg) = 47 KIAS -> Vs0 (30 deg) = 40 KIAS
    return 47.0 - 7.0 * (f / 30.0)


@dataclass(slots=True)
class TECSOutput:
    """Diagnostic telemetry from a TECS cycle."""

    throttle: float
    elevator: float
    elevator_trim: float
    pitch_cmd_deg: float
    vs_cmd_fpm: float
    effective_target_ias_kt: float
    underspeed_active: bool


class TECSController:
    """60 Hz Total Energy Control System for Cessna 172P longitudinal flight."""

    def __init__(self) -> None:
        self._thr_int = 0.55
        self._pitch_int_deg = 2.0
        self._ele_trim = 0.0
        self._ele_int = 0.0
        self._initialized = False

    def reset(
        self,
        initial_throttle: float = 0.60,
        initial_pitch_deg: float = 2.0,
        initial_trim: float = 0.0,
    ) -> None:
        self._thr_int = max(0.0, min(1.0, initial_throttle))
        self._pitch_int_deg = max(-8.0, min(12.0, initial_pitch_deg))
        self._ele_trim = max(-0.5, min(0.5, initial_trim))
        self._ele_int = 0.0
        self._initialized = True

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target_ias_kt: float,
        target_alt_ft: float | None = None,
        target_vs_fpm: float | None = None,
        min_vs_fpm: float = -750.0,
        max_vs_fpm: float = 750.0,
        min_pitch_deg: float = -8.0,
        max_pitch_deg: float = 12.5,
        min_throttle: float = 0.0,
        max_throttle: float = 1.0,
        engine_out: bool = False,
        speed_priority: bool = False,
    ) -> TECSOutput:
        """Compute coupled throttle, elevator, and trim commands for one 60 Hz cycle."""
        dt = max(1e-4, dt)
        if not self._initialized:
            self.reset(
                initial_throttle=max(0.25, actuators.throttle),
                initial_pitch_deg=est.pitch_deg,
                initial_trim=actuators.elevator_trim,
            )

        # 1. Hard low-speed / stall envelope protection (V_min = 1.25 * Vs * sqrt(W/W0) + ice margin)
        w_scale = max(1.0, est.weight_scale_factor)
        ice_margin_kt = 8.0 if est.airframe_icing_suspected else 0.0
        v_min_kt = 1.25 * stall_speed_kias(est.flaps_deg) * w_scale + ice_margin_kt
        v_cmd_kt = max(v_min_kt, target_ias_kt)

        # Flap placard safety ceiling (never command above Vfe - 4 kt)
        if est.flaps_deg > 12.0:
            v_cmd_kt = min(v_cmd_kt, 80.0)
        elif est.flaps_deg > 2.0:
            v_cmd_kt = min(v_cmd_kt, 104.0)
        else:
            v_cmd_kt = min(v_cmd_kt, 145.0)

        v_meas_mps = max(18.0, est.ias_mps)
        v_cmd_mps = v_cmd_kt * KT_TO_MPS

        # 2. Desired vertical speed & airspeed acceleration
        if target_vs_fpm is not None:
            vs_cmd_fpm = max(min_vs_fpm, min(max_vs_fpm, target_vs_fpm))
        elif target_alt_ft is not None:
            alt_err_ft = target_alt_ft - est.alt_msl_ft
            # 0.16 s^-1 -> 100 ft error => 16 ft/s = 960 fpm, smoothly clamped
            vs_cmd_fpm = max(min_vs_fpm, min(max_vs_fpm, alt_err_ft * 8.0))
        else:
            vs_cmd_fpm = 0.0

        vs_cmd_mps = (vs_cmd_fpm / 60.0) * M_PER_FT
        vs_meas_mps = est.vs_mps

        # Desired longitudinal acceleration from airspeed error (tighter only in powered cruise/approach)
        v_err_mps = v_cmd_mps - est.ias_mps
        v_gain = 0.30 if (engine_out or target_alt_ft is None) else 0.42
        vdot_lim = 1.6 if engine_out else 2.0
        vdot_cmd = max(-vdot_lim, min(vdot_lim, v_gain * v_err_mps))
        vdot_meas = est.ias_dot_mps2

        # 3. Specific energy rates (dimensionless flight-path angle equivalents)
        gamma_cmd = vs_cmd_mps / v_meas_mps
        gamma_meas = vs_meas_mps / v_meas_mps
        ske_cmd = vdot_cmd / G_MPS2
        ske_meas = vdot_meas / G_MPS2

        edot_cmd = gamma_cmd + ske_cmd
        edot_meas = gamma_meas + ske_meas
        edot_err = edot_cmd - edot_meas

        # 4. Detect underspeed or engine-out priority mode
        underspeed = (
            est.stall_warning
            or (est.ias_kt < v_min_kt + 1.5)
            or (engine_out)
        )

        # Throttle control from specific total energy rate error
        if engine_out:
            thr_cmd = 0.0
        else:
            # Feed-forward cruise/approach power estimate + PI on total energy rate
            ff_thr = 0.50 + 2.6 * gamma_cmd + 0.004 * (v_cmd_kt - 80.0)
            if est.flaps_deg > 5.0:
                ff_thr += 0.08 * (est.flaps_deg / 30.0)
            if underspeed:
                # Full emergency climb power on low speed / stall warning
                thr_raw = max_throttle
            else:
                v_gust_term = (
                    0.025 * (v_cmd_kt - est.ias_kt)
                    if (target_alt_ft is not None and not est.partial_panel_active)
                    else 0.0
                )
                edot_k = 2.15 if (target_alt_ft is not None and not est.partial_panel_active) else 1.85
                thr_raw = self._thr_int + edot_k * edot_err + 0.35 * (ff_thr - self._thr_int) + v_gust_term
            thr_cmd = max(min_throttle, min(max_throttle, thr_raw))

            # Anti-windup throttle integrator
            at_high = thr_cmd >= max_throttle - 1e-3 and edot_err > 0.0
            at_low = thr_cmd <= min_throttle + 1e-3 and edot_err < 0.0
            if not at_high and not at_low:
                self._thr_int = max(
                    min_throttle,
                    min(max_throttle, self._thr_int + 0.55 * edot_err * dt),
                )

        # 5. Energy balance weights (pitch authority)
        # In engine-out, underspeed, or full-power speed-limited climb: prioritize airspeed!
        if engine_out or underspeed or speed_priority:
            w_h = 0.0
            w_v = 2.0
        elif thr_cmd >= max_throttle - 0.02 and est.ias_kt < v_cmd_kt - 1.5:
            # Throttle saturated at max during climb: don't pitch up past target climb speed!
            w_h = 0.15
            w_v = 1.85
        elif thr_cmd <= min_throttle + 0.02 and est.ias_kt > v_cmd_kt + 2.5:
            # Throttle saturated at idle during steep descent: don't overspeed!
            w_h = 0.25
            w_v = 1.75
        else:
            w_h = 1.0
            w_v = 1.25 if (target_alt_ft is not None and not est.partial_panel_active) else 1.0

        bdot_cmd = w_h * gamma_cmd - w_v * ske_cmd
        bdot_meas = w_h * gamma_meas - w_v * ske_meas
        bdot_err = bdot_cmd - bdot_meas

        # Convert balance error (rad) -> pitch angle command (deg) with anti-windup integrator
        rad_to_deg = 57.2957795
        if est.partial_panel_active:
            # Partial-panel pitch stabilization: gently damped gains avoid exciting
            # phugoid modes against baro/VSI lag while holding tight IAS & altitude.
            pitch_p_deg = 0.45 * bdot_err * rad_to_deg
            pitch_raw = self._pitch_int_deg + pitch_p_deg
            if est.stall_warning:
                pitch_raw = min(pitch_raw, 0.0)
            pitch_cmd_deg = max(min_pitch_deg, min(max_pitch_deg, pitch_raw))

            at_p_hi = pitch_cmd_deg >= max_pitch_deg - 0.05 and bdot_err > 0.0
            at_p_lo = pitch_cmd_deg <= min_pitch_deg + 0.05 and bdot_err < 0.0
            if not at_p_hi and not at_p_lo:
                k_i_pitch = 0.42 if (engine_out or underspeed) else 0.28
                self._pitch_int_deg = max(
                    min_pitch_deg,
                    min(max_pitch_deg, self._pitch_int_deg + k_i_pitch * bdot_err * rad_to_deg * dt),
                )

            pitch_err_deg = pitch_cmd_deg - est.pitch_deg
            if engine_out:
                self._ele_int = 0.0
            elif abs(self._ele_trim) >= 0.48 and abs(pitch_err_deg) < 12.0:
                self._ele_int = max(-0.45, min(0.45, self._ele_int + 0.020 * pitch_err_deg * dt))
            # Use zero-lag longitudinal acceleration (ias_dot) as additional pitch-rate damping
            ele_cmd = 0.022 * pitch_err_deg - 0.010 * est.pitch_rate_dps + 0.020 * est.ias_dot_mps2 + self._ele_int
            ele_cmd = max(-0.55, min(0.55, ele_cmd))
            self._ele_trim = max(-0.55, min(0.55, self._ele_trim + 0.30 * ele_cmd * dt))
        else:
            pitch_p_deg = 0.85 * bdot_err * rad_to_deg
            pitch_raw = self._pitch_int_deg + pitch_p_deg

            # Soft stall-horn nose-down override
            if est.stall_warning:
                pitch_raw = min(pitch_raw, 1.0)

            pitch_cmd_deg = max(min_pitch_deg, min(max_pitch_deg, pitch_raw))

            at_p_hi = pitch_cmd_deg >= max_pitch_deg - 0.05 and bdot_err > 0.0
            at_p_lo = pitch_cmd_deg <= min_pitch_deg + 0.05 and bdot_err < 0.0
            if not at_p_hi and not at_p_lo:
                k_i_pitch = 0.72 if (engine_out or underspeed) else 0.42
                self._pitch_int_deg = max(
                    min_pitch_deg,
                    min(max_pitch_deg, self._pitch_int_deg + k_i_pitch * bdot_err * rad_to_deg * dt),
                )

            # 6. Inner Pitch Attitude PD Loop + Auto-Trim -> Elevator
            #    Bounded `_ele_int` only activates when trim is saturated (jammed trim tab) so
            #    normal/engine-out trim dynamics remain completely undisturbed.
            pitch_err_deg = pitch_cmd_deg - est.pitch_deg
            if engine_out:
                self._ele_int = 0.0
            elif abs(self._ele_trim) >= 0.48 and abs(pitch_err_deg) < 12.0:
                self._ele_int = max(-0.48, min(0.48, self._ele_int + 0.028 * pitch_err_deg * dt))
            ele_cmd = 0.056 * pitch_err_deg - 0.017 * est.pitch_rate_dps + self._ele_int
            ele_cmd = max(-0.80, min(0.80, ele_cmd))

            # Smoothly offload steady elevator deflection onto pitch trim tab
            self._ele_trim = max(-0.55, min(0.55, self._ele_trim + 0.22 * ele_cmd * dt))

        actuators.throttle = thr_cmd
        actuators.elevator = ele_cmd
        actuators.elevator_trim = self._ele_trim

        return TECSOutput(
            throttle=thr_cmd,
            elevator=ele_cmd,
            elevator_trim=self._ele_trim,
            pitch_cmd_deg=pitch_cmd_deg,
            vs_cmd_fpm=vs_cmd_fpm,
            effective_target_ias_kt=v_cmd_kt,
            underspeed_active=underspeed,
        )
