"""L1 Nonlinear Path Guidance, Inner Roll Loop, and Coordinated Yaw Damper."""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import (
    G_MPS2,
    heading_diff_deg,
    heading_to_unit_en,
    project_onto_segment_m,
    wrap_360,
)
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class LateralOutput:
    """Diagnostic telemetry from one L1 lateral guidance cycle."""

    bank_cmd_deg: float
    aileron: float
    rudder: float
    cross_track_m: float
    along_m: float
    eta_deg: float


class L1LateralController:
    """60 Hz L1 nonlinear path guidance + inner roll & coordinated slip-ball loops."""

    def __init__(self) -> None:
        self._roll_int = 0.0
        self._yaw_int = 0.0

    def reset(self) -> None:
        self._roll_int = 0.0
        self._yaw_int = 0.0

    def apply_bank_and_yaw(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        bank_cmd_deg: float,
        max_bank_deg: float = 25.0,
        rudder_override: float | None = None,
    ) -> tuple[float, float]:
        """Track `bank_cmd_deg` with aileron and keep turn coordinated with rudder.

        Under `partial_panel_active` (vacuum AI failed), seamlessly switches inner
        aileron stabilization to direct 28V DC Electric Turn-Coordinator rate control
        (standard-rate turns capped at <= 16 deg bank, exploiting the canted TC's
        zero-lag roll-rate lead).
        """
        dt = max(1e-4, dt)
        if est.partial_panel_active and not est.weight_on_wheels:
            eff_max_bank = min(max_bank_deg, 15.0)
            phi_cmd = max(-eff_max_bank, min(eff_max_bank, bank_cmd_deg))
            v_mps = max(24.0, est.ias_mps, est.groundspeed_mps)
            omega_cmd_dps = math.degrees(G_MPS2 * math.tan(math.radians(phi_cmd)) / v_mps)
            omega_cmd_dps = max(-3.2, min(3.2, omega_cmd_dps))
            # Smoothly filtered turn-coordinator bank estimate + dihedral-friendly gentle aileron
            # (no lagged derivative on aileron; yaw damper on rudder kills Dutch roll cleanly!)
            omega_meas_dps = math.degrees(G_MPS2 * math.tan(math.radians(est.roll_deg)) / v_mps)
            omega_err = omega_cmd_dps - omega_meas_dps
            if abs(omega_err) < 3.5:
                self._roll_int = max(-0.12, min(0.12, self._roll_int + 0.010 * omega_err * dt))
            ail_cmd = 0.022 * omega_err + self._roll_int
            ail_cmd = max(-0.22, min(0.22, ail_cmd))
            actuators.aileron = ail_cmd
        else:
            omega_cmd_dps = 0.0
            phi_cmd = max(-max_bank_deg, min(max_bank_deg, bank_cmd_deg))
            roll_err = phi_cmd - est.roll_deg

            # Gentle integrator trims out prop-torque / P-factor left-rolling tendency
            if abs(roll_err) < 12.0:
                self._roll_int = max(-0.18, min(0.18, self._roll_int + 0.004 * roll_err * dt))

            ail_cmd = 0.036 * roll_err - 0.011 * est.roll_rate_dps + self._roll_int
            ail_cmd = max(-0.80, min(0.80, ail_cmd))
            actuators.aileron = ail_cmd

        if rudder_override is not None:
            rud_cmd = max(-1.0, min(1.0, rudder_override))
        elif est.partial_panel_active and not est.weight_on_wheels:
            # Active Turn-Coordinator Yaw Damper + gentle slip-ball trim kills Dutch roll dead!
            self._yaw_int = max(-0.22, min(0.22, self._yaw_int + 0.12 * est.slip_ball_norm * dt))
            yd_term = 0.055 * (omega_cmd_dps - est.yaw_rate_dps)
            rud_cmd = 0.25 * est.slip_ball_norm + self._yaw_int + yd_term + 0.18 * ail_cmd
            rud_cmd = max(-0.65, min(0.65, rud_cmd))
        else:
            # "Step on the ball": slip_ball_norm > 0 (ball right) => +rudder (right)
            self._yaw_int = max(-0.22, min(0.22, self._yaw_int + 0.25 * est.slip_ball_norm * dt))
            rud_cmd = 0.55 * est.slip_ball_norm + self._yaw_int + 0.12 * ail_cmd
            rud_cmd = max(-0.75, min(0.75, rud_cmd))
        actuators.rudder = rud_cmd
        return ail_cmd, rud_cmd

    def track_heading(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target_heading_true_deg: float,
        use_track: bool = True,
        max_bank_deg: float = 25.0,
    ) -> LateralOutput:
        """Hold a desired true track (or heading) via proportional bank command."""
        ref = est.track_true_deg if (use_track and est.groundspeed_kt > 15.0) else est.heading_true_deg
        err_deg = heading_diff_deg(target_heading_true_deg, ref)
        bank_cmd = max(-max_bank_deg, min(max_bank_deg, 1.35 * err_deg))
        ail, rud = self.apply_bank_and_yaw(est, actuators, dt, bank_cmd, max_bank_deg=max_bank_deg)
        return LateralOutput(
            bank_cmd_deg=bank_cmd,
            aileron=ail,
            rudder=rud,
            cross_track_m=0.0,
            along_m=0.0,
            eta_deg=err_deg,
        )

    def track_line(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        e1: float,
        n1: float,
        e2: float,
        n2: float,
        l1_period_s: float = 19.0,
        l1_damping: float = 0.88,
        min_l1_m: float = 130.0,
        max_bank_deg: float = 22.0,
    ) -> LateralOutput:
        """L1 nonlinear guidance tracking the directed line `(e1,n1) -> (e2,n2)`."""
        along_m, cross_m, _, seg_hdg = project_onto_segment_m(
            est.east_m, est.north_m, e1, n1, e2, n2
        )

        vg = max(18.0, est.groundspeed_mps)
        # Properly damped L1 distance scaled to C172P bank authority (R ~ 350 m @ 20 deg)
        l1_dist = max(min_l1_m, (1.0 / math.pi) * l1_damping * l1_period_s * vg)

        # Lookahead point along the infinite directed line (smooth intercept angle <= 48 deg)
        if abs(cross_m) < 0.72 * l1_dist:
            la_ahead = math.sqrt(max(0.0, l1_dist * l1_dist - cross_m * cross_m))
        else:
            # Cap intercept angle at ~45 deg to prevent high-angle centerline overshoots
            la_ahead = max(0.85 * abs(cross_m), 0.70 * l1_dist)

        ue, un = heading_to_unit_en(seg_hdg)
        la_e = e1 + (along_m + la_ahead) * ue
        la_n = n1 + (along_m + la_ahead) * un

        de = la_e - est.east_m
        dn = la_n - est.north_m
        dist_la = max(1.0, math.hypot(de, dn))
        bearing_la = wrap_360(math.degrees(math.atan2(de, dn)))

        ref_trk = est.track_true_deg if est.groundspeed_kt > 15.0 else est.heading_true_deg
        eta_deg = heading_diff_deg(bearing_la, ref_trk)
        eta_rad = max(-math.pi * 0.45, min(math.pi * 0.45, math.radians(eta_deg)))

        # L1 lateral acceleration: a_s = 2 * Vg^2 / L1 * sin(eta)
        eff_l1 = max(l1_dist, dist_la)
        a_lat = 2.0 * (vg * vg / eff_l1) * math.sin(eta_rad)
        bank_cmd = math.degrees(math.atan2(a_lat, G_MPS2))
        bank_cmd = max(-max_bank_deg, min(max_bank_deg, bank_cmd))

        ail, rud = self.apply_bank_and_yaw(est, actuators, dt, bank_cmd, max_bank_deg=max_bank_deg)
        return LateralOutput(
            bank_cmd_deg=bank_cmd,
            aileron=ail,
            rudder=rud,
            cross_track_m=cross_m,
            along_m=along_m,
            eta_deg=eta_deg,
        )
