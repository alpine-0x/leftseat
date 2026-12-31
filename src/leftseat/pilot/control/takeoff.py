"""Takeoff Roll, Rotation (55 KIAS), and Initial Climb (Vx=60 -> Vy=76 KIAS) Controller."""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import heading_diff_deg, project_onto_segment_m
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.taxi import compute_poh_crosswind_taxi_controls
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class TakeoffStatus:
    """Diagnostic status for takeoff & initial climb."""

    subphase: str  # "ROLL", "ROTATE", "CLIMB_VX", "CLIMB_VY", "COMPLETE", "ABORT_ROLL", "ABORTED"
    cross_m: float
    along_m: float
    wheel_agl_ft: float
    ias_kt: float
    complete: bool
    aborted: bool = False
    abort_reason: str | None = None


class TakeoffController:
    """60 Hz C172P normal takeoff controller (rotate 55 KIAS, Vx 60, Vy 76) with < Vr abort."""

    VR_KIAS = 55.0
    VX_KIAS = 60.0
    VY_KIAS = 76.0
    OBSTACLE_CLEAR_FT = 50.0

    def __init__(
        self,
        airport: Airport,
        runway_end_id: str,
        tecs: TECSController,
        lateral: L1LateralController,
        handoff_agl_ft: float = 400.0,
        takeoff_mixture: float = 1.0,
        obstacle_clearance_agl_ft: float = 50.0,
    ) -> None:
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.runway, self.thr, self.opp = airport.get_runway_by_end(runway_end_id)
        self.tecs = tecs
        self.lateral = lateral
        self.handoff_agl_ft = handoff_agl_ft
        self.takeoff_mixture = max(0.45, min(1.0, takeoff_mixture))
        self.obstacle_clearance_agl_ft = max(
            self.OBSTACLE_CLEAR_FT,
            min(max(self.OBSTACLE_CLEAR_FT, handoff_agl_ft - 50.0), float(obstacle_clearance_agl_ft)),
        )

        self._e1, self._n1 = airport.latlon_to_enu(self.thr.lat_deg, self.thr.lon_deg)
        self._e2, self._n2 = airport.latlon_to_enu(self.opp.lat_deg, self.opp.lon_deg)

        self._subphase = "ROLL"
        self._t_start: float | None = None
        self._airborne_since: float | None = None
        self._rud_int = 0.0
        self._anomaly_s = 0.0
        self._abort_reason: str | None = None
        self._abort_stopped_s = 0.0

    def reset(self) -> None:
        self._subphase = "ROLL"
        self._t_start = None
        self._airborne_since = None
        self._rud_int = 0.0
        self._anomaly_s = 0.0
        self._abort_reason = None
        self._abort_stopped_s = 0.0

    def _detect_roll_anomaly(self, est: EstimatedState, elapsed: float, along_m: float) -> str | None:
        """Detect engine failure, severe roughness, low oil pressure, or low power before Vr."""
        if elapsed < 2.2:
            return None
        if not est.engine_audible_firing or est.rpm < 1750.0:
            return "TAKEOFF_ROLL_ENGINE_POWER_LOSS"
        if est.oil_pressure_psi < 20.0:
            return "TAKEOFF_ROLL_LOW_OIL_PRESSURE"
        if est.engine_roughness_g > 0.35:
            return "TAKEOFF_ROLL_ENGINE_ROUGHNESS"
        if along_m > self.runway.length_m * 0.65 and est.ias_kt < 45.0:
            return "TAKEOFF_ROLL_INSUFFICIENT_ACCEL"
        return None

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
    ) -> TakeoffStatus:
        """Execute one 60 Hz takeoff / initial climb (or rejected takeoff < Vr) cycle."""
        now = est.sim_time_s
        if self._t_start is None:
            self._t_start = now
            self._subphase = "ROLL"
            self._airborne_since = None
            self._rud_int = 0.0
            self._anomaly_s = 0.0
            self._abort_reason = None
            self._abort_stopped_s = 0.0

        along_m, cross_m, _, rwy_hdg = project_onto_segment_m(
            est.east_m, est.north_m, self._e1, self._n1, self._e2, self._n2
        )
        hdg_err_deg = heading_diff_deg(rwy_hdg, est.heading_true_deg)

        # Common takeoff configuration (preserves high-DA best-power leaned mixture when > 3000 ft DA)
        actuators.flaps_detent_deg = 0
        actuators.carb_heat = False
        actuators.mixture = self.takeoff_mixture
        actuators.landing_light = True
        actuators.strobe_lights = True

        elapsed = now - self._t_start

        # Sub-phase transitions
        if self._subphase == "ROLL":
            anomaly = self._detect_roll_anomaly(est, elapsed, along_m)
            if anomaly is not None:
                self._anomaly_s += dt
                if self._anomaly_s >= 0.35:
                    self._subphase = "ABORT_ROLL"
                    self._abort_reason = anomaly
                    self._abort_stopped_s = 0.0
            else:
                self._anomaly_s = 0.0
                if est.ias_kt >= self.VR_KIAS:
                    self._subphase = "ROTATE"
        elif self._subphase == "ROTATE":
            if not est.weight_on_wheels and est.wheel_agl_ft >= 6.0:
                if self._airborne_since is None:
                    self._airborne_since = now
                if (now - self._airborne_since) >= 0.35:
                    self._subphase = "CLIMB_VX"
                    self.tecs.reset(
                        initial_throttle=1.0,
                        initial_pitch_deg=max(6.0, est.pitch_deg),
                        initial_trim=actuators.elevator_trim,
                    )
                    self.lateral.reset()
        elif self._subphase == "CLIMB_VX":
            if est.wheel_agl_ft >= self.obstacle_clearance_agl_ft:
                self._subphase = "CLIMB_VY"
        elif self._subphase == "CLIMB_VY":
            if est.wheel_agl_ft >= self.handoff_agl_ft and est.ias_kt >= 68.0:
                self._subphase = "COMPLETE"

        if self._subphase in ("ABORT_ROLL", "ABORTED"):
            # Rejected takeoff (< Vr): throttle idle, maintain runway centerline, firm braking to stop
            actuators.throttle = 0.0
            actuators.elevator = 0.12 if est.groundspeed_kt > 15.0 else 0.0
            actuators.elevator_trim = 0.0
            actuators.aileron = 0.0
            v_mps = max(3.0, est.groundspeed_mps)
            ct_corr = max(-18.0, min(18.0, math.degrees(math.atan2(0.95 * cross_m, v_mps + 4.0))))
            steer_err = hdg_err_deg - ct_corr
            rud_scale = 1.0 / (1.0 + 0.015 * max(0.0, est.groundspeed_kt))
            actuators.rudder = max(-1.0, min(1.0, (0.090 * steer_err - 0.025 * est.yaw_rate_dps) * rud_scale))

            if est.groundspeed_kt <= 0.5:
                self._abort_stopped_s += dt
                actuators.left_brake = 0.70
                actuators.right_brake = 0.70
                if self._abort_stopped_s >= 0.5:
                    actuators.parking_brake = True
                    actuators.left_brake = 0.0
                    actuators.right_brake = 0.0
                    self._subphase = "ABORTED"
            else:
                self._abort_stopped_s = 0.0
                actuators.parking_brake = False
                actuators.left_brake = 0.65
                actuators.right_brake = 0.65

            return TakeoffStatus(
                subphase=self._subphase,
                cross_m=cross_m,
                along_m=along_m,
                wheel_agl_ft=est.wheel_agl_ft,
                ias_kt=est.ias_kt,
                complete=False,
                aborted=(self._subphase == "ABORTED"),
                abort_reason=self._abort_reason,
            )

        actuators.parking_brake = False
        actuators.left_brake = 0.0
        actuators.right_brake = 0.0

        if self._subphase in ("ROLL", "ROTATE"):
            # Smooth 1.8 s throttle advance to FULL POWER
            actuators.throttle = max(0.25, min(1.0, 0.25 + 0.75 * (elapsed / 1.8)))

            # Directional centerline tracking countering P-factor and crosswind
            # Right of centerline (cross_m > 0) => steer left (-rudder)
            v_mps = max(3.0, est.groundspeed_mps)
            ct_corr = max(-18.0, min(18.0, math.degrees(math.atan2(0.85 * cross_m, v_mps + 4.0))))
            steer_err = hdg_err_deg - ct_corr
            self._rud_int = max(-0.35, min(0.35, self._rud_int + 0.015 * steer_err * dt))
            # Gain schedules down gently as aerodynamic rudder effectiveness builds with airspeed
            rud_scale = 1.0 / (1.0 + 0.015 * max(0.0, est.ias_kt))
            rud_cmd = (0.085 * steer_err - 0.025 * est.yaw_rate_dps) * rud_scale + self._rud_int
            actuators.rudder = max(-1.0, min(1.0, rud_cmd))

            # Crosswind aileron into wind during roll, smoothly tapering to wings-level at rotation
            ail_xw, _ = compute_poh_crosswind_taxi_controls(
                est.heading_true_deg, est.wind_from_true_deg, est.wind_speed_kt
            )
            if self._subphase == "ROLL":
                # Taper crosswind aileron slightly as airspeed increases, while keeping wings level
                xw_weight = max(0.25, 1.0 - max(0.0, est.ias_kt - 20.0) / 55.0)
                ail_cmd = 0.65 * xw_weight * ail_xw - 0.03 * est.roll_deg - 0.008 * est.roll_rate_dps
                actuators.aileron = max(-0.65, min(0.65, ail_cmd))
                # Neutral elevator during takeoff roll (slight takeoff trim)
                actuators.elevator = 0.02
                actuators.elevator_trim = 0.05
            else:
                # ROTATE: smooth nose-up pull to ~8.5 deg pitch while keeping wings level
                target_pitch = 8.5
                ele_cmd = 0.048 * (target_pitch - est.pitch_deg) - 0.016 * est.pitch_rate_dps
                actuators.elevator = max(-0.25, min(0.55, ele_cmd))
                actuators.elevator_trim = 0.05
                # Keep wings level during liftoff
                ail_cmd = -0.042 * est.roll_deg - 0.012 * est.roll_rate_dps
                actuators.aileron = max(-0.60, min(0.60, ail_cmd))
        else:
            # CLIMB_VX / CLIMB_VY / COMPLETE: full-throttle TECS speed-holding climb + L1 centerline
            target_ias = self.VX_KIAS if self._subphase == "CLIMB_VX" else self.VY_KIAS
            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=target_ias,
                target_alt_ft=self.airport.elevation_ft + self.airport.pattern_altitude_agl_ft,
                min_vs_fpm=150.0,
                max_vs_fpm=850.0,
                min_pitch_deg=1.0,
                max_pitch_deg=12.5,
                min_throttle=0.95,
                max_throttle=1.0,
                speed_priority=True,
            )
            self.lateral.track_line(
                est=est,
                actuators=actuators,
                dt=dt,
                e1=self._e1,
                n1=self._n1,
                e2=self._e2,
                n2=self._n2,
                l1_period_s=12.0,
                min_l1_m=75.0,
                max_bank_deg=15.0,
            )

        return TakeoffStatus(
            subphase=self._subphase,
            cross_m=cross_m,
            along_m=along_m,
            wheel_agl_ft=est.wheel_agl_ft,
            ias_kt=est.ias_kt,
            complete=(self._subphase == "COMPLETE"),
        )
