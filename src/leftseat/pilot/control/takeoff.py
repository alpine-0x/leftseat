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

    subphase: str  # "STATIC_POWER", "ROLL", "ROTATE", "GROUND_EFFECT_ACCEL", "CLIMB_VX", "CLIMB_VY", "COMPLETE", "ABORT_ROLL", "ABORTED"
    cross_m: float
    along_m: float
    wheel_agl_ft: float
    ias_kt: float
    complete: bool
    aborted: bool = False
    abort_reason: str | None = None


class TakeoffController:
    """60 Hz C172P takeoff controller supporting NORMAL, SHORT_FIELD, and SOFT_FIELD POH procedures."""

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
        field_ops_mode: str = "NORMAL",
        weight_scale_factor: float = 1.0,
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
        mode_u = (field_ops_mode or "NORMAL").strip().upper()
        if mode_u not in ("NORMAL", "SHORT_FIELD", "SOFT_FIELD"):
            mode_u = "NORMAL"
        self.field_ops_mode = mode_u
        self.weight_scale_factor = max(0.95, min(1.15, float(weight_scale_factor)))

        self._e1, self._n1 = airport.latlon_to_enu(self.thr.lat_deg, self.thr.lon_deg)
        self._e2, self._n2 = airport.latlon_to_enu(self.opp.lat_deg, self.opp.lon_deg)

        self._subphase = "STATIC_POWER" if self.field_ops_mode == "SHORT_FIELD" else "ROLL"
        self._t_start: float | None = None
        self._roll_start_t: float | None = None
        self._airborne_since: float | None = None
        self._rud_int = 0.0
        self._anomaly_s = 0.0
        self._abort_reason: str | None = None
        self._abort_stopped_s = 0.0
        self.ground_effect_accel_used = False
        self.static_power_hold_used = False

    def reset(self) -> None:
        self._subphase = "STATIC_POWER" if self.field_ops_mode == "SHORT_FIELD" else "ROLL"
        self._t_start = None
        self._roll_start_t = None
        self._airborne_since = None
        self._rud_int = 0.0
        self._anomaly_s = 0.0
        self._abort_reason = None
        self._abort_stopped_s = 0.0
        self.ground_effect_accel_used = False
        self.static_power_hold_used = False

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
        max_accel_frac = 0.80 if self.field_ops_mode == "SOFT_FIELD" else 0.68
        min_accel_ias = 40.0 if self.field_ops_mode == "SOFT_FIELD" else 45.0
        if along_m > self.runway.length_m * max_accel_frac and est.ias_kt < min_accel_ias:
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
            self._subphase = "STATIC_POWER" if self.field_ops_mode == "SHORT_FIELD" else "ROLL"
            self._roll_start_t = None if self._subphase == "STATIC_POWER" else now
            self._airborne_since = None
            self._rud_int = 0.0
            self._anomaly_s = 0.0
            self._abort_reason = None
            self._abort_stopped_s = 0.0

        along_m, cross_m, _, rwy_hdg = project_onto_segment_m(
            est.east_m, est.north_m, self._e1, self._n1, self._e2, self._n2
        )
        hdg_err_deg = heading_diff_deg(rwy_hdg, est.heading_true_deg)

        s_w = max(self.weight_scale_factor, est.weight_scale_factor)
        is_short = self.field_ops_mode == "SHORT_FIELD"
        is_soft = self.field_ops_mode == "SOFT_FIELD"

        vr_kias = (51.0 if is_short else (45.0 if is_soft else self.VR_KIAS)) * s_w
        vx_kias = (56.0 if is_short else (58.0 if is_soft else self.VX_KIAS)) * s_w
        vy_kias = self.VY_KIAS * s_w

        # POH Flap configuration: 10 deg for SHORT_FIELD and SOFT_FIELD until obstacle cleared & >= 62*s_W KIAS
        if is_short or is_soft:
            if self._subphase in ("STATIC_POWER", "ROLL", "ROTATE", "GROUND_EFFECT_ACCEL", "CLIMB_VX"):
                actuators.flaps_detent_deg = 10
            elif est.ias_kt >= 62.0 * s_w and est.wheel_agl_ft >= max(80.0, self.obstacle_clearance_agl_ft):
                actuators.flaps_detent_deg = 0
            else:
                actuators.flaps_detent_deg = 10
        else:
            actuators.flaps_detent_deg = 0

        actuators.carb_heat = False
        actuators.mixture = self.takeoff_mixture
        actuators.landing_light = True
        actuators.strobe_lights = True

        elapsed = now - self._t_start
        roll_elapsed = 0.0 if self._roll_start_t is None else (now - self._roll_start_t)

        # Sub-phase transitions
        if self._subphase == "STATIC_POWER":
            self.static_power_hold_used = True
            # POH Short-Field: hold brakes until full static RPM (>= 2180 RPM or 2.8 s) before brake release
            if est.rpm >= 2180.0 or elapsed >= 2.8:
                self._subphase = "ROLL"
                self._roll_start_t = now
        elif self._subphase == "ROLL":
            anomaly = self._detect_roll_anomaly(est, roll_elapsed, along_m)
            if anomaly is not None:
                self._anomaly_s += dt
                if self._anomaly_s >= 0.35:
                    self._subphase = "ABORT_ROLL"
                    self._abort_reason = anomaly
                    self._abort_stopped_s = 0.0
            else:
                self._anomaly_s = 0.0
                if est.ias_kt >= vr_kias or (is_soft and not est.weight_on_wheels and est.wheel_agl_ft >= 2.5):
                    self._subphase = "ROTATE"
        elif self._subphase == "ROTATE":
            if is_soft and (not est.weight_on_wheels) and est.wheel_agl_ft >= 2.2:
                if self._airborne_since is None:
                    self._airborne_since = now
                if (now - self._airborne_since) >= 0.25:
                    self._subphase = "GROUND_EFFECT_ACCEL"
                    self.ground_effect_accel_used = True
                    self.tecs.reset(
                        initial_throttle=1.0,
                        initial_pitch_deg=max(3.0, min(6.5, est.pitch_deg)),
                        initial_trim=actuators.elevator_trim,
                    )
                    self.lateral.reset()
            elif (not is_soft) and (not est.weight_on_wheels) and est.wheel_agl_ft >= 6.0:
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
        elif self._subphase == "GROUND_EFFECT_ACCEL":
            # POH Soft-Field: accelerate cleanly in ground effect (3-14 ft AGL) until Vx before climbing out
            if est.ias_kt >= vx_kias or est.wheel_agl_ft >= 35.0:
                self._subphase = "CLIMB_VX"
        elif self._subphase == "CLIMB_VX":
            if est.wheel_agl_ft >= self.obstacle_clearance_agl_ft:
                self._subphase = "CLIMB_VY"
        elif self._subphase == "CLIMB_VY":
            if (
                est.wheel_agl_ft >= self.handoff_agl_ft
                and est.ias_kt >= 68.0 * s_w
                and actuators.flaps_detent_deg == 0
            ):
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

        if self._subphase == "STATIC_POWER":
            actuators.parking_brake = False
            actuators.left_brake = 1.0
            actuators.right_brake = 1.0
            actuators.throttle = max(0.35, min(1.0, 0.35 + 0.65 * (elapsed / 1.1)))
            actuators.elevator = 0.05
            actuators.elevator_trim = 0.05
            actuators.aileron = 0.0
            actuators.rudder = 0.0
            return TakeoffStatus(
                subphase=self._subphase,
                cross_m=cross_m,
                along_m=along_m,
                wheel_agl_ft=est.wheel_agl_ft,
                ias_kt=est.ias_kt,
                complete=False,
            )

        actuators.parking_brake = False
        actuators.left_brake = 0.0
        actuators.right_brake = 0.0

        if self._subphase in ("ROLL", "ROTATE"):
            # Smooth throttle advance to FULL POWER (immediate full throttle after STATIC_POWER)
            if is_short:
                actuators.throttle = 1.0
            else:
                actuators.throttle = max(0.25, min(1.0, 0.25 + 0.75 * (roll_elapsed / 1.8)))

            # Directional centerline tracking countering P-factor and crosswind
            v_mps = max(3.0, est.groundspeed_mps)
            ct_corr = max(-18.0, min(18.0, math.degrees(math.atan2(0.85 * cross_m, v_mps + 4.0))))
            steer_err = hdg_err_deg - ct_corr
            self._rud_int = max(-0.35, min(0.35, self._rud_int + 0.015 * steer_err * dt))
            rud_scale = 1.0 / (1.0 + 0.015 * max(0.0, est.ias_kt))
            rud_cmd = (0.085 * steer_err - 0.025 * est.yaw_rate_dps) * rud_scale + self._rud_int
            actuators.rudder = max(-1.0, min(1.0, rud_cmd))

            ail_xw, _ = compute_poh_crosswind_taxi_controls(
                est.heading_true_deg, est.wind_from_true_deg, est.wind_speed_kt
            )
            if self._subphase == "ROLL":
                xw_weight = max(0.25, 1.0 - max(0.0, est.ias_kt - 20.0) / 55.0)
                ail_cmd = 0.65 * xw_weight * ail_xw - 0.03 * est.roll_deg - 0.008 * est.roll_rate_dps
                actuators.aileron = max(-0.65, min(0.65, ail_cmd))
                if is_soft:
                    # POH Soft-Field: hold aft elevator (+0.42) to lift nosewheel off turf early (~26 KIAS)
                    # while limiting pitch attitude <= 7.5 deg so tail skid never strikes turf
                    if est.pitch_deg > 7.2:
                        actuators.elevator = max(0.05, 0.42 - 0.14 * (est.pitch_deg - 7.2))
                    else:
                        actuators.elevator = 0.42
                    actuators.elevator_trim = 0.08
                else:
                    actuators.elevator = 0.02
                    actuators.elevator_trim = 0.05
            else:
                # ROTATE: smooth nose-up pull to lift off cleanly (7.2 deg soft-field, 8.5 deg normal/short)
                target_pitch = 7.2 if is_soft else 8.5
                ele_cmd = 0.048 * (target_pitch - est.pitch_deg) - 0.016 * est.pitch_rate_dps
                actuators.elevator = max(-0.25, min(0.55, ele_cmd))
                actuators.elevator_trim = 0.05
                ail_cmd = -0.042 * est.roll_deg - 0.012 * est.roll_rate_dps
                actuators.aileron = max(-0.60, min(0.60, ail_cmd))
        elif self._subphase == "GROUND_EFFECT_ACCEL":
            # POH Soft-Field Ground-Effect Acceleration: level at ~8 ft wheel AGL to accelerate to Vx
            actuators.throttle = 1.0
            h_err_ft = 8.5 - est.wheel_agl_ft
            vs_cmd_fpm = max(-120.0, min(180.0, h_err_ft * 18.0))
            target_pitch = max(1.0, min(6.5, 3.2 + 0.012 * (vs_cmd_fpm - est.vsi_fpm)))
            if est.stall_warning:
                target_pitch = min(target_pitch, 1.5)
            ele_cmd = 0.055 * (target_pitch - est.pitch_deg) - 0.018 * est.pitch_rate_dps
            actuators.elevator = max(-0.35, min(0.45, ele_cmd))
            actuators.elevator_trim = 0.04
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
                max_bank_deg=10.0,
            )
        else:
            # CLIMB_VX / CLIMB_VY / COMPLETE: full-throttle TECS speed-holding climb + L1 centerline
            target_ias = vx_kias if self._subphase == "CLIMB_VX" else vy_kias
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
