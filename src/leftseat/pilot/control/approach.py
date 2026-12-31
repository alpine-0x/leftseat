"""Staged Flap Approach, Stabilized Gate (200 ft), Go-Around, De-Crab Flare & Rollout."""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import AdsbTarget, CockpitActuatorBus
from leftseat.core.geo import (
    FT_PER_M,
    MPS_TO_KT,
    heading_diff_deg,
    heading_to_unit_en,
    project_onto_segment_m,
    wrap_360,
)
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class ApproachStatus:
    """Diagnostic status for approach, flare, go-around, and rollout."""

    subphase: str  # "FINAL", "FLARE", "ROLLOUT", "GO_AROUND", "EXIT_READY"
    along_m: float
    cross_m: float
    glideslope_err_ft: float
    wheel_agl_ft: float
    ias_kt: float
    crab_deg: float
    stabilized_gate_passed: bool | None
    go_around_reason: str | None
    exit_ready: bool
    go_around_complete: bool


class ApproachAndLandingController:
    """60 Hz Final Approach, 200 ft Stabilized Gate, Radar-Alt Crosswind De-Crab Flare & Rollout."""

    APPROACH_IAS_KT = 65.0
    GLIDESLOPE_DEG = 3.0
    AIMPOINT_ALONG_M = 80.0  # Places touchdown comfortably in first third [0, 248] m
    STABILIZED_GATE_AGL_FT = 200.0
    DECRAB_START_AGL_FT = 35.0
    FLARE_START_AGL_FT = 20.0
    ROLLOUT_EXIT_SPEED_KT = 10.0

    def __init__(
        self,
        airport: Airport,
        runway_end_id: str,
        tecs: TECSController,
        lateral: L1LateralController,
        approach_mixture: float = 1.0,
        field_ops_mode: str = "NORMAL",
        wet_runway: bool = False,
    ) -> None:
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.runway, self.thr, self.opp = airport.get_runway_by_end(runway_end_id)
        self.tecs = tecs
        self.lateral = lateral
        self.approach_mixture = max(0.50, min(1.0, approach_mixture))
        mode_u = (field_ops_mode or "NORMAL").strip().upper()
        if mode_u not in ("NORMAL", "SHORT_FIELD", "SOFT_FIELD"):
            mode_u = "NORMAL"
        self.field_ops_mode = mode_u
        self.wet_runway = bool(wet_runway)

        self._e1, self._n1 = airport.latlon_to_enu(self.thr.lat_deg, self.thr.lon_deg)
        self._e2, self._n2 = airport.latlon_to_enu(self.opp.lat_deg, self.opp.lon_deg)
        ue, un = heading_to_unit_en(self.thr.heading_true_deg)
        self._ue, self._un = ue, un  # Along-runway unit vector (+along)
        self._re, self._rn = un, -ue  # Right-hand unit vector (+cross)

        self._subphase = "FINAL"
        self._gate_checked = False
        self._gate_passed: bool | None = None
        self._go_around_reason: str | None = None

        # Flare / de-crab internal states
        self._flare_pitch_cmd = 1.5
        self._flare_vs_int = 0.0
        self._flare_ele_int = 0.0
        self._decrab_rud_int = 0.0
        self._decrab_bank_int = 0.0
        self._decrab_ail_int = 0.0
        self._flare_thr_start = 0.25
        self._rollout_rud_int = 0.0
        self._wow_confirmed_s = 0.0
        self._go_around_init = False
        self._windshear_s = 0.0
        self._xwind_limit_s = 0.0
        self._flare_balloon_s = 0.0
        self._no_flap_landing = False
        self._pp_cross_int = 0.0

    @property
    def subphase(self) -> str:
        """Current approach/landing subphase."""
        return self._subphase

    def reset(self) -> None:
        self._subphase = "FINAL"
        self._pp_cross_int = 0.0
        self._gate_checked = False
        self._gate_passed = None
        self._go_around_reason = None
        self._flare_pitch_cmd = 1.5
        self._flare_vs_int = 0.0
        self._flare_ele_int = 0.0
        self._decrab_rud_int = 0.0
        self._decrab_bank_int = 0.0
        self._decrab_ail_int = 0.0
        self._flare_thr_start = 0.25
        self._rollout_rud_int = 0.0
        self._wow_confirmed_s = 0.0
        self._go_around_init = False
        self._windshear_s = 0.0
        self._xwind_limit_s = 0.0
        self._flare_balloon_s = 0.0
        self._no_flap_landing = False

    def _runway_occupied(self, adsb_targets: tuple[AdsbTarget, ...]) -> bool:
        """Check ADS-B targets for any traffic on or immediately short of the active runway."""
        for tgt in adsb_targets:
            if tgt.alt_msl_ft > self.thr.elevation_ft + 200.0:
                continue
            along_m, cross_m = self.runway.local_frame(
                self.runway_end_id,
                tgt.lat_deg,
                tgt.lon_deg,
                self.airport.ref_lat_deg,
                self.airport.ref_lon_deg,
            )
            if -120.0 <= along_m <= (self.runway.length_m + 60.0) and abs(cross_m) <= 30.0:
                return True
        return False

    def check_stabilized_gate(
        self,
        est: EstimatedState,
        cross_m: float,
        gs_err_ft: float,
        adsb_targets: tuple[AdsbTarget, ...],
    ) -> tuple[bool, str | None]:
        """Evaluate the 200 ft AGL Stabilized Approach Gate."""
        if self._runway_occupied(adsb_targets):
            return False, "RUNWAY_OCCUPIED_ADSB"
        w_cross_kt = abs(est.wind_east_mps * self._re + est.wind_north_mps * self._rn) * MPS_TO_KT
        if w_cross_kt > 17.5:
            return False, "EXCESSIVE_CROSSWIND_LIMIT"
        if abs(cross_m) > 22.0:
            return False, f"OFF_CENTERLINE_{cross_m:+.1f}M"
        if abs(gs_err_ft) > 65.0:
            return False, f"OFF_GLIDESLOPE_{gs_err_ft:+.0f}FT"
        no_flap_mode = (
            est.flaps_inoperable or (est.bus_voltage_v < 16.0 and not est.avionics_powered)
        ) and est.flaps_deg < 5.0
        s_w = max(1.0, est.weight_scale_factor)
        ice_pad = 10.0 if est.airframe_icing_suspected else 0.0
        max_gate_ias = (86.0 if no_flap_mode else 82.0) * s_w + ice_pad
        if est.ias_kt < 54.0 * s_w or est.ias_kt > max_gate_ias:
            return False, f"UNSTABLE_AIRSPEED_{est.ias_kt:.0f}KT"
        if est.vsi_fpm < -950.0:
            return False, f"EXCESSIVE_SINK_{est.vsi_fpm:.0f}FPM"
        if abs(est.roll_deg) > 18.0:
            return False, f"EXCESSIVE_BANK_{est.roll_deg:.1f}DEG"
        return True, None

    def trigger_go_around(self, reason: str) -> None:
        self._subphase = "GO_AROUND"
        self._go_around_reason = reason
        self._go_around_init = False

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        adsb_targets: tuple[AdsbTarget, ...] = (),
        allow_go_around: bool = True,
        atc_go_around: bool = False,
    ) -> ApproachStatus:
        """Advance approach / flare / go-around / rollout control by one 60 Hz cycle."""
        dt = max(1e-4, dt)
        along_m, cross_m, _, rwy_hdg = project_onto_segment_m(
            est.east_m, est.north_m, self._e1, self._n1, self._e2, self._n2
        )
        crab_deg = heading_diff_deg(rwy_hdg, est.heading_true_deg)

        # 3.0 deg glideslope MSL altitude at current along-track position (tailwind-compensated aimpoint)
        w_along_kt = (est.wind_east_mps * self._ue + est.wind_north_mps * self._un) * MPS_TO_KT
        aimpoint_m = max(22.0, min(78.0, 74.0 - 3.6 * max(0.0, w_along_kt)))
        dist_to_aim_m = max(0.0, aimpoint_m - along_m)
        gs_wheel_agl_ft = dist_to_aim_m * math.tan(math.radians(self.GLIDESLOPE_DEG)) * FT_PER_M
        gs_alt_msl_ft = self.thr.elevation_ft + 4.4 + gs_wheel_agl_ft
        gs_err_ft = est.alt_msl_ft - gs_alt_msl_ft

        actuators.parking_brake = False
        actuators.mixture = self.approach_mixture
        actuators.landing_light = True
        actuators.strobe_lights = True

        # --- GO-AROUND MODE ---
        if self._subphase == "GO_AROUND":
            return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)

        # --- ROLLOUT MODE ---
        if self._subphase in ("ROLLOUT", "EXIT_READY"):
            return self._step_rollout(est, actuators, dt, along_m, cross_m, rwy_hdg, gs_err_ft, crab_deg)

        # Detect confirmed touchdown -> transition to ROLLOUT
        if est.weight_on_wheels and est.wheel_agl_ft < 6.0 and along_m > -30.0:
            self._wow_confirmed_s += dt
            if self._wow_confirmed_s >= 0.05:
                self._subphase = "ROLLOUT"
                self._rollout_rud_int = 0.0
                return self._step_rollout(est, actuators, dt, along_m, cross_m, rwy_hdg, gs_err_ft, crab_deg)
        else:
            self._wow_confirmed_s = 0.0

        # Unconditional ATC or ADS-B runway incursion guard (never land on an occupied runway!)
        if (
            self._subphase in ("FINAL", "FLARE")
            and not est.weight_on_wheels
            and (
                atc_go_around
                or (est.wheel_agl_ft <= self.STABILIZED_GATE_AGL_FT and self._runway_occupied(adsb_targets))
            )
        ):
            if atc_go_around:
                reason = "ATC_DIRECTED_GO_AROUND"
            else:
                reason = "RUNWAY_OCCUPIED_ADSB" if not self._gate_checked else "RUNWAY_INCURSION_ADSB"
            self._gate_checked = True
            self._gate_passed = False
            self.trigger_go_around(reason)
            return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)

        # Microburst / Severe Wind-Shear Escape Guard (FINAL / FLARE, > 25 ft AGL, engine running)
        if (
            self._subphase in ("FINAL", "FLARE")
            and not est.weight_on_wheels
            and est.wheel_agl_ft > 25.0
            and est.engine_audible_firing
            and est.rpm > 900.0
        ):
            if est.stall_warning or est.ias_kt < 53.0 or est.vsi_fpm < -1150.0:
                self._windshear_s += dt
                if self._windshear_s >= 0.55:
                    self._gate_checked = True
                    self._gate_passed = False
                    self.trigger_go_around("WIND_SHEAR_ESCAPE")
                    return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)
            else:
                self._windshear_s = max(0.0, self._windshear_s - 2.0 * dt)
        else:
            self._windshear_s = 0.0

        hat_ft = est.alt_msl_ft - self.thr.elevation_ft
        # Balked-Landing / Gust-Aborted Final Guards (allow_go_around=True)
        w_cross_kt = abs(est.wind_east_mps * self._re + est.wind_north_mps * self._rn) * MPS_TO_KT
        if allow_go_around and self._subphase in ("FINAL", "FLARE") and not est.weight_on_wheels:
            if est.wheel_agl_ft < 35.0 and along_m > 0.36 * self.runway.length_m:
                self._gate_checked = True
                self._gate_passed = False
                self.trigger_go_around("LONG_FLOAT_BALKED_LANDING")
                return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)

            if 25.0 <= est.wheel_agl_ft <= 200.0 and hat_ft <= 260.0:
                if w_cross_kt > 17.5:
                    self._xwind_limit_s += dt
                    if self._xwind_limit_s >= 0.40:
                        self._gate_checked = True
                        self._gate_passed = False
                        self.trigger_go_around("EXCESSIVE_CROSSWIND_LIMIT")
                        return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)
                else:
                    self._xwind_limit_s = max(0.0, self._xwind_limit_s - 2.0 * dt)

                if (est.wheel_agl_ft < 150.0 and abs(cross_m) > 18.0) or abs(est.roll_deg) > 18.0:
                    self._gate_checked = True
                    self._gate_passed = False
                    self.trigger_go_around("BALKED_LANDING_GUST")
                    return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)

                if self._subphase == "FLARE" and est.wheel_agl_ft < 40.0 and est.vsi_fpm > 320.0:
                    self._flare_balloon_s += dt
                    if self._flare_balloon_s >= 0.35:
                        self._gate_checked = True
                        self._gate_passed = False
                        self.trigger_go_around("BALKED_LANDING_GUST")
                        return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)
                else:
                    self._flare_balloon_s = max(0.0, self._flare_balloon_s - 2.0 * dt)

        # Stabilized Approach Gate at 200 ft AGL (and within 260 ft HAT so rising distant terrain doesn't prematurely trip base-to-final)
        if allow_go_around and self._subphase == "FINAL":
            if (not self._gate_checked) and est.wheel_agl_ft <= self.STABILIZED_GATE_AGL_FT and hat_ft <= 260.0:
                self._gate_checked = True
                ok, reason = self.check_stabilized_gate(est, cross_m, gs_err_ft, adsb_targets)
                if (
                    not ok
                    and reason is not None
                    and reason.startswith("OFF_GLIDESLOPE_")
                    and gs_err_ft < -40.0
                    and (
                        min(est.vsi_fpm, est.flare_vs_fpm) < -780.0
                        or est.ias_kt < 58.0
                        or est.stall_warning
                        or self._windshear_s >= 0.15
                    )
                ):
                    reason = "WIND_SHEAR_ESCAPE"
                self._gate_passed = ok
                if not ok and reason is not None:
                    self.trigger_go_around(reason)
                    return self._step_go_around(est, actuators, dt, along_m, cross_m, gs_err_ft, crab_deg)

        # Transition from FINAL to FLARE at radar-altimeter flare height
        if self._subphase == "FINAL" and est.wheel_agl_ft <= self.FLARE_START_AGL_FT and along_m > -180.0:
            self._subphase = "FLARE"
            self._flare_pitch_cmd = max(-1.0, min(2.5, est.pitch_deg))
            self._flare_vs_int = 0.0
            self._flare_ele_int = max(-0.48, min(0.58, actuators.elevator))
            self._flare_thr_start = actuators.throttle

        # Staged flaps strictly respecting Vfe, plus POH crosswind rule:
        # Use minimum flap setting for strong crosswinds (10 deg > 10 kt, 20 deg > 7 kt, 30 deg calm/light)
        # to maximize rudder authority and prevent float in gusts.
        # Flap extension on FINAL is monotonic (never dump lift on short final or during FLARE),
        # except for Vfe safety protection if a gust pushes IAS near 85 KIAS.
        can_command_flaps = (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered)
        no_flap_mode = (not can_command_flaps) and est.flaps_deg < 5.0
        if no_flap_mode:
            self._no_flap_landing = True
        if self._subphase == "FINAL" and can_command_flaps:
            if est.airframe_icing_suspected:
                # POH Structural Airframe Icing rule: NEVER extend flaps > 10 deg (tailplane stall risk)
                max_landing_flaps = 10
            elif w_cross_kt > 10.0:
                max_landing_flaps = 10
            elif w_cross_kt > 7.0:
                max_landing_flaps = 20
            else:
                max_landing_flaps = 30
            desired_flaps = (
                min(10, actuators.flaps_detent_deg)
                if est.airframe_icing_suspected
                else actuators.flaps_detent_deg
            )
            if est.ias_kt < 78.0:
                desired_flaps = max(desired_flaps, max_landing_flaps)
            elif est.ias_kt < 80.0:
                desired_flaps = max(desired_flaps, min(20, max_landing_flaps))
            elif est.ias_kt < 98.0:
                desired_flaps = max(desired_flaps, min(10, max_landing_flaps))
            if est.ias_kt > 82.5 and desired_flaps > 10:
                desired_flaps = 10
            actuators.flaps_detent_deg = desired_flaps

        # POH carb heat: ON during low-power final approach, OFF below 150 ft for instant go-around power
        actuators.carb_heat = est.wheel_agl_ft > 150.0
        actuators.left_brake = 0.0
        actuators.right_brake = 0.0

        # --- LATERAL CONTROL: L1 on Final, smoothly transitioning to De-Crab + Wing-Low ---
        pp_xwind_mode = est.partial_panel_active and w_cross_kt > 5.5
        eff_decrab_ft = 9.2 if pp_xwind_mode else self.DECRAB_START_AGL_FT
        if est.wheel_agl_ft <= eff_decrab_ft and along_m > -350.0:
            self._step_decrab_lateral(est, actuators, dt, cross_m, rwy_hdg)
        elif pp_xwind_mode:
            # Mirrors ils.py's exact localizer angular gain (~0.13 deg/m) under Turn-Coordinator lag
            cross_vel_mps = est.vel_east_mps * self._re + est.vel_north_mps * self._rn
            self._pp_cross_int = max(
                -6.0,
                min(6.0, self._pp_cross_int - 0.085 * cross_m * dt),
            )
            delta_trk = max(
                -18.0,
                min(18.0, -0.17 * cross_m - 0.80 * cross_vel_mps + self._pp_cross_int),
            )
            target_trk = wrap_360(rwy_hdg + delta_trk)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=target_trk,
                use_track=True,
                max_bank_deg=13.5,
            )
        else:
            self.lateral.track_line(
                est=est,
                actuators=actuators,
                dt=dt,
                e1=self._e1,
                n1=self._n1,
                e2=self._e2,
                n2=self._n2,
                l1_period_s=24.0 if est.partial_panel_active else 17.0,
                l1_damping=1.10 if est.partial_panel_active else 0.90,
                min_l1_m=170.0 if est.partial_panel_active else 115.0,
                max_bank_deg=10.0 if est.partial_panel_active else 18.0,
            )

        # --- LONGITUDINAL CONTROL: TECS on Final vs Radar-Altimeter Exponential Flare ---
        if self._subphase == "FINAL":
            # POH weight-scaled approach IAS + SHORT/SOFT_FIELD 61 KIAS + icing +8 kt + crosswind/no-flap
            s_w = max(1.0, est.weight_scale_factor)
            base_app_ias = (
                61.0
                if self.field_ops_mode in ("SHORT_FIELD", "SOFT_FIELD")
                else self.APPROACH_IAS_KT
            ) * s_w
            target_ias = (
                base_app_ias
                + (8.0 if est.airframe_icing_suspected else 0.0)
                + (7.0 if no_flap_mode else 0.0)
                + min(13.5, 0.92 * max(0.0, w_cross_kt - 4.0))
            )
            if est.flaps_deg > 12.0:
                target_ias = min(target_ias, 75.0)

            # Compute target vertical speed to track 3.0 deg glideslope cleanly
            vg_fpm = max(2500.0, est.groundspeed_mps * FT_PER_M * 60.0)
            nominal_gs_vs = -vg_fpm * math.tan(math.radians(self.GLIDESLOPE_DEG))
            # Proportional altitude capture onto glideslope
            vs_cmd = nominal_gs_vs - 4.4 * gs_err_ft
            # Clamp sink rate cleanly so we never dive steeply or balloon
            vs_cmd = max(-760.0, min(150.0, vs_cmd))

            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=target_ias,
                target_vs_fpm=vs_cmd,
                min_vs_fpm=-760.0,
                max_vs_fpm=200.0,
                min_pitch_deg=-7.2,
                max_pitch_deg=8.0,
                min_throttle=0.0,
                max_throttle=0.95,
            )
        else:
            self._step_radar_alt_flare(est, actuators, dt)

        return ApproachStatus(
            subphase=self._subphase,
            along_m=along_m,
            cross_m=cross_m,
            glideslope_err_ft=gs_err_ft,
            wheel_agl_ft=est.wheel_agl_ft,
            ias_kt=est.ias_kt,
            crab_deg=crab_deg,
            stabilized_gate_passed=self._gate_passed,
            go_around_reason=self._go_around_reason,
            exit_ready=False,
            go_around_complete=False,
        )

    def _step_decrab_lateral(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        cross_m: float,
        rwy_hdg: float,
    ) -> None:
        """Crosswind de-crab rudder alignment + upwind wing-low sideslip centerline hold."""
        w_cross_mps = est.wind_east_mps * self._re + est.wind_north_mps * self._rn
        w_cross_kt = abs(w_cross_mps) * MPS_TO_KT
        pp_xwind_mode = est.partial_panel_active and w_cross_kt > 5.5
        decrab_start_ft = 9.2 if pp_xwind_mode else self.DECRAB_START_AGL_FT
        decrab_end_ft = 5.0 if pp_xwind_mode else 20.0
        # Crisp transition from crab to wing-low sideslip before wheel contact
        blend = max(
            0.0,
            min(1.0, (decrab_start_ft - est.wheel_agl_ft) / max(1.0, decrab_start_ft - decrab_end_ft)),
        )

        # 1. Wing-low bank command scaled with crosswind (up to 6.8 deg so full rudder retains authority)
        cross_vel_mps = est.vel_east_mps * self._re + est.vel_north_mps * self._rn
        max_ss_bank = min(6.6, max(5.6, 4.0 + 0.16 * w_cross_kt))
        # Wind vel along +cross < 0 => wind FROM right => drop RIGHT wing (+bank)
        ff_bank_deg = max(-max_ss_bank, min(max_ss_bank, -0.68 * w_cross_mps))

        v_cross_cmd = max(-3.5, min(3.5, -0.44 * cross_m))
        v_cross_err = v_cross_cmd - cross_vel_mps
        if est.gps_valid:
            self._decrab_bank_int = max(
                -4.2,
                min(4.2, self._decrab_bank_int + 0.42 * v_cross_err * dt * max(0.35, blend)),
            )
            bank_cmd_deg = ff_bank_deg + 2.0 * v_cross_err + self._decrab_bank_int
        else:
            # GPS-denied flare: hold calibrated feed-forward upwind wing-low bank without
            # feeding unobservable DR sideslip velocity error back into bank.
            bank_cmd_deg = ff_bank_deg
        bank_cmd_deg = max(-max_ss_bank, min(max_ss_bank, bank_cmd_deg))

        # 2. Rudder focuses 100% on aligning fuselage nose with runway heading (crab -> 0 deg)
        # Feed-forward crosswind rudder trim + yaw-rate damping + conditional anti-windup
        # eliminates the +/-3 deg flare yaw limit-cycle in strong gusty crosswinds.
        crab_err_deg = heading_diff_deg(rwy_hdg, est.heading_true_deg)
        ff_rud = max(-0.78, min(0.78, 0.088 * w_cross_mps))
        rud_unsat = ff_rud + 0.48 * crab_err_deg - 0.12 * est.yaw_rate_dps + self._decrab_rud_int
        rud_decrab = max(-1.0, min(1.0, rud_unsat))
        saturated_same_dir = (rud_unsat >= 1.0 and crab_err_deg > 0.0) or (
            rud_unsat <= -1.0 and crab_err_deg < 0.0
        )
        if blend >= 0.35 and (not saturated_same_dir):
            self._decrab_rud_int = max(
                -0.65,
                min(0.65, self._decrab_rud_int + 0.28 * crab_err_deg * dt * blend),
            )

        if blend < 0.99:
            l1_out = self.lateral.track_line(
                est=est,
                actuators=actuators,
                dt=dt,
                e1=self._e1,
                n1=self._n1,
                e2=self._e2,
                n2=self._n2,
                l1_period_s=17.0,
                l1_damping=0.90,
                min_l1_m=115.0,
                max_bank_deg=14.0,
            )
            target_bank = (1.0 - blend) * l1_out.bank_cmd_deg + blend * bank_cmd_deg
            target_rud = (1.0 - blend) * l1_out.rudder + blend * rud_decrab
        else:
            target_bank = bank_cmd_deg
            target_rud = rud_decrab

        if pp_xwind_mode:
            # Below 9.2 ft AGL (~1.5s before touchdown), align nose with runway while
            # holding upwind wing-low + cross-track damping via direct aileron.
            pp_ail = max(
                -0.22,
                min(0.22, 0.032 * ff_bank_deg - 0.020 * est.roll_rate_dps - 0.024 * cross_m - 0.055 * cross_vel_mps),
            )
            pp_rud = max(-0.42, min(0.42, 0.30 * crab_err_deg - 0.045 * est.yaw_rate_dps))
            actuators.aileron = pp_ail
            actuators.rudder = pp_rud
            return
        elif est.partial_panel_active:
            pp_bank = max(-3.5, min(3.5, ff_bank_deg - 0.24 * cross_m - 0.70 * cross_vel_mps))
            pp_rud = max(-0.35, min(0.35, 0.06 * crab_err_deg - 0.065 * est.yaw_rate_dps))
            self.lateral.apply_bank_and_yaw(
                est=est,
                actuators=actuators,
                dt=dt,
                bank_cmd_deg=pp_bank,
                max_bank_deg=4.0,
                rudder_override=pp_rud,
            )
            return

        # Inner roll loop with integrator eliminates steady-state roll error under strong rudder slip
        roll_err = target_bank - est.roll_deg
        self._decrab_ail_int = max(
            -0.45,
            min(0.45, self._decrab_ail_int + 0.045 * roll_err * dt * max(0.35, blend)),
        )
        ail_cmd = (
            0.075 * roll_err
            - 0.016 * est.roll_rate_dps
            + self._decrab_ail_int
            - 0.16 * target_rud * blend
        )
        actuators.aileron = max(-0.90, min(0.90, ail_cmd))
        actuators.rudder = max(-1.0, min(1.0, target_rud))

    def _step_radar_alt_flare(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
    ) -> None:
        """Radar-altimeter exponential sink-rate arrest flare (< 22 ft wheel AGL)."""
        h_ft = max(0.0, est.wheel_agl_ft)

        # Smoothly close throttle to idle by wheel contact (carry slight power trickle
        # in strong crosswinds through wheel contact to preserve rudder propwash authority;
        # close briskly in a tailwind so aircraft doesn't float past first third)
        w_cross_kt = abs(est.wind_east_mps * self._re + est.wind_north_mps * self._rn) * MPS_TO_KT
        w_along_kt = (est.wind_east_mps * self._ue + est.wind_north_mps * self._un) * MPS_TO_KT
        if w_cross_kt > 8.0:
            thr_frac = max(0.0, min(1.0, (h_ft - 2.0) / 14.0))
            if w_along_kt > 4.0:
                min_propwash_thr = 0.05
            elif w_cross_kt > 10.0:
                base_propwash = 0.32 if w_cross_kt > 12.5 else 0.25
                min_propwash_thr = base_propwash if h_ft > 0.2 else 0.10
            else:
                min_propwash_thr = 0.10 if h_ft > 0.8 else 0.05
            actuators.throttle = max(
                min_propwash_thr,
                min(self._flare_thr_start, max(0.26, min_propwash_thr)) * thr_frac,
            )
        elif self.field_ops_mode == "SOFT_FIELD":
            # POH Soft-Field Landing: carry gentle power trickle (0.15 -> 0.08) through touchdown for < 150 fpm
            thr_frac = max(0.0, min(1.0, (h_ft - 1.5) / 14.0))
            actuators.throttle = max(0.10 if h_ft > 1.5 else 0.06, min(self._flare_thr_start, 0.22) * thr_frac)
        elif w_along_kt > 4.0:
            thr_frac = max(0.0, min(1.0, (h_ft - 14.0) / 6.0))
            actuators.throttle = min(self._flare_thr_start, 0.14) * thr_frac
        else:
            thr_frac = max(0.0, min(1.0, (h_ft - 5.0) / 15.0))
            actuators.throttle = min(self._flare_thr_start, 0.22) * thr_frac

        # Smooth exponential sink-rate target: -350 fpm at 20 ft -> -110..-170 fpm at wheel contact
        # (firmer touchdown without floating in strong crosswinds, while keeping generous margin
        # below the 250 fpm hard-landing threshold under gusty wind shear and radalt filter lag)
        no_flap_mode = (
            est.flaps_inoperable or (est.bus_voltage_v < 16.0 and not est.avionics_powered)
        ) and est.flaps_deg < 5.0
        if no_flap_mode:
            self._no_flap_landing = True

        xw_excess_kt = max(0.0, w_cross_kt - 8.0)
        if w_cross_kt > 9.0:
            if est.partial_panel_active:
                td_vs_fpm = 125.0
            elif no_flap_mode:
                td_vs_fpm = 190.0 + min(25.0, 4.0 * xw_excess_kt)
            else:
                td_vs_fpm = 139.0 + min(15.0, 2.0 * xw_excess_kt)
        else:
            td_vs_fpm = 85.0 if self.field_ops_mode == "SOFT_FIELD" else 110.0
        vs_target_fpm = -(td_vs_fpm + (350.0 - td_vs_fpm) * (h_ft / self.FLARE_START_AGL_FT))
        vs_meas_fpm = est.flare_vs_fpm if est.radar_alt_valid else est.vsi_fpm
        vs_err_fpm = vs_target_fpm - vs_meas_fpm

        # Zero-lag height-based feedforward schedule smoothly interpolates from entry pitch
        # at 20 ft to nominal C172P touchdown attitude at wheel contact (immune to entry pitch gusts).
        progress = max(0.0, min(1.0, 1.0 - h_ft / self.FLARE_START_AGL_FT))
        alpha_ff = progress**1.25
        td_pitch_ff = (
            2.8
            if no_flap_mode
            else ((2.45 if w_cross_kt > 9.5 else (3.8 if est.flaps_deg > 22.0 else 4.2)) - min(0.35, 0.05 * xw_excess_kt))
        )
        pitch_ff = (1.0 - alpha_ff) * self._flare_pitch_cmd + alpha_ff * td_pitch_ff

        # Critically-damped outer sink-rate trim (bounded negative to prevent gust nose-down windup;
        # stronger positive arrest gain when sinking faster than target in gusty crosswinds)
        ki_vs = 0.0085 if no_flap_mode else 0.0095
        vs_err_int = (
            0.72 * vs_err_fpm
            if (h_ft < 6.0 and vs_err_fpm < 0.0 and vs_meas_fpm < -50.0 and w_cross_kt > 9.0 and not no_flap_mode)
            else vs_err_fpm
        )
        self._flare_vs_int = max(-0.5, min(3.8 if not no_flap_mode else 3.5, self._flare_vs_int + (ki_vs * vs_err_int) * dt))
        kp_gain = 0.032 if (vs_err_fpm > 0.0 and w_cross_kt > 9.0 and not no_flap_mode) else 0.010
        kp_term = max(-1.6, min(4.2 if not no_flap_mode else 3.2, kp_gain * vs_err_fpm))

        min_flare_pitch = max(-1.0, (2.2 - min(0.8 if no_flap_mode else 0.5, (0.14 if no_flap_mode else 0.08) * xw_excess_kt)) - 0.16 * h_ft)
        max_flare_pitch = (6.2 if w_cross_kt > 9.5 else 8.4) if not no_flap_mode else 6.8
        if est.stall_warning:
            max_flare_pitch = 4.5
        pitch_cmd = max(min_flare_pitch, min(max_flare_pitch, pitch_ff + self._flare_vs_int + kp_term))

        # Inner pitch PI+D loop eliminates steady-state droop as airspeed bleeds at idle power
        pitch_err = pitch_cmd - est.pitch_deg
        if est.partial_panel_active:
            # Smooth, PIO-proof partial-panel flare: gentle monotonic back-pressure driven by
            # radar-altimeter height & sink rate (never push nose-down elevator during flare!).
            if w_cross_kt > 9.0:
                self._flare_ele_int = max(0.0, min(0.36, self._flare_ele_int + 0.00024 * vs_err_fpm * dt))
                ele_ff = 0.04 + 0.25 * alpha_ff
                ele_cmd = ele_ff + 0.00032 * vs_err_fpm + self._flare_ele_int
                ele_max = 0.44
                stall_cap = 0.14
            else:
                self._flare_ele_int = max(0.0, min(0.30, self._flare_ele_int + 0.00018 * vs_err_fpm * dt))
                ele_ff = 0.03 + 0.21 * alpha_ff
                ele_cmd = ele_ff + 0.00024 * vs_err_fpm + self._flare_ele_int
                ele_max = 0.38
                stall_cap = 0.12
            if est.stall_warning:
                ele_cmd = min(ele_cmd, stall_cap)
            actuators.elevator = max(-0.02, min(ele_max, ele_cmd))
            return
        else:
            self._flare_ele_int = max(-0.50, min(0.65, self._flare_ele_int + 0.075 * pitch_err * dt))
            ele_kp = 0.125 if (pitch_err > 0.0 and w_cross_kt > 9.0 and not no_flap_mode) else 0.085
            ele_cmd = ele_kp * pitch_err - 0.022 * est.pitch_rate_dps + self._flare_ele_int
        actuators.elevator = max(-0.45, min(0.85, ele_cmd))

    def _step_go_around(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        along_m: float,
        cross_m: float,
        gs_err_ft: float,
        crab_deg: float,
    ) -> ApproachStatus:
        """POH Balked Landing / Go-Around: Full Power, Carb Heat Cold, staged flap retraction."""
        if not self._go_around_init:
            self._go_around_init = True
            self.tecs.reset(
                initial_throttle=1.0,
                initial_pitch_deg=max(5.0, est.pitch_deg),
                initial_trim=actuators.elevator_trim,
            )
            self.lateral.reset()

        actuators.carb_heat = False
        actuators.throttle = 1.0
        actuators.left_brake = 0.0
        actuators.right_brake = 0.0

        # Incremental flap retraction per C172P POH (30 -> 20 immediately, 20 -> 10 >= 58/60 kt, 10 -> 0 >= 66 kt)
        if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered):
            if actuators.flaps_detent_deg >= 30:
                actuators.flaps_detent_deg = 20
            elif actuators.flaps_detent_deg >= 20 and est.ias_kt >= 58.0 and (
                self._go_around_reason == "WIND_SHEAR_ESCAPE" or est.vsi_fpm > 50.0
            ):
                actuators.flaps_detent_deg = 10
            elif actuators.flaps_detent_deg >= 10 and est.ias_kt >= 66.0 and est.wheel_agl_ft >= 120.0:
                actuators.flaps_detent_deg = 0

        target_ias = 62.0 if est.wheel_agl_ft < 100.0 else 76.0
        if est.flaps_deg > 12.0:
            target_ias = min(target_ias, 74.0)
        ws_low = self._go_around_reason == "WIND_SHEAR_ESCAPE" and (est.stall_warning or est.ias_kt < 58.0)
        self.tecs.step(
            est=est,
            actuators=actuators,
            dt=dt,
            target_ias_kt=target_ias,
            target_alt_ft=self.airport.elevation_ft + self.airport.pattern_altitude_agl_ft,
            min_vs_fpm=100.0 if ws_low else 200.0,
            max_vs_fpm=850.0,
            min_pitch_deg=0.0 if ws_low else 2.0,
            max_pitch_deg=11.0 if self._go_around_reason == "WIND_SHEAR_ESCAPE" else 12.0,
            min_throttle=1.0,
            max_throttle=1.0,
            speed_priority=True,
        )
        ga_max_bank = 8.0 if (self._go_around_reason == "WIND_SHEAR_ESCAPE" and est.wheel_agl_ft < 250.0) else 15.0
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
            max_bank_deg=ga_max_bank,
        )

        done = (
            est.wheel_agl_ft >= 450.0
            and est.vsi_fpm > 100.0
            and ((actuators.flaps_detent_deg == 0 and est.flaps_deg < 2.0) or est.flaps_inoperable)
        )
        return ApproachStatus(
            subphase="GO_AROUND",
            along_m=along_m,
            cross_m=cross_m,
            glideslope_err_ft=gs_err_ft,
            wheel_agl_ft=est.wheel_agl_ft,
            ias_kt=est.ias_kt,
            crab_deg=crab_deg,
            stabilized_gate_passed=False,
            go_around_reason=self._go_around_reason,
            exit_ready=False,
            go_around_complete=done,
        )

    def _step_rollout(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        along_m: float,
        cross_m: float,
        rwy_hdg: float,
        gs_err_ft: float,
        crab_deg: float,
    ) -> ApproachStatus:
        """Post-touchdown rollout centerline tracking and smooth braking to taxi exit speed."""
        actuators.throttle = 0.0
        actuators.carb_heat = False
        if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered):
            actuators.flaps_detent_deg = 0
        actuators.elevator_trim = 0.0

        # Post-touchdown elevator & flap schedule (SHORT_FIELD / SOFT_FIELD / WET / NORMAL)
        if self.field_ops_mode == "SOFT_FIELD":
            # POH Soft-Field Rollout: gentle aft stick above 42 kt to avoid lifting back off turf,
            # then full aft elevator (+0.65) below 42 kt to hold the nosewheel off soft grass
            if est.groundspeed_kt > 42.0:
                actuators.elevator = 0.16
            elif est.groundspeed_kt > 8.0:
                actuators.elevator = 0.65
            else:
                actuators.elevator = 0.50
        elif self.field_ops_mode == "SHORT_FIELD":
            # POH Short-Field Rollout: flaps dumped immediately; keep wheels planted above 42 kt
            # then apply progressive aft stick for main-wheel braking weight without bouncing
            if est.groundspeed_kt > 42.0:
                actuators.elevator = 0.08
            elif est.groundspeed_kt > 12.0:
                actuators.elevator = 0.36
            else:
                actuators.elevator = 0.15
        elif self.wet_runway:
            # Wet runway aerodynamic braking + main-wheel loading without re-liftoff
            actuators.elevator = 0.42 if (est.weight_on_wheels and est.groundspeed_kt > 14.0) else 0.08
        elif self._flare_ele_int < -0.15:
            actuators.elevator = max(-0.35, min(-0.04, self._flare_ele_int))
        elif self._no_flap_landing:
            actuators.elevator = -0.04 if (not est.weight_on_wheels and est.pitch_deg > 1.5) else -0.02
        else:
            actuators.elevator = 0.08 if est.groundspeed_kt > 25.0 else 0.0

        # Keep wings level / slight aileron into crosswind on rollout
        w_cross_mps = est.wind_east_mps * self._re + est.wind_north_mps * self._rn
        actuators.aileron = max(-0.55, min(0.55, -0.06 * w_cross_mps - 0.03 * est.roll_deg))

        # Directional centerline tracking on runway
        v_mps = max(3.0, est.groundspeed_mps)
        ct_corr = max(-22.0, min(22.0, math.degrees(math.atan2(1.30 * cross_m, v_mps + 3.5))))
        steer_err = heading_diff_deg(rwy_hdg, est.heading_true_deg) - ct_corr
        self._rollout_rud_int = max(-0.50, min(0.50, self._rollout_rud_int + 0.025 * steer_err * dt))
        rud_scale = 1.0 / (1.0 + 0.012 * max(0.0, est.groundspeed_kt))
        rud_cmd = (0.120 * steer_err - 0.024 * est.yaw_rate_dps) * rud_scale + self._rollout_rud_int
        actuators.rudder = max(-1.0, min(1.0, rud_cmd))

        # Progressive smooth braking once below 55 kt (firmer braking for no-flap landings)
        stopped_for_exit = est.groundspeed_kt <= self.ROLLOUT_EXIT_SPEED_KT and (
            est.valid_position or est.pitot_blocked or est.raw_pitot_ias_kt <= 12.0
        )
        if not stopped_for_exit:
            if self.field_ops_mode == "SOFT_FIELD":
                # POH Soft-Field: minimal wheel braking (<= 0.22); let turf rolling resistance decelerate cleanly
                brk = min(0.22, max(0.05, 0.008 * (est.groundspeed_kt - self.ROLLOUT_EXIT_SPEED_KT)))
            elif self.wet_runway:
                # Slip-guarded progressive wet braking on mu=0.42 pavement (avoid lateral hydroplane/skid)
                brk = min(0.58, 0.30 + 0.014 * (est.groundspeed_kt - self.ROLLOUT_EXIT_SPEED_KT))
            elif self.field_ops_mode == "SHORT_FIELD":
                # POH Short-Field maximum dry braking with flaps retracted & full aft stick
                brk = min(0.90, 0.62 + 0.018 * (est.groundspeed_kt - self.ROLLOUT_EXIT_SPEED_KT))
            elif self._no_flap_landing:
                brk = min(
                    0.88,
                    max(0.68, 0.78 * (0.72 + 0.015 * (est.groundspeed_kt - self.ROLLOUT_EXIT_SPEED_KT))),
                )
            else:
                brk = min(0.85, 0.38 + 0.024 * (est.groundspeed_kt - self.ROLLOUT_EXIT_SPEED_KT))
        else:
            brk = 0.0
            self._subphase = "EXIT_READY"

        actuators.left_brake = brk
        actuators.right_brake = brk

        return ApproachStatus(
            subphase=self._subphase,
            along_m=along_m,
            cross_m=cross_m,
            glideslope_err_ft=gs_err_ft,
            wheel_agl_ft=est.wheel_agl_ft,
            ias_kt=est.ias_kt,
            crab_deg=crab_deg,
            stabilized_gate_passed=self._gate_passed,
            go_around_reason=self._go_around_reason,
            exit_ready=(self._subphase == "EXIT_READY"),
            go_around_complete=False,
        )
