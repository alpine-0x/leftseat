"""Zero-Cheat ILS Localizer & Glideslope Approach Controller (Full & Partial Panel).

Flies published FAA ILS approaches using ONLY `AvionicsSensorBus` cockpit needles
(`ils_loc_dots`, `ils_gs_dots`), `StateEstimator`, and published `Airport`/`IlsApproach`
chart parameters. Works seamlessly under both full-panel and partial-panel (vacuum failure)
IMC conditions, handing off cleanly to `ApproachAndLandingController` for Decision Height
verification, Radar-Altimeter Flare, and Rollout.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import AdsbTarget, CockpitActuatorBus
from leftseat.core.geo import (
    FT_PER_M,
    G_MPS2,
    MPS_TO_KT,
    bearing_deg,
    distance_m,
    heading_diff_deg,
    heading_to_unit_en,
    wrap_360,
)
from leftseat.core.nav import IlsApproach
from leftseat.pilot.control.approach import ApproachAndLandingController, ApproachStatus
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class IlsApproachStatus:
    """Diagnostic telemetry from one 60 Hz ILS approach cycle."""

    subphase: str  # "IAF_ENROUTE", "LOC_CAPTURE", "ILS_TRACK", "FINAL_LANDING", "EXIT_READY", "GO_AROUND"
    along_m: float
    cross_m: float
    loc_dots: float
    gs_dots: float
    loc_captured: bool
    gs_captured: bool
    wheel_agl_ft: float
    exit_ready: bool
    go_around_triggered: bool = False
    approach_status: ApproachStatus | None = None


class IlsApproachController:
    """60 Hz Zero-Cheat ILS Intercept, Localizer/Glideslope Tracking, and Autoland."""

    HANDOFF_ALONG_M = -1650.0  # ~0.9 nm final (~310 ft AGL) handoff to flare/rollout controller

    def __init__(
        self,
        airport: Airport,
        runway_end_id: str,
        ils: IlsApproach | None,
        tecs: TECSController,
        lateral: L1LateralController,
        iaf_lat_deg: float,
        iaf_lon_deg: float,
        iaf_alt_msl_ft: float,
        approach_mixture: float = 1.0,
    ) -> None:
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.ils = ils
        self.runway, self.thr, self.opp = airport.get_runway_by_end(runway_end_id)
        self.course_true_deg = ils.course_true_deg if ils is not None else self.thr.heading_true_deg
        self.glideslope_deg = ils.glideslope_deg if ils is not None else 3.0
        self.tecs = tecs
        self.lateral = lateral
        self.iaf_lat_deg = iaf_lat_deg
        self.iaf_lon_deg = iaf_lon_deg
        self.iaf_alt_msl_ft = iaf_alt_msl_ft
        self.approach_mixture = max(0.55, min(1.0, approach_mixture))

        self._e1, self._n1 = airport.latlon_to_enu(self.thr.lat_deg, self.thr.lon_deg)
        self._e2, self._n2 = airport.latlon_to_enu(self.opp.lat_deg, self.opp.lon_deg)
        self._iaf_e, self._iaf_n = airport.latlon_to_enu(iaf_lat_deg, iaf_lon_deg)
        self._iaf_along_m, self._iaf_cross_m = self.runway.local_frame(
            runway_end_id, iaf_lat_deg, iaf_lon_deg, airport.ref_lat_deg, airport.ref_lon_deg
        )

        self._subphase = "IAF_ENROUTE"
        self._missed_approach_outbound = False
        self._missed_approach_side = 1.0
        self._loc_captured = False
        self._gs_captured = False
        self._prev_loc_dots = 0.0
        self._loc_dot_rate = 0.0
        self._loc_int = 0.0
        self._pp_roll_int = 0.0
        self._final_ctrl: ApproachAndLandingController | None = None
        self.max_abs_loc_dots_on_beam = 0.0
        self.max_abs_gs_dots_on_beam = 0.0

    @property
    def subphase(self) -> str:
        return self._subphase

    def _resequence_after_go_around(self, cross_m: float = 0.0) -> None:
        """Reset ILS capture state and re-sequence to IAF after missed-approach climbout."""
        self._subphase = "IAF_ENROUTE"
        self._missed_approach_outbound = True
        self._missed_approach_side = -1.0 if cross_m < -50.0 else 1.0
        self._loc_captured = False
        self._gs_captured = False
        self._prev_loc_dots = 0.0
        self._loc_dot_rate = 0.0
        self._loc_int = 0.0
        self._pp_roll_int = 0.0
        self._final_ctrl = None
        self.lateral.reset()

    def reset(self) -> None:
        self._subphase = "IAF_ENROUTE"
        self._missed_approach_outbound = False
        self._missed_approach_side = 1.0
        self._loc_captured = False
        self._gs_captured = False
        self._prev_loc_dots = 0.0
        self._loc_dot_rate = 0.0
        self._loc_int = 0.0
        self._pp_roll_int = 0.0
        self._final_ctrl = None
        self.max_abs_loc_dots_on_beam = 0.0
        self.max_abs_gs_dots_on_beam = 0.0

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        adsb_targets: tuple[AdsbTarget, ...] = (),
        allow_go_around: bool = False,
        atc_go_around: bool = False,
    ) -> IlsApproachStatus:
        """Advance ILS intercept / localizer / glideslope / flare / rollout by one 60 Hz cycle."""
        dt = max(1e-4, dt)

        # Always keep NAV1 tuned to the ILS frequency & inbound magnetic course when ILS exists
        if self.ils is not None:
            actuators.nav_freq_mhz = self.ils.freq_mhz
            actuators.obs_deg = self.ils.course_mag_deg
        actuators.parking_brake = False
        actuators.mixture = self.approach_mixture

        ac_lat, ac_lon = self.airport.enu_to_latlon(est.east_m, est.north_m)
        along_m, cross_m = self.runway.local_frame(
            self.runway_end_id,
            ac_lat,
            ac_lon,
            self.airport.ref_lat_deg,
            self.airport.ref_lon_deg,
        )

        # Delegate final flare & rollout once established inside ~0.9 nm final
        if self._subphase == "FINAL_LANDING":
            assert self._final_ctrl is not None
            app_st = self._final_ctrl.step(
                est=est,
                actuators=actuators,
                dt=dt,
                adsb_targets=adsb_targets,
                allow_go_around=allow_go_around,
                atc_go_around=atc_go_around,
            )
            if app_st.exit_ready:
                self._subphase = "EXIT_READY"
            elif app_st.subphase == "GO_AROUND":
                if app_st.go_around_complete:
                    self._resequence_after_go_around(cross_m)
                else:
                    self._subphase = "GO_AROUND"
            return IlsApproachStatus(
                subphase=self._subphase,
                along_m=along_m,
                cross_m=cross_m,
                loc_dots=est.ils_loc_dots,
                gs_dots=est.ils_gs_dots,
                loc_captured=self._loc_captured,
                gs_captured=self._gs_captured,
                wheel_agl_ft=est.wheel_agl_ft,
                exit_ready=app_st.exit_ready,
                go_around_triggered=(self._subphase == "GO_AROUND"),
                approach_status=app_st,
            )

        if self._subphase == "EXIT_READY":
            assert self._final_ctrl is not None
            app_st = self._final_ctrl.step(
                est=est,
                actuators=actuators,
                dt=dt,
                adsb_targets=adsb_targets,
                allow_go_around=allow_go_around,
                atc_go_around=atc_go_around,
            )
            return IlsApproachStatus(
                subphase=self._subphase,
                along_m=along_m,
                cross_m=cross_m,
                loc_dots=est.ils_loc_dots,
                gs_dots=est.ils_gs_dots,
                loc_captured=self._loc_captured,
                gs_captured=self._gs_captured,
                wheel_agl_ft=est.wheel_agl_ft,
                exit_ready=app_st.exit_ready,
                go_around_triggered=False,
                approach_status=app_st,
            )

        if self._subphase == "GO_AROUND":
            assert self._final_ctrl is not None
            app_st = self._final_ctrl.step(
                est=est,
                actuators=actuators,
                dt=dt,
                adsb_targets=adsb_targets,
                allow_go_around=allow_go_around,
                atc_go_around=atc_go_around,
            )
            if app_st.go_around_complete:
                self._resequence_after_go_around(cross_m)
            return IlsApproachStatus(
                subphase=self._subphase,
                along_m=along_m,
                cross_m=cross_m,
                loc_dots=est.ils_loc_dots,
                gs_dots=est.ils_gs_dots,
                loc_captured=self._loc_captured,
                gs_captured=self._gs_captured,
                wheel_agl_ft=est.wheel_agl_ft,
                exit_ready=False,
                go_around_triggered=(self._subphase == "GO_AROUND"),
                approach_status=app_st,
            )

        max_bank = 15.0 if est.partial_panel_active else 20.0
        crs_true = self.course_true_deg
        hdg_diff_to_crs = abs(heading_diff_deg(crs_true, est.track_true_deg))

        # Check localizer capture transition from IAF_ENROUTE -> LOC_CAPTURE -> ILS_TRACK
        dist_iaf_m = distance_m(ac_lat, ac_lon, self.iaf_lat_deg, self.iaf_lon_deg)
        in_approach_sector = (-26000.0 <= along_m <= -2200.0) and (abs(cross_m) <= 2800.0)

        # Compute offset outbound procedure-turn target when re-sequencing after a go-around
        iaf_agl_ft = max(600.0, self.iaf_alt_msl_ft - (self.thr.elevation_ft + 4.4))
        gs_intercept_dist_m = iaf_agl_ft / (math.tan(math.radians(self.glideslope_deg)) * FT_PER_M)
        outbound_dist_m = min(16000.0, max(abs(self._iaf_along_m), gs_intercept_dist_m) + 1200.0)
        turn_along_m = -outbound_dist_m
        turn_offset_m = (1350.0 if est.partial_panel_active else 1050.0) * self._missed_approach_side

        if self._subphase == "IAF_ENROUTE":
            if self._missed_approach_outbound:
                reached_reintercept = (along_m <= turn_along_m + 250.0) or (
                    dist_iaf_m <= 1400.0 and hdg_diff_to_crs <= 75.0
                )
            else:
                early_loc_intercept = (
                    est.ils_valid
                    and abs(est.ils_loc_dots) < 3.2
                    and in_approach_sector
                    and hdg_diff_to_crs < 75.0
                )
                reached_reintercept = early_loc_intercept or (dist_iaf_m <= 1400.0)
            if reached_reintercept:
                self._subphase = "LOC_CAPTURE"
                self._missed_approach_outbound = False
                self._prev_loc_dots = est.ils_loc_dots
                self._loc_dot_rate = 0.0
                self._loc_int = 0.0

        if self._subphase == "LOC_CAPTURE":
            if est.ils_valid and abs(est.ils_loc_dots) <= 1.2 and hdg_diff_to_crs <= 28.0:
                self._loc_captured = True
                self._subphase = "ILS_TRACK"
            elif along_m > -4500.0 and abs(cross_m) < 400.0 and hdg_diff_to_crs <= 45.0:
                self._loc_captured = True
                self._subphase = "ILS_TRACK"

        # Update filtered localizer dot rate when ILS signal is live
        if est.ils_valid:
            raw_ldot = (est.ils_loc_dots - self._prev_loc_dots) / dt
            self._prev_loc_dots = est.ils_loc_dots
            self._loc_dot_rate += (dt / (0.45 + dt)) * (max(-3.0, min(3.0, raw_ldot)) - self._loc_dot_rate)

        # Check glideslope capture (standard intercept from below once established near localizer,
        # or geometric 3-deg visual slope when diverting to a non-ILS runway fallback)
        if self._subphase in ("LOC_CAPTURE", "ILS_TRACK"):
            if self.ils is not None and est.ils_gs_valid:
                loc_aligned = (not est.ils_valid) or (abs(est.ils_loc_dots) <= 2.5 and hdg_diff_to_crs <= 45.0)
                if (not self._gs_captured) and loc_aligned and est.ils_gs_dots <= 0.35 and along_m >= -15000.0:
                    self._gs_captured = True
                    self._subphase = "ILS_TRACK"
                    self._loc_captured = True
            elif (
                self.ils is None
                and (not self._gs_captured)
                and along_m >= -8500.0
                and abs(cross_m) <= 600.0
                and hdg_diff_to_crs <= 45.0
            ):
                dist_aim_v = max(0.0, 80.0 - along_m)
                gs_alt_v = self.thr.elevation_ft + 4.4 + dist_aim_v * math.tan(math.radians(self.glideslope_deg)) * FT_PER_M
                if est.alt_msl_ft >= gs_alt_v - 120.0:
                    self._gs_captured = True
                    self._subphase = "ILS_TRACK"
                    self._loc_captured = True

        # Record beam tracking precision once solidly established inside 5 nm
        if self._subphase == "ILS_TRACK" and est.ils_valid and -9000.0 <= along_m <= -1800.0:
            self.max_abs_loc_dots_on_beam = max(self.max_abs_loc_dots_on_beam, abs(est.ils_loc_dots))
            if self._gs_captured and est.ils_gs_valid:
                self.max_abs_gs_dots_on_beam = max(self.max_abs_gs_dots_on_beam, abs(est.ils_gs_dots))

        # --- LATERAL GUIDANCE ---
        if self._subphase == "IAF_ENROUTE":
            if self._missed_approach_outbound:
                # Fly parallel outbound to laterally offset procedure-turn point beyond IAF/GS intercept
                pt_e, pt_n = self.runway.enu_from_local(
                    self.runway_end_id,
                    turn_along_m,
                    turn_offset_m,
                    self.airport.ref_lat_deg,
                    self.airport.ref_lon_deg,
                )
                pt_lat, pt_lon = self.airport.enu_to_latlon(pt_e, pt_n)
                brg_to_iaf = bearing_deg(ac_lat, ac_lon, pt_lat, pt_lon)
            else:
                # Fly smoothly to IAF
                brg_to_iaf = bearing_deg(ac_lat, ac_lon, self.iaf_lat_deg, self.iaf_lon_deg)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=brg_to_iaf,
                use_track=True,
                max_bank_deg=max_bank,
            )
            # Smooth climb/descent toward IAF altitude (use Vy-adjacent climb speed on missed-approach climb)
            target_alt = self.iaf_alt_msl_ft
            enroute_ias = 80.0 if (self._missed_approach_outbound and est.alt_msl_ft < target_alt - 150.0) else 90.0
            if est.flaps_deg > 12.0:
                enroute_ias = min(enroute_ias, 75.0)
            elif est.flaps_deg > 2.0:
                enroute_ias = min(enroute_ias, 98.0)
            if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered):
                actuators.flaps_detent_deg = 0
            actuators.carb_heat = est.alt_msl_ft > target_alt + 250.0
            actuators.landing_light = False
            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=enroute_ias,
                target_alt_ft=target_alt,
                min_vs_fpm=-550.0,
                max_vs_fpm=550.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=9.0,
            )
        else:
            # Localizer tracking: use physical cockpit `ils_loc_dots` when in valid beam!
            if est.ils_valid and abs(est.ils_loc_dots) < 4.9 and along_m < -400.0:
                # Schedule angular gain smoothly with distance so needle stays dead-center without hunting
                dist_scale = max(0.62, min(1.0, abs(along_m) / 5000.0))
                if abs(est.ils_loc_dots) < 1.8:
                    self._loc_int = max(-7.5, min(7.5, self._loc_int + 0.65 * est.ils_loc_dots * dt))
                delta_trk = (14.5 * dist_scale) * est.ils_loc_dots + (16.0 * dist_scale) * self._loc_dot_rate + self._loc_int
                max_intercept = 30.0 if not self._loc_captured else 18.0
                delta_trk = max(-max_intercept, min(max_intercept, delta_trk))
                target_trk = wrap_360(crs_true + delta_trk)
                lat_out = self.lateral.track_heading(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_heading_true_deg=target_trk,
                    use_track=True,
                    max_bank_deg=max_bank,
                )
                if est.partial_panel_active and not est.weight_on_wheels:
                    # Blend gentle extra Turn-Coordinator authority ON TOP of lateral.py's
                    # trimmed roll integrator & slip-ball yaw coordination (never discard _roll_int!)
                    v_mps = max(24.0, est.ias_mps, est.groundspeed_mps)
                    phi_cmd = max(-15.0, min(15.0, lat_out.bank_cmd_deg))
                    omega_cmd = max(-4.0, min(4.0, math.degrees(G_MPS2 * math.tan(math.radians(phi_cmd)) / v_mps)))
                    omega_meas = math.degrees(G_MPS2 * math.tan(math.radians(est.roll_deg)) / v_mps)
                    omega_err = omega_cmd - omega_meas
                    actuators.aileron = max(-0.28, min(0.28, actuators.aileron + 0.008 * omega_err))
            else:
                # Extended centerline L1 intercept until localizer signal comes alive
                self.lateral.track_line(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    e1=self._e1,
                    n1=self._n1,
                    e2=self._e2,
                    n2=self._n2,
                    l1_period_s=22.0 if est.partial_panel_active else 18.0,
                    l1_damping=0.92,
                    min_l1_m=150.0,
                    max_bank_deg=max_bank,
                )

            # --- VERTICAL & FLAP CONFIGURATION ---
            ue, un = heading_to_unit_en(crs_true)
            re, rn = un, -ue
            w_cross_kt = abs(est.wind_east_mps * re + est.wind_north_mps * rn) * MPS_TO_KT
            max_flaps = 10 if w_cross_kt > 10.0 else (20 if w_cross_kt > 7.0 else 30)

            actuators.landing_light = True
            actuators.carb_heat = est.wheel_agl_ft > 180.0

            if self._gs_captured:
                # Track physical cockpit ILS Glideslope (`ils_gs_dots`)!
                can_command_flaps = (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered)
                if can_command_flaps:
                    if along_m > -5500.0 and est.ias_kt < 78.0:
                        target_flaps = max_flaps
                    elif along_m > -8500.0 and est.ias_kt < 80.0:
                        target_flaps = min(20, max_flaps)
                    elif est.ias_kt < 98.0:
                        target_flaps = min(10, max_flaps)
                    else:
                        target_flaps = actuators.flaps_detent_deg
                    actuators.flaps_detent_deg = max(actuators.flaps_detent_deg, target_flaps)
                    if est.ias_kt > 82.5 and actuators.flaps_detent_deg > 10:
                        actuators.flaps_detent_deg = 10

                no_flap_mode = (not can_command_flaps) and est.flaps_deg < 5.0
                target_ias = (72.0 if no_flap_mode else 66.0) if along_m > -5500.0 else (78.0 if no_flap_mode else 74.0)
                target_ias += min(6.0, 0.5 * max(0.0, w_cross_kt - 5.0))
                if est.flaps_deg > 12.0:
                    target_ias = min(target_ias, 75.0)

                vg_fpm = max(2600.0, est.groundspeed_mps * FT_PER_M * 60.0)
                nominal_gs_vs = -vg_fpm * math.tan(math.radians(self.glideslope_deg))
                if self.ils is not None and est.ils_gs_valid:
                    # Positive gs_dots => below glideslope => reduce sink / fly up
                    gs_corr_fpm = max(-280.0, min(280.0, 135.0 * est.ils_gs_dots))
                    vs_cmd = max(-720.0, min(150.0, nominal_gs_vs + gs_corr_fpm))
                else:
                    # Fallback to published 3 deg slope geometry if momentary GS flag or visual diversion
                    dist_aim = max(0.0, 80.0 - along_m)
                    gs_alt = self.thr.elevation_ft + 4.4 + dist_aim * math.tan(math.radians(self.glideslope_deg)) * FT_PER_M
                    vs_cmd = max(-720.0, min(150.0, nominal_gs_vs - 4.0 * (est.alt_msl_ft - gs_alt)))

                self.tecs.step(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_ias_kt=target_ias,
                    target_vs_fpm=vs_cmd,
                    min_vs_fpm=-720.0,
                    max_vs_fpm=200.0,
                    min_pitch_deg=-6.5,
                    max_pitch_deg=8.0,
                    min_throttle=0.0,
                    max_throttle=0.95,
                )
            else:
                # Level at IAF altitude awaiting glideslope intercept from below
                if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered) and est.ias_kt < 98.0:
                    actuators.flaps_detent_deg = max(actuators.flaps_detent_deg, 10)
                hold_ias = 75.0 if est.flaps_deg > 12.0 else 80.0
                self.tecs.step(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_ias_kt=hold_ias,
                    target_alt_ft=self.iaf_alt_msl_ft,
                    min_vs_fpm=-500.0,
                    max_vs_fpm=450.0,
                    min_pitch_deg=-5.5,
                    max_pitch_deg=8.5,
                )

            # Seamless handoff inside ~0.9 nm final for 200 ft gate, radar-alt flare & rollout
            if along_m >= self.HANDOFF_ALONG_M or (est.radar_alt_valid and est.wheel_agl_ft <= 340.0 and along_m > -3500.0):
                self._subphase = "FINAL_LANDING"
                self._final_ctrl = ApproachAndLandingController(
                    airport=self.airport,
                    runway_end_id=self.runway_end_id,
                    tecs=self.tecs,
                    lateral=self.lateral,
                    approach_mixture=self.approach_mixture,
                )

        return IlsApproachStatus(
            subphase=self._subphase,
            along_m=along_m,
            cross_m=cross_m,
            loc_dots=est.ils_loc_dots,
            gs_dots=est.ils_gs_dots,
            loc_captured=self._loc_captured,
            gs_captured=self._gs_captured,
            wheel_agl_ft=est.wheel_agl_ft,
            exit_ready=False,
        )
