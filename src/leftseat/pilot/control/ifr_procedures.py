"""Zero-Cheat 60 Hz Instrument Approach Controller (RNAV GPS LPV/LNAV & GPS-Denied VOR/DME).

Flies published FAA `InstrumentApproachProcedure` plates strictly across `AvionicsSensorBus`
and `EstimatedState`:
- `RNAV_LPV`: WAAS GPS angular lateral & vertical glidepath guidance down to `DA`, with
  automatic in-flight downgrade to `RNAV_LNAV` when `not est.gps_waas_lpv_valid`.
- `RNAV_LNAV`: Stepdown altitude enforcement down to `MDA`, leveling at `MDA` until
  `est.runway_in_sight` inside VDP or `MAP` missed approach.
- `VOR_DME`: Tunes NAV1 VOR frequency & OBS, tracks physical `est.vor_cdi_dots` (with
  cone-of-confusion dead-reckoning) and `est.dme_nm` stepdown gates down to `MDA`,
  operating cleanly even with `gps_failed=True` and `partial_panel_active=True`.
- `MISSED_APPROACH -> MISSED_HOLD`: Executes full-power climbout to the published `MAHP`
  holding fix and establishes a wind-corrected AIM 5-3-8 holding pattern when IMC persists
  at `DA`/`MAP` (`not est.runway_in_sight`).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import AdsbTarget, CockpitActuatorBus
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    MPS_TO_KT,
    bearing_deg,
    distance_m,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM
from leftseat.core.procedures import (
    ApproachFix,
    ApproachType,
    InstrumentApproachProcedure,
    compute_rnav_guidance,
)
from leftseat.pilot.control.approach import ApproachAndLandingController, ApproachStatus
from leftseat.pilot.control.holding import HoldingPatternController, HoldingStatus
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState


@dataclass(slots=True)
class IfrProcedureStatus:
    """Diagnostic telemetry from one 60 Hz IFR procedure control cycle."""

    subphase: str
    active_mode: str  # "RNAV_LPV" | "RNAV_LNAV" | "VOR_DME"
    active_fix: str
    nav_cdi_source: str  # "LPV" | "LNAV" | "VOR" | "GPS"
    cdi_dots: float
    gp_dots: float
    gp_valid: bool
    downgraded_to_lnav: bool
    missed_approach_triggered: bool
    missed_hold_complete: bool
    holding_active: bool
    holding_fix: str
    holding_entry_type: str
    exit_ready: bool
    rnav_gps_lost: bool = False
    approach_status: ApproachStatus | None = None
    holding_status: HoldingStatus | None = None


class InstrumentProcedureController:
    """60 Hz Zero-Cheat RNAV (GPS) LPV/LNAV & VOR/DME Approach + Hold Controller."""

    def __init__(
        self,
        airport: Airport,
        procedure: InstrumentApproachProcedure,
        tecs: TECSController,
        lateral: L1LateralController,
        approach_mixture: float = 1.0,
        hold_at_iaf_circuits: int = 0,
        missed_hold_circuits: int = 1,
    ) -> None:
        self.airport = airport
        self.procedure = procedure
        self.runway_end_id = procedure.runway_end_id
        self.runway, self.thr, self.opp = airport.get_runway_by_end(self.runway_end_id)
        self.tecs = tecs
        self.lateral = lateral
        self.approach_mixture = max(0.55, min(1.0, approach_mixture))
        self.hold_at_iaf_circuits = max(0, int(hold_at_iaf_circuits))
        self.missed_hold_circuits = max(1, int(missed_hold_circuits))

        self.active_mode: str = procedure.approach_type.value
        self.downgraded_to_lnav: bool = False
        self.rnav_gps_lost_missed: bool = False
        self.missed_approach_triggered: bool = False
        self.missed_hold_complete: bool = False
        self.lpv_gp_captured: bool = False

        self._if_fix: ApproachFix = procedure.fix_by_role("IF") or procedure.final_legs[0]
        self._faf_fix: ApproachFix = procedure.fix_by_role("FAF") or procedure.final_legs[min(1, len(procedure.final_legs) - 1)]
        self._stepdowns: tuple[ApproachFix, ...] = procedure.stepdown_fixes()
        self._map_fix: ApproachFix = procedure.fix_by_role("MAP") or procedure.final_legs[-1]
        self._selected_iaf: ApproachFix | None = None

        self._subphase = "TRANSITION_TO_IAF"
        self._hold_ctrl: HoldingPatternController | None = None
        self._final_ctrl: ApproachAndLandingController | None = None
        self._prev_cdi_dots = 0.0
        self._cdi_dot_rate = 0.0
        self._cdi_int = 0.0
        self._stepdown_idx = 0
        self._faf_passed = False
        self._missed_climb_s = 0.0
        self._prev_vor_tf = "OFF"
        self._initialized = False

    @property
    def subphase(self) -> str:
        return self._subphase

    def _begin_missed_approach(self) -> None:
        self.missed_approach_triggered = True
        self._subphase = "MISSED_APPROACH"
        self._missed_climb_s = 0.0
        self._final_ctrl = None
        self._hold_ctrl = None
        self.lateral.reset()

    def _enter_final_landing(self) -> None:
        self._subphase = "FINAL_LANDING"
        self._final_ctrl = ApproachAndLandingController(
            airport=self.airport,
            runway_end_id=self.runway_end_id,
            tecs=self.tecs,
            lateral=self.lateral,
            approach_mixture=self.approach_mixture,
        )

    def _compute_vor_stepdown_progress(self, est: EstimatedState) -> tuple[bool, bool, bool]:
        """Determine (faf_passed, stepdown_passed, at_map) strictly from VOR TO/FROM & DME."""
        dme = est.dme_nm
        tf = est.vor_to_from
        if self.procedure.vor_to_from_final == "FROM":
            faf_dme = self._faf_fix.dme_nm or 0.0
            if faf_dme < 0.25:
                faf_ok = (tf == "FROM") or (self._prev_vor_tf == "TO" and tf == "FROM")
            else:
                faf_ok = (tf == "FROM") and (dme >= faf_dme - 0.15)
            step_ok = True
            if self._stepdowns:
                sd_dme = self._stepdowns[0].dme_nm or (faf_dme + 1.2)
                step_ok = (tf == "FROM") and (dme >= sd_dme - 0.10)
            map_dme = self._map_fix.dme_nm or (faf_dme + 2.5)
            at_map = (tf == "FROM") and (dme >= map_dme - 0.12)
            return faf_ok, step_ok, at_map

        # TO-station final (e.g., KOAK OAK, KSJC SJC, KMOD MOD)
        faf_dme = self._faf_fix.dme_nm or 5.0
        faf_ok = (tf == "FROM") or (dme <= faf_dme + 0.15)
        step_ok = True
        if self._stepdowns:
            sd_dme = self._stepdowns[0].dme_nm or 2.5
            step_ok = (tf == "FROM") or (dme <= sd_dme + 0.10)
        map_dme = self._map_fix.dme_nm or 0.8
        at_map = (tf == "FROM") or (dme <= map_dme + 0.15)
        return faf_ok, step_ok, at_map

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        adsb_targets: tuple[AdsbTarget, ...] = (),
        atc_hold_active: bool = False,
        atc_go_around: bool = False,
    ) -> IfrProcedureStatus:
        """Advance IFR approach / holding / missed approach by one 60 Hz cycle."""
        dt = max(1e-4, dt)
        proc = self.procedure
        is_vor = proc.approach_type == ApproachType.VOR_DME

        # Always tune VOR/DME frequency & final approach OBS when flying a VOR/DME procedure
        if is_vor and proc.vor_freq_mhz is not None:
            actuators.nav_freq_mhz = proc.vor_freq_mhz
            actuators.obs_deg = proc.final_course_mag_deg

        actuators.parking_brake = False
        actuators.mixture = self.approach_mixture

        ac_lat, ac_lon = est.lat_deg, est.lon_deg
        along_m, cross_m = self.runway.local_frame(
            self.runway_end_id,
            ac_lat,
            ac_lon,
            self.airport.ref_lat_deg,
            self.airport.ref_lon_deg,
        )

        # In-flight WAAS LPV -> LNAV automatic downgrade monitor
        if self.active_mode == ApproachType.RNAV_LPV.value and (not est.gps_waas_lpv_valid):
            self.active_mode = ApproachType.RNAV_LNAV.value
            self.downgraded_to_lnav = True
            self.lpv_gp_captured = False

        # FAA AIM 1-1-17: Complete loss of GPS integrity on an RNAV (GPS) approach requires
        # immediate Missed Approach rather than descending into terrain on dead reckoning.
        if (
            (not is_vor)
            and (not est.gps_valid)
            and self._subphase in ("TRANSITION_TO_IAF", "COURSE_REVERSAL_HOLD", "INTERMEDIATE_IF_FAF", "FINAL_APPROACH")
        ):
            self.rnav_gps_lost_missed = True
            self._begin_missed_approach()

        # One-time initialization: choose best transition fix or jump straight onto intermediate/final
        # if initialized airborne already aligned inside the approach corridor.
        if not self._initialized:
            self._initialized = True
            if (self.hold_at_iaf_circuits > 0 or atc_hold_active) and proc.iaf_hold is not None:
                self._selected_iaf = ApproachFix(
                    name=proc.iaf_hold.fix_name,
                    lat_deg=proc.iaf_hold.fix_lat_deg,
                    lon_deg=proc.iaf_hold.fix_lon_deg,
                    role="IAF",
                    min_alt_msl_ft=proc.iaf_hold.min_alt_msl_ft,
                )
            else:
                self._selected_iaf = proc.select_best_iaf(ac_lat, ac_lon)
            hdg_diff = abs(heading_diff_deg(proc.final_course_true_deg, est.track_true_deg))
            d_faf_m = distance_m(ac_lat, ac_lon, self._faf_fix.lat_deg, self._faf_fix.lon_deg)
            d_if_m = distance_m(ac_lat, ac_lon, self._if_fix.lat_deg, self._if_fix.lon_deg)
            if self.hold_at_iaf_circuits == 0 and not atc_hold_active:
                if is_vor:
                    # On VOR/DME, if already aligned with final course within 12 nm, start on intermediate/final
                    if hdg_diff <= 50.0 and d_faf_m <= 16000.0:
                        self._subphase = "INTERMEDIATE_IF_FAF"
                elif hdg_diff <= 45.0 and abs(cross_m) <= 2200.0 and -20000.0 <= along_m <= -3500.0:
                    if d_faf_m < d_if_m and along_m >= -10500.0:
                        self._subphase = "FINAL_APPROACH"
                        self._faf_passed = True
                    else:
                        self._subphase = "INTERMEDIATE_IF_FAF"

        # Compute live cockpit CDI guidance
        nav_cdi_source = "VOR" if is_vor else ("LPV" if self.active_mode == ApproachType.RNAV_LPV.value else "LNAV")
        cdi_dots = 0.0
        gp_dots = 0.0
        gp_valid = False
        if is_vor:
            cdi_dots = est.vor_cdi_dots if est.vor_valid else 0.0
        elif est.gps_valid:
            leg_role = "FINAL" if self._subphase == "FINAL_APPROACH" else "IF"
            rnav = compute_rnav_guidance(
                proc,
                ac_lat,
                ac_lon,
                est.alt_msl_ft,
                active_leg_role=leg_role,
                lpv_active=(self.active_mode == ApproachType.RNAV_LPV.value and est.gps_waas_lpv_valid),
            )
            cdi_dots = rnav.cdi_dots
            gp_dots = rnav.gp_dots
            gp_valid = rnav.gp_valid
            nav_cdi_source = rnav.mode

        # Filtered CDI dot rate for damped lateral intercept
        raw_rate = (cdi_dots - self._prev_cdi_dots) / dt
        self._prev_cdi_dots = cdi_dots
        self._cdi_dot_rate += (dt / (0.45 + dt)) * (max(-3.0, min(3.0, raw_rate)) - self._cdi_dot_rate)

        max_bank = 15.0 if est.partial_panel_active else 20.0

        # --- SUBPHASE 1: FINAL_LANDING / EXIT_READY (delegated to ApproachAndLandingController) ---
        if self._subphase in ("FINAL_LANDING", "EXIT_READY"):
            assert self._final_ctrl is not None
            app_st = self._final_ctrl.step(
                est=est,
                actuators=actuators,
                dt=dt,
                adsb_targets=adsb_targets,
                allow_go_around=True,
                atc_go_around=atc_go_around,
            )
            if app_st.exit_ready:
                self._subphase = "EXIT_READY"
            elif app_st.subphase == "GO_AROUND":
                self._begin_missed_approach()
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=self._map_fix.name,
                nav_cdi_source=nav_cdi_source,
                cdi_dots=cdi_dots,
                gp_dots=gp_dots,
                gp_valid=gp_valid,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=self.missed_approach_triggered,
                missed_hold_complete=self.missed_hold_complete,
                holding_active=False,
                holding_fix="",
                holding_entry_type="",
                exit_ready=app_st.exit_ready,
                approach_status=app_st,
            )

        # --- SUBPHASE 2: MISSED_APPROACH -> MISSED_HOLD ---
        if self._subphase == "MISSED_APPROACH":
            self._missed_climb_s += dt
            actuators.carb_heat = False
            actuators.landing_light = True
            if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered):
                if est.flaps_deg > 12.0 and self._missed_climb_s >= 1.5:
                    actuators.flaps_detent_deg = 10
                elif est.ias_kt >= 65.0 and est.wheel_agl_ft >= 250.0:
                    actuators.flaps_detent_deg = 0
            mahp = proc.missed_hold
            climb_ias = 74.0 if est.flaps_deg > 12.0 else 76.0
            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=climb_ias,
                target_alt_ft=mahp.min_alt_msl_ft,
                min_vs_fpm=150.0,
                max_vs_fpm=750.0,
                min_pitch_deg=0.0,
                max_pitch_deg=11.5,
                min_throttle=0.95,
                max_throttle=1.0,
                speed_priority=True,
            )
            # Climb straight ahead until >= 500 ft above threshold, then turn to MAHP holding fix
            if est.alt_msl_ft < self.thr.elevation_ft + 500.0:
                self.lateral.track_heading(
                    est, actuators, dt, proc.final_course_true_deg, use_track=False, max_bank_deg=15.0
                )
            else:
                self._subphase = "MISSED_HOLD"
                self._hold_ctrl = HoldingPatternController(
                    hold=mahp,
                    airport=self.airport,
                    tecs=self.tecs,
                    lateral=self.lateral,
                    target_alt_msl_ft=mahp.min_alt_msl_ft,
                    hold_ias_kt=82.0,
                    approach_mixture=self.approach_mixture,
                )
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=mahp.fix_name,
                nav_cdi_source=nav_cdi_source,
                cdi_dots=cdi_dots,
                gp_dots=0.0,
                gp_valid=False,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=True,
                missed_hold_complete=False,
                holding_active=False,
                holding_fix=mahp.fix_name,
                holding_entry_type="",
                exit_ready=False,
                rnav_gps_lost=self.rnav_gps_lost_missed,
            )

        if self._subphase == "MISSED_HOLD":
            assert self._hold_ctrl is not None
            h_st = self._hold_ctrl.step(est, actuators, dt, exit_requested=False)
            if h_st.established and h_st.circuits_completed >= self.missed_hold_circuits:
                self.missed_hold_complete = True
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=proc.missed_hold.fix_name,
                nav_cdi_source="VOR" if is_vor else "GPS",
                cdi_dots=cdi_dots,
                gp_dots=0.0,
                gp_valid=False,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=True,
                missed_hold_complete=self.missed_hold_complete,
                holding_active=True,
                holding_fix=proc.missed_hold.fix_name,
                holding_entry_type=h_st.entry_type,
                exit_ready=False,
                rnav_gps_lost=self.rnav_gps_lost_missed,
                holding_status=h_st,
            )

        # --- SUBPHASE 3: TRANSITION_TO_IAF -> COURSE_REVERSAL_HOLD ---
        if self._subphase == "TRANSITION_TO_IAF":
            if (self.hold_at_iaf_circuits > 0 or atc_hold_active) and proc.iaf_hold is not None:
                iaf = ApproachFix(
                    name=proc.iaf_hold.fix_name,
                    lat_deg=proc.iaf_hold.fix_lat_deg,
                    lon_deg=proc.iaf_hold.fix_lon_deg,
                    role="IAF",
                    min_alt_msl_ft=proc.iaf_hold.min_alt_msl_ft,
                )
            else:
                iaf = self._selected_iaf or self._if_fix
            d_iaf_m = distance_m(ac_lat, ac_lon, iaf.lat_deg, iaf.lon_deg)
            brg_iaf = bearing_deg(ac_lat, ac_lon, iaf.lat_deg, iaf.lon_deg)
            self.lateral.track_heading(
                est, actuators, dt, brg_iaf, use_track=est.gps_valid, max_bank_deg=max_bank
            )
            actuators.carb_heat = est.alt_msl_ft > iaf.min_alt_msl_ft + 250.0
            if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
                actuators.flaps_detent_deg = 0
            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=88.0,
                target_alt_ft=iaf.min_alt_msl_ft,
                min_vs_fpm=-550.0,
                max_vs_fpm=600.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=9.5,
            )
            if d_iaf_m <= 850.0:
                need_hold = (
                    (self.hold_at_iaf_circuits > 0 or atc_hold_active)
                    and proc.iaf_hold is not None
                )
                if need_hold and proc.iaf_hold is not None:
                    self._subphase = "COURSE_REVERSAL_HOLD"
                    self._hold_ctrl = HoldingPatternController(
                        hold=proc.iaf_hold,
                        airport=self.airport,
                        tecs=self.tecs,
                        lateral=self.lateral,
                        target_alt_msl_ft=proc.iaf_hold.min_alt_msl_ft,
                        hold_ias_kt=84.0,
                        approach_mixture=self.approach_mixture,
                    )
                else:
                    self._subphase = "INTERMEDIATE_IF_FAF"
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=iaf.name,
                nav_cdi_source=nav_cdi_source,
                cdi_dots=cdi_dots,
                gp_dots=gp_dots,
                gp_valid=gp_valid,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=False,
                missed_hold_complete=False,
                holding_active=False,
                holding_fix="",
                holding_entry_type="",
                exit_ready=False,
            )

        if self._subphase == "COURSE_REVERSAL_HOLD":
            assert self._hold_ctrl is not None and proc.iaf_hold is not None
            want_exit = (
                (self._hold_ctrl.circuits_completed + 1) >= max(1, self.hold_at_iaf_circuits)
                and not atc_hold_active
            )
            h_st = self._hold_ctrl.step(est, actuators, dt, exit_requested=want_exit)
            if h_st.exit_ready:
                self._subphase = "INTERMEDIATE_IF_FAF"
                self._hold_ctrl = None
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=proc.iaf_hold.fix_name,
                nav_cdi_source="VOR" if is_vor else "GPS",
                cdi_dots=cdi_dots,
                gp_dots=0.0,
                gp_valid=False,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=False,
                missed_hold_complete=False,
                holding_active=True,
                holding_fix=proc.iaf_hold.fix_name,
                holding_entry_type=h_st.entry_type,
                exit_ready=False,
                holding_status=h_st,
            )

        # --- SUBPHASE 4: INTERMEDIATE_IF_FAF & FINAL_APPROACH ---
        if atc_go_around:
            self._begin_missed_approach()
            return IfrProcedureStatus(
                subphase=self._subphase,
                active_mode=self.active_mode,
                active_fix=proc.missed_hold.fix_name,
                nav_cdi_source=nav_cdi_source,
                cdi_dots=cdi_dots,
                gp_dots=gp_dots,
                gp_valid=gp_valid,
                downgraded_to_lnav=self.downgraded_to_lnav,
                missed_approach_triggered=True,
                missed_hold_complete=False,
                holding_active=False,
                holding_fix=proc.missed_hold.fix_name,
                holding_entry_type="",
                exit_ready=False,
            )

        crs_true = proc.final_course_true_deg
        ue_f, un_f = heading_to_unit_en(crs_true)
        re_f, rn_f = un_f, -ue_f
        e_map, n_map = latlon_to_enu_m(ac_lat, ac_lon, self._map_fix.lat_deg, self._map_fix.lon_deg)
        along_map_m = e_map * ue_f + n_map * un_f
        e_faf, n_faf = latlon_to_enu_m(ac_lat, ac_lon, self._faf_fix.lat_deg, self._faf_fix.lon_deg)
        along_faf_m = e_faf * ue_f + n_faf * un_f

        # Determine FAF / Stepdown / MAP passage
        if is_vor and est.vor_valid:
            vor_faf_ok, vor_step_ok, vor_at_map = self._compute_vor_stepdown_progress(est)
            self._prev_vor_tf = est.vor_to_from
            if self._subphase == "INTERMEDIATE_IF_FAF" and vor_faf_ok:
                self._subphase = "FINAL_APPROACH"
                self._faf_passed = True
                self._cdi_int = 0.0
            at_map = self._faf_passed and vor_at_map
            step_passed = vor_step_ok
        else:
            if self._subphase == "INTERMEDIATE_IF_FAF" and along_faf_m >= -350.0:
                self._subphase = "FINAL_APPROACH"
                self._faf_passed = True
                self._cdi_int = 0.0
            at_map = self._faf_passed and (along_map_m >= -260.0)
            step_passed = True
            if self._stepdowns:
                sd = self._stepdowns[0]
                e_sd, n_sd = latlon_to_enu_m(ac_lat, ac_lon, sd.lat_deg, sd.lon_deg)
                step_passed = (e_sd * ue_f + n_sd * un_f) >= -150.0

        # Lateral course tracking along final approach course
        if is_vor and est.vor_valid:
            in_cone = est.dme_nm < 0.60
            if (not in_cone) and abs(est.vor_cdi_dots) < 4.9:
                if abs(est.vor_cdi_dots) < 2.0:
                    self._cdi_int = max(-9.0, min(9.0, self._cdi_int + 0.55 * est.vor_cdi_dots * dt))
                delta = 10.5 * est.vor_cdi_dots + 13.0 * self._cdi_dot_rate + self._cdi_int
                max_icpt = 32.0 if self._subphase == "INTERMEDIATE_IF_FAF" else 22.0
                delta = max(-max_icpt, min(max_icpt, delta))
                tgt_hdg = wrap_360(crs_true + delta)
            else:
                tgt_hdg = crs_true
            self.lateral.track_heading(
                est, actuators, dt, tgt_hdg, use_track=False, max_bank_deg=max_bank
            )
        else:
            # RNAV lateral guidance via cockpit CDI dots (fallback to L1 line when > 4.8 dots)
            if est.gps_valid and abs(cdi_dots) < 4.85 and along_map_m < -300.0:
                dist_scale = max(0.65, min(1.0, abs(along_map_m) / 5000.0))
                if abs(cdi_dots) < 1.8:
                    self._cdi_int = max(-7.5, min(7.5, self._cdi_int + 0.60 * cdi_dots * dt))
                delta = (14.0 * dist_scale) * cdi_dots + (15.5 * dist_scale) * self._cdi_dot_rate + self._cdi_int
                max_icpt = 32.0 if self._subphase == "INTERMEDIATE_IF_FAF" else 18.0
                delta = max(-max_icpt, min(max_icpt, delta))
                tgt_trk = wrap_360(crs_true + delta)
                self.lateral.track_heading(
                    est, actuators, dt, tgt_trk, use_track=True, max_bank_deg=max_bank
                )
            else:
                e1, n1 = self.airport.latlon_to_enu(self._if_fix.lat_deg, self._if_fix.lon_deg)
                e2, n2 = self.airport.latlon_to_enu(self._map_fix.lat_deg, self._map_fix.lon_deg)
                self.lateral.track_line(
                    est,
                    actuators,
                    dt,
                    e1,
                    n1,
                    e2,
                    n2,
                    l1_period_s=20.0,
                    l1_damping=0.90,
                    min_l1_m=150.0,
                    max_bank_deg=max_bank,
                )

        # Vertical, flap & airspeed guidance
        w_cross_kt = abs(est.wind_east_mps * re_f + est.wind_north_mps * rn_f) * MPS_TO_KT
        max_flaps = 10 if w_cross_kt > 10.0 else (20 if w_cross_kt > 7.0 else 30)
        can_flaps = (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered)

        actuators.landing_light = True
        actuators.carb_heat = est.wheel_agl_ft > 180.0

        active_fix_name = self._faf_fix.name
        if self._subphase == "INTERMEDIATE_IF_FAF":
            # Level / descend smoothly to FAF altitude, configure Flaps 10 approaching FAF
            if can_flaps and est.ias_kt < 98.0 and abs(along_faf_m) < 4000.0:
                actuators.flaps_detent_deg = max(actuators.flaps_detent_deg, 10)
            target_alt = self._faf_fix.min_alt_msl_ft
            cmd_ias = 75.0 if est.flaps_deg > 12.0 else 80.0
            self.tecs.step(
                est=est,
                actuators=actuators,
                dt=dt,
                target_ias_kt=cmd_ias,
                target_alt_ft=target_alt,
                min_vs_fpm=-550.0,
                max_vs_fpm=450.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=8.5,
            )
            # Capture LPV glidepath early if established on course approaching FAF
            if (
                self.active_mode == ApproachType.RNAV_LPV.value
                and gp_valid
                and abs(cdi_dots) <= 2.2
                and gp_dots <= 0.35
                and along_map_m >= -13500.0
            ):
                self.lpv_gp_captured = True
                self._subphase = "FINAL_APPROACH"
                self._faf_passed = True
        else:
            # FINAL_APPROACH: LPV precision glidepath vs LNAV / VOR_DME stepdown to MDA
            active_fix_name = (
                self._stepdowns[0].name if (self._stepdowns and not step_passed) else self._map_fix.name
            )
            if can_flaps:
                if abs(along_map_m) < 5500.0 and est.ias_kt < 78.0:
                    actuators.flaps_detent_deg = max(actuators.flaps_detent_deg, min(20, max_flaps))
                elif est.ias_kt < 98.0:
                    actuators.flaps_detent_deg = max(actuators.flaps_detent_deg, min(10, max_flaps))
                if est.ias_kt > 82.5 and actuators.flaps_detent_deg > 10:
                    actuators.flaps_detent_deg = 10

            no_flap = (not can_flaps) and est.flaps_deg < 5.0
            cmd_ias = (72.0 if no_flap else 68.0) if abs(along_map_m) < 5500.0 else (78.0 if no_flap else 74.0)
            cmd_ias += min(6.0, 0.5 * max(0.0, w_cross_kt - 5.0))
            if est.flaps_deg > 12.0:
                cmd_ias = min(cmd_ias, 75.0)

            use_lpv_gp = (
                self.active_mode == ApproachType.RNAV_LPV.value
                and est.gps_waas_lpv_valid
                and proc.da_msl_ft is not None
                and gp_valid
            )
            if use_lpv_gp and not self.lpv_gp_captured and gp_dots <= 0.45:
                self.lpv_gp_captured = True

            if use_lpv_gp and self.lpv_gp_captured:
                da_ft = proc.da_msl_ft or (self.thr.elevation_ft + 250.0)
                vg_fpm = max(2600.0, est.groundspeed_mps * FT_PER_M * 60.0)
                nom_vs = -vg_fpm * math.tan(math.radians(proc.glidepath_deg))
                gp_corr = max(-280.0, min(280.0, 135.0 * gp_dots))
                vs_cmd = max(-720.0, min(180.0, nom_vs + gp_corr))
                self.tecs.step(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_ias_kt=cmd_ias,
                    target_vs_fpm=vs_cmd,
                    min_vs_fpm=-720.0,
                    max_vs_fpm=200.0,
                    min_pitch_deg=-6.5,
                    max_pitch_deg=8.5,
                )
                # Decision Altitude (DA) visual acquisition vs Missed Approach decision
                if est.runway_in_sight and along_m >= -1850.0 and est.alt_msl_ft <= da_ft + 260.0:
                    self._enter_final_landing()
                elif (est.alt_msl_ft <= da_ft + 30.0 or at_map) and (not est.runway_in_sight):
                    self._begin_missed_approach()
            else:
                # Non-precision LNAV or VOR/DME: enforce STEPDOWN altitude floor, then descend & level at MDA
                mda_ft = proc.mda_msl_ft or (self.thr.elevation_ft + 450.0)
                if self._stepdowns and not step_passed:
                    target_alt = self._stepdowns[0].min_alt_msl_ft
                else:
                    target_alt = mda_ft
                self.tecs.step(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_ias_kt=cmd_ias,
                    target_alt_ft=target_alt,
                    min_vs_fpm=-620.0,
                    max_vs_fpm=350.0,
                    min_pitch_deg=-6.5,
                    max_pitch_deg=8.5,
                )
                # Visual Descent Point (VDP) / MAP decision
                vdp_m = max(
                    1350.0,
                    ((mda_ft - self.thr.elevation_ft) * M_PER_FT)
                    / math.tan(math.radians(proc.glidepath_deg)),
                )
                dist_thr_m = distance_m(ac_lat, ac_lon, self.thr.lat_deg, self.thr.lon_deg)
                near_vdp = (
                    (along_m >= -(vdp_m + 850.0) and along_m <= -250.0)
                    or (is_vor and step_passed and dist_thr_m <= vdp_m + 900.0)
                )
                if est.runway_in_sight and step_passed and near_vdp and est.alt_msl_ft <= mda_ft + 280.0:
                    self._enter_final_landing()
                elif at_map and (not est.runway_in_sight):
                    self._begin_missed_approach()

        return IfrProcedureStatus(
            subphase=self._subphase,
            active_mode=self.active_mode,
            active_fix=active_fix_name,
            nav_cdi_source=nav_cdi_source,
            cdi_dots=cdi_dots,
            gp_dots=gp_dots,
            gp_valid=gp_valid,
            downgraded_to_lnav=self.downgraded_to_lnav,
            missed_approach_triggered=self.missed_approach_triggered,
            missed_hold_complete=self.missed_hold_complete,
            holding_active=False,
            holding_fix="",
            holding_entry_type="",
            exit_ready=False,
        )
