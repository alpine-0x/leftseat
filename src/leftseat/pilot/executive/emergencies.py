"""Phase 4 "GA Accident-Killer" Emergency Behavior Trees & Fault Supervisors.

ZERO-CHEAT INVARIANT: Imports ONLY `leftseat.core` and `leftseat.pilot`.
Implements:
- `EngineRestartChecklistNode`: POH In-Flight Engine Restart Checklist (Fuel BOTH,
  Mixture RICH, Carb Heat ON, Primer IN/LOCKED, Mags BOTH / Starter crank w/ avionics OFF)
- `EngineOutEmergencyNode`: 2 Hz Glide-Footprint & EFATO Solver + parallel restart BT
  + Dead-Stick Slip/Flap Energy Management + POH Off-Field Securing Checklist
- `WeatherDiversionAndIlsNode`: VFR-into-IMC escape & terrain-cleared ILS diversion
  (e.g. KPAO -> KHAF coastal fog -> KSJC ILS 30L) + full/partial-panel ILS autoland
- `AlternatorFailureSupervisor`: Low-volts / ammeter detection, 1-shot ALT master reset,
  and continuous non-essential electrical load-shedding mask
- `AirborneCarbIceSupervisor`: Continuous zero-cheat in-flight carburetor icing detection
  & automatic carb-heat clearing across Climb, Cruise, Pattern, and Diversion
"""

from __future__ import annotations

import math

from leftseat.core.airport import Airport
from leftseat.core.bus import CockpitActuatorBus, FuelSelector, MagnetoPosition
from leftseat.core.geo import bearing_deg, distance_m, heading_diff_deg, wrap_360
from leftseat.core.radio import RadioIntent
from leftseat.core.terrain import TerrainGrid
from leftseat.pilot.control.glide import DeadStickGlideController
from leftseat.pilot.control.ils import IlsApproachController
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState, StateEstimator
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import BTNode, Status
from leftseat.pilot.planner import (
    DiversionPlan,
    GlideCandidate,
    GlideFootprintSolver,
)
from leftseat.pilot.radio import RadioClient


class EngineRestartChecklistNode(BTNode):
    """POH C172P In-Flight Engine Restart Checklist (runs in parallel with best-glide control)."""

    def __init__(self, name: str = "EngineRestartChecklist") -> None:
        super().__init__(name)
        self._stage = "INIT"  # INIT -> WINDMILL_WAIT -> CRANK -> VERIFY
        self._t0: float | None = None
        self._ok_s = 0.0

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        act = bb.actuators
        sen = bb.sensors

        if self._stage == "INIT":
            self._t0 = now
            self._ok_s = 0.0
            bb.engine_restart_attempted = True
            act.fuel_selector = FuelSelector.BOTH
            act.mixture = 1.0
            act.carb_heat = True
            act.primer_locked = True
            act.magneto_switch = MagnetoPosition.BOTH
            act.throttle = 0.30
            bb.log_event("ENGINE_RESTART_CHECKLIST_STARTED")
            self._stage = "WINDMILL_WAIT"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        assert self._t0 is not None
        elapsed = now - self._t0

        # Check early if engine already relit cleanly!
        if sen.engine_audible_firing and sen.tach_rpm >= 950.0:
            self._ok_s += bb.dt
            if self._ok_s >= 1.2:
                act.magneto_switch = MagnetoPosition.BOTH
                act.avionics_master = True
                bb.engine_restarted = True
                bb.log_event("ENGINE_RESTART_SUCCESS")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
        else:
            self._ok_s = 0.0

        if self._stage == "WINDMILL_WAIT":
            act.fuel_selector = FuelSelector.BOTH
            act.mixture = 1.0
            act.carb_heat = True
            act.primer_locked = True
            act.magneto_switch = MagnetoPosition.BOTH
            act.throttle = 0.30
            # Wait up to 2.2 s for carb-ice melt / fuel bowl refill / windmilling relight
            if elapsed >= 2.2:
                if sen.tach_rpm < 480.0 and act.master_bat:
                    # POH safety invariant: turn avionics OFF before engaging starter!
                    act.avionics_master = False
                    act.magneto_switch = MagnetoPosition.START
                    act.throttle = 0.25
                    self._t0 = now
                    self._stage = "CRANK"
                    bb.log_event("ENGINE_RESTART_STARTER_ENGAGED")
                else:
                    self._t0 = now
                    self._stage = "VERIFY"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "CRANK":
            act.avionics_master = False
            act.fuel_selector = FuelSelector.BOTH
            act.mixture = 1.0
            act.carb_heat = True
            act.primer_locked = True
            act.throttle = 0.25
            act.magneto_switch = MagnetoPosition.START
            if sen.tach_rpm >= 520.0 or elapsed >= 3.0:
                act.magneto_switch = MagnetoPosition.BOTH
                act.avionics_master = True
                self._t0 = now
                self._stage = "VERIFY"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # VERIFY after restart attempt (2.0 s window for engine to catch & sustain)
        act.magneto_switch = MagnetoPosition.BOTH
        act.avionics_master = True
        act.throttle = 0.35
        if elapsed >= 2.0:
            if sen.engine_audible_firing and sen.tach_rpm >= 950.0:
                bb.engine_restarted = True
                bb.log_event("ENGINE_RESTART_SUCCESS")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            act.throttle = 0.0
            bb.log_event("ENGINE_RESTART_FAILED_COMMITTING_DEAD_STICK")
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._t0 = None
        self._ok_s = 0.0


class EngineOutEmergencyNode(BTNode):
    """Full Engine-Out Emergency Executive: 2 Hz Glide Solver, Parallel Restart, Dead-Stick Landing."""

    def __init__(
        self,
        name: str,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        glide_solver: GlideFootprintSolver,
        airports: dict[str, Airport],
        radio: RadioClient | None = None,
        use_atc: bool = False,
    ) -> None:
        super().__init__(name)
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.glide_solver = glide_solver
        self.airports = airports
        self.radio = radio
        self.use_atc = use_atc

        self._initialized = False
        self._efato_mode = False
        self._glide_ctrl: DeadStickGlideController | None = None
        self._restart_node = EngineRestartChecklistNode()
        self._restart_done = False
        self._committed_target: GlideCandidate | None = None
        self._securing_flaps_done = False
        self._securing_fuel_mags_done = False
        self._securing_master_done = False
        self._mayday_sent = False
        self._recovered_via_restart = False

    @property
    def recovered_via_restart(self) -> bool:
        """True if the most recent completed engine-out episode ended via in-flight restart."""
        return self._recovered_via_restart

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        act = bb.actuators

        if not self._initialized:
            self._initialized = True
            self._recovered_via_restart = False
            self._restart_node.reset()
            self._restart_done = False
            self._securing_flaps_done = False
            self._securing_fuel_mags_done = False
            self._securing_master_done = False
            self._mayday_sent = False

            init_agl = (
                est.wheel_agl_ft
                if est.radar_alt_valid
                else max(0.0, est.alt_msl_ft - self.estimator.airport.elevation_ft)
            )
            self._efato_mode = init_agl < GlideFootprintSolver.EFATO_LOW_AGL_FT
            self._glide_ctrl = DeadStickGlideController(
                tecs=self.tecs,
                lateral=self.lateral,
                initial_agl_ft=init_agl,
                wet_runway=bb.wet_runway_active,
            )
            bb.engine_failure_detected = True
            bb.efato_triggered = self._efato_mode
            bb.phase = "EFATOForcedLanding" if self._efato_mode else "EngineOutGlide"
            bb.active_checklist = "EFATOEmergency" if self._efato_mode else "EngineOutEmergency"
            bb.log_event("EFATO_ENGINE_FAILURE_DETECTED" if self._efato_mode else "ENGINE_OUT_GLIDE_INITIATED")

            # Immediate forced glide-footprint solve on entry
            sol = self.glide_solver.maybe_update(
                sim_time_s=est.sim_time_s,
                lat_deg=est.lat_deg,
                lon_deg=est.lon_deg,
                alt_msl_ft=est.alt_msl_ft,
                heading_true_deg=est.heading_true_deg,
                wind_east_mps=est.wind_east_mps,
                wind_north_mps=est.wind_north_mps,
                oat_c=est.oat_c,
                flaps_deg=est.flaps_deg,
                force=True,
                prop_windmilling=est.prop_windmilling,
                weight_scale_factor=est.weight_scale_factor,
                airframe_icing_suspected=est.airframe_icing_suspected,
            )
            self._committed_target = sol.best_candidate
            bb.emergency_landing_site_id = sol.best_candidate.site_id
            bb.glide_footprint_ring = sol.footprint_ring_latlon
            if sol.best_candidate.site_type == "WATER_DITCHING":
                bb.water_ditching_active = True
                bb.phase = "WaterDitching"
                bb.active_checklist = "WaterDitchingEmergency"
            if self._efato_mode and not sol.turnback_viable:
                bb.efato_turnback_rejected = True
                bb.log_event(f"EFATO_TURNBACK_REJECTED_MARGIN_{sol.turnback_margin_ft:+.0f}FT")
            bb.log_event(f"GLIDE_TARGET_SELECTED_{sol.best_candidate.site_id}")

            # Switch estimator reference to target airport if gliding to a paved runway
            if sol.best_candidate.airport_icao and sol.best_candidate.airport_icao in self.airports:
                self.estimator.set_reference_airport(self.airports[sol.best_candidate.airport_icao])

            if self.use_atc and self.radio is not None and not self._mayday_sent and act.avionics_master:
                self._mayday_sent = True
                ref_ap = self.estimator.airport
                fac = "TOWER" if ref_ap.frequencies.towered else "CTAF"
                water_body = "lake" if sol.best_candidate.elevation_ft > 100.0 else "ocean"
                mayday_msg = (
                    f"Mayday, Mayday, Mayday, {self.radio.callsign} engine failure over {water_body}, "
                    f"executing emergency water ditching into wind."
                    if sol.best_candidate.site_type == "WATER_DITCHING"
                    else f"Mayday, Mayday, Mayday, {self.radio.callsign} engine failure, gliding to {sol.best_candidate.name}."
                )
                self.radio.transmit(
                    act,
                    est.sim_time_s,
                    ref_ap,
                    fac,
                    RadioIntent.CTAF_ADVISORY,
                    runway_id=sol.best_candidate.runway_end_id or "",
                    phraseology=mayday_msg,
                    min_repeat_s=30.0,
                )

        assert self._glide_ctrl is not None
        assert self._committed_target is not None

        # Continuous 2 Hz glide-footprint update while above 280 ft AGL (and avionics valid)
        h_above_tgt_ft = max(0.0, est.alt_msl_ft - self._committed_target.elevation_ft)
        if est.radar_alt_valid and est.wheel_agl_ft < 250.0:
            h_above_tgt_ft = est.wheel_agl_ft

        if (
            h_above_tgt_ft > 300.0
            and (not self._efato_mode)
            and (not self._glide_ctrl.orbiting)
            and est.valid_position
            and not self._securing_fuel_mags_done
        ):
            sol = self.glide_solver.maybe_update(
                sim_time_s=est.sim_time_s,
                lat_deg=est.lat_deg,
                lon_deg=est.lon_deg,
                alt_msl_ft=est.alt_msl_ft,
                heading_true_deg=est.heading_true_deg,
                wind_east_mps=est.wind_east_mps,
                wind_north_mps=est.wind_north_mps,
                oat_c=est.oat_c,
                flaps_deg=est.flaps_deg,
                force=False,
                prop_windmilling=est.prop_windmilling,
                weight_scale_factor=est.weight_scale_factor,
                airframe_icing_suspected=est.airframe_icing_suspected,
            )
            bb.glide_footprint_ring = sol.footprint_ring_latlon
            # Keep committed paved runway/field while clearly within reach; only switch if
            # current site becomes unreachable or a substantially better runway opens up.
            cur_still_ok = False
            for cand in sol.candidates:
                if cand.site_id == self._committed_target.site_id:
                    self._committed_target = cand
                    cur_still_ok = cand.reachable and cand.height_margin_ft >= 20.0
                    break
            # Also keep a committed RUNWAY or EMERGENCY_FIELD while on approach or over the field itself
            if (not cur_still_ok) and self._committed_target.site_type in ("RUNWAY", "EMERGENCY_FIELD"):
                d_cur_m = distance_m(est.lat_deg, est.lon_deg, self._committed_target.lat_deg, self._committed_target.lon_deg)
                rwy_len_m = self._committed_target.length_ft * 0.3048
                if d_cur_m < max(4000.0, rwy_len_m + 1200.0) and h_above_tgt_ft > 150.0:
                    cur_still_ok = True
            should_switch = not cur_still_ok
            if cur_still_ok and self._committed_target.site_type == "EMERGENCY_FIELD":
                # Lock EMERGENCY_FIELD just like RUNWAY; only switch if a reachable RUNWAY opens up clearly higher
                should_switch = (
                    sol.best_candidate.site_type == "RUNWAY"
                    and sol.best_candidate.reachable
                    and sol.best_candidate.score > self._committed_target.score + 120.0
                )
            elif cur_still_ok and self._committed_target.site_type != "RUNWAY":
                should_switch = sol.best_candidate.score > self._committed_target.score + 260.0
            if should_switch:
                self._committed_target = sol.best_candidate
                bb.emergency_landing_site_id = sol.best_candidate.site_id
                if sol.best_candidate.site_type == "WATER_DITCHING":
                    bb.water_ditching_active = True
                    bb.phase = "WaterDitching"
                    bb.active_checklist = "WaterDitchingEmergency"
                else:
                    bb.water_ditching_active = False
                    bb.phase = "EFATOForcedLanding" if self._efato_mode else "EngineOutGlide"
                if sol.best_candidate.airport_icao and sol.best_candidate.airport_icao in self.airports:
                    self.estimator.set_reference_airport(self.airports[sol.best_candidate.airport_icao])
                bb.log_event(f"GLIDE_TARGET_UPDATED_{sol.best_candidate.site_id}")

        target = self._committed_target

        # 1. Execute 60 Hz dead-stick best-glide / slip-flap energy management / flare / rollout
        #    (ALWAYS runs first so airspeed & stall protection are NEVER compromised during checklist!)
        g_st = self._glide_ctrl.step(
            est=est,
            actuators=act,
            dt=bb.dt,
            target=target,
            allow_flaps=(not self._securing_master_done) and (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0),
        )
        bb.forward_slip_used = bb.forward_slip_used or self._glide_ctrl.forward_slip_used

        # 2. Parallel POH Engine Restart Checklist while above 160 ft AGL
        if (not self._restart_done) and (not g_st.touchdown_detected) and h_above_tgt_ft > 160.0:
            rst = self._restart_node.tick(bb)
            if rst == Status.SUCCESS:
                self._restart_done = True
                bb.log_event("ENGINE_RESTART_RECOVERY_COMPLETE")
                self.reset()
                self._recovered_via_restart = True
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            if rst == Status.FAILURE:
                self._restart_done = True
        elif (not self._restart_done) and h_above_tgt_ft <= 160.0:
            # Too low to troubleshoot: abort starter cranking cleanly & focus 100% on landing!
            self._restart_done = True
            act.magneto_switch = MagnetoPosition.BOTH
            act.avionics_master = True
            self._restart_node.reset()

        # 3. POH Forced-Landing Securing Checklist (Mixture ICO, Fuel OFF, Mags OFF, Flaps 30, Master OFF)
        is_off_field = target.site_type != "RUNWAY"
        if is_off_field:
            if (
                (not self._securing_flaps_done)
                and h_above_tgt_ft <= 165.0
                and est.ias_kt < 82.0
                and (not est.flaps_inoperable)
                and est.bus_voltage_v >= 16.0
            ):
                self._securing_flaps_done = True
                act.flaps_detent_deg = 30
                bb.log_event("FORCED_LANDING_FLAPS_30")

            if (not self._securing_fuel_mags_done) and h_above_tgt_ft <= 95.0:
                self._securing_fuel_mags_done = True
                act.throttle = 0.0
                act.mixture = 0.0
                act.fuel_selector = FuelSelector.OFF
                act.magneto_switch = MagnetoPosition.OFF
                bb.log_event("FORCED_LANDING_FUEL_MAGS_SECURED")

            # Cut Master BAT/ALT just before touchdown once flaps reached >= 25 deg (or on touchdown)
            flaps_ready_or_inop = (est.flaps_deg >= 25.0) or est.flaps_inoperable or (est.bus_voltage_v < 16.0)
            master_off_agl_ft = 4.0 if target.site_type == "WATER_DITCHING" else 3.5
            if (not self._securing_master_done) and (
                (h_above_tgt_ft <= master_off_agl_ft and flaps_ready_or_inop)
                or g_st.touchdown_detected
            ):
                self._securing_master_done = True
                act.mixture = 0.0
                act.fuel_selector = FuelSelector.OFF
                act.magneto_switch = MagnetoPosition.OFF
                act.master_bat = False
                act.master_alt = False
                act.avionics_master = False
                act.landing_light = False
                act.strobe_lights = False
                act.nav_lights = False
                act.beacon_light = False
                act.pitot_heat = False
                bb.log_event("FORCED_LANDING_MASTER_OFF")
        else:
            # Paved runway dead-stick: secure fuel/mags/master cleanly once stopped on the runway
            if g_st.stopped:
                act.throttle = 0.0
                act.mixture = 0.0
                act.fuel_selector = FuelSelector.OFF
                act.magneto_switch = MagnetoPosition.OFF
                act.master_bat = False
                act.master_alt = False
                act.avionics_master = False
                act.landing_light = False
                act.strobe_lights = False
                act.nav_lights = False
                act.beacon_light = False
                act.pitot_heat = False
                bb.log_event("DEAD_STICK_RUNWAY_SECURED")

        if g_st.stopped:
            if target.site_type == "WATER_DITCHING":
                bb.outcome = "WATER_DITCHING_SAFE"
                bb.flight_completed = True
                bb.log_event("WATER_DITCHING_TOUCHDOWN_SAFE")
            else:
                bb.outcome = "EFATO_LANDING_SAFE" if self._efato_mode else "DEAD_STICK_LANDING_SAFE"
                bb.flight_completed = True
                bb.log_event(f"EMERGENCY_STOPPED_SAFE_{target.site_id}")
            self.reset()
            self._recovered_via_restart = False
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._initialized = False
        self._efato_mode = False
        self._glide_ctrl = None
        self._restart_node.reset()
        self._restart_done = False
        self._committed_target = None
        self._securing_flaps_done = False
        self._securing_fuel_mags_done = False
        self._securing_master_done = False
        self._mayday_sent = False
        self._recovered_via_restart = False


class WeatherDiversionAndIlsNode(BTNode):
    """Terrain-cleared VFR-into-IMC Weather Diversion & Full/Partial-Panel ILS Autoland."""

    def __init__(
        self,
        name: str,
        diversion: DiversionPlan,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        terrain: TerrainGrid | None = None,
        radio: RadioClient | None = None,
        use_atc: bool = False,
        stop_after_landing: bool = True,
    ) -> None:
        super().__init__(name)
        self.diversion = diversion
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.terrain = terrain
        self.radio = radio
        self.use_atc = use_atc
        self.stop_after_landing = stop_after_landing

        self._initialized = False
        self._ils_ctrl: IlsApproachController | None = None
        self._approach_called = False
        self._final_called = False
        self._altimeter_synced = False
        self._stop_s = 0.0
        self._dg_sync_t = -1000.0
        self._level_unaccel_s = 0.0

    def tick(self, bb: PilotBlackboard) -> Status:
        ap = self.diversion.alternate_airport
        rwy_id = self.diversion.runway_end_id
        ils = self.diversion.ils

        if not self._initialized:
            self._initialized = True
            self._approach_called = False
            self._final_called = False
            self._altimeter_synced = False
            self._stop_s = 0.0

            self.estimator.set_reference_airport(ap)
            bb.phase = "WeatherDiversion"
            bb.active_checklist = "WeatherDiversionILS"
            bb.weather_diversion_active = True
            bb.diversion_airport_icao = ap.icao
            bb.diversion_runway_id = rwy_id
            bb.ils_approach_active = ils is not None
            bb.log_event(f"DIVERTING_TO_{ap.icao}_RWY_{rwy_id}" + ("_ILS" if ils else ""))

            if ils is not None:
                bb.actuators.nav_freq_mhz = ils.freq_mhz
                bb.actuators.obs_deg = ils.course_mag_deg
            self._ils_ctrl = IlsApproachController(
                airport=ap,
                runway_end_id=rwy_id,
                ils=ils,
                tecs=self.tecs,
                lateral=self.lateral,
                iaf_lat_deg=self.diversion.iaf_lat_deg,
                iaf_lon_deg=self.diversion.iaf_lon_deg,
                iaf_alt_msl_ft=self.diversion.iaf_alt_msl_ft,
                approach_mixture=1.0 if ap.elevation_ft < 3000.0 else bb.takeoff_mixture,
            )

        est = self.estimator.state
        act = bb.actuators

        # Sync alternate airport altimeter setting when FIS-B METAR updates
        if (
            not self._altimeter_synced
            and bb.sensors.fisb_metar is not None
            and bb.sensors.fisb_metar.station_icao.upper() == ap.icao.upper()
        ):
            self._altimeter_synced = True
            act.kollsman_inhg = bb.sensors.fisb_metar.altimeter_inhg
            bb.log_event(f"DIVERSION_ALTIMETER_SET_{act.kollsman_inhg:.2f}")

        # Contact NorCal Approach for ILS clearance when within 25 nm
        dist_ap_m = distance_m(est.lat_deg, est.lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
        if not self._approach_called and self.use_atc and self.radio is not None and dist_ap_m <= 46000.0:
            self._approach_called = True
            fac = "APPROACH" if ap.frequencies.approach_mhz is not None else ("TOWER" if ap.frequencies.towered else "CTAF")
            self.radio.transmit(
                act,
                est.sim_time_s,
                ap,
                fac,
                RadioIntent.REPORT_INBOUND,
                runway_id=rwy_id,
            )
            bb.log_event(f"ATC_DIVERSION_INBOUND_{ap.icao}")

        assert self._ils_ctrl is not None

        # Dynamically enforce terrain clearance along remaining IAF enroute leg (e.g. Santa Cruz ridge!)
        if self._ils_ctrl.subphase == "IAF_ENROUTE" and self.terrain is not None:
            max_terr_ahead = self.terrain.max_elevation_along_segment_ft(
                est.lat_deg,
                est.lon_deg,
                self.diversion.iaf_lat_deg,
                self.diversion.iaf_lon_deg,
                samples=20,
            )
            self._ils_ctrl.iaf_alt_msl_ft = max(
                self.diversion.iaf_alt_msl_ft,
                max_terr_ahead + 1000.0,
            )
        elif self._ils_ctrl.subphase != "IAF_ENROUTE":
            self._ils_ctrl.iaf_alt_msl_ft = self.diversion.iaf_alt_msl_ft

        prev_sub = self._ils_ctrl.subphase
        atc_go_around = bool(
            self.use_atc and self.radio is not None and self.radio.consume_go_around_directive()
        )
        st = self._ils_ctrl.step(
            est=est,
            actuators=act,
            dt=bb.dt,
            adsb_targets=bb.sensors.adsb_targets,
            allow_go_around=False,
            atc_go_around=atc_go_around,
        )
        bb.ils_loc_captured = bb.ils_loc_captured or st.loc_captured
        bb.ils_gs_captured = bb.ils_gs_captured or st.gs_captured

        if st.subphase != prev_sub:
            bb.log_event(f"ILS_STAGE_{st.subphase}")
            if st.subphase == "GO_AROUND":
                bb.go_around_count += 1
                if st.approach_status is not None and st.approach_status.go_around_reason:
                    bb.last_go_around_reason = st.approach_status.go_around_reason
                    if st.approach_status.go_around_reason == "WIND_SHEAR_ESCAPE":
                        bb.wind_shear_escape_triggered = True
            if st.subphase == "ILS_TRACK" and not self._final_called and self.use_atc and self.radio is not None:
                self._final_called = True
                if ap.frequencies.towered:
                    self.radio.transmit(
                        act,
                        est.sim_time_s,
                        ap,
                        "TOWER",
                        RadioIntent.REPORT_FINAL,
                        runway_id=rwy_id,
                    )

        if st.exit_ready:
            if self.stop_after_landing:
                act.throttle = 0.0
                act.aileron = 0.0
                act.elevator = 0.05
                # Maintain runway centerline steering while braking to a crisp stop!
                _, thr, _ = ap.get_runway_by_end(rwy_id)
                hdg_err = heading_diff_deg(thr.heading_true_deg, est.heading_true_deg)
                act.rudder = max(-0.65, min(0.65, 0.08 * hdg_err - 0.025 * est.yaw_rate_dps))
                act.left_brake = 0.70
                act.right_brake = 0.70
                if est.groundspeed_kt <= 1.0:
                    self._stop_s += bb.dt
                    if self._stop_s >= 1.0:
                        act.parking_brake = True
                        act.left_brake = 0.0
                        act.right_brake = 0.0
                        act.rudder = 0.0
                        bb.outcome = "DIVERSION_LANDING_SAFE"
                        bb.flight_completed = True
                        bb.log_event(f"DIVERSION_COMPLETE_{ap.icao}_RWY_{rwy_id}")
                        self.reset()
                        self.last_status = Status.SUCCESS
                        return Status.SUCCESS
                self.last_status = Status.RUNNING
                return Status.RUNNING
            bb.log_event(f"DIVERSION_TOUCHDOWN_EXIT_READY_{ap.icao}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        # Periodic POH wings-level DG-to-compass sync during long diversion/ILS intercept
        if (not est.partial_panel_active) and (not est.weight_on_wheels) and self._ils_ctrl.subphase in ("IAF_ENROUTE", "LOC_CAPTURE", "ILS_TRACK"):
            steady = (
                abs(est.roll_deg) < 2.0
                and abs(est.yaw_rate_dps) < 1.0
                and abs(est.ias_dot_mps2) < 0.20
                and abs(est.vsi_fpm) < 200.0
            )
            if steady:
                self._level_unaccel_s += bb.dt
            else:
                self._level_unaccel_s = max(0.0, self._level_unaccel_s - 2.0 * bb.dt)
            if self._level_unaccel_s >= 2.5 and (est.sim_time_s - self._dg_sync_t) >= 120.0:
                if abs(heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)) <= 7.0:
                    act.dg_sync_heading_deg = est.mag_compass_avg_deg
                    self._dg_sync_t = est.sim_time_s
                    bb.log_event("DIVERSION_DG_SYNCED")
                else:
                    act.dg_sync_heading_deg = None
            else:
                act.dg_sync_heading_deg = None
        else:
            act.dg_sync_heading_deg = None

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._initialized = False
        self._ils_ctrl = None
        self._approach_called = False
        self._final_called = False
        self._altimeter_synced = False
        self._stop_s = 0.0
        self._dg_sync_t = -1000.0
        self._level_unaccel_s = 0.0


class AlternatorFailureSupervisor:
    """Zero-cheat POH Alternator Failure & Over-Voltage Reset + Electrical Load-Shedding Supervisor."""

    LOW_VOLTS_V = 25.0
    DETECT_S = 1.5

    def __init__(self) -> None:
        self._stage = "NORMAL"  # NORMAL -> RESET_OFF -> RESET_ON -> LOAD_SHED
        self._fault_s = 0.0
        self._stage_t0 = 0.0
        self._reset_attempted = False

    def reset(self) -> None:
        self._stage = "NORMAL"
        self._fault_s = 0.0
        self._stage_t0 = 0.0
        self._reset_attempted = False

    @property
    def load_shed_active(self) -> bool:
        return self._stage == "LOAD_SHED"

    def update(self, est: EstimatedState, bb: PilotBlackboard) -> bool:
        """Monitor 28V bus & execute POH ALT reset + load shedding. Returns True when load-shedding."""
        act = bb.actuators
        now = est.sim_time_s

        # Only active when master BAT is on and engine is running at airborne/flight RPM
        if (not act.master_bat) or est.weight_on_wheels or (not est.engine_audible_firing) or est.rpm < 1000.0:
            if self._stage == "LOAD_SHED":
                self._apply_load_shed_mask(est, act)
                return True
            self._fault_s = 0.0
            return False

        discharging = est.low_volts_annunciator or (
            est.bus_voltage_v < self.LOW_VOLTS_V and est.ammeter_a < -1.0
        )

        if self._stage == "NORMAL":
            if discharging:
                self._fault_s += bb.dt
                if self._fault_s >= self.DETECT_S:
                    bb.alternator_failed_detected = True
                    if not self._reset_attempted:
                        self._reset_attempted = True
                        self._stage = "RESET_OFF"
                        self._stage_t0 = now
                        act.master_alt = False
                        bb.log_event("ALTERNATOR_LOW_VOLTS_RESET_ATTEMPT")
                    else:
                        self._stage = "LOAD_SHED"
                        bb.electrical_load_shed_active = True
                        bb.log_event("ALTERNATOR_FAILED_LOAD_SHED_ACTIVE")
            else:
                self._fault_s = max(0.0, self._fault_s - 2.0 * bb.dt)
            return False

        if self._stage == "RESET_OFF":
            act.master_alt = False
            if now - self._stage_t0 >= 1.0:
                act.master_alt = True
                self._stage = "RESET_ON"
                self._stage_t0 = now
            return False

        if self._stage == "RESET_ON":
            act.master_alt = True
            if now - self._stage_t0 >= 2.0:
                if (not discharging) and est.bus_voltage_v >= 26.5 and est.ammeter_a >= -0.5:
                    self._stage = "NORMAL"
                    self._fault_s = 0.0
                    bb.log_event("ALTERNATOR_RESET_RECOVERED")
                    return False
                self._stage = "LOAD_SHED"
                bb.electrical_load_shed_active = True
                bb.log_event("ALTERNATOR_FAILED_LOAD_SHED_ACTIVE")
                self._apply_load_shed_mask(est, act)
                return True
            return False

        # LOAD_SHED: isolate failed alternator & shed all non-essential electrical loads
        self._apply_load_shed_mask(est, act)
        return True

    @staticmethod
    def _apply_load_shed_mask(est: EstimatedState, act: CockpitActuatorBus) -> None:
        act.master_alt = False
        act.landing_light = False
        act.taxi_light = False
        act.nav_lights = False
        act.strobe_lights = False
        act.beacon_light = False
        # Preserve battery by shedding 10 A pitot heat unless pitot is actively blocked
        if not est.pitot_blocked:
            act.pitot_heat = False


class AirborneCarbIceSupervisor:
    """Zero-cheat airborne carburetor icing detector & automatic carb-heat clearer."""

    def __init__(self) -> None:
        self._suspect_s = 0.0
        self._heat_timer_s = 0.0
        self._cooldown_s = 0.0
        self._active = False

    def reset(self) -> None:
        self._suspect_s = 0.0
        self._heat_timer_s = 0.0
        self._cooldown_s = 0.0
        self._active = False

    @property
    def active(self) -> bool:
        return self._active

    def update(self, est: EstimatedState, bb: PilotBlackboard) -> bool:
        """Detect in-flight carb ice from RPM sag / roughness and apply carb heat until clear."""
        act = bb.actuators
        dt = bb.dt

        if (
            est.weight_on_wheels
            or (not est.engine_audible_firing)
            or est.wheel_agl_ft < 220.0
            or bb.engine_failure_detected
        ):
            self._suspect_s = 0.0
            self._active = False
            return False

        if self._active:
            act.carb_heat = True
            self._heat_timer_s = max(0.0, self._heat_timer_s - dt)
            # Extend clearing slightly if engine is still rough from melting ice
            if est.engine_roughness_g > 0.10 and self._heat_timer_s < 4.0:
                self._heat_timer_s = 4.0
            if self._heat_timer_s <= 0.0:
                self._active = False
                self._cooldown_s = 12.0
                act.carb_heat = False
                bb.log_event("INFLIGHT_CARB_ICE_CLEARED_HEAT_OFF")
            return self._active

        if self._cooldown_s > 0.0:
            self._cooldown_s = max(0.0, self._cooldown_s - dt)
            return False

        # Observable cockpit carb-ice cues in cool/moist air (< 25 C):
        # 1) High throttle with abnormally sagging RPM (venturi throat constricted)
        # 2) Unexplained moderate engine roughness + power loss
        if est.oat_c < 25.0 and est.ias_kt > 62.0 and not act.carb_heat:
            rpm_sag = (
                (act.throttle >= 0.80 and est.rpm < 2110.0)
                or (act.throttle >= 0.90 and est.rpm < 2190.0)
                or (act.throttle >= 0.60 and est.rpm < 1850.0 and est.engine_roughness_g >= 0.08)
                or (est.engine_roughness_g >= 0.15 and est.rpm < 2250.0)
            )
            if rpm_sag:
                self._suspect_s += dt
                if self._suspect_s >= 1.8:
                    self._active = True
                    self._suspect_s = 0.0
                    self._heat_timer_s = 24.0
                    act.carb_heat = True
                    bb.inflight_carb_ice_detected = True
                    bb.log_event("INFLIGHT_CARB_ICE_DETECTED_HEAT_ON")
                    return True
            else:
                self._suspect_s = max(0.0, self._suspect_s - 2.0 * dt)
        else:
            self._suspect_s = 0.0

        return False


class FuelBalanceSupervisor:
    """Zero-cheat POH wing-tank fuel management (active LEFT/RIGHT balancing & leak isolation).

    Reads ONLY cockpit fuel quantity gauges (`est.fuel_left_gal`, `est.fuel_right_gal`):
    - Balances heavy tank when `|L - R| >= 2.5 gal`, restoring `BOTH` at `<= 0.8 gal`.
    - Always restores `BOTH` before takeoff / approach / landing (`< 600 ft AGL`), UNLESS
      one tank is critically low (`< 1.5 gal`) while the opposite tank has `>= 2.5 gal`
      (in which case isolates the healthy tank to prevent fuel-port unporting / starvation).
    """

    START_IMBALANCE_GAL = 2.5
    STOP_IMBALANCE_GAL = 0.8
    CRITICAL_LOW_GAL = 1.5

    def __init__(self) -> None:
        self._active_side: FuelSelector = FuelSelector.BOTH
        self._isolated_leak: bool = False

    def reset(self) -> None:
        self._active_side = FuelSelector.BOTH
        self._isolated_leak = False

    @property
    def active(self) -> bool:
        return self._active_side != FuelSelector.BOTH

    def update(self, est: EstimatedState, bb: PilotBlackboard) -> bool:
        act = bb.actuators
        if (
            est.weight_on_wheels
            or (not est.engine_audible_firing)
            or (not est.avionics_powered)
            or bb.engine_failure_detected
            or act.fuel_selector == FuelSelector.OFF
        ):
            bb.fuel_balance_active = False
            return False

        fl = est.fuel_left_gal
        fr = est.fuel_right_gal
        diff = fl - fr  # >0 => LEFT heavier, <0 => RIGHT heavier

        # Do not override a manually mis-selected tank or switch off BOTH right after an engine restart
        if act.fuel_selector != self._active_side or bb.engine_restarted:
            bb.fuel_balance_active = False
            return False

        # Single-tank isolation when one tank is critically low (< 1.5 gal, e.g. wing fuel leak)
        # while the opposite tank is healthy (>= 2.5 gal): isolate healthy tank even below 600 ft AGL
        # so uncoordinated slips cannot unport/starve fuel from the dry side.
        if fl < self.CRITICAL_LOW_GAL and fr >= self.START_IMBALANCE_GAL:
            if self._active_side != FuelSelector.RIGHT or not self._isolated_leak:
                self._active_side = FuelSelector.RIGHT
                self._isolated_leak = True
                bb.log_event("FUEL_LEAK_ISOLATED_RIGHT")
            act.fuel_selector = FuelSelector.RIGHT
            bb.fuel_balance_active = True
            return True
        if fr < self.CRITICAL_LOW_GAL and fl >= self.START_IMBALANCE_GAL:
            if self._active_side != FuelSelector.LEFT or not self._isolated_leak:
                self._active_side = FuelSelector.LEFT
                self._isolated_leak = True
                bb.log_event("FUEL_LEAK_ISOLATED_LEFT")
            act.fuel_selector = FuelSelector.LEFT
            bb.fuel_balance_active = True
            return True
        if min(fl, fr) < self.CRITICAL_LOW_GAL:
            # Both tanks critically low -> BOTH to extract every remaining drop
            if self._active_side != FuelSelector.BOTH:
                self._active_side = FuelSelector.BOTH
                bb.log_event("FUEL_BALANCE_RESTORED_BOTH_LOW_FUEL")
            self._isolated_leak = False
            act.fuel_selector = FuelSelector.BOTH
            bb.fuel_balance_active = False
            return False

        self._isolated_leak = False

        # POH Takeoff / Approach / Landing safety: return selector to BOTH below 600 ft AGL or in pattern/approach
        critical_phase = bb.phase in (
            "TakeoffRoll",
            "ApproachAndLanding",
            "PatternAndLanding",
            "GoAround",
            "IlsApproach",
            "InstrumentApproach",
        ) or (est.radar_alt_valid and est.wheel_agl_ft < 600.0)
        if critical_phase:
            if self._active_side != FuelSelector.BOTH:
                self._active_side = FuelSelector.BOTH
                bb.log_event("FUEL_BALANCE_RESTORED_BOTH_FOR_APPROACH")
            act.fuel_selector = FuelSelector.BOTH
            bb.fuel_balance_active = False
            return False

        # Active cruise/climb tank balancing with hysteresis
        if self._active_side == FuelSelector.BOTH:
            if diff >= self.START_IMBALANCE_GAL:
                self._active_side = FuelSelector.LEFT
                bb.log_event("FUEL_BALANCE_SELECTED_LEFT")
            elif diff <= -self.START_IMBALANCE_GAL:
                self._active_side = FuelSelector.RIGHT
                bb.log_event("FUEL_BALANCE_SELECTED_RIGHT")
        else:
            if abs(diff) <= self.STOP_IMBALANCE_GAL:
                self._active_side = FuelSelector.BOTH
                bb.log_event("FUEL_BALANCE_RESTORED_BOTH")
            elif self._active_side == FuelSelector.LEFT and diff <= -self.START_IMBALANCE_GAL:
                self._active_side = FuelSelector.RIGHT
                bb.log_event("FUEL_BALANCE_SELECTED_RIGHT")
            elif self._active_side == FuelSelector.RIGHT and diff >= self.START_IMBALANCE_GAL:
                self._active_side = FuelSelector.LEFT
                bb.log_event("FUEL_BALANCE_SELECTED_LEFT")

        act.fuel_selector = self._active_side
        bb.fuel_balance_active = self._active_side != FuelSelector.BOTH
        return bb.fuel_balance_active


class AirframeIcingSupervisor:
    """Zero-cheat structural airframe icing escape supervisor (no hidden ice sensor).

    Responds strictly to `est.airframe_icing_suspected` inferred from cockpit performance
    deficit in `oat_c <= +2.5 C`:
    - Enables `pitot_heat`, restricts flaps `<= 10 deg`, and raises speed margins (`+8..12 kt`).
    - Commands a terrain-safe warm-air descent below the estimated freezing level, or steers
      toward the nearest warm lower-elevation valley airport when mountains block descent.
    """

    def __init__(
        self,
        tecs: TECSController,
        lateral: L1LateralController,
        airports: dict[str, Airport],
        terrain: TerrainGrid | None = None,
    ) -> None:
        self.tecs = tecs
        self.lateral = lateral
        self.airports = airports
        self.terrain = terrain
        self._active = False
        self._warm_target_airport: Airport | None = None
        self._escape_hdg_true_deg: float | None = None
        self._pending_warm_diversion: Airport | None = None

    def reset(self) -> None:
        self._active = False
        self._warm_target_airport = None
        self._escape_hdg_true_deg = None
        self._pending_warm_diversion = None

    def consume_warm_diversion_airport(self) -> Airport | None:
        """Return and clear warm-valley diversion airport when original destination is too high/cold."""
        ap = self._pending_warm_diversion
        self._pending_warm_diversion = None
        return ap

    @property
    def active(self) -> bool:
        return self._active

    @property
    def warm_target_airport(self) -> Airport | None:
        return self._warm_target_airport

    def _select_warm_valley_airport(self, est: EstimatedState, destination: Airport) -> Airport:
        """Select lowest-elevation reachable warm valley airport (prefers destination if already low)."""
        if destination.elevation_ft <= 1200.0:
            return destination
        best_ap = destination
        best_score = -1e12
        for ap in self.airports.values():
            d_m = distance_m(est.lat_deg, est.lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
            if d_m > 140000.0:
                continue
            # Prefer lower elevation (< 1500 ft MSL warm valley) and closer distance
            score = -ap.elevation_ft * 12.0 - d_m * 0.15
            if score > best_score:
                best_score = score
                best_ap = ap
        return best_ap

    def update(
        self,
        est: EstimatedState,
        bb: PilotBlackboard,
        destination: Airport,
    ) -> bool:
        """Evaluate icing state; returns True while actively overriding flight path for warm-air escape."""
        act = bb.actuators
        if est.weight_on_wheels or bb.engine_failure_detected:
            self._active = False
            bb.icing_escape_active = False
            return False

        # Always enforce POH structural icing flap limit (<= 10 deg) and pitot heat whenever suspected
        if est.airframe_icing_suspected:
            bb.airframe_icing_detected = True
            act.pitot_heat = True
            if act.flaps_detent_deg > 10 and (not est.flaps_inoperable):
                act.flaps_detent_deg = 10

        if not self._active:
            if est.airframe_icing_suspected and bb.phase not in (
                "TakeoffRoll",
                "InstrumentApproach",
                "HoldingPattern",
                "MissedApproach",
                "ApproachAndLanding",
                "PatternAndLanding",
                "RolloutAndExit",
                "TaxiToParking",
                "ShutdownAndSecure",
            ):
                self._active = True
                bb.icing_escape_active = True
                self._warm_target_airport = self._select_warm_valley_airport(est, destination)
                bb.log_event("STRUCTURAL_AIRFRAME_ICING_DETECTED")
                bb.log_event(f"AIRFRAME_ICING_WARM_ESCAPE_{self._warm_target_airport.icao}")
            else:
                bb.icing_escape_active = False
                return False

        # Exit active escape override once thawed in warm air (+2.5 C) or near warm destination pattern
        if (not est.airframe_icing_suspected) and est.oat_c >= 2.5:
            self._active = False
            bb.icing_escape_active = False
            tgt_ap_done = self._warm_target_airport or destination
            safe_warm_cap = max(tgt_ap_done.elevation_ft + 1500.0, est.alt_msl_ft + 150.0)
            bb.icing_ceiling_msl_ft = (
                min(bb.icing_ceiling_msl_ft, safe_warm_cap)
                if bb.icing_ceiling_msl_ft is not None
                else safe_warm_cap
            )
            if tgt_ap_done.icao.upper() != destination.icao.upper():
                self._pending_warm_diversion = tgt_ap_done
            bb.phase = "CruiseNavigation"
            bb.log_event("AIRFRAME_ICING_ESCAPED_WARM_AIR")
            return False

        tgt_ap = self._warm_target_airport or destination
        d_ap_m = distance_m(est.lat_deg, est.lon_deg, tgt_ap.ref_lat_deg, tgt_ap.ref_lon_deg)
        if d_ap_m <= 8500.0 and est.oat_c >= 2.0:
            # Close to warm valley destination -> hand cleanly back to pattern/approach or warm diversion
            self._active = False
            bb.icing_escape_active = False
            bb.icing_ceiling_msl_ft = min(
                bb.icing_ceiling_msl_ft or 1e9,
                max(tgt_ap.elevation_ft + 1200.0, est.alt_msl_ft + 150.0),
            )
            if tgt_ap.icao.upper() != destination.icao.upper():
                self._pending_warm_diversion = tgt_ap
            bb.phase = "CruiseNavigation"
            return False

        # Compute terrain-safe warm-air descent altitude (~ +4 C ambient air) and record ceiling cap
        freezing_alt_ft = est.alt_msl_ft + (est.oat_c / 0.0019812)
        warm_target_alt_ft = freezing_alt_ft - 2100.0
        warm_ceiling_ft = max(tgt_ap.elevation_ft + 1200.0, freezing_alt_ft - 1200.0)
        bb.icing_ceiling_msl_ft = (
            min(bb.icing_ceiling_msl_ft, warm_ceiling_ft)
            if bb.icing_ceiling_msl_ft is not None
            else warm_ceiling_ft
        )
        local_terr_ft = (
            self.terrain.elevation_ft(est.lat_deg, est.lon_deg)
            if self.terrain is not None
            else tgt_ap.elevation_ft
        )
        brg_warm = bearing_deg(est.lat_deg, est.lon_deg, tgt_ap.ref_lat_deg, tgt_ap.ref_lon_deg)
        ahead_terr_ft = local_terr_ft
        if self.terrain is not None:
            ahead_terr_ft = max(
                local_terr_ft,
                self.terrain.max_elevation_along_segment_ft(
                    est.lat_deg,
                    est.lon_deg,
                    tgt_ap.ref_lat_deg,
                    tgt_ap.ref_lon_deg,
                    samples=16,
                    corridor_half_width_deg=0.015,
                ),
            )
            # If terrain directly ahead prevents reaching warm air, descend toward local terrain-gradient valley
            if local_terr_ft + 1100.0 > freezing_alt_ft and self.terrain is not None:
                dz_de, dz_dn = self.terrain.gradient_en(est.lat_deg, est.lon_deg, span_m=1500.0)
                if math.hypot(dz_de, dz_dn) > 0.02:
                    valley_hdg = wrap_360(math.degrees(math.atan2(-dz_de, -dz_dn)))
                    brg_warm = valley_hdg

        safe_floor_ft = max(tgt_ap.elevation_ft + 1000.0, local_terr_ft + 1000.0)
        if d_ap_m > 12000.0:
            safe_floor_ft = max(safe_floor_ft, min(ahead_terr_ft + 900.0, est.alt_msl_ft))
        cmd_alt_ft = max(safe_floor_ft, min(est.alt_msl_ft - 150.0, warm_target_alt_ft))

        # High speed margin (+10 kt) + expeditious zero-stall warm-air escape descent
        act.pitot_heat = True
        if act.flaps_detent_deg > 10 and (not est.flaps_inoperable):
            act.flaps_detent_deg = 10
        act.mixture = max(0.85, act.mixture)
        target_ias = max(86.0, 78.0 * max(1.0, est.weight_scale_factor) + 10.0)
        self.tecs.step(
            est=est,
            actuators=act,
            dt=bb.dt,
            target_ias_kt=target_ias,
            target_alt_ft=cmd_alt_ft,
            min_vs_fpm=-1200.0,
            max_vs_fpm=500.0,
            min_pitch_deg=-9.5,
            max_pitch_deg=8.0,
            min_throttle=0.08,
            max_throttle=1.0,
            speed_priority=(est.ias_kt < 75.0 or est.stall_warning),
        )
        self.lateral.track_heading(
            est=est,
            actuators=act,
            dt=bb.dt,
            target_heading_true_deg=brg_warm,
            use_track=True,
            max_bank_deg=18.0,
        )
        bb.phase = "AirframeIcingEscape"
        bb.active_checklist = "AirframeIcingEscape"
        bb.icing_escape_active = True
        return True


class MountainDowndraftSupervisor:
    """Zero-cheat severe mountain lee-wave downdraft escape supervisor.

    Uses ONLY cockpit instruments (`est.mountain_downdraft_active`) and published DEM chart
    topography (`terrain.gradient_en`) to hold zero-stall penetration speed and turn toward
    descending valley terrain until safely clear of severe lee sink.
    """

    def __init__(
        self,
        tecs: TECSController,
        lateral: L1LateralController,
        terrain: TerrainGrid | None = None,
    ) -> None:
        self.tecs = tecs
        self.lateral = lateral
        self.terrain = terrain
        self._active = False
        self._escape_hdg_deg: float | None = None

    def reset(self) -> None:
        self._active = False
        self._escape_hdg_deg = None

    @property
    def active(self) -> bool:
        return self._active

    def update(self, est: EstimatedState, bb: PilotBlackboard) -> bool:
        act = bb.actuators
        if (
            est.weight_on_wheels
            or bb.engine_failure_detected
            or bb.phase in (
                "TakeoffRoll",
                "InstrumentApproach",
                "HoldingPattern",
                "MissedApproach",
                "ApproachAndLanding",
                "PatternAndLanding",
                "RolloutAndExit",
                "TaxiToParking",
                "ShutdownAndSecure",
            )
        ):
            self._active = False
            bb.mountain_wave_escape_active = False
            return False

        if not self._active:
            if est.mountain_downdraft_active:
                self._active = True
                bb.mountain_wave_escape_active = True
                # Compute descending valley escape heading from published DEM gradient
                if self.terrain is not None:
                    dz_de, dz_dn = self.terrain.gradient_en(est.lat_deg, est.lon_deg, span_m=1500.0)
                    if math.hypot(dz_de, dz_dn) > 0.02:
                        valley_hdg = wrap_360(math.degrees(math.atan2(-dz_de, -dz_dn)))
                        # Bias escape turn gently (~45-70 deg off current heading toward lower terrain)
                        diff = heading_diff_deg(valley_hdg, est.heading_true_deg)
                        self._escape_hdg_deg = wrap_360(est.heading_true_deg + max(-75.0, min(75.0, diff)))
                    else:
                        self._escape_hdg_deg = wrap_360(est.heading_true_deg + 45.0)
                else:
                    self._escape_hdg_deg = wrap_360(est.heading_true_deg + 45.0)
                bb.log_event("MOUNTAIN_LEE_DOWNDRAFT_ESCAPE")
            else:
                bb.mountain_wave_escape_active = False
                return False

        if not est.mountain_downdraft_active:
            self._active = False
            self._escape_hdg_deg = None
            bb.mountain_wave_escape_active = False
            bb.log_event("MOUNTAIN_LEE_DOWNDRAFT_CLEARED")
            return False

        # Full-power zero-stall penetration speed + DEM-valley escape turn
        act.carb_heat = False
        if act.flaps_detent_deg > 0 and (not est.flaps_inoperable):
            act.flaps_detent_deg = 0
        pen_ias = max(72.0, 72.0 * max(1.0, est.weight_scale_factor))
        self.tecs.step(
            est=est,
            actuators=act,
            dt=bb.dt,
            target_ias_kt=pen_ias,
            target_alt_ft=est.alt_msl_ft + 1200.0,
            min_vs_fpm=50.0,
            max_vs_fpm=800.0,
            min_pitch_deg=-3.5,
            max_pitch_deg=9.5,
            min_throttle=1.0,
            max_throttle=1.0,
            speed_priority=True,
        )
        self.lateral.track_heading(
            est=est,
            actuators=act,
            dt=bb.dt,
            target_heading_true_deg=self._escape_hdg_deg if self._escape_hdg_deg is not None else est.heading_true_deg,
            use_track=True,
            max_bank_deg=18.0,
        )
        bb.mountain_wave_escape_active = True
        return True
