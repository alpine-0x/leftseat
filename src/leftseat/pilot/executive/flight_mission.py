"""Full Nominal Gate-to-Gate Flight Executive (Phase 2).

Connects Phase 1 cold-and-dark startup & run-up diagnostics with 60 Hz GNC:
ColdAndDark -> EngineStart -> PostStartCheck -> TaxiToRunup -> RunupDiagnostics
-> HoldShort -> Lineup -> TakeoffRoll -> Climb -> CruiseNavigation (Downwind)
-> ApproachAndLanding (with Stabilized Gate & Go-Around loop) -> RolloutAndExit
-> TaxiToParking -> ShutdownAndSecure.

ZERO-CHEAT INVARIANT: Imports ONLY `leftseat.core` and `leftseat.pilot`.
"""

from __future__ import annotations

import math

from leftseat.core.airport import Airport, AirportNode, NodeType
from leftseat.core.bus import AvionicsSensorBus, CockpitActuatorBus
from leftseat.core.geo import G_MPS2, MPS_TO_KT, heading_diff_deg, heading_to_unit_en, wrap_360
from leftseat.pilot.control.approach import ApproachAndLandingController
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.takeoff import TakeoffController
from leftseat.pilot.control.taxi import StanleyTaxiController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import StateEstimator
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import (
    Action,
    BTNode,
    Condition,
    Selector,
    Sequence,
    Status,
    Timeout,
    WaitDuration,
)
from leftseat.pilot.executive.checklists import (
    build_cold_start_tree,
    build_post_start_tree,
    build_runup_tree,
    build_shutdown_tree,
)


class SyncAvionicsAndInstrumentsNode(BTNode):
    """Sets Kollsman altimeter from FIS-B METAR and syncs DG to noise-averaged magnetic compass."""

    def __init__(
        self,
        name: str = "SyncAvionicsAndInstruments",
        estimator: StateEstimator | None = None,
    ) -> None:
        super().__init__(name)
        self.estimator = estimator
        self._t0: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._t0 is None:
            self._t0 = now
            if bb.sensors.fisb_metar is not None:
                bb.actuators.kollsman_inhg = bb.sensors.fisb_metar.altimeter_inhg
                bb.log_event(f"ALTIMETER_SET_{bb.actuators.kollsman_inhg:.2f}")
            comp_hdg = (
                self.estimator.state.mag_compass_avg_deg
                if self.estimator is not None
                else bb.sensors.mag_compass_deg
            )
            bb.actuators.dg_sync_heading_deg = comp_hdg
            bb.actuators.nav_lights = True
            bb.actuators.taxi_light = True
            bb.log_event("DG_SYNCED_TO_COMPASS")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if now - self._t0 >= 0.25:
            bb.actuators.dg_sync_heading_deg = None
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._t0 = None


class TaxiRouteNode(BTNode):
    """Follows an A* taxiway route using `StanleyTaxiController`."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        start_node_id: str,
        goal_node_id: str,
        phase_name: str,
        stop_before_m: float | None = None,
        stop_at_end: bool = True,
        straight_speed_kt: float = 7.2,
        turn_speed_kt: float = 2.8,
        allow_runway: bool = False,
        lights_mode: str = "TAXI",
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.start_node_id = start_node_id
        self.goal_node_id = goal_node_id
        self.phase_name = phase_name
        self.stop_before_m = stop_before_m
        self.stop_at_end = stop_at_end
        self.straight_speed_kt = straight_speed_kt
        self.turn_speed_kt = turn_speed_kt
        self.allow_runway = allow_runway
        self.lights_mode = lights_mode
        self._ctrl: StanleyTaxiController | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        if self._ctrl is None:
            route = self.airport.route_a_star(
                self.start_node_id,
                self.goal_node_id,
                allow_runway=self.allow_runway,
            )
            self._ctrl = StanleyTaxiController(
                airport=self.airport,
                route=route,
                stop_before_m=self.stop_before_m,
                straight_speed_kt=self.straight_speed_kt,
                turn_speed_kt=self.turn_speed_kt,
                stop_at_end=self.stop_at_end,
            )
            bb.phase = self.phase_name
            bb.active_checklist = self.phase_name
            bb.active_taxi_route = [n.id for n in route]
            bb.actuators.mixture = 1.0
            bb.actuators.carb_heat = False
            bb.actuators.flaps_detent_deg = 0
            if self.lights_mode == "TAXI":
                bb.actuators.taxi_light = True
                bb.actuators.landing_light = False
                bb.actuators.strobe_lights = False
            elif self.lights_mode == "LINEUP":
                bb.actuators.taxi_light = False
                bb.actuators.landing_light = True
                bb.actuators.strobe_lights = True
            bb.log_event(f"TAXI_START_{self.start_node_id}_TO_{self.goal_node_id}")

        st = self._ctrl.step(self.estimator.state, bb.actuators, bb.dt)
        if st.arrived:
            bb.log_event(f"TAXI_ARRIVED_{self.goal_node_id}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl = None


class TakeoffAndClimbNode(BTNode):
    """Executes normal C172P takeoff roll, 55 KIAS rotation, Vx=60 -> Vy=76 climb."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        runway_end_id: str = "31",
        handoff_agl_ft: float = 450.0,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.runway_end_id = runway_end_id
        self.handoff_agl_ft = handoff_agl_ft
        self._ctrl: TakeoffController | None = None
        self._last_sub = ""

    def tick(self, bb: PilotBlackboard) -> Status:
        if self._ctrl is None:
            self._ctrl = TakeoffController(
                airport=self.airport,
                runway_end_id=self.runway_end_id,
                tecs=self.tecs,
                lateral=self.lateral,
                handoff_agl_ft=self.handoff_agl_ft,
            )
            bb.phase = "TakeoffRoll"
            bb.active_checklist = "TakeoffAndClimb"
            bb.log_event(f"TAKEOFF_ROLL_RWY_{self.runway_end_id}")
            self._last_sub = "ROLL"

        st = self._ctrl.step(self.estimator.state, bb.actuators, bb.dt)
        if st.subphase != self._last_sub:
            self._last_sub = st.subphase
            if st.subphase == "ROTATE":
                bb.log_event("TAKEOFF_ROTATE_55_KIAS")
            elif st.subphase == "CLIMB_VX":
                bb.phase = "Climb"
                bb.log_event("LIFTOFF_CLIMB_VX")
            elif st.subphase == "CLIMB_VY":
                bb.phase = "Climb"
                bb.log_event("OBSTACLE_CLEAR_CLIMB_VY")
            elif st.subphase == "ABORT_ROLL":
                bb.phase = "AbortedTakeoff"
                bb.active_checklist = "AbortedTakeoff"
                bb.abort_reason = st.abort_reason or "TAKEOFF_ROLL_ANOMALY"
                bb.outcome = "ABORTED_TAKEOFF"
                bb.log_event(f"ABORTED_TAKEOFF_{bb.abort_reason}")

        if st.aborted:
            bb.phase = "AbortedTakeoff"
            bb.abort_reason = st.abort_reason or "TAKEOFF_ROLL_ANOMALY"
            bb.outcome = "ABORTED_TAKEOFF"
            bb.log_event("ABORTED_TAKEOFF_STOPPED")
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        if st.complete:
            bb.log_event("INITIAL_CLIMB_COMPLETE")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl = None
        self._last_sub = ""


class PatternAndLandingNode(BTNode):
    """Flies Left Traffic Pattern + Cruise Downwind + Stabilized Approach + Flare + Rollout.

    Automatically handles Go-Arounds from the 200 ft Stabilized Approach Gate by
    climbing back to pattern altitude and re-sequencing into Left Crosswind.
    """

    DOWNWIND_CROSS_M = -1150.0   # 0.62 nm left downwind offset
    BASE_ALONG_M = -2550.0       # 1.38 nm final intercept (460 ft AGL on 3.0 deg GS)
    BASE_ALT_AGL_FT = 465.0

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        runway_end_id: str = "31",
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.runway_end_id = runway_end_id
        self.runway, self.thr, self.opp = airport.get_runway_by_end(runway_end_id)

        self._stage = "INIT"
        self._xwind_along_m = 1300.0
        self._approach: ApproachAndLandingController | None = None
        self._cruise_stable_s = 0.0
        self._level_unaccel_s = 0.0
        self._downwind_dg_synced = False

    def _rwy_local(self) -> tuple[float, float]:
        est = self.estimator.state
        lat, lon = self.airport.enu_to_latlon(est.east_m, est.north_m)
        return self.runway.local_frame(
            self.runway_end_id, lat, lon, self.airport.ref_lat_deg, self.airport.ref_lon_deg
        )

    def _enu(self, along_m: float, cross_m: float) -> tuple[float, float]:
        return self.runway.enu_from_local(
            self.runway_end_id,
            along_m,
            cross_m,
            self.airport.ref_lat_deg,
            self.airport.ref_lon_deg,
        )

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        along_m, cross_m = self._rwy_local()
        pat_alt_msl = bb.pattern_alt_msl_ft
        rwy_hdg = self.thr.heading_true_deg
        downwind_hdg = wrap_360(rwy_hdg + 180.0)

        if self._stage == "INIT":
            self._xwind_along_m = max(1150.0, along_m + 180.0)
            self._stage = "CROSSWIND"
            self._cruise_stable_s = 0.0
            bb.phase = "Climb"
            bb.active_checklist = "TrafficPattern"
            bb.log_event("PATTERN_LEFT_CROSSWIND")

        # 1. LEFT CROSSWIND: climb to pattern altitude, fly out to cross = -1150 m
        if self._stage == "CROSSWIND":
            e1, n1 = self._enu(self._xwind_along_m, 0.0)
            e2, n2 = self._enu(self._xwind_along_m, self.DOWNWIND_CROSS_M)
            bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = 1.0
            bb.actuators.landing_light = False
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=78.0 if est.alt_msl_ft < pat_alt_msl - 80.0 else bb.cruise_ias_kt,
                target_alt_ft=pat_alt_msl,
                min_vs_fpm=-450.0,
                max_vs_fpm=750.0,
                min_pitch_deg=-5.0,
                max_pitch_deg=11.5,
            )
            self.lateral.track_line(
                est, bb.actuators, bb.dt, e1, n1, e2, n2,
                l1_period_s=19.0, l1_damping=0.88, min_l1_m=130.0, max_bank_deg=22.0,
            )
            # Dynamic turn lead onto downwind
            vg = max(25.0, est.groundspeed_mps)
            turn_lead = max(260.0, min(420.0, 1.05 * (vg * vg) / (G_MPS2 * math.tan(math.radians(20.0)))))
            if cross_m <= self.DOWNWIND_CROSS_M + turn_lead:
                self._stage = "DOWNWIND_CRUISE"
                self._cruise_stable_s = 0.0
                self._level_unaccel_s = 0.0
                bb.log_event("PATTERN_LEFT_DOWNWIND")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 2. LEFT DOWNWIND CRUISE (level at pattern altitude, 90 KIAS)
        if self._stage == "DOWNWIND_CRUISE":
            e1, n1 = self._enu(self._xwind_along_m, self.DOWNWIND_CROSS_M)
            e2, n2 = self._enu(self.BASE_ALONG_M, self.DOWNWIND_CROSS_M)
            bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = 1.0
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=bb.cruise_ias_kt,
                target_alt_ft=pat_alt_msl,
                min_vs_fpm=-500.0,
                max_vs_fpm=600.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=10.0,
            )
            self.lateral.track_line(
                est, bb.actuators, bb.dt, e1, n1, e2, n2,
                l1_period_s=20.0, l1_damping=0.90, min_l1_m=140.0, max_bank_deg=22.0,
            )
            # Enter official CruiseNavigation phase once rolled out & stabilized on downwind
            alt_ok = abs(est.alt_msl_ft - pat_alt_msl) < 50.0
            ias_ok = abs(est.ias_kt - bb.cruise_ias_kt) < 6.0
            trk_ok = abs(heading_diff_deg(downwind_hdg, est.track_true_deg)) < 6.0
            lat_ok = abs(cross_m - self.DOWNWIND_CROSS_M) < 40.0
            if alt_ok and ias_ok and trk_ok and lat_ok:
                self._cruise_stable_s += bb.dt
                if self._cruise_stable_s >= 1.5 and bb.phase != "CruiseNavigation":
                    bb.phase = "CruiseNavigation"
                    bb.log_event("CRUISE_DOWNWIND_ESTABLISHED")
                # POH Before-Landing DG sync to settled magnetic compass ONLY after >= 6 s
                # continuously straight, wings-level & unaccelerated (eliminates 1.5 s compass
                # lag & UNOS/ANDS turning/gust dip errors).
                level_steady = (
                    abs(est.roll_deg) < 1.0
                    and abs(est.yaw_rate_dps) < 0.6
                    and abs(est.ias_dot_mps2) < 0.12
                )
                if level_steady:
                    self._level_unaccel_s += bb.dt
                else:
                    self._level_unaccel_s = 0.0

                if (not self._downwind_dg_synced) and self._level_unaccel_s >= 6.0:
                    delta_deg = heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)
                    # Reject transient gust-acceleration ANDS spikes while allowing real precession
                    if abs(delta_deg) <= 2.0:
                        bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg
                        self._downwind_dg_synced = True
                        bb.log_event("BEFORE_LANDING_DG_SYNCED")
                    else:
                        bb.actuators.dg_sync_heading_deg = None
                else:
                    bb.actuators.dg_sync_heading_deg = None
            else:
                self._level_unaccel_s = 0.0
                bb.actuators.dg_sync_heading_deg = None

            # Abeam Runway 31 threshold -> begin configured descent
            if along_m <= 50.0:
                bb.actuators.dg_sync_heading_deg = None
                self._stage = "DOWNWIND_DESCENT"
                bb.phase = "ApproachAndLanding"
                bb.active_checklist = "BeforeLanding"
                bb.log_event("ABEAM_THRESHOLD_CARB_HEAT_ON_FLAPS_10")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 3. DOWNWIND DESCENT (Abeam threshold -> Base turn: Carb Heat ON, slow < 98 KIAS, Flaps 10)
        if self._stage == "DOWNWIND_DESCENT":
            e1, n1 = self._enu(200.0, self.DOWNWIND_CROSS_M)
            e2, n2 = self._enu(self.BASE_ALONG_M, self.DOWNWIND_CROSS_M)
            bb.actuators.carb_heat = True
            bb.actuators.landing_light = True
            bb.actuators.mixture = 1.0
            if est.ias_kt < 98.0:
                bb.actuators.flaps_detent_deg = 10

            # Smooth descent schedule along downwind from 1004 ft -> ~680 ft MSL at base turn
            frac = max(0.0, min(1.0, (50.0 - along_m) / (50.0 - self.BASE_ALONG_M)))
            target_alt = pat_alt_msl - frac * (pat_alt_msl - (self.thr.elevation_ft + 680.0))
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=78.0,
                target_alt_ft=target_alt,
                min_vs_fpm=-550.0,
                max_vs_fpm=250.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=8.0,
            )
            self.lateral.track_line(
                est, bb.actuators, bb.dt, e1, n1, e2, n2,
                l1_period_s=19.0, l1_damping=0.90, min_l1_m=130.0, max_bank_deg=22.0,
            )
            vg = max(25.0, est.groundspeed_mps)
            turn_lead = max(240.0, min(400.0, 1.05 * (vg * vg) / (G_MPS2 * math.tan(math.radians(20.0)))))
            if along_m <= self.BASE_ALONG_M + turn_lead:
                self._stage = "BASE"
                bb.log_event("PATTERN_LEFT_BASE_FLAPS_20")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 4. LEFT BASE: slow < 80 KIAS, staged flaps (POH crosswind cap), descend to 465 ft AGL
        if self._stage == "BASE":
            e1, n1 = self._enu(self.BASE_ALONG_M, self.DOWNWIND_CROSS_M)
            e2, n2 = self._enu(self.BASE_ALONG_M, 0.0)
            bb.actuators.carb_heat = True
            bb.actuators.landing_light = True
            bb.actuators.mixture = 1.0
            ue, un = heading_to_unit_en(rwy_hdg)
            re, rn = un, -ue
            w_cross_kt = abs(est.wind_east_mps * re + est.wind_north_mps * rn) * MPS_TO_KT
            base_flap_cap = 10 if w_cross_kt > 10.0 else 20
            desired_flaps = bb.actuators.flaps_detent_deg
            if est.ias_kt < 80.0:
                desired_flaps = max(desired_flaps, base_flap_cap)
            elif est.ias_kt < 98.0:
                desired_flaps = max(desired_flaps, 10)
            if est.ias_kt > 82.5 and desired_flaps > 10:
                desired_flaps = 10
            bb.actuators.flaps_detent_deg = desired_flaps

            base_alt_msl = self.thr.elevation_ft + self.BASE_ALT_AGL_FT
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=70.0,
                target_alt_ft=base_alt_msl,
                min_vs_fpm=-600.0,
                max_vs_fpm=250.0,
                min_pitch_deg=-6.0,
                max_pitch_deg=8.0,
            )
            self.lateral.track_line(
                est, bb.actuators, bb.dt, e1, n1, e2, n2,
                l1_period_s=18.0, l1_damping=0.90, min_l1_m=120.0, max_bank_deg=22.0,
            )

            # Dynamic groundspeed-based turn lead onto Runway 31 extended centerline
            vg = max(24.0, est.groundspeed_mps)
            turn_lead = max(260.0, min(460.0, 1.15 * (vg * vg) / (G_MPS2 * math.tan(math.radians(18.0)))))
            if cross_m >= -turn_lead:
                self._stage = "FINAL_AND_ROLLOUT"
                self._approach = ApproachAndLandingController(
                    airport=self.airport,
                    runway_end_id=self.runway_end_id,
                    tecs=self.tecs,
                    lateral=self.lateral,
                )
                bb.log_event(f"PATTERN_TURNING_FINAL_RWY_{self.runway_end_id}")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 5. FINAL -> STABILIZED GATE -> FLARE -> ROLLOUT (or GO-AROUND -> re-sequence / divert!)
        assert self._approach is not None
        prev_sub = self._approach.subphase
        # Never disable stabilized-gate or ADS-B runway-incursion go-around safety checks;
        # enforce `max_go_arounds` by diverting safely once the missed-approach climb completes.
        app_st = self._approach.step(
            est=est,
            actuators=bb.actuators,
            dt=bb.dt,
            adsb_targets=bb.sensors.adsb_targets,
            allow_go_around=True,
        )

        if app_st.subphase != prev_sub:
            if app_st.subphase == "FLARE":
                bb.log_event("RADAR_ALT_FLARE_INITIATED")
            elif app_st.subphase == "ROLLOUT":
                bb.phase = "RolloutAndExit"
                bb.active_checklist = "AfterLanding"
                bb.log_event("TOUCHDOWN_ROLLOUT")
            elif app_st.subphase == "GO_AROUND":
                bb.phase = "GoAround"
                bb.go_around_count += 1
                bb.last_go_around_reason = app_st.go_around_reason
                bb.log_event(f"GO_AROUND_{app_st.go_around_reason}")

        if app_st.go_around_complete:
            if bb.go_around_count >= bb.max_go_arounds:
                bb.phase = "MissedApproachDiversion"
                bb.active_checklist = "MissedApproachDiversion"
                bb.abort_reason = "MAX_GO_AROUNDS_EXCEEDED"
                bb.outcome = "DIVERTED_MAX_GO_AROUNDS"
                bb.log_event("MAX_GO_AROUNDS_EXCEEDED_DIVERTING")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            # Re-sequence cleanly into Left Crosswind!
            self._approach = None
            self._stage = "INIT"
            self._downwind_dg_synced = False
            self._level_unaccel_s = 0.0
            bb.log_event("GO_AROUND_RESEQUENCING_PATTERN")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if app_st.exit_ready:
            bb.phase = "RolloutAndExit"
            bb.log_event("ROLLOUT_DECELERATED_FOR_EXIT")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._approach = None
        self._cruise_stable_s = 0.0
        self._level_unaccel_s = 0.0
        self._downwind_dg_synced = False


class RunwayExitAndTaxiToParkingNode(BTNode):
    """Selects the next reachable runway exit, clears runway, and taxis via A* back to parking."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        runway_end_id: str = "31",
        parking_node_id: str = "PARK_1",
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.runway_end_id = runway_end_id
        self.parking_node_id = parking_node_id
        self.runway, self.thr, _ = airport.get_runway_by_end(runway_end_id)

        self._stage = "INIT"
        self._runway_ctrl: StanleyTaxiController | None = None
        self._taxi_ctrl: StanleyTaxiController | None = None
        self._exit_node_id: str = "RWY_EXIT_MID"

    def _select_runway_exit(self, along_m: float) -> str:
        """Select the next forward runway exit node with a smooth taxiway exit angle."""
        rwy_hdg = self.thr.heading_true_deg
        forward_smooth: list[tuple[float, str]] = []
        any_exit: list[tuple[float, str]] = []

        for nid, node in self.airport.nodes.items():
            if node.node_type not in (NodeType.RUNWAY_EXIT, NodeType.RUNWAY_THRESHOLD):
                continue
            # Require at least one non-runway exit edge connected to this runway node
            exit_edges = [
                (nxt, edge)
                for nxt, _, edge in self.airport.neighbors(nid, include_runway=False)
            ]
            if not exit_edges:
                continue
            n_along, n_cross = self.runway.local_frame(
                self.runway_end_id,
                node.lat_deg,
                node.lon_deg,
                self.airport.ref_lat_deg,
                self.airport.ref_lon_deg,
            )
            if abs(n_cross) > self.runway.width_m * 0.5 + 3.0:
                continue
            any_exit.append((n_along, nid))

            ne, nn = self.airport.node_enu(nid)
            smooth = False
            for nxt_id, _ in exit_edges:
                xe, xn = self.airport.node_enu(nxt_id)
                edge_hdg = wrap_360(math.degrees(math.atan2(xe - ne, xn - nn)))
                if abs(heading_diff_deg(edge_hdg, rwy_hdg)) <= 105.0:
                    smooth = True
                    break
            if smooth:
                forward_smooth.append((n_along, nid))

        forward_smooth.sort(key=lambda item: item[0])
        for n_along, nid in forward_smooth:
            if n_along >= along_m + 30.0:
                return nid
        if forward_smooth:
            return forward_smooth[-1][1]
        any_exit.sort(key=lambda item: item[0])
        for n_along, nid in any_exit:
            if n_along >= along_m + 10.0:
                return nid
        return any_exit[-1][1] if any_exit else "RWY_EXIT_END"

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        lat, lon = self.airport.enu_to_latlon(est.east_m, est.north_m)
        along_m, cross_m = self.runway.local_frame(
            self.runway_end_id, lat, lon, self.airport.ref_lat_deg, self.airport.ref_lon_deg
        )

        if self._stage == "INIT":
            self._exit_node_id = self._select_runway_exit(along_m)
            bb.selected_exit_node = self._exit_node_id
            bb.phase = "RolloutAndExit"
            bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = 1.0

            exit_node = self.airport.nodes[self._exit_node_id]
            exit_e, exit_n = self.airport.node_enu(self._exit_node_id)
            dist_to_exit = math.hypot(exit_e - est.east_m, exit_n - est.north_m)

            if dist_to_exit > 8.0:
                # Roll smoothly along runway centerline up to the exit intersection
                start_node = AirportNode(
                    id="_ROLLOUT_POS",
                    node_type=NodeType.RUNWAY_EXIT,
                    lat_deg=lat,
                    lon_deg=lon,
                )
                self._runway_ctrl = StanleyTaxiController(
                    airport=self.airport,
                    route=[start_node, exit_node],
                    stop_before_m=0.0,
                    straight_speed_kt=7.8,
                    turn_speed_kt=2.8,
                    stop_at_end=False,
                )
                self._stage = "ROLL_TO_EXIT"
                bb.log_event(f"ROLLING_TO_RUNWAY_EXIT_{self._exit_node_id}")
            else:
                self._start_taxi_to_parking(bb)
                self._stage = "TAXI_TO_PARKING"

        if self._stage == "ROLL_TO_EXIT":
            assert self._runway_ctrl is not None
            st = self._runway_ctrl.step(est, bb.actuators, bb.dt)
            # Slow down smoothly well before turning onto the exit fillet
            if st.remaining_dist_m < 40.0 and est.groundspeed_kt > 3.0:
                bb.actuators.throttle = 0.0
                brk = min(0.62, max(0.32, (est.groundspeed_kt - 2.4) * 0.30))
                bb.actuators.left_brake = brk
                bb.actuators.right_brake = brk
            if st.arrived or st.remaining_dist_m <= 2.2:
                self._start_taxi_to_parking(bb)
                self._stage = "TAXI_TO_PARKING"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        assert self._taxi_ctrl is not None
        st = self._taxi_ctrl.step(est, bb.actuators, bb.dt)
        # Switch lights to taxi configuration once clear of runway hold-short line (|cross_m| >= 26 m)
        if bb.actuators.landing_light and abs(cross_m) >= 26.0:
            bb.actuators.landing_light = False
            bb.actuators.strobe_lights = False
            bb.actuators.taxi_light = True
            bb.log_event("CLEAR_OF_RUNWAY_TAXI_TO_PARKING")

        if st.arrived:
            bb.flight_completed = True
            bb.log_event(f"ARRIVED_AT_PARKING_{self.parking_node_id}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def _start_taxi_to_parking(self, bb: PilotBlackboard) -> None:
        route = self.airport.route_a_star(
            self._exit_node_id,
            self.parking_node_id,
            allow_runway=False,
        )
        self._taxi_ctrl = StanleyTaxiController(
            airport=self.airport,
            route=route,
            stop_before_m=0.0,
            straight_speed_kt=7.2,
            turn_speed_kt=2.8,
            stop_at_end=True,
        )
        bb.phase = "TaxiToParking"
        bb.active_checklist = "TaxiToParking"
        bb.active_taxi_route = [n.id for n in route]
        bb.log_event(f"EXITING_RUNWAY_VIA_{self._exit_node_id}")

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._runway_ctrl = None
        self._taxi_ctrl = None


def build_phase2_flight_mission_tree(
    airport: Airport,
    estimator: StateEstimator,
    tecs: TECSController,
    lateral: L1LateralController,
    parking_node_id: str = "PARK_1",
    runup_node_id: str = "RUNUP_31",
    hold_short_node_id: str = "HOLD_31",
    lineup_node_id: str = "RWY_31_LINEUP",
    runway_end_id: str = "31",
    mission_timeout_s: float = 1200.0,
) -> BTNode:
    """Build the complete Phase 2 Gate-to-Gate KPAO Flight Behavior Tree."""

    def _before_takeoff_check(bb: PilotBlackboard) -> Status:
        bb.phase = "HoldShort"
        bb.active_checklist = "BeforeTakeoff"
        bb.actuators.parking_brake = True
        bb.actuators.flaps_detent_deg = 0
        bb.actuators.mixture = 1.0
        bb.actuators.carb_heat = False
        bb.actuators.landing_light = True
        bb.actuators.strobe_lights = True
        bb.actuators.taxi_light = False
        bb.log_event("BEFORE_TAKEOFF_CHECKLIST_COMPLETE")
        return Status.SUCCESS

    def _sync_dg_at_hold_short(bb: PilotBlackboard) -> Status:
        # Sync DG after stationary compass settling at Hold Short (zero UNOS/ANDS dip!)
        bb.actuators.dg_sync_heading_deg = estimator.state.mag_compass_avg_deg
        return Status.SUCCESS

    def _release_dg_knob(bb: PilotBlackboard) -> Status:
        bb.actuators.dg_sync_heading_deg = None
        bb.log_event("CLEARED_FOR_TAKEOFF_LINEUP")
        return Status.SUCCESS

    def _mark_mission_complete(bb: PilotBlackboard) -> Status:
        if bb.abort_reason is None:
            bb.outcome = "FLIGHT_COMPLETE"
            bb.log_event("GATE_TO_GATE_FLIGHT_COMPLETE")
        return Status.SUCCESS

    flight_sequence = Sequence(
        "NominalGateToGateFlight",
        [
            # 1. Cold-and-dark startup & post-start oil pressure check
            build_cold_start_tree(),
            Selector(
                "PostStartOrSkip",
                [
                    Condition("AbortedInStart", lambda bb: bb.abort_reason is not None),
                    build_post_start_tree(),
                ],
                memory=True,
            ),
            # 2. Altimeter & DG sync, then A* Stanley taxi to Run-Up Pad
            Selector(
                "TaxiRunupOrSkip",
                [
                    Condition("AbortedBeforeTaxi", lambda bb: bb.abort_reason is not None),
                    Sequence(
                        "TaxiAndRunup",
                        [
                            SyncAvionicsAndInstrumentsNode("SyncAvionicsPostStart", estimator=estimator),
                            TaxiRouteNode(
                                "TaxiToRunupPad",
                                airport=airport,
                                estimator=estimator,
                                start_node_id=parking_node_id,
                                goal_node_id=runup_node_id,
                                phase_name="TaxiToRunup",
                                stop_before_m=0.0,
                                stop_at_end=True,
                            ),
                            build_runup_tree(),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            ),
            # 3. Taxi to Hold Short (stop 5 m prior), Before-Takeoff check, Lineup
            Selector(
                "FlightOpsOrSkip",
                [
                    Condition("AbortedInRunup", lambda bb: bb.abort_reason is not None),
                    Sequence(
                        "DeparturePatternLandingAndReturn",
                        [
                            TaxiRouteNode(
                                "TaxiToHoldShort",
                                airport=airport,
                                estimator=estimator,
                                start_node_id=runup_node_id,
                                goal_node_id=hold_short_node_id,
                                phase_name="HoldShort",
                                stop_before_m=5.0,
                                stop_at_end=True,
                                straight_speed_kt=5.5,
                                turn_speed_kt=2.8,
                            ),
                            Action("BeforeTakeoffChecklist", _before_takeoff_check),
                            WaitDuration("HoldShortClearancePause", 2.0),
                            Action("SyncDgAtHoldShort", _sync_dg_at_hold_short),
                            WaitDuration("HoldShortDgSyncPulse", 0.2),
                            Action("ReleaseDgSyncAndLineup", _release_dg_knob),
                            TaxiRouteNode(
                                "TaxiLineupRunway",
                                airport=airport,
                                estimator=estimator,
                                start_node_id=hold_short_node_id,
                                goal_node_id=lineup_node_id,
                                phase_name="HoldShort",
                                stop_before_m=0.0,
                                stop_at_end=True,
                                straight_speed_kt=5.0,
                                turn_speed_kt=2.8,
                                allow_runway=True,
                                lights_mode="LINEUP",
                            ),
                            Selector(
                                "TakeoffAndFlightOrAbort",
                                [
                                    Sequence(
                                        "TakeoffPatternLandingAndReturn",
                                        [
                                            TakeoffAndClimbNode(
                                                "TakeoffAndInitialClimb",
                                                airport=airport,
                                                estimator=estimator,
                                                tecs=tecs,
                                                lateral=lateral,
                                                runway_end_id=runway_end_id,
                                                handoff_agl_ft=450.0,
                                            ),
                                            PatternAndLandingNode(
                                                "TrafficPatternAndLanding",
                                                airport=airport,
                                                estimator=estimator,
                                                tecs=tecs,
                                                lateral=lateral,
                                                runway_end_id=runway_end_id,
                                            ),
                                            RunwayExitAndTaxiToParkingNode(
                                                "ExitRunwayAndTaxiToParking",
                                                airport=airport,
                                                estimator=estimator,
                                                runway_end_id=runway_end_id,
                                                parking_node_id=parking_node_id,
                                            ),
                                            build_shutdown_tree("PostFlightShutdownAndSecure"),
                                            Action("MarkGateToGateComplete", _mark_mission_complete),
                                        ],
                                        memory=True,
                                    ),
                                    Sequence(
                                        "AbortedTakeoffShutdownSeq",
                                        [
                                            Condition(
                                                "IsAbortedTakeoff",
                                                lambda bb: bb.outcome == "ABORTED_TAKEOFF",
                                            ),
                                            build_shutdown_tree("AbortedTakeoffShutdown"),
                                        ],
                                        memory=True,
                                    ),
                                    Condition(
                                        "DivertedMaxGoArounds",
                                        lambda bb: bb.outcome == "DIVERTED_MAX_GO_AROUNDS",
                                    ),
                                ],
                                memory=True,
                            ),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            ),
        ],
        memory=True,
    )

    return Timeout("GateToGateMissionTimeout", flight_sequence, duration_s=mission_timeout_s)


def _resolve_runway_ground_nodes(
    airport: Airport,
    runway_end_id: str,
    runup_node_id: str | None,
    hold_short_node_id: str | None,
    lineup_node_id: str | None,
) -> tuple[str, str, str]:
    """Resolve run-up, hold-short, and lineup node IDs for `runway_end_id`."""
    if runup_node_id is None:
        cand = f"RUNUP_{runway_end_id}"
        if cand in airport.nodes:
            runup_node_id = cand
        else:
            runup_node_id = next(
                (n.id for n in airport.nodes.values() if n.node_type == NodeType.RUNUP_PAD and n.runway_id == runway_end_id),
                "RUNUP_31",
            )
    if hold_short_node_id is None:
        cand = f"HOLD_{runway_end_id}"
        if cand in airport.nodes:
            hold_short_node_id = cand
        else:
            hold_short_node_id = next(
                (n.id for n in airport.nodes.values() if n.node_type == NodeType.HOLD_SHORT and n.runway_id == runway_end_id),
                "HOLD_31",
            )
    if lineup_node_id is None:
        cand = f"RWY_{runway_end_id}_LINEUP"
        if cand in airport.nodes:
            lineup_node_id = cand
        else:
            lineup_node_id = next(
                (n.id for n in airport.nodes.values() if n.node_type == NodeType.RUNWAY_THRESHOLD and n.runway_id == runway_end_id),
                "RWY_31_LINEUP",
            )
    return runup_node_id, hold_short_node_id, lineup_node_id


class GateToGatePilot:
    """Zero-cheat 60 Hz autonomous pilot-in-command for full gate-to-gate flights."""

    def __init__(
        self,
        airport: Airport,
        parking_node_id: str = "PARK_1",
        runup_node_id: str | None = None,
        hold_short_node_id: str | None = None,
        lineup_node_id: str | None = None,
        runway_end_id: str = "31",
        pattern_alt_agl_ft: float = 1000.0,
        cruise_ias_kt: float = 90.0,
        mission_timeout_s: float = 1200.0,
        max_go_arounds: int = 2,
    ) -> None:
        self.airport = airport
        _, thr, _ = airport.get_runway_by_end(runway_end_id)
        self._diversion_heading_true_deg = thr.heading_true_deg
        resolved_runup, resolved_hold, resolved_lineup = _resolve_runway_ground_nodes(
            airport, runway_end_id, runup_node_id, hold_short_node_id, lineup_node_id
        )
        self.estimator = StateEstimator(airport)
        self.tecs = TECSController()
        self.lateral = L1LateralController()
        self.bb = PilotBlackboard(
            shutdown_after_runup=False,
            runway_end_id=runway_end_id,
            parking_node_id=parking_node_id,
            pattern_alt_msl_ft=airport.elevation_ft + pattern_alt_agl_ft,
            cruise_ias_kt=cruise_ias_kt,
            max_go_arounds=max_go_arounds,
        )
        self.tree = build_phase2_flight_mission_tree(
            airport=airport,
            estimator=self.estimator,
            tecs=self.tecs,
            lateral=self.lateral,
            parking_node_id=parking_node_id,
            runup_node_id=resolved_runup,
            hold_short_node_id=resolved_hold,
            lineup_node_id=resolved_lineup,
            runway_end_id=runway_end_id,
            mission_timeout_s=mission_timeout_s,
        )
        self.last_status: Status = Status.RUNNING

    def step(self, sensors: AvionicsSensorBus, dt: float) -> tuple[CockpitActuatorBus, bool]:
        """Single 60 Hz zero-cheat pilot cycle: AvionicsSensorBus -> CockpitActuatorBus."""
        est = self.estimator.update(sensors, dt)
        self.bb.sensors = sensors
        self.bb.dt = dt
        if self.last_status != Status.RUNNING:
            # Terminal latch: never reset/re-tick the mission BT once completed or aborted.
            # If airborne in MissedApproachDiversion, continue flying safely wings-level
            # at pattern altitude/climb speed until an external diversion planner takes over.
            if self.bb.outcome == "DIVERTED_MAX_GO_AROUNDS":
                act = self.bb.actuators
                act.flaps_detent_deg = 0
                act.carb_heat = False
                act.mixture = 1.0
                act.landing_light = False
                target_ias = (
                    76.0
                    if est.alt_msl_ft < self.bb.pattern_alt_msl_ft - 80.0
                    else self.bb.cruise_ias_kt
                )
                self.tecs.step(
                    est=est,
                    actuators=act,
                    dt=dt,
                    target_ias_kt=target_ias,
                    target_alt_ft=self.bb.pattern_alt_msl_ft,
                    min_vs_fpm=-400.0,
                    max_vs_fpm=750.0,
                    min_pitch_deg=-5.0,
                    max_pitch_deg=11.0,
                )
                self.lateral.track_heading(
                    est=est,
                    actuators=act,
                    dt=dt,
                    target_heading_true_deg=self._diversion_heading_true_deg,
                    max_bank_deg=18.0,
                )
            return self.bb.actuators, True

        self.last_status = self.tree.tick(self.bb)
        return self.bb.actuators, (self.last_status != Status.RUNNING)
