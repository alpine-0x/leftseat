"""Full Nominal Gate-to-Gate, Cross-Country & Emergency Flight Executive (Phases 2, 3 & 4).

Connects Phase 1 cold-and-dark startup & run-up diagnostics with 60 Hz GNC,
high-altitude takeoff leaning, cross-country Peak-EGT cruise navigation,
rule-based ATC / CTAF coordination, ADS-B pattern spacing / go-arounds, and
Phase 4 GA Accident-Killer emergency autonomy (fault-isolating pitot/vacuum
voters, partial-panel flight, 2 Hz glide-footprint & EFATO solver, parallel
in-flight engine restart & dead-stick forced landings, VFR-into-IMC ILS weather
diversions, alternator load-shedding, and airborne carb-ice clearing):
ColdAndDark -> EngineStart -> PostStartCheck -> (ATC Taxi) -> TaxiToRunup
-> RunupDiagnostics -> (High-DA Takeoff Lean) -> HoldShort (ATC + ADS-B Traffic)
-> Lineup -> TakeoffRoll -> Climb -> [CrossCountryEnroute w/ Peak-EGT Leaning]
-> PatternAndLanding (Downwind Spacing, Stabilized Gate, Go-Around, De-Crab Flare)
-> RolloutAndExit -> TaxiToParking -> ShutdownAndSecure
[Preemptable by EngineOutEmergency / EFATOForcedLanding / WeatherDiversionILS].

ZERO-CHEAT INVARIANT: Imports ONLY `leftseat.core` and `leftseat.pilot`.
"""

from __future__ import annotations

from dataclasses import replace
import math

from leftseat.core.airspace import AirspaceCatalog, AirspaceClass, build_norcal_airspace
from leftseat.core.airport import Airport, AirportNode, NodeType, load_norcal_airports
from leftseat.core.bus import (
    AdsbTarget,
    AvionicsSensorBus,
    CockpitActuatorBus,
    FuelSelector,
    MagnetoPosition,
)
from leftseat.core.geo import (
    FT_PER_M,
    G_MPS2,
    MPS_TO_KT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    project_onto_segment_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM, NORCAL_VORS
from leftseat.core.obstacles import ObstacleCatalog
from leftseat.core.procedures import (
    InstrumentApproachProcedure,
    ProcedureCatalog,
    build_norcal_procedures,
)
from leftseat.core.radio import RadioIntent
from leftseat.core.terrain import TerrainGrid
from leftseat.core.tracon import TraconSectorCatalog, build_norcal_tracon_catalog
from leftseat.core.weight_balance import WeightAndBalanceConfig
from leftseat.pilot.control.approach import ApproachAndLandingController
from leftseat.pilot.control.ifr_procedures import InstrumentProcedureController
from leftseat.pilot.control.ils import IlsApproachController
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.mixture import MixtureLeaningController, estimate_density_altitude_ft
from leftseat.pilot.control.takeoff import TakeoffController
from leftseat.pilot.control.taxi import StanleyTaxiController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.control.traffic_avoidance import (
    Far91113TrafficSupervisor,
    GroundTrafficYieldAdvisor,
)
from leftseat.pilot.estimator import EstimatedState, StateEstimator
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
from leftseat.pilot.executive.emergencies import (
    AirborneCarbIceSupervisor,
    AirframeIcingSupervisor,
    AlternatorFailureSupervisor,
    EngineOutEmergencyNode,
    FuelBalanceSupervisor,
    MountainDowndraftSupervisor,
    WeatherDiversionAndIlsNode,
)
from leftseat.pilot.planner import (
    DiversionPlan,
    FlightPlan,
    GlideFootprintSolver,
    RouteWaypoint,
    build_flight_plan,
    is_metar_below_ils_minimums,
    is_metar_imc,
    plan_xc_route_3d,
    select_weather_diversion_alternate,
    select_wind_diversion_alternate,
)
from leftseat.pilot.radio import LLMRadioAdapter, RadioClient


def _adsb_runway_or_short_final_occupied(
    airport: Airport,
    runway_end_id: str,
    adsb_targets: tuple[AdsbTarget, ...],
) -> bool:
    """Zero-cheat ADS-B check for traffic on the runway or inside ~1.1 nm short final."""
    rwy, thr, _ = airport.get_runway_by_end(runway_end_id)
    for tgt in adsb_targets:
        if distance_m(tgt.lat_deg, tgt.lon_deg, airport.ref_lat_deg, airport.ref_lon_deg) > 10000.0:
            continue
        agl_ft = tgt.alt_msl_ft - thr.elevation_ft
        if agl_ft > 600.0:
            continue
        along_m, cross_m = rwy.local_frame(
            runway_end_id,
            tgt.lat_deg,
            tgt.lon_deg,
            airport.ref_lat_deg,
            airport.ref_lon_deg,
        )
        # On runway or short final (< 2,100 m out, aligned within +-220 m)
        if -120.0 <= along_m <= (rwy.length_m + 60.0) and abs(cross_m) <= 32.0 and agl_ft <= 200.0:
            return True
        if -2100.0 <= along_m < -120.0 and abs(cross_m) <= 220.0 and agl_ft <= 580.0:
            return True
    return False


def _adsb_traffic_ahead_for_spacing(
    airport: Airport,
    runway_end_id: str,
    adsb_targets: tuple[AdsbTarget, ...],
) -> bool:
    """Zero-cheat ADS-B check for traffic on base, final, or runway requiring downwind spacing."""
    rwy, thr, _ = airport.get_runway_by_end(runway_end_id)
    for tgt in adsb_targets:
        if distance_m(tgt.lat_deg, tgt.lon_deg, airport.ref_lat_deg, airport.ref_lon_deg) > 10000.0:
            continue
        agl_ft = tgt.alt_msl_ft - thr.elevation_ft
        if agl_ft > 1200.0:
            continue
        along_m, cross_m = rwy.local_frame(
            runway_end_id,
            tgt.lat_deg,
            tgt.lon_deg,
            airport.ref_lat_deg,
            airport.ref_lon_deg,
        )
        # Traffic on runway
        if -120.0 <= along_m <= (rwy.length_m + 60.0) and abs(cross_m) <= 32.0 and agl_ft <= 200.0:
            return True
        # Traffic on final or base leg heading toward runway
        if -3000.0 <= along_m < -120.0 and abs(cross_m) <= 950.0 and agl_ft <= 900.0:
            hdg_to_rwy = abs(heading_diff_deg(tgt.track_deg, thr.heading_true_deg))
            if hdg_to_rwy < 115.0:
                return True
    return False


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


class AtcTaxiClearanceNode(BTNode):
    """Requests Ground taxi clearance (towered) or broadcasts CTAF taxi advisory (non-towered)."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        runway_end_id: str,
        radio: RadioClient | None,
        use_atc: bool = False,
        timeout_s: float = 12.0,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.radio = radio
        self.use_atc = use_atc
        self.timeout_s = timeout_s
        self._t0: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        if not self.use_atc or self.radio is None:
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        now = bb.sensors.sim_time_s
        if self._t0 is None:
            self._t0 = now
            if self.airport.frequencies.towered:
                self.radio.transmit(
                    bb.actuators,
                    now,
                    self.airport,
                    "GROUND",
                    RadioIntent.REQ_TAXI,
                    runway_id=self.runway_end_id,
                )
                bb.log_event(f"ATC_REQ_TAXI_{self.airport.icao}")
            else:
                self.radio.transmit(
                    bb.actuators,
                    now,
                    self.airport,
                    "CTAF",
                    RadioIntent.CTAF_ADVISORY,
                    runway_id=self.runway_end_id,
                    phraseology=(
                        f"{self.airport.icao} traffic, {self.radio.callsign} taxiing from ramp "
                        f"to Runway {self.runway_end_id}."
                    ),
                )
                bb.log_event(f"CTAF_TAXI_{self.airport.icao}")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS

        if self.airport.icao.upper() in self.radio.state.taxi_cleared_airports:
            icao = self.airport.icao.upper()
            if self.radio.state.last_altimeter_inhg is not None:
                bb.actuators.kollsman_inhg = self.radio.state.last_altimeter_inhg
            assigned_route = self.radio.state.assigned_taxi_routes.get(icao, ())
            hold_short = self.radio.state.assigned_hold_short.get(icao, f"Runway {self.runway_end_id}")
            bb.assigned_taxi_route = list(assigned_route)
            # Mandatory AIM 4-3-18 taxi route & hold-short readback
            route_lbl = ", ".join(assigned_route) if assigned_route else "Alpha"
            self.radio.transmit(
                bb.actuators,
                now,
                self.airport,
                "GROUND",
                RadioIntent.READBACK,
                runway_id=self.runway_end_id,
                phraseology=(
                    f"Runway {self.runway_end_id}, taxi via {route_lbl}, "
                    f"hold short {hold_short}, {self.radio.callsign}."
                ),
                min_repeat_s=0.0,
            )
            bb.log_event(f"ATC_TAXI_CLEARED_{self.airport.icao}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        if now - self._t0 >= self.timeout_s:
            # Never hang indefinitely if offline without an AtcEngine attached
            bb.log_event(f"ATC_TAXI_FALLBACK_{self.airport.icao}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._t0 = None


class HighAltitudeTakeoffLeanNode(BTNode):
    """POH High-Density-Altitude Takeoff Mixture Leaning (DA > 3,000 ft, e.g. KTVL)."""

    def __init__(self, name: str = "HighAltitudeTakeoffLean") -> None:
        super().__init__(name)
        self._ctrl = MixtureLeaningController()
        self._stage = "INIT"
        self._t0: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        da_ft = estimate_density_altitude_ft(
            bb.sensors.altimeter_ft, bb.actuators.kollsman_inhg, bb.sensors.oat_c
        )
        if self._stage == "INIT":
            if da_ft <= MixtureLeaningController.DA_THRESHOLD_FT:
                bb.takeoff_mixture = 1.0
                bb.takeoff_mixture_leaned = False
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            self._stage = "SPOOL_UP"
            self._t0 = bb.sensors.sim_time_s
            self._ctrl.reset(initial_mixture=1.0)
            bb.phase = "RunupDiagnostics"
            bb.active_checklist = "HighAltitudeTakeoffLean"
            bb.actuators.parking_brake = True
            bb.actuators.carb_heat = False
            bb.actuators.mixture = 1.0
            bb.log_event(f"HIGH_DA_LEAN_START_{da_ft:.0f}FT")

        if self._stage == "SPOOL_UP":
            bb.actuators.parking_brake = True
            bb.actuators.throttle = min(0.76, bb.actuators.throttle + 0.35 * bb.dt)
            bb.actuators.mixture = 1.0
            if bb.sensors.tach_rpm >= 2000.0 or (self._t0 is not None and bb.sensors.sim_time_s - self._t0 >= 3.5):
                self._stage = "LEANING"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "LEANING":
            bb.actuators.parking_brake = True
            bb.actuators.throttle = 0.76
            st, done = self._ctrl.step_takeoff_lean(bb.sensors, bb.actuators, bb.dt)
            if done:
                bb.takeoff_mixture = st.commanded_mixture
                bb.takeoff_mixture_leaned = st.leaned
                bb.log_event(f"HIGH_DA_TAKEOFF_MIXTURE_LEANED_{st.commanded_mixture:.2f}")
                self._stage = "IDLE_RETURN"
                self._t0 = bb.sensors.sim_time_s
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Smooth throttle back to 1000 RPM taxi power while preserving best-power takeoff mixture
        bb.actuators.parking_brake = True
        bb.actuators.throttle = max(0.16, bb.actuators.throttle - 0.45 * bb.dt)
        bb.actuators.mixture = bb.takeoff_mixture
        if bb.sensors.tach_rpm <= 1250.0 or (self._t0 is not None and bb.sensors.sim_time_s - self._t0 >= 2.5):
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl.reset()
        self._stage = "INIT"
        self._t0 = None


class HoldShortClearanceNode(BTNode):
    """Holds short of active runway until ATC takeoff clearance AND ADS-B runway/final clear."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        runway_end_id: str,
        radio: RadioClient | None,
        use_atc: bool = False,
        min_pause_s: float = 2.0,
        max_wait_s: float = 180.0,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.radio = radio
        self.use_atc = use_atc
        self.min_pause_s = min_pause_s
        self.max_wait_s = max_wait_s
        self._t0: float | None = None
        self._tx_sent = False
        self._logged_wait = False

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        bb.actuators.parking_brake = True
        bb.actuators.throttle = 0.14
        bb.actuators.mixture = bb.takeoff_mixture

        if self._t0 is None:
            self._t0 = now
            self._tx_sent = False
            self._logged_wait = False

        elapsed = now - self._t0
        adsb_busy = _adsb_runway_or_short_final_occupied(
            self.airport, self.runway_end_id, bb.sensors.adsb_targets
        )

        if self.use_atc and self.radio is not None and not self._tx_sent:
            self._tx_sent = True
            if self.airport.frequencies.towered:
                self.radio.transmit(
                    bb.actuators,
                    now,
                    self.airport,
                    "TOWER",
                    RadioIntent.REQ_TAKEOFF,
                    runway_id=self.runway_end_id,
                )
                bb.log_event(f"ATC_REQ_TAKEOFF_RWY_{self.runway_end_id}")
            else:
                self.radio.transmit(
                    bb.actuators,
                    now,
                    self.airport,
                    "CTAF",
                    RadioIntent.CTAF_ADVISORY,
                    runway_id=self.runway_end_id,
                    phraseology=(
                        f"{self.airport.icao} traffic, {self.radio.callsign} holding short "
                        f"Runway {self.runway_end_id}, departing when clear."
                    ),
                )

        atc_cleared = True
        if self.use_atc and self.radio is not None and self.airport.frequencies.towered:
            key = (self.airport.icao.upper(), self.runway_end_id.upper())
            atc_cleared = key in self.radio.state.takeoff_cleared_keys
            # If neither cleared nor told to hold short after 8 s, re-request once
            if not atc_cleared and not self.radio.state.hold_short_active and elapsed > 8.0 and elapsed < 10.0:
                self.radio.transmit(
                    bb.actuators,
                    now,
                    self.airport,
                    "TOWER",
                    RadioIntent.REQ_TAKEOFF,
                    runway_id=self.runway_end_id,
                    min_repeat_s=5.0,
                )

        if adsb_busy or not atc_cleared:
            if not self._logged_wait and elapsed >= 1.5:
                self._logged_wait = True
                bb.atc_hold_short_waited = True
                bb.log_event(f"HOLDING_SHORT_FOR_TRAFFIC_RWY_{self.runway_end_id}")
            if elapsed < self.max_wait_s:
                self.last_status = Status.RUNNING
                return Status.RUNNING

        if elapsed < self.min_pause_s:
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self.use_atc and self.radio is not None and not self.airport.frequencies.towered:
            self.radio.transmit(
                bb.actuators,
                now,
                self.airport,
                "CTAF",
                RadioIntent.CTAF_ADVISORY,
                runway_id=self.runway_end_id,
                phraseology=(
                    f"{self.airport.icao} traffic, {self.radio.callsign} departing "
                    f"Runway {self.runway_end_id}."
                ),
                min_repeat_s=0.5,
            )

        self.reset()
        self.last_status = Status.SUCCESS
        return Status.SUCCESS

    def reset(self) -> None:
        super().reset()
        self._t0 = None
        self._tx_sent = False
        self._logged_wait = False


class TaxiRouteNode(BTNode):
    """Follows an explicit ATC or A* taxiway route with reactive ground-traffic yielding & rerouting."""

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
        radio: RadioClient | None = None,
        use_atc: bool = False,
        honor_assigned_route: bool = True,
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
        self.radio = radio
        self.use_atc = use_atc
        self.honor_assigned_route = honor_assigned_route
        self._ctrl: StanleyTaxiController | None = None
        self._yield_advisor = GroundTrafficYieldAdvisor()
        self._blocked_taxiways: set[str] = set()
        self._yield_logged = False

    def _build_controller(self, start_id: str, bb: PilotBlackboard, pref_twys: tuple[str, ...]) -> StanleyTaxiController:
        route = self.airport.route_a_star(
            start_id,
            self.goal_node_id,
            allow_runway=self.allow_runway,
            preferred_taxiways=pref_twys,
            blocked_taxiways=frozenset(self._blocked_taxiways),
        )
        bb.active_taxi_route = [n.id for n in route]
        return StanleyTaxiController(
            airport=self.airport,
            route=route,
            stop_before_m=self.stop_before_m,
            straight_speed_kt=self.straight_speed_kt,
            turn_speed_kt=self.turn_speed_kt,
            stop_at_end=self.stop_at_end,
            soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
        )

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        icao = self.airport.icao.upper()
        if self._ctrl is None:
            pref_twys: tuple[str, ...] = ()
            if self.honor_assigned_route and self.radio is not None and not self.allow_runway:
                pref_twys = self.radio.state.assigned_taxi_routes.get(icao, ())
                if pref_twys:
                    bb.assigned_taxi_route = list(pref_twys)
            self._ctrl = self._build_controller(self.start_node_id, bb, pref_twys)
            bb.phase = self.phase_name
            bb.active_checklist = self.phase_name
            bb.actuators.mixture = bb.takeoff_mixture if bb.takeoff_mixture_leaned else 1.0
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

        # Phase 11: 60 Hz Zero-Cheat Ground Traffic Yield & Head-On Blocker Dynamic Rerouting
        speed_cap_kt: float | None = None
        if bb.sensors.adsb_targets and not self.allow_runway:
            advice = self._yield_advisor.step(
                self.airport, est, self._ctrl.route, self._ctrl._seg_idx, bb.sensors.adsb_targets
            )
            bb.ground_traffic_yield_active = advice.yield_active
            if advice.yield_active:
                speed_cap_kt = advice.speed_cap_kt
                if advice.threat_callsign:
                    bb.traffic_alert_level = "RA" if (speed_cap_kt is not None and speed_cap_kt <= 0.05) else "TA"
                    bb.traffic_threat_callsign = advice.threat_callsign
                if not self._yield_logged:
                    self._yield_logged = True
                    bb.log_event(f"GROUND_TRAFFIC_YIELD_{advice.reason}_{advice.threat_callsign}")
                # Dynamic A* reroute onto parallel taxilane (e.g. Delta) when blocked head-on
                if (
                    advice.reason == "HEAD_ON_BLOCKER"
                    and advice.head_on_blocked_edge
                    and advice.head_on_blocked_edge not in self._blocked_taxiways
                ):
                    self._blocked_taxiways.add(advice.head_on_blocked_edge)
                    threat_tgt = next(
                        (t for t in bb.sensors.adsb_targets if t.callsign == advice.threat_callsign),
                        None,
                    )
                    cur_node = self.airport.nearest_node_id(est.lat_deg, est.lon_deg, exclude_runway=True)
                    cand_starts: list[str] = [cur_node]
                    for look_off in (1, 2):
                        if self._ctrl._seg_idx + look_off < len(self._ctrl.route):
                            nxt_id = self._ctrl.route[self._ctrl._seg_idx + look_off].id
                            if nxt_id not in cand_starts and nxt_id in self.airport.nodes:
                                cand_starts.append(nxt_id)
                    rerouted = False
                    for s_id in cand_starts:
                        try:
                            new_route = self.airport.route_a_star(
                                s_id,
                                self.goal_node_id,
                                allow_runway=False,
                                blocked_taxiways=frozenset(self._blocked_taxiways),
                            )
                            new_seq = self.airport.extract_taxiway_sequence(new_route)
                            if (
                                len(new_route) >= 2
                                and advice.head_on_blocked_edge not in new_seq
                            ):
                                # Never route directly through the blocking intruder
                                if threat_tgt is not None and any(
                                    distance_m(n.lat_deg, n.lon_deg, threat_tgt.lat_deg, threat_tgt.lon_deg) < 22.0
                                    for n in new_route
                                ):
                                    continue
                                # Keep smooth intermediate nodes already ahead on current route up to s_id
                                prefix: list[AirportNode] = []
                                if s_id in [n.id for n in self._ctrl.route[self._ctrl._seg_idx + 1 :]]:
                                    for n in self._ctrl.route[self._ctrl._seg_idx + 1 :]:
                                        if n.id == s_id:
                                            break
                                        prefix.append(n)
                                candidate_path = [*prefix, *new_route]
                                # Ensure we don't immediately reverse 180 deg across the ramp
                                target_check = (
                                    candidate_path[1]
                                    if distance_m(est.lat_deg, est.lon_deg, candidate_path[0].lat_deg, candidate_path[0].lon_deg) < 12.0
                                    else candidate_path[0]
                                )
                                brg_next = bearing_deg(
                                    est.lat_deg, est.lon_deg, target_check.lat_deg, target_check.lon_deg
                                )
                                if abs(heading_diff_deg(brg_next, est.heading_true_deg)) <= 115.0:
                                    # Keep current position cleanly anchored if > 4 m from candidate_path[0]
                                    if distance_m(est.lat_deg, est.lon_deg, candidate_path[0].lat_deg, candidate_path[0].lon_deg) > 4.0:
                                        start_anchor = AirportNode(
                                            id="_REROUTE_POS",
                                            node_type=NodeType.TAXIWAY,
                                            lat_deg=est.lat_deg,
                                            lon_deg=est.lon_deg,
                                        )
                                        full_route = [start_anchor, *candidate_path]
                                    else:
                                        full_route = candidate_path
                                    self._ctrl = StanleyTaxiController(
                                        airport=self.airport,
                                        route=full_route,
                                        stop_before_m=self.stop_before_m,
                                        straight_speed_kt=self.straight_speed_kt,
                                        turn_speed_kt=self.turn_speed_kt,
                                        stop_at_end=self.stop_at_end,
                                        soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
                                    )
                                    bb.active_taxi_route = [n.id for n in candidate_path]
                                    bb.log_event(f"GROUND_TRAFFIC_REROUTE_AVOID_{advice.head_on_blocked_edge}")
                                    speed_cap_kt = 3.2
                                    rerouted = True
                                    break
                        except Exception:
                            continue
                    if not rerouted:
                        # Allow re-trying once closer to a crossover vertex
                        self._blocked_taxiways.discard(advice.head_on_blocked_edge)
            else:
                self._yield_logged = False
        else:
            bb.ground_traffic_yield_active = False

        # Honor intermediate ATC taxiway hold-short instruction until CONTINUE_TAXI
        if self.use_atc and self.radio is not None and not self.allow_runway:
            hs_id = self.radio.state.assigned_hold_short.get(icao, "")
            if hs_id and hs_id in self.airport.nodes and not self.radio.state.continue_taxi_received:
                hs_node = self.airport.nodes[hs_id]
                d_hs = distance_m(est.lat_deg, est.lon_deg, hs_node.lat_deg, hs_node.lon_deg)
                if d_hs <= 22.0:
                    speed_cap_kt = 0.0
                    bb.ground_traffic_yield_active = True

        st = self._ctrl.step(est, bb.actuators, bb.dt, traffic_speed_cap_kt=speed_cap_kt)
        if st.arrived:
            bb.ground_traffic_yield_active = False
            bb.log_event(f"TAXI_ARRIVED_{self.goal_node_id}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl = None
        self._yield_advisor.reset()
        self._blocked_taxiways.clear()
        self._yield_logged = False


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
        obstacle_clearance_agl_ft: float = 50.0,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.runway_end_id = runway_end_id
        self.handoff_agl_ft = handoff_agl_ft
        self.obstacle_clearance_agl_ft = obstacle_clearance_agl_ft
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
                takeoff_mixture=bb.takeoff_mixture,
                obstacle_clearance_agl_ft=self.obstacle_clearance_agl_ft,
                field_ops_mode=bb.field_ops_mode,
                weight_scale_factor=self.estimator.state.weight_scale_factor,
            )
            bb.phase = "TakeoffRoll"
            bb.active_checklist = "TakeoffAndClimb"
            bb.log_event(f"TAKEOFF_ROLL_RWY_{self.runway_end_id}")
            self._last_sub = self._ctrl._subphase

        st = self._ctrl.step(self.estimator.state, bb.actuators, bb.dt)
        if st.subphase != self._last_sub:
            self._last_sub = st.subphase
            if st.subphase == "ROTATE":
                bb.log_event("TAKEOFF_ROTATE_55_KIAS")
            elif st.subphase == "GROUND_EFFECT_ACCEL":
                bb.log_event("SOFT_FIELD_GROUND_EFFECT_ACCEL")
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


class CrossCountryEnrouteNode(BTNode):
    """Flies Cross-Country Climb -> Peak-EGT Leaned Cruise -> TOD Descent -> Destination Pattern Entry.

    Seamlessly switches `StateEstimator` ENU reference to the destination airport upon arrival
    inside 8 nm, syncs destination METAR/altimeter, tunes destination ILS/COM, and hands off
    directly onto the destination left downwind leg.
    """

    def __init__(
        self,
        name: str,
        flight_plan: FlightPlan,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        radio: RadioClient | None = None,
        use_atc: bool = False,
        terrain: TerrainGrid | None = None,
        airspace: AirspaceCatalog | None = None,
        airports_catalog: dict[str, Airport] | None = None,
        avoid_class_b: bool = False,
    ) -> None:
        super().__init__(name)
        self.plan = flight_plan
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.radio = radio
        self.use_atc = use_atc
        self.terrain = terrain
        self.airspace = airspace
        self.airports_catalog = dict(airports_catalog) if airports_catalog else {}
        self.avoid_class_b = bool(avoid_class_b)

        self._waypoints: list[RouteWaypoint] = list(flight_plan.waypoints)
        self._mixture_ctrl = MixtureLeaningController()
        self._stage = "INIT"  # INIT -> CLIMB -> CRUISE -> DESCENT
        self._wp_idx = 0
        self._leg_start_lat = flight_plan.departure.ref_lat_deg
        self._leg_start_lon = flight_plan.departure.ref_lon_deg
        self._switched_ref = False
        self._inbound_called = False
        self._ils_tuned = False
        self._dest_baro_synced = False
        self._lean_logged = False
        self._cruise_stable_s = 0.0
        self._carb_heat_timer_s = 0.0
        self._carb_heat_cooldown_s = 0.0
        self._last_dg_sync_t = -1000.0
        self._level_unaccel_s = 0.0
        self._last_taws_t = -1000.0
        self._cached_terr_ahead_ft = -9999.0
        self._last_vec_taws_t = -1000.0
        self._cached_vec_terr_ft = -9999.0
        self._requested_airspace_icaos: set[str] = set()
        self._rerouted_bravo_icaos: set[str] = set()
        self._last_airspace_check_t = -10.0
        self._last_airspace_cap_t = -1000.0
        self._cached_airspace_cap_ft = 1e9
        self._cached_airspace_cap_key: tuple[bool, int] | None = None
        self._traffic_supervisor = Far91113TrafficSupervisor()
        self._avoid_was_active = False
        self._avoid_logged_callsign = ""
        self._vector_logged = False

    def _current_latlon(self) -> tuple[float, float]:
        est = self.estimator.state
        return self.estimator.airport.enu_to_latlon(est.east_m, est.north_m)

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        ac_lat, ac_lon = self._current_latlon()
        dest = self.plan.destination
        dest_pat_alt = dest.elevation_ft + dest.pattern_altitude_agl_ft

        if self._stage == "INIT":
            self._stage = "CLIMB"
            self._wp_idx = 0
            self._waypoints = list(self.plan.waypoints)
            # If starting airborne already past the departure climbout waypoint, advance straight to enroute leg
            if len(self._waypoints) >= 2:
                d_dep = distance_m(ac_lat, ac_lon, self.plan.departure.ref_lat_deg, self.plan.departure.ref_lon_deg)
                if d_dep > 3500.0:
                    self._wp_idx = 1
            self._leg_start_lat = ac_lat
            self._leg_start_lon = ac_lon
            self._mixture_ctrl.reset(initial_mixture=bb.takeoff_mixture)
            bb.phase = "Climb"
            bb.active_checklist = "CrossCountryClimb"
            bb.log_event(f"XC_DEPARTING_{self.plan.departure.icao}_TO_{dest.icao}")

        # Phase 9: Proactive 4.8 nm Class B/C airspace transition request & Dynamic Bravo-Denial 3D A* Reroute
        if self.airspace is not None and self.use_atc and self.radio is not None:
            now_t = bb.sensors.sim_time_s
            bb.bravo_cleared = bool(self.radio.state.bravo_cleared_icaos)
            # 1. Check if ATC denied Class B transition -> immediate in-flight 3D A* reroute!
            for denied_icao in sorted(self.radio.state.bravo_denied_icaos):
                if denied_icao not in self._rerouted_bravo_icaos:
                    self._rerouted_bravo_icaos.add(denied_icao)
                    self.avoid_class_b = True
                    # Preserve terminal pattern entry waypoints at the end of the plan
                    term_wps = [
                        w
                        for w in self._waypoints
                        if w.name.startswith(("OVERHEAD_", "TEARDROP_", "ENTRY45_", "DOWNWIND_"))
                    ]
                    if not term_wps:
                        term_wps = [self._waypoints[-1]]
                    goal_wp = term_wps[0]
                    new_astar = plan_xc_route_3d(
                        start_lat_deg=ac_lat,
                        start_lon_deg=ac_lon,
                        start_alt_msl_ft=est.alt_msl_ft,
                        goal_lat_deg=goal_wp.lat_deg,
                        goal_lon_deg=goal_wp.lon_deg,
                        goal_alt_msl_ft=dest_pat_alt,
                        preferred_cruise_alt_ft=self.plan.cruise_alt_msl_ft,
                        terrain=self.terrain,
                        airspace=self.airspace,
                        avoid_class_b=True,
                        avoid_class_c=False,
                        cleared_icaos=self.radio.state.charlie_comms_icaos,
                        min_terrain_clearance_ft=900.0,
                    )
                    self._waypoints = [*new_astar, *term_wps]
                    self._wp_idx = 0
                    self._leg_start_lat = ac_lat
                    self._leg_start_lon = ac_lon
                    bb.airspace_reroute_active = True
                    bb.log_event("ATC_BRAVO_DENIED_REROUTING_AROUND_SHELF")

            # 2. Look 4.8 nm ahead along current heading/leg for upcoming Class B / Class C boundaries
            if (now_t - self._last_airspace_check_t) >= 0.5:
                self._last_airspace_check_t = now_t
                look_hdg = est.track_true_deg if est.groundspeed_kt > 15.0 else est.heading_true_deg
                ue_l, un_l = heading_to_unit_en(look_hdg)
                look_lat, look_lon = enu_to_latlon(
                    4.8 * M_PER_NM * ue_l, 4.8 * M_PER_NM * un_l, ac_lat, ac_lon
                )
                probe_alt = max(est.alt_msl_ft, self.plan.cruise_alt_msl_ft) if not self.avoid_class_b else est.alt_msl_ft
                cleared_all = self.radio.state.bravo_cleared_icaos | self.radio.state.charlie_comms_icaos
                ahead_hits = self.airspace.segment_penetrations(
                    ac_lat,
                    ac_lon,
                    est.alt_msl_ft,
                    look_lat,
                    look_lon,
                    probe_alt,
                    avoid_class_b=(not self.avoid_class_b),
                    avoid_class_c=True,
                    cleared_icaos=cleared_all,
                    samples=10,
                    lateral_pad_m=200.0,
                    vertical_pad_ft=150.0,
                )
                for shelf in ahead_hits:
                    prim = (shelf.primary_icao or "").upper()
                    if not prim or prim in self._requested_airspace_icaos or prim in cleared_all:
                        continue
                    if shelf.airspace_class == AirspaceClass.B and self.avoid_class_b:
                        continue
                    # Under FAR 91.130, active Flight Following with TRACON already satisfies Class C two-way comms
                    if shelf.airspace_class == AirspaceClass.C and self.radio.state.radar_contact_active:
                        continue
                    if shelf.airspace_class in (AirspaceClass.B, AirspaceClass.C):
                        ap_ctrl = self.airports_catalog.get(prim)
                        if ap_ctrl is not None and ap_ctrl.frequencies.approach_mhz is not None:
                            self._requested_airspace_icaos.add(prim)
                            if self.radio.state.radar_contact_active and self.radio.state.active_sector_freq_mhz > 0.0:
                                # Request Class B clearance on active TRACON sector frequency (never leave sector freq!)
                                self.radio.transmit_on_freq(
                                    bb.actuators,
                                    now_t,
                                    self.radio.state.active_sector_freq_mhz,
                                    "NORCAL APPROACH",
                                    RadioIntent.REQ_AIRSPACE_TRANSITION,
                                    airport_icao=prim,
                                    min_repeat_s=4.0,
                                )
                            else:
                                self.radio.transmit(
                                    bb.actuators,
                                    now_t,
                                    ap_ctrl,
                                    "APPROACH",
                                    RadioIntent.REQ_AIRSPACE_TRANSITION,
                                    min_repeat_s=4.0,
                                )
                            bb.log_event(f"ATC_REQ_AIRSPACE_TRANSITION_{prim}")
                            break

        # Active route waypoint tracking (check both capture radius AND along-track passage
        # so L1 track_line never flies past a waypoint indefinitely)
        wp = self._waypoints[min(self._wp_idx, len(self._waypoints) - 1)]
        bb.active_waypoint = wp.name
        dist_to_wp_m = distance_m(ac_lat, ac_lon, wp.lat_deg, wp.lon_deg)
        dist_to_entry_m = distance_m(
            ac_lat, ac_lon, self.plan.pattern_entry_lat_deg, self.plan.pattern_entry_lon_deg
        )
        dist_to_dest_m = distance_m(ac_lat, ac_lon, dest.ref_lat_deg, dest.ref_lon_deg)

        e1_chk, n1_chk = self.estimator.airport.latlon_to_enu(self._leg_start_lat, self._leg_start_lon)
        e2_chk, n2_chk = self.estimator.airport.latlon_to_enu(wp.lat_deg, wp.lon_deg)
        along_leg_m, _, leg_len_m, _ = project_onto_segment_m(
            est.east_m, est.north_m, e1_chk, n1_chk, e2_chk, n2_chk
        )
        passed_wp = (leg_len_m > 100.0) and (along_leg_m >= leg_len_m - max(250.0, wp.capture_radius_m * 0.6))

        # Advance intermediate waypoints when captured or passed
        if self._wp_idx < len(self._waypoints) - 1 and (dist_to_wp_m <= wp.capture_radius_m or passed_wp):
            self._leg_start_lat = ac_lat if passed_wp else wp.lat_deg
            self._leg_start_lon = ac_lon if passed_wp else wp.lon_deg
            self._wp_idx += 1
            wp = self._waypoints[self._wp_idx]
            bb.log_event(f"XC_WAYPOINT_{wp.name}")
            e1_chk, n1_chk = self.estimator.airport.latlon_to_enu(self._leg_start_lat, self._leg_start_lon)
            e2_chk, n2_chk = self.estimator.airport.latlon_to_enu(wp.lat_deg, wp.lon_deg)
            along_leg_m, _, leg_len_m, _ = project_onto_segment_m(
                est.east_m, est.north_m, e1_chk, n1_chk, e2_chk, n2_chk
            )
            passed_wp = False

        # Switch estimator local ENU reference to destination airport within 14 km (~7.5 nm)
        if not self._switched_ref and dist_to_dest_m <= 14000.0:
            self._switched_ref = True
            self.estimator.set_reference_airport(dest)
            est = self.estimator.state
            bb.log_event(f"XC_REF_SWITCHED_{dest.icao}")

        # Sync destination METAR & tune destination ILS (if published) within 20 nm (37 km)
        if dist_to_dest_m <= 37000.0:
            if not self._ils_tuned:
                self._ils_tuned = True
                _, dst_thr, _ = dest.get_runway_by_end(self.plan.destination_runway_id)
                if dst_thr.ils is not None:
                    bb.actuators.nav_freq_mhz = dst_thr.ils.freq_mhz
                    bb.actuators.obs_deg = dst_thr.ils.course_mag_deg
                    bb.log_event(f"ILS_TUNED_{dst_thr.ils.ident}_{dst_thr.ils.freq_mhz:.2f}")

        if dist_to_dest_m <= 18500.0:
            if (
                not self._dest_baro_synced
                and bb.sensors.fisb_metar is not None
                and bb.sensors.fisb_metar.station_icao.upper() == dest.icao.upper()
            ):
                self._dest_baro_synced = True
                bb.actuators.kollsman_inhg = bb.sensors.fisb_metar.altimeter_inhg
                bb.log_event(f"DEST_ALTIMETER_SET_{bb.actuators.kollsman_inhg:.2f}")

            if (
                not self._inbound_called
                and self.use_atc
                and self.radio is not None
                and (not self.radio.state.radar_contact_active)
                and (not self.radio.state.radar_vector_active)
            ):
                self._inbound_called = True
                if dest.frequencies.towered:
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        dest,
                        "TOWER",
                        RadioIntent.REPORT_INBOUND,
                        runway_id=self.plan.destination_runway_id,
                    )
                    bb.log_event(f"ATC_INBOUND_{dest.icao}")
                else:
                    _, dst_thr_ctaf, _ = dest.get_runway_by_end(self.plan.destination_runway_id)
                    pat_lbl = "right" if dst_thr_ctaf.traffic_pattern == "RIGHT" else "left"
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        dest,
                        "CTAF",
                        RadioIntent.CTAF_ADVISORY,
                        runway_id=self.plan.destination_runway_id,
                        phraseology=(
                            f"{dest.icao} traffic, {self.radio.callsign} 10 miles inbound, "
                            f"entering {pat_lbl} downwind Runway {self.plan.destination_runway_id}."
                        ),
                    )
                    bb.log_event(f"CTAF_INBOUND_{dest.icao}")

        # Vertical profile state machine: CLIMB -> CRUISE -> DESCENT
        # Respect under-shelf altitude steps (`wp.is_shelf_step`) so A* under-Bravo legs never climb into a shelf!
        in_pattern_entry_wp = wp.name.startswith(("OVERHEAD_", "TEARDROP_", "ENTRY45_", "DOWNWIND_"))
        is_enroute_shelf_step = wp.is_shelf_step and (not in_pattern_entry_wp)
        cruise_alt = wp.target_alt_msl_ft if is_enroute_shelf_step else self.plan.cruise_alt_msl_ft

        # Zero-cheat published-chart overhead airspace ceiling guard (4 Hz refresh):
        # Never climb up into an overhead forbidden Class B / Restricted shelf floor during leg transitions.
        airspace_alt_cap_ft = 1e9
        if self.airspace is not None:
            cleared_all = (
                (self.radio.state.bravo_cleared_icaos | self.radio.state.charlie_comms_icaos)
                if (self.use_atc and self.radio is not None)
                else frozenset()
            )
            cap_key = (self.avoid_class_b, len(cleared_all))
            cap_t = bb.sensors.sim_time_s
            if (
                abs(cap_t - self._last_airspace_cap_t) >= 0.25
                or cap_key != self._cached_airspace_cap_key
            ):
                self._last_airspace_cap_t = cap_t
                self._cached_airspace_cap_key = cap_key
                cap_ft = 1e9
                look_hdg_cap = est.track_true_deg if est.groundspeed_kt > 15.0 else est.heading_true_deg
                ue_c, un_c = heading_to_unit_en(look_hdg_cap)
                for d_probe_m in (0.0, 2800.0, 5600.0):
                    p_lat, p_lon = (
                        (ac_lat, ac_lon)
                        if d_probe_m == 0.0
                        else enu_to_latlon(d_probe_m * ue_c, d_probe_m * un_c, ac_lat, ac_lon)
                    )
                    for shelf in self.airspace.shelves:
                        if shelf.airspace_class == AirspaceClass.B:
                            if (not self.avoid_class_b) or ((shelf.primary_icao or "").upper() in cleared_all):
                                continue
                        elif shelf.airspace_class == AirspaceClass.RESTRICTED:
                            pass
                        else:
                            continue
                        if shelf.floor_is_surface or shelf.floor_msl_ft <= 500.0:
                            continue
                        if shelf.contains_2d(p_lat, p_lon, lateral_pad_m=500.0):
                            if est.alt_msl_ft < shelf.floor_msl_ft + 150.0:
                                cap_ft = min(cap_ft, shelf.floor_msl_ft - 250.0)
                self._cached_airspace_cap_ft = cap_ft
            airspace_alt_cap_ft = self._cached_airspace_cap_ft
        cruise_alt = min(cruise_alt, airspace_alt_cap_ft)
        if bb.icing_ceiling_msl_ft is not None:
            cruise_alt = min(cruise_alt, max(dest_pat_alt, bb.icing_ceiling_msl_ft))
        near_terminal_entry = (
            wp.name.startswith(("OVERHEAD_", "TEARDROP_", "DOWNWIND_"))
            and dist_to_dest_m <= 6500.0
        )
        if self._stage == "CLIMB":
            if dist_to_entry_m <= self.plan.top_of_descent_dist_m or near_terminal_entry:
                self._stage = "DESCENT"
                bb.phase = "ApproachAndLanding"
                bb.active_checklist = "CrossCountryDescent"
                bb.log_event(f"XC_TOP_OF_DESCENT_{dest.icao}")
            elif est.alt_msl_ft >= cruise_alt - 65.0:
                self._stage = "CRUISE"
                self._cruise_stable_s = 0.0
                bb.active_checklist = "CruiseNavigation"
                bb.log_event(f"XC_LEVEL_CRUISE_{cruise_alt:.0f}FT")
        elif self._stage == "CRUISE":
            if (
                not is_enroute_shelf_step
                and abs(est.alt_msl_ft - self.plan.cruise_alt_msl_ft) < 60.0
                and abs(est.ias_kt - self.plan.cruise_ias_kt) < 7.0
            ):
                self._cruise_stable_s += bb.dt
                if self._cruise_stable_s >= 1.5 and bb.phase != "CruiseNavigation":
                    bb.phase = "CruiseNavigation"
            elif is_enroute_shelf_step and bb.phase == "CruiseNavigation":
                bb.phase = "Climb"
            if dist_to_entry_m <= self.plan.top_of_descent_dist_m or near_terminal_entry:
                self._stage = "DESCENT"
                bb.phase = "ApproachAndLanding"
                bb.active_checklist = "CrossCountryDescent"
                bb.log_event(f"XC_TOP_OF_DESCENT_{dest.icao}")

        # Longitudinal, mixture, and lighting control per stage
        if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
            bb.actuators.flaps_detent_deg = 0
        bb.actuators.landing_light = False

        # Phase 11: 60 Hz Zero-Cheat FAR 91.113 Airborne Traffic Avoidance & TRACON Radar Vector Tracking
        # Evaluated BEFORE CLIMB/CRUISE/DESCENT so `self.tecs.step()` runs strictly ONCE per 60 Hz tick!
        leg_bearing_true = bearing_deg(ac_lat, ac_lon, wp.lat_deg, wp.lon_deg) if dist_to_wp_m > 50.0 else est.heading_true_deg
        vec_active = bool(
            self.use_atc
            and self.radio is not None
            and self.radio.state.radar_vector_active
            and self.radio.state.vector_heading_mag_deg is not None
        )
        vec_hdg_true = (
            wrap_360(self.radio.state.vector_heading_mag_deg + self.estimator.airport.mag_variation_deg)
            if (vec_active and self.radio is not None and self.radio.state.vector_heading_mag_deg is not None)
            else None
        )
        avoid_cmd = self._traffic_supervisor.step(
            est=est,
            adsb_targets=bb.sensors.adsb_targets,
            nominal_track_deg=vec_hdg_true if vec_hdg_true is not None else leg_bearing_true,
            min_agl_ft=450.0,
        )
        bb.traffic_alert_level = avoid_cmd.alert_level
        bb.traffic_threat_callsign = avoid_cmd.threat_callsign
        bb.traffic_cpa_nm = avoid_cmd.cpa_nm
        bb.traffic_cpa_time_s = avoid_cmd.cpa_time_s
        bb.traffic_avoidance_active = avoid_cmd.active

        if avoid_cmd.active and avoid_cmd.avoid_heading_true_deg is not None:
            bb.phase = "TrafficAvoidance"
            bb.active_checklist = f"FAR91113_{avoid_cmd.geometry}"
            if not self._avoid_was_active or avoid_cmd.threat_callsign != self._avoid_logged_callsign:
                self._avoid_was_active = True
                self._avoid_logged_callsign = avoid_cmd.threat_callsign
                bb.log_event(f"FAR91113_AVOID_{avoid_cmd.geometry}_{avoid_cmd.threat_callsign}")
            avoid_alt = cruise_alt + avoid_cmd.avoid_alt_offset_ft
            avoid_alt = min(avoid_alt, airspace_alt_cap_ft)
            if self.terrain is not None:
                avoid_alt = max(avoid_alt, self.terrain.elevation_ft(ac_lat, ac_lon) + 700.0)
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=self.plan.cruise_ias_kt,
                target_alt_ft=avoid_alt,
                min_vs_fpm=-500.0,
                max_vs_fpm=650.0,
                min_pitch_deg=-5.0,
                max_pitch_deg=10.0,
            )
            self.lateral.track_heading(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_heading_true_deg=avoid_cmd.avoid_heading_true_deg,
                max_bank_deg=25.0,
            )
            self.last_status = Status.RUNNING
            return Status.RUNNING
        elif self._avoid_was_active:
            self._avoid_was_active = False
            self._avoid_logged_callsign = ""
            # Re-anchor active L1 leg from current position so re-intercept is crisp and smooth
            self._leg_start_lat = ac_lat
            self._leg_start_lon = ac_lon
            self._cruise_stable_s = 0.0
            bb.log_event("FAR91113_TRAFFIC_CLEAR_RESUMING_COURSE")
            if self._stage == "CRUISE":
                bb.phase = (
                    "CruiseNavigation"
                    if abs(est.alt_msl_ft - self.plan.cruise_alt_msl_ft) < 55.0
                    else "Climb"
                )

        if vec_active and vec_hdg_true is not None and self.radio is not None:
            bb.phase = "RadarVectors"
            bb.active_checklist = "TerminalRadarVectors"
            if not self._vector_logged:
                self._vector_logged = True
                bb.log_event(f"TRACON_RADAR_VECTORS_HDG_{int(round(self.radio.state.vector_heading_mag_deg or 0)):03d}")
            vec_alt = (
                self.radio.state.vector_alt_msl_ft
                if self.radio.state.vector_alt_msl_ft is not None
                else cruise_alt
            )
            # Zero-cheat TAWS terrain-corridor floor guard along assigned vector heading (2 Hz refresh)
            if self.terrain is not None and dist_to_dest_m > 3.5 * M_PER_NM:
                if (bb.sensors.sim_time_s - self._last_vec_taws_t) >= 0.5:
                    self._last_vec_taws_t = bb.sensors.sim_time_s
                    ue_v, un_v = heading_to_unit_en(vec_hdg_true)
                    look_v_lat, look_v_lon = enu_to_latlon(3.0 * M_PER_NM * ue_v, 3.0 * M_PER_NM * un_v, ac_lat, ac_lon)
                    self._cached_vec_terr_ft = self.terrain.max_elevation_along_segment_ft(
                        ac_lat, ac_lon, look_v_lat, look_v_lon, samples=10, corridor_half_width_deg=0.012
                    )
                taws_floor = self._cached_vec_terr_ft + 650.0
                if vec_alt < taws_floor:
                    vec_alt = taws_floor
            dest_mix = 1.0 if dest.elevation_ft < 3000.0 else max(0.72, bb.takeoff_mixture)
            bb.actuators.mixture = min(dest_mix, bb.actuators.mixture + 0.08 * bb.dt)
            bb.actuators.carb_heat = vec_alt < est.alt_msl_ft - 150.0
            vec_ias = 82.0 if dist_to_dest_m <= 24000.0 else self.plan.cruise_ias_kt
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=vec_ias,
                target_alt_ft=vec_alt,
                min_vs_fpm=-700.0,
                max_vs_fpm=650.0,
                min_pitch_deg=-6.5,
                max_pitch_deg=9.5,
            )
            self.lateral.track_heading(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_heading_true_deg=vec_hdg_true,
                max_bank_deg=22.0,
            )
            # Check ILS / Final Approach capture gate once TRACON issues CLEARED_ILS / CLEARED_APPROACH
            if self.radio.state.vector_cleared_approach:
                dst_rwy_obj, dst_thr_v, _ = dest.get_runway_by_end(self.plan.destination_runway_id)
                al_v, cr_v = dst_rwy_obj.local_frame(
                    self.plan.destination_runway_id, ac_lat, ac_lon, dest.ref_lat_deg, dest.ref_lon_deg
                )
                loc_close = (est.ils_valid and abs(est.ils_loc_dots) <= 2.1) or (abs(cr_v) <= 2200.0 and al_v <= -4000.0)
                if dst_thr_v.ils is not None:
                    if loc_close:
                        self.radio.state.radar_vector_active = False
                        self.radio.state.vector_cleared_approach = False
                        self.estimator.set_reference_airport(dest)
                        bb.ils_approach_active = True
                        bb.actuators.carb_heat = False
                        bb.log_event(f"TRACON_VECTOR_CAPTURED_ILS_{dest.icao}_{self.plan.destination_runway_id}")
                        self.reset()
                        self.last_status = Status.SUCCESS
                        return Status.SUCCESS
                elif loc_close or dist_to_dest_m <= 16500.0:
                    # Non-ILS runway cleared for visual/RNAV approach: release vectors & resume approach/pattern
                    self.radio.state.radar_vector_active = False
                    self.radio.state.vector_cleared_approach = False
                    self._leg_start_lat = ac_lat
                    self._leg_start_lon = ac_lon
                    self._wp_idx = len(self._waypoints) - 1
                    bb.actuators.carb_heat = False
                    bb.log_event(f"TRACON_VECTOR_RELEASED_APPROACH_{dest.icao}_{self.plan.destination_runway_id}")
            self.last_status = Status.RUNNING
            return Status.RUNNING
        else:
            self._vector_logged = False

        if self._stage == "CLIMB":
            bb.actuators.carb_heat = False
            bb.actuators.mixture = bb.takeoff_mixture
            climb_ias = 75.0 if est.flaps_deg > 12.0 else 76.0
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=climb_ias,
                target_alt_ft=cruise_alt,
                min_vs_fpm=150.0,
                max_vs_fpm=750.0,
                min_pitch_deg=0.0,
                max_pitch_deg=11.5,
                min_throttle=0.95,
                max_throttle=1.0,
                speed_priority=True,
            )
        elif self._stage == "CRUISE":
            # Zero-cheat cruise carburetor icing detection & clearing:
            # High throttle with sagging RPM in cool/moist air indicates venturi ice constriction.
            # Never interrupt an active Peak-EGT leaning sweep, and allow a short settle cooldown
            # after turning carb heat off so intake density recovers before re-checking.
            if self._carb_heat_timer_s > 0.0:
                self._carb_heat_timer_s = max(0.0, self._carb_heat_timer_s - bb.dt)
                bb.actuators.carb_heat = True
                if self._carb_heat_timer_s <= 0.0:
                    self._carb_heat_cooldown_s = 12.0
            else:
                bb.actuators.carb_heat = False
                if self._carb_heat_cooldown_s > 0.0:
                    self._carb_heat_cooldown_s = max(0.0, self._carb_heat_cooldown_s - bb.dt)
                if (
                    not self._mixture_ctrl.is_sweeping
                    and self._carb_heat_cooldown_s <= 0.0
                    and est.oat_c < 25.0
                    and est.ias_kt > 70.0
                    and (
                        (bb.actuators.throttle >= 0.82 and est.rpm < 2130.0)
                        or (bb.actuators.throttle >= 0.92 and est.rpm < 2200.0)
                    )
                ):
                    self._carb_heat_timer_s = 22.0
                    bb.actuators.carb_heat = True
                    bb.log_event("CRUISE_CARB_ICE_DETECTED_HEAT_ON")

            if not bb.actuators.carb_heat:
                lean_sensors = (
                    replace(bb.sensors, altimeter_ft=est.alt_msl_ft)
                    if est.static_port_blocked
                    else bb.sensors
                )
                mix_st = self._mixture_ctrl.step_cruise_lean(lean_sensors, bb.actuators, bb.dt)
                if mix_st.leaned and not self._lean_logged:
                    self._lean_logged = True
                    bb.cruise_mixture_leaned = True
                    bb.log_event(f"CRUISE_MIXTURE_LEANED_PEAK_EGT_{mix_st.commanded_mixture:.2f}")
            cruise_ias = self.plan.cruise_ias_kt
            if est.flaps_deg > 12.0:
                cruise_ias = min(cruise_ias, 75.0)
            elif est.flaps_deg > 2.0:
                cruise_ias = min(cruise_ias, 98.0)
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=cruise_ias,
                target_alt_ft=cruise_alt,
                min_vs_fpm=-500.0,
                max_vs_fpm=500.0,
                min_pitch_deg=-5.0,
                max_pitch_deg=9.0,
            )
            # Periodic POH DG-to-compass sync during straight & level cruise
            level_steady = (
                abs(est.roll_deg) < 2.5
                and abs(est.yaw_rate_dps) < 1.2
                and abs(est.ias_dot_mps2) < 0.25
                and abs(est.vsi_fpm) < 150.0
            )
            if level_steady:
                self._level_unaccel_s += bb.dt
            else:
                self._level_unaccel_s = max(0.0, self._level_unaccel_s - 2.0 * bb.dt)
            if (
                self._level_unaccel_s >= 3.5
                and (bb.sensors.sim_time_s - self._last_dg_sync_t) >= 180.0
            ):
                delta_deg = heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)
                if abs(delta_deg) <= 6.0:
                    bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg
                    self._last_dg_sync_t = bb.sensors.sim_time_s
                    bb.log_event("XC_CRUISE_DG_SYNCED")
                else:
                    bb.actuators.dg_sync_heading_deg = None
            else:
                bb.actuators.dg_sync_heading_deg = None
        else:
            # Smooth Top-of-Descent to destination pattern altitude
            # Sync DG only once leveled & unaccelerated (avoid compass errors during active descent/turns)
            desc_steady = (
                abs(est.roll_deg) < 2.5
                and abs(est.yaw_rate_dps) < 1.2
                and abs(est.ias_dot_mps2) < 0.22
                and abs(est.vsi_fpm) < 150.0
            )
            if desc_steady:
                self._level_unaccel_s += bb.dt
            else:
                self._level_unaccel_s = max(0.0, self._level_unaccel_s - 2.0 * bb.dt)
            if (
                self._level_unaccel_s >= 3.0
                and (bb.sensors.sim_time_s - self._last_dg_sync_t) >= 120.0
            ):
                delta_deg = heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)
                if abs(delta_deg) <= 6.0:
                    bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg
                    self._last_dg_sync_t = bb.sensors.sim_time_s
                    bb.log_event("XC_DESCENT_DG_SYNCED")
                else:
                    bb.actuators.dg_sync_heading_deg = None
            else:
                bb.actuators.dg_sync_heading_deg = None
            # Enrich mixture smoothly during descent (toward 1.0 at low elevation, best-power at high)
            dest_mix = 1.0 if dest.elevation_ft < 3000.0 else max(0.72, bb.takeoff_mixture)
            bb.actuators.mixture = min(dest_mix, bb.actuators.mixture + 0.08 * bb.dt)
            # Apply carb heat when descending with reduced power
            bb.actuators.carb_heat = est.alt_msl_ft > dest_pat_alt + 120.0
            frac = max(
                0.0,
                min(1.0, (dist_to_entry_m - 1200.0) / max(1500.0, self.plan.top_of_descent_dist_m - 1200.0)),
            )
            target_alt = dest_pat_alt + frac * max(0.0, cruise_alt - dest_pat_alt)
            # Honor Overhead-Teardrop midfield +500 ft crossing altitude floor
            if wp.name.startswith(("OVERHEAD_", "TEARDROP_OUT_")):
                target_alt = max(target_alt, wp.target_alt_msl_ft)
            target_alt = min(target_alt, airspace_alt_cap_ft)
            # Zero-cheat TAWS terrain-clearance floor during mountain descents (2 Hz refresh)
            if self.terrain is not None and dist_to_dest_m > 2200.0:
                if (bb.sensors.sim_time_s - self._last_taws_t) >= 0.5:
                    self._last_taws_t = bb.sensors.sim_time_s
                    look_dist_m = min(dist_to_wp_m, 4500.0)
                    if dist_to_wp_m > 100.0:
                        f_look = look_dist_m / dist_to_wp_m
                        look_lat = ac_lat + f_look * (wp.lat_deg - ac_lat)
                        look_lon = ac_lon + f_look * (wp.lon_deg - ac_lon)
                    else:
                        look_lat, look_lon = ac_lat, ac_lon
                    self._cached_terr_ahead_ft = self.terrain.max_elevation_along_segment_ft(
                        ac_lat, ac_lon, look_lat, look_lon, samples=12, corridor_half_width_deg=0.012
                    )
                clr_pad_ft = 650.0 if dist_to_dest_m > 4000.0 else 350.0
                target_alt = max(target_alt, self._cached_terr_ahead_ft + clr_pad_ft)
            desc_ias = 75.0 if est.flaps_deg > 12.0 else 90.0
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=desc_ias,
                target_alt_ft=target_alt,
                min_vs_fpm=-700.0 if (target_alt < est.alt_msl_ft - 350.0) else -550.0,
                max_vs_fpm=450.0,
                min_pitch_deg=-6.5,
                max_pitch_deg=9.0,
            )

        # Lateral L1 guidance along active leg in current estimator ENU frame
        e1, n1 = self.estimator.airport.latlon_to_enu(self._leg_start_lat, self._leg_start_lon)
        e2, n2 = self.estimator.airport.latlon_to_enu(wp.lat_deg, wp.lon_deg)
        self.lateral.track_line(
            est=est,
            actuators=bb.actuators,
            dt=bb.dt,
            e1=e1,
            n1=n1,
            e2=e2,
            n2=n2,
            l1_period_s=22.0,
            l1_damping=0.90,
            min_l1_m=180.0,
            max_bank_deg=22.0,
        )

        # Hand off to destination pattern once arriving at (or passing) final DOWNWIND entry waypoint
        if self._wp_idx == len(self._waypoints) - 1 and (dist_to_entry_m <= 850.0 or passed_wp):
            if not self._switched_ref:
                self._switched_ref = True
                self.estimator.set_reference_airport(dest)
            bb.actuators.carb_heat = False
            bb.actuators.dg_sync_heading_deg = None
            bb.log_event(f"XC_ARRIVED_PATTERN_{dest.icao}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._mixture_ctrl.reset()
        self._waypoints = list(self.plan.waypoints)
        self._stage = "INIT"
        self._wp_idx = 0
        self._switched_ref = False
        self._inbound_called = False
        self._ils_tuned = False
        self._dest_baro_synced = False
        self._lean_logged = False
        self._cruise_stable_s = 0.0
        self._carb_heat_timer_s = 0.0
        self._carb_heat_cooldown_s = 0.0
        self._last_dg_sync_t = -1000.0
        self._level_unaccel_s = 0.0
        self._last_taws_t = -1000.0
        self._cached_terr_ahead_ft = -9999.0
        self._last_vec_taws_t = -1000.0
        self._cached_vec_terr_ft = -9999.0
        self._requested_airspace_icaos.clear()
        self._rerouted_bravo_icaos.clear()
        self._last_airspace_check_t = -10.0
        self._last_airspace_cap_t = -1000.0
        self._cached_airspace_cap_ft = 1e9
        self._cached_airspace_cap_key = None
        self._traffic_supervisor.reset()
        self._avoid_was_active = False
        self._avoid_logged_callsign = ""
        self._vector_logged = False


class PatternAndLandingNode(BTNode):
    """Flies Left Traffic Pattern + Cruise Downwind + Spacing + Stabilized Approach + Flare + Rollout.

    Automatically handles:
    - Downwind spacing extensions (`EXTEND_DOWNWIND` from Tower or ADS-B pattern traffic)
    - Go-Arounds from Tower directive, ADS-B runway incursion, or 200 ft Stabilized Gate
      by climbing back to pattern altitude and re-sequencing into Left Crosswind.
    """

    DOWNWIND_CROSS_M = -1150.0   # 0.62 nm left downwind offset
    BASE_ALONG_M = -2550.0       # 1.38 nm final intercept (460 ft AGL on 3.0 deg GS)
    MAX_EXTEND_ALONG_M = -4600.0 # Safe outer bound for downwind spacing extension
    BASE_ALT_AGL_FT = 465.0

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        runway_end_id: str = "31",
        start_on_downwind: bool = False,
        radio: RadioClient | None = None,
        use_atc: bool = False,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.runway_end_id = runway_end_id
        self.start_on_downwind = start_on_downwind
        self.radio = radio
        self.use_atc = use_atc
        self.runway, self.thr, self.opp = airport.get_runway_by_end(runway_end_id)
        self._pat_side: float = 1.0 if self.thr.traffic_pattern == "RIGHT" else -1.0
        self._downwind_cross_m: float = self._pat_side * abs(self.DOWNWIND_CROSS_M)
        self._pat_label: str = "RIGHT" if self._pat_side > 0 else "LEFT"

        self._stage = "INIT"
        self._xwind_along_m = 1300.0
        self._base_along_m = self.BASE_ALONG_M
        self._approach: ApproachAndLandingController | None = None
        self._cruise_stable_s = 0.0
        self._level_unaccel_s = 0.0
        self._downwind_dg_synced = False
        self._downwind_reported = False
        self._final_reported = False
        self._spacing_extended = False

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

    def _pattern_mixture(self, bb: PilotBlackboard) -> float:
        est = self.estimator.state
        da_ft = estimate_density_altitude_ft(est.alt_msl_ft, bb.actuators.kollsman_inhg, est.oat_c)
        if self.airport.elevation_ft >= 3000.0 and bb.takeoff_mixture_leaned:
            return bb.takeoff_mixture
        if da_ft >= 3050.0:
            # C172P POH Section 4: lean above 3,000 ft density altitude (e.g., O22/KPVF/KGOO pattern)
            return max(0.76, min(0.87, 1.0 - 0.000048 * (da_ft - 1000.0)))
        return 1.0

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        along_m, cross_m = self._rwy_local()
        pat_alt_msl = self.airport.elevation_ft + self.airport.pattern_altitude_agl_ft
        bb.pattern_alt_msl_ft = pat_alt_msl
        rwy_hdg = self.thr.heading_true_deg
        downwind_hdg = wrap_360(rwy_hdg + 180.0)
        pat_mix = self._pattern_mixture(bb)

        if self._stage == "INIT":
            self._base_along_m = self.BASE_ALONG_M
            self._downwind_reported = False
            self._final_reported = False
            self._spacing_extended = False
            self._cruise_stable_s = 0.0
            self._level_unaccel_s = 0.0
            if self.start_on_downwind:
                self._xwind_along_m = max(1250.0, along_m + 100.0)
                self._stage = "DOWNWIND_CRUISE"
                bb.active_checklist = "TrafficPattern"
                bb.log_event(f"PATTERN_{self._pat_label}_DOWNWIND_{self.airport.icao}")
            else:
                self._xwind_along_m = max(1150.0, along_m + 180.0)
                self._stage = "CROSSWIND"
                bb.phase = "Climb"
                bb.active_checklist = "TrafficPattern"
                bb.log_event(f"PATTERN_{self._pat_label}_CROSSWIND")

        # 1. CROSSWIND (Left or Right per published threshold traffic_pattern)
        if self._stage == "CROSSWIND":
            e1, n1 = self._enu(self._xwind_along_m, 0.0)
            e2, n2 = self._enu(self._xwind_along_m, self._downwind_cross_m)
            if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
                bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = pat_mix
            bb.actuators.landing_light = False
            xwind_ias = 78.0 if est.alt_msl_ft < pat_alt_msl - 80.0 else bb.cruise_ias_kt
            if est.flaps_deg > 12.0:
                xwind_ias = min(xwind_ias, 75.0)
            elif est.flaps_deg > 2.0:
                xwind_ias = min(xwind_ias, 98.0)
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=xwind_ias,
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
            vg = max(25.0, est.groundspeed_mps)
            turn_lead = max(260.0, min(420.0, 1.05 * (vg * vg) / (G_MPS2 * math.tan(math.radians(20.0)))))
            if (cross_m * self._pat_side) >= (abs(self._downwind_cross_m) - turn_lead):
                self._stage = "DOWNWIND_CRUISE"
                self._cruise_stable_s = 0.0
                self._level_unaccel_s = 0.0
                bb.log_event(f"PATTERN_{self._pat_label}_DOWNWIND")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 2. DOWNWIND CRUISE (level at pattern altitude, 90 KIAS)
        if self._stage == "DOWNWIND_CRUISE":
            e1, n1 = self._enu(self._xwind_along_m, self._downwind_cross_m)
            e2, n2 = self._enu(self.MAX_EXTEND_ALONG_M, self._downwind_cross_m)
            if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
                bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = pat_mix
            dw_ias = bb.cruise_ias_kt
            if est.flaps_deg > 12.0:
                dw_ias = min(dw_ias, 75.0)
            elif est.flaps_deg > 2.0:
                dw_ias = min(dw_ias, 98.0)
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=dw_ias,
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

            # Report midfield downwind to Tower or CTAF
            if not self._downwind_reported and self.use_atc and self.radio is not None and along_m <= 650.0:
                self._downwind_reported = True
                if self.airport.frequencies.towered:
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        self.airport,
                        "TOWER",
                        RadioIntent.REPORT_DOWNWIND,
                        runway_id=self.runway_end_id,
                    )
                    bb.log_event(f"ATC_REPORT_DOWNWIND_RWY_{self.runway_end_id}")
                else:
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        self.airport,
                        "CTAF",
                        RadioIntent.CTAF_ADVISORY,
                        runway_id=self.runway_end_id,
                        phraseology=(
                            f"{self.airport.icao} traffic, {self.radio.callsign} midfield {self._pat_label.lower()} "
                            f"downwind Runway {self.runway_end_id}."
                        ),
                    )

            # Enter official CruiseNavigation phase once rolled out & stabilized on local pattern downwind
            alt_ok = abs(est.alt_msl_ft - pat_alt_msl) < 50.0
            ias_ok = abs(est.ias_kt - bb.cruise_ias_kt) < 6.0
            trk_ok = abs(heading_diff_deg(downwind_hdg, est.track_true_deg)) < 6.0
            lat_ok = abs(cross_m - self._downwind_cross_m) < 40.0
            if (not bb.is_cross_country) and alt_ok and ias_ok and trk_ok and lat_ok:
                self._cruise_stable_s += bb.dt
                if self._cruise_stable_s >= 1.5 and bb.phase != "CruiseNavigation":
                    bb.phase = "CruiseNavigation"
                    bb.log_event("CRUISE_DOWNWIND_ESTABLISHED")

            # POH Before-Landing DG-to-compass sync when wings-level & unaccelerated
            # (gentle decay prevents brief Dryden gusts from resetting progress, while the
            # instantaneous sync trigger requires low bank/accel so UNOS/ANDS errors are < 0.5 deg)
            level_steady = (
                abs(est.roll_deg) < 2.8
                and abs(est.yaw_rate_dps) < 1.4
                and abs(est.ias_dot_mps2) < 0.25
                and abs(est.vsi_fpm) < 180.0
                and (bb.is_cross_country or (alt_ok and ias_ok and trk_ok and lat_ok))
            )
            if level_steady:
                self._level_unaccel_s += bb.dt
            else:
                self._level_unaccel_s = max(0.0, self._level_unaccel_s - 1.5 * bb.dt)

            sync_now_ok = (
                abs(est.roll_deg) < 1.5
                and abs(est.yaw_rate_dps) < 0.8
                and abs(est.ias_dot_mps2) < 0.16
                and abs(est.vsi_fpm) < 140.0
            )
            sync_wait = 3.5
            sync_max_delta = 6.0
            if (not self._downwind_dg_synced) and self._level_unaccel_s >= sync_wait and sync_now_ok:
                delta_deg = heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)
                if abs(delta_deg) <= sync_max_delta:
                    bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg
                    self._downwind_dg_synced = True
                    bb.log_event("BEFORE_LANDING_DG_SYNCED")
                else:
                    bb.actuators.dg_sync_heading_deg = None
            else:
                bb.actuators.dg_sync_heading_deg = None

            # Abeam threshold -> begin configured descent
            if along_m <= 50.0:
                bb.actuators.dg_sync_heading_deg = None
                self._stage = "DOWNWIND_DESCENT"
                bb.phase = "ApproachAndLanding"
                bb.active_checklist = "BeforeLanding"
                bb.log_event("ABEAM_THRESHOLD_CARB_HEAT_ON_FLAPS_10")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 3. DOWNWIND DESCENT (Abeam threshold -> Base turn, with ATC / ADS-B spacing extension!)
        if self._stage == "DOWNWIND_DESCENT":
            e1, n1 = self._enu(200.0, self._downwind_cross_m)
            e2, n2 = self._enu(self.MAX_EXTEND_ALONG_M - 500.0, self._downwind_cross_m)
            bb.actuators.carb_heat = True
            bb.actuators.landing_light = True
            bb.actuators.mixture = pat_mix
            if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0 and est.ias_kt < 98.0:
                bb.actuators.flaps_detent_deg = max(bb.actuators.flaps_detent_deg, 10)

            # Smooth descent schedule along downwind from pattern alt -> 680 ft AGL (hold 680 ft if extended)
            frac = max(0.0, min(1.0, (50.0 - along_m) / (50.0 - self.BASE_ALONG_M)))
            target_alt = pat_alt_msl - frac * (pat_alt_msl - (self.thr.elevation_ft + 680.0))
            dw_desc_ias = 75.0 if est.flaps_deg > 12.0 else 78.0
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=dw_desc_ias,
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

            # Check ATC EXTEND_DOWNWIND or own-ship ADS-B pattern traffic ahead on base/final
            atc_extend = (
                self.use_atc
                and self.radio is not None
                and self.radio.state.extend_downwind_active
            )
            adsb_extend = _adsb_traffic_ahead_for_spacing(
                self.airport, self.runway_end_id, bb.sensors.adsb_targets
            )
            need_spacing = (atc_extend or adsb_extend) and (along_m > self.MAX_EXTEND_ALONG_M)

            if along_m <= self.BASE_ALONG_M + turn_lead:
                if need_spacing:
                    if not self._spacing_extended:
                        self._spacing_extended = True
                        bb.pattern_downwind_extended = True
                        bb.log_event("PATTERN_EXTENDING_DOWNWIND_FOR_SPACING")
                else:
                    self._base_along_m = min(self.BASE_ALONG_M, along_m - turn_lead)
                    if self._spacing_extended:
                        bb.log_event("PATTERN_SPACING_CLEAR_TURNING_BASE")
                    self._stage = "BASE"
                    bb.log_event(f"PATTERN_{self._pat_label}_BASE_FLAPS_20")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 4. BASE: slow < 80 KIAS, staged flaps (POH crosswind cap), align with 3.0 deg glideslope
        if self._stage == "BASE":
            e1, n1 = self._enu(self._base_along_m, self._downwind_cross_m)
            e2, n2 = self._enu(self._base_along_m, 0.0)
            bb.actuators.carb_heat = True
            bb.actuators.landing_light = True
            bb.actuators.mixture = pat_mix
            ue, un = heading_to_unit_en(rwy_hdg)
            re, rn = un, -ue
            w_cross_kt = abs(est.wind_east_mps * re + est.wind_north_mps * rn) * MPS_TO_KT
            if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
                base_flap_cap = 10 if w_cross_kt > 10.0 else 20
                desired_flaps = bb.actuators.flaps_detent_deg
                if est.ias_kt < 80.0:
                    desired_flaps = max(desired_flaps, base_flap_cap)
                elif est.ias_kt < 98.0:
                    desired_flaps = max(desired_flaps, 10)
                if est.ias_kt > 82.5 and desired_flaps > 10:
                    desired_flaps = 10
                bb.actuators.flaps_detent_deg = desired_flaps

            # Scale base altitude to match 3.0 deg glideslope if downwind was extended for spacing
            dist_final_m = max(1800.0, 80.0 - self._base_along_m)
            base_agl = max(
                self.BASE_ALT_AGL_FT,
                min(850.0, dist_final_m * math.tan(math.radians(3.0)) * 3.28084),
            )
            base_alt_msl = self.thr.elevation_ft + base_agl
            no_flap_base = (est.flaps_inoperable or est.bus_voltage_v < 16.0) and est.flaps_deg < 5.0
            base_ias = 75.0 if (no_flap_base or est.flaps_deg > 12.0) else 70.0
            self.tecs.step(
                est=est,
                actuators=bb.actuators,
                dt=bb.dt,
                target_ias_kt=base_ias,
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

            vg = max(24.0, est.groundspeed_mps)
            turn_lead = max(260.0, min(460.0, 1.15 * (vg * vg) / (G_MPS2 * math.tan(math.radians(18.0)))))
            if (cross_m * self._pat_side) <= turn_lead:
                self._stage = "FINAL_AND_ROLLOUT"
                self._approach = ApproachAndLandingController(
                    airport=self.airport,
                    runway_end_id=self.runway_end_id,
                    tecs=self.tecs,
                    lateral=self.lateral,
                    approach_mixture=pat_mix,
                    field_ops_mode=bb.field_ops_mode,
                    wet_runway=bb.wet_runway_active,
                )
                bb.log_event(f"PATTERN_TURNING_FINAL_RWY_{self.runway_end_id}")
                if self.use_atc and self.radio is not None and not self._final_reported:
                    self._final_reported = True
                    if self.airport.frequencies.towered:
                        self.radio.transmit(
                            bb.actuators,
                            bb.sensors.sim_time_s,
                            self.airport,
                            "TOWER",
                            RadioIntent.REPORT_FINAL,
                            runway_id=self.runway_end_id,
                        )
                    else:
                        self.radio.transmit(
                            bb.actuators,
                            bb.sensors.sim_time_s,
                            self.airport,
                            "CTAF",
                            RadioIntent.CTAF_ADVISORY,
                            runway_id=self.runway_end_id,
                            phraseology=(
                                f"{self.airport.icao} traffic, {self.radio.callsign} turning final "
                                f"Runway {self.runway_end_id}, full stop."
                            ),
                        )
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # 5. FINAL -> STABILIZED GATE -> FLARE -> ROLLOUT (or GO-AROUND -> re-sequence / divert!)
        assert self._approach is not None
        prev_sub = self._approach.subphase
        atc_go_around = bool(self.use_atc and self.radio is not None and self.radio.consume_go_around_directive())
        app_st = self._approach.step(
            est=est,
            actuators=bb.actuators,
            dt=bb.dt,
            adsb_targets=bb.sensors.adsb_targets,
            allow_go_around=True,
            atc_go_around=atc_go_around,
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
                if app_st.go_around_reason == "WIND_SHEAR_ESCAPE":
                    bb.wind_shear_escape_triggered = True
                bb.log_event(f"GO_AROUND_{app_st.go_around_reason}")
                if self.use_atc and self.radio is not None:
                    fac = "TOWER" if self.airport.frequencies.towered else "CTAF"
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        self.airport,
                        fac,
                        RadioIntent.REPORT_GO_AROUND,
                        runway_id=self.runway_end_id,
                        min_repeat_s=2.0,
                    )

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
            # Re-sequence cleanly into Left Crosswind (never skip straight to downwind on go-around)
            self._approach = None
            self.start_on_downwind = False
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
        self._downwind_reported = False
        self._final_reported = False
        self._spacing_extended = False


class RunwayExitAndTaxiToParkingNode(BTNode):
    """Selects the next reachable runway exit, clears runway, and taxis via A* back to parking."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        estimator: StateEstimator,
        runway_end_id: str = "31",
        parking_node_id: str = "PARK_1",
        radio: RadioClient | None = None,
        use_atc: bool = False,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.estimator = estimator
        self.runway_end_id = runway_end_id
        self.parking_node_id = parking_node_id
        self.radio = radio
        self.use_atc = use_atc
        self.runway, self.thr, _ = airport.get_runway_by_end(runway_end_id)

        self._stage = "INIT"
        self._runway_ctrl: StanleyTaxiController | None = None
        self._taxi_ctrl: StanleyTaxiController | None = None
        self._exit_node_id: str = "RWY_EXIT_MID"
        self._clear_reported = False
        self._blackout_stop_s = 0.0
        self._yield_advisor = GroundTrafficYieldAdvisor()
        self._arrival_route_applied = False
        self._blocked_taxiways: set[str] = set()

    def _select_runway_exit(self, along_m: float) -> str:
        """Select the next forward runway exit node with a smooth taxiway exit angle."""
        rwy_hdg = self.thr.heading_true_deg
        forward_smooth: list[tuple[float, str]] = []
        any_exit: list[tuple[float, str]] = []

        for nid, node in self.airport.nodes.items():
            if node.node_type not in (NodeType.RUNWAY_EXIT, NodeType.RUNWAY_THRESHOLD):
                continue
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
            # In total electrical blackout or GPS-denied ops (no GPS for narrow taxiway A* tracking),
            # brake smoothly to a safe stop on the runway centerline rather than blind taxiing.
            if bb.electrical_blackout_detected or (not est.valid_position) or (not est.gps_valid):
                self._stage = "BLACKOUT_STOP"
                bb.phase = "RolloutAndExit"
                bb.actuators.throttle = 0.0
                bb.log_event(
                    "ELECTRICAL_BLACKOUT_STOPPING_ON_RUNWAY"
                    if bb.electrical_blackout_detected
                    else "GPS_DENIED_STOPPING_ON_RUNWAY"
                )

        if self._stage == "BLACKOUT_STOP":
            bb.actuators.throttle = 0.0
            bb.actuators.aileron = 0.0
            bb.actuators.elevator = 0.0
            hdg_err = heading_diff_deg(self.thr.heading_true_deg, est.heading_true_deg)
            bb.actuators.rudder = max(-0.65, min(0.65, 0.055 * hdg_err - 0.03 * est.yaw_rate_dps))
            if est.raw_pitot_ias_kt <= 10.0 and est.groundspeed_kt <= 2.0:
                self._blackout_stop_s += bb.dt
                if self._blackout_stop_s >= 1.5:
                    bb.actuators.left_brake = 0.0
                    bb.actuators.right_brake = 0.0
                    bb.actuators.parking_brake = True
                    bb.flight_completed = True
                    bb.log_event("ELECTRICAL_BLACKOUT_STOPPED_SAFE")
                    self.reset()
                    self.last_status = Status.SUCCESS
                    return Status.SUCCESS
            else:
                self._blackout_stop_s = 0.0
                bb.actuators.parking_brake = False
                bb.actuators.left_brake = 0.75
                bb.actuators.right_brake = 0.75
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "INIT":
            self._exit_node_id = self._select_runway_exit(along_m)
            self._clear_reported = False
            bb.selected_exit_node = self._exit_node_id
            bb.phase = "RolloutAndExit"
            bb.actuators.flaps_detent_deg = 0
            bb.actuators.carb_heat = False
            bb.actuators.mixture = (
                bb.takeoff_mixture if (self.airport.elevation_ft >= 3000.0 and bb.takeoff_mixture_leaned) else 1.0
            )

            exit_node = self.airport.nodes[self._exit_node_id]
            exit_e, exit_n = self.airport.node_enu(self._exit_node_id)
            dist_to_exit = math.hypot(exit_e - est.east_m, exit_n - est.north_m)

            if dist_to_exit > 8.0:
                start_node = AirportNode(
                    id="_ROLLOUT_POS",
                    node_type=NodeType.RUNWAY_EXIT,
                    lat_deg=lat,
                    lon_deg=lon,
                )
                roll_spd = 10.5 if dist_to_exit > 250.0 else 7.8
                self._runway_ctrl = StanleyTaxiController(
                    airport=self.airport,
                    route=[start_node, exit_node],
                    stop_before_m=0.0,
                    straight_speed_kt=roll_spd,
                    turn_speed_kt=2.8,
                    stop_at_end=False,
                    soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
                )
                self._stage = "ROLL_TO_EXIT"
                bb.log_event(f"ROLLING_TO_RUNWAY_EXIT_{self._exit_node_id}")
            else:
                self._start_taxi_to_parking(bb)
                self._stage = "TAXI_TO_PARKING"

        if self._stage == "ROLL_TO_EXIT":
            assert self._runway_ctrl is not None
            st = self._runway_ctrl.step(est, bb.actuators, bb.dt)
            if st.remaining_dist_m < 50.0 and est.groundspeed_kt > 3.0:
                bb.actuators.throttle = 0.0
                brk = min(0.65, max(0.32, (est.groundspeed_kt - 2.4) * 0.30))
                bb.actuators.left_brake = brk
                bb.actuators.right_brake = brk
            if st.arrived or st.remaining_dist_m <= 2.2:
                self._start_taxi_to_parking(bb)
                self._stage = "TAXI_TO_PARKING"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        assert self._taxi_ctrl is not None
        # Phase 11: Apply explicit ATC arrival taxi route once TAXI_TO_PARKING arrives
        icao = self.airport.icao.upper()
        if (
            self._clear_reported
            and not self._arrival_route_applied
            and self.use_atc
            and self.radio is not None
            and icao in self.radio.state.taxi_to_parking_airports
        ):
            self._arrival_route_applied = True
            assigned_arr = self.radio.state.assigned_taxi_routes.get(icao, ())
            if assigned_arr:
                bb.assigned_taxi_route = list(assigned_arr)
                cur_seq = self.airport.extract_taxiway_sequence(self._taxi_ctrl.route)
                if cur_seq != assigned_arr:
                    cur_node = self.airport.nearest_node_id(est.lat_deg, est.lon_deg, exclude_runway=True)
                    try:
                        new_route = self.airport.route_a_star(
                            cur_node,
                            self.parking_node_id,
                            allow_runway=False,
                            preferred_taxiways=assigned_arr,
                            blocked_taxiways=frozenset(self._blocked_taxiways),
                        )
                        if len(new_route) >= 2:
                            full_route = new_route
                            if distance_m(est.lat_deg, est.lon_deg, new_route[0].lat_deg, new_route[0].lon_deg) > 4.0:
                                full_route = [
                                    AirportNode(
                                        id="_REROUTE_POS",
                                        node_type=NodeType.TAXIWAY,
                                        lat_deg=est.lat_deg,
                                        lon_deg=est.lon_deg,
                                    ),
                                    *new_route,
                                ]
                            self._taxi_ctrl = StanleyTaxiController(
                                airport=self.airport,
                                route=full_route,
                                stop_before_m=0.0,
                                straight_speed_kt=7.2,
                                turn_speed_kt=2.8,
                                stop_at_end=True,
                                soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
                            )
                            bb.active_taxi_route = [n.id for n in new_route]
                    except Exception:
                        pass

        # Phase 11: 60 Hz Zero-Cheat Ground Traffic Yield on arrival taxi
        speed_cap_kt: float | None = None
        if bb.sensors.adsb_targets and abs(cross_m) >= max(24.0, self.runway.width_m * 0.5 + 6.0):
            advice = self._yield_advisor.step(
                self.airport, est, self._taxi_ctrl.route, self._taxi_ctrl._seg_idx, bb.sensors.adsb_targets
            )
            bb.ground_traffic_yield_active = advice.yield_active
            if advice.yield_active:
                speed_cap_kt = advice.speed_cap_kt
                if advice.reason == "HEAD_ON_BLOCKER" and advice.head_on_blocked_edge and advice.head_on_blocked_edge not in self._blocked_taxiways:
                    self._blocked_taxiways.add(advice.head_on_blocked_edge)
                    cur_node = self.airport.nearest_node_id(est.lat_deg, est.lon_deg, exclude_runway=True)
                    try:
                        new_route = self.airport.route_a_star(
                            cur_node,
                            self.parking_node_id,
                            allow_runway=False,
                            blocked_taxiways=frozenset(self._blocked_taxiways),
                        )
                        if len(new_route) >= 2:
                            full_route = new_route
                            if distance_m(est.lat_deg, est.lon_deg, new_route[0].lat_deg, new_route[0].lon_deg) > 4.0:
                                full_route = [
                                    AirportNode(
                                        id="_REROUTE_POS",
                                        node_type=NodeType.TAXIWAY,
                                        lat_deg=est.lat_deg,
                                        lon_deg=est.lon_deg,
                                    ),
                                    *new_route,
                                ]
                            self._taxi_ctrl = StanleyTaxiController(
                                airport=self.airport,
                                route=full_route,
                                stop_before_m=0.0,
                                straight_speed_kt=7.2,
                                turn_speed_kt=2.8,
                                stop_at_end=True,
                                soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
                            )
                            bb.active_taxi_route = [n.id for n in new_route]
                            speed_cap_kt = 3.2
                            bb.log_event(f"ARRIVAL_TAXI_REROUTE_AVOID_{advice.head_on_blocked_edge}")
                    except Exception:
                        pass
        else:
            bb.ground_traffic_yield_active = False

        st = self._taxi_ctrl.step(est, bb.actuators, bb.dt, traffic_speed_cap_kt=speed_cap_kt)
        clear_dist_m = max(26.0, self.runway.width_m * 0.5 + 8.0)
        if bb.actuators.landing_light and abs(cross_m) >= clear_dist_m:
            bb.actuators.landing_light = False
            bb.actuators.strobe_lights = False
            bb.actuators.taxi_light = True
            bb.log_event("CLEAR_OF_RUNWAY_TAXI_TO_PARKING")
            if self.use_atc and self.radio is not None and not self._clear_reported:
                self._clear_reported = True
                if self.airport.frequencies.towered:
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        self.airport,
                        "GROUND",
                        RadioIntent.REPORT_CLEAR_RUNWAY,
                        runway_id=self.runway_end_id,
                    )
                else:
                    self.radio.transmit(
                        bb.actuators,
                        bb.sensors.sim_time_s,
                        self.airport,
                        "CTAF",
                        RadioIntent.CTAF_ADVISORY,
                        runway_id=self.runway_end_id,
                        phraseology=(
                            f"{self.airport.icao} traffic, {self.radio.callsign} clear of "
                            f"Runway {self.runway_end_id}, taxiing to ramp."
                        ),
                    )

        if st.arrived:
            bb.ground_traffic_yield_active = False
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
            soft_surface=(bb.field_ops_mode == "SOFT_FIELD"),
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
        self._clear_reported = False
        self._blackout_stop_s = 0.0
        self._yield_advisor.reset()
        self._arrival_route_applied = False
        self._blocked_taxiways.clear()


class VectoredIlsApproachNode(BTNode):
    """Captures & flies precision ILS approach after TRACON terminal radar vectors (`CLEARED_ILS`)."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        runway_end_id: str,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        radio: RadioClient | None = None,
        use_atc: bool = False,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.runway_end_id = runway_end_id
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.radio = radio
        self.use_atc = use_atc
        self._ctrl: IlsApproachController | None = None
        self._final_called = False

    def tick(self, bb: PilotBlackboard) -> Status:
        est = self.estimator.state
        act = bb.actuators
        if self._ctrl is None:
            self.estimator.set_reference_airport(self.airport)
            rwy, thr, _ = self.airport.get_runway_by_end(self.runway_end_id)
            if thr.ils is not None:
                act.nav_freq_mhz = thr.ils.freq_mhz
                act.obs_deg = thr.ils.course_mag_deg
            iaf_e, iaf_n = rwy.enu_from_local(
                self.runway_end_id, -11000.0, 0.0, self.airport.ref_lat_deg, self.airport.ref_lon_deg
            )
            iaf_lat, iaf_lon = self.airport.enu_to_latlon(iaf_e, iaf_n)
            iaf_alt = (
                bb.vector_alt_msl_ft
                if bb.vector_alt_msl_ft is not None
                else max(thr.elevation_ft + 2000.0, est.alt_msl_ft)
            )
            app_mix = (
                bb.takeoff_mixture
                if (self.airport.elevation_ft >= 3000.0 and bb.takeoff_mixture_leaned)
                else (0.78 if self.airport.elevation_ft >= 3000.0 else 1.0)
            )
            self._ctrl = IlsApproachController(
                airport=self.airport,
                runway_end_id=self.runway_end_id,
                ils=thr.ils,
                tecs=self.tecs,
                lateral=self.lateral,
                iaf_lat_deg=iaf_lat,
                iaf_lon_deg=iaf_lon,
                iaf_alt_msl_ft=iaf_alt,
                approach_mixture=app_mix,
            )
            self._ctrl._subphase = "LOC_CAPTURE"
            bb.phase = "InstrumentApproach"
            bb.active_checklist = f"ILS_{self.airport.icao}_{self.runway_end_id}"
            bb.log_event(f"VECTORED_ILS_APPROACH_{self.airport.icao}_{self.runway_end_id}")

        prev_sub = self._ctrl.subphase
        atc_ga = bool(self.use_atc and self.radio is not None and self.radio.consume_go_around_directive())
        st = self._ctrl.step(
            est=est,
            actuators=act,
            dt=bb.dt,
            adsb_targets=bb.sensors.adsb_targets,
            allow_go_around=False,
            atc_go_around=atc_ga,
        )
        bb.ils_loc_captured = bb.ils_loc_captured or st.loc_captured
        bb.ils_gs_captured = bb.ils_gs_captured or st.gs_captured
        if st.subphase != prev_sub:
            bb.log_event(f"VECTORED_ILS_STAGE_{st.subphase}")
            if st.subphase == "ILS_TRACK" and not self._final_called and self.use_atc and self.radio is not None:
                self._final_called = True
                if self.airport.frequencies.towered:
                    self.radio.transmit(
                        act,
                        est.sim_time_s,
                        self.airport,
                        "TOWER",
                        RadioIntent.REPORT_FINAL,
                        runway_id=self.runway_end_id,
                    )

        if st.exit_ready:
            bb.ils_approach_active = False
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl = None
        self._final_called = False


class InstrumentApproachAndHoldNode(BTNode):
    """Flies published RNAV (GPS) LPV/LNAV or GPS-denied VOR/DME approaches, holds & missed-approach holds."""

    def __init__(
        self,
        name: str,
        airport: Airport,
        procedure: InstrumentApproachProcedure,
        estimator: StateEstimator,
        tecs: TECSController,
        lateral: L1LateralController,
        radio: RadioClient | None = None,
        use_atc: bool = False,
        hold_at_iaf_circuits: int = 0,
        missed_hold_circuits: int = 1,
    ) -> None:
        super().__init__(name)
        self.airport = airport
        self.procedure = procedure
        self.estimator = estimator
        self.tecs = tecs
        self.lateral = lateral
        self.radio = radio
        self.use_atc = use_atc
        self.hold_at_iaf_circuits = max(0, int(hold_at_iaf_circuits))
        self.missed_hold_circuits = max(1, int(missed_hold_circuits))

        self._ctrl: InstrumentProcedureController | None = None
        self._approach_requested = False
        self._missed_reported = False
        self._gps_lost_logged = False
        self._downgrade_logged = False
        self._hold_reported_circuits = 0
        self._baro_synced = False

    def tick(self, bb: PilotBlackboard) -> Status:
        if self._ctrl is None:
            self.estimator.set_reference_airport(self.airport)
            app_mix = (
                bb.takeoff_mixture
                if (self.airport.elevation_ft >= 3000.0 and bb.takeoff_mixture_leaned)
                else (0.78 if self.airport.elevation_ft >= 3000.0 else 1.0)
            )
            self._ctrl = InstrumentProcedureController(
                airport=self.airport,
                procedure=self.procedure,
                tecs=self.tecs,
                lateral=self.lateral,
                approach_mixture=app_mix,
                hold_at_iaf_circuits=self.hold_at_iaf_circuits,
                missed_hold_circuits=self.missed_hold_circuits,
            )
            bb.phase = "InstrumentApproach"
            bb.active_checklist = f"IFR_{self.procedure.approach_type.value}"
            bb.active_procedure_id = self.procedure.id
            bb.log_event(f"IFR_PROCEDURE_ACTIVE_{self.procedure.id}")

        est = self.estimator.state
        now_t = bb.sensors.sim_time_s

        # Sync destination Kollsman altimeter from FIS-B METAR or ATC
        if (
            not self._baro_synced
            and bb.sensors.fisb_metar is not None
            and bb.sensors.fisb_metar.station_icao.upper() == self.airport.icao.upper()
        ):
            self._baro_synced = True
            bb.actuators.kollsman_inhg = bb.sensors.fisb_metar.altimeter_inhg
            bb.log_event(f"IFR_ALTIMETER_SET_{bb.actuators.kollsman_inhg:.2f}")

        if not self._approach_requested and self.use_atc and self.radio is not None:
            self._approach_requested = True
            if self.airport.frequencies.approach_mhz is not None:
                self.radio.transmit(
                    bb.actuators,
                    now_t,
                    self.airport,
                    "APPROACH",
                    RadioIntent.REQ_APPROACH,
                    runway_id=self.procedure.runway_end_id,
                    procedure_id=self.procedure.id,
                )
                bb.log_event(f"ATC_REQ_APPROACH_{self.procedure.id}")

        atc_hold = bool(self.use_atc and self.radio is not None and self.radio.state.hold_active)
        atc_ga = bool(self.use_atc and self.radio is not None and self.radio.consume_go_around_directive())

        st = self._ctrl.step(
            est=est,
            actuators=bb.actuators,
            dt=bb.dt,
            adsb_targets=bb.sensors.adsb_targets,
            atc_hold_active=atc_hold,
            atc_go_around=atc_ga,
        )

        bb.active_procedure_id = self.procedure.id
        bb.active_waypoint = st.active_fix
        bb.nav_cdi_source = st.nav_cdi_source
        bb.nav_cdi_dots = st.cdi_dots
        bb.nav_gp_dots = st.gp_dots if st.gp_valid else 0.0
        bb.holding_active = st.holding_active
        bb.holding_fix = st.holding_fix
        bb.holding_entry_type = st.holding_entry_type
        bb.lpv_downgraded_to_lnav = st.downgraded_to_lnav

        if st.downgraded_to_lnav and not self._downgrade_logged:
            self._downgrade_logged = True
            bb.log_event("LPV_DOWNGRADED_TO_LNAV")

        if st.rnav_gps_lost and not self._gps_lost_logged:
            self._gps_lost_logged = True
            bb.log_event("RNAV_GPS_LOST_MISSED_APPROACH")

        if st.subphase == "COURSE_REVERSAL_HOLD" and st.holding_status is not None:
            bb.phase = "HoldingPattern"
            bb.active_checklist = "HoldingPattern"
            # Report established on the inbound leg of each circuit (AIM 5-3-3) so ATC
            # can clear the approach prior to fix passage for a clean single-circuit release.
            in_circuit_idx = st.holding_status.circuits_completed + 1
            if (
                st.holding_status.subphase == "INBOUND"
                and in_circuit_idx > self._hold_reported_circuits
                and self.use_atc
                and self.radio is not None
                and self.airport.frequencies.approach_mhz is not None
            ):
                self._hold_reported_circuits = in_circuit_idx
                self.radio.transmit(
                    bb.actuators,
                    now_t,
                    self.airport,
                    "APPROACH",
                    RadioIntent.REPORT_ESTABLISHED_HOLD,
                    runway_id=self.procedure.runway_end_id,
                    fix_name=st.holding_fix,
                    procedure_id=self.procedure.id,
                    min_repeat_s=4.0,
                )
        elif st.subphase == "MISSED_APPROACH":
            bb.phase = "MissedApproach"
            bb.active_checklist = "MissedApproach"
            if not self._missed_reported:
                self._missed_reported = True
                bb.log_event(f"MISSED_APPROACH_{self.procedure.id}")
                if self.use_atc and self.radio is not None:
                    fac = "APPROACH" if self.airport.frequencies.approach_mhz is not None else "CTAF"
                    self.radio.transmit(
                        bb.actuators,
                        now_t,
                        self.airport,
                        fac,
                        RadioIntent.REPORT_MISSED_APPROACH,
                        runway_id=self.procedure.runway_end_id,
                        fix_name=self.procedure.missed_hold.fix_name,
                        procedure_id=self.procedure.id,
                        min_repeat_s=3.0,
                    )
        elif st.subphase == "MISSED_HOLD":
            bb.phase = "HoldingPattern"
            bb.active_checklist = "MissedApproachHold"
            bb.missed_approach_hold_active = True
            if st.holding_status is not None and st.holding_status.established:
                bb.log_event(f"MISSED_APPROACH_HOLD_ESTABLISHED_{st.holding_fix}")
        elif st.subphase == "FINAL_LANDING":
            if st.approach_status is not None and st.approach_status.subphase == "ROLLOUT":
                bb.phase = "RolloutAndExit"
                bb.active_checklist = "AfterLanding"
            else:
                bb.phase = "ApproachAndLanding"
                bb.active_checklist = f"IFR_{st.active_mode}_Final"
        else:
            bb.phase = "InstrumentApproach"
            bb.active_checklist = f"IFR_{st.active_mode}"

        if st.missed_hold_complete:
            bb.outcome = "MISSED_APPROACH_HOLD_ESTABLISHED"
            bb.log_event(f"MISSED_HOLD_CIRCUIT_COMPLETE_{st.holding_fix}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        if st.exit_ready:
            bb.phase = "RolloutAndExit"
            bb.holding_active = False
            bb.log_event(f"IFR_LANDING_COMPLETE_{self.procedure.id}")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._ctrl = None
        self._approach_requested = False
        self._missed_reported = False
        self._gps_lost_logged = False
        self._downgrade_logged = False
        self._hold_reported_circuits = 0
        self._baro_synced = False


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
    flight_plan: FlightPlan | None = None,
    radio: RadioClient | None = None,
    use_atc: bool = False,
    obstacle_clearance_agl_ft: float = 50.0,
    terrain: TerrainGrid | None = None,
    airspace: AirspaceCatalog | None = None,
    airports_catalog: dict[str, Airport] | None = None,
    avoid_class_b: bool = False,
    approach_procedure: InstrumentApproachProcedure | None = None,
    hold_at_iaf_circuits: int = 0,
) -> BTNode:
    """Build the complete Gate-to-Gate or Cross-Country Flight Behavior Tree."""
    dest_airport = flight_plan.destination if flight_plan is not None else airport
    dest_runway_id = flight_plan.destination_runway_id if flight_plan is not None else runway_end_id
    dest_parking_id = flight_plan.destination_parking_id if flight_plan is not None else parking_node_id
    is_xc = bool(flight_plan is not None and flight_plan.is_cross_country)

    def _before_takeoff_check(bb: PilotBlackboard) -> Status:
        bb.phase = "HoldShort"
        bb.active_checklist = "BeforeTakeoff"
        bb.actuators.parking_brake = True
        bb.actuators.flaps_detent_deg = 0
        bb.actuators.mixture = bb.takeoff_mixture
        bb.actuators.carb_heat = False
        bb.actuators.landing_light = True
        bb.actuators.strobe_lights = True
        bb.actuators.taxi_light = False
        bb.log_event("BEFORE_TAKEOFF_CHECKLIST_COMPLETE")
        return Status.SUCCESS

    def _sync_dg_at_hold_short(bb: PilotBlackboard) -> Status:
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

    airborne_steps: list[BTNode] = [
        TakeoffAndClimbNode(
            "TakeoffAndInitialClimb",
            airport=airport,
            estimator=estimator,
            tecs=tecs,
            lateral=lateral,
            runway_end_id=runway_end_id,
            handoff_agl_ft=450.0,
            obstacle_clearance_agl_ft=obstacle_clearance_agl_ft,
        ),
    ]
    if is_xc and flight_plan is not None:
        airborne_steps.append(
            CrossCountryEnrouteNode(
                "CrossCountryEnroute",
                flight_plan=flight_plan,
                estimator=estimator,
                tecs=tecs,
                lateral=lateral,
                radio=radio,
                use_atc=use_atc,
                terrain=terrain,
                airspace=airspace,
                airports_catalog=airports_catalog,
                avoid_class_b=avoid_class_b,
            )
        )
    if approach_procedure is not None:
        airborne_steps.append(
            InstrumentApproachAndHoldNode(
                "InstrumentApproachAndHold",
                airport=dest_airport,
                procedure=approach_procedure,
                estimator=estimator,
                tecs=tecs,
                lateral=lateral,
                radio=radio,
                use_atc=use_atc,
                hold_at_iaf_circuits=hold_at_iaf_circuits,
            )
        )
        airborne_steps.append(
            Selector(
                "IfrLandingOrMissedHoldComplete",
                [
                    Condition(
                        "MissedHoldEstablished",
                        lambda bb: bb.outcome == "MISSED_APPROACH_HOLD_ESTABLISHED",
                    ),
                    Sequence(
                        "IfrExitAndShutdown",
                        [
                            RunwayExitAndTaxiToParkingNode(
                                "ExitRunwayAndTaxiToParking",
                                airport=dest_airport,
                                estimator=estimator,
                                runway_end_id=dest_runway_id,
                                parking_node_id=dest_parking_id,
                                radio=radio,
                                use_atc=use_atc,
                            ),
                            build_shutdown_tree("PostFlightShutdownAndSecure"),
                            Action("MarkGateToGateComplete", _mark_mission_complete),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            )
        )
    else:
        airborne_steps.extend(
            [
                Selector(
                    "VectoredIlsOrPattern",
                    [
                        Sequence(
                            "VectoredIlsSeq",
                            [
                                Condition("IsVectoredIls", lambda bb: bb.ils_approach_active),
                                VectoredIlsApproachNode(
                                    "VectoredIlsApproach",
                                    airport=dest_airport,
                                    runway_end_id=dest_runway_id,
                                    estimator=estimator,
                                    tecs=tecs,
                                    lateral=lateral,
                                    radio=radio,
                                    use_atc=use_atc,
                                ),
                            ],
                            memory=True,
                        ),
                        PatternAndLandingNode(
                            "TrafficPatternAndLanding",
                            airport=dest_airport,
                            estimator=estimator,
                            tecs=tecs,
                            lateral=lateral,
                            runway_end_id=dest_runway_id,
                            start_on_downwind=is_xc,
                            radio=radio,
                            use_atc=use_atc,
                        ),
                    ],
                    memory=True,
                ),
                RunwayExitAndTaxiToParkingNode(
                    "ExitRunwayAndTaxiToParking",
                    airport=dest_airport,
                    estimator=estimator,
                    runway_end_id=dest_runway_id,
                    parking_node_id=dest_parking_id,
                    radio=radio,
                    use_atc=use_atc,
                ),
                build_shutdown_tree("PostFlightShutdownAndSecure"),
                Action("MarkGateToGateComplete", _mark_mission_complete),
            ]
        )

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
            # 2. Altimeter & DG sync, ATC Taxi clearance, A* Stanley taxi to Run-Up Pad & Run-Up
            Selector(
                "TaxiRunupOrSkip",
                [
                    Condition("AbortedBeforeTaxi", lambda bb: bb.abort_reason is not None),
                    Sequence(
                        "TaxiAndRunup",
                        [
                            SyncAvionicsAndInstrumentsNode("SyncAvionicsPostStart", estimator=estimator),
                            AtcTaxiClearanceNode(
                                "AtcTaxiClearance",
                                airport=airport,
                                runway_end_id=runway_end_id,
                                radio=radio,
                                use_atc=use_atc,
                            ),
                            TaxiRouteNode(
                                "TaxiToRunupPad",
                                airport=airport,
                                estimator=estimator,
                                start_node_id=parking_node_id,
                                goal_node_id=runup_node_id,
                                phase_name="TaxiToRunup",
                                stop_before_m=0.0,
                                stop_at_end=True,
                                radio=radio,
                                use_atc=use_atc,
                                honor_assigned_route=True,
                            ),
                            build_runup_tree(),
                            Selector(
                                "HighDaLeanOrSkip",
                                [
                                    Condition("AbortedInRunupForLean", lambda bb: bb.abort_reason is not None),
                                    HighAltitudeTakeoffLeanNode("HighAltitudeTakeoffLean"),
                                ],
                                memory=True,
                            ),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            ),
            # 3. Taxi to Hold Short (stop 5 m prior), Before-Takeoff check, ATC/ADS-B Hold Short, Lineup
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
                                radio=radio,
                                use_atc=use_atc,
                                honor_assigned_route=False,
                            ),
                            Action("BeforeTakeoffChecklist", _before_takeoff_check),
                            HoldShortClearanceNode(
                                "HoldShortClearance",
                                airport=airport,
                                runway_end_id=runway_end_id,
                                radio=radio,
                                use_atc=use_atc,
                                min_pause_s=2.0,
                            ),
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
                                        airborne_steps,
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
                next(n.id for n in airport.nodes.values() if n.node_type == NodeType.RUNUP_PAD),
            )
    if hold_short_node_id is None:
        cand = f"HOLD_{runway_end_id}"
        if cand in airport.nodes:
            hold_short_node_id = cand
        else:
            hold_short_node_id = next(
                (n.id for n in airport.nodes.values() if n.node_type == NodeType.HOLD_SHORT and n.runway_id == runway_end_id),
                next(n.id for n in airport.nodes.values() if n.node_type == NodeType.HOLD_SHORT),
            )
    if lineup_node_id is None:
        cand = f"RWY_{runway_end_id}_LINEUP"
        if cand in airport.nodes:
            lineup_node_id = cand
        else:
            lineup_node_id = next(
                (n.id for n in airport.nodes.values() if n.node_type == NodeType.RUNWAY_THRESHOLD and n.runway_id == runway_end_id),
                next(n.id for n in airport.nodes.values() if n.node_type == NodeType.RUNWAY_THRESHOLD),
            )
    return runup_node_id, hold_short_node_id, lineup_node_id


class GateToGatePilot:
    """Zero-cheat 60 Hz autonomous pilot-in-command for nominal & emergency flights."""

    def __init__(
        self,
        airport: Airport,
        parking_node_id: str = "PARK_1",
        runup_node_id: str | None = None,
        hold_short_node_id: str | None = None,
        lineup_node_id: str | None = None,
        runway_end_id: str | None = None,
        pattern_alt_agl_ft: float = 1000.0,
        cruise_ias_kt: float = 90.0,
        mission_timeout_s: float = 1200.0,
        max_go_arounds: int = 2,
        destination_airport: Airport | None = None,
        destination_runway_id: str | None = None,
        destination_parking_id: str = "PARK_1",
        cruise_alt_msl_ft: float | None = None,
        terrain: TerrainGrid | None = None,
        obstacles: ObstacleCatalog | None = None,
        use_atc: bool = False,
        callsign: str = "N172LS",
        llm_radio_adapter: LLMRadioAdapter | None = None,
        airports_catalog: dict[str, Airport] | None = None,
        enable_emergencies: bool = True,
        start_airborne: bool = False,
        force_ils_approach: bool = False,
        stop_after_diversion_landing: bool = True,
        airspace: AirspaceCatalog | None = None,
        procedures: ProcedureCatalog | None = None,
        approach_procedure_id: str | None = None,
        avoid_class_b: bool = False,
        pattern_entry_mode: str = "AUTO",
        hold_at_iaf_circuits: int = 0,
        weight_balance: WeightAndBalanceConfig | None = None,
        initial_fuel_left_gal: float = 20.0,
        initial_fuel_right_gal: float = 20.0,
        field_ops_mode: str = "AUTO",
        wet_runway: bool = False,
        enforce_wb_gate: bool = True,
        wind_east_mps: float = 0.0,
        wind_north_mps: float = 0.0,
    ) -> None:
        self.airport = airport
        self.destination_airport = destination_airport or airport
        self.terrain = terrain
        self.obstacles = (
            obstacles
            if obstacles is not None
            else (terrain.obstacle_catalog if terrain is not None else None)
        )
        self.enable_emergencies = enable_emergencies
        self.start_airborne = start_airborne
        self.stop_after_diversion_landing = stop_after_diversion_landing
        self.avoid_class_b = bool(avoid_class_b)
        self.pattern_entry_mode = pattern_entry_mode
        self.hold_at_iaf_circuits = max(0, int(hold_at_iaf_circuits))
        self.weight_balance = weight_balance if weight_balance is not None else WeightAndBalanceConfig()
        self.initial_fuel_left_gal = float(initial_fuel_left_gal)
        self.initial_fuel_right_gal = float(initial_fuel_right_gal)
        self.enforce_wb_gate = bool(enforce_wb_gate)
        self._wb_preflight_checked = False
        self._last_wb_sync_t = -10.0
        self._wb_report = self.weight_balance.evaluate(self.initial_fuel_left_gal, self.initial_fuel_right_gal)

        dep_rwy_id = runway_end_id or next(iter(airport.runways.values())).end_a.id
        dst_rwy_id = destination_runway_id or (
            dep_rwy_id
            if self.destination_airport.icao == airport.icao
            else next(iter(self.destination_airport.runways.values())).end_a.id
        )

        # Build published airport catalog for 2 Hz glide-footprint & weather diversion planning
        if airports_catalog is not None:
            catalog = dict(airports_catalog)
        elif terrain is not None or self.destination_airport.icao != airport.icao:
            try:
                catalog = load_norcal_airports()
            except Exception:
                catalog = {}
        else:
            catalog = {}
        catalog[airport.icao] = airport
        catalog[self.destination_airport.icao] = self.destination_airport
        self.airports_catalog = catalog

        # Phase 9: Published 3D Airspace & IFR Procedure Catalogs (built automatically for multi-airport flights)
        if airspace is not None:
            self.airspace: AirspaceCatalog | None = airspace
        elif len(self.airports_catalog) > 1 or avoid_class_b:
            self.airspace = build_norcal_airspace(self.airports_catalog)
        else:
            self.airspace = None

        if procedures is not None:
            self.procedures: ProcedureCatalog | None = procedures
        elif approach_procedure_id is not None:
            self.procedures = build_norcal_procedures(
                self.airports_catalog, NORCAL_VORS, terrain, self.obstacles
            )
        else:
            self.procedures = None

        self.approach_procedure: InstrumentApproachProcedure | None = (
            self.procedures.get(approach_procedure_id)
            if (approach_procedure_id is not None and self.procedures is not None)
            else None
        )
        if self.approach_procedure is not None:
            dst_rwy_id = self.approach_procedure.runway_end_id

        self.flight_plan = build_flight_plan(
            departure=airport,
            destination=self.destination_airport,
            departure_runway_id=dep_rwy_id,
            destination_runway_id=dst_rwy_id,
            departure_parking_id=parking_node_id,
            destination_parking_id=destination_parking_id,
            cruise_alt_msl_ft=cruise_alt_msl_ft,
            cruise_ias_kt=cruise_ias_kt,
            terrain=terrain,
            obstacles=self.obstacles,
            airspace=self.airspace,
            avoid_class_b=self.avoid_class_b,
            pattern_entry_mode=self.pattern_entry_mode,
            wind_east_mps=wind_east_mps,
            wind_north_mps=wind_north_mps,
        )

        # Automatically raise Vx obstacle-clearance height when ObstacleCatalog reports
        # departure-corridor trees, bridges, or towers within 1.5 km of departure end
        dep_obs_agl_ft = (
            self.obstacles.max_departure_obstacle_agl_ft(airport, dep_rwy_id, corridor_len_m=1500.0)
            if self.obstacles is not None
            else 0.0
        )
        self.departure_obstacle_clearance_agl_ft = (
            max(50.0, min(250.0, dep_obs_agl_ft + 35.0)) if dep_obs_agl_ft > 15.0 else 50.0
        )

        # Resolve POH Field Ops Mode ("NORMAL" | "SHORT_FIELD" | "SOFT_FIELD")
        dep_rwy_obj, _, _ = airport.get_runway_by_end(dep_rwy_id)
        dst_rwy_obj, thr, _ = self.destination_airport.get_runway_by_end(dst_rwy_id)
        fmode_u = (field_ops_mode or "AUTO").strip().upper()
        if fmode_u == "AUTO":
            if dep_rwy_obj.surface.upper() in ("TURF", "GRASS", "GRAVEL", "DIRT") or dst_rwy_obj.surface.upper() in ("TURF", "GRASS", "GRAVEL", "DIRT"):
                resolved_field_ops = "SOFT_FIELD"
            elif dep_rwy_obj.length_ft <= 2800.0 and (self._wb_report.gross_weight_lbs >= 2200.0 or dep_obs_agl_ft >= 40.0):
                resolved_field_ops = "SHORT_FIELD"
            else:
                resolved_field_ops = "NORMAL"
        elif fmode_u in ("NORMAL", "SHORT_FIELD", "SOFT_FIELD"):
            resolved_field_ops = fmode_u
        else:
            resolved_field_ops = "NORMAL"
        self.field_ops_mode = resolved_field_ops

        self._diversion_heading_true_deg = thr.heading_true_deg
        resolved_runup, resolved_hold, resolved_lineup = _resolve_runway_ground_nodes(
            airport, dep_rwy_id, runup_node_id, hold_short_node_id, lineup_node_id
        )
        self.estimator = StateEstimator(
            self.destination_airport
            if (start_airborne and (force_ils_approach or self.approach_procedure is not None))
            else airport,
            weight_balance=self.weight_balance,
        )
        self.tecs = TECSController()
        self.lateral = L1LateralController()
        self.radio = RadioClient(callsign=callsign, llm_adapter=llm_radio_adapter)
        self.use_atc = use_atc
        self.tracon: TraconSectorCatalog = build_norcal_tracon_catalog()
        self._ff_requested = False
        self._squawk_readback_code = 1200
        self._last_vector_readback_key: tuple[float | None, float | None] = (None, None)
        self.glide_solver = GlideFootprintSolver(
            airports=self.airports_catalog, terrain=terrain, obstacles=self.obstacles
        )

        # Phase 4 & Phase 10 Emergency / Systems Supervisors & Preemption State
        self._alt_supervisor = AlternatorFailureSupervisor()
        self._carb_ice_supervisor = AirborneCarbIceSupervisor()
        self._fuel_balance_supervisor = FuelBalanceSupervisor()
        self._airframe_icing_supervisor = AirframeIcingSupervisor(
            tecs=self.tecs,
            lateral=self.lateral,
            airports=self.airports_catalog,
            terrain=terrain,
        )
        self._mountain_downdraft_supervisor = MountainDowndraftSupervisor(
            tecs=self.tecs,
            lateral=self.lateral,
            terrain=terrain,
        )
        self._active_emergency_node: BTNode | None = None
        self._suspended_emergency_node: BTNode | None = None
        self._pre_engine_out_airport: Airport | None = None
        self._excluded_diversion_icaos: set[str] = set()
        self._alt_below_min_s = 0.0
        self._has_been_airborne = bool(start_airborne)
        self._engine_fail_s = 0.0
        self._imc_detect_s = 0.0
        self._auto_pitot_heat = False
        self._pitot_fault_logged = False
        self._static_fault_logged = False
        self._vac_fault_logged = False
        self._low_oil_s = 0.0
        self._flaps_stuck_s = 0.0
        self._flaps_track_ok_s = 0.0
        self._prev_flaps_pos_deg: float | None = None
        self._blackout_s = 0.0
        self._auto_stall_s = 0.0
        self._dg_steady_s = 0.0
        self._dg_sync_cooldown_s = 0.0
        self._dg_sync_pulse_active = False

        # Phase 5 Manual Takeover -> Engage LeftSeat Unusual-Attitude Recovery state
        self._ua_recovery_active = False
        self._ua_stable_s = 0.0
        self._ua_elapsed_s = 0.0
        self._ua_pre_phase = ""

        route_dist_m = distance_m(
            airport.ref_lat_deg,
            airport.ref_lon_deg,
            self.destination_airport.ref_lat_deg,
            self.destination_airport.ref_lon_deg,
        )
        xc_min_timeout_s = max(2600.0, route_dist_m / 24.0 + 1800.0)
        effective_timeout = (
            max(mission_timeout_s, xc_min_timeout_s) if self.flight_plan.is_cross_country else mission_timeout_s
        )
        self._dst_rwy_id = dst_rwy_id
        self._destination_parking_id = destination_parking_id
        self._effective_timeout_s = effective_timeout
        self.bb = PilotBlackboard(
            shutdown_after_runup=False,
            runway_end_id=dep_rwy_id,
            parking_node_id=destination_parking_id,
            pattern_alt_msl_ft=self.destination_airport.elevation_ft + pattern_alt_agl_ft,
            cruise_ias_kt=cruise_ias_kt,
            max_go_arounds=max_go_arounds,
            departure_icao=airport.icao,
            destination_icao=self.destination_airport.icao,
            destination_runway_id=dst_rwy_id,
            is_cross_country=self.flight_plan.is_cross_country,
            cruise_alt_msl_ft=self.flight_plan.cruise_alt_msl_ft,
            field_ops_mode=self.field_ops_mode,
            wet_runway_active=bool(wet_runway),
            wb_within_envelope=self._wb_report.within_normal_envelope,
            gross_weight_lbs=self._wb_report.gross_weight_lbs,
            cg_x_in=self._wb_report.cg_x_in,
        )

        if start_airborne:
            self.bb.actuators = CockpitActuatorBus(
                parking_brake=False,
                flaps_detent_deg=0,
                throttle=0.65,
                mixture=1.0,
                carb_heat=False,
                primer_locked=True,
                fuel_selector=FuelSelector.BOTH,
                magneto_switch=MagnetoPosition.BOTH,
                master_bat=True,
                master_alt=True,
                avionics_master=True,
                beacon_light=True,
                nav_lights=True,
                strobe_lights=True,
            )
            self.bb.phase = "CruiseNavigation"
            self.bb.active_checklist = "AirborneMission"
            if self.approach_procedure is not None:
                self.bb.phase = "InstrumentApproach"
                self.bb.active_checklist = f"IFR_{self.approach_procedure.approach_type.value}"
                self.bb.active_procedure_id = self.approach_procedure.id
                self.tree = self._build_airborne_mission_tree()
            elif force_ils_approach and thr.ils is not None:
                div = select_weather_diversion_alternate(
                    lat_deg=self.destination_airport.ref_lat_deg,
                    lon_deg=self.destination_airport.ref_lon_deg,
                    airports={self.destination_airport.icao: self.destination_airport},
                    terrain=terrain,
                    reason="IMC_ILS_APPROACH",
                    require_ils=True,
                )
                # Ensure requested destination runway ILS is honored if explicitly specified
                if div.runway_end_id != dst_rwy_id and thr.ils is not None:
                    rwy_obj, _, _ = self.destination_airport.get_runway_by_end(dst_rwy_id)
                    iaf_e, iaf_n = rwy_obj.enu_from_local(
                        dst_rwy_id, -10500.0, 0.0, self.destination_airport.ref_lat_deg, self.destination_airport.ref_lon_deg
                    )
                    iaf_lat, iaf_lon = self.destination_airport.enu_to_latlon(iaf_e, iaf_n)
                    div = DiversionPlan(
                        reason="IMC_ILS_APPROACH",
                        alternate_airport=self.destination_airport,
                        runway_end_id=dst_rwy_id,
                        ils=thr.ils,
                        iaf_lat_deg=iaf_lat,
                        iaf_lon_deg=iaf_lon,
                        iaf_alt_msl_ft=thr.elevation_ft + 1850.0,
                        course_true_deg=thr.heading_true_deg,
                        distance_m=10500.0,
                    )
                self.tree = Timeout(
                    "AirborneIlsTimeout",
                    WeatherDiversionAndIlsNode(
                        "DirectIlsApproach",
                        diversion=div,
                        estimator=self.estimator,
                        tecs=self.tecs,
                        lateral=self.lateral,
                        terrain=terrain,
                        radio=self.radio,
                        use_atc=use_atc,
                        stop_after_landing=stop_after_diversion_landing,
                    ),
                    duration_s=effective_timeout,
                )
            else:
                self.tree = self._build_airborne_mission_tree()
        else:
            self.tree = build_phase2_flight_mission_tree(
                airport=airport,
                estimator=self.estimator,
                tecs=self.tecs,
                lateral=self.lateral,
                parking_node_id=parking_node_id,
                runup_node_id=resolved_runup,
                hold_short_node_id=resolved_hold,
                lineup_node_id=resolved_lineup,
                runway_end_id=dep_rwy_id,
                mission_timeout_s=effective_timeout,
                flight_plan=self.flight_plan,
                radio=self.radio,
                use_atc=use_atc,
                obstacle_clearance_agl_ft=self.departure_obstacle_clearance_agl_ft,
                terrain=terrain,
                airspace=self.airspace,
                airports_catalog=self.airports_catalog,
                avoid_class_b=self.avoid_class_b,
                approach_procedure=self.approach_procedure,
                hold_at_iaf_circuits=self.hold_at_iaf_circuits,
            )
        self.last_status: Status = Status.RUNNING

    def _trigger_weather_diversion(
        self,
        est: EstimatedState,
        reason: str,
        exclude_dest: bool,
        extra_exclude: set[str] | None = None,
    ) -> None:
        """Preempt nominal flight with a terrain-cleared ILS Weather Diversion."""
        exclude = set(self._excluded_diversion_icaos)
        if exclude_dest:
            exclude.add(self.destination_airport.icao.upper())
        if extra_exclude:
            exclude.update(c.upper() for c in extra_exclude)
        self._excluded_diversion_icaos.update(exclude)
        div = select_weather_diversion_alternate(
            lat_deg=est.lat_deg,
            lon_deg=est.lon_deg,
            airports=self.airports_catalog,
            exclude_icaos=exclude,
            wind_from_true_deg=est.wind_from_true_deg if est.wind_speed_kt > 2.0 else 310.0,
            terrain=self.terrain,
            reason=reason,
            require_ils=True,
        )
        self.bb.log_event(f"VFR_INTO_IMC_ABORTING_{self.destination_airport.icao}")
        self._active_emergency_node = WeatherDiversionAndIlsNode(
            "WeatherDiversionAndIls",
            diversion=div,
            estimator=self.estimator,
            tecs=self.tecs,
            lateral=self.lateral,
            terrain=self.terrain,
            radio=self.radio,
            use_atc=self.use_atc,
            stop_after_landing=self.stop_after_diversion_landing,
        )

    def _trigger_nearest_runway_diversion(self, est: EstimatedState, reason: str) -> None:
        """Preempt nominal flight to land ASAP at the nearest paved runway (e.g. low oil pressure)."""
        wind_dir = est.wind_from_true_deg if est.wind_speed_kt > 2.0 else 310.0
        best_score = -1e12
        best_choice: tuple[Airport, str] | None = None
        for ap in self.airports_catalog.values():
            d_m = distance_m(est.lat_deg, est.lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
            for rwy in ap.runways.values():
                for thr in (rwy.end_a, rwy.end_b):
                    hw = math.cos(math.radians(heading_diff_deg(wind_dir, thr.heading_true_deg)))
                    score = -d_m + 300.0 * hw + min(300.0, rwy.length_ft * 0.05)
                    if score > best_score:
                        best_score = score
                        best_choice = (ap, thr.id)
        if best_choice is None:
            return
        alt_ap, rwy_id = best_choice
        rwy_obj, thr, _ = alt_ap.get_runway_by_end(rwy_id)
        iaf_dist_m = 3600.0
        iaf_e, iaf_n = rwy_obj.enu_from_local(
            rwy_id, -iaf_dist_m, 0.0, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg
        )
        iaf_lat, iaf_lon = alt_ap.enu_to_latlon(iaf_e, iaf_n)
        gs_deg = thr.ils.glideslope_deg if thr.ils is not None else 3.0
        iaf_alt = thr.elevation_ft + (iaf_dist_m * math.tan(math.radians(gs_deg)) * FT_PER_M)
        iaf_alt = max(thr.elevation_ft + 700.0, min(thr.elevation_ft + 1200.0, iaf_alt))
        if self.terrain is not None:
            iaf_terr = self.terrain.elevation_ft(iaf_lat, iaf_lon)
            iaf_alt = max(iaf_alt, iaf_terr + 600.0)
        div = DiversionPlan(
            reason=reason,
            alternate_airport=alt_ap,
            runway_end_id=rwy_id,
            ils=thr.ils,
            iaf_lat_deg=iaf_lat,
            iaf_lon_deg=iaf_lon,
            iaf_alt_msl_ft=iaf_alt,
            course_true_deg=thr.heading_true_deg,
            distance_m=distance_m(est.lat_deg, est.lon_deg, alt_ap.ref_lat_deg, alt_ap.ref_lon_deg),
        )
        self._active_emergency_node = WeatherDiversionAndIlsNode(
            "LowOilPrecautionaryDiversion",
            diversion=div,
            estimator=self.estimator,
            tecs=self.tecs,
            lateral=self.lateral,
            terrain=self.terrain,
            radio=self.radio,
            use_atc=self.use_atc,
            stop_after_landing=self.stop_after_diversion_landing,
        )

    def _trigger_warm_valley_diversion(self, est: EstimatedState, warm_ap: Airport) -> None:
        """Preempt high-elevation freezing destination with a warm-valley airport diversion."""
        wind_dir = est.wind_from_true_deg if est.wind_speed_kt > 2.0 else 310.0
        best_score = -1e12
        best_rwy_id = next(iter(warm_ap.runways.values())).end_a.id
        for rwy in warm_ap.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                hw = math.cos(math.radians(heading_diff_deg(wind_dir, thr.heading_true_deg)))
                ils_bonus = 200.0 if thr.ils is not None else 0.0
                paved_bonus = 150.0 if rwy.surface.upper() in ("ASPHALT", "CONCRETE") else 0.0
                score = 300.0 * hw + ils_bonus + paved_bonus + min(250.0, rwy.length_ft * 0.04)
                if score > best_score:
                    best_score = score
                    best_rwy_id = thr.id
        rwy_obj, thr, _ = warm_ap.get_runway_by_end(best_rwy_id)
        iaf_dist_m = 4500.0
        iaf_e, iaf_n = rwy_obj.enu_from_local(
            best_rwy_id, -iaf_dist_m, 0.0, warm_ap.ref_lat_deg, warm_ap.ref_lon_deg
        )
        iaf_lat, iaf_lon = warm_ap.enu_to_latlon(iaf_e, iaf_n)
        gs_deg = thr.ils.glideslope_deg if thr.ils is not None else 3.0
        iaf_alt = thr.elevation_ft + (iaf_dist_m * math.tan(math.radians(gs_deg)) * FT_PER_M)
        iaf_alt = max(thr.elevation_ft + 800.0, min(thr.elevation_ft + 1500.0, iaf_alt))
        if self.terrain is not None:
            iaf_terr = self.terrain.elevation_ft(iaf_lat, iaf_lon)
            iaf_alt = max(iaf_alt, iaf_terr + 600.0)
        div = DiversionPlan(
            reason="AIRFRAME_ICING_WARM_VALLEY_DIVERSION",
            alternate_airport=warm_ap,
            runway_end_id=best_rwy_id,
            ils=thr.ils,
            iaf_lat_deg=iaf_lat,
            iaf_lon_deg=iaf_lon,
            iaf_alt_msl_ft=iaf_alt,
            course_true_deg=thr.heading_true_deg,
            distance_m=distance_m(est.lat_deg, est.lon_deg, warm_ap.ref_lat_deg, warm_ap.ref_lon_deg),
        )
        self.destination_airport = warm_ap
        self.bb.destination_icao = warm_ap.icao
        self.bb.destination_runway_id = best_rwy_id
        self.bb.log_event(f"AIRFRAME_ICING_DIVERTING_TO_{warm_ap.icao}_RWY_{best_rwy_id}")
        self._active_emergency_node = WeatherDiversionAndIlsNode(
            "AirframeIcingWarmDiversion",
            diversion=div,
            estimator=self.estimator,
            tecs=self.tecs,
            lateral=self.lateral,
            terrain=self.terrain,
            radio=self.radio,
            use_atc=self.use_atc,
            stop_after_landing=self.stop_after_diversion_landing,
        )

    def _trigger_wind_diversion(self, est: EstimatedState, sensors: AvionicsSensorBus, reason: str) -> None:
        """Preempt go-around with a wind-aligned airport diversion."""
        w_dir = (
            est.wind_from_true_deg
            if est.wind_speed_kt > 2.0
            else (sensors.fisb_metar.wind_dir_deg if sensors.fisb_metar is not None else 310.0)
        )
        w_spd = max(
            est.wind_speed_kt,
            sensors.fisb_metar.wind_speed_kt if sensors.fisb_metar is not None else 0.0,
        )
        exclude = {self.destination_airport.icao.upper()}
        div = select_wind_diversion_alternate(
            lat_deg=est.lat_deg,
            lon_deg=est.lon_deg,
            airports=self.airports_catalog,
            wind_from_true_deg=w_dir,
            wind_speed_kt=w_spd,
            exclude_icaos=exclude,
            terrain=self.terrain,
            reason=reason,
        )
        self.bb.abort_reason = None
        self.bb.outcome = "IN_PROGRESS"
        self.last_status = Status.RUNNING
        self.bb.log_event(f"WIND_DIVERSION_TO_{div.alternate_airport.icao}_RWY_{div.runway_end_id}")
        self._active_emergency_node = WeatherDiversionAndIlsNode(
            "WindDiversionAndIls",
            diversion=div,
            estimator=self.estimator,
            tecs=self.tecs,
            lateral=self.lateral,
            terrain=self.terrain,
            radio=self.radio,
            use_atc=self.use_atc,
            stop_after_landing=True,
        )

    def _update_emergency_monitors(self, sensors: AvionicsSensorBus, est: EstimatedState, dt: float) -> None:
        """Zero-cheat 60 Hz sensor-fault, engine-out, and VFR-into-IMC preemption monitors."""
        if not self.enable_emergencies:
            return

        if (not est.weight_on_wheels) and est.wheel_agl_ft >= 25.0:
            self._has_been_airborne = True

        # 1. Pitot-Static Fault Voter -> automatic Pitot Heat & telemetry
        if est.pitot_blocked:
            self.bb.pitot_fault_detected = True
            self._auto_pitot_heat = True
            if not self._pitot_fault_logged:
                self._pitot_fault_logged = True
                self.bb.log_event("PITOT_BLOCKED_SYNTHETIC_IAS_ACTIVE")
                self.bb.log_event("PITOT_HEAT_AUTO_ON")
        else:
            if self._pitot_fault_logged:
                self._pitot_fault_logged = False
                self.bb.log_event("PITOT_BLOCKED_RECOVERED")
            if est.pitot_heat_recommended and not self._alt_supervisor.load_shed_active:
                self._auto_pitot_heat = True
            elif est.oat_c > 4.0 and self._auto_pitot_heat:
                self._auto_pitot_heat = False

        # 1b. Static Port Blockage Voter -> GPS altitude/VSI + synthetic IAS logging
        if est.static_port_blocked:
            self.bb.static_port_fault_detected = True
            if not self._static_fault_logged:
                self._static_fault_logged = True
                self.bb.log_event("STATIC_PORT_BLOCKED_GPS_ALT_ACTIVE")
        else:
            if self._static_fault_logged:
                self._static_fault_logged = False
                self.bb.log_event("STATIC_PORT_BLOCKED_RECOVERED")

        # 2. Vacuum Gyro Failure Voter -> partial-panel status logging
        if est.vacuum_gyro_failed:
            self.bb.vacuum_fault_detected = True
            self.bb.partial_panel_active = True
            if not self._vac_fault_logged:
                self._vac_fault_logged = True
                self.bb.log_event("VACUUM_GYRO_FAILED_PARTIAL_PANEL_ACTIVE")
        else:
            self.bb.partial_panel_active = False

        # 2b. Total Electrical Blackout monitor (bus < 10V airborne with engine running)
        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and est.wheel_agl_ft >= 25.0
            and sensors.engine_audible_firing
            and sensors.tach_rpm >= 900.0
            and sensors.bus_voltage_v < 10.0
            and not isinstance(self._active_emergency_node, EngineOutEmergencyNode)
            and not self.bb.flight_completed
        ):
            self._blackout_s += dt
            if self._blackout_s >= 0.5:
                self.bb.electrical_blackout_detected = True
                est.flaps_inoperable = True
                self.bb.log_event("ELECTRICAL_BLACKOUT_STEAM_GAUGES_ONLY")
        else:
            self._blackout_s = 0.0

        # 2c. Inoperable Flaps monitor (position frozen despite commanded detent & bus >= 18V)
        if self._prev_flaps_pos_deg is None:
            flap_rate_dps = 0.0
        else:
            flap_rate_dps = abs(sensors.flaps_position_deg - self._prev_flaps_pos_deg) / max(1e-4, dt)
        self._prev_flaps_pos_deg = sensors.flaps_position_deg
        flap_err_deg = abs(float(self.bb.actuators.flaps_detent_deg) - sensors.flaps_position_deg)
        if self.bb.actuators.master_bat and sensors.bus_voltage_v >= 18.0:
            if not est.flaps_inoperable:
                if flap_err_deg > 4.0 and flap_rate_dps < 0.8:
                    self._flaps_stuck_s += dt
                    if self._flaps_stuck_s >= 2.2:
                        est.flaps_inoperable = True
                        self.bb.flaps_inoperable_detected = True
                        self.bb.flaps_stuck_deg = sensors.flaps_position_deg
                        self.bb.log_event(
                            f"FLAPS_INOPERABLE_DETECTED_AT_{round(sensors.flaps_position_deg):.0f}DEG"
                        )
                else:
                    self._flaps_stuck_s = max(0.0, self._flaps_stuck_s - 2.0 * dt)
            else:
                if flap_err_deg <= 2.0:
                    self._flaps_track_ok_s += dt
                    if self._flaps_track_ok_s >= 1.0:
                        est.flaps_inoperable = False
                        self._flaps_stuck_s = 0.0
                        self._flaps_track_ok_s = 0.0
                        self.bb.log_event("FLAPS_OPERATION_RESTORED")
                else:
                    self._flaps_track_ok_s = 0.0
        else:
            self._flaps_stuck_s = 0.0
            self._flaps_track_ok_s = 0.0

        # 2d. In-Flight Oil Pressure Loss monitor -> Precautionary Diversion (preemptable by engine seizure)
        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and est.wheel_agl_ft >= 100.0
            and sensors.engine_audible_firing
            and sensors.tach_rpm >= 1000.0
            and sensors.oil_pressure_psi < 25.0
            and not isinstance(self._active_emergency_node, EngineOutEmergencyNode)
            and not self.bb.flight_completed
        ):
            self._low_oil_s += dt
            if self._low_oil_s >= 3.0:
                if not self.bb.low_oil_pressure_inflight_detected:
                    self.bb.low_oil_pressure_inflight_detected = True
                    self.bb.log_event("INFLIGHT_LOW_OIL_PRESSURE_PRECAUTIONARY_DIVERSION")
                if self._active_emergency_node is None and est.valid_position:
                    self._trigger_nearest_runway_diversion(est, reason="LOW_OIL_PRESSURE")
        else:
            self._low_oil_s = max(0.0, self._low_oil_s - 2.0 * dt)

        # 2e. Autonomous Stall / Unusual-Attitude Protection Hook (outside flare / dead-stick / takeoff)
        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and est.wheel_agl_ft >= 80.0
            and (not self._ua_recovery_active)
            and (not isinstance(self._active_emergency_node, EngineOutEmergencyNode))
            and (not self.bb.flight_completed)
            and self.bb.phase
            not in (
                "TakeoffRoll",
                "AbortedTakeoff",
                "RolloutAndExit",
                "TaxiToParking",
                "ShutdownAndSecure",
                "UnusualAttitudeRecovery",
            )
        ):
            severe_upset = abs(est.roll_deg) > 42.0 or est.pitch_deg > 22.0 or est.pitch_deg < -18.0
            deep_stall = (
                self.bb.phase != "ApproachAndLanding"
                and est.stall_warning
                and (est.ias_kt < 52.0 or abs(est.roll_deg) > 22.0 or est.pitch_deg > 16.0)
            )
            if severe_upset or deep_stall:
                self._auto_stall_s += dt
                if self._auto_stall_s >= 0.15:
                    self._auto_stall_s = 0.0
                    self._ua_recovery_active = True
                    self._ua_stable_s = 0.0
                    self._ua_elapsed_s = 0.0
                    self._ua_pre_phase = self.bb.phase
                    self.lateral.reset()
                    self.tecs.reset(
                        initial_throttle=max(0.20, min(1.0, self.bb.actuators.throttle)),
                        initial_pitch_deg=max(-10.0, min(12.0, est.pitch_deg)),
                        initial_trim=max(-0.55, min(0.55, self.bb.actuators.elevator_trim)),
                    )
                    self.bb.phase = "UnusualAttitudeRecovery"
                    self.bb.active_checklist = "UnusualAttitudeRecovery"
                    self.bb.log_event("AUTO_STALL_UPSET_RECOVERY_ENGAGED")
            else:
                self._auto_stall_s = max(0.0, self._auto_stall_s - 2.0 * dt)
        else:
            self._auto_stall_s = 0.0

        # 3. Continuous 2 Hz background glide-footprint ring update while airborne
        if self._has_been_airborne and (not est.weight_on_wheels) and est.valid_position:
            if not isinstance(self._active_emergency_node, EngineOutEmergencyNode):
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
                self.bb.glide_footprint_ring = sol.footprint_ring_latlon

        # 4. In-Flight Engine Failure Preemption (EFATO & High-Altitude Engine-Out)
        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and est.wheel_agl_ft >= 35.0
            and not isinstance(self._active_emergency_node, EngineOutEmergencyNode)
            and not self.bb.flight_completed
        ):
            engine_dead = (not sensors.engine_audible_firing) or (
                sensors.tach_rpm < 500.0 and self.bb.actuators.throttle > 0.25
            )
            if engine_dead:
                self._engine_fail_s += dt
                if self._engine_fail_s >= 0.45:
                    self._engine_fail_s = 0.0
                    # Preserve any active diversion node and reference airport in case engine restarts!
                    self._suspended_emergency_node = self._active_emergency_node
                    self._pre_engine_out_airport = self.estimator.airport
                    self._active_emergency_node = EngineOutEmergencyNode(
                        "EngineOutEmergency",
                        estimator=self.estimator,
                        tecs=self.tecs,
                        lateral=self.lateral,
                        glide_solver=self.glide_solver,
                        airports=self.airports_catalog,
                        radio=self.radio,
                        use_atc=self.use_atc,
                    )
                    return
            else:
                self._engine_fail_s = max(0.0, self._engine_fail_s - 2.0 * dt)

        # 5. VFR-into-IMC Coastal Fog / Low Ceiling Weather Escape -> ILS Alternate Diversion
        #    Also monitors the active diversion alternate's FIS-B METAR and re-diverts to the
        #    next ILS airport (e.g. KLVK/KMRY) if the first alternate is below ILS Cat I minimums!
        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and est.valid_position
            and sensors.fisb_metar is not None
        ):
            if (
                isinstance(self._active_emergency_node, WeatherDiversionAndIlsNode)
                and self.bb.diversion_airport_icao
                and est.wheel_agl_ft >= 400.0
                and sensors.fisb_metar.station_icao.upper() == self.bb.diversion_airport_icao.upper()
                and is_metar_below_ils_minimums(sensors.fisb_metar)
            ):
                cur_div = self.bb.diversion_airport_icao.upper()
                remaining_alts = [
                    ap_code.upper()
                    for ap_code in self.airports_catalog
                    if ap_code.upper() not in self._excluded_diversion_icaos and ap_code.upper() != cur_div
                ]
                if remaining_alts:
                    self._alt_below_min_s += dt
                    if self._alt_below_min_s >= 0.8:
                        self._alt_below_min_s = 0.0
                        self.bb.log_event(f"DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_{cur_div}")
                        self._trigger_weather_diversion(
                            est,
                            reason="ALTERNATE_BELOW_ILS_MINIMUMS",
                            exclude_dest=True,
                            extra_exclude={cur_div},
                        )
                        return
            else:
                self._alt_below_min_s = 0.0

        if (
            self._has_been_airborne
            and (not est.weight_on_wheels)
            and self._active_emergency_node is None
            and self.approach_procedure is None
            and (not self.bb.weather_diversion_active)
            and est.valid_position
            and sensors.fisb_metar is not None
            and is_metar_imc(sensors.fisb_metar)
            and sensors.fisb_metar.station_icao.upper() == self.destination_airport.icao.upper()
        ):
            self._imc_detect_s += dt
            if self._imc_detect_s >= 0.8:
                self._imc_detect_s = 0.0
                _, dst_thr, _ = self.destination_airport.get_runway_by_end(self.bb.destination_runway_id)
                if dst_thr.ils is None:
                    # Destination has NO ILS (e.g. KHAF coastal fog!) -> divert to ILS alternate (KSJC)!
                    self._trigger_weather_diversion(est, reason="VFR_INTO_IMC", exclude_dest=True)
                elif est.wheel_agl_ft >= 600.0:
                    # Destination IS ILS-equipped -> switch from visual pattern to precision ILS approach!
                    self._trigger_weather_diversion(est, reason="IMC_DESTINATION_ILS", exclude_dest=False)
        else:
            self._imc_detect_s = 0.0

    def _build_airborne_mission_tree(self) -> BTNode:
        """Build an airborne mission BT starting from enroute/pattern (used for airborne start & manual-takeoff re-engage)."""
        def _mark_airborne_complete(bb: PilotBlackboard) -> Status:
            if bb.abort_reason is None:
                bb.outcome = "FLIGHT_COMPLETE"
                bb.log_event("AIRBORNE_FLIGHT_COMPLETE")
            return Status.SUCCESS

        steps: list[BTNode] = []
        if self.flight_plan.is_cross_country and self.approach_procedure is None:
            steps.append(
                CrossCountryEnrouteNode(
                    "CrossCountryEnroute",
                    flight_plan=self.flight_plan,
                    estimator=self.estimator,
                    tecs=self.tecs,
                    lateral=self.lateral,
                    radio=self.radio,
                    use_atc=self.use_atc,
                    terrain=self.terrain,
                    airspace=self.airspace,
                    airports_catalog=self.airports_catalog,
                    avoid_class_b=self.avoid_class_b,
                )
            )
        if self.approach_procedure is not None:
            steps.extend(
                [
                    InstrumentApproachAndHoldNode(
                        "InstrumentApproachAndHold",
                        airport=self.destination_airport,
                        procedure=self.approach_procedure,
                        estimator=self.estimator,
                        tecs=self.tecs,
                        lateral=self.lateral,
                        radio=self.radio,
                        use_atc=self.use_atc,
                        hold_at_iaf_circuits=self.hold_at_iaf_circuits,
                    ),
                    Selector(
                        "AirborneIfrLandingOrMissedHold",
                        [
                            Condition(
                                "AirborneMissedHoldEstablished",
                                lambda bb: bb.outcome == "MISSED_APPROACH_HOLD_ESTABLISHED",
                            ),
                            Sequence(
                                "AirborneIfrExitAndComplete",
                                [
                                    RunwayExitAndTaxiToParkingNode(
                                        "ExitRunwayAndTaxiToParking",
                                        airport=self.destination_airport,
                                        estimator=self.estimator,
                                        runway_end_id=self._dst_rwy_id,
                                        parking_node_id=self._destination_parking_id,
                                        radio=self.radio,
                                        use_atc=self.use_atc,
                                    ),
                                    build_shutdown_tree("PostFlightShutdownAndSecure"),
                                    Action("MarkAirborneComplete", _mark_airborne_complete),
                                ],
                                memory=True,
                            ),
                        ],
                        memory=True,
                    ),
                ]
            )
        else:
            steps.extend(
                [
                    Selector(
                        "AirborneVectoredIlsOrPattern",
                        [
                            Sequence(
                                "AirborneVectoredIlsSeq",
                                [
                                    Condition("IsAirborneVectoredIls", lambda bb: bb.ils_approach_active),
                                    VectoredIlsApproachNode(
                                        "VectoredIlsApproach",
                                        airport=self.destination_airport,
                                        runway_end_id=self._dst_rwy_id,
                                        estimator=self.estimator,
                                        tecs=self.tecs,
                                        lateral=self.lateral,
                                        radio=self.radio,
                                        use_atc=self.use_atc,
                                    ),
                                ],
                                memory=True,
                            ),
                            PatternAndLandingNode(
                                "TrafficPatternAndLanding",
                                airport=self.destination_airport,
                                estimator=self.estimator,
                                tecs=self.tecs,
                                lateral=self.lateral,
                                runway_end_id=self._dst_rwy_id,
                                start_on_downwind=True,
                                radio=self.radio,
                                use_atc=self.use_atc,
                            ),
                        ],
                        memory=True,
                    ),
                    RunwayExitAndTaxiToParkingNode(
                        "ExitRunwayAndTaxiToParking",
                        airport=self.destination_airport,
                        estimator=self.estimator,
                        runway_end_id=self._dst_rwy_id,
                        parking_node_id=self._destination_parking_id,
                        radio=self.radio,
                        use_atc=self.use_atc,
                    ),
                    build_shutdown_tree("PostFlightShutdownAndSecure"),
                    Action("MarkAirborneComplete", _mark_airborne_complete),
                ]
            )
        return Timeout(
            "AirborneMissionTimeout",
            Sequence("AirborneFlightSeq", steps, memory=True),
            duration_s=self._effective_timeout_s,
        )

    @property
    def unusual_attitude_recovery_active(self) -> bool:
        return self._ua_recovery_active

    def active_bt_path(self) -> list[str]:
        """Return currently active Behavior-Tree node path for live Mind View introspection."""
        if self._ua_recovery_active:
            return ["UnusualAttitudeRecovery", "StabilizeAttitudeAndAirspeed"]
        if self._active_emergency_node is not None:
            return self._active_emergency_node.active_path()
        return self.tree.active_path()

    def step_manual_shadow(
        self,
        sensors: AvionicsSensorBus,
        manual_actuators: CockpitActuatorBus,
        dt: float,
    ) -> EstimatedState:
        """Shadow manual flight at 60 Hz strictly across AvionicsSensorBus so re-engage is bumpless."""
        est = self.estimator.update(sensors, dt)
        self.radio.update(sensors)
        self.bb.sensors = sensors
        self.bb.dt = dt
        self.bb.actuators = manual_actuators

        if (not est.weight_on_wheels) and est.wheel_agl_ft >= 25.0:
            self._has_been_airborne = True

        # Keep 2 Hz reachable glide-footprint ring & fault-voter flags fresh during manual flight
        self.bb.pitot_fault_detected = self.bb.pitot_fault_detected or est.pitot_blocked
        self.bb.static_port_fault_detected = self.bb.static_port_fault_detected or est.static_port_blocked
        self.bb.vacuum_fault_detected = self.bb.vacuum_fault_detected or est.vacuum_gyro_failed
        self.bb.partial_panel_active = est.partial_panel_active
        if self._has_been_airborne and (not est.weight_on_wheels) and est.valid_position:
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
            self.bb.glide_footprint_ring = sol.footprint_ring_latlon
        return est

    def engage_from_manual(
        self,
        sensors: AvionicsSensorBus,
        current_actuators: CockpitActuatorBus,
    ) -> bool:
        """Hand authority back from Manual Takeover to LeftSeat with automatic upset recovery.

        Strictly zero-cheat: inspects ONLY `EstimatedState` and `AvionicsSensorBus`.
        Returns True if an Unusual-Attitude Recovery maneuver was armed.
        """
        est = self.estimator.state
        self.bb.sensors = sensors
        self.bb.actuators = current_actuators

        self.lateral.reset()
        self.tecs.reset(
            initial_throttle=max(0.20, min(1.0, current_actuators.throttle)),
            initial_pitch_deg=max(-10.0, min(12.0, est.pitch_deg)),
            initial_trim=max(-0.55, min(0.55, current_actuators.elevator_trim)),
        )

        airborne = (not est.weight_on_wheels) and (est.wheel_agl_ft >= 25.0)
        if airborne:
            self._has_been_airborne = True
            if self.last_status != Status.RUNNING and not self.bb.flight_completed:
                self.last_status = Status.RUNNING

            # If the user started Cold-and-Dark, took off manually, and engages LeftSeat mid-air,
            # fast-forward the underlying BT past ground preflight/taxi/takeoff checklists so
            # LeftSeat never attempts to run ground startup or taxi-to-runup in mid-air!
            ground_phases = {
                "",
                "ColdAndDark",
                "EngineStart",
                "PostStartCheck",
                "TaxiToRunup",
                "RunupDiagnostics",
                "PlugBurnoff",
                "HoldShort",
                "TakeoffRoll",
                "RolloutAndExit",
                "TaxiToParking",
                "ShutdownAndSecure",
            }
            ground_nodes = {
                "ColdAndDarkStartup",
                "TaxiRunupOrSkip",
                "TaxiAndRunup",
                "TaxiToRunupPad",
                "RunupDiagnostics",
                "TaxiToHoldShort",
                "TakeoffRoll",
                "ExitRunwayAndTaxiToParking",
                "PostFlightShutdownAndSecure",
            }
            tree_path = set(self.tree.active_path())
            if self.bb.phase in ground_phases or bool(tree_path & ground_nodes):
                self.tree = self._build_airborne_mission_tree()
                self.bb.phase = "CruiseNavigation"
                self.bb.active_checklist = "AirborneMission"
                self.bb.actuators.parking_brake = False
                self.bb.actuators.left_brake = 0.0
                self.bb.actuators.right_brake = 0.0
                self.bb.log_event("FAST_FORWARD_AIRBORNE_MISSION")

            upset = (
                abs(est.roll_deg) > 20.0
                or abs(est.pitch_deg) > 12.0
                or est.ias_kt < 60.0
                or est.ias_kt > 120.0
                or sensors.stall_warning_horn
                or abs(est.vsi_fpm) > 1200.0
            )
            if upset:
                self._ua_recovery_active = True
                self._ua_stable_s = 0.0
                self._ua_elapsed_s = 0.0
                self._ua_pre_phase = self.bb.phase
                self.bb.phase = "UnusualAttitudeRecovery"
                self.bb.active_checklist = "UnusualAttitudeRecovery"
                self.bb.log_event("ENGAGE_LEFTSEAT_UA_RECOVERY")
                return True

        self._ua_recovery_active = False
        self.bb.log_event("ENGAGE_LEFTSEAT_NOMINAL")
        return False

    def _step_unusual_attitude_recovery(
        self,
        est: EstimatedState,
        act: CockpitActuatorBus,
        dt: float,
    ) -> bool:
        """Execute zero-cheat FAA POH Unusual-Attitude Recovery until wings-level & safe speed.

        Returns True while recovery is still running, False once stabilized.
        """
        self._ua_elapsed_s += dt
        if est.weight_on_wheels:
            self._ua_recovery_active = False
            return False

        self.bb.phase = "UnusualAttitudeRecovery"
        self.bb.active_checklist = "UnusualAttitudeRecovery"

        # Protect flaps from overspeed while recovering (if flaps operable)
        if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
            if act.flaps_detent_deg > 10 and est.ias_kt > 82.0:
                act.flaps_detent_deg = 10
            elif act.flaps_detent_deg > 0 and est.ias_kt > 104.0:
                act.flaps_detent_deg = 0

        # Ensure engine controls are safe for powered recovery
        if act.mixture < 0.80:
            act.mixture = 1.0
        act.parking_brake = False
        act.left_brake = 0.0
        act.right_brake = 0.0

        flaps_extended = est.flaps_deg > 12.0
        fast_limit_kt = 79.0 if flaps_extended else 108.0
        nose_low_or_fast = (
            est.pitch_deg < -8.0
            or est.ias_kt > fast_limit_kt
            or (est.vsi_fpm < -1500.0 and not (est.pitch_deg > 0.0 and est.ias_kt < 60.0))
        )
        nose_high_or_slow = (not nose_low_or_fast) and (
            est.pitch_deg > 10.0
            or est.ias_kt < 64.0
            or est.stall_warning
        )

        # Always roll wings level smoothly & keep turn coordinated
        self.lateral.apply_bank_and_yaw(
            est=est,
            actuators=act,
            dt=dt,
            bank_cmd_deg=0.0,
            max_bank_deg=35.0,
        )
        if est.partial_panel_active and (abs(est.roll_deg) > 8.0 or abs(est.yaw_rate_dps) > 2.0):
            act.aileron = max(
                -0.42,
                min(0.42, act.aileron - 0.016 * est.roll_deg - 0.022 * est.yaw_rate_dps),
            )

        if abs(est.roll_deg) > 60.0:
            # Inverted or knife-edge upset: UNLOAD elevator (neutral pitch) & ROLL UPRIGHT FIRST!
            # Pulling positive elevator while inverted drives a high-G split-S dive or stall.
            if est.ias_kt > (76.0 if flaps_extended else 95.0) or est.pitch_deg < -10.0:
                act.throttle = 0.05
            elif est.ias_kt < 65.0:
                act.carb_heat = False
                act.throttle = 0.65
            else:
                act.throttle = 0.25
            act.elevator = max(-0.08, min(0.08, -0.015 * est.pitch_rate_dps))
        elif nose_high_or_slow:
            # FAA POH Nose-High / Slow / Stall recovery: Power FULL, carb heat cold, unload AoA, roll wings level
            act.carb_heat = False
            act.throttle = 1.0
            if est.stall_warning or est.ias_kt < 62.0:
                target_pitch = -5.0
                max_up = -0.02 if est.stall_warning else 0.08
                ele_cmd = max(-0.60, min(max_up, 0.055 * (target_pitch - est.pitch_deg) - 0.022 * est.pitch_rate_dps))
            else:
                target_pitch = 1.5 if est.vsi_fpm < -300.0 else 0.5
                ele_cmd = max(-0.45, min(0.32, 0.048 * (target_pitch - est.pitch_deg) - 0.020 * est.pitch_rate_dps))
            act.elevator = ele_cmd
        elif nose_low_or_fast:
            # FAA POH Nose-Low / Fast recovery: Power IDLE/reduced, ROLL WINGS LEVEL FIRST, then gentle G-limited pull-up!
            sigma_ua = max(
                0.45,
                min(
                    1.15,
                    (max(0.1, 1.0 - 6.8756e-6 * max(0.0, est.alt_msl_ft)) ** 5.2559)
                    * (288.15 / max(220.0, est.oat_c + 273.15)),
                ),
            )
            v_3d_ias_kt = math.hypot(est.ias_kt, est.vs_mps * math.sqrt(sigma_ua) * MPS_TO_KT)
            v_kt = max(85.0, est.ias_kt, v_3d_ias_kt)
            act.throttle = 0.05 if v_kt > (76.0 if flaps_extended else 102.0) else 0.30
            # Dynamic-pressure scaling + zero-cheat normal load-factor guard keep pull-out <= 3.1 G
            q_scale = (85.0 / v_kt) ** 2.3
            v_tas_mps = max(25.0, (v_kt / MPS_TO_KT) / math.sqrt(sigma_ua))
            est_nz = (
                math.cos(math.radians(est.pitch_deg))
                * math.cos(math.radians(max(-80.0, min(80.0, est.roll_deg))))
                + (v_tas_mps * math.radians(est.pitch_rate_dps)) / G_MPS2
            )
            pp_rolling_or_turning = est.partial_panel_active and (
                abs(est.roll_deg) > 10.0 or abs(est.roll_rate_dps) > 10.0 or abs(est.yaw_rate_dps) > 2.0
            )
            if abs(est.roll_deg) > 35.0 or pp_rolling_or_turning:
                # Never pull into a banked dive or Turn-Coordinator roll lag — unload while rolling upright!
                target_pitch = min(0.0, est.pitch_deg + 1.0)
                max_pull = min(0.05, 0.06 * q_scale)
            else:
                # Wings level -> smooth G-limited recovery to slight nose-up horizon
                target_pitch = 2.0 if est.vsi_fpm < -400.0 else 1.0
                base_pull = 0.16 if est.partial_panel_active else 0.22
                max_pull = min(base_pull, base_pull * q_scale)
            if est_nz > 2.75:
                max_pull = min(max_pull, max(-0.04, 0.08 * (3.05 - est_nz)))
            pitch_err = target_pitch - est.pitch_deg
            # Rate-limit pitch-up velocity so peak load factor stays well below +3.8G even from -60 deg dive
            q_damp = 0.038 * est.pitch_rate_dps
            ele_cmd = max(-0.35, min(max_pull, 0.032 * q_scale * pitch_err - q_damp))
            act.elevator = ele_cmd
        else:
            # Steep bank or residual rate stabilization -> wings level at safe level-flight speed (Vfe-capped)
            target_alt = max(est.alt_msl_ft, self.bb.pattern_alt_msl_ft)
            ua_ias = 75.0 if flaps_extended else 85.0
            self.tecs.step(
                est=est,
                actuators=act,
                dt=dt,
                target_ias_kt=ua_ias,
                target_alt_ft=target_alt,
                min_vs_fpm=-500.0,
                max_vs_fpm=650.0,
                min_pitch_deg=-5.0,
                max_pitch_deg=9.0,
            )

        # Gently relax trim toward neutral during recovery so elevator authority stays centered
        act.elevator_trim = max(-0.35, min(0.35, act.elevator_trim * (1.0 - 0.6 * dt)))

        max_stab_ias = 79.0 if flaps_extended else 114.0
        stabilized = (
            abs(est.roll_deg) < 7.0
            and -5.5 <= est.pitch_deg <= 10.5
            and 64.0 <= est.ias_kt <= max_stab_ias
            and (not est.stall_warning)
            and abs(est.vsi_fpm) < 950.0
        )
        if stabilized:
            self._ua_stable_s += dt
        else:
            self._ua_stable_s = max(0.0, self._ua_stable_s - 2.0 * dt)

        if self._ua_stable_s >= 1.2 or (self._ua_elapsed_s >= 20.0 and abs(est.roll_deg) < 12.0):
            self._ua_recovery_active = False
            self.lateral.reset()
            self.tecs.reset(
                initial_throttle=max(0.35, min(0.90, act.throttle)),
                initial_pitch_deg=max(-4.0, min(8.0, est.pitch_deg)),
                initial_trim=act.elevator_trim,
            )
            if self._ua_pre_phase and self._ua_pre_phase not in (
                "ColdAndDark",
                "EngineStart",
                "PostStartCheck",
                "TaxiToRunup",
                "RunupDiagnostics",
                "HoldShort",
                "UnusualAttitudeRecovery",
            ):
                self.bb.phase = self._ua_pre_phase
            else:
                self.bb.phase = "CruiseNavigation"
            self.bb.log_event("UNUSUAL_ATTITUDE_RECOVERED")
            return False

        return True

    def _step_tracon_comms(self, est: EstimatedState, sensors: AvionicsSensorBus) -> None:
        """Zero-cheat 60 Hz TRACON Flight Following, discrete squawk, handoffs & vector readbacks."""
        if (not self.use_atc) or self.radio is None or (not sensors.avionics_powered) or self.bb.electrical_blackout_detected:
            return
        st = self.radio.state
        act = self.bb.actuators
        now = sensors.sim_time_s

        # 1. Sync cockpit transponder squawk & blackboard TRACON status
        act.squawk_code = st.assigned_squawk
        self.bb.active_tracon_sector = st.active_sector_id
        self.bb.radar_vectors_active = st.radar_vector_active
        self.bb.vector_heading_mag_deg = st.vector_heading_mag_deg
        self.bb.vector_alt_msl_ft = st.vector_alt_msl_ft

        # 2. Automatic VFR Flight Following check-in once >= 700 ft AGL on XC flights
        if (
            self.flight_plan.is_cross_country
            and (not est.weight_on_wheels)
            and est.wheel_agl_ft >= 700.0
            and (not self._ff_requested)
            and self._active_emergency_node is None
            and (not self.bb.flight_completed)
            and est.valid_position
        ):
            self._ff_requested = True
            sec = self.tracon.sector_at(est.lat_deg, est.lon_deg)
            dep_freq = sec.freq_mhz
            self.radio.transmit_on_freq(
                act,
                now,
                dep_freq,
                sec.facility_callsign,
                RadioIntent.REQ_FLIGHT_FOLLOWING,
                airport_icao=self.destination_airport.icao,
                runway_id=self._dst_rwy_id,
                altitude_ft=self.flight_plan.cruise_alt_msl_ft,
                sector_id=sec.id,
                min_repeat_s=0.0,
                enqueue_if_busy=True,
            )
            self.bb.log_event(f"ATC_REQ_FLIGHT_FOLLOWING_{sec.id}")

        # 3. Squawk readback when discrete Mode C code is newly assigned
        if st.assigned_squawk != 1200 and st.assigned_squawk != self._squawk_readback_code:
            self._squawk_readback_code = st.assigned_squawk
            rb_freq = st.active_sector_freq_mhz or act.com_freq_mhz
            self.radio.transmit_on_freq(
                act,
                now,
                rb_freq,
                "APPROACH",
                RadioIntent.READBACK,
                squawk_code=st.assigned_squawk,
                phraseology=f"Squawk {st.assigned_squawk:04d}, {self.radio.callsign}.",
                min_repeat_s=0.0,
                enqueue_if_busy=True,
            )
            self.bb.log_event(f"ATC_SQUAWK_{st.assigned_squawk:04d}")

        # 4. Radar vector readback + zero-cheat TAWS terrain-floor safety check (`UNABLE_VECTOR`)
        if st.radar_vector_active:
            vkey = (st.vector_heading_mag_deg, st.vector_alt_msl_ft)
            if vkey != self._last_vector_readback_key and st.vector_heading_mag_deg is not None:
                self._last_vector_readback_key = vkey
                rb_freq = st.active_sector_freq_mhz or act.com_freq_mhz
                unsafe_alt = False
                if (
                    self.terrain is not None
                    and est.valid_position
                    and st.vector_alt_msl_ft is not None
                ):
                    d_dest = distance_m(
                        est.lat_deg,
                        est.lon_deg,
                        self.destination_airport.ref_lat_deg,
                        self.destination_airport.ref_lon_deg,
                    )
                    vec_hdg_t = wrap_360(st.vector_heading_mag_deg + self.estimator.airport.mag_variation_deg)
                    ue_t, un_t = heading_to_unit_en(vec_hdg_t)
                    look_nm = 3.0 if d_dest > 4.0 * M_PER_NM else 0.5
                    look_lat, look_lon = enu_to_latlon(
                        look_nm * M_PER_NM * ue_t,
                        look_nm * M_PER_NM * un_t,
                        est.lat_deg,
                        est.lon_deg,
                    )
                    max_terr = self.terrain.max_elevation_along_segment_ft(
                        est.lat_deg,
                        est.lon_deg,
                        look_lat,
                        look_lon,
                        samples=10,
                        corridor_half_width_deg=0.012,
                    )
                    taws_floor = max_terr + 600.0
                    if st.vector_alt_msl_ft < taws_floor:
                        unsafe_alt = True
                if unsafe_alt:
                    self.radio.transmit_on_freq(
                        act,
                        now,
                        rb_freq,
                        "APPROACH",
                        RadioIntent.UNABLE_VECTOR,
                        altitude_ft=st.vector_alt_msl_ft,
                        sector_id=st.active_sector_id,
                        phraseology=f"Unable {st.vector_alt_msl_ft:.0f} due to terrain, {self.radio.callsign}.",
                        min_repeat_s=0.0,
                        enqueue_if_busy=True,
                    )
                    self.bb.log_event("ATC_VECTOR_UNABLE_TERRAIN_FLOOR")
                else:
                    hdg_i = int(round(st.vector_heading_mag_deg)) or 360
                    alt_txt = f", maintain {st.vector_alt_msl_ft:.0f}" if st.vector_alt_msl_ft is not None else ""
                    self.radio.transmit_on_freq(
                        act,
                        now,
                        rb_freq,
                        "APPROACH",
                        RadioIntent.READBACK,
                        sector_id=st.active_sector_id,
                        phraseology=f"Fly heading {hdg_i:03d}{alt_txt}, {self.radio.callsign}.",
                        min_repeat_s=0.0,
                        enqueue_if_busy=True,
                    )
        else:
            self._last_vector_readback_key = (None, None)

        # 5. Execute CONTACT_FREQUENCY / FREQ_CHANGE_APPROVED handoff:
        #    Step A: outgoing READBACK on current frequency
        #    Step B: COM1 retune + SECTOR_CHECK_IN / REPORT_INBOUND on new frequency
        if st.pending_handoff_freq_mhz is not None:
            target_freq = st.pending_handoff_freq_mhz
            target_fac = st.pending_handoff_facility or "APPROACH"
            target_sec = st.pending_handoff_sector_id
            target_icao = st.pending_handoff_airport_icao or self.destination_airport.icao
            is_ctaf_release = st.freq_change_approved
            st.pending_handoff_freq_mhz = None

            out_freq = st.active_sector_freq_mhz or act.com_freq_mhz
            self.radio.transmit_on_freq(
                act,
                now,
                out_freq,
                "APPROACH",
                RadioIntent.READBACK,
                phraseology=(
                    f"Squawk VFR, frequency change to {target_freq:.2f} approved, {self.radio.callsign}."
                    if is_ctaf_release
                    else f"{target_fac.title()} on {target_freq:.2f}, {self.radio.callsign}."
                ),
                min_repeat_s=0.0,
                enqueue_if_busy=True,
            )
            if is_ctaf_release:
                self.radio.transmit_on_freq(
                    act,
                    now,
                    target_freq,
                    f"{target_icao} TRAFFIC",
                    RadioIntent.CTAF_ADVISORY,
                    airport_icao=target_icao,
                    runway_id=self._dst_rwy_id,
                    phraseology=(
                        f"{target_icao} traffic, {self.radio.callsign} 10 miles inbound "
                        f"for Runway {self._dst_rwy_id}."
                    ),
                    min_repeat_s=0.0,
                    enqueue_if_busy=True,
                )
            elif "TOWER" in target_fac.upper():
                self.radio.transmit_on_freq(
                    act,
                    now,
                    target_freq,
                    target_fac,
                    RadioIntent.REPORT_INBOUND,
                    airport_icao=target_icao,
                    runway_id=self._dst_rwy_id,
                    min_repeat_s=0.0,
                    enqueue_if_busy=True,
                )
            else:
                self.radio.transmit_on_freq(
                    act,
                    now,
                    target_freq,
                    target_fac,
                    RadioIntent.SECTOR_CHECK_IN,
                    airport_icao=self.destination_airport.icao,
                    runway_id=self._dst_rwy_id,
                    altitude_ft=round(est.alt_msl_ft / 100.0) * 100.0,
                    sector_id=target_sec,
                    min_repeat_s=0.0,
                    enqueue_if_busy=True,
                )
            self.bb.log_event(f"ATC_HANDOFF_{target_fac.replace(' ', '_')}_{target_freq:.2f}")

        # 6. Flush queued radio packets (1 per tick when COM1 TX slot is free)
        if act.radio_tx is None:
            self.radio.flush_pending_tx(act, now, min_gap_s=0.25)

    def step(self, sensors: AvionicsSensorBus, dt: float) -> tuple[CockpitActuatorBus, bool]:
        """Single 60 Hz zero-cheat pilot cycle: AvionicsSensorBus -> CockpitActuatorBus."""
        est = self.estimator.update(sensors, dt)
        self.radio.update(sensors)
        self.bb.sensors = sensors
        self.bb.dt = dt
        # Clear single-tick TX pulse (and any periodic DG sync pulse) from previous cycle
        self.bb.actuators.radio_tx = None
        if self._dg_sync_pulse_active:
            self.bb.actuators.dg_sync_heading_deg = None
            self._dg_sync_pulse_active = False
        self._dg_sync_cooldown_s = max(0.0, self._dg_sync_cooldown_s - dt)

        # Phase 10: Preflight POH Section 6 Weight & Balance Gate (rejects illegal overweight/CG dispatch)
        if not self._wb_preflight_checked:
            self._wb_preflight_checked = True
            if self.enforce_wb_gate and (not self.start_airborne) and (not self._wb_report.within_normal_envelope):
                self.bb.wb_within_envelope = False
                self.bb.phase = "PreflightRejected"
                self.bb.active_checklist = "PreflightWeightAndBalance"
                self.bb.outcome = "PREFLIGHT_WB_REJECTED"
                self.bb.abort_reason = f"PREFLIGHT_WB_REJECTED: {self._wb_report.violation_reason}"
                self.bb.flight_completed = True
                self.bb.log_event("PREFLIGHT_WB_REJECTED")
                self.bb.actuators = CockpitActuatorBus.cold_and_dark()
                self.last_status = Status.FAILURE
                return self.bb.actuators, True

        # Keep live manifest W&B readout synced with sensed fuel quantity (2 Hz refresh)
        if (
            (sensors.sim_time_s - self._last_wb_sync_t) >= 0.5
            and sensors.bus_voltage_v >= 12.0
            and (sensors.fuel_left_gal > 0.05 or sensors.fuel_right_gal > 0.05)
        ):
            self._last_wb_sync_t = sensors.sim_time_s
            live_wb = self.weight_balance.evaluate(sensors.fuel_left_gal, sensors.fuel_right_gal)
            self.bb.gross_weight_lbs = live_wb.gross_weight_lbs
            self.bb.cg_x_in = live_wb.cg_x_in
            self.bb.wb_within_envelope = live_wb.within_normal_envelope

        if self.last_status != Status.RUNNING:
            if self.bb.outcome == "DIVERTED_MAX_GO_AROUNDS":
                act = self.bb.actuators
                if (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
                    act.flaps_detent_deg = 0
                act.carb_heat = False
                act.mixture = self.bb.takeoff_mixture if self.bb.takeoff_mixture_leaned else 1.0
                act.landing_light = False
                target_ias = (
                    76.0
                    if est.alt_msl_ft < self.bb.pattern_alt_msl_ft - 80.0
                    else self.bb.cruise_ias_kt
                )
                if est.flaps_deg > 12.0:
                    target_ias = min(target_ias, 75.0)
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

        # Run Phase 4 zero-cheat fault & emergency monitors before ticking active tree
        self._update_emergency_monitors(sensors, est, dt)

        # Unusual-attitude recovery takes priority over nominal flight unless engine is dead
        in_dead_stick = isinstance(self._active_emergency_node, EngineOutEmergencyNode)
        if self._ua_recovery_active and not in_dead_stick:
            if self._step_unusual_attitude_recovery(est, self.bb.actuators, dt):
                if self.enable_emergencies and self.bb.actuators.master_bat:
                    if self._auto_pitot_heat:
                        self.bb.actuators.pitot_heat = True
                    self._alt_supervisor.update(est, self.bb)
                return self.bb.actuators, False

        if self._active_emergency_node is not None:
            em_status = self._active_emergency_node.tick(self.bb)
            if em_status != Status.RUNNING:
                if (
                    em_status == Status.SUCCESS
                    and isinstance(self._active_emergency_node, EngineOutEmergencyNode)
                    and self._active_emergency_node.recovered_via_restart
                    and not self.bb.flight_completed
                ):
                    # Engine restarted cleanly in flight! Restore any suspended IMC diversion
                    # (never drop back into coastal fog!) and restore pre-outage ENU reference!
                    self.bb.engine_failure_detected = False
                    self.bb.efato_triggered = False
                    self.tecs.reset(
                        initial_throttle=max(0.35, self.bb.actuators.throttle),
                        initial_pitch_deg=est.pitch_deg,
                        initial_trim=self.bb.actuators.elevator_trim,
                    )
                    if self._suspended_emergency_node is not None:
                        resumed = self._suspended_emergency_node
                        self._suspended_emergency_node = None
                        self._active_emergency_node = resumed
                        if isinstance(resumed, WeatherDiversionAndIlsNode):
                            self.estimator.set_reference_airport(resumed.diversion.alternate_airport)
                            self.bb.phase = "WeatherDiversion"
                        self.bb.log_event("RESUMING_DIVERSION_AFTER_ENGINE_RESTART")
                    else:
                        self._active_emergency_node = None
                        if self._pre_engine_out_airport is not None:
                            self.estimator.set_reference_airport(self._pre_engine_out_airport)
                        self.bb.phase = "Climb"
                        self.bb.log_event("RESUMING_POWERED_FLIGHT_AFTER_RESTART")
                    self._pre_engine_out_airport = None
                else:
                    self.last_status = em_status
        else:
            # Phase 10: Airframe Icing Warm-Air Escape & Severe Mountain Downdraft Escape overrides
            ice_escape_active = (
                self.enable_emergencies
                and self._has_been_airborne
                and self._airframe_icing_supervisor.update(est, self.bb, self.destination_airport)
            )
            warm_div_ap = self._airframe_icing_supervisor.consume_warm_diversion_airport()
            if warm_div_ap is not None and self._active_emergency_node is None and est.valid_position:
                self._trigger_warm_valley_diversion(est, warm_div_ap)
                ice_escape_active = True
            mtn_escape_active = (
                (not ice_escape_active)
                and self.enable_emergencies
                and self._has_been_airborne
                and self._mountain_downdraft_supervisor.update(est, self.bb)
            )
            if not ice_escape_active and not mtn_escape_active:
                self.last_status = self.tree.tick(self.bb)
            if self.enable_emergencies and self._active_emergency_node is None and len(self.airports_catalog) > 1:
                wind_ga_reasons = (
                    "EXCESSIVE_CROSSWIND_LIMIT",
                    "BALKED_LANDING_GUST",
                    "WIND_SHEAR_ESCAPE",
                )
                should_wind_divert = (
                    self.bb.outcome == "DIVERTED_MAX_GO_AROUNDS"
                    and self.bb.last_go_around_reason in wind_ga_reasons
                ) or (
                    self.bb.last_go_around_reason == "EXCESSIVE_CROSSWIND_LIMIT"
                    and self.bb.go_around_count >= 1
                    and est.wheel_agl_ft >= 450.0
                    and est.vsi_fpm > 100.0
                    and ((est.flaps_deg < 2.0) or est.flaps_inoperable)
                )
                if should_wind_divert and self.bb.last_go_around_reason is not None:
                    self._trigger_wind_diversion(est, sensors, self.bb.last_go_around_reason)

        # Periodic steady-flight DG-to-compass sync (post-BT so Pattern nodes don't overwrite it;
        # keeps heading true across long diversions, gusty approaches, and electrical blackouts)
        roll_lim = 2.6 if est.valid_position else 0.8
        yaw_lim = 1.0 if est.valid_position else 0.4
        ias_dot_lim = 0.25 if est.valid_position else 0.14
        if (
            (not est.weight_on_wheels)
            and (not est.partial_panel_active)
            and (not in_dead_stick)
            and abs(est.roll_deg) < roll_lim
            and abs(est.roll_rate_dps) < 1.5
            and abs(est.yaw_rate_dps) < yaw_lim
            and abs(est.ias_dot_mps2) < ias_dot_lim
        ):
            self._dg_steady_s += dt
            cd = 10.0 if not est.valid_position else 15.0
            steady_req = 1.0 if est.valid_position else 3.8
            thresh = 0.35 if est.valid_position else 0.12
            if (
                self._dg_steady_s >= steady_req
                and self._dg_sync_cooldown_s <= 0.0
                and abs(heading_diff_deg(est.heading_mag_deg, est.mag_compass_avg_deg)) > thresh
            ):
                self.bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg
                self._dg_sync_pulse_active = True
                self._dg_sync_cooldown_s = cd
                self._dg_steady_s = 0.0
        else:
            self._dg_steady_s = 0.0

        # Post-tick Phase 4 cockpit supervisors (never fight dead-stick shutdown/Master OFF)
        in_dead_stick = isinstance(self._active_emergency_node, EngineOutEmergencyNode)
        if self.enable_emergencies and not in_dead_stick and self.bb.actuators.master_bat:
            if self._auto_pitot_heat:
                self.bb.actuators.pitot_heat = True
            # Airborne carb-ice clearing (in CruiseNavigation require observable engine roughness
            # or already-active clearing so high-DA cruise leaning is never false-triggered)
            if self._has_been_airborne and (not est.weight_on_wheels):
                if (
                    self.bb.phase != "CruiseNavigation"
                    or est.engine_roughness_g >= 0.075
                    or self._carb_ice_supervisor._active
                ):
                    self._carb_ice_supervisor.update(est, self.bb)
            # Phase 10: Active LEFT/RIGHT wing-tank fuel balancing & single-tank leak isolation
            if self._has_been_airborne and (not est.weight_on_wheels):
                self._fuel_balance_supervisor.update(est, self.bb)
            # Alternator reset & electrical load-shedding mask (applied LAST so non-essential loads stay OFF)
            self._alt_supervisor.update(est, self.bb)

        # Sync cockpit CDI telemetry when not driven by InstrumentApproachAndHoldNode
        if self.approach_procedure is None:
            if est.ils_valid:
                self.bb.nav_cdi_source = "ILS"
                self.bb.nav_cdi_dots = est.ils_loc_dots
                self.bb.nav_gp_dots = est.ils_gs_dots if est.ils_gs_valid else 0.0
            elif est.vor_valid:
                self.bb.nav_cdi_source = "VOR"
                self.bb.nav_cdi_dots = est.vor_cdi_dots
                self.bb.nav_gp_dots = 0.0
            else:
                self.bb.nav_cdi_source = "GPS"
                self.bb.nav_cdi_dots = 0.0
                self.bb.nav_gp_dots = 0.0
        self.bb.bravo_cleared = bool(self.radio.state.bravo_cleared_icaos)
        self._step_tracon_comms(est, sensors)

        return self.bb.actuators, (self.last_status != Status.RUNNING)
