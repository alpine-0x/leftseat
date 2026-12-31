"""Rule-based Ground / Tower / Approach / CTAF ATC and Kinematic ADS-B Pattern Traffic.

Lives strictly under `leftseat.sim/`. Communicates with `pilot/` EXCLUSIVELY via
`AdsbTarget` and `RadioMessage` packets on `AvionicsSensorBus` / `CockpitActuatorBus`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from leftseat.core.airport import Airport, AirportNode
from leftseat.core.bus import AdsbTarget
from leftseat.core.geo import (
    FT_PER_M,
    KT_TO_MPS,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM
from leftseat.core.radio import RadioFacility, RadioIntent, RadioMessage
from leftseat.core.tracon import TraconSector
from leftseat.sim.truth import SimTruthState
from leftseat.sim.world import WorldModel


@dataclass(slots=True)
class TrafficAircraft:
    """Kinematic ADS-B traffic aircraft executing pattern, enroute 3D, or ground taxiway ops."""

    icao_hex: str
    callsign: str
    airport: Airport | None
    runway_end_id: str = ""
    stage: str = "DOWNWIND"  # PARKED, HOLD_SHORT, TAKEOFF_ROLL, UPWIND, CROSSWIND, DOWNWIND, BASE, FINAL, LANDING_ROLLOUT, EXITING, RUNWAY_INCURSION, ENROUTE, GROUND_TAXI
    along_m: float = 0.0
    cross_m: float = -1150.0
    alt_agl_ft: float = 1000.0
    speed_kt: float = 85.0
    heading_true_deg: float = 0.0
    vs_fpm: float = 0.0
    on_ground: bool = False
    touch_and_go: bool = True
    pattern_side: float = -1.0  # -1 = left traffic, +1 = right traffic
    downwind_offset_m: float = 1150.0
    base_along_m: float = -2400.0
    crosswind_along_m: float = 1300.0
    pattern_alt_agl_ft: float = 1000.0
    incursion_hold_s: float = 0.0
    _incursion_elapsed_s: float = 0.0
    _stage_announced: str = ""
    active: bool = True

    # Phase 11: Enroute 3D waypoint & reactive ground taxiway modes
    mode: str = "PATTERN"  # "PATTERN" | "ENROUTE" | "GROUND_TAXI"
    lat_deg: float = 37.4611
    lon_deg: float = -122.1150
    alt_msl_ft: float = 1004.0
    _enroute_waypoints: tuple[tuple[float, float, float], ...] = ()
    _enroute_wp_idx: int = 0
    cooperative_far91113: bool = False
    enroute_loop: bool = False
    _taxi_route: list[AirportNode] = field(default_factory=list)
    _taxi_idx: int = 0
    _taxi_nominal_speed_kt: float = 6.2
    _taxi_hold_index: int | None = None
    _taxi_hold_duration_s: float = 0.0
    _taxi_hold_elapsed_s: float = 0.0
    depart_runway_id: str = ""
    yield_to_others: bool = True
    current_taxiway_name: str = ""
    _cached_adsb: AdsbTarget | None = None
    _cached_rwy: object | None = None
    _cached_rwy_id: str = ""

    def __post_init__(self) -> None:
        if self.mode == "PATTERN" and self.airport is not None and self.runway_end_id:
            rwy, thr, _ = self.airport.get_runway_by_end(self.runway_end_id)
            self._sync_heading_for_stage(thr.heading_true_deg)
            _ = rwy

    def _sync_heading_for_stage(self, rwy_hdg: float) -> None:
        s = self.pattern_side
        if self.stage in ("TAKEOFF_ROLL", "UPWIND", "FINAL", "LANDING_ROLLOUT", "RUNWAY_INCURSION"):
            self.heading_true_deg = rwy_hdg
        elif self.stage == "CROSSWIND":
            self.heading_true_deg = wrap_360(rwy_hdg + (90.0 if s > 0 else -90.0))
        elif self.stage == "DOWNWIND":
            self.heading_true_deg = wrap_360(rwy_hdg + 180.0)
        elif self.stage == "BASE":
            self.heading_true_deg = wrap_360(rwy_hdg + (-90.0 if s > 0 else 90.0))
        elif self.stage in ("EXITING", "HOLD_SHORT", "PARKED"):
            self.heading_true_deg = wrap_360(rwy_hdg + (90.0 if s > 0 else -90.0))

    @classmethod
    def on_pattern(
        cls,
        icao_hex: str,
        callsign: str,
        airport: Airport,
        runway_end_id: str,
        stage: str = "DOWNWIND",
        along_m: float | None = None,
        cross_m: float | None = None,
        touch_and_go: bool = True,
        pattern_side: float = -1.0,
    ) -> TrafficAircraft:
        """Spawn a traffic aircraft cleanly on a traffic-pattern leg."""
        s = -1.0 if pattern_side < 0 else 1.0
        dw_cross = s * 1150.0
        pat_alt = airport.pattern_altitude_agl_ft
        st = stage.upper()
        if st == "UPWIND":
            a = 600.0 if along_m is None else along_m
            c = 0.0 if cross_m is None else cross_m
            alt, spd, gnd = 400.0, 76.0, False
        elif st == "CROSSWIND":
            a = 1300.0 if along_m is None else along_m
            c = s * 500.0 if cross_m is None else cross_m
            alt, spd, gnd = 850.0, 80.0, False
        elif st == "DOWNWIND":
            a = 200.0 if along_m is None else along_m
            c = dw_cross if cross_m is None else cross_m
            alt, spd, gnd = pat_alt, 85.0, False
        elif st == "BASE":
            a = -2400.0 if along_m is None else along_m
            c = s * 650.0 if cross_m is None else cross_m
            alt, spd, gnd = 600.0, 72.0, False
        elif st == "FINAL":
            a = -1800.0 if along_m is None else along_m
            c = 0.0 if cross_m is None else cross_m
            alt = max(40.0, (-a + 80.0) * math.tan(math.radians(3.0)) * FT_PER_M)
            spd, gnd = 66.0, False
        elif st == "TAKEOFF_ROLL":
            a = 40.0 if along_m is None else along_m
            c = 0.0 if cross_m is None else cross_m
            alt, spd, gnd = 4.0, 15.0, True
        else:
            a = 0.0 if along_m is None else along_m
            c = s * 40.0 if cross_m is None else cross_m
            alt, spd, gnd = 4.0, 0.0, True

        return cls(
            icao_hex=icao_hex,
            callsign=callsign,
            airport=airport,
            runway_end_id=runway_end_id,
            stage=st,
            along_m=a,
            cross_m=c,
            alt_agl_ft=alt,
            speed_kt=spd,
            on_ground=gnd,
            touch_and_go=touch_and_go,
            pattern_side=s,
            pattern_alt_agl_ft=pat_alt,
        )

    @classmethod
    def runway_intruder(
        cls,
        icao_hex: str,
        callsign: str,
        airport: Airport,
        runway_end_id: str,
        along_m: float = 140.0,
        hold_duration_s: float = 25.0,
    ) -> TrafficAircraft:
        """Spawn a traffic aircraft lingering on the runway, then exiting after `hold_duration_s`."""
        return cls(
            icao_hex=icao_hex,
            callsign=callsign,
            airport=airport,
            runway_end_id=runway_end_id,
            stage="RUNWAY_INCURSION",
            along_m=along_m,
            cross_m=0.0,
            alt_agl_ft=4.0,
            speed_kt=3.0,
            on_ground=True,
            touch_and_go=False,
            incursion_hold_s=hold_duration_s,
        )

    @classmethod
    def enroute(
        cls,
        icao_hex: str,
        callsign: str,
        waypoints: list[tuple[float, float, float]] | tuple[tuple[float, float, float], ...],
        speed_kt: float = 105.0,
        cooperative_far91113: bool = False,
        loop: bool = False,
        airport: Airport | None = None,
    ) -> TrafficAircraft:
        """Spawn an airborne traffic aircraft flying 3D `(lat_deg, lon_deg, alt_msl_ft)` legs."""
        wps = tuple((float(la), float(lo), float(al)) for la, lo, al in waypoints)
        if not wps:
            raise ValueError("Enroute traffic requires at least 1 waypoint")
        lat0, lon0, alt0 = wps[0]
        hdg0 = 0.0
        wp_idx = 0
        if len(wps) >= 2:
            hdg0 = bearing_deg(lat0, lon0, wps[1][0], wps[1][1])
            wp_idx = 1
        return cls(
            icao_hex=icao_hex,
            callsign=callsign,
            airport=airport,
            runway_end_id="",
            stage="ENROUTE",
            speed_kt=float(speed_kt),
            heading_true_deg=hdg0,
            vs_fpm=0.0,
            on_ground=False,
            touch_and_go=False,
            mode="ENROUTE",
            lat_deg=lat0,
            lon_deg=lon0,
            alt_msl_ft=alt0,
            _enroute_waypoints=wps,
            _enroute_wp_idx=wp_idx,
            cooperative_far91113=bool(cooperative_far91113),
            enroute_loop=bool(loop),
        )

    @classmethod
    def on_ground_taxi(
        cls,
        icao_hex: str,
        callsign: str,
        airport: Airport,
        route_nodes: list[AirportNode] | list[str],
        speed_kt: float = 6.2,
        hold_at_index: int | None = None,
        hold_duration_s: float = 0.0,
        depart_runway_id: str = "",
        yield_to_others: bool = True,
    ) -> TrafficAircraft:
        """Spawn a surface traffic aircraft taxiing along `Airport` taxiway edges."""
        nodes: list[AirportNode] = [
            airport.nodes[n] if isinstance(n, str) else n for n in route_nodes
        ]
        if not nodes:
            raise ValueError("Ground taxi traffic requires at least 1 AirportNode")
        n0 = nodes[0]
        hdg0 = n0.heading_deg if n0.heading_deg is not None else 0.0
        twy_name = ""
        if len(nodes) >= 2:
            hdg0 = bearing_deg(n0.lat_deg, n0.lon_deg, nodes[1].lat_deg, nodes[1].lon_deg)
            edge = airport.edge_between(n0.id, nodes[1].id)
            if edge is not None:
                twy_name = edge.name.strip().upper()
        return cls(
            icao_hex=icao_hex,
            callsign=callsign,
            airport=airport,
            runway_end_id=depart_runway_id or next(iter(airport.runways.values())).end_a.id,
            stage="GROUND_TAXI",
            speed_kt=0.0 if len(nodes) < 2 else float(speed_kt),
            heading_true_deg=hdg0,
            vs_fpm=0.0,
            on_ground=True,
            touch_and_go=False,
            mode="GROUND_TAXI",
            lat_deg=n0.lat_deg,
            lon_deg=n0.lon_deg,
            alt_msl_ft=airport.elevation_ft + 4.0,
            _taxi_route=nodes,
            _taxi_idx=0,
            _taxi_nominal_speed_kt=float(speed_kt),
            _taxi_hold_index=hold_at_index,
            _taxi_hold_duration_s=max(0.0, float(hold_duration_s)),
            _taxi_hold_elapsed_s=0.0,
            depart_runway_id=depart_runway_id,
            yield_to_others=bool(yield_to_others),
            current_taxiway_name=twy_name,
        )

    def _move_toward(self, target_along: float, target_cross: float, speed_kt: float, dt: float) -> float:
        da = target_along - self.along_m
        dc = target_cross - self.cross_m
        dist = math.hypot(da, dc)
        step_m = max(0.0, speed_kt) * KT_TO_MPS * dt
        if dist > 1e-3:
            frac = min(1.0, step_m / dist)
            self.along_m += da * frac
            self.cross_m += dc * frac
        return max(0.0, dist - step_m)

    def _step_enroute(
        self,
        dt: float,
        player_pos: tuple[float, float, float, float, bool] | None = None,
    ) -> None:
        self.on_ground = False
        self.stage = "ENROUTE"
        if not self._enroute_waypoints:
            return
        idx = min(self._enroute_wp_idx, len(self._enroute_waypoints) - 1)
        w_lat, w_lon, w_alt = self._enroute_waypoints[idx]
        dist_m = distance_m(self.lat_deg, self.lon_deg, w_lat, w_lon)

        if dist_m <= max(140.0, 2.2 * self.speed_kt * KT_TO_MPS):
            if self._enroute_wp_idx + 1 < len(self._enroute_waypoints):
                self._enroute_wp_idx += 1
                w_lat, w_lon, w_alt = self._enroute_waypoints[self._enroute_wp_idx]
                dist_m = distance_m(self.lat_deg, self.lon_deg, w_lat, w_lon)
            elif self.enroute_loop and len(self._enroute_waypoints) >= 2:
                self._enroute_wp_idx = 0
                w_lat, w_lon, w_alt = self._enroute_waypoints[0]
                dist_m = distance_m(self.lat_deg, self.lon_deg, w_lat, w_lon)

        desired_hdg = (
            bearing_deg(self.lat_deg, self.lon_deg, w_lat, w_lon)
            if dist_m > 30.0
            else self.heading_true_deg
        )

        # Optional cooperative FAR 91.113(e) head-on right turn
        if self.cooperative_far91113 and player_pos is not None and not player_pos[4]:
            p_lat, p_lon, p_alt, p_hdg, _ = player_pos
            d_p_nm = distance_m(self.lat_deg, self.lon_deg, p_lat, p_lon) / M_PER_NM
            if d_p_nm <= 2.2 and abs(p_alt - self.alt_msl_ft) <= 500.0:
                rel_brg = heading_diff_deg(bearing_deg(self.lat_deg, self.lon_deg, p_lat, p_lon), self.heading_true_deg)
                hdg_opp = abs(heading_diff_deg(self.heading_true_deg, wrap_360(p_hdg + 180.0)))
                if abs(rel_brg) <= 35.0 and hdg_opp <= 30.0:
                    desired_hdg = wrap_360(desired_hdg + 25.0)

        hdg_err = heading_diff_deg(desired_hdg, self.heading_true_deg)
        max_turn = 3.0 * dt
        self.heading_true_deg = wrap_360(
            self.heading_true_deg + max(-max_turn, min(max_turn, hdg_err))
        )

        # Smooth vertical profile (<= 700 fpm)
        alt_err = w_alt - self.alt_msl_ft
        self.vs_fpm = max(-700.0, min(700.0, alt_err * 2.0))
        self.alt_msl_ft += (self.vs_fpm / 60.0) * dt

        step_m = max(0.0, self.speed_kt) * KT_TO_MPS * dt
        ue, un = heading_to_unit_en(self.heading_true_deg)
        self.lat_deg, self.lon_deg = enu_to_latlon(
            step_m * ue, step_m * un, self.lat_deg, self.lon_deg
        )

    def _step_ground_taxi(
        self,
        dt: float,
        player_pos: tuple[float, float, float, float, bool] | None = None,
        other_aircraft: list[TrafficAircraft] | None = None,
    ) -> None:
        self.on_ground = True
        self.vs_fpm = 0.0
        if self.airport is not None:
            self.alt_msl_ft = self.airport.elevation_ft + 4.0
        if len(self._taxi_route) < 2 or self._taxi_idx >= len(self._taxi_route) - 1:
            self.speed_kt = 0.0
            self.stage = "PARKED"
            return

        # Timed hold at designated route index (e.g. holding short / queuing ahead)
        if (
            self._taxi_hold_index is not None
            and self._taxi_idx == self._taxi_hold_index
            and self._taxi_hold_elapsed_s < self._taxi_hold_duration_s
        ):
            self._taxi_hold_elapsed_s += dt
            self.speed_kt = 0.0
            self.stage = "HOLD_SHORT"
            return

        u_node = self._taxi_route[self._taxi_idx]
        v_node = self._taxi_route[self._taxi_idx + 1]
        if self.airport is not None:
            edge = self.airport.edge_between(u_node.id, v_node.id)
            if edge is not None:
                self.current_taxiway_name = edge.name.strip().upper()

        dist_to_v = distance_m(self.lat_deg, self.lon_deg, v_node.lat_deg, v_node.lon_deg)
        seg_hdg = (
            bearing_deg(self.lat_deg, self.lon_deg, v_node.lat_deg, v_node.lon_deg)
            if dist_to_v > 0.5
            else self.heading_true_deg
        )
        self.heading_true_deg = seg_hdg

        # Yield if another ground aircraft is directly within 22 m ahead
        blocked_ahead = False
        if self.yield_to_others:
            if player_pos is not None and player_pos[4]:
                d_p = distance_m(self.lat_deg, self.lon_deg, player_pos[0], player_pos[1])
                if d_p < 22.0:
                    brg_p = bearing_deg(self.lat_deg, self.lon_deg, player_pos[0], player_pos[1])
                    if abs(heading_diff_deg(brg_p, seg_hdg)) <= 45.0:
                        blocked_ahead = True
            if not blocked_ahead and other_aircraft is not None:
                for other in other_aircraft:
                    if other is self or not other.active or not other.on_ground:
                        continue
                    ot = other.cached_adsb_target()
                    d_o = distance_m(self.lat_deg, self.lon_deg, ot.lat_deg, ot.lon_deg)
                    if d_o < 22.0:
                        brg_o = bearing_deg(self.lat_deg, self.lon_deg, ot.lat_deg, ot.lon_deg)
                        if abs(heading_diff_deg(brg_o, seg_hdg)) <= 45.0:
                            blocked_ahead = True
                            break

        if blocked_ahead:
            self.speed_kt = 0.0
            self.stage = "HOLD_SHORT"
            return

        # Slow down smoothly for corner fillets
        target_spd = self._taxi_nominal_speed_kt
        if self._taxi_idx + 2 < len(self._taxi_route) and dist_to_v <= 14.0:
            nxt_node = self._taxi_route[self._taxi_idx + 2]
            nxt_hdg = bearing_deg(v_node.lat_deg, v_node.lon_deg, nxt_node.lat_deg, nxt_node.lon_deg)
            if abs(heading_diff_deg(nxt_hdg, seg_hdg)) >= 18.0:
                target_spd = min(target_spd, 2.8)
        self.speed_kt = target_spd
        self.stage = "GROUND_TAXI"

        step_m = max(0.0, self.speed_kt) * KT_TO_MPS * dt
        if step_m >= dist_to_v:
            self.lat_deg = v_node.lat_deg
            self.lon_deg = v_node.lon_deg
            self._taxi_idx += 1
            if self._taxi_idx >= len(self._taxi_route) - 1:
                if self.depart_runway_id and self.airport is not None:
                    self.mode = "PATTERN"
                    self.runway_end_id = self.depart_runway_id
                    self.stage = "TAKEOFF_ROLL"
                    self.along_m = 36.0
                    self.cross_m = 0.0
                    self.alt_agl_ft = 4.0
                    self.speed_kt = 12.0
                    self.current_taxiway_name = ""
                    _, thr, _ = self.airport.get_runway_by_end(self.depart_runway_id)
                    self._sync_heading_for_stage(thr.heading_true_deg)
                else:
                    self.speed_kt = 0.0
                    self.stage = "PARKED"
        else:
            ue, un = heading_to_unit_en(seg_hdg)
            self.lat_deg, self.lon_deg = enu_to_latlon(
                step_m * ue, step_m * un, self.lat_deg, self.lon_deg
            )

    def step(
        self,
        dt: float,
        sim_time_s: float,
        msg_id_fn,
        player_pos: tuple[float, float, float, float, bool] | None = None,
        other_aircraft: list[TrafficAircraft] | None = None,
    ) -> RadioMessage | None:
        """Advance traffic kinematics by `dt` and optionally emit a CTAF self-announce packet."""
        if not self.active:
            return None
        self._cached_adsb = None

        if self.mode == "ENROUTE":
            self._step_enroute(dt, player_pos=player_pos)
            return None
        if self.mode == "GROUND_TAXI":
            self._step_ground_taxi(dt, player_pos=player_pos, other_aircraft=other_aircraft)
            return None
        if self.airport is None:
            return None

        rwy, thr, _ = self.airport.get_runway_by_end(self.runway_end_id)
        rwy_hdg = thr.heading_true_deg
        s = self.pattern_side
        dw_cross = s * self.downwind_offset_m
        prev_stage = self.stage
        radio_out: RadioMessage | None = None

        if self.stage == "RUNWAY_INCURSION":
            self.on_ground = True
            self.alt_agl_ft = 4.0
            self.vs_fpm = 0.0
            self._incursion_elapsed_s += dt
            self.speed_kt = 4.0 if self._incursion_elapsed_s < self.incursion_hold_s else 8.0
            self.along_m = min(rwy.length_m - 60.0, self.along_m + self.speed_kt * KT_TO_MPS * dt * 0.2)
            self._sync_heading_for_stage(rwy_hdg)
            if self.incursion_hold_s > 0.0 and self._incursion_elapsed_s >= self.incursion_hold_s:
                self.stage = "EXITING"
        elif self.stage == "TAKEOFF_ROLL":
            self.on_ground = True
            self.alt_agl_ft = 4.0
            self.vs_fpm = 0.0
            self.speed_kt = min(60.0, self.speed_kt + 4.5 * dt)
            self.along_m += self.speed_kt * KT_TO_MPS * dt
            self.cross_m *= max(0.0, 1.0 - 0.5 * dt)
            self._sync_heading_for_stage(rwy_hdg)
            if self.speed_kt >= 56.0:
                self.stage = "UPWIND"
                self.on_ground = False
        elif self.stage == "UPWIND":
            self.on_ground = False
            self.speed_kt = 76.0
            self.vs_fpm = 650.0
            self.alt_agl_ft = min(self.pattern_alt_agl_ft, self.alt_agl_ft + (self.vs_fpm / 60.0) * dt)
            self.along_m += self.speed_kt * KT_TO_MPS * dt
            self._sync_heading_for_stage(rwy_hdg)
            if self.along_m >= self.crosswind_along_m and self.alt_agl_ft >= 550.0:
                self.stage = "CROSSWIND"
        elif self.stage == "CROSSWIND":
            self.on_ground = False
            self.speed_kt = 80.0
            climb_need = self.pattern_alt_agl_ft - self.alt_agl_ft
            self.vs_fpm = max(-300.0, min(600.0, climb_need * 2.5))
            self.alt_agl_ft += (self.vs_fpm / 60.0) * dt
            rem = self._move_toward(self.crosswind_along_m, dw_cross, self.speed_kt, dt)
            self._sync_heading_for_stage(rwy_hdg)
            if rem < 40.0:
                self.stage = "DOWNWIND"
        elif self.stage == "DOWNWIND":
            self.on_ground = False
            self.speed_kt = 85.0
            alt_target = self.pattern_alt_agl_ft if self.along_m > 0.0 else max(700.0, self.pattern_alt_agl_ft - 0.12 * (-self.along_m))
            self.vs_fpm = max(-450.0, min(400.0, (alt_target - self.alt_agl_ft) * 2.0))
            self.alt_agl_ft += (self.vs_fpm / 60.0) * dt
            rem = self._move_toward(self.base_along_m, dw_cross, self.speed_kt, dt)
            self._sync_heading_for_stage(rwy_hdg)
            if rem < 40.0:
                self.stage = "BASE"
        elif self.stage == "BASE":
            self.on_ground = False
            self.speed_kt = 72.0
            gs_alt = max(420.0, (-self.base_along_m + 80.0) * math.tan(math.radians(3.0)) * FT_PER_M)
            self.vs_fpm = max(-550.0, min(200.0, (gs_alt - self.alt_agl_ft) * 2.0))
            self.alt_agl_ft += (self.vs_fpm / 60.0) * dt
            rem = self._move_toward(self.base_along_m, 0.0, self.speed_kt, dt)
            self._sync_heading_for_stage(rwy_hdg)
            if rem < 40.0:
                self.stage = "FINAL"
        elif self.stage == "FINAL":
            self.on_ground = False
            self.speed_kt = 66.0
            self.along_m += self.speed_kt * KT_TO_MPS * dt
            self.cross_m *= max(0.0, 1.0 - 0.6 * dt)
            dist_to_aim = max(0.0, 80.0 - self.along_m)
            target_alt = 4.0 + dist_to_aim * math.tan(math.radians(3.0)) * FT_PER_M
            prev_alt = self.alt_agl_ft
            self.alt_agl_ft = max(4.0, self.alt_agl_ft + max(-550.0 / 60.0, min(100.0 / 60.0, (target_alt - self.alt_agl_ft) * 1.5)) * dt)
            self.vs_fpm = ((self.alt_agl_ft - prev_alt) / max(dt, 1e-4)) * 60.0
            self._sync_heading_for_stage(rwy_hdg)
            if self.along_m >= 80.0 and self.alt_agl_ft <= 6.5:
                self.alt_agl_ft = 4.0
                self.vs_fpm = 0.0
                self.on_ground = True
                self.stage = "TAKEOFF_ROLL" if self.touch_and_go else "LANDING_ROLLOUT"
        elif self.stage == "LANDING_ROLLOUT":
            self.on_ground = True
            self.alt_agl_ft = 4.0
            self.vs_fpm = 0.0
            self.speed_kt = max(8.0, self.speed_kt - 6.0 * dt)
            self.along_m += self.speed_kt * KT_TO_MPS * dt
            self._sync_heading_for_stage(rwy_hdg)
            if self.speed_kt <= 10.0 or self.along_m >= rwy.length_m - 120.0:
                self.stage = "EXITING"
        elif self.stage == "EXITING":
            self.on_ground = True
            self.alt_agl_ft = 4.0
            self.vs_fpm = 0.0
            self.speed_kt = 8.0
            exit_cross = s * 80.0
            rem = self._move_toward(self.along_m, exit_cross, self.speed_kt, dt)
            self._sync_heading_for_stage(rwy_hdg)
            if rem < 3.0:
                self.stage = "PARKED"
                self.speed_kt = 0.0
        else:
            # PARKED / HOLD_SHORT
            self.on_ground = True
            self.alt_agl_ft = 4.0
            self.vs_fpm = 0.0
            self.speed_kt = 0.0
            self._sync_heading_for_stage(rwy_hdg)

        # Emit CTAF advisory on stage transitions at non-towered airports
        if (
            not self.airport.frequencies.towered
            and self.stage != self._stage_announced
            and self.stage in ("TAKEOFF_ROLL", "DOWNWIND", "BASE", "FINAL", "EXITING")
        ):
            self._stage_announced = self.stage
            ctaf_freq = self.airport.frequencies.primary_tower_freq()
            stage_phrase = {
                "TAKEOFF_ROLL": f"{self.airport.icao} traffic, {self.callsign} departing Runway {self.runway_end_id}.",
                "DOWNWIND": f"{self.airport.icao} traffic, {self.callsign} downwind Runway {self.runway_end_id}.",
                "BASE": f"{self.airport.icao} traffic, {self.callsign} turning base Runway {self.runway_end_id}.",
                "FINAL": f"{self.airport.icao} traffic, {self.callsign} turning final Runway {self.runway_end_id}.",
                "EXITING": f"{self.airport.icao} traffic, {self.callsign} clear of Runway {self.runway_end_id}.",
            }[self.stage]
            radio_out = RadioMessage(
                sim_time_s=sim_time_s,
                freq_mhz=ctaf_freq,
                sender=self.callsign,
                recipient=f"{self.airport.icao} TRAFFIC",
                facility=RadioFacility.TRAFFIC,
                intent=RadioIntent.CTAF_ADVISORY,
                airport_icao=self.airport.icao,
                runway_id=self.runway_end_id,
                phraseology=stage_phrase,
                msg_id=msg_id_fn(),
            )
        _ = prev_stage
        return radio_out

    def cached_adsb_target(self) -> AdsbTarget:
        """Return the cached `AdsbTarget` for the current tick (computing once if invalidated)."""
        if self._cached_adsb is None:
            self._cached_adsb = self.to_adsb_target()
        return self._cached_adsb

    def to_adsb_target(self) -> AdsbTarget:
        if self.mode in ("ENROUTE", "GROUND_TAXI") or self.airport is None:
            tgt = AdsbTarget(
                icao_hex=self.icao_hex,
                callsign=self.callsign,
                lat_deg=self.lat_deg,
                lon_deg=self.lon_deg,
                alt_msl_ft=self.alt_msl_ft,
                groundspeed_kt=self.speed_kt,
                track_deg=self.heading_true_deg,
                vertical_rate_fpm=self.vs_fpm,
                on_ground=self.on_ground,
            )
            self._cached_adsb = tgt
            return tgt
        if self._cached_rwy is None or self._cached_rwy_id != self.runway_end_id:
            rwy, _, _ = self.airport.get_runway_by_end(self.runway_end_id)
            self._cached_rwy = rwy
            self._cached_rwy_id = self.runway_end_id
        else:
            rwy = self._cached_rwy
        e, n = rwy.enu_from_local(
            self.runway_end_id,
            self.along_m,
            self.cross_m,
            self.airport.ref_lat_deg,
            self.airport.ref_lon_deg,
        )
        lat, lon = self.airport.enu_to_latlon(e, n)
        tgt = AdsbTarget(
            icao_hex=self.icao_hex,
            callsign=self.callsign,
            lat_deg=lat,
            lon_deg=lon,
            alt_msl_ft=self.airport.elevation_ft + self.alt_agl_ft,
            groundspeed_kt=self.speed_kt,
            track_deg=self.heading_true_deg,
            vertical_rate_fpm=self.vs_fpm,
            on_ground=self.on_ground,
        )
        self._cached_adsb = tgt
        return tgt


@dataclass(slots=True)
class RunwayOccupancySnapshot:
    """Ground-truth traffic occupancy relative to a specific airport runway end."""

    on_runway: list[str] = field(default_factory=list)
    short_final: list[str] = field(default_factory=list)
    base_or_final: list[str] = field(default_factory=list)


class TrafficManager:
    """Manages kinematic ADS-B traffic aircraft across NorCal airports."""

    def __init__(self, aircraft: list[TrafficAircraft] | None = None) -> None:
        self.aircraft: list[TrafficAircraft] = list(aircraft) if aircraft else []
        self._msg_seq = 10000

    def _next_msg_id(self) -> int:
        self._msg_seq += 1
        return self._msg_seq

    def add(self, ac: TrafficAircraft) -> None:
        self.aircraft.append(ac)

    def clear(self) -> None:
        self.aircraft.clear()

    def step(
        self,
        dt: float,
        sim_time_s: float,
        player_pos: tuple[float, float, float, float, bool] | None = None,
    ) -> tuple[tuple[AdsbTarget, ...], list[RadioMessage]]:
        targets: list[AdsbTarget] = []
        msgs: list[RadioMessage] = []
        for ac in self.aircraft:
            if not ac.active:
                continue
            msg = ac.step(
                dt,
                sim_time_s,
                self._next_msg_id,
                player_pos=player_pos,
                other_aircraft=self.aircraft,
            )
            if msg is not None:
                msgs.append(msg)
            targets.append(ac.to_adsb_target())
        return tuple(targets), msgs

    def occupied_taxiways(self, airport: Airport) -> set[str]:
        """Return named taxiway designators (e.g. `{'A'}`) currently occupied by ground traffic."""
        occ: set[str] = set()
        for ac in self.aircraft:
            if not ac.active or not ac.on_ground:
                continue
            tgt = ac.to_adsb_target()
            if distance_m(tgt.lat_deg, tgt.lon_deg, airport.ref_lat_deg, airport.ref_lon_deg) > 4500.0:
                continue
            if ac.mode == "GROUND_TAXI" and ac.current_taxiway_name:
                name = ac.current_taxiway_name.upper()
                if name and name != "RAMP" and not name.startswith("RWY"):
                    occ.add(name)
                    continue
            d_m, edge = airport.nearest_taxiway_distance_m(tgt.lat_deg, tgt.lon_deg, include_runway=False)
            if edge is not None and d_m <= 16.0:
                name = edge.name.strip().upper()
                if name and name != "RAMP" and not name.startswith("RWY"):
                    occ.add(name)
        return occ

    def current_adsb_targets(self) -> tuple[AdsbTarget, ...]:
        return tuple(ac.cached_adsb_target() for ac in self.aircraft if ac.active)

    def runway_occupancy(self, airport: Airport, runway_end_id: str) -> RunwayOccupancySnapshot:
        """Inspect kinematic traffic relative to `(airport, runway_end_id)`."""
        snap = RunwayOccupancySnapshot()
        rwy, thr, _ = airport.get_runway_by_end(runway_end_id)
        for ac in self.aircraft:
            if not ac.active:
                continue
            tgt = ac.to_adsb_target()
            if distance_m(tgt.lat_deg, tgt.lon_deg, airport.ref_lat_deg, airport.ref_lon_deg) > 12000.0:
                continue
            along_m, cross_m = rwy.local_frame(
                runway_end_id,
                tgt.lat_deg,
                tgt.lon_deg,
                airport.ref_lat_deg,
                airport.ref_lon_deg,
            )
            agl_ft = tgt.alt_msl_ft - thr.elevation_ft
            if -120.0 <= along_m <= (rwy.length_m + 60.0) and abs(cross_m) <= 32.0 and agl_ft <= 200.0:
                snap.on_runway.append(ac.callsign)
            elif -2200.0 <= along_m < -120.0 and abs(cross_m) <= 250.0 and agl_ft <= 650.0:
                snap.short_final.append(ac.callsign)
                snap.base_or_final.append(ac.callsign)
            elif -3500.0 <= along_m < -120.0 and abs(cross_m) <= 1350.0 and agl_ft <= 1250.0:
                if ac.stage in ("BASE", "FINAL"):
                    snap.base_or_final.append(ac.callsign)
        return snap


_PHONETIC_TWY: dict[str, str] = {
    "A": "Alpha",
    "A1": "Alpha-1",
    "B": "Bravo",
    "C": "Charlie",
    "D": "Delta",
    "P": "Papa",
    "P1": "Papa-1",
    "P2": "Papa-2",
    "P3": "Papa-3",
}


def _format_taxiway_phrase(seq: tuple[str, ...]) -> str:
    if not seq:
        return "Alpha"
    return ", ".join(_PHONETIC_TWY.get(s.upper(), s.upper()) for s in seq)


class AtcEngine:
    """Rule-based Ground / Tower / TRACON / Center / CTAF ATC state-machine controller."""

    def __init__(
        self,
        world: WorldModel,
        traffic: TrafficManager | None = None,
        player_callsign: str = "N172LS",
        deny_bravo_transition: bool = False,
        hold_next_arrival_circuits: int = 0,
        assigned_departure_taxiways: tuple[str, ...] = (),
        assigned_arrival_taxiways: tuple[str, ...] = (),
        ground_hold_short_node: str = "",
        radar_vectors_arrival: bool = False,
        destination_icao: str = "",
        destination_runway_id: str = "",
    ) -> None:
        self.world = world
        self.traffic = traffic if traffic is not None else TrafficManager()
        self.player_callsign = player_callsign
        self.deny_bravo_transition = bool(deny_bravo_transition)
        self.hold_next_arrival_circuits = max(0, int(hold_next_arrival_circuits))
        self.assigned_departure_taxiways: tuple[str, ...] = tuple(
            s.strip().upper() for s in assigned_departure_taxiways if s.strip()
        )
        self.assigned_arrival_taxiways: tuple[str, ...] = tuple(
            s.strip().upper() for s in assigned_arrival_taxiways if s.strip()
        )
        self.ground_hold_short_node: str = ground_hold_short_node.strip()
        self.radar_vectors_arrival: bool = bool(radar_vectors_arrival)
        self.destination_icao: str = destination_icao.strip().upper()
        self.destination_runway_id: str = destination_runway_id.strip().upper()

        self._msg_seq = 1
        self._last_tx_msg_id = -1
        self.transcript: list[RadioMessage] = []

        # Per-flight state tracked by ATC
        self._holding_short_airport: str | None = None
        self._holding_short_rwy: str = ""
        self._holding_short_freq: float = 0.0
        self._takeoff_cleared_keys: set[tuple[str, str]] = set()

        self._extending_downwind_airport: str | None = None
        self._extending_downwind_rwy: str = ""
        self._extending_downwind_freq: float = 0.0
        self._landing_cleared_keys: set[tuple[str, str]] = set()
        self._last_go_around_t: float = -100.0

        # Phase 9: Airspace clearances & holding instructions
        self.bravo_cleared_icaos: set[str] = set()
        self.charlie_comms_icaos: set[str] = set()
        self._pending_hold_circuits: int = 0
        self._pending_hold_proc_id: str = ""
        self._pending_hold_fix: str = ""
        self._pending_hold_airport: str = ""
        self._pending_hold_rwy: str = ""

        # Phase 11: Multi-sector TRACON / Center, discrete squawk, radar vectors & explicit ground routing
        self.assigned_squawk: int = 1200
        self.flight_following_active: bool = False
        self.active_sector_id: str = ""
        self.active_sector_freq_mhz: float = 0.0
        self.pending_handoff_freq_mhz: float | None = None
        self.pending_handoff_issued_t: float | None = None
        self.pending_handoff_sector_id: str = ""
        self.pending_handoff_facility: str = ""
        self.atc_handoffs_completed: int = 0
        self.radar_vector_stage: str = "NONE"  # "NONE" | "CUSTOM" | "DOWNWIND" | "BASE" | "FINAL_INTERCEPT" | "CLEARED"
        self.radar_vector_heading_mag_deg: float | None = None
        self.radar_vector_alt_msl_ft: float | None = None
        self._custom_vector_release_t: float | None = None
        self._last_vector_issue_t: float = -100.0
        self._tower_handoff_issued_icaos: set[str] = set()
        self._subsector_handoff_issued_icaos: set[str] = set()
        self._last_traffic_advisory_t: dict[str, float] = {}
        self.active_taxi_clearances: dict[str, tuple[str, ...]] = {}
        self._active_ground_hold_short_node: str = ""
        self._active_ground_hold_airport: str = ""
        self._active_ground_hold_freq: float = 0.0
        self._ground_hold_clear_since: float | None = None
        self._pending_direct_rx: list[RadioMessage] = []
        self._last_tracon_step_t: float = -10.0

    def _compute_terminal_mva_ft(
        self,
        sector: TraconSector,
        lat_deg: float,
        lon_deg: float,
        dest_ap: Airport | None = None,
    ) -> float:
        """Compute MVA, allowing terminal valley MVA inside 12 nm of a high-elevation airport."""
        if (
            dest_ap is not None
            and sector.is_mountainous
            and distance_m(lat_deg, lon_deg, dest_ap.ref_lat_deg, dest_ap.ref_lon_deg) <= 12.0 * M_PER_NM
        ):
            max_terr = self.world.terrain_elevation_ft(lat_deg, lon_deg)
            for az_deg in range(0, 360, 60):
                rad = math.radians(az_deg)
                s_lat, s_lon = enu_to_latlon(2.0 * M_PER_NM * math.sin(rad), 2.0 * M_PER_NM * math.cos(rad), lat_deg, lon_deg)
                max_terr = max(max_terr, self.world.terrain_elevation_ft(s_lat, s_lon))
            return math.ceil(max(dest_ap.elevation_ft + 1800.0, max_terr + 1400.0) / 100.0) * 100.0
        return self.world.tracon.minimum_vectoring_altitude_ft(sector, lat_deg, lon_deg, self.world.terrain)

    def _credit_sector_charlie_comms(self, sector: TraconSector) -> None:
        for icao in sector.airports:
            ap = self.world.airports.get(icao)
            if ap is not None and ap.frequencies.airspace_class.upper() == "C":
                self.charlie_comms_icaos.add(icao.upper())

    def _sector_facility_enum(self, sector: TraconSector, freq_mhz: float) -> tuple[RadioFacility, str]:
        if sector.id == "ZOA_SIERRA_RENO" and abs(freq_mhz - 119.20) <= 0.025:
            return RadioFacility.APPROACH, "RENO APPROACH"
        if sector.facility_type == "CENTER":
            return RadioFacility.CENTER, sector.facility_callsign
        return RadioFacility.APPROACH, sector.facility_callsign

    def issue_custom_vector(
        self,
        sim_time_s: float,
        truth: SimTruthState,
        heading_delta_deg: float = 35.0,
        duration_s: float = 45.0,
        freq_mhz: float | None = None,
        altitude_msl_ft: float | None = None,
    ) -> RadioMessage:
        """Issue an immediate MVA-safe traffic-sequencing `RADAR_VECTOR` (e.g. Chaos trigger)."""
        sec = self.world.tracon.sector_at(truth.lat_deg, truth.lon_deg)
        tx_freq = freq_mhz if freq_mhz is not None else (self.active_sector_freq_mhz or sec.freq_mhz)
        fac_enum, sender = self._sector_facility_enum(sec, tx_freq)
        mag_hdg = wrap_360(truth.heading_true_deg - truth.env.mag_variation_deg)
        vec_hdg = round(wrap_360(mag_hdg + heading_delta_deg) / 5.0) * 5.0
        vec_hdg = wrap_360(vec_hdg)
        mva_ft = self._compute_terminal_mva_ft(sec, truth.lat_deg, truth.lon_deg)
        if altitude_msl_ft is not None:
            vec_alt = float(altitude_msl_ft)
        else:
            vec_alt = max(mva_ft, round(truth.alt_msl_ft / 100.0) * 100.0)

        self.flight_following_active = True
        self.active_sector_id = sec.id
        self.active_sector_freq_mhz = tx_freq
        if self.assigned_squawk == 1200:
            self.assigned_squawk = 4215
        self.radar_vector_stage = "CUSTOM"
        self.radar_vector_heading_mag_deg = vec_hdg
        self.radar_vector_alt_msl_ft = vec_alt
        self._custom_vector_release_t = sim_time_s + max(10.0, float(duration_s))
        self._last_vector_issue_t = sim_time_s

        msg = RadioMessage(
            sim_time_s=sim_time_s,
            freq_mhz=tx_freq,
            sender=sender,
            recipient=self.player_callsign,
            facility=fac_enum,
            intent=RadioIntent.RADAR_VECTOR,
            sector_id=sec.id,
            heading_deg=vec_hdg,
            altitude_ft=vec_alt,
            phraseology=(
                f"{self.player_callsign}, {sender.title()}, fly heading {int(round(vec_hdg)) or 360:03d}, "
                f"maintain {vec_alt:.0f}, vectors for traffic."
            ),
            msg_id=self._next_id(),
        )
        self.transcript.append(msg)
        self._pending_direct_rx.append(msg)
        return msg

    def has_bravo_clearance(self, icao: str) -> bool:
        return icao.upper() in self.bravo_cleared_icaos

    def has_charlie_comms(self, icao: str) -> bool:
        return icao.upper() in self.charlie_comms_icaos

    def _next_id(self) -> int:
        self._msg_seq += 1
        return self._msg_seq

    def _match_airport_facility(self, freq_mhz: float, lat_deg: float, lon_deg: float) -> tuple[Airport, RadioFacility] | None:
        """Find the nearest airport matching `freq_mhz` and identify the tuned facility."""
        candidates: list[tuple[float, Airport, RadioFacility]] = []
        for ap in self.world.airports.values():
            d = distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg)
            if d > 85000.0:  # ~45 nm VHF range
                continue
            f = ap.frequencies
            if f.towered:
                if f.ground_mhz is not None and abs(freq_mhz - f.ground_mhz) <= 0.025:
                    candidates.append((d, ap, RadioFacility.GROUND))
                if f.tower_mhz is not None and abs(freq_mhz - f.tower_mhz) <= 0.025:
                    candidates.append((d, ap, RadioFacility.TOWER))
                if f.approach_mhz is not None and abs(freq_mhz - f.approach_mhz) <= 0.025:
                    candidates.append((d, ap, RadioFacility.APPROACH))
            else:
                if f.ctaf_mhz is not None and abs(freq_mhz - f.ctaf_mhz) <= 0.025:
                    candidates.append((d, ap, RadioFacility.CTAF))
                if f.approach_mhz is not None and abs(freq_mhz - f.approach_mhz) <= 0.025:
                    candidates.append((d, ap, RadioFacility.APPROACH))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        _, ap, fac = candidates[0]
        return ap, fac

    def _choose_active_runway(self, airport: Airport, requested_rwy: str = "") -> str:
        if requested_rwy:
            try:
                airport.get_runway_by_end(requested_rwy)
                return requested_rwy
            except KeyError:
                pass
        metar = self.world.metar(icao=airport.icao)
        best_id = next(iter(airport.runways.values())).end_a.id
        best_hw = -1e9
        for rwy in airport.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                hw = math.cos(math.radians(heading_diff_deg(metar.wind_dir_deg, thr.heading_true_deg)))
                if hw > best_hw:
                    best_hw = hw
                    best_id = thr.id
        return best_id

    def _emit(self, out: list[RadioMessage], msg: RadioMessage) -> None:
        self.transcript.append(msg)
        out.append(msg)

    def step(
        self,
        dt: float,
        sim_time_s: float,
        truth: SimTruthState,
        com_freq_mhz: float,
        avionics_powered: bool,
        player_tx: RadioMessage | None,
    ) -> tuple[tuple[AdsbTarget, ...], tuple[RadioMessage, ...]]:
        """Advance traffic & ATC state machines, returning `(adsb_targets, radio_rx_for_player)`."""
        player_pos = (
            truth.lat_deg,
            truth.lon_deg,
            truth.alt_msl_ft,
            truth.heading_true_deg,
            truth.weight_on_wheels,
        )
        adsb_targets, traffic_msgs = self.traffic.step(dt, sim_time_s, player_pos=player_pos)
        emitted: list[RadioMessage] = []
        if self._pending_direct_rx:
            emitted.extend(self._pending_direct_rx)
            self._pending_direct_rx.clear()
        for tmsg in traffic_msgs:
            self.transcript.append(tmsg)
            emitted.append(tmsg)

        # 1. Process incoming pilot transmission (if avionics powered & new msg_id)
        if avionics_powered and player_tx is not None and player_tx.msg_id != self._last_tx_msg_id:
            self._last_tx_msg_id = player_tx.msg_id
            self.transcript.append(player_tx)
            self._handle_player_tx(player_tx, sim_time_s, truth, emitted)

        # 1b. Proactive Ground CONTINUE_TAXI release when intermediate taxiway hold-short clears
        if (
            self._active_ground_hold_short_node
            and avionics_powered
            and abs(com_freq_mhz - self._active_ground_hold_freq) <= 0.025
        ):
            ap = self.world.airports.get(self._active_ground_hold_airport)
            if ap is not None and self._active_ground_hold_short_node in ap.nodes:
                h_node = ap.nodes[self._active_ground_hold_short_node]
                d_player = distance_m(truth.lat_deg, truth.lon_deg, h_node.lat_deg, h_node.lon_deg)
                if d_player <= 32.0 and truth.groundspeed_kt <= 1.2:
                    traffic_near_hold = any(
                        t.on_ground and distance_m(t.lat_deg, t.lon_deg, h_node.lat_deg, h_node.lon_deg) <= 35.0
                        for t in adsb_targets
                    )
                    if not traffic_near_hold:
                        if self._ground_hold_clear_since is None:
                            self._ground_hold_clear_since = sim_time_s
                        elif (sim_time_s - self._ground_hold_clear_since) >= 2.0:
                            node_id = self._active_ground_hold_short_node
                            freq = self._active_ground_hold_freq
                            self._active_ground_hold_short_node = ""
                            self._ground_hold_clear_since = None
                            self._emit(
                                emitted,
                                RadioMessage(
                                    sim_time_s=sim_time_s,
                                    freq_mhz=freq,
                                    sender=f"{ap.icao} GROUND",
                                    recipient=self.player_callsign,
                                    facility=RadioFacility.GROUND,
                                    intent=RadioIntent.CONTINUE_TAXI,
                                    airport_icao=ap.icao,
                                    phraseology=f"{self.player_callsign}, traffic clear of {node_id}, continue taxi.",
                                    msg_id=self._next_id(),
                                ),
                            )
                    else:
                        self._ground_hold_clear_since = None

        # 2. Proactive Tower clearance when holding short & traffic clears (deliver only while player is tuned)
        if (
            self._holding_short_airport is not None
            and avionics_powered
            and abs(com_freq_mhz - self._holding_short_freq) <= 0.025
        ):
            ap = self.world.airports.get(self._holding_short_airport)
            if ap is not None:
                occ = self.traffic.runway_occupancy(ap, self._holding_short_rwy)
                if not occ.on_runway and not occ.short_final:
                    rwy_id = self._holding_short_rwy
                    freq = self._holding_short_freq
                    self._holding_short_airport = None
                    self._takeoff_cleared_keys.add((ap.icao, rwy_id))
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=freq,
                            sender=f"{ap.icao} TOWER",
                            recipient=self.player_callsign,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.CLEARED_FOR_TAKEOFF,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{self.player_callsign}, traffic clear, Runway {rwy_id}, cleared for takeoff.",
                            msg_id=self._next_id(),
                        ),
                    )

        # 3. Proactive Tower base/landing clearance when extending downwind & spacing opens (deliver only while tuned)
        if (
            self._extending_downwind_airport is not None
            and avionics_powered
            and abs(com_freq_mhz - self._extending_downwind_freq) <= 0.025
        ):
            ap = self.world.airports.get(self._extending_downwind_airport)
            if ap is not None:
                occ = self.traffic.runway_occupancy(ap, self._extending_downwind_rwy)
                if not occ.on_runway and not occ.base_or_final:
                    rwy_id = self._extending_downwind_rwy
                    freq = self._extending_downwind_freq
                    self._extending_downwind_airport = None
                    self._landing_cleared_keys.add((ap.icao, rwy_id))
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=freq,
                            sender=f"{ap.icao} TOWER",
                            recipient=self.player_callsign,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.CLEARED_TO_LAND,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{self.player_callsign}, turn base, Runway {rwy_id}, cleared to land.",
                            msg_id=self._next_id(),
                        ),
                    )

        # 4. Proactive Tower runway-incursion GO-AROUND if player is on short final & runway occupied
        if (
            not truth.weight_on_wheels
            and truth.alt_agl_ft <= 700.0
            and self.traffic.aircraft
            and (sim_time_s - self._last_go_around_t) > 15.0
        ):
            nearest = self.world.nearest_airport(truth.lat_deg, truth.lon_deg)
            if nearest.frequencies.towered:
                twr_freq = nearest.frequencies.primary_tower_freq()
                if abs(com_freq_mhz - twr_freq) <= 0.025:
                    for rwy in nearest.runways.values():
                        for thr in (rwy.end_a, rwy.end_b):
                            agl = truth.alt_msl_ft - thr.elevation_ft
                            if agl < 15.0 or agl > 550.0:
                                continue
                            if abs(heading_diff_deg(truth.heading_true_deg, thr.heading_true_deg)) >= 35.0:
                                continue
                            along_m, cross_m = rwy.local_frame(
                                thr.id,
                                truth.lat_deg,
                                truth.lon_deg,
                                nearest.ref_lat_deg,
                                nearest.ref_lon_deg,
                            )
                            if -2200.0 <= along_m <= -60.0 and abs(cross_m) <= 120.0:
                                occ = self.traffic.runway_occupancy(nearest, thr.id)
                                if occ.on_runway:
                                    self._last_go_around_t = sim_time_s
                                    self._landing_cleared_keys.discard((nearest.icao, thr.id))
                                    self._emit(
                                        emitted,
                                        RadioMessage(
                                            sim_time_s=sim_time_s,
                                            freq_mhz=twr_freq,
                                            sender=f"{nearest.icao} TOWER",
                                            recipient=self.player_callsign,
                                            facility=RadioFacility.TOWER,
                                            intent=RadioIntent.GO_AROUND,
                                            airport_icao=nearest.icao,
                                            runway_id=thr.id,
                                            phraseology=f"{self.player_callsign}, go around! Traffic on Runway {thr.id}.",
                                            msg_id=self._next_id(),
                                        ),
                                    )
                                    break

        # Clear departure taxi route clearance once airborne so arrival taxi is audited freshly
        if not truth.weight_on_wheels and self.active_taxi_clearances:
            self.active_taxi_clearances.clear()

        # 5. Phase 11: Multi-Sector TRACON / Center Supervision (decimated to 4 Hz for >= 150x RT speed)
        if (
            self.flight_following_active
            and (not truth.weight_on_wheels)
            and avionics_powered
            and (sim_time_s - self._last_tracon_step_t) >= 0.25
        ):
            self._last_tracon_step_t = sim_time_s
            self._step_tracon_supervision(sim_time_s, truth, com_freq_mhz, adsb_targets, emitted)

        # Filter outgoing radio messages to player's tuned COM1 frequency
        if not avionics_powered:
            return adsb_targets, ()
        rx_for_player = tuple(
            m for m in emitted if abs(m.freq_mhz - com_freq_mhz) <= 0.025
        )
        return adsb_targets, rx_for_player

    def _step_tracon_supervision(
        self,
        sim_time_s: float,
        truth: SimTruthState,
        com_freq_mhz: float,
        adsb_targets: tuple[AdsbTarget, ...],
        emitted: list[RadioMessage],
    ) -> None:
        """60 Hz proactive TRACON/Center sector handoffs, MVA radar vectors & traffic advisories."""
        cur_sec = self.world.tracon.get(self.active_sector_id) or self.world.tracon.sector_at(
            truth.lat_deg, truth.lon_deg
        )
        on_active_freq = (
            abs(com_freq_mhz - self.active_sector_freq_mhz) <= 0.025
            or cur_sec.matches_frequency(com_freq_mhz)
        )
        active_tx_freq = com_freq_mhz if on_active_freq else (self.active_sector_freq_mhz or cur_sec.freq_mhz)
        fac_enum, sender = self._sector_facility_enum(cur_sec, active_tx_freq)

        # 5a. Release custom Chaos traffic vector once timer expires
        if (
            self.radar_vector_stage == "CUSTOM"
            and self._custom_vector_release_t is not None
            and sim_time_s >= self._custom_vector_release_t
            and on_active_freq
        ):
            self.radar_vector_stage = "NONE"
            self.radar_vector_heading_mag_deg = None
            self.radar_vector_alt_msl_ft = None
            self._custom_vector_release_t = None
            self._emit(
                emitted,
                RadioMessage(
                    sim_time_s=sim_time_s,
                    freq_mhz=active_tx_freq,
                    sender=sender,
                    recipient=self.player_callsign,
                    facility=fac_enum,
                    intent=RadioIntent.RESUME_OWN_NAVIGATION,
                    sector_id=cur_sec.id,
                    phraseology=f"{self.player_callsign}, {sender.title()}, clear of traffic, resume own navigation.",
                    msg_id=self._next_id(),
                ),
            )
            return

        # 5b. Converging airborne traffic advisories (o'clock callouts within 4.5 nm & +-1,000 ft)
        if on_active_freq and adsb_targets:
            p_ue, p_un = heading_to_unit_en(truth.heading_true_deg)
            p_ve = truth.groundspeed_kt * KT_TO_MPS * p_ue
            p_vn = truth.groundspeed_kt * KT_TO_MPS * p_un
            for tgt in adsb_targets:
                if tgt.on_ground:
                    continue
                if abs(tgt.alt_msl_ft - truth.alt_msl_ft) > 1000.0:
                    continue
                last_t = self._last_traffic_advisory_t.get(tgt.icao_hex, -100.0)
                if (sim_time_s - last_t) < 18.0:
                    continue
                de, dn = latlon_to_enu_m(tgt.lat_deg, tgt.lon_deg, truth.lat_deg, truth.lon_deg)
                dist_m = math.hypot(de, dn)
                dist_nm = dist_m / M_PER_NM
                if not (0.2 <= dist_nm <= 4.5):
                    continue
                t_ue, t_un = heading_to_unit_en(tgt.track_deg)
                rel_ve = tgt.groundspeed_kt * KT_TO_MPS * t_ue - p_ve
                rel_vn = tgt.groundspeed_kt * KT_TO_MPS * t_un - p_vn
                range_rate = (de * rel_ve + dn * rel_vn) / max(dist_m, 1.0)
                if range_rate < -6.0:
                    self._last_traffic_advisory_t[tgt.icao_hex] = sim_time_s
                    brg = wrap_360(math.degrees(math.atan2(de, dn)))
                    rel_brg = wrap_360(brg - truth.heading_true_deg)
                    clock = int((rel_brg + 15.0) // 30.0) % 12
                    if clock == 0:
                        clock = 12
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=active_tx_freq,
                            sender=sender,
                            recipient=self.player_callsign,
                            facility=fac_enum,
                            intent=RadioIntent.TRAFFIC_ADVISORY,
                            sector_id=cur_sec.id,
                            altitude_ft=tgt.alt_msl_ft,
                            phraseology=(
                                f"{self.player_callsign}, traffic {clock} o'clock, {dist_nm:.1f} miles, "
                                f"altitude indicates {round(tgt.alt_msl_ft / 100.0) * 100:.0f}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )

        # Suppress new handoffs while one is pending or player is off-frequency
        if self.pending_handoff_freq_mhz is not None or not on_active_freq:
            return

        # 5c. Sector boundary crossing handoff (1.5 nm hysteresis)
        if self.radar_vector_stage in ("NONE", "CLEARED"):
            next_sec = self.world.tracon.sector_at_with_hysteresis(
                truth.lat_deg, truth.lon_deg, self.active_sector_id, hysteresis_nm=1.5
            )
            if next_sec.id != self.active_sector_id:
                next_freq = next_sec.freq_mhz
                next_fac = next_sec.facility_callsign
                self.pending_handoff_freq_mhz = next_freq
                self.pending_handoff_issued_t = sim_time_s
                self.pending_handoff_sector_id = next_sec.id
                self.pending_handoff_facility = next_fac
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=active_tx_freq,
                        sender=sender,
                        recipient=self.player_callsign,
                        facility=fac_enum,
                        intent=RadioIntent.CONTACT_FREQUENCY,
                        sector_id=next_sec.id,
                        handoff_freq_mhz=next_freq,
                        handoff_facility=next_fac,
                        phraseology=(
                            f"{self.player_callsign}, contact {next_fac.title()} on {next_freq:.2f}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
                return

        dest_ap = self.world.airports.get(self.destination_icao) if self.destination_icao else None
        if dest_ap is None:
            return
        dist_dest_nm = distance_m(truth.lat_deg, truth.lon_deg, dest_ap.ref_lat_deg, dest_ap.ref_lon_deg) / M_PER_NM

        # 5d. Sub-sector approach handoff (e.g. ZOA Center 127.95 -> Reno Approach 119.20)
        dest_app_freq = dest_ap.frequencies.approach_mhz
        if (
            dest_app_freq is not None
            and dest_ap.icao in cur_sec.airports
            and abs(dest_app_freq - self.active_sector_freq_mhz) > 0.05
            and dest_ap.icao not in self._subsector_handoff_issued_icaos
            and 9.5 <= dist_dest_nm <= 24.0
            and self.radar_vector_stage == "NONE"
        ):
            self._subsector_handoff_issued_icaos.add(dest_ap.icao)
            app_name = "RENO APPROACH" if dest_ap.icao == "KRNO" else f"{dest_ap.icao} APPROACH"
            self.pending_handoff_freq_mhz = dest_app_freq
            self.pending_handoff_issued_t = sim_time_s
            self.pending_handoff_sector_id = cur_sec.id
            self.pending_handoff_facility = app_name
            self._emit(
                emitted,
                RadioMessage(
                    sim_time_s=sim_time_s,
                    freq_mhz=active_tx_freq,
                    sender=sender,
                    recipient=self.player_callsign,
                    facility=fac_enum,
                    intent=RadioIntent.CONTACT_FREQUENCY,
                    airport_icao=dest_ap.icao,
                    sector_id=cur_sec.id,
                    handoff_freq_mhz=dest_app_freq,
                    handoff_facility=app_name,
                    phraseology=f"{self.player_callsign}, contact {app_name.title()} on {dest_app_freq:.2f}.",
                    msg_id=self._next_id(),
                ),
            )
            return

        # 5e. MVA-safe terminal radar vectoring onto final approach course
        max_vec_dist_nm = 26.0 if self.radar_vector_stage in ("DOWNWIND", "BASE") else 18.0
        if (
            self.radar_vectors_arrival
            and dest_ap.icao in cur_sec.airports
            and self.radar_vector_stage != "CLEARED"
            and 4.5 <= dist_dest_nm <= max_vec_dist_nm
            and (sim_time_s - self._last_vector_issue_t) >= 4.0
        ):
            rwy_id = self._choose_active_runway(dest_ap, self.destination_runway_id)
            rwy, thr, _ = dest_ap.get_runway_by_end(rwy_id)
            along_m, cross_m = rwy.local_frame(
                rwy_id, truth.lat_deg, truth.lon_deg, dest_ap.ref_lat_deg, dest_ap.ref_lon_deg
            )
            side = 1.0 if cross_m >= 0.0 else -1.0
            mva_ft = self._compute_terminal_mva_ft(cur_sec, truth.lat_deg, truth.lon_deg, dest_ap=dest_ap)
            intercept_alt = max(mva_ft, round((thr.elevation_ft + 2000.0) / 100.0) * 100.0)
            # Compute base-leg distance directly from 3-deg glideslope geometry (+1.0 nm level buffer)
            # so aircraft ALWAYS intercepts the glideslope from BELOW (FAA JO 7110.65 §5-9-1)
            gs_dist_m = max(0.0, (intercept_alt - thr.elevation_ft) * 0.3048) / math.tan(math.radians(3.0))
            max_base_m = 14500.0 if cur_sec.is_mountainous else 16200.0
            base_along_m = -max(12000.0, min(max_base_m, gs_dist_m + 1800.0))

            desired_stage: str | None = None
            desired_hdg: float | None = None
            if along_m > base_along_m and abs(cross_m) > 2200.0:
                desired_stage = "DOWNWIND"
                # If wide abeam (> 11 km), angle 35 deg inward toward a 4-5 nm downwind leg
                dogleg = 35.0 if abs(cross_m) > 11000.0 else 0.0
                desired_hdg = wrap_360(thr.heading_mag_deg + 180.0 + side * dogleg)
            elif along_m <= base_along_m and abs(cross_m) > 2800.0:
                desired_stage = "BASE"
                desired_hdg = wrap_360(thr.heading_mag_deg - side * 90.0)
            elif along_m <= -6500.0 and abs(cross_m) <= 2800.0:
                desired_stage = "FINAL_INTERCEPT"
                intercept_angle = 30.0 if abs(cross_m) > 550.0 else 0.0
                desired_hdg = wrap_360(thr.heading_mag_deg - side * intercept_angle)

            if desired_stage is not None and desired_hdg is not None:
                rounded_hdg = wrap_360(round(desired_hdg / 5.0) * 5.0)
                # Issue step-down descent whenever MVA drops >= 500 ft on DOWNWIND or BASE
                mva_step_down = (
                    desired_stage == self.radar_vector_stage
                    and desired_stage in ("DOWNWIND", "BASE")
                    and self.radar_vector_alt_msl_ft is not None
                    and intercept_alt <= self.radar_vector_alt_msl_ft - 500.0
                    and (sim_time_s - self._last_vector_issue_t) >= 12.0
                )
                if desired_stage != self.radar_vector_stage or mva_step_down:
                    self.radar_vector_stage = desired_stage
                    self.radar_vector_heading_mag_deg = rounded_hdg
                    self.radar_vector_alt_msl_ft = intercept_alt
                    self._last_vector_issue_t = sim_time_s
                    if desired_stage == "FINAL_INTERCEPT":
                        has_ils = thr.ils is not None
                        proc_id = f"{dest_ap.icao}_RNAV_{rwy_id}"
                        self.radar_vector_stage = "CLEARED"
                        self.radar_vector_heading_mag_deg = rounded_hdg
                        self.radar_vector_alt_msl_ft = intercept_alt
                        if dest_ap.frequencies.airspace_class.upper() == "C":
                            self.charlie_comms_icaos.add(dest_ap.icao.upper())
                        if dest_ap.frequencies.airspace_class.upper() == "B" and not self.deny_bravo_transition:
                            self.bravo_cleared_icaos.add(dest_ap.icao.upper())
                        metar = self.world.metar(icao=dest_ap.icao, sim_time_s=sim_time_s)
                        clr_intent = RadioIntent.CLEARED_ILS if has_ils else RadioIntent.CLEARED_APPROACH
                        clr_desc = f"ILS Runway {rwy_id}" if has_ils else f"RNAV Runway {rwy_id}"
                        self._emit(
                            emitted,
                            RadioMessage(
                                sim_time_s=sim_time_s,
                                freq_mhz=active_tx_freq,
                                sender=sender,
                                recipient=self.player_callsign,
                                facility=fac_enum,
                                intent=clr_intent,
                                airport_icao=dest_ap.icao,
                                runway_id=rwy_id,
                                procedure_id="" if has_ils else proc_id,
                                heading_deg=rounded_hdg,
                                altitude_ft=intercept_alt,
                                altimeter_inhg=metar.altimeter_inhg,
                                sector_id=cur_sec.id,
                                phraseology=(
                                    f"{self.player_callsign}, turn heading {int(round(rounded_hdg)) or 360:03d}, "
                                    f"maintain {intercept_alt:.0f} until established, cleared {clr_desc} approach, "
                                    f"altimeter {metar.altimeter_inhg:.2f}."
                                ),
                                msg_id=self._next_id(),
                            ),
                        )
                        return
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=active_tx_freq,
                            sender=sender,
                            recipient=self.player_callsign,
                            facility=fac_enum,
                            intent=RadioIntent.RADAR_VECTOR,
                            airport_icao=dest_ap.icao,
                            runway_id=rwy_id,
                            heading_deg=rounded_hdg,
                            altitude_ft=intercept_alt,
                            sector_id=cur_sec.id,
                            phraseology=(
                                f"{self.player_callsign}, {sender.title()}, fly heading "
                                f"{int(round(rounded_hdg)) or 360:03d}, descend and maintain {intercept_alt:.0f}, "
                                f"vectors {dest_ap.icao} Runway {rwy_id}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )
                    return

        # 5f. Final handoff to Destination Tower or untowered CTAF frequency change approved
        handoff_dist_nm = 10.5 if self.radar_vectors_arrival else 9.5
        ready_for_tower = (not self.radar_vectors_arrival) or (self.radar_vector_stage == "CLEARED")
        if (
            ready_for_tower
            and dist_dest_nm <= handoff_dist_nm
            and dest_ap.icao not in self._tower_handoff_issued_icaos
        ):
            self._tower_handoff_issued_icaos.add(dest_ap.icao)
            if dest_ap.frequencies.towered and dest_ap.frequencies.tower_mhz is not None:
                twr_freq = dest_ap.frequencies.tower_mhz
                twr_fac = f"{dest_ap.icao} TOWER"
                self.pending_handoff_freq_mhz = twr_freq
                self.pending_handoff_issued_t = sim_time_s
                self.pending_handoff_sector_id = ""
                self.pending_handoff_facility = twr_fac
                self.flight_following_active = False
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=active_tx_freq,
                        sender=sender,
                        recipient=self.player_callsign,
                        facility=fac_enum,
                        intent=RadioIntent.CONTACT_FREQUENCY,
                        airport_icao=dest_ap.icao,
                        handoff_freq_mhz=twr_freq,
                        handoff_facility=twr_fac,
                        sector_id=cur_sec.id,
                        phraseology=f"{self.player_callsign}, contact {dest_ap.icao} Tower on {twr_freq:.2f}.",
                        msg_id=self._next_id(),
                    ),
                )
            else:
                ctaf_freq = dest_ap.frequencies.primary_tower_freq()
                self.flight_following_active = False
                self.assigned_squawk = 1200
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=active_tx_freq,
                        sender=sender,
                        recipient=self.player_callsign,
                        facility=fac_enum,
                        intent=RadioIntent.FREQ_CHANGE_APPROVED,
                        airport_icao=dest_ap.icao,
                        handoff_freq_mhz=ctaf_freq,
                        handoff_facility=f"{dest_ap.icao} CTAF",
                        squawk_code=1200,
                        sector_id=cur_sec.id,
                        phraseology=(
                            f"{self.player_callsign}, radar services terminated, squawk VFR, "
                            f"frequency change to {dest_ap.icao} CTAF {ctaf_freq:.2f} approved."
                        ),
                        msg_id=self._next_id(),
                    ),
                )

    def _handle_player_tx(
        self,
        tx: RadioMessage,
        sim_time_s: float,
        truth: SimTruthState,
        emitted: list[RadioMessage],
    ) -> None:
        # Credit completed frequency handoff on check-in / inbound / readback on target frequency
        if (
            self.pending_handoff_freq_mhz is not None
            and abs(tx.freq_mhz - self.pending_handoff_freq_mhz) <= 0.025
            and tx.intent != RadioIntent.READBACK
        ):
            self.atc_handoffs_completed += 1
            self.pending_handoff_freq_mhz = None
            self.pending_handoff_issued_t = None
            self.pending_handoff_sector_id = ""
            self.pending_handoff_facility = ""

        # Phase 11: Multi-sector TRACON / Center Flight Following, Check-in & Unable Vector
        if tx.intent in (
            RadioIntent.REQ_FLIGHT_FOLLOWING,
            RadioIntent.SECTOR_CHECK_IN,
            RadioIntent.UNABLE_VECTOR,
        ):
            sec = (
                self.world.tracon.sector_for_frequency(tx.freq_mhz, truth.lat_deg, truth.lon_deg)
                or self.world.tracon.sector_at(truth.lat_deg, truth.lon_deg)
            )
            fac_enum, sender = self._sector_facility_enum(sec, tx.freq_mhz)
            self.flight_following_active = True
            self.active_sector_id = sec.id
            self.active_sector_freq_mhz = tx.freq_mhz
            self._credit_sector_charlie_comms(sec)
            if tx.airport_icao and tx.airport_icao.upper() in self.world.airports:
                self.destination_icao = tx.airport_icao.upper()
                if tx.runway_id:
                    self.destination_runway_id = tx.runway_id.upper()
            metar = self.world.metar(lat_deg=truth.lat_deg, lon_deg=truth.lon_deg, sim_time_s=sim_time_s)

            if tx.intent == RadioIntent.UNABLE_VECTOR:
                mva_ft = self._compute_terminal_mva_ft(sec, truth.lat_deg, truth.lon_deg)
                safe_alt = max(mva_ft, round(truth.alt_msl_ft / 100.0) * 100.0)
                hdg = self.radar_vector_heading_mag_deg or wrap_360(truth.heading_true_deg - truth.env.mag_variation_deg)
                self.radar_vector_alt_msl_ft = safe_alt
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender=sender,
                        recipient=tx.sender,
                        facility=fac_enum,
                        intent=RadioIntent.RADAR_VECTOR,
                        sector_id=sec.id,
                        heading_deg=hdg,
                        altitude_ft=safe_alt,
                        phraseology=(
                            f"{tx.sender}, roger unable, climb and maintain {safe_alt:.0f}, "
                            f"fly heading {int(round(hdg)) or 360:03d}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
                return

            if self.assigned_squawk == 1200:
                self.assigned_squawk = 4521 if sec.facility_type == "CENTER" else 4215
            phrase = (
                f"{tx.sender}, {sender.title()}, squawk {self.assigned_squawk:04d}, radar contact, "
                f"altimeter {metar.altimeter_inhg:.2f}."
                if tx.intent == RadioIntent.REQ_FLIGHT_FOLLOWING
                else f"{tx.sender}, {sender.title()}, radar contact, altimeter {metar.altimeter_inhg:.2f}."
            )
            self._emit(
                emitted,
                RadioMessage(
                    sim_time_s=sim_time_s,
                    freq_mhz=tx.freq_mhz,
                    sender=sender,
                    recipient=tx.sender,
                    facility=fac_enum,
                    intent=RadioIntent.RADAR_CONTACT,
                    airport_icao=self.destination_icao,
                    sector_id=sec.id,
                    squawk_code=self.assigned_squawk,
                    altimeter_inhg=metar.altimeter_inhg,
                    phraseology=phrase,
                    msg_id=self._next_id(),
                ),
            )
            return

        if tx.intent == RadioIntent.READBACK:
            return

        # Resolve airport (explicit icao if valid, else frequency + proximity match)
        ap: Airport | None = None
        fac: RadioFacility | None = None
        if tx.airport_icao and tx.airport_icao.upper() in self.world.airports:
            cand = self.world.airports[tx.airport_icao.upper()]
            f = cand.frequencies
            if f.towered:
                if f.ground_mhz is not None and abs(tx.freq_mhz - f.ground_mhz) <= 0.025:
                    ap, fac = cand, RadioFacility.GROUND
                elif f.tower_mhz is not None and abs(tx.freq_mhz - f.tower_mhz) <= 0.025:
                    ap, fac = cand, RadioFacility.TOWER
                elif f.approach_mhz is not None and abs(tx.freq_mhz - f.approach_mhz) <= 0.025:
                    ap, fac = cand, RadioFacility.APPROACH
            else:
                if f.ctaf_mhz is not None and abs(tx.freq_mhz - f.ctaf_mhz) <= 0.025:
                    ap, fac = cand, RadioFacility.CTAF
                elif f.approach_mhz is not None and abs(tx.freq_mhz - f.approach_mhz) <= 0.025:
                    ap, fac = cand, RadioFacility.APPROACH
            # Allow any NorCal TRACON sector frequency to coordinate Class B/C transitions for `cand`
            if (
                fac is None
                and tx.intent == RadioIntent.REQ_AIRSPACE_TRANSITION
                and self.world.tracon.sector_for_frequency(tx.freq_mhz, truth.lat_deg, truth.lon_deg) is not None
            ):
                ap, fac = cand, RadioFacility.APPROACH

        if ap is None or fac is None:
            matched = self._match_airport_facility(tx.freq_mhz, truth.lat_deg, truth.lon_deg)
            if matched is None:
                return
            ap, fac = matched

        rwy_id = self._choose_active_runway(ap, tx.runway_id)
        metar = self.world.metar(icao=ap.icao, sim_time_s=sim_time_s)

        # Non-towered CTAF: advisory only (no ATC clearances)
        if fac == RadioFacility.CTAF:
            return

        # Record two-way radio communications with Class C facilities (satisfies FAR 91.130)
        if ap.frequencies.airspace_class.upper() == "C":
            self.charlie_comms_icaos.add(ap.icao.upper())

        if fac == RadioFacility.GROUND:
            if tx.intent == RadioIntent.REQ_TAXI:
                start_node = ap.nearest_node_id(truth.lat_deg, truth.lon_deg, exclude_runway=True)
                goal_node = (
                    f"RUNUP_{rwy_id}"
                    if f"RUNUP_{rwy_id}" in ap.nodes
                    else (f"HOLD_{rwy_id}" if f"HOLD_{rwy_id}" in ap.nodes else start_node)
                )
                occupied = self.traffic.occupied_taxiways(ap)
                pref_twys = self.assigned_departure_taxiways
                blk_twys: frozenset[str] = frozenset()
                if not pref_twys and "A" in occupied and "D" not in occupied:
                    blk_twys = frozenset({"A"})
                try:
                    route = ap.route_a_star(
                        start_node,
                        goal_node,
                        allow_runway=False,
                        preferred_taxiways=pref_twys,
                        blocked_taxiways=blk_twys,
                    )
                    taxi_seq = ap.extract_taxiway_sequence(route)
                except Exception:
                    taxi_seq = pref_twys or ("A",)
                self.active_taxi_clearances[ap.icao.upper()] = taxi_seq
                route_phrase = _format_taxiway_phrase(taxi_seq)
                hold_short_target = self.ground_hold_short_node or f"RWY_{rwy_id}"
                if self.ground_hold_short_node:
                    self._active_ground_hold_short_node = self.ground_hold_short_node
                    self._active_ground_hold_airport = ap.icao
                    self._active_ground_hold_freq = tx.freq_mhz
                    self._ground_hold_clear_since = None
                    hold_phrase = f"hold short of {self.ground_hold_short_node}"
                else:
                    hold_phrase = f"hold short Runway {rwy_id}"
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender=f"{ap.icao} GROUND",
                        recipient=tx.sender,
                        facility=RadioFacility.GROUND,
                        intent=RadioIntent.TAXI_CLEARANCE,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        altimeter_inhg=metar.altimeter_inhg,
                        taxi_route=taxi_seq,
                        hold_short_of=hold_short_target,
                        phraseology=(
                            f"{tx.sender}, {ap.icao} Ground, Runway {rwy_id}, "
                            f"taxi via {route_phrase}, {hold_phrase}, altimeter {metar.altimeter_inhg:.2f}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
            elif tx.intent == RadioIntent.REPORT_CLEAR_RUNWAY:
                start_node = ap.nearest_node_id(truth.lat_deg, truth.lon_deg, exclude_runway=True)
                goal_node = "PARK_1" if "PARK_1" in ap.nodes else start_node
                occupied = self.traffic.occupied_taxiways(ap)
                pref_twys = self.assigned_arrival_taxiways
                blk_twys = frozenset({"A"}) if (not pref_twys and "A" in occupied and "D" not in occupied) else frozenset()
                try:
                    route = ap.route_a_star(
                        start_node,
                        goal_node,
                        allow_runway=False,
                        preferred_taxiways=pref_twys,
                        blocked_taxiways=blk_twys,
                    )
                    taxi_seq = ap.extract_taxiway_sequence(route)
                except Exception:
                    taxi_seq = pref_twys or ("A",)
                self.active_taxi_clearances[ap.icao.upper()] = taxi_seq
                route_phrase = _format_taxiway_phrase(taxi_seq)
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender=f"{ap.icao} GROUND",
                        recipient=tx.sender,
                        facility=RadioFacility.GROUND,
                        intent=RadioIntent.TAXI_TO_PARKING,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        taxi_route=taxi_seq,
                        phraseology=f"{tx.sender}, {ap.icao} Ground, taxi to parking via {route_phrase}.",
                        msg_id=self._next_id(),
                    ),
                )
            return

        if fac == RadioFacility.APPROACH:
            if tx.intent == RadioIntent.REQ_AIRSPACE_TRANSITION:
                ap_cls = ap.frequencies.airspace_class.upper()
                if ap_cls == "B":
                    if self.deny_bravo_transition:
                        self.bravo_cleared_icaos.discard(ap.icao.upper())
                        self._emit(
                            emitted,
                            RadioMessage(
                                sim_time_s=sim_time_s,
                                freq_mhz=tx.freq_mhz,
                                sender="NORCAL APPROACH",
                                recipient=tx.sender,
                                facility=RadioFacility.APPROACH,
                                intent=RadioIntent.BRAVO_TRANSITION_DENIED,
                                airport_icao=ap.icao,
                                altimeter_inhg=metar.altimeter_inhg,
                                phraseology=(
                                    f"{tx.sender}, NorCal Approach, unable {ap.icao} Class Bravo transition, "
                                    f"remain clear of Class Bravo airspace."
                                ),
                                msg_id=self._next_id(),
                            ),
                        )
                    else:
                        self.bravo_cleared_icaos.add(ap.icao.upper())
                        self._emit(
                            emitted,
                            RadioMessage(
                                sim_time_s=sim_time_s,
                                freq_mhz=tx.freq_mhz,
                                sender="NORCAL APPROACH",
                                recipient=tx.sender,
                                facility=RadioFacility.APPROACH,
                                intent=RadioIntent.CLEARED_BRAVO_TRANSITION,
                                airport_icao=ap.icao,
                                altimeter_inhg=metar.altimeter_inhg,
                                phraseology=(
                                    f"{tx.sender}, NorCal Approach, cleared through the {ap.icao} Class Bravo "
                                    f"airspace, maintain VFR, altimeter {metar.altimeter_inhg:.2f}."
                                ),
                                msg_id=self._next_id(),
                            ),
                        )
                else:
                    self.charlie_comms_icaos.add(ap.icao.upper())
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender="NORCAL APPROACH",
                            recipient=tx.sender,
                            facility=RadioFacility.APPROACH,
                            intent=RadioIntent.AIRSPACE_TRANSITION_ACK,
                            airport_icao=ap.icao,
                            altimeter_inhg=metar.altimeter_inhg,
                            phraseology=(
                                f"{tx.sender}, NorCal Approach, radar contact, {ap.icao} Class Charlie "
                                f"transition approved, altimeter {metar.altimeter_inhg:.2f}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )
                return

            if tx.intent == RadioIntent.REQ_APPROACH:
                proc_id = tx.procedure_id or f"{ap.icao}_RNAV_{rwy_id}"
                proc = self.world.procedures.get(proc_id)
                if self.hold_next_arrival_circuits > 0:
                    self._pending_hold_circuits = self.hold_next_arrival_circuits
                    self.hold_next_arrival_circuits = 0
                    self._pending_hold_proc_id = proc_id
                    self._pending_hold_airport = ap.icao
                    self._pending_hold_rwy = rwy_id
                    hold_fix = tx.fix_name or (
                        proc.iaf_hold.fix_name
                        if (proc is not None and proc.iaf_hold is not None)
                        else (proc.iaf_fixes[0].name if (proc is not None and proc.iaf_fixes) else f"{ap.icao}IAF")
                    )
                    hold_alt = (
                        proc.iaf_hold.min_alt_msl_ft
                        if (proc is not None and proc.iaf_hold is not None)
                        else (ap.elevation_ft + 2500.0)
                    )
                    self._pending_hold_fix = hold_fix
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender="NORCAL APPROACH",
                            recipient=tx.sender,
                            facility=RadioFacility.APPROACH,
                            intent=RadioIntent.HOLD_AT_FIX,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            altimeter_inhg=metar.altimeter_inhg,
                            altitude_ft=hold_alt,
                            fix_name=hold_fix,
                            procedure_id=proc_id,
                            phraseology=(
                                f"{tx.sender}, NorCal Approach, hold as published at {hold_fix}, "
                                f"maintain {hold_alt:.0f}, expect further clearance for {proc_id}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )
                else:
                    if ap.frequencies.airspace_class.upper() == "B" and not self.deny_bravo_transition:
                        self.bravo_cleared_icaos.add(ap.icao.upper())
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender="NORCAL APPROACH",
                            recipient=tx.sender,
                            facility=RadioFacility.APPROACH,
                            intent=RadioIntent.CLEARED_APPROACH,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            altimeter_inhg=metar.altimeter_inhg,
                            procedure_id=proc_id,
                            phraseology=(
                                f"{tx.sender}, NorCal Approach, cleared {proc.title if proc else proc_id} "
                                f"approach, altimeter {metar.altimeter_inhg:.2f}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )
                return

            if tx.intent == RadioIntent.REPORT_ESTABLISHED_HOLD:
                if self._pending_hold_circuits > 1:
                    self._pending_hold_circuits -= 1
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender="NORCAL APPROACH",
                            recipient=tx.sender,
                            facility=RadioFacility.APPROACH,
                            intent=RadioIntent.HOLD_AT_FIX,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            fix_name=tx.fix_name or self._pending_hold_fix,
                            procedure_id=tx.procedure_id or self._pending_hold_proc_id,
                            phraseology=f"{tx.sender}, roger, continue holding at {tx.fix_name or self._pending_hold_fix}.",
                            msg_id=self._next_id(),
                        ),
                    )
                else:
                    self._pending_hold_circuits = 0
                    proc_id = tx.procedure_id or self._pending_hold_proc_id or f"{ap.icao}_RNAV_{rwy_id}"
                    proc = self.world.procedures.get(proc_id)
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender="NORCAL APPROACH",
                            recipient=tx.sender,
                            facility=RadioFacility.APPROACH,
                            intent=RadioIntent.CLEARED_APPROACH,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            altimeter_inhg=metar.altimeter_inhg,
                            procedure_id=proc_id,
                            phraseology=(
                                f"{tx.sender}, NorCal Approach, cleared {proc.title if proc else proc_id} "
                                f"approach, altimeter {metar.altimeter_inhg:.2f}."
                            ),
                            msg_id=self._next_id(),
                        ),
                    )
                return

            if tx.intent == RadioIntent.REPORT_MISSED_APPROACH:
                proc = self.world.procedures.get(tx.procedure_id) if tx.procedure_id else None
                mahp_name = tx.fix_name or (proc.missed_hold.fix_name if proc is not None else "MISSED HOLD")
                mahp_alt = proc.missed_hold.min_alt_msl_ft if proc is not None else (ap.elevation_ft + 2500.0)
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender="NORCAL APPROACH",
                        recipient=tx.sender,
                        facility=RadioFacility.APPROACH,
                        intent=RadioIntent.HOLD_AT_FIX,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        altitude_ft=mahp_alt,
                        fix_name=mahp_name,
                        procedure_id=tx.procedure_id,
                        phraseology=(
                            f"{tx.sender}, NorCal Approach, roger missed approach, climb and maintain "
                            f"{mahp_alt:.0f}, hold as published at {mahp_name}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
                return

            if tx.intent == RadioIntent.REPORT_INBOUND:
                _, thr, _ = ap.get_runway_by_end(rwy_id)
                has_ils = thr.ils is not None
                pat_side = "right" if thr.traffic_pattern == "RIGHT" else "left"
                intent = RadioIntent.CLEARED_ILS if (has_ils and metar.ceiling_agl_ft < 1200.0) else RadioIntent.ENTER_PATTERN
                phrase = (
                    f"{tx.sender}, NorCal Approach, cleared ILS Runway {rwy_id} approach, altimeter {metar.altimeter_inhg:.2f}."
                    if intent == RadioIntent.CLEARED_ILS
                    else f"{tx.sender}, NorCal Approach, enter {pat_side} downwind Runway {rwy_id}, altimeter {metar.altimeter_inhg:.2f}, contact {ap.icao} Tower."
                )
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender="NORCAL APPROACH",
                        recipient=tx.sender,
                        facility=RadioFacility.APPROACH,
                        intent=intent,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        altimeter_inhg=metar.altimeter_inhg,
                        altitude_ft=ap.elevation_ft + ap.pattern_altitude_agl_ft,
                        phraseology=phrase,
                        msg_id=self._next_id(),
                    ),
                )
            return

        if fac == RadioFacility.TOWER:
            occ = self.traffic.runway_occupancy(ap, rwy_id)
            if tx.intent == RadioIntent.REQ_TAKEOFF:
                if occ.on_runway or occ.short_final:
                    self._holding_short_airport = ap.icao
                    self._holding_short_rwy = rwy_id
                    self._holding_short_freq = tx.freq_mhz
                    reason = "traffic on the runway" if occ.on_runway else "traffic on short final"
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.HOLD_SHORT,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, hold short Runway {rwy_id}, {reason}.",
                            msg_id=self._next_id(),
                        ),
                    )
                else:
                    self._holding_short_airport = None
                    self._takeoff_cleared_keys.add((ap.icao, rwy_id))
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.CLEARED_FOR_TAKEOFF,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, {ap.icao} Tower, Runway {rwy_id}, cleared for takeoff.",
                            msg_id=self._next_id(),
                        ),
                    )
            elif tx.intent == RadioIntent.REPORT_INBOUND:
                _, thr_in, _ = ap.get_runway_by_end(rwy_id)
                pat_side = "right" if thr_in.traffic_pattern == "RIGHT" else "left"
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender=f"{ap.icao} TOWER",
                        recipient=tx.sender,
                        facility=RadioFacility.TOWER,
                        intent=RadioIntent.ENTER_PATTERN,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        altimeter_inhg=metar.altimeter_inhg,
                        altitude_ft=ap.elevation_ft + ap.pattern_altitude_agl_ft,
                        phraseology=(
                            f"{tx.sender}, {ap.icao} Tower, enter {pat_side} downwind Runway {rwy_id}, "
                            f"report midfield, altimeter {metar.altimeter_inhg:.2f}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
            elif tx.intent == RadioIntent.REPORT_DOWNWIND:
                if occ.on_runway or occ.base_or_final:
                    self._extending_downwind_airport = ap.icao
                    self._extending_downwind_rwy = rwy_id
                    self._extending_downwind_freq = tx.freq_mhz
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.EXTEND_DOWNWIND,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, extend downwind, traffic on final, I'll call your base.",
                            msg_id=self._next_id(),
                        ),
                    )
                else:
                    self._extending_downwind_airport = None
                    self._landing_cleared_keys.add((ap.icao, rwy_id))
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.CLEARED_TO_LAND,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, Runway {rwy_id}, cleared to land.",
                            msg_id=self._next_id(),
                        ),
                    )
            elif tx.intent == RadioIntent.REPORT_FINAL:
                if occ.on_runway:
                    self._last_go_around_t = sim_time_s
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.GO_AROUND,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, go around, traffic on Runway {rwy_id}!",
                            msg_id=self._next_id(),
                        ),
                    )
                else:
                    self._landing_cleared_keys.add((ap.icao, rwy_id))
                    self._emit(
                        emitted,
                        RadioMessage(
                            sim_time_s=sim_time_s,
                            freq_mhz=tx.freq_mhz,
                            sender=f"{ap.icao} TOWER",
                            recipient=tx.sender,
                            facility=RadioFacility.TOWER,
                            intent=RadioIntent.CLEARED_TO_LAND,
                            airport_icao=ap.icao,
                            runway_id=rwy_id,
                            phraseology=f"{tx.sender}, Runway {rwy_id}, cleared to land.",
                            msg_id=self._next_id(),
                        ),
                    )
            elif tx.intent == RadioIntent.REPORT_CLEAR_RUNWAY:
                self._landing_cleared_keys.discard((ap.icao, rwy_id))
                self._emit(
                    emitted,
                    RadioMessage(
                        sim_time_s=sim_time_s,
                        freq_mhz=tx.freq_mhz,
                        sender=f"{ap.icao} TOWER",
                        recipient=tx.sender,
                        facility=RadioFacility.TOWER,
                        intent=RadioIntent.TAXI_TO_PARKING,
                        airport_icao=ap.icao,
                        runway_id=rwy_id,
                        phraseology=f"{tx.sender}, contact Ground or taxi to parking via Alpha.",
                        msg_id=self._next_id(),
                    ),
                )
