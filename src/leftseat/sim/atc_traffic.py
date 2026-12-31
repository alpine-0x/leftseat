"""Rule-based Ground / Tower / Approach / CTAF ATC and Kinematic ADS-B Pattern Traffic.

Lives strictly under `leftseat.sim/`. Communicates with `pilot/` EXCLUSIVELY via
`AdsbTarget` and `RadioMessage` packets on `AvionicsSensorBus` / `CockpitActuatorBus`.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from leftseat.core.airport import Airport
from leftseat.core.bus import AdsbTarget
from leftseat.core.geo import (
    FT_PER_M,
    KT_TO_MPS,
    distance_m,
    heading_diff_deg,
    wrap_360,
)
from leftseat.core.radio import RadioFacility, RadioIntent, RadioMessage
from leftseat.sim.truth import SimTruthState
from leftseat.sim.world import WorldModel


@dataclass(slots=True)
class TrafficAircraft:
    """Kinematic ADS-B traffic aircraft executing taxi, takeoff, pattern, landing, or incursion."""

    icao_hex: str
    callsign: str
    airport: Airport
    runway_end_id: str
    stage: str = "DOWNWIND"  # PARKED, HOLD_SHORT, TAKEOFF_ROLL, UPWIND, CROSSWIND, DOWNWIND, BASE, FINAL, LANDING_ROLLOUT, EXITING, RUNWAY_INCURSION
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

    def __post_init__(self) -> None:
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

    def step(self, dt: float, sim_time_s: float, msg_id_fn) -> RadioMessage | None:
        """Advance traffic kinematics by `dt` and optionally emit a CTAF self-announce packet."""
        if not self.active:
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

    def to_adsb_target(self) -> AdsbTarget:
        rwy, _, _ = self.airport.get_runway_by_end(self.runway_end_id)
        e, n = rwy.enu_from_local(
            self.runway_end_id,
            self.along_m,
            self.cross_m,
            self.airport.ref_lat_deg,
            self.airport.ref_lon_deg,
        )
        lat, lon = self.airport.enu_to_latlon(e, n)
        return AdsbTarget(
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

    def step(self, dt: float, sim_time_s: float) -> tuple[tuple[AdsbTarget, ...], list[RadioMessage]]:
        targets: list[AdsbTarget] = []
        msgs: list[RadioMessage] = []
        for ac in self.aircraft:
            if not ac.active:
                continue
            msg = ac.step(dt, sim_time_s, self._next_msg_id)
            if msg is not None:
                msgs.append(msg)
            targets.append(ac.to_adsb_target())
        return tuple(targets), msgs

    def current_adsb_targets(self) -> tuple[AdsbTarget, ...]:
        return tuple(ac.to_adsb_target() for ac in self.aircraft if ac.active)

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


class AtcEngine:
    """Rule-based Ground / Tower / Approach / CTAF ATC state-machine controller."""

    def __init__(
        self,
        world: WorldModel,
        traffic: TrafficManager | None = None,
        player_callsign: str = "N172LS",
        deny_bravo_transition: bool = False,
        hold_next_arrival_circuits: int = 0,
    ) -> None:
        self.world = world
        self.traffic = traffic if traffic is not None else TrafficManager()
        self.player_callsign = player_callsign
        self.deny_bravo_transition = bool(deny_bravo_transition)
        self.hold_next_arrival_circuits = max(0, int(hold_next_arrival_circuits))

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
        adsb_targets, traffic_msgs = self.traffic.step(dt, sim_time_s)
        emitted: list[RadioMessage] = []
        for tmsg in traffic_msgs:
            self.transcript.append(tmsg)
            emitted.append(tmsg)

        # 1. Process incoming pilot transmission (if avionics powered & new msg_id)
        if avionics_powered and player_tx is not None and player_tx.msg_id != self._last_tx_msg_id:
            self._last_tx_msg_id = player_tx.msg_id
            self.transcript.append(player_tx)
            self._handle_player_tx(player_tx, sim_time_s, truth, emitted)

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

        # Filter outgoing radio messages to player's tuned COM1 frequency
        if not avionics_powered:
            return adsb_targets, ()
        rx_for_player = tuple(
            m for m in emitted if abs(m.freq_mhz - com_freq_mhz) <= 0.025
        )
        return adsb_targets, rx_for_player

    def _handle_player_tx(
        self,
        tx: RadioMessage,
        sim_time_s: float,
        truth: SimTruthState,
        emitted: list[RadioMessage],
    ) -> None:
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
                        phraseology=(
                            f"{tx.sender}, {ap.icao} Ground, Runway {rwy_id}, "
                            f"taxi via Alpha, hold short Runway {rwy_id}, altimeter {metar.altimeter_inhg:.2f}."
                        ),
                        msg_id=self._next_id(),
                    ),
                )
            elif tx.intent == RadioIntent.REPORT_CLEAR_RUNWAY:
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
                        phraseology=f"{tx.sender}, {ap.icao} Ground, taxi to parking via Alpha.",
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
