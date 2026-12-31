"""Phase 11 Full-Physics 120 Hz JSBSim Checkrides: Multi-Sector TRACON, Vectors, Explicit Taxi & FAR 91.113."""

from __future__ import annotations

from leftseat.core.radio import RadioIntent
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.world import WindModel, WorldModel


def _run_flight(
    sim: C172PSimulation,
    pilot: GateToGatePilot,
    examiner: CheckrideExaminer,
    max_sim_s: float = 2400.0,
) -> tuple[bool, list[str]]:
    max_steps = int(max_sim_s * sim.PILOT_HZ)
    done = False
    for _ in range(max_steps):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        if done:
            break
    return done, list(pilot.bb.events)


def test_phase11_checkride1_multi_sector_tracon_handoffs_and_vectors_ksjc_ils() -> None:
    """KCCR -> NCT East Bay -> NCT South Bay (120.10) -> MVA Radar Vectors -> KSJC ILS 30L -> Tower (124.00)."""
    world = WorldModel.norcal(
        primary_icao="KCCR",
        wind=WindModel.crosswind_for_runway(320.0, crosswind_kt=5.0, gust_kt=1.5, seed=1101),
        oat_c=15.0,
        seed=1101,
    )
    kccr = world.airports["KCCR"]
    ksjc = world.airports["KSJC"]

    atc = AtcEngine(
        world=world,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        radar_vectors_arrival=True,
        destination_icao="KSJC",
        destination_runway_id="30L",
    )
    sim = C172PSimulation(world=world, atc=atc, seed=1101)
    pilot = GateToGatePilot(
        airport=kccr,
        destination_airport=ksjc,
        runway_end_id="19R",
        destination_runway_id="30L",
        cruise_alt_msl_ft=4500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        procedures=world.procedures,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2400.0,
    )
    sim.reset_airborne(
        lat_deg=37.8200,
        lon_deg=-121.9800,
        alt_msl_ft=4500.0,
        ias_kt=92.0,
        heading_true_deg=172.0,
        throttle=0.72,
        seed=1101,
    )
    examiner = CheckrideExaminer(
        airport=kccr,
        target_runway_id="19R",
        destination_airport=ksjc,
        destination_runway_id="30L",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    done, events = _run_flight(sim, pilot, examiner, max_sim_s=2400.0)
    report = examiner.finalize()

    assert done, f"Flight did not finish: phase={pilot.bb.phase}, events={events[-10:]}"
    assert report.passed, report.summary()
    assert report.metrics.landed_on_runway is True
    assert report.metrics.atc_handoffs_completed >= 2, f"Expected >=2 handoffs, got {report.metrics.atc_handoffs_completed}"
    assert any(m.intent == RadioIntent.RADAR_CONTACT and (m.squawk_code or 1200) != 1200 for m in atc.transcript)
    assert any(m.intent == RadioIntent.CONTACT_FREQUENCY for m in atc.transcript)
    assert any(m.intent in (RadioIntent.RADAR_VECTOR, RadioIntent.CLEARED_ILS) for m in atc.transcript)
    assert pilot.bb.ils_loc_captured is True
    assert report.metrics.airspace_bust_count == 0


def test_phase11_checkride2_enroute_far91113_headon_and_crossing_cpa_gauntlet() -> None:
    """KLVK -> KMOD cruise encountering head-on NORDO + right-crossing converging intruders."""
    world = WorldModel.norcal(
        primary_icao="KLVK",
        wind=WindModel(wind_from_true_deg=300.0, speed_kt=4.0, gust_kt=1.0, seed=1102),
        oat_c=17.0,
        seed=1102,
    )
    klvk = world.airports["KLVK"]
    kmod = world.airports["KMOD"]

    traffic = TrafficManager(
        [
            TrafficAircraft.enroute(
                icao_hex="A11001",
                callsign="N913HO",
                waypoints=[
                    (37.6700, -121.3503, 3500.0),
                    (37.6870, -121.4870, 3500.0),
                    (37.6955, -121.5554, 3500.0),
                ],
                speed_kt=100.0,
                cooperative_far91113=False,
            ),
            TrafficAircraft.enroute(
                icao_hex="A11002",
                callsign="N913CR",
                waypoints=[
                    (37.5080, -121.2900, 3500.0),
                    (37.8200, -121.2900, 3500.0),
                ],
                speed_kt=95.0,
                cooperative_far91113=False,
            ),
        ]
    )
    atc = AtcEngine(
        world=world,
        traffic=traffic,
        player_callsign="N172LS",
        destination_icao="KMOD",
        destination_runway_id="28R",
    )
    sim = C172PSimulation(world=world, atc=atc, seed=1102)
    pilot = GateToGatePilot(
        airport=klvk,
        destination_airport=kmod,
        runway_end_id="25R",
        destination_runway_id="28R",
        cruise_alt_msl_ft=3500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2400.0,
    )
    sim.reset_airborne(
        lat_deg=37.6870,
        lon_deg=-121.4870,
        alt_msl_ft=3500.0,
        ias_kt=92.0,
        heading_true_deg=105.0,
        throttle=0.72,
        seed=1102,
    )
    examiner = CheckrideExaminer(
        airport=klvk,
        target_runway_id="25R",
        destination_airport=kmod,
        destination_runway_id="28R",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
    )

    done, events = _run_flight(sim, pilot, examiner, max_sim_s=2600.0)
    report = examiner.finalize()

    assert done, f"Flight did not finish: phase={pilot.bb.phase}, events={events[-10:]}"
    assert report.passed, report.summary()
    assert report.metrics.landed_on_runway is True
    assert any("FAR91113_AVOID_HEAD_ON" in e for e in events), f"Missing HEAD_ON avoidance in {events}"
    assert any("FAR91113_AVOID_CROSSING_FROM_RIGHT" in e for e in events), f"Missing CROSSING avoidance in {events}"
    assert report.metrics.min_airborne_traffic_sep_nm >= 0.45, (
        f"Airborne sep too tight: {report.metrics.min_airborne_traffic_sep_nm:.2f} nm"
    )
    assert "NEAR_MIDAIR_COLLISION" not in {v.code for v in report.violations}


def test_phase11_checkride3_explicit_taxi_delta_and_ground_queue_yield_ksjc() -> None:
    """KSJC cold-and-dark gate-to-gate with explicit Delta clearance, AIM 4-3-18 readback & queue yield."""
    world = WorldModel.norcal(
        primary_icao="KSJC",
        wind=WindModel(wind_from_true_deg=310.0, speed_kt=4.0, gust_kt=1.0, seed=1103),
        oat_c=16.0,
        seed=1103,
    )
    ksjc = world.airports["KSJC"]

    alpha_route = ksjc.route_a_star("A_END", "A_RAMP_S", allow_runway=False)
    lead_route = ksjc.route_a_star("D_2", "HOLD_30L", allow_runway=False)
    traffic = TrafficManager(
        [
            TrafficAircraft.on_ground_taxi(
                icao_hex="A11010",
                callsign="N412AL",
                airport=ksjc,
                route_nodes=alpha_route,
                speed_kt=5.0,
                hold_at_index=1,
                hold_duration_s=160.0,
            ),
            TrafficAircraft.on_ground_taxi(
                icao_hex="A11011",
                callsign="N618LD",
                airport=ksjc,
                route_nodes=lead_route,
                speed_kt=3.4,
                hold_at_index=len(lead_route) - 2,
                hold_duration_s=45.0,
                depart_runway_id="30L",
            ),
        ]
    )
    atc = AtcEngine(
        world=world,
        traffic=traffic,
        player_callsign="N172LS",
        assigned_departure_taxiways=("D", "A1"),
        destination_icao="KSJC",
        destination_runway_id="30L",
    )
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", atc=atc, seed=1103)
    pilot = GateToGatePilot(
        airport=ksjc,
        destination_airport=ksjc,
        runway_end_id="30L",
        destination_runway_id="30L",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=1600.0,
    )
    examiner = CheckrideExaminer(
        airport=ksjc,
        target_runway_id="30L",
        parking_node_id="PARK_1",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
    )

    done, events = _run_flight(sim, pilot, examiner, max_sim_s=1600.0)
    report = examiner.finalize()

    assert done, f"Flight did not finish: phase={pilot.bb.phase}, events={events[-10:]}"
    assert report.passed, report.summary()
    assert report.metrics.returned_to_parking is True
    assert report.metrics.shutdown_secured is True
    assert any(m.intent == RadioIntent.TAXI_CLEARANCE and "D" in m.taxi_route for m in atc.transcript)
    assert any(m.intent == RadioIntent.READBACK for m in atc.transcript)
    assert any("GROUND_TRAFFIC_YIELD_" in e for e in events), f"Expected ground yield in {events}"
    assert report.metrics.min_ground_traffic_sep_m >= 18.0, (
        f"Ground standoff too small: {report.metrics.min_ground_traffic_sep_m:.1f} m"
    )
    assert "TAXI_ROUTE_DEVIATION" not in {v.code for v in report.violations}
    assert "GROUND_TRAFFIC_COLLISION" not in {v.code for v in report.violations}


def test_phase11_checkride4_headon_ground_blocker_reroute_and_far91113_overtake_kpao_khaf() -> None:
    """KPAO -> KHAF: opposing ground traffic blocks Alpha -> dynamic reroute via Delta, then coastal right-overtake & CTAF."""
    world = WorldModel.norcal(
        primary_icao="KPAO",
        wind=WindModel(wind_from_true_deg=305.0, speed_kt=4.0, gust_kt=1.0, seed=1104),
        oat_c=14.0,
        seed=1104,
    )
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]

    # Opposing aircraft enters Alpha northbound right as ownship approaches Alpha from PARK_1 -> triggers dynamic Delta reroute
    opposing_route = kpao.route_a_star("A_1_N", "A_RAMP_N", allow_runway=False)
    traffic = TrafficManager(
        [
            TrafficAircraft.on_ground_taxi(
                icao_hex="A11030",
                callsign="N707OP",
                airport=kpao,
                route_nodes=opposing_route,
                speed_kt=3.6,
                hold_at_index=1,
                hold_duration_s=120.0,
                yield_to_others=True,
            ),
            # Slower 68 kt coastal aircraft timed ahead on KPAO -> KHAF cruise leg for FAR 91.113(f) right overtake
            TrafficAircraft.enroute(
                icao_hex="A11031",
                callsign="N680SL",
                waypoints=[
                    (37.4550, -121.9950, 3500.0),
                    (37.5300, -122.6200, 3500.0),
                ],
                speed_kt=68.0,
                cooperative_far91113=False,
            ),
        ]
    )
    # Explicit Alpha clearance initially, then opposing blocker forces FAR 91.3 dynamic Delta reroute
    atc = AtcEngine(
        world=world,
        traffic=traffic,
        player_callsign="N172LS",
        assigned_departure_taxiways=("A", "A1"),
        destination_icao="KHAF",
        destination_runway_id="30",
    )
    sim = C172PSimulation(world=world, parking_node_id="PARK_1", atc=atc, seed=1104)
    pilot = GateToGatePilot(
        airport=kpao,
        destination_airport=khaf,
        runway_end_id="31",
        destination_runway_id="30",
        cruise_alt_msl_ft=3500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        airports_catalog=world.airports,
        use_atc=True,
        mission_timeout_s=2400.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
    )

    done, events = _run_flight(sim, pilot, examiner, max_sim_s=2400.0)
    report = examiner.finalize()

    assert done, f"Flight did not finish: phase={pilot.bb.phase}, events={events[-10:]}"
    assert report.passed, report.summary()
    assert report.metrics.returned_to_parking is True
    assert report.metrics.shutdown_secured is True
    assert any("GROUND_TRAFFIC_REROUTE_AVOID_A" in e for e in events), f"Expected dynamic Delta reroute in {events}"
    assert any("FAR91113_AVOID_OVERTAKING" in e for e in events), f"Expected FAR 91.113(f) overtake in {events}"
    assert any(m.intent == RadioIntent.FREQ_CHANGE_APPROVED for m in atc.transcript)
    assert report.metrics.min_ground_traffic_sep_m >= 18.0
    assert report.metrics.min_airborne_traffic_sep_nm >= 0.30


def test_phase11_checkride5_high_sierra_zoa_center_to_reno_approach_krno_class_c() -> None:
    """KTRK -> Oakland Center (127.95) -> Reno Approach (119.20) -> MVA Vectors KRNO ILS 17R -> KRNO Tower (118.70)."""
    world = WorldModel.norcal(
        primary_icao="KTRK",
        wind=WindModel(wind_from_true_deg=260.0, speed_kt=5.0, gust_kt=1.5, seed=1105),
        oat_c=12.0,
        seed=1105,
    )
    ktrk = world.airports["KTRK"]
    krno = world.airports["KRNO"]

    atc = AtcEngine(
        world=world,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        radar_vectors_arrival=True,
        destination_icao="KRNO",
        destination_runway_id="17R",
    )
    sim = C172PSimulation(world=world, atc=atc, seed=1105)
    pilot = GateToGatePilot(
        airport=ktrk,
        destination_airport=krno,
        runway_end_id="29",
        destination_runway_id="17R",
        cruise_alt_msl_ft=9500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        procedures=world.procedures,
        airports_catalog=world.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=2600.0,
    )
    sim.reset_airborne(
        lat_deg=39.4600,
        lon_deg=-120.1100,
        alt_msl_ft=9500.0,
        ias_kt=88.0,
        heading_true_deg=78.0,
        throttle=0.85,
        seed=1105,
    )
    examiner = CheckrideExaminer(
        airport=ktrk,
        target_runway_id="29",
        destination_airport=krno,
        destination_runway_id="17R",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airspace=world.airspace,
        atc=atc,
        enforce_airspace=True,
    )

    done, events = _run_flight(sim, pilot, examiner, max_sim_s=2600.0)
    report = examiner.finalize()

    assert done, f"Flight did not finish: phase={pilot.bb.phase}, events={events[-10:]}"
    assert report.passed, report.summary()
    assert report.metrics.landed_on_runway is True
    assert report.metrics.atc_handoffs_completed >= 2, f"Expected >=2 handoffs, got {report.metrics.atc_handoffs_completed}"
    assert report.metrics.airspace_bust_count == 0
    assert any(
        m.intent == RadioIntent.CONTACT_FREQUENCY and m.handoff_freq_mhz is not None and abs(m.handoff_freq_mhz - 119.20) <= 0.025
        for m in atc.transcript
    ), "Expected ZOA -> Reno Approach (119.20) handoff"
    assert any(
        m.intent == RadioIntent.CONTACT_FREQUENCY and m.handoff_freq_mhz is not None and abs(m.handoff_freq_mhz - 118.70) <= 0.025
        for m in atc.transcript
    ), "Expected Reno Approach -> KRNO Tower (118.70) handoff"


def test_phase11_checkride6_unable_vector_sierra_ridge_and_non_ils_vector_release() -> None:
    """Verify TAWS corridor UNABLE_VECTOR rejection over rising Sierra ridge & non-ILS towered vector release."""
    # Part A: Rising Sierra ridge 3 nm ahead over Lake Tahoe -> UNABLE_VECTOR + safe MVA re-vector
    world_sierra = WorldModel.norcal(primary_icao="KTVL", seed=1106)
    ktvl = world_sierra.airports["KTVL"]
    krno = world_sierra.airports["KRNO"]
    atc_s = AtcEngine(
        world=world_sierra,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        destination_icao="KRNO",
        destination_runway_id="17R",
    )
    sim_s = C172PSimulation(world=world_sierra, atc=atc_s, seed=1106)
    pilot_s = GateToGatePilot(
        airport=ktvl,
        destination_airport=krno,
        runway_end_id="18",
        destination_runway_id="17R",
        cruise_alt_msl_ft=9500.0,
        terrain=world_sierra.terrain,
        obstacles=world_sierra.obstacles,
        airspace=world_sierra.airspace,
        procedures=world_sierra.procedures,
        airports_catalog=world_sierra.airports,
        use_atc=True,
        start_airborne=True,
    )
    sim_s.reset_airborne(
        lat_deg=39.00,
        lon_deg=-119.95,
        alt_msl_ft=9500.0,
        ias_kt=88.0,
        heading_true_deg=90.0,
        throttle=0.82,
        seed=1106,
    )
    for k in range(240):
        if k == 60:
            atc_s.issue_custom_vector(
                sim_s.truth.sim_time_s,
                sim_s.truth,
                heading_delta_deg=0.0,
                duration_s=30.0,
                freq_mhz=sim_s.actuators.com_freq_mhz,
                altitude_msl_ft=7200.0,
            )
        act, done = pilot_s.step(sim_s.sensors, sim_s.pilot_dt)
        sim_s.step_pilot_cycle(act, pilot_phase=pilot_s.bb.phase)
        if done:
            break
    assert any(m.intent == RadioIntent.UNABLE_VECTOR for m in atc_s.transcript), "Expected UNABLE_VECTOR for ridge ahead"
    assert (pilot_s.radio.state.vector_alt_msl_ft or 0.0) >= 8500.0
    assert sim_s.truth.alt_msl_ft >= 8800.0

    # Part B: Non-ILS towered airport (KPAO 31) with radar_vectors_arrival=True releases vectors & lands cleanly
    world_bay = WorldModel.norcal(primary_icao="KRHV", seed=1107)
    krhv = world_bay.airports["KRHV"]
    kpao = world_bay.airports["KPAO"]
    atc_b = AtcEngine(
        world=world_bay,
        traffic=TrafficManager(),
        player_callsign="N172LS",
        radar_vectors_arrival=True,
        destination_icao="KPAO",
        destination_runway_id="31",
    )
    sim_b = C172PSimulation(world=world_bay, atc=atc_b, seed=1107)
    pilot_b = GateToGatePilot(
        airport=krhv,
        destination_airport=kpao,
        runway_end_id="31R",
        destination_runway_id="31",
        cruise_alt_msl_ft=3500.0,
        terrain=world_bay.terrain,
        obstacles=world_bay.obstacles,
        airspace=world_bay.airspace,
        procedures=world_bay.procedures,
        airports_catalog=world_bay.airports,
        use_atc=True,
        start_airborne=True,
        mission_timeout_s=1200.0,
    )
    sim_b.reset_airborne(
        lat_deg=37.33,
        lon_deg=-121.82,
        alt_msl_ft=3500.0,
        ias_kt=92.0,
        heading_true_deg=305.0,
        throttle=0.72,
        seed=1107,
    )
    ex_b = CheckrideExaminer(
        airport=krhv,
        target_runway_id="31R",
        destination_airport=kpao,
        destination_runway_id="31",
        require_gate_to_gate=False,
        terrain=world_bay.terrain,
        obstacles=world_bay.obstacles,
        airspace=world_bay.airspace,
        atc=atc_b,
    )
    done_b, events_b = _run_flight(sim_b, pilot_b, ex_b, max_sim_s=1200.0)
    rep_b = ex_b.finalize()
    assert done_b, f"Non-ILS vectored flight did not finish: phase={pilot_b.bb.phase}, events={events_b[-10:]}"
    assert rep_b.passed, rep_b.summary()
    assert rep_b.metrics.landed_on_runway is True
    assert any(m.intent == RadioIntent.CLEARED_APPROACH for m in atc_b.transcript)
