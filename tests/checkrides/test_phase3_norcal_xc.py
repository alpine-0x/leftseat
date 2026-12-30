"""Phase 3 Headless Checkride Suite: NorCal Cross-Country, High-DA KTVL, ATC & ADS-B Traffic.

All flights run strictly across the Zero-Cheat Hardware Boundary (`AvionicsSensorBus` /
`CockpitActuatorBus`) at 120 Hz JSBSim physics + 60 Hz pilot executive, audited by the
independent ground-truth `CheckrideExaminer`:
1. KPAO -> KHAF Cross-Country (Santa Cruz ridge terrain, Peak-EGT cruise leaning, CTAF + ADS-B traffic)
2. KSQL -> KLVK Cross-Country (Towered Ground/Tower ATC, 3D weather cell crosswind, ILS reception)
3. KTVL High-Density-Altitude Pattern (6,268 ft MSL, +18 C -> ~8,200 ft DA, static takeoff leaning)
4. Active ADS-B Traffic + Tower ATC: Hold-Short, Pattern Spacing (Extend Downwind), & Runway-Incursion Go-Around
"""

from __future__ import annotations

from leftseat.pilot.executive.bt import Status
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def test_xc_kpao_to_khaf_over_santa_cruz_ridge_with_ctaf_and_adsb_traffic() -> None:
    """Full ramp-to-ramp KPAO -> KHAF cross-country with ridge clearance, Peak-EGT leaning & ADS-B traffic."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=18.0, altimeter_inhg=29.96)
    kpao = world.airports["KPAO"]
    khaf = world.airports["KHAF"]

    # Active kinematic ADS-B pattern traffic flying circuits at non-towered KHAF
    traffic = TrafficManager(
        [
            TrafficAircraft.on_pattern(
                "A44101", "N441HF", khaf, "30", stage="CROSSWIND", touch_and_go=True
            )
        ]
    )
    atc = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=301,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=4500.0,
        cruise_ias_kt=92.0,
        terrain=world.terrain,
        use_atc=True,
        mission_timeout_s=2600.0,
        max_go_arounds=3,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        destination_airport=khaf,
        destination_runway_id="30",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=4500.0,
        cruise_ias_kt=92.0,
        cruise_heading_true_deg=None,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
    )

    res = sim.run_headless(
        pilot.step,
        max_sim_seconds=2500.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.cruise_mixture_leaned
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    m = report.metrics
    assert m.took_off and m.landed_on_runway and m.exited_runway
    assert m.returned_to_parking and m.shutdown_secured
    assert m.high_da_mixture_leaned
    assert m.min_enroute_agl_ft >= 800.0
    assert m.taxi_centerline_rms_m < 1.5
    assert m.cruise_samples > 100
    assert m.cruise_max_alt_err_ft <= 100.0
    assert m.cruise_max_ias_err_kt <= 10.0

    td = m.touchdowns[0]
    assert td.runway_end_id == "30"
    assert 0.0 <= td.along_m <= 508.0
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0

    # Verify both KPAO Tower ATC and KHAF CTAF traffic logs were active
    assert any(e.direction == "RX" and "KPAO" in e.sender for e in pilot.radio.log)
    assert any("KHAF" in e.phraseology for e in pilot.radio.log)
    assert res.realtime_factor >= 60.0


def test_xc_ksql_to_klvk_towered_atc_crosswind_and_ils_reception() -> None:
    """Full ramp-to-ramp KSQL -> KLVK cross-country with Towered ATC, 3D crosswind cell & ILVK ILS."""
    world_base = WorldModel.norcal("KSQL")
    klvk = world_base.airports["KLVK"]
    _, thr25r, _ = klvk.get_runway_by_end("25R")

    # Inland valley crosswind weather cell centered over Livermore (KLVK)
    lvk_cell = WeatherCell(
        name="LivermoreValleyCrosswind",
        center_lat_deg=klvk.ref_lat_deg,
        center_lon_deg=klvk.ref_lon_deg,
        radius_nm=10.0,
        wind=WindModel.crosswind_for_runway(
            thr25r.heading_true_deg,
            crosswind_kt=8.0,
            gust_kt=2.5,
            from_right=True,
            headwind_kt=3.0,
            seed=302,
        ),
        oat_sl_c=20.0,
        dewpoint_sl_c=7.0,
        altimeter_inhg=30.04,
        cloud_base_msl_ft=11000.0,
        visibility_sm=10.0,
    )
    world = WorldModel.norcal(
        "KSQL",
        wind=WindModel.calm(),
        weather_cells=[lvk_cell],
        oat_c=17.0,
        altimeter_inhg=29.92,
    )
    ksql = world.airports["KSQL"]
    klvk = world.airports["KLVK"]
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=302,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=ksql,
        runway_end_id="30",
        destination_airport=klvk,
        destination_runway_id="25R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=92.0,
        terrain=world.terrain,
        use_atc=True,
        mission_timeout_s=2800.0,
    )
    examiner = CheckrideExaminer(
        airport=ksql,
        target_runway_id="30",
        parking_node_id="PARK_1",
        destination_airport=klvk,
        destination_runway_id="25R",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        cruise_ias_kt=92.0,
        cruise_heading_true_deg=None,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
    )

    ils_received_ident = ""

    def step_and_observe_ils(sensors, dt):
        nonlocal ils_received_ident
        if sensors.ils_valid and sensors.ils_ident:
            ils_received_ident = sensors.ils_ident
        return pilot.step(sensors, dt)

    sim.run_headless(
        step_and_observe_ils,
        max_sim_seconds=2700.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.cruise_mixture_leaned
    assert ils_received_ident == "ILVK"
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    m = report.metrics
    assert m.took_off and m.landed_on_runway and m.exited_runway
    assert m.returned_to_parking and m.shutdown_secured
    assert m.high_da_mixture_leaned
    assert m.taxi_centerline_rms_m < 1.5
    td = m.touchdowns[0]
    assert td.runway_end_id == "25R"
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0

    # Verify both KSQL & KLVK towered ATC clearances occurred
    assert "KSQL" in pilot.radio.state.taxi_cleared_airports
    assert ("KSQL", "30") in pilot.radio.state.takeoff_cleared_keys
    assert ("KLVK", "25R") in pilot.radio.state.landing_cleared_keys


def test_high_altitude_ktvl_density_altitude_leaning_pattern_checkride() -> None:
    """High-elevation KTVL (6,268 ft MSL, +18 C -> ~8,200 ft DA) full ramp-to-ramp pattern."""
    world = WorldModel.norcal("KTVL", wind=WindModel.calm(), oat_c=18.0, altimeter_inhg=30.02)
    ktvl = world.airports["KTVL"]
    _, thr18, _ = ktvl.get_runway_by_end("18")
    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=303,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="18",
        cruise_ias_kt=88.0,
        terrain=world.terrain,
        use_atc=True,
        mission_timeout_s=1500.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="18",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=ktvl.elevation_ft + 1000.0,
        cruise_ias_kt=88.0,
        cruise_heading_true_deg=(thr18.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
        require_high_da_leaning=True,
    )

    sim.run_headless(
        pilot.step,
        max_sim_seconds=1450.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-10:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.takeoff_mixture_leaned
    assert 0.50 <= pilot.bb.takeoff_mixture <= 0.85
    assert report.passed, report.summary()
    assert len(report.violations) == 0

    m = report.metrics
    assert m.max_density_alt_ft >= 8000.0
    assert m.high_da_mixture_leaned
    assert m.took_off and m.landed_on_runway and m.exited_runway
    assert m.returned_to_parking and m.shutdown_secured
    assert m.taxi_centerline_rms_m < 1.5
    td = m.touchdowns[0]
    assert td.runway_end_id == "18"
    assert abs(td.cross_m) < 3.0
    assert td.sink_rate_fpm < 250.0
    assert td.crab_deg < 3.0


def test_active_adsb_traffic_hold_short_pattern_spacing_and_runway_incursion_go_around() -> None:
    """Verifies ATC Hold-Short, Downwind Pattern Spacing, AND Runway-Incursion Go-Around in one flight."""
    world = WorldModel.norcal("KPAO", wind=WindModel.calm(), oat_c=15.0)
    kpao = world.airports["KPAO"]
    _, thr31, _ = kpao.get_runway_by_end("31")
    traffic = TrafficManager()
    atc = AtcEngine(world=world, traffic=traffic, player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=304,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        use_atc=True,
        mission_timeout_s=1800.0,
        max_go_arounds=3,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        parking_node_id="PARK_1",
        cruise_alt_msl_ft=kpao.elevation_ft + 1000.0,
        cruise_ias_kt=90.0,
        cruise_heading_true_deg=(thr31.heading_true_deg + 180.0) % 360.0,
        require_gate_to_gate=True,
    )

    spawned_hold_short_traffic = False
    spawned_spacing_traffic = False
    spawned_incursion_traffic = False

    def step_with_dynamic_traffic(sensors, dt):
        nonlocal spawned_hold_short_traffic, spawned_spacing_traffic, spawned_incursion_traffic

        # 1. When pilot arrives at Hold Short, spawn traffic on short final that lands & exits (~12 s)
        if not spawned_hold_short_traffic and "BEFORE_TAKEOFF_CHECKLIST_COMPLETE" in pilot.bb.events:
            spawned_hold_short_traffic = True
            traffic.add(
                TrafficAircraft.runway_intruder(
                    "A50001", "N501HS", kpao, "31", along_m=100.0, hold_duration_s=10.0
                )
            )

        # 2. Abeam threshold on first downwind, spawn traffic on final so Tower issues EXTEND_DOWNWIND & pilot spaces
        if (
            not spawned_spacing_traffic
            and pilot.bb.go_around_count == 0
            and "ABEAM_THRESHOLD_CARB_HEAT_ON_FLAPS_10" in pilot.bb.events
        ):
            spawned_spacing_traffic = True
            traffic.clear()
            traffic.add(
                TrafficAircraft.on_pattern(
                    "A50002", "N502SP", kpao, "31", stage="FINAL", along_m=-1800.0, touch_and_go=False
                )
            )

        # 3. On short final (< 350 ft AGL), spawn a runway intruder that triggers Tower/ADS-B GO-AROUND
        if (
            not spawned_incursion_traffic
            and pilot.bb.go_around_count == 0
            and "PATTERN_TURNING_FINAL_RWY_31" in pilot.bb.events
            and sim.truth.alt_agl_ft < 350.0
        ):
            spawned_incursion_traffic = True
            traffic.clear()
            traffic.add(
                TrafficAircraft.runway_intruder(
                    "A50003", "N503IN", kpao, "31", along_m=130.0, hold_duration_s=25.0
                )
            )

        return pilot.step(sensors, dt)

    sim.run_headless(
        step_with_dynamic_traffic,
        max_sim_seconds=1700.0,
        examiner=examiner,
        phase_fn=lambda: pilot.bb.phase,
    )
    report = examiner.finalize()

    assert spawned_hold_short_traffic
    assert spawned_spacing_traffic
    assert spawned_incursion_traffic

    assert pilot.last_status == Status.SUCCESS, f"phase={pilot.bb.phase}, events={pilot.bb.events[-12:]}"
    assert pilot.bb.outcome == "FLIGHT_COMPLETE"
    assert pilot.bb.atc_hold_short_waited
    assert pilot.bb.pattern_downwind_extended
    assert pilot.bb.go_around_count == 1
    assert pilot.bb.last_go_around_reason in ("ATC_DIRECTED_GO_AROUND", "RUNWAY_OCCUPIED_ADSB", "RUNWAY_INCURSION_ADSB")
    assert report.passed, report.summary()
    assert len(report.violations) == 0
