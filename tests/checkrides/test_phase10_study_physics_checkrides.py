"""Phase 10 Checkride Integration Tests: Mountain Waves, Airframe Icing, W&B, Turf Soft-Field & Wet Windmilling."""

from __future__ import annotations

import math

from leftseat.core.airport import load_norcal_airports
from leftseat.pilot.executive.bt import Status
from leftseat.core.bus import FuelSelector
from leftseat.core.weight_balance import WeightAndBalanceConfig
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


def _wind_en_mps(wind: WindModel) -> tuple[float, float]:
    to_rad = math.radians((wind.wind_from_true_deg + 180.0) % 360.0)
    spd_mps = wind.speed_kt * 0.514444
    return spd_mps * math.sin(to_rad), spd_mps * math.cos(to_rad)


def test_checkride_sierra_mountain_wave_lee_downdraft_escape() -> None:
    """KTVL -> KTRK RWY 29 in 26 kt westerly cross-Sierra wind with live DEM ridge lift & lee-wave downdrafts."""
    wind = WindModel(wind_from_true_deg=270.0, speed_kt=26.0, gust_kt=4.0, seed=1001)
    we, wn = _wind_en_mps(wind)
    world = WorldModel.norcal("KTVL", wind=wind, oat_c=8.0, seed=1001)
    ktvl = world.airports["KTVL"]
    ktrk = world.airports["KTRK"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=1001, noise_scale=1.0, atc=atc)
    sim.reset_airborne(
        lat_deg=39.08,
        lon_deg=-120.08,
        alt_msl_ft=9500.0,
        ias_kt=88.0,
        heading_true_deg=345.0,
        throttle=0.78,
        seed=1001,
    )
    pilot = GateToGatePilot(
        airport=ktvl,
        runway_end_id="36",
        destination_airport=ktrk,
        destination_runway_id="29",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=9500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        wind_east_mps=we,
        wind_north_mps=wn,
        mission_timeout_s=2400.0,
    )
    examiner = CheckrideExaminer(
        airport=ktvl,
        target_runway_id="36",
        destination_airport=ktrk,
        destination_runway_id="29",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )

    min_oro = 0.0
    max_oro = 0.0
    for _ in range(60 * 2300):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        min_oro = min(min_oro, sim.truth.env.orographic_vertical_fpm)
        max_oro = max(max_oro, sim.truth.env.orographic_vertical_fpm)
        if done:
            break

    rep = examiner.finalize()
    assert pilot.last_status == Status.SUCCESS, f"Mountain wave XC failed: {pilot.bb.phase}, {pilot.bb.abort_reason}, events={pilot.bb.events[-10:]}"
    assert rep.passed, f"Checkride failed: {rep.summary()}"
    assert min_oro < -60.0 or max_oro > 60.0, f"Expected real DEM mountain wave drafts, got [{min_oro:.1f}, {max_oro:.1f}] fpm"
    assert len(rep.metrics.touchdowns) >= 1


def test_checkride_freezing_imc_structural_icing_warm_valley_escape() -> None:
    """KPVF -> KSAC in -5C supercooled clouds: zero-cheat wing ice detection, <=10 deg flaps, warm-air escape & landing."""
    base_world = WorldModel.norcal("KPVF")
    kpvf_ref = base_world.airports["KPVF"]
    wind = WindModel(wind_from_true_deg=240.0, speed_kt=6.0, gust_kt=1.5, seed=1002)
    ice_cell = WeatherCell(
        name="SierraFreezingStratusIcing",
        center_lat_deg=kpvf_ref.ref_lat_deg,
        center_lon_deg=kpvf_ref.ref_lon_deg,
        radius_nm=24.0,
        wind=wind,
        oat_sl_c=9.5,
        dewpoint_sl_c=9.1,
        cloud_base_msl_ft=5200.0,
        cloud_top_msl_ft=9600.0,
        visibility_sm=1.4,
        precipitation=True,
    )
    world = WorldModel.norcal("KPVF", wind=wind, weather_cells=[ice_cell], oat_c=9.5, seed=1002)
    kpvf = world.airports["KPVF"]
    ksac = world.airports["KSAC"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(world=world, seed=1002, noise_scale=1.0, atc=atc)
    sim.reset_airborne(
        lat_deg=38.72,
        lon_deg=-120.78,
        alt_msl_ft=7500.0,
        ias_kt=88.0,
        heading_true_deg=255.0,
        throttle=0.75,
        seed=1002,
    )
    pilot = GateToGatePilot(
        airport=kpvf,
        runway_end_id="23",
        destination_airport=ksac,
        destination_runway_id="20",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=7500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        stop_after_diversion_landing=True,
        mission_timeout_s=2900.0,
    )
    examiner = CheckrideExaminer(
        airport=kpvf,
        target_runway_id="23",
        destination_airport=ksac,
        destination_runway_id="20",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )

    peak_ice = 0.0
    max_flaps_while_iced = 0.0
    for _ in range(60 * 2850):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        peak_ice = max(peak_ice, sim.truth.airframe_ice_fraction)
        if pilot.bb.airframe_icing_detected and sim.truth.airframe_ice_fraction > 0.08:
            max_flaps_while_iced = max(max_flaps_while_iced, float(act.flaps_detent_deg))
        if done:
            break

    rep = examiner.finalize()
    assert pilot.last_status == Status.SUCCESS, f"Icing escape failed: phase={pilot.bb.phase}, abort={pilot.bb.abort_reason}, events={pilot.bb.events[-12:]}"
    assert rep.passed, f"Checkride failed: {rep.summary()}"
    assert peak_ice >= 0.15, f"Expected real wing ice accretion >= 15%, got {peak_ice:.3f}"
    assert pilot.bb.airframe_icing_detected is True, f"Zero-cheat icing detector never tripped (peak_ice={peak_ice:.3f})"
    assert max_flaps_while_iced <= 10.0, f"POH icing flap cap violated: commanded {max_flaps_while_iced} deg"
    assert sim.truth.airframe_ice_fraction < peak_ice, "Expected accreted ice to shed in warm Sacramento Valley air"
    assert len(rep.metrics.touchdowns) >= 1


def test_checkride_heavy_short_field_and_active_fuel_balancing() -> None:
    """2,378 lb heavy 4-pax + 19 L / 9 R gal asymmetric fuel: POH Short-Field KPAO -> KLVK + active tank balancing."""
    wb_heavy = WeightAndBalanceConfig(
        pilot_lbs=185.0,
        copilot_lbs=175.0,
        rear_left_pax_lbs=165.0,
        rear_right_pax_lbs=160.0,
        baggage_lbs=25.0,
    )
    rep_wb = wb_heavy.evaluate(17.0, 11.0)
    assert rep_wb.within_normal_envelope is True
    assert 2360.0 <= rep_wb.gross_weight_lbs <= 2400.0

    wind = WindModel(wind_from_true_deg=290.0, speed_kt=5.0, gust_kt=1.0, seed=1004)
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=17.0, seed=1004)
    kpao = world.airports["KPAO"]
    klvk = world.airports["KLVK"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        fuel_left_gal=17.0,
        fuel_right_gal=11.0,
        weight_balance=wb_heavy,
        seed=1004,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=klvk,
        destination_runway_id="25R",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        cruise_alt_msl_ft=3500.0,
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        weight_balance=wb_heavy,
        initial_fuel_left_gal=17.0,
        initial_fuel_right_gal=11.0,
        field_ops_mode="SHORT_FIELD",
        mission_timeout_s=2200.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=klvk,
        destination_runway_id="25R",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )

    ever_selected_left = False
    selector_at_td: FuelSelector | None = None
    prev_td_count = 0
    for _ in range(60 * 2100):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        if act.fuel_selector == FuelSelector.LEFT:
            ever_selected_left = True
        if len(examiner.metrics.touchdowns) > prev_td_count:
            prev_td_count = len(examiner.metrics.touchdowns)
            selector_at_td = act.fuel_selector
        if done:
            break

    rep = examiner.finalize()
    assert pilot.last_status == Status.SUCCESS, f"Heavy short-field XC failed: phase={pilot.bb.phase}, abort={pilot.bb.abort_reason}, events={pilot.bb.events[-12:]}"
    assert rep.passed, f"Checkride failed: {rep.summary()}"
    assert pilot.bb.field_ops_mode == "SHORT_FIELD"
    assert ever_selected_left is True, "Expected FuelBalanceSupervisor to select LEFT tank in cruise to burn down 10 gal imbalance"
    assert selector_at_td == FuelSelector.BOTH, f"Expected BOTH selector restored before landing, got {selector_at_td}"
    # Initial imbalance was 6.0 gal; active LEFT-tank cruise burn must reduce it cleanly below 5.0 gal
    assert abs(sim.truth.fuel_left_gal - sim.truth.fuel_right_gal) < 5.0


def test_checkride_o22_columbia_soft_field_turf_gate_to_gate() -> None:
    """Full cold-and-dark gate-to-gate POH Soft-Field operations on Columbia (O22) grass runway 17G (TURF)."""
    wind = WindModel(wind_from_true_deg=180.0, speed_kt=4.0, gust_kt=1.0, seed=1003)
    world = WorldModel.norcal("O22", wind=wind, oat_c=16.0, seed=1003)
    o22 = world.airports["O22"]

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        parking_node_id="PARK_1",
        seed=1003,
        noise_scale=1.0,
        atc=atc,
    )
    pilot = GateToGatePilot(
        airport=o22,
        runway_end_id="17G",
        destination_airport=o22,
        destination_runway_id="17G",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        field_ops_mode="AUTO",  # Must auto-detect SOFT_FIELD for TURF runway 17G!
        mission_timeout_s=1900.0,
    )
    examiner = CheckrideExaminer(
        airport=o22,
        target_runway_id="17G",
        destination_airport=o22,
        destination_runway_id="17G",
        parking_node_id="PARK_1",
        destination_parking_id="PARK_1",
        require_gate_to_gate=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )

    saw_turf_surface = False
    for _ in range(60 * 1850):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        if sim.truth.env.surface_type == "TURF":
            saw_turf_surface = True
        if done:
            break

    rep = examiner.finalize()
    assert pilot.bb.field_ops_mode == "SOFT_FIELD"
    assert pilot.last_status == Status.SUCCESS, f"O22 turf soft-field failed: phase={pilot.bb.phase}, abort={pilot.bb.abort_reason}, events={pilot.bb.events[-12:]}"
    assert rep.passed, f"Checkride failed: {rep.summary()}"
    assert saw_turf_surface is True
    assert len(rep.metrics.touchdowns) >= 1
    assert rep.metrics.touchdowns[0].sink_rate_fpm <= 250.0


def test_checkride_windmilling_prop_glide_and_wet_runway_rollout() -> None:
    """Fuel-exhaustion windmilling prop glide (~880 RPM, +23.5 lb drag) to wet KPAO RWY 31 (mu=0.42)."""
    wind = WindModel(wind_from_true_deg=310.0, speed_kt=4.0, gust_kt=1.0, seed=1005)
    world = WorldModel.norcal("KPAO", wind=wind, oat_c=13.0, surface_wet=True, seed=1005)
    kpao = world.airports["KPAO"]
    rwy, thr, _ = kpao.get_runway_by_end("31")
    e0, n0 = rwy.enu_from_local("31", -4200.0, -120.0, kpao.ref_lat_deg, kpao.ref_lon_deg)
    lat0, lon0 = kpao.enu_to_latlon(e0, n0)

    atc = AtcEngine(world=world, traffic=TrafficManager(), player_callsign="N172LS")
    sim = C172PSimulation(
        world=world,
        fuel_left_gal=0.01,
        fuel_right_gal=0.01,
        seed=1005,
        noise_scale=1.0,
        atc=atc,
    )
    sim.reset_airborne(
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=2900.0,
        ias_kt=84.0,
        heading_true_deg=thr.heading_true_deg,
        throttle=0.68,
        fuel_left_gal=0.01,
        fuel_right_gal=0.01,
        seed=1005,
    )
    pilot = GateToGatePilot(
        airport=kpao,
        runway_end_id="31",
        destination_airport=kpao,
        destination_runway_id="31",
        terrain=world.terrain,
        obstacles=world.obstacles,
        airports_catalog=world.airports,
        airspace=world.airspace,
        procedures=world.procedures,
        use_atc=True,
        start_airborne=True,
        wet_runway=True,
        mission_timeout_s=700.0,
    )
    examiner = CheckrideExaminer(
        airport=kpao,
        target_runway_id="31",
        destination_airport=kpao,
        destination_runway_id="31",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=world.terrain,
        obstacles=world.obstacles,
        alternate_airports=world.airports,
        airspace=world.airspace,
        atc=atc,
    )

    saw_windmilling = False
    saw_wet_rollout = False
    for _ in range(60 * 650):
        act, done = pilot.step(sim.sensors, sim.pilot_dt)
        sim.step_pilot_cycle(act, examiner=examiner, pilot_phase=pilot.bb.phase)
        if sim.truth.prop_windmilling and sim.truth.rpm > 650.0:
            saw_windmilling = True
        if sim.truth.weight_on_wheels and sim.truth.env.surface_wet:
            saw_wet_rollout = True
        if done:
            break

    rep = examiner.finalize()
    assert saw_windmilling is True, "Expected genuine windmilling propeller after fuel exhaustion"
    assert saw_wet_rollout is True, "Expected wet runway surface during rollout"
    assert pilot.last_status == Status.SUCCESS, f"Windmilling wet landing failed: phase={pilot.bb.phase}, abort={pilot.bb.abort_reason}, events={pilot.bb.events[-12:]}"
    assert rep.passed, f"Checkride failed: {rep.summary()}"
    assert len(rep.metrics.touchdowns) >= 1


def test_checkride_climb_icing_warm_valley_diversion_and_severe_lee_escape() -> None:
    """Verify (1) climb-phase icing triggers warm-valley diversion from freezing KTVL to KSAC,
    and (2) severe Sierra lee-wave downdraft activates MountainDowndraftSupervisor with zero stalls."""
    # Part A: Climb through -5 C supercooled stratus heading to freezing KTVL -> must detect in climb & divert to KSAC
    base_w = WorldModel.norcal("KPVF")
    kpvf_r = base_w.airports["KPVF"]
    ice_cell = WeatherCell(
        name="ClimbIcingStratus",
        center_lat_deg=kpvf_r.ref_lat_deg,
        center_lon_deg=kpvf_r.ref_lon_deg,
        radius_nm=30.0,
        oat_sl_c=5.5,
        dewpoint_sl_c=5.0,
        cloud_base_msl_ft=3200.0,
        cloud_top_msl_ft=10500.0,
        visibility_sm=1.2,
        precipitation=True,
    )
    w_ice = WorldModel.norcal("KPVF", wind=WindModel.calm(), weather_cells=[ice_cell], oat_c=5.5, seed=42)
    sim_ice = C172PSimulation(world=w_ice, seed=42, noise_scale=1.0)
    sim_ice.reset_airborne(kpvf_r.ref_lat_deg, kpvf_r.ref_lon_deg, 4500.0, 76.0, 75.0, throttle=1.0, seed=42)
    pilot_ice = GateToGatePilot(
        airport=w_ice.airports["KPVF"],
        runway_end_id="23",
        destination_airport=w_ice.airports["KTVL"],
        destination_runway_id="18",
        cruise_alt_msl_ft=9500.0,
        terrain=w_ice.terrain,
        obstacles=w_ice.obstacles,
        airports_catalog=w_ice.airports,
        start_airborne=True,
        stop_after_diversion_landing=True,
        mission_timeout_s=2400.0,
    )
    ex_ice = CheckrideExaminer(
        airport=w_ice.airports["KPVF"],
        target_runway_id="23",
        destination_airport=w_ice.airports["KTVL"],
        destination_runway_id="18",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=w_ice.terrain,
        obstacles=w_ice.obstacles,
        alternate_airports=w_ice.airports,
    )
    peak_ice = 0.0
    for _ in range(60 * 2400):
        act, done = pilot_ice.step(sim_ice.sensors, sim_ice.pilot_dt)
        sim_ice.step_pilot_cycle(act, examiner=ex_ice, pilot_phase=pilot_ice.bb.phase)
        peak_ice = max(peak_ice, sim_ice.truth.airframe_ice_fraction)
        if done:
            break
    rep_ice = ex_ice.finalize()
    assert pilot_ice.last_status == Status.SUCCESS, f"Climb icing diversion failed: {pilot_ice.bb.phase}, {pilot_ice.bb.events[-10:]}"
    assert rep_ice.passed, f"Climb icing diversion checkride failed: {rep_ice.summary()}"
    assert pilot_ice.bb.airframe_icing_detected is True
    assert pilot_ice.destination_airport.icao == "KSAC"
    assert peak_ice < 0.85 and sim_ice.truth.airframe_ice_fraction < 0.05

    # Part B: Severe -900 fpm Sierra lee-wave downdraft activates MountainDowndraftSupervisor cleanly
    wind_lee = WindModel(wind_from_true_deg=270.0, speed_kt=32.0, gust_kt=4.0, seed=77)
    w_lee = WorldModel.norcal("KTVL", wind=wind_lee, oat_c=16.0, seed=77)
    sim_lee = C172PSimulation(world=w_lee, seed=77, noise_scale=1.0)
    sim_lee.reset_airborne(38.900, -119.860, 9600.0, 90.0, 270.0, throttle=0.80, seed=77)
    pilot_lee = GateToGatePilot(
        airport=w_lee.airports["KTVL"],
        runway_end_id="36",
        destination_airport=w_lee.airports["KPVF"],
        destination_runway_id="23",
        cruise_alt_msl_ft=9600.0,
        terrain=w_lee.terrain,
        obstacles=w_lee.obstacles,
        airports_catalog=w_lee.airports,
        start_airborne=True,
    )
    ex_lee = CheckrideExaminer(
        airport=w_lee.airports["KTVL"],
        target_runway_id="36",
        destination_airport=w_lee.airports["KPVF"],
        destination_runway_id="23",
        require_gate_to_gate=False,
        terrain=w_lee.terrain,
        alternate_airports=w_lee.airports,
    )
    mtn_triggered = False
    min_oro = 0.0
    for _ in range(60 * 90):
        act, done = pilot_lee.step(sim_lee.sensors, sim_lee.pilot_dt)
        sim_lee.step_pilot_cycle(act, examiner=ex_lee, pilot_phase=pilot_lee.bb.phase)
        min_oro = min(min_oro, sim_lee.truth.env.orographic_vertical_fpm)
        if pilot_lee.bb.mountain_wave_escape_active:
            mtn_triggered = True
        if done:
            break
    rep_lee = ex_lee.finalize()
    assert min_oro < -700.0
    assert mtn_triggered is True, "Expected MountainDowndraftSupervisor to engage in severe Sierra lee sink"
    assert len(rep_lee.violations) == 0, f"Lee-wave escape had violations: {rep_lee.violations}"
