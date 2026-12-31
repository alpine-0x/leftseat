"""Phase 8 Unit Tests: Real SRTM DEM, 23-Airport Theater, 3D Obstacles, Ray-Marched Glide & CFIT."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

import import_apt_dat  # noqa: E402
from leftseat.core.airport import (  # noqa: E402
    NORCAL_AIRPORT_ICAOS,
    load_norcal_airports,
)
from leftseat.core.bus import CockpitActuatorBus  # noqa: E402
from leftseat.core.geo import FT_PER_M, distance_m, enu_to_latlon, heading_to_unit_en  # noqa: E402
from leftseat.core.nav import NORCAL_VORS, compute_ils_reading  # noqa: E402
from leftseat.core.obstacles import (  # noqa: E402
    ObstacleCatalog,
    VerticalObstacle,
    build_norcal_obstacles,
)
from leftseat.core.terrain import TerrainGrid, load_norcal_terrain  # noqa: E402
from leftseat.pilot.control.lateral import L1LateralController  # noqa: E402
from leftseat.pilot.control.takeoff import TakeoffController  # noqa: E402
from leftseat.pilot.control.tecs import TECSController  # noqa: E402
from leftseat.pilot.estimator import EstimatedState  # noqa: E402
from leftseat.pilot.planner import (  # noqa: E402
    GlideFootprintSolver,
    build_flight_plan,
    select_weather_diversion_alternate,
)
from leftseat.server.session import build_world_data  # noqa: E402
from leftseat.sim.examiner import CheckrideExaminer  # noqa: E402
from leftseat.sim.truth import SimTruthState  # noqa: E402
from leftseat.sim.world import WorldModel  # noqa: E402


def test_all_23_airports_validate_routing_dem_pads_and_ils_reception() -> None:
    assert len(NORCAL_AIRPORT_ICAOS) == 23
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    assert set(airports.keys()) == set(NORCAL_AIRPORT_ICAOS)

    # All 10 published FAA VOR/VORTAC beacons present
    vor_idents = {v.ident for v in NORCAL_VORS}
    assert vor_idents == {"SJC", "OSI", "OAK", "SNS", "MOD", "SWR", "PYE", "CCR", "SAC", "FMG"}

    ils_airports_found: set[str] = set()
    for code, ap in airports.items():
        errs = import_apt_dat.validate_airport_graph(ap)
        assert not errs, f"{code} graph validation failed: {errs}"

        # DEM runway pad elevation must match airport elevation and be dry land
        z_ref = terrain.elevation_ft(ap.ref_lat_deg, ap.ref_lon_deg)
        assert abs(z_ref - ap.elevation_ft) < 1.5, f"{code}: DEM {z_ref:.1f} vs elev {ap.elevation_ft:.1f}"
        assert not terrain.is_water(ap.ref_lat_deg, ap.ref_lon_deg), f"{code} marked as water!"

        for rwy in ap.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                z_thr = terrain.elevation_ft(thr.lat_deg, thr.lon_deg)
                assert abs(z_thr - ap.elevation_ft) < 2.0, f"{code} RWY {thr.id}: DEM {z_thr:.1f} vs {ap.elevation_ft:.1f}"
                if thr.ils is not None:
                    ils_airports_found.add(code)
                    ils = thr.ils
                    ue, un = heading_to_unit_en(ils.course_true_deg)
                    d_m = 5556.0  # 3 nm final
                    lat_f, lon_f = enu_to_latlon(-d_m * ue, -d_m * un, thr.lat_deg, thr.lon_deg)
                    alt_f = ils.gs_elev_ft + (d_m + 280.0) * math.tan(math.radians(ils.glideslope_deg)) * FT_PER_M
                    rd = compute_ils_reading(ils, lat_f, lon_f, alt_f)
                    assert rd.valid and rd.gs_valid, f"{code} {thr.id} ILS invalid on 3 nm final"
                    assert abs(rd.loc_dots) < 0.25 and abs(rd.gs_dots) < 0.35

    expected_ils_airports = {"KSFO", "KOAK", "KSJC", "KLVK", "KMRY", "KSTS", "KSAC", "KSCK", "KMOD", "KRNO"}
    assert expected_ils_airports.issubset(ils_airports_found)


def test_real_srtm_dem_landmarks_water_mask_and_16_emergency_fields() -> None:
    npz_path = REPO_ROOT / "data" / "terrain" / "norcal_srtm.npz"
    assert npz_path.is_file()
    # Bundled real SRTM DEM must stay compact (< 900 KB in git)
    assert npz_path.stat().st_size < 900 * 1024, f"DEM too large: {npz_path.stat().st_size} bytes"

    terrain = load_norcal_terrain()
    assert terrain.elev_ft_grid.shape == (901, 951)
    assert terrain.water_mask is not None
    assert terrain.water_mask.shape == (901, 951)

    # Pacific Ocean & SF Bay -> 0 ft, is_water=True
    assert abs(terrain.elevation_ft(37.50, -122.80)) < 2.0
    assert terrain.is_water(37.50, -122.80) is True
    assert abs(terrain.elevation_ft(37.68, -122.28)) < 2.0
    assert terrain.is_water(37.68, -122.28) is True

    # Sub-sea-level Sacramento-San Joaquin Delta agricultural lowlands stay DRY (is_water=False!)
    assert terrain.is_water(38.05, -121.55) is False

    # Santa Cruz Mountains (> 2,500 ft), Mt. Diablo (> 3,500 ft), Sierra Crest (> 8,500 ft)
    assert terrain.elevation_ft(37.1108, -121.8442) > 2500.0
    mt_diablo_peak = terrain.max_elevation_along_segment_ft(37.86, -121.93, 37.90, -121.90)
    assert mt_diablo_peak > 3500.0
    sierra_crest_max = terrain.max_elevation_along_segment_ft(38.80, -120.20, 39.20, -120.10)
    assert sierra_crest_max > 8500.0

    # Lake Tahoe (~6,225 ft MSL) is alpine water (is_water=True!)
    tahoe_elev = terrain.elevation_ft(39.09, -120.04)
    assert 6210.0 <= tahoe_elev <= 6240.0
    assert terrain.is_water(39.09, -120.04) is True

    # All 16 surveyed emergency fields present, dry, and synced to DEM
    assert len(terrain.emergency_fields) == 16
    for ef in terrain.emergency_fields:
        z = terrain.elevation_ft(ef.lat_deg, ef.lon_deg)
        assert abs(z - ef.elevation_ft) < 1.0, f"{ef.id}: {z:.1f} vs {ef.elevation_ft:.1f}"
        assert not terrain.is_water(ef.lat_deg, ef.lon_deg), f"{ef.id} marked as water!"


def test_raymarched_glide_solver_ridge_occlusion_and_tahoe_lake_ditching() -> None:
    # 1. Synthetic controlled 2,800 ft ridge wall between aircraft (2,200 ft MSL) and valley runway (100 ft MSL)
    lat_min, lat_max = 37.0, 38.0
    lon_min, lon_max = -122.5, -121.5
    n_lat, n_lon = 101, 101
    lats = np.linspace(lat_min, lat_max, n_lat)
    lons = np.linspace(lon_min, lon_max, n_lon)
    LON, LAT = np.meshgrid(lons, lats)
    # Coastal flat at 100 ft, 2,800 ft ridge along lon = -122.00, inland valley at 100 ft
    ridge = 2700.0 * np.exp(-0.5 * ((LON - (-122.00)) / 0.015) ** 2)
    grid = TerrainGrid(lat_min, lat_max, lon_min, lon_max, (100.0 + ridge).astype(np.float32))

    # Aircraft on west (coastal) side at 2,200 ft MSL, runway on east side at 100 ft MSL (~8 km east)
    rwy_ap = import_apt_dat.build_kpao_airport()
    # Build synthetic airport at (37.50, -121.92) behind the 2,800 ft ridge
    rwy_behind = import_apt_dat._build_runway_from_center(
        37.50, -121.92, 100.0, 13.0, "27", "09", 4000.0, 75.0, 270.0
    )
    ap_behind = import_apt_dat.Airport(
        icao="KBEH",
        name="Behind Ridge Field",
        ref_lat_deg=37.50,
        ref_lon_deg=-121.92,
        elevation_ft=100.0,
        mag_variation_deg=13.0,
        runways={rwy_behind.id: rwy_behind},
    )
    _ = rwy_ap

    solver = GlideFootprintSolver(airports={"KBEH": ap_behind}, terrain=grid)
    sol = solver.solve(
        sim_time_s=0.0,
        lat_deg=37.50,
        lon_deg=-122.06,  # 5.3 km west of ridge crest, 12.4 km west of KBEH (pure L/D range = ~5.4 km? Make it 2,600 ft alt -> L/D range 6.4 km, place KBEH at -121.96 = 8.8 km, alt 3,500 vs 4,000 ridge)
        alt_msl_ft=2200.0,
        heading_true_deg=90.0,
    )
    # Also test closer behind-ridge case where flat L/D WOULD easily reach KBEH (4.5 km away) without ridge!
    ap_close = import_apt_dat.Airport(
        icao="KCLS",
        name="Close Behind Ridge",
        ref_lat_deg=37.50,
        ref_lon_deg=-121.97,  # ~4.4 km east of (-122.02) -> flat glide req = 1,720 ft < 2,100 ft avail!
        elevation_ft=100.0,
        mag_variation_deg=13.0,
        runways={
            "27/09": import_apt_dat._build_runway_from_center(
                37.50, -121.97, 100.0, 13.0, "27", "09", 4000.0, 75.0, 270.0
            )
        },
    )
    sol_occluded = GlideFootprintSolver(airports={"KCLS": ap_close}, terrain=grid).solve(
        sim_time_s=0.0,
        lat_deg=37.50,
        lon_deg=-122.035,  # west of -122.00 ridge (2,800 ft)
        alt_msl_ft=2200.0,
        heading_true_deg=90.0,
    )
    assert len(sol_occluded.footprint_ring_latlon) == 36
    # Every KCLS runway end must be marked unreachable due to the 2,800 ft intervening ridge!
    kcls_cands = [c for c in sol_occluded.candidates if c.airport_icao == "KCLS"]
    assert all(not c.reachable for c in kcls_cands)

    # Eastbound azimuth (idx=9 -> 90 deg) must clip at ridge face (far shorter than westbound idx=27 -> 270 deg!)
    east_lat, east_lon = sol_occluded.footprint_ring_latlon[9]
    west_lat, west_lon = sol_occluded.footprint_ring_latlon[27]
    r_east = distance_m(37.50, -122.035, east_lat, east_lon)
    r_west = distance_m(37.50, -122.035, west_lat, west_lon)
    assert r_east < 3500.0, f"East ray punched through ridge: {r_east:.0f} m"
    assert r_west > r_east + 1000.0, f"Expected open west glide ({r_west:.0f}m) >> occluded east ({r_east:.0f}m)"
    _ = sol

    # 2. High-altitude Lake Tahoe water ditching uses real lake elevation (~6,225 ft), NOT 0.0 ft!
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    sol_tahoe = GlideFootprintSolver(airports=airports, terrain=terrain).solve(
        sim_time_s=0.0,
        lat_deg=39.09,
        lon_deg=-120.04,
        alt_msl_ft=7400.0,
        heading_true_deg=10.0,
    )
    assert sol_tahoe.best_candidate.site_type == "WATER_DITCHING"
    assert 6210.0 <= sol_tahoe.best_candidate.elevation_ft <= 6240.0


def test_class_b_avoidance_diversion_and_obstacle_cleared_flight_plan() -> None:
    airports = load_norcal_airports()
    terrain = load_norcal_terrain()
    obstacles = build_norcal_obstacles(airports, terrain)
    terrain.set_obstacle_catalog(obstacles)

    # VFR-into-IMC coastal fog near KHAF avoids Class B KSFO & Bravo-veil KOAK, selecting KSJC ILS
    div = select_weather_diversion_alternate(
        lat_deg=37.495,
        lon_deg=-122.34,
        airports=airports,
        exclude_icaos={"KHAF"},
        wind_from_true_deg=310.0,
        terrain=terrain,
        require_ils=True,
    )
    assert div.alternate_airport.icao == "KSJC"

    # Secondary diversion excluding KSJC selects KLVK (not KSFO/KOAK)
    div2 = select_weather_diversion_alternate(
        lat_deg=37.36,
        lon_deg=-121.93,
        airports=airports,
        exclude_icaos={"KHAF", "KSJC"},
        wind_from_true_deg=310.0,
        terrain=terrain,
        require_ils=True,
    )
    assert div2.alternate_airport.icao == "KLVK"

    # KSFO remains 100% open for engine-out Mayday glide (zero airspace penalty!)
    ksfo = airports["KSFO"]
    rwy, thr, _ = ksfo.get_runway_by_end("28L")
    e0, n0 = rwy.enu_from_local("28L", -4500.0, 0.0, ksfo.ref_lat_deg, ksfo.ref_lon_deg)
    lat0, lon0 = ksfo.enu_to_latlon(e0, n0)
    sol_sfo = GlideFootprintSolver(airports=airports, terrain=terrain, obstacles=obstacles).solve(
        sim_time_s=0.0,
        lat_deg=lat0,
        lon_deg=lon0,
        alt_msl_ft=2500.0,
        heading_true_deg=thr.heading_true_deg,
    )
    assert sol_sfo.best_candidate.airport_icao == "KSFO"
    assert sol_sfo.best_candidate.reachable

    # Flight plan over Sutro Tower / SF includes obstacle tops in max_terrain_ft
    fp_sierra = build_flight_plan(
        departure=airports["KSFO"],
        destination=airports["KTVL"],
        terrain=terrain,
        obstacles=obstacles,
    )
    assert fp_sierra.max_terrain_ft > 7500.0
    assert fp_sierra.cruise_alt_msl_ft >= fp_sierra.max_terrain_ft + 1200.0


def test_examiner_cfit_and_3d_obstacle_collision_detection() -> None:
    world = WorldModel.norcal("KSFO")
    ksfo = world.airports["KSFO"]
    obstacles = world.obstacles
    assert len(obstacles) > 120
    assert obstacles.tower_for_airport("KSFO") is not None
    assert obstacles.tower_for_airport("KTVL") is None

    # 1. 3D Obstacle Collision against Salesforce Tower (1,070 ft AGL)
    sf_tower = next(o for o in obstacles.obstacles if o.id == "SF_SALESFORCE")
    ex = CheckrideExaminer(
        airport=ksfo,
        target_runway_id="28L",
        require_gate_to_gate=False,
        terrain=world.terrain,
        obstacles=obstacles,
    )
    act = CockpitActuatorBus.cold_and_dark()
    # Pass cleanly 200 ft above tower -> no collision, records positive min_obstacle_clearance_ft
    t_clear = SimTruthState(
        sim_time_s=10.0,
        lat_deg=sf_tower.lat_deg,
        lon_deg=sf_tower.lon_deg,
        alt_msl_ft=sf_tower.top_msl_ft + 200.0,
        alt_agl_ft=sf_tower.height_agl_ft + 200.0,
        weight_on_wheels=False,
        ias_true_kt=90.0,
    )
    ex.update(t_clear, act, 0.1, pilot_phase="CruiseNavigation")
    assert ex.snapshot().passed is True
    assert 150.0 <= ex.metrics.min_obstacle_clearance_ft <= 210.0

    # Fly directly into Salesforce Tower midsection -> OBSTACLE_COLLISION FAIL!
    t_hit = SimTruthState(
        sim_time_s=12.0,
        lat_deg=sf_tower.lat_deg,
        lon_deg=sf_tower.lon_deg,
        alt_msl_ft=sf_tower.base_elev_ft + 500.0,
        alt_agl_ft=500.0,
        weight_on_wheels=False,
        ias_true_kt=90.0,
    )
    ex.update(t_hit, act, 0.1, pilot_phase="CruiseNavigation")
    rep = ex.finalize()
    assert not rep.passed
    assert any(v.code == "OBSTACLE_COLLISION" for v in rep.violations)
    assert ex.metrics.min_obstacle_clearance_ft == 0.0

    # 2. Nominal CFIT impact off-runway on mountain slope -> TERRAIN_CFIT_IMPACT FAIL!
    ex_cfit = CheckrideExaminer(
        airport=ksfo,
        target_runway_id="28L",
        require_gate_to_gate=False,
        emergency_mode=False,
        terrain=world.terrain,
        obstacles=obstacles,
    )
    ex_cfit.update(
        SimTruthState(sim_time_s=1.0, lat_deg=37.40, lon_deg=-122.30, alt_msl_ft=2500.0, alt_agl_ft=500.0, weight_on_wheels=False),
        act,
        0.1,
        pilot_phase="CruiseNavigation",
    )
    ex_cfit.update(
        SimTruthState(sim_time_s=2.0, lat_deg=37.40, lon_deg=-122.30, alt_msl_ft=2000.0, alt_agl_ft=0.5, weight_on_wheels=True),
        act,
        0.1,
        pilot_phase="CruiseNavigation",
    )
    rep_cfit = ex_cfit.finalize()
    assert not rep_cfit.passed
    assert any(v.code == "TERRAIN_CFIT_IMPACT" for v in rep_cfit.violations)

    # 3. Steep mountainside impact (> 12 deg) fails EVEN in emergency_mode!
    steep_grid = TerrainGrid(
        37.0, 38.0, -122.5, -121.5,
        np.tile(np.linspace(0.0, 120000.0, 101, dtype=np.float32), (101, 1)),  # ~18 deg ramp
    )
    ex_steep = CheckrideExaminer(
        airport=ksfo,
        target_runway_id="28L",
        require_gate_to_gate=False,
        emergency_mode=True,
        terrain=steep_grid,
    )
    ex_steep.update(
        SimTruthState(sim_time_s=1.0, lat_deg=37.50, lon_deg=-122.00, alt_msl_ft=61000.0, alt_agl_ft=400.0, weight_on_wheels=False),
        act,
        0.1,
        pilot_phase="EngineOutGlide",
    )
    ex_steep.update(
        SimTruthState(sim_time_s=2.0, lat_deg=37.50, lon_deg=-122.00, alt_msl_ft=60000.0, alt_agl_ft=0.2, weight_on_wheels=True),
        act,
        0.1,
        pilot_phase="EngineOutGlide",
    )
    assert any(v.code == "TERRAIN_CFIT_IMPACT" for v in ex_steep.finalize().violations)


def test_takeoff_controller_holds_vx_until_obstacle_clearance_height() -> None:
    airports = load_norcal_airports()
    kpvf = airports["KPVF"]
    ctrl = TakeoffController(
        airport=kpvf,
        runway_end_id="23",
        tecs=TECSController(),
        lateral=L1LateralController(),
        handoff_agl_ft=450.0,
        obstacle_clearance_agl_ft=110.0,
    )
    act = CockpitActuatorBus(master_bat=True, master_alt=True, avionics_master=True)

    # Simulate liftoff into CLIMB_VX
    e_thr, n_thr = kpvf.latlon_to_enu(ctrl.thr.lat_deg, ctrl.thr.lon_deg)
    est = EstimatedState(
        sim_time_s=0.0,
        valid_position=True,
        east_m=e_thr,
        north_m=n_thr,
        ias_kt=58.0,
        ias_mps=58.0 * 0.514444,
        groundspeed_kt=58.0,
        groundspeed_mps=58.0 * 0.514444,
        heading_true_deg=ctrl.thr.heading_true_deg,
        pitch_deg=8.0,
        wheel_agl_ft=0.0,
        weight_on_wheels=True,
        rpm=2450.0,
        oil_pressure_psi=70.0,
        engine_audible_firing=True,
    )
    ctrl.step(est, act, 1.0 / 60.0)  # ROLL -> ROTATE
    est.weight_on_wheels = False
    est.wheel_agl_ft = 12.0
    for k in range(30):
        est.sim_time_s = 0.05 + k * (1.0 / 60.0)
        st = ctrl.step(est, act, 1.0 / 60.0)
    assert st.subphase == "CLIMB_VX"

    # At 75 ft AGL (above default 50 ft, below raised 110 ft obstacle plane) -> MUST STAY CLIMB_VX!
    est.sim_time_s += 0.1
    est.wheel_agl_ft = 75.0
    st75 = ctrl.step(est, act, 1.0 / 60.0)
    assert st75.subphase == "CLIMB_VX"

    # Above 110 ft AGL -> transitions cleanly to CLIMB_VY!
    est.sim_time_s += 0.1
    est.wheel_agl_ft = 115.0
    st115 = ctrl.step(est, act, 1.0 / 60.0)
    assert st115.subphase == "CLIMB_VY"


def test_dual_lod_world_data_serialization_and_png_decoder_filters() -> None:
    world = WorldModel.norcal("KSFO")
    fp = build_flight_plan(
        departure=world.airports["KSFO"],
        destination=world.airports["KTVL"],
        terrain=world.terrain,
        obstacles=world.obstacles,
    )
    wd = build_world_data(world=world, flight_plan=fp, scenario_id="ksfo_to_ktvl_sierra_xc")
    assert len(wd["airports"]) == 23
    assert len(wd["obstacles"]) == len(world.obstacles)
    patches = wd["terrain"]["patches"]
    assert patches[0]["lod"] == "regional"
    assert patches[0]["n_lat"] == 136 and patches[0]["n_lon"] == 128
    assert len(patches[0]["water_mask_rows"]) == 136
    # Long XC (> 65 km) includes departure, destination, and Sierra pass local high-res patches
    local_ids = {p["id"] for p in patches if p["lod"] == "local"}
    assert {"local_ksfo", "local_ktvl", "local_pass"} == local_ids
    for p in patches:
        if p["lod"] == "local":
            assert p["n_lat"] == 88 and p["n_lon"] == 88

    # Verify pure-Python PNG decoder round-trips all 5 PNG filter types (None, Sub, Up, Avg, Paeth)
    import struct
    import zlib
    from build_norcal_dem import decode_png_rgb

    img = np.arange(5 * 4 * 3, dtype=np.uint8).reshape((5, 4, 3))
    raw_rows = bytearray()
    for y in range(5):
        ftype = y  # Test filter 0, 1, 2, 3, 4 on rows 0..4!
        raw_rows.append(ftype)
        row = img[y].reshape(-1)
        prev = img[y - 1].reshape(-1) if y > 0 else np.zeros_like(row)
        for x in range(len(row)):
            a = int(row[x - 3]) if x >= 3 else 0
            b = int(prev[x]) if y > 0 else 0
            c = int(prev[x - 3]) if (y > 0 and x >= 3) else 0
            if ftype == 0:
                pred = 0
            elif ftype == 1:
                pred = a
            elif ftype == 2:
                pred = b
            elif ftype == 3:
                pred = (a + b) >> 1
            else:
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pred = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
            raw_rows.append((int(row[x]) - pred) & 0xFF)

    def _chunk(ctype: bytes, data: bytes) -> bytes:
        return struct.pack(">I", len(data)) + ctype + data + struct.pack(">I", zlib.crc32(ctype + data) & 0xFFFFFFFF)

    ihdr = struct.pack(">IIBBBBB", 4, 5, 8, 2, 0, 0, 0)
    png_bytes = b"\x89PNG\r\n\x1a\n" + _chunk(b"IHDR", ihdr) + _chunk(b"IDAT", zlib.compress(bytes(raw_rows))) + _chunk(b"IEND", b"")
    decoded = decode_png_rgb(png_bytes)
    assert np.array_equal(decoded, img)


def test_bridge_obb_multi_cell_collision_offline_dem_and_non_isa_airborne_reset(tmp_path: Path) -> None:
    """Regression tests for multi-cell bridge OBB lookup, offline DEM fallback & non-ISA airborne reset."""
    world = WorldModel.norcal("KSFO")
    obs_cat = world.obstacles

    # 1. Every long Bay bridge span must be detected across spatial grid cell boundaries
    #    (specifically BRG_SMH_SPAN west half crossing lon = -122.25 deg!).
    for oid in ("BRG_SMH_SPAN", "BRG_GG_DECK", "BRG_DUMBARTON"):
        obs = next(o for o in obs_cat.obstacles if o.id == oid)
        ue, un = heading_to_unit_en(obs.heading_true_deg)
        for sign in (-1.0, 1.0):
            d = sign * obs.depth_m * 0.42
            lat, lon = enu_to_latlon(d * ue, d * un, obs.lat_deg, obs.lon_deg)
            near = obs_cat.obstacles_near(lat, lon, radius_m=150.0)
            assert any(o.id == oid for o in near), f"{oid} missed at sign={sign:+.0f} ({lat:.5f},{lon:.5f})"
            ex = CheckrideExaminer(
                airport=world.airports["KSFO"],
                target_runway_id="28L",
                require_gate_to_gate=False,
                terrain=world.terrain,
                obstacles=obs_cat,
            )
            ex.update(
                SimTruthState(
                    sim_time_s=5.0,
                    lat_deg=lat,
                    lon_deg=lon,
                    alt_msl_ft=obs.base_elev_ft + obs.height_agl_ft * 0.5,
                    alt_agl_ft=obs.height_agl_ft * 0.5,
                    weight_on_wheels=False,
                    ias_true_kt=90.0,
                ),
                CockpitActuatorBus.cold_and_dark(),
                0.1,
                pilot_phase="CruiseNavigation",
            )
            assert any(v.code == "OBSTACLE_COLLISION" for v in ex.finalize().violations), f"{oid} missed by examiner!"

    # 2. Exact OBB segment intersection: flying 600 m west of 28 m-wide Golden Gate Bridge
    #    must NOT falsely intersect BRG_GG_DECK, while crossing directly through it MUST hit.
    gg = next(o for o in obs_cat.obstacles if o.id == "BRG_GG_DECK")
    ue, un = heading_to_unit_en(gg.heading_true_deg)
    re, rn = un, -ue
    lat1, lon1 = enu_to_latlon(-1500.0 * ue - 600.0 * re, -1500.0 * un - 600.0 * rn, gg.lat_deg, gg.lon_deg)
    lat2, lon2 = enu_to_latlon(+1500.0 * ue - 600.0 * re, +1500.0 * un - 600.0 * rn, gg.lat_deg, gg.lon_deg)
    assert all(o.id != "BRG_GG_DECK" for o, _ in obs_cat.obstacles_along_segment(lat1, lon1, lat2, lon2, 45.0))

    lat3, lon3 = enu_to_latlon(-600.0 * re, -600.0 * rn, gg.lat_deg, gg.lon_deg)
    lat4, lon4 = enu_to_latlon(+600.0 * re, +600.0 * rn, gg.lat_deg, gg.lon_deg)
    cross_hits = obs_cat.obstacles_along_segment(lat3, lon3, lat4, lon4, 45.0)
    assert any(o.id == "BRG_GG_DECK" and 500.0 <= al <= 600.0 for o, al in cross_hits)

    # 3. Zero airport obstacle conflicts against any runway or taxiway across all 23 airports
    for icao, ap in world.airports.items():
        for obs in obs_cat.obstacles:
            if obs.airport_icao != icao:
                continue
            twy_d, _ = ap.nearest_taxiway_distance_m(obs.lat_deg, obs.lon_deg, include_runway=True)
            assert twy_d >= 0.5 * min(obs.width_m, obs.depth_m) + 12.0, f"{obs.id} too close to taxiway ({twy_d:.1f}m)"

    # 4. Offline DEM builder produces valid airport pads & water masks for all 23 airports
    from build_norcal_dem import build_and_save_norcal_dem

    offline_grid = build_and_save_norcal_dem(out_dir=tmp_path, offline=True)
    for icao, ap in world.airports.items():
        z_ap = offline_grid.elevation_ft(ap.ref_lat_deg, ap.ref_lon_deg)
        assert abs(z_ap - ap.elevation_ft) < 2.0, f"Offline DEM pad error at {icao}: {z_ap:.1f} vs {ap.elevation_ft:.1f}"
        assert not offline_grid.is_water(ap.ref_lat_deg, ap.ref_lon_deg), f"Offline DEM marked {icao} water"
    assert offline_grid.is_water(37.68, -122.28) is True  # SF Bay
    assert offline_grid.is_water(39.09, -120.04) is True  # Lake Tahoe
    assert offline_grid.elevation_ft(37.8816, -121.9142) > 3500.0  # Mt. Diablo

    # 5. Non-ISA airborne reset at high elevation (KGOO 3,152 ft, 18 C) does not spike StateEstimator VSI
    #    or false-trigger static-port blockage on a healthy static port!
    from leftseat.pilot.estimator import StateEstimator
    from leftseat.sim.simulation import C172PSimulation

    w_hot = WorldModel.norcal("KGOO", oat_c=18.0, seed=820)
    kgoo = w_hot.airports["KGOO"]
    sim_hot = C172PSimulation(world=w_hot, seed=820, noise_scale=0.0)
    s0 = sim_hot.reset_airborne(kgoo.ref_lat_deg, kgoo.ref_lon_deg, 4600.0, 86.0, 250.0, throttle=0.65)
    est_hot = StateEstimator(airport=kgoo)
    est_hot.update(s0, sim_hot.pilot_dt)
    for _ in range(30):
        s_step = sim_hot.step_pilot_cycle(sim_hot.actuators)
        st_hot = est_hot.update(s_step, sim_hot.pilot_dt)
    assert abs(st_hot.vsi_fpm) < 600.0, f"Non-ISA airborne reset spiked estimator VSI: {st_hot.vsi_fpm:.1f} fpm"
    assert st_hot.static_port_blocked is False
