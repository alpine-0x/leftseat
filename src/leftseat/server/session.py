"""Stateful live C172P simulation session with Chaos Injection & Manual Takeover arbitration.

Enforces the Zero-Cheat Hardware Boundary: `pilot` only ever sees `AvionicsSensorBus`
and writes `CockpitActuatorBus`, even during Manual Takeover shadowing and
Unusual-Attitude Recovery.
"""

from __future__ import annotations

import copy
import math
import threading
from dataclasses import dataclass
from typing import Any

import numpy as np

from leftseat.core.bus import (
    CockpitActuatorBus,
    FuelSelector,
    MagnetoPosition,
)
from leftseat.core.geo import distance_m, enu_to_latlon, heading_to_unit_en, wind_ne_fps_to_from_kt
from leftseat.core.nav import M_PER_NM
from leftseat.core.weight_balance import WeightAndBalanceConfig
from leftseat.core.telemetry import (
    ActiveFaultsSnapshot,
    ActuatorsSnapshot,
    AdsbTargetSnapshot,
    CheckrideSnapshot,
    CheckrideViolationSnapshot,
    FlightTelemetryFrame,
    InstrumentsSnapshot,
    PilotMindSnapshot,
    RadioLogSnapshot,
    SensorVoterSnapshot,
    TouchdownSnapshot,
    WeatherCloudSnapshot,
)
from leftseat.pilot.control.traffic_avoidance import compute_traffic_cpa
from leftseat.pilot.executive.flight_mission import GateToGatePilot
from leftseat.sim.atc_traffic import AtcEngine, TrafficAircraft, TrafficManager
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.simulation import C172PSimulation
from leftseat.sim.truth import FaultConfig
from leftseat.sim.world import WeatherCell, WindModel, WorldModel


@dataclass(frozen=True, slots=True)
class ScenarioSpec:
    """Metadata and setup specification for a runnable Web Console scenario."""

    id: str
    name: str
    description: str
    departure_icao: str
    destination_icao: str
    departure_runway: str
    destination_runway: str
    start_airborne: bool = False
    force_ils_approach: bool = False
    cruise_alt_msl_ft: float | None = None
    crosswind_kt: float = 0.0
    gust_kt: float = 0.0
    oat_c: float = 15.0
    spawn_pattern_traffic: bool = True
    seed: int = 42
    category: str = "Nominal"
    turbulence_intensity: float = 0.0
    initial_faults: dict[str, Any] | None = None
    weather_profile: str | None = None
    airborne_preset: dict[str, Any] | None = None
    timed_trigger: dict[str, Any] | None = None
    emergency_mode: bool = False
    approach_procedure_id: str | None = None
    avoid_class_b: bool = False
    deny_bravo_transition: bool = False
    pattern_entry_mode: str = "AUTO"
    hold_at_iaf_circuits: int = 0
    enforce_airspace: bool = False
    weight_balance: dict[str, float] | None = None
    initial_fuel_left_gal: float | None = None
    initial_fuel_right_gal: float | None = None
    field_ops_mode: str = "AUTO"
    wet_runway: bool = False
    wind_from_true_deg: float | None = None
    wind_speed_kt: float = 0.0
    allow_fuel_imbalance: bool = False
    assigned_departure_taxiways: tuple[str, ...] = ()
    assigned_arrival_taxiways: tuple[str, ...] = ()
    radar_vectors_arrival: bool = False
    traffic_profile: str | None = None


SCENARIOS: dict[str, ScenarioSpec] = {
    "airborne_bay_cruise": ScenarioSpec(
        id="airborne_bay_cruise",
        name="Bay Area Cruise (KPAO → KHAF)",
        description="Airborne at 3,500 ft MSL crossing the Peninsula toward Half Moon Bay. Ideal for Chaos Injection & Manual Takeover.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=14.0,
        spawn_pattern_traffic=True,
        seed=501,
    ),
    "kpao_gate_to_gate": ScenarioSpec(
        id="kpao_gate_to_gate",
        name="Palo Alto Cold-and-Dark Gate-to-Gate",
        description="Full autonomous ramp-to-ramp flight at KPAO: cold startup, 1700 RPM run-up, taxi, takeoff, traffic pattern, landing, and shutdown.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=False,
        crosswind_kt=0.0,
        gust_kt=0.0,
        oat_c=15.0,
        spawn_pattern_traffic=True,
        seed=42,
    ),
    "kpao_crosswind": ScenarioSpec(
        id="kpao_crosswind",
        name="Palo Alto 12 kt Gusty Crosswind",
        description="Full gate-to-gate flight at KPAO in a 12 kt gusting crosswind testing crosswind taxi, crabbed final, and wing-low de-crab flare.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=False,
        crosswind_kt=12.0,
        gust_kt=4.0,
        oat_c=16.0,
        spawn_pattern_traffic=False,
        seed=108,
    ),
    "airborne_kpao_pattern": ScenarioSpec(
        id="airborne_kpao_pattern",
        name="KPAO Traffic Pattern (Downwind)",
        description="Airborne on KPAO RWY 31 left downwind at 1,004 ft MSL. Great for testing Runway Incursion Go-Arounds & Flare.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=1004.0,
        crosswind_kt=6.0,
        gust_kt=2.0,
        oat_c=15.0,
        spawn_pattern_traffic=True,
        seed=502,
    ),
    "imc_ksjc_ils": ScenarioSpec(
        id="imc_ksjc_ils",
        name="San Jose IMC ILS 30L Approach",
        description="Airborne in coastal IMC intercepting KSJC ILS 30L. Try failing the Vacuum Pump for partial-panel IMC autoland.",
        departure_icao="KSJC",
        destination_icao="KSJC",
        departure_runway="30L",
        destination_runway="30L",
        start_airborne=True,
        force_ils_approach=True,
        cruise_alt_msl_ft=2500.0,
        crosswind_kt=6.0,
        gust_kt=1.5,
        oat_c=12.0,
        spawn_pattern_traffic=False,
        seed=503,
        category="IMC / Partial-Panel",
        weather_profile="san_jose_imc",
    ),
    "kpao_to_khaf_xc": ScenarioSpec(
        id="kpao_to_khaf_xc",
        name="Cross-Country KPAO → KHAF (Cold & Dark)",
        description="Complete ramp-to-ramp NorCal cross-country over the Santa Cruz Mountains to non-towered Half Moon Bay.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=False,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=15.0,
        spawn_pattern_traffic=True,
        seed=504,
    ),
    "ktvl_high_da": ScenarioSpec(
        id="ktvl_high_da",
        name="South Lake Tahoe High-DA (6,268 ft)",
        description="Mountain departure & pattern at KTVL testing high-density-altitude takeoff & cruise mixture leaning.",
        departure_icao="KTVL",
        destination_icao="KTVL",
        departure_runway="18",
        destination_runway="18",
        start_airborne=False,
        crosswind_kt=4.0,
        gust_kt=1.5,
        oat_c=22.0,
        spawn_pattern_traffic=False,
        seed=505,
        category="Mountain / High-DA",
    ),
    "efato_kpao_350ft": ScenarioSpec(
        id="efato_kpao_350ft",
        name="EFATO @ 350 ft AGL (KPAO RWY 31)",
        description="Engine seizure automatically injected at 350 ft AGL after KPAO RWY 31 takeoff in an 8 kt crosswind; tests impossible-turn rejection and off-field forced landing.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=False,
        crosswind_kt=8.0,
        gust_kt=2.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=412,
        category="Emergency",
        timed_trigger={"type": "alt_agl_ft", "value": 350.0, "chaos": "kill_engine"},
        emergency_mode=True,
    ),
    "dead_stick_ksjc_glide": ScenarioSpec(
        id="dead_stick_ksjc_glide",
        name="Dead-Stick Glide to KSJC RWY 30L",
        description="Engine failure at 3,200 ft MSL approaching KSJC; tests 2 Hz glide-footprint solver, S-turns, forward slip, and dead-stick runway touchdown.",
        departure_icao="KSJC",
        destination_icao="KSJC",
        departure_runway="30L",
        destination_runway="30L",
        start_airborne=True,
        cruise_alt_msl_ft=3200.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=420,
        category="Emergency",
        airborne_preset={
            "airport": "KSJC",
            "runway": "30L",
            "along_m": -6500.0,
            "cross_m": -350.0,
            "alt_msl_ft": 3200.0,
            "ias_kt": 90.0,
        },
        timed_trigger={"type": "sim_time_s", "value": 3.0, "chaos": "kill_engine"},
        emergency_mode=True,
    ),
    "pacific_water_ditching": ScenarioSpec(
        id="pacific_water_ditching",
        name="Pacific Ocean Water Ditching (Offshore KHAF)",
        description="Engine failure offshore west of Half Moon Bay beyond land glide range; executes C172P POH into-wind water ditching checklist.",
        departure_icao="KHAF",
        destination_icao="KHAF",
        departure_runway="30",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=1800.0,
        crosswind_kt=10.0,
        gust_kt=2.0,
        oat_c=14.0,
        spawn_pattern_traffic=False,
        seed=701,
        category="Emergency",
        initial_faults={"engine_seized": True},
        airborne_preset={
            "lat_deg": 37.5134,
            "lon_deg": -122.6512,
            "alt_msl_ft": 1800.0,
            "ias_kt": 85.0,
            "heading_true_deg": 270.0,
            "throttle": 0.0,
        },
        emergency_mode=True,
    ),
    "triple_fault_kmry_ils": ScenarioSpec(
        id="triple_fault_kmry_ils",
        name="KMRY Triple-Fault IMC ILS 10R",
        description="Monterey ILS 10R approach in IMC & 10 kt crosswind with simultaneous Vacuum, Pitot, and Alternator failures.",
        departure_icao="KMRY",
        destination_icao="KMRY",
        departure_runway="10R",
        destination_runway="10R",
        start_airborne=True,
        force_ils_approach=True,
        cruise_alt_msl_ft=2500.0,
        crosswind_kt=10.0,
        gust_kt=3.0,
        oat_c=12.0,
        spawn_pattern_traffic=False,
        seed=703,
        category="IMC / Compound",
        turbulence_intensity=0.30,
        initial_faults={
            "vacuum_pump_failed": True,
            "pitot_blocked": True,
            "alternator_failed": True,
        },
        weather_profile="kmry_imc",
        airborne_preset={
            "airport": "KMRY",
            "runway": "10R",
            "along_m": -14000.0,
            "cross_m": 600.0,
            "alt_msl_ft": 2500.0,
            "ias_kt": 88.0,
        },
        emergency_mode=True,
    ),
    "double_diversion_fog_gauntlet": ScenarioSpec(
        id="double_diversion_fog_gauntlet",
        name="Double Diversion Fog Gauntlet (KPAO → KHAF → KSJC → KLVK)",
        description="Coastal fog closes KHAF triggering ILS diversion to KSJC, followed by a short-final runway incursion forcing secondary diversion to KLVK.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=4500.0,
        crosswind_kt=6.0,
        gust_kt=1.5,
        oat_c=14.0,
        spawn_pattern_traffic=False,
        seed=719,
        category="IMC / Diversion",
        weather_profile="khaf_coastal_fog",
        airborne_preset={
            "lat_deg": 37.495,
            "lon_deg": -122.34,
            "alt_msl_ft": 4500.0,
            "ias_kt": 92.0,
            "heading_true_deg": 275.0,
        },
        timed_trigger={"type": "diversion_final_m", "value": 3600.0, "chaos": "runway_incursion"},
        emergency_mode=True,
    ),
    "static_port_blocked_xc": ScenarioSpec(
        id="static_port_blocked_xc",
        name="Blocked Static Port Cross-Country (KPAO → KHAF)",
        description="Airborne Peninsula cruise with a frozen static port; voter detects baro/GPS divergence and switches to WAAS GPS altitude & synthetic IAS.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=14.0,
        spawn_pattern_traffic=False,
        seed=704,
        category="Sensor Fault",
        initial_faults={"static_port_blocked": True},
    ),
    "inoperable_flaps_kpao": ScenarioSpec(
        id="inoperable_flaps_kpao",
        name="No-Flap Crosswind Landing (KPAO RWY 31)",
        description="Flap motor circuit breaker tripped in KPAO pattern with 8 kt crosswind; adapts final IAS (+7 kt), flatter flare, and firmer braking.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=1004.0,
        crosswind_kt=8.0,
        gust_kt=2.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=705,
        category="Mechanical Fault",
        initial_faults={"flaps_inoperable": True},
        emergency_mode=True,
    ),
    "stuck_flaps_30_vfe_cap": ScenarioSpec(
        id="stuck_flaps_30_vfe_cap",
        name="Jammed Flaps 30° Vfe Envelope Protection (KPAO)",
        description="Flaps jammed full down at 30° in KPAO pattern; enforces strict < 85 KIAS Vfe envelope cap across climbs, go-arounds, and approaches.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=1004.0,
        crosswind_kt=5.0,
        gust_kt=1.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=706,
        category="Mechanical Fault",
        initial_faults={"flaps_inoperable": True},
        airborne_preset={
            "airport": "KPAO",
            "runway": "31",
            "along_m": 250.0,
            "cross_m": -1150.0,
            "alt_msl_ft": 1004.0,
            "ias_kt": 70.0,
            "flaps_deg": 30.0,
        },
        emergency_mode=True,
    ),
    "microburst_final_kpao": ScenarioSpec(
        id="microburst_final_kpao",
        name="Microburst Wind Shear on Final (KPAO RWY 31)",
        description="Severe 1,050 fpm downdraft & tailwind microburst cell on KPAO RWY 31 short final; triggers WIND_SHEAR_ESCAPE go-around and re-sequencing.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=1004.0,
        crosswind_kt=6.0,
        gust_kt=2.0,
        oat_c=18.0,
        spawn_pattern_traffic=False,
        seed=708,
        category="Wind Shear",
        weather_profile="kpao_final_microburst",
        emergency_mode=True,
    ),
    "gust_go_around_wind_diversion": ScenarioSpec(
        id="gust_go_around_wind_diversion",
        name="22 kt Crosswind Gale → Wind Diversion (KPAO → KLVK)",
        description="22 kt beam crosswind gale on KPAO RWY 31 exceeds C172P limit, forcing balked-landing go-around and diversion to wind-aligned KLVK RWY 07L.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=1004.0,
        crosswind_kt=22.0,
        gust_kt=5.0,
        oat_c=16.0,
        spawn_pattern_traffic=False,
        seed=710,
        category="Wind Shear",
        emergency_mode=True,
    ),
    "deep_stall_recovery_bay": ScenarioSpec(
        id="deep_stall_recovery_bay",
        name="Deep Banked Stall Recovery (SF Bay)",
        description="Aircraft initialized in a deep nose-high banked aerodynamic stall over SF Bay; autonomous upset recovery unloads, levels wings, and restores cruise.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=3800.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=707,
        category="Upset Recovery",
        airborne_preset={
            "lat_deg": 37.46,
            "lon_deg": -122.15,
            "alt_msl_ft": 3800.0,
            "ias_kt": 46.0,
            "heading_true_deg": 250.0,
            "pitch_deg": 18.0,
            "roll_deg": 20.0,
            "throttle": 0.0,
            "ignore_initial_stall_s": 5.0,
        },
        emergency_mode=True,
    ),
    "extreme_15kt_crosswind_kpao": ScenarioSpec(
        id="extreme_15kt_crosswind_kpao",
        name="POH Max 15 kt Crosswind + Heavy Turbulence (KPAO)",
        description="Full cold-and-dark gate-to-gate flight at KPAO at the 15 kt POH demonstrated crosswind limit with 5 kt gusts and 0.65 Dryden turbulence.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=False,
        crosswind_kt=15.0,
        gust_kt=5.0,
        oat_c=17.0,
        spawn_pattern_traffic=False,
        seed=714,
        category="Crosswind",
        turbulence_intensity=0.65,
    ),
    "oil_loss_precautionary_diversion": ScenarioSpec(
        id="oil_loss_precautionary_diversion",
        name="In-Flight Oil Pressure Loss Diversion (KPAO → KHAF)",
        description="Oil pump failure drops oil pressure below 25 psi in cruise; triggers precautionary diversion to nearest paved runway with dead-stick handoff readiness.",
        departure_icao="KPAO",
        destination_icao="KHAF",
        departure_runway="31",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=5.0,
        gust_kt=1.0,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=718,
        category="Emergency",
        timed_trigger={"type": "sim_time_s", "value": 3.0, "chaos": "fail_oil_pump"},
        emergency_mode=True,
    ),
    # Phase 8: Expanded Theater, Real DEM, Alpine Lake Ditching & 3D Obstacle Scenarios
    "ksfo_to_ktvl_sierra_xc": ScenarioSpec(
        id="ksfo_to_ktvl_sierra_xc",
        name="San Francisco (KSFO) → Lake Tahoe (KTVL) Sierra Crossing",
        description="Airborne Sierra Nevada cross-country from San Francisco Class B across the Central Valley and Desolation Crest into Lake Tahoe (6,268 ft MSL).",
        departure_icao="KSFO",
        destination_icao="KTVL",
        departure_runway="28R",
        destination_runway="18",
        start_airborne=True,
        cruise_alt_msl_ft=10500.0,
        crosswind_kt=6.0,
        gust_kt=2.0,
        oat_c=16.0,
        spawn_pattern_traffic=True,
        seed=801,
        category="Sierra / Theater",
        airborne_preset={
            "lat_deg": 37.72,
            "lon_deg": -122.15,
            "alt_msl_ft": 9500.0,
            "ias_kt": 92.0,
            "heading_true_deg": 55.0,
        },
    ),
    "ktvl_tahoe_offshore_ditch": ScenarioSpec(
        id="ktvl_tahoe_offshore_ditch",
        name="Lake Tahoe (6,225 ft MSL) Alpine Water Ditching",
        description="Engine seizure offshore over Lake Tahoe at 7,600 ft MSL beyond shore glide range; executes high-altitude alpine lake water ditching using real DEM water mask.",
        departure_icao="KTVL",
        destination_icao="KTVL",
        departure_runway="36",
        destination_runway="36",
        start_airborne=True,
        cruise_alt_msl_ft=7600.0,
        crosswind_kt=8.0,
        gust_kt=2.0,
        oat_c=12.0,
        spawn_pattern_traffic=False,
        seed=802,
        category="Emergency",
        initial_faults={"engine_seized": True},
        airborne_preset={
            "lat_deg": 39.09,
            "lon_deg": -120.04,
            "alt_msl_ft": 7600.0,
            "ias_kt": 80.0,
            "heading_true_deg": 10.0,
            "throttle": 0.0,
        },
        emergency_mode=True,
    ),
    "ridge_shadow_efato_kgoo": ScenarioSpec(
        id="ridge_shadow_efato_kgoo",
        name="Sierra Ridge-Shadowed Glide Solver (KGOO Grass Valley)",
        description="Engine seizure near Grass Valley (KGOO 3,152 ft) foothills demonstrating ray-marched 3D mountain ridge occlusion in the 36-azimuth glide footprint solver.",
        departure_icao="KGOO",
        destination_icao="KGOO",
        departure_runway="25",
        destination_runway="25",
        start_airborne=True,
        cruise_alt_msl_ft=5000.0,
        crosswind_kt=2.0,
        gust_kt=1.0,
        oat_c=18.0,
        spawn_pattern_traffic=False,
        seed=803,
        category="Mountain / High-DA",
        airborne_preset={
            "airport": "KGOO",
            "runway": "25",
            "along_m": -4200.0,
            "cross_m": 0.0,
            "alt_msl_ft": 5000.0,
            "ias_kt": 86.0,
        },
        timed_trigger={"type": "sim_time_s", "value": 0.5, "chaos": "kill_engine"},
        emergency_mode=True,
    ),
    "ksjc_downtown_skyline_ils": ScenarioSpec(
        id="ksjc_downtown_skyline_ils",
        name="San Jose ILS 30L Over Downtown Skyline & Obstacle Audit",
        description="Stabilized ILS 30L approach over Downtown San Jose's 295 ft skyline corridor with live 3D obstacle clearance & CheckrideExaminer collision auditing.",
        departure_icao="KSJC",
        destination_icao="KSJC",
        departure_runway="30L",
        destination_runway="30L",
        start_airborne=True,
        force_ils_approach=True,
        cruise_alt_msl_ft=2500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=804,
        category="IMC / Partial-Panel",
        weather_profile="san_jose_imc",
        airborne_preset={
            "airport": "KSJC",
            "runway": "30L",
            "along_m": -12500.0,
            "cross_m": 200.0,
            "alt_msl_ft": 2400.0,
            "ias_kt": 88.0,
        },
    ),
    # Phase 9: Complex Navigation, 3D Airspace, RNAV LPV/LNAV, VOR/DME & Holding Patterns
    "echo_summit_pass_astar_xc": ScenarioSpec(
        id="echo_summit_pass_astar_xc",
        name="Echo Summit 3D A* Pass & Right-Traffic Teardrop (KPVF → KTVL 36)",
        description="3D A* terrain-pass routing from Placerville through Echo Summit Pass (~7,415 ft) into South Lake Tahoe RWY 36 with +500 ft midfield overhead teardrop right-traffic entry.",
        departure_icao="KPVF",
        destination_icao="KTVL",
        departure_runway="23",
        destination_runway="36",
        start_airborne=True,
        cruise_alt_msl_ft=9000.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=10.0,
        spawn_pattern_traffic=False,
        seed=901,
        category="Phase 9 / Nav & IFR",
        pattern_entry_mode="OVERHEAD_TEARDROP",
        airborne_preset={
            "lat_deg": 38.745,
            "lon_deg": -120.66,
            "alt_msl_ft": 8800.0,
            "ias_kt": 90.0,
            "heading_true_deg": 72.0,
        },
    ),
    "bravo_denied_and_restricted_astar": ScenarioSpec(
        id="bravo_denied_and_restricted_astar",
        name="SF Class B Denied & R-2531 3D A* Avoidance (KPAO → KDVO)",
        description="ATC denies San Francisco Class B transition; LeftSeat dynamically re-plans 3D A* legs around/under the KSFO wedding-cake shelves with zero airspace violations.",
        departure_icao="KPAO",
        destination_icao="KDVO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=4500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=902,
        category="Phase 9 / Nav & IFR",
        deny_bravo_transition=True,
        enforce_airspace=True,
        airborne_preset={
            "lat_deg": 37.465,
            "lon_deg": -122.120,
            "alt_msl_ft": 2400.0,
            "ias_kt": 90.0,
            "heading_true_deg": 325.0,
        },
    ),
    "ktvl_rnav_lpv_18_mountain_imc": ScenarioSpec(
        id="ktvl_rnav_lpv_18_mountain_imc",
        name="Lake Tahoe RNAV (GPS) RWY 18 WAAS LPV (Mountain IMC)",
        description="WAAS GPS LPV approach over Lake Tahoe into KTVL RWY 18 in 450 ft mountain IMC; click Degrade WAAS in Chaos Panel to trigger live LPV → LNAV downgrade.",
        departure_icao="KTVL",
        destination_icao="KTVL",
        departure_runway="18",
        destination_runway="18",
        start_airborne=True,
        cruise_alt_msl_ft=8800.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=10.0,
        spawn_pattern_traffic=False,
        seed=903,
        category="Phase 9 / Nav & IFR",
        weather_profile="ktvl_mountain_imc",
        approach_procedure_id="KTVL_RNAV_18",
        airborne_preset={
            "airport": "KTVL",
            "runway": "18",
            "along_m": -14500.0,
            "cross_m": 200.0,
            "alt_msl_ft": 8700.0,
            "ias_kt": 86.0,
        },
    ),
    "kccr_vor_dme_19r_gps_denied": ScenarioSpec(
        id="kccr_vor_dme_19r_gps_denied",
        name="GPS-Denied VOR/DME RWY 19R IMC (KCCR · CCR 117.00)",
        description="Complete WAAS GPS failure in IMC approaching Concord; flies raw NAV1 CCR 117.00 radial, cone-of-confusion passage, and DME stepdowns to MDA and landing.",
        departure_icao="KCCR",
        destination_icao="KCCR",
        departure_runway="19R",
        destination_runway="19R",
        start_airborne=True,
        cruise_alt_msl_ft=2400.0,
        crosswind_kt=5.0,
        gust_kt=1.0,
        oat_c=14.0,
        spawn_pattern_traffic=False,
        seed=904,
        category="Phase 9 / Nav & IFR",
        initial_faults={"gps_failed": True},
        weather_profile="kccr_vor_imc",
        approach_procedure_id="KCCR_VOR_DME_19R",
        airborne_preset={
            "lat_deg": 38.128,
            "lon_deg": -122.032,
            "alt_msl_ft": 2100.0,
            "ias_kt": 84.0,
            "heading_true_deg": 187.4,
        },
    ),
    "khaf_rnav_missed_approach_hold": ScenarioSpec(
        id="khaf_rnav_missed_approach_hold",
        name="Half Moon Bay RNAV 30 Below-Minimums Missed Approach → Hold",
        description="Dense 100 ft / 0.25 SM coastal fog at KHAF; reaches DA with runway not in sight, executes published missed approach climb, and enters wind-corrected AIM 5-3-8 hold.",
        departure_icao="KHAF",
        destination_icao="KHAF",
        departure_runway="30",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=2400.0,
        crosswind_kt=6.0,
        gust_kt=1.5,
        oat_c=12.0,
        spawn_pattern_traffic=False,
        seed=905,
        category="Phase 9 / Nav & IFR",
        weather_profile="khaf_below_minimums_fog",
        approach_procedure_id="KHAF_RNAV_30",
        airborne_preset={
            "airport": "KHAF",
            "runway": "30",
            "along_m": -12500.0,
            "cross_m": 150.0,
            "alt_msl_ft": 2100.0,
            "ias_kt": 85.0,
        },
    ),
    # Phase 10: Study Physics, Mountain Winds, Airframe Icing, Weight & Balance & Runway Surfaces
    "sierra_mountain_wave_escape_xc": ScenarioSpec(
        id="sierra_mountain_wave_escape_xc",
        name="Sierra Lee-Wave & Ridge Lift Escape (KTVL → KTRK 29)",
        description="26 kt westerly cross-crest Sierra flow generating continuous DEM-gradient ridge lift, lee-wave downdrafts & rotor turbulence across Tahoe/Donner Pass into wind-aligned Truckee RWY 29.",
        departure_icao="KTVL",
        destination_icao="KTRK",
        departure_runway="36",
        destination_runway="29",
        start_airborne=True,
        cruise_alt_msl_ft=9500.0,
        wind_from_true_deg=270.0,
        wind_speed_kt=26.0,
        gust_kt=4.0,
        oat_c=8.0,
        spawn_pattern_traffic=False,
        seed=1001,
        category="Phase 10 / Study Physics",
        airborne_preset={
            "lat_deg": 39.00,
            "lon_deg": -120.06,
            "alt_msl_ft": 9500.0,
            "ias_kt": 88.0,
            "heading_true_deg": 345.0,
        },
    ),
    "freezing_imc_structural_icing_escape": ScenarioSpec(
        id="freezing_imc_structural_icing_escape",
        name="Supercooled IMC Structural Icing → Warm-Valley Escape (KPVF → KSAC)",
        description="Foothills cruise in -5°C supercooled clouds accreting structural wing ice (immune to pitot/carb heat); zero-cheat performance-deficit detector caps flaps <= 10° and escapes to warm Sacramento Valley air.",
        departure_icao="KPVF",
        destination_icao="KSAC",
        departure_runway="23",
        destination_runway="20",
        start_airborne=True,
        cruise_alt_msl_ft=7500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=9.5,
        spawn_pattern_traffic=False,
        seed=1002,
        category="Phase 10 / Study Physics",
        weather_profile="sierra_freezing_imc_icing",
        emergency_mode=True,
        airborne_preset={
            "lat_deg": 38.72,
            "lon_deg": -120.78,
            "alt_msl_ft": 7500.0,
            "ias_kt": 88.0,
            "heading_true_deg": 255.0,
        },
    ),
    "o22_columbia_soft_field_turf_gate_to_gate": ScenarioSpec(
        id="o22_columbia_soft_field_turf_gate_to_gate",
        name="Columbia (O22) Grass Runway 17G Soft-Field Gate-to-Gate",
        description="Full ramp-to-ramp POH Soft-Field operations on Columbia Airport's real turf runway 17G (2,600x100 ft): aft-stick turf taxi, early nosewheel lift, ground-effect acceleration, and power-cushioned turf touchdown.",
        departure_icao="O22",
        destination_icao="O22",
        departure_runway="17G",
        destination_runway="17G",
        start_airborne=False,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=16.0,
        spawn_pattern_traffic=False,
        seed=1003,
        category="Phase 10 / Study Physics",
        field_ops_mode="SOFT_FIELD",
    ),
    "heavy_gross_weight_short_field_fuel_balance": ScenarioSpec(
        id="heavy_gross_weight_short_field_fuel_balance",
        name="Max-Gross Short-Field & Active Fuel Balancing (KPAO → KLVK)",
        description="2,378 lb 4-occupant + baggage load with 17 L / 11 R gal asymmetric fuel; executes POH Short-Field static-power brake-release takeoff, weight-scaled speeds, and active LEFT/RIGHT tank balancing.",
        departure_icao="KPAO",
        destination_icao="KLVK",
        departure_runway="31",
        destination_runway="25R",
        start_airborne=False,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=17.0,
        spawn_pattern_traffic=False,
        seed=1004,
        category="Phase 10 / Study Physics",
        weight_balance={
            "pilot_lbs": 185.0,
            "copilot_lbs": 175.0,
            "rear_left_pax_lbs": 165.0,
            "rear_right_pax_lbs": 160.0,
            "baggage_lbs": 25.0,
        },
        initial_fuel_left_gal=17.0,
        initial_fuel_right_gal=11.0,
        field_ops_mode="SHORT_FIELD",
    ),
    "windmilling_vs_seized_wet_runway_landing": ScenarioSpec(
        id="windmilling_vs_seized_wet_runway_landing",
        name="Windmilling Prop Glide & Wet Slick Runway Rollout (KPAO)",
        description="Fuel exhaustion produces a windmilling propeller (~880 RPM, +23.5 lb drag, L/D ~ 7.7) forcing a steeper glide to wet KPAO RWY 31 (μ=0.42) with progressive slip-guarded wet braking.",
        departure_icao="KPAO",
        destination_icao="KPAO",
        departure_runway="31",
        destination_runway="31",
        start_airborne=True,
        cruise_alt_msl_ft=2900.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=13.0,
        spawn_pattern_traffic=False,
        seed=1005,
        category="Phase 10 / Study Physics",
        initial_fuel_left_gal=0.01,
        initial_fuel_right_gal=0.01,
        wet_runway=True,
        emergency_mode=True,
        airborne_preset={
            "airport": "KPAO",
            "runway": "31",
            "along_m": -4200.0,
            "cross_m": -120.0,
            "alt_msl_ft": 2900.0,
            "ias_kt": 84.0,
        },
    ),
    "tracon_multi_sector_vectors_ils_ksjc": ScenarioSpec(
        id="tracon_multi_sector_vectors_ils_ksjc",
        name="Multi-Sector TRACON Handoffs & Vectors to KSJC ILS 30L",
        description="Departs Concord (KCCR) under NCT East Bay (119.90/125.35) with discrete Mode C squawk, hands off across sector boundary to NCT South Bay (120.10), flies MVA-safe downwind/base/30° final radar vectors onto KSJC ILS 30L, and transfers to KSJC Tower (124.00).",
        departure_icao="KCCR",
        destination_icao="KSJC",
        departure_runway="19R",
        destination_runway="30L",
        start_airborne=True,
        cruise_alt_msl_ft=4500.0,
        crosswind_kt=0.0,
        wind_from_true_deg=320.0,
        wind_speed_kt=5.0,
        gust_kt=1.5,
        oat_c=15.0,
        spawn_pattern_traffic=False,
        seed=1101,
        category="Phase 11 / TRACON & Traffic",
        radar_vectors_arrival=True,
        enforce_airspace=True,
        airborne_preset={
            "lat_deg": 37.8200,
            "lon_deg": -121.9800,
            "alt_msl_ft": 4500.0,
            "ias_kt": 92.0,
            "heading_true_deg": 172.0,
            "throttle": 0.72,
        },
    ),
    "enroute_far91113_headon_and_crossing_xc": ScenarioSpec(
        id="enroute_far91113_headon_and_crossing_xc",
        name="FAR 91.113 Enroute CPA Gauntlet (KLVK → KMOD)",
        description="Cross-country cruise from Livermore to Modesto encountering a non-cooperative head-on intruder (§91.113(e)) and a right-crossing converging aircraft (§91.113(d)); executes zero-cheat 3D ADS-B CPA right-hand avoidance and clean route re-intercept.",
        departure_icao="KLVK",
        destination_icao="KMOD",
        departure_runway="25R",
        destination_runway="28R",
        start_airborne=True,
        cruise_alt_msl_ft=3500.0,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=17.0,
        spawn_pattern_traffic=False,
        seed=1102,
        category="Phase 11 / TRACON & Traffic",
        traffic_profile="far91113_gauntlet_klvk_kmod",
        airborne_preset={
            "lat_deg": 37.6870,
            "lon_deg": -121.4870,
            "alt_msl_ft": 3500.0,
            "ias_kt": 92.0,
            "heading_true_deg": 105.0,
            "throttle": 0.72,
        },
    ),
    "explicit_taxi_clearance_and_ground_yield_ksjc": ScenarioSpec(
        id="explicit_taxi_clearance_and_ground_yield_ksjc",
        name="Explicit Taxi Clearance (via Delta) & Ground Yield (KSJC)",
        description="Cold-and-dark gate-to-gate at KSJC: Ground assigns outer Taxilane Delta ('via Delta, Alpha-1') with AIM 4-3-18 readback while lead surface traffic queues ahead at Hold Short 30L, verifying 24 m progressive braking standoff and zero route deviation.",
        departure_icao="KSJC",
        destination_icao="KSJC",
        departure_runway="30L",
        destination_runway="30L",
        start_airborne=False,
        crosswind_kt=4.0,
        gust_kt=1.0,
        oat_c=16.0,
        spawn_pattern_traffic=False,
        seed=1103,
        category="Phase 11 / TRACON & Traffic",
        assigned_departure_taxiways=("D", "A1"),
        traffic_profile="ksjc_ground_queue_and_alpha_busy",
    ),
    "untowered_ctaf_overtake_and_ground_khaf": ScenarioSpec(
        id="untowered_ctaf_overtake_and_ground_khaf",
        name="FAR 91.113(f) Overtake & Untowered CTAF Sequencing (KSQL → KHAF)",
        description="Crosses from San Carlos to untowered Half Moon Bay: overtakes a slower 68 kt coastal aircraft on the right (§91.113(f)), receives TRACON frequency change approved (squawk 1200), and sequences onto KHAF CTAF.",
        departure_icao="KSQL",
        destination_icao="KHAF",
        departure_runway="30",
        destination_runway="30",
        start_airborne=True,
        cruise_alt_msl_ft=3000.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=14.0,
        spawn_pattern_traffic=False,
        seed=1104,
        category="Phase 11 / TRACON & Traffic",
        traffic_profile="coastal_overtake_ksql_khaf",
        airborne_preset={
            "lat_deg": 37.5125,
            "lon_deg": -122.2650,
            "alt_msl_ft": 3000.0,
            "ias_kt": 94.0,
            "heading_true_deg": 270.0,
            "throttle": 0.74,
        },
    ),
    "sierra_zoa_center_handoff_to_reno_krno": ScenarioSpec(
        id="sierra_zoa_center_handoff_to_reno_krno",
        name="High-Sierra ZOA Center (127.95) → Reno Approach (119.20) → KRNO ILS 17R",
        description="High-Sierra departure from Truckee (KTRK) under Oakland Center (127.95) with mountain MVA protection, handing off to Reno Approach (119.20) for terminal radar vectors onto KRNO Class C ILS 17R and Reno Tower (118.70).",
        departure_icao="KTRK",
        destination_icao="KRNO",
        departure_runway="29",
        destination_runway="17R",
        start_airborne=True,
        cruise_alt_msl_ft=9500.0,
        crosswind_kt=5.0,
        gust_kt=1.5,
        oat_c=12.0,
        spawn_pattern_traffic=False,
        seed=1105,
        category="Phase 11 / TRACON & Traffic",
        radar_vectors_arrival=True,
        enforce_airspace=True,
        airborne_preset={
            "lat_deg": 39.4600,
            "lon_deg": -120.1100,
            "alt_msl_ft": 9500.0,
            "ias_kt": 88.0,
            "heading_true_deg": 78.0,
            "throttle": 0.85,
        },
    ),
}


def _build_active_faults_snapshot(
    sim: C172PSimulation,
    atc: AtcEngine | None = None,
    chaos_fog_active: bool = False,
    chaos_microburst_active: bool = False,
    chaos_crosswind_gale_active: bool = False,
    world: WorldModel | None = None,
) -> ActiveFaultsSnapshot:
    f = sim.faults
    has_incursion = bool(
        atc is not None
        and any(ac.active and ac.stage == "RUNWAY_INCURSION" for ac in atc.traffic.aircraft)
    )
    has_microburst_cell = bool(
        world is not None
        and any(getattr(c, "downdraft_fpm", 0.0) >= 500.0 for c in world.weather_cells)
    )
    has_enroute_conflict = bool(
        atc is not None
        and any(ac.active and ac.icao_hex == "A88888" for ac in atc.traffic.aircraft)
    )
    has_ground_conflict = bool(
        atc is not None
        and any(ac.active and ac.icao_hex == "A77777" for ac in atc.traffic.aircraft)
    )
    has_radar_vector = bool(atc is not None and atc.radar_vector_stage != "NONE")
    return ActiveFaultsSnapshot(
        carb_ice=(f.force_carb_icing_rate > 0.0 or sim.engine.carb_ice_fraction > 0.08),
        carb_ice_fraction=round(float(sim.engine.carb_ice_fraction), 3),
        pitot_blocked=bool(f.pitot_blocked),
        vacuum_pump_failed=bool(f.vacuum_pump_failed),
        alternator_failed=bool(f.alternator_failed),
        engine_seized=bool(f.engine_seized),
        coastal_fog=bool(chaos_fog_active),
        runway_incursion=has_incursion,
        static_port_blocked=bool(f.static_port_blocked),
        oil_pump_failed=bool(f.oil_pump_failed),
        flaps_inoperable=bool(getattr(f, "flaps_inoperable", False)),
        microburst_active=bool(chaos_microburst_active or has_microburst_cell),
        crosswind_gale=bool(chaos_crosswind_gale_active),
        gps_failed=bool(getattr(f, "gps_failed", False)),
        waas_lpv_degraded=bool(getattr(f, "waas_lpv_degraded", False)),
        deny_bravo_active=bool(atc is not None and getattr(atc, "deny_bravo_transition", False)),
        airframe_ice_active=bool(f.force_airframe_icing_rate > 0.0 or sim.airframe_ice_fraction > 0.08),
        fuel_leak_active=bool(f.fuel_leak_side is not None and f.fuel_leak_rate_gph > 0.0),
        wet_runway_active=bool(f.force_wet_runway or (world is not None and world.surface_wet)),
        enroute_traffic_conflict=has_enroute_conflict,
        atc_radar_vector_active=has_radar_vector,
        ground_taxi_conflict=has_ground_conflict,
    )


def build_telemetry_frame(
    *,
    sim: C172PSimulation,
    pilot: GateToGatePilot,
    examiner: CheckrideExaminer,
    world: WorldModel,
    scenario_id: str,
    atc: AtcEngine | None = None,
    control_mode: str = "AUTONOMOUS",
    time_warp: float = 1.0,
    paused: bool = False,
    server_events: list[str] | None = None,
    chaos_fog_active: bool = False,
    chaos_microburst_active: bool = False,
    chaos_crosswind_gale_active: bool = False,
    final_checkride_report: Any | None = None,
) -> FlightTelemetryFrame:
    """Build a complete deterministic `FlightTelemetryFrame` snapshot for live WS or replay export."""
    t = sim.truth
    s = sim.sensors
    a = sim.actuators
    bb = pilot.bb
    est = pilot.estimator.state
    bt_path = pilot.active_bt_path()
    active_node = bt_path[-1] if bt_path else ""

    w_dir, w_spd = wind_ne_fps_to_from_kt(t.env.wind_north_fps, t.env.wind_east_fps)

    instruments = InstrumentsSnapshot(
        ias_kt=round(s.ias_kt, 2),
        altimeter_ft=round(s.altimeter_ft, 1),
        vsi_fpm=round(s.vsi_fpm, 1),
        attitude_pitch_deg=round(s.attitude_pitch_deg, 2),
        attitude_roll_deg=round(s.attitude_roll_deg, 2),
        dg_heading_deg=round(s.dg_heading_deg, 2),
        vacuum_inhg=round(s.vacuum_inhg, 2),
        turn_rate_dps=round(s.turn_rate_dps, 2),
        slip_ball_norm=round(s.slip_ball_norm, 3),
        turn_coord_powered=bool(s.turn_coord_powered),
        mag_compass_deg=round(s.mag_compass_deg, 2),
        tach_rpm=round(s.tach_rpm, 1),
        oil_pressure_psi=round(s.oil_pressure_psi, 1),
        oil_temp_f=round(s.oil_temp_f, 1),
        cht_f=round(s.cht_f, 1),
        egt_f=round(s.egt_f, 1),
        fuel_left_gal=round(s.fuel_left_gal, 2),
        fuel_right_gal=round(s.fuel_right_gal, 2),
        fuel_flow_gph=round(s.fuel_flow_gph, 2),
        engine_roughness_g=round(s.engine_roughness_g, 3),
        engine_audible_firing=bool(s.engine_audible_firing),
        bus_voltage_v=round(s.bus_voltage_v, 2),
        ammeter_a=round(s.ammeter_a, 1),
        low_volts_annunciator=bool(s.low_volts_annunciator),
        flaps_position_deg=round(s.flaps_position_deg, 1),
        oat_c=round(s.oat_c, 1),
        avionics_powered=bool(s.avionics_powered),
        gps_valid=bool(s.gps_valid),
        gps_waas_lpv_valid=bool(getattr(s, "gps_waas_lpv_valid", True)),
        gps_groundspeed_kt=round(s.gps_groundspeed_kt, 1),
        gps_track_deg=round(s.gps_track_deg, 1),
        radar_alt_valid=bool(s.radar_alt_valid),
        radar_alt_agl_ft=round(s.radar_alt_agl_ft, 1),
        ils_valid=bool(s.ils_valid),
        ils_gs_valid=bool(s.ils_gs_valid),
        ils_ident=s.ils_ident,
        ils_loc_dots=round(s.ils_loc_dots, 3),
        ils_gs_dots=round(s.ils_gs_dots, 3),
        vor_valid=bool(s.vor_valid),
        vor_ident=s.vor_ident,
        vor_radial_deg=round(s.vor_radial_deg, 1),
        vor_cdi_dots=round(s.vor_cdi_dots, 3),
        vor_to_from=s.vor_to_from,
        dme_nm=round(s.dme_nm, 2),
        stall_warning_horn=bool(s.stall_warning_horn),
        weight_on_wheels=bool(s.weight_on_wheels),
        runway_in_sight=bool(getattr(s, "runway_in_sight", True)),
    )

    actuators_snap = ActuatorsSnapshot(
        aileron=round(a.aileron, 3),
        elevator=round(a.elevator, 3),
        rudder=round(a.rudder, 3),
        elevator_trim=round(a.elevator_trim, 3),
        left_brake=round(a.left_brake, 3),
        right_brake=round(a.right_brake, 3),
        parking_brake=bool(a.parking_brake),
        flaps_detent_deg=int(a.flaps_detent_deg),
        throttle=round(a.throttle, 3),
        mixture=round(a.mixture, 3),
        carb_heat=bool(a.carb_heat),
        primer_stroke_count=int(a.primer_stroke_count),
        primer_locked=bool(a.primer_locked),
        fuel_selector=a.fuel_selector.value,
        magneto_switch=a.magneto_switch.value,
        master_bat=bool(a.master_bat),
        master_alt=bool(a.master_alt),
        avionics_master=bool(a.avionics_master),
        pitot_heat=bool(a.pitot_heat),
        beacon_light=bool(a.beacon_light),
        nav_lights=bool(a.nav_lights),
        strobe_lights=bool(a.strobe_lights),
        taxi_light=bool(a.taxi_light),
        landing_light=bool(a.landing_light),
        kollsman_inhg=round(a.kollsman_inhg, 2),
        com_freq_mhz=round(a.com_freq_mhz, 3),
        nav_freq_mhz=round(a.nav_freq_mhz, 3),
        obs_deg=round(a.obs_deg, 1),
        squawk_code=int(a.squawk_code),
    )

    voter = SensorVoterSnapshot(
        pitot_blocked=bool(est.pitot_blocked),
        pitot_heat_recommended=bool(est.pitot_heat_recommended),
        vacuum_gyro_failed=bool(est.vacuum_gyro_failed),
        partial_panel_active=bool(est.partial_panel_active),
        raw_pitot_ias_kt=round(est.raw_pitot_ias_kt, 1),
        aero_ias_kt=round(est.aero_ias_kt, 1),
        gps_wind_ias_kt=round(est.gps_wind_ias_kt, 1),
        estimated_ias_kt=round(est.ias_kt, 1),
        estimated_pitch_deg=round(est.pitch_deg, 2),
        estimated_roll_deg=round(est.roll_deg, 2),
        estimated_heading_true_deg=round(est.heading_true_deg, 1),
        estimated_alt_msl_ft=round(est.alt_msl_ft, 1),
        estimated_vsi_fpm=round(est.vsi_fpm, 1),
        wind_from_true_deg=round(est.wind_from_true_deg, 1),
        wind_speed_kt=round(est.wind_speed_kt, 1),
        static_port_blocked=bool(getattr(est, "static_port_blocked", False)),
        nav_position_source=str(getattr(est, "nav_position_source", "GPS")),
    )

    pilot_snap = PilotMindSnapshot(
        control_mode=control_mode,
        phase="ManualTakeover" if control_mode == "MANUAL" else bb.phase,
        active_checklist="ManualFlight" if control_mode == "MANUAL" else bb.active_checklist,
        active_node="ManualControl" if control_mode == "MANUAL" else active_node,
        bt_active_path=["ManualTakeover"] if control_mode == "MANUAL" else bt_path,
        outcome=bb.outcome,
        abort_reason=bb.abort_reason,
        active_waypoint=bb.active_waypoint,
        departure_icao=bb.departure_icao,
        destination_icao=bb.destination_icao,
        destination_runway_id=bb.destination_runway_id,
        diversion_airport_icao=bb.diversion_airport_icao,
        diversion_runway_id=bb.diversion_runway_id,
        emergency_landing_site_id=bb.emergency_landing_site_id,
        go_around_count=bb.go_around_count,
        unusual_attitude_recovery_active=bool(pilot.unusual_attitude_recovery_active),
        pitot_fault_detected=bool(bb.pitot_fault_detected),
        vacuum_fault_detected=bool(bb.vacuum_fault_detected),
        partial_panel_active=bool(bb.partial_panel_active),
        alternator_failed_detected=bool(bb.alternator_failed_detected),
        electrical_load_shed_active=bool(bb.electrical_load_shed_active),
        inflight_carb_ice_detected=bool(bb.inflight_carb_ice_detected),
        engine_failure_detected=bool(bb.engine_failure_detected),
        engine_restart_attempted=bool(bb.engine_restart_attempted),
        engine_restarted=bool(bb.engine_restarted),
        efato_triggered=bool(bb.efato_triggered),
        efato_turnback_rejected=bool(bb.efato_turnback_rejected),
        weather_diversion_active=bool(bb.weather_diversion_active),
        ils_approach_active=bool(bb.ils_approach_active),
        ils_loc_captured=bool(bb.ils_loc_captured),
        ils_gs_captured=bool(bb.ils_gs_captured),
        cruise_mixture_leaned=bool(bb.cruise_mixture_leaned),
        static_port_fault_detected=bool(getattr(bb, "static_port_fault_detected", False)),
        low_oil_pressure_inflight_detected=bool(getattr(bb, "low_oil_pressure_inflight_detected", False)),
        flaps_inoperable_detected=bool(getattr(bb, "flaps_inoperable_detected", False)),
        water_ditching_active=bool(getattr(bb, "water_ditching_active", False)),
        electrical_blackout_detected=bool(getattr(bb, "electrical_blackout_detected", False)),
        active_procedure_id=getattr(bb, "active_procedure_id", None),
        nav_cdi_source=str(getattr(bb, "nav_cdi_source", "GPS")),
        nav_cdi_dots=round(float(getattr(bb, "nav_cdi_dots", 0.0)), 3),
        nav_gp_dots=round(float(getattr(bb, "nav_gp_dots", 0.0)), 3),
        holding_active=bool(getattr(bb, "holding_active", False)),
        holding_fix=str(getattr(bb, "holding_fix", "")),
        holding_entry_type=str(getattr(bb, "holding_entry_type", "")),
        bravo_cleared=bool(getattr(bb, "bravo_cleared", False)),
        airspace_reroute_active=bool(getattr(bb, "airspace_reroute_active", False)),
        lpv_downgraded_to_lnav=bool(getattr(bb, "lpv_downgraded_to_lnav", False)),
        missed_approach_hold_active=bool(getattr(bb, "missed_approach_hold_active", False)),
        airframe_icing_detected=bool(getattr(bb, "airframe_icing_detected", False)),
        icing_escape_active=bool(getattr(bb, "icing_escape_active", False)),
        mountain_wave_escape_active=bool(getattr(bb, "mountain_wave_escape_active", False)),
        fuel_balance_active=bool(getattr(bb, "fuel_balance_active", False)),
        field_ops_mode=str(bb.field_ops_mode),
        wb_within_envelope=bool(bb.wb_within_envelope),
        active_tracon_sector=str(bb.active_tracon_sector),
        radar_vectors_active=bool(bb.radar_vectors_active),
        vector_heading_mag_deg=(
            None if bb.vector_heading_mag_deg is None else round(float(bb.vector_heading_mag_deg), 1)
        ),
        vector_alt_msl_ft=(
            None if bb.vector_alt_msl_ft is None else round(float(bb.vector_alt_msl_ft), 0)
        ),
        assigned_taxi_route=list(bb.assigned_taxi_route),
        active_taxi_route=list(bb.active_taxi_route),
        traffic_alert_level=str(bb.traffic_alert_level),
        traffic_threat_callsign=str(bb.traffic_threat_callsign),
        traffic_cpa_nm=(None if bb.traffic_cpa_nm is None else round(float(bb.traffic_cpa_nm), 2)),
        traffic_cpa_time_s=(None if bb.traffic_cpa_time_s is None else round(float(bb.traffic_cpa_time_s), 1)),
        traffic_avoidance_active=bool(bb.traffic_avoidance_active),
        ground_traffic_yield_active=bool(bb.ground_traffic_yield_active),
        voter=voter,
    )

    traffic_targets = atc.traffic.current_adsb_targets() if atc is not None else []
    own_trk = t.track_true_deg if t.groundspeed_kt >= 10.0 else t.heading_true_deg
    adsb_list = []
    for tgt in traffic_targets:
        cpa = compute_traffic_cpa(
            t.lat_deg,
            t.lon_deg,
            t.alt_msl_ft,
            t.groundspeed_kt,
            own_trk,
            t.vertical_speed_fpm,
            tgt,
        )
        adsb_list.append(
            AdsbTargetSnapshot(
                icao_hex=tgt.icao_hex,
                callsign=tgt.callsign,
                lat_deg=round(tgt.lat_deg, 6),
                lon_deg=round(tgt.lon_deg, 6),
                alt_msl_ft=round(tgt.alt_msl_ft, 1),
                groundspeed_kt=round(tgt.groundspeed_kt, 1),
                track_deg=round(tgt.track_deg, 1),
                vertical_rate_fpm=round(tgt.vertical_rate_fpm, 1),
                on_ground=bool(tgt.on_ground),
                threat_level=cpa.threat_level,
            )
        )

    clouds = [
        WeatherCloudSnapshot(
            name=c.name,
            center_lat_deg=round(c.center_lat_deg, 5),
            center_lon_deg=round(c.center_lon_deg, 5),
            radius_nm=round(c.radius_nm, 2),
            cloud_base_msl_ft=round(c.cloud_base_msl_ft, 1),
            cloud_top_msl_ft=round(c.cloud_top_msl_ft, 1),
            visibility_sm=round(c.visibility_sm, 2),
            precipitation=bool(c.precipitation),
        )
        for c in world.weather_cells
    ]

    radio_entries = [
        RadioLogSnapshot(
            sim_time_s=round(e.sim_time_s, 1),
            direction=e.direction,
            freq_mhz=round(e.freq_mhz, 3),
            sender=e.sender,
            recipient=e.recipient,
            intent=e.intent.value,
            phraseology=e.llm_phraseology or e.phraseology,
        )
        for e in pilot.radio.log[-30:]
    ]

    rep = final_checkride_report if final_checkride_report is not None else examiner.snapshot()
    m = rep.metrics
    checkride_snap = CheckrideSnapshot(
        passed=bool(rep.passed),
        score=round(rep.score, 1),
        duration_s=round(m.duration_s, 1),
        max_ias_kt=round(m.max_ias_kt, 1),
        max_load_factor_g=round(m.max_load_factor_g, 2),
        min_load_factor_g=round(m.min_load_factor_g, 2),
        taxi_max_straight_kt=round(m.taxi_max_straight_kt, 1),
        taxi_max_turn_kt=round(m.taxi_max_turn_kt, 1),
        taxi_centerline_rms_m=round(m.taxi_centerline_rms_m, 2),
        started_cold_and_dark=bool(m.started_cold_and_dark),
        engine_started=bool(m.engine_started),
        took_off=bool(m.took_off),
        landed_on_runway=bool(m.landed_on_runway),
        exited_runway=bool(m.exited_runway),
        returned_to_parking=bool(m.returned_to_parking),
        shutdown_secured=bool(m.shutdown_secured),
        runup_mag_right_checked=bool(m.runup_mag_right_checked),
        runup_mag_left_checked=bool(m.runup_mag_left_checked),
        runup_carb_heat_checked=bool(m.runup_carb_heat_checked),
        carb_heat_used_on_approach=bool(m.carb_heat_used_on_approach),
        high_da_mixture_leaned=bool(m.high_da_mixture_leaned),
        airspace_bust_count=int(m.airspace_bust_count),
        min_airborne_traffic_sep_nm=round(float(m.min_airborne_traffic_sep_nm), 2),
        min_ground_traffic_sep_m=round(float(m.min_ground_traffic_sep_m), 1),
        atc_handoffs_completed=int(m.atc_handoffs_completed),
        touchdowns=[
            TouchdownSnapshot(
                sim_time_s=round(td.sim_time_s, 1),
                runway_end_id=td.runway_end_id,
                along_m=round(td.along_m, 1),
                cross_m=round(td.cross_m, 2),
                sink_rate_fpm=round(td.sink_rate_fpm, 1),
                crab_deg=round(td.crab_deg, 2),
                ias_kt=round(td.ias_kt, 1),
            )
            for td in m.touchdowns[:5]
        ],
        violations=[
            CheckrideViolationSnapshot(
                code=v.code,
                severity=v.severity,
                sim_time_s=round(v.sim_time_s, 1),
                message=v.message,
                measured=round(v.measured, 2),
                limit=round(v.limit, 2),
            )
            for v in rep.violations[-20:]
        ],
    )

    glide_ring = [
        [round(lat, 5), round(lon, 5)]
        for (lat, lon) in bb.glide_footprint_ring
    ]

    merged_events = list(bb.events[-24:]) + list((server_events or [])[-12:])

    return FlightTelemetryFrame(
        sim_time_s=round(t.sim_time_s, 3),
        lat_deg=round(t.lat_deg, 7),
        lon_deg=round(t.lon_deg, 7),
        alt_msl_ft=round(t.alt_msl_ft, 2),
        alt_agl_ft=round(t.alt_agl_ft, 2),
        heading_true_deg=round(t.heading_true_deg, 2),
        pitch_deg=round(t.pitch_deg, 2),
        roll_deg=round(t.roll_deg, 2),
        tas_kt=round(t.tas_kt, 2),
        ias_kt=round(s.ias_kt, 2),
        groundspeed_kt=round(t.groundspeed_kt, 2),
        vertical_speed_fpm=round(t.vertical_speed_fpm, 1),
        load_factor_g=round(t.load_factor_g, 2),
        alpha_deg=round(t.alpha_deg, 2),
        weight_on_wheels=bool(t.weight_on_wheels),
        rpm=round(t.rpm, 1),
        oil_pressure_psi=round(t.oil_pressure_psi, 1),
        oil_temp_f=round(t.oil_temp_f, 1),
        cht_f=round(t.cht_f, 1),
        egt_f=round(t.egt_f, 1),
        bus_voltage_v=round(t.bus_voltage_v, 2),
        ammeter_a=round(t.battery_current_a, 1),
        fuel_left_gal=round(t.fuel_left_gal, 2),
        fuel_right_gal=round(t.fuel_right_gal, 2),
        wind_from_deg=round(w_dir, 1),
        wind_speed_kt=round(w_spd, 1),
        visibility_sm=round(t.env.visibility_sm, 2),
        ceiling_agl_ft=round(t.env.ceiling_agl_ft, 0),
        gross_weight_lbs=round(t.gross_weight_lbs, 1),
        cg_x_in=round(t.cg_x_in, 2),
        airframe_ice_fraction=round(t.airframe_ice_fraction, 3),
        orographic_vertical_fpm=round(t.env.orographic_vertical_fpm, 1),
        runway_surface=str(t.env.surface_type),
        surface_wet=bool(t.env.surface_wet),
        prop_windmilling=bool(t.prop_windmilling),
        events=merged_events[-30:],
        scenario_id=scenario_id,
        time_warp=round(time_warp, 2),
        paused=paused,
        instruments=instruments,
        actuators=actuators_snap,
        pilot=pilot_snap,
        adsb_targets=adsb_list,
        glide_footprint_ring=glide_ring,
        weather_clouds=clouds,
        radio_log=radio_entries,
        checkride=checkride_snap,
        active_faults=_build_active_faults_snapshot(
            sim=sim,
            atc=atc,
            chaos_fog_active=chaos_fog_active,
            chaos_microburst_active=chaos_microburst_active,
            chaos_crosswind_gale_active=chaos_crosswind_gale_active,
            world=world,
        ),
    )


def _sample_terrain_patch(
    tg: Any,
    patch_id: str,
    lod: str,
    lat_min: float,
    lat_max: float,
    lon_min: float,
    lon_max: float,
    n_lat: int,
    n_lon: int,
) -> dict[str, Any]:
    """Sample a compact integer-foot georeferenced DEM patch + binary-string water mask."""
    la0 = max(tg.lat_min_deg, min(tg.lat_max_deg, lat_min))
    la1 = max(tg.lat_min_deg, min(tg.lat_max_deg, lat_max))
    lo0 = max(tg.lon_min_deg, min(tg.lon_max_deg, lon_min))
    lo1 = max(tg.lon_min_deg, min(tg.lon_max_deg, lon_max))

    lats = np.linspace(la0, la1, n_lat)
    lons = np.linspace(lo0, lo1, n_lon)
    LON, LAT = np.meshgrid(lons, lats)
    z_grid = np.rint(tg._elevation_ft_vec(LAT, LON)).astype(np.int32)
    elev_rows: list[list[int]] = z_grid.tolist()

    water_rows: list[str] = []
    if tg.water_mask is not None:
        u = np.clip(np.rint((lats - tg.lat_min_deg) / tg._dlat).astype(np.int32), 0, tg.n_lat - 1)
        v = np.clip(np.rint((lons - tg.lon_min_deg) / tg._dlon).astype(np.int32), 0, tg.n_lon - 1)
        wm = tg.water_mask[np.ix_(u, v)]
        for row_idx in range(n_lat):
            water_rows.append("".join("1" if wm[row_idx, col_idx] else "0" for col_idx in range(n_lon)))
    else:
        for row_idx in range(n_lat):
            water_rows.append("".join("1" if z_grid[row_idx, col_idx] <= 0 else "0" for col_idx in range(n_lon)))

    return {
        "id": patch_id,
        "lod": lod,
        "lat_min_deg": round(float(la0), 5),
        "lat_max_deg": round(float(la1), 5),
        "lon_min_deg": round(float(lo0), 5),
        "lon_max_deg": round(float(lo1), 5),
        "n_lat": n_lat,
        "n_lon": n_lon,
        "elev_ft": elev_rows,
        "water_mask_rows": water_rows,
    }


def build_world_data(
    world: WorldModel,
    flight_plan: Any,
    scenario_id: str,
    procedure: Any | None = None,
) -> dict[str, Any]:
    """Serialize Dual-LOD real DEM terrain patches, 25 airports, 3D obstacles & flight plan."""
    ref_ap = world.airport
    ref_lat = ref_ap.ref_lat_deg
    ref_lon = ref_ap.ref_lon_deg

    terrain_payload: dict[str, Any] | None = None
    if world.terrain is not None:
        tg = world.terrain

        # Dual-LOD georeferenced terrain patches:
        # 1. Full-theater regional mesh (136 x 128) covering 36.2-39.8N, 123.3-119.5W
        patches: list[dict[str, Any]] = [
            _sample_terrain_patch(
                tg,
                patch_id="regional_norcal",
                lod="regional",
                lat_min=tg.lat_min_deg,
                lat_max=tg.lat_max_deg,
                lon_min=tg.lon_min_deg,
                lon_max=tg.lon_max_deg,
                n_lat=136,
                n_lon=128,
            )
        ]

        # 2. High-resolution (~350 m) 88 x 88 local terminal & pass patches
        dep_ap = flight_plan.departure
        dst_ap = flight_plan.destination
        local_centers: list[tuple[str, float, float]] = [
            (f"local_{dep_ap.icao.lower()}", dep_ap.ref_lat_deg, dep_ap.ref_lon_deg)
        ]
        route_dist_m = distance_m(
            dep_ap.ref_lat_deg, dep_ap.ref_lon_deg, dst_ap.ref_lat_deg, dst_ap.ref_lon_deg
        )
        if route_dist_m > 20000.0:
            local_centers.append(
                (f"local_{dst_ap.icao.lower()}", dst_ap.ref_lat_deg, dst_ap.ref_lon_deg)
            )
        if route_dist_m > 65000.0:
            # Place a high-relief pass patch around the highest terrain point along the route
            mid_lat = 0.5 * (dep_ap.ref_lat_deg + dst_ap.ref_lat_deg)
            mid_lon = 0.5 * (dep_ap.ref_lon_deg + dst_ap.ref_lon_deg)
            best_z = -1e9
            for k in range(2, 19):
                frac = k / 20.0
                la = dep_ap.ref_lat_deg + frac * (dst_ap.ref_lat_deg - dep_ap.ref_lat_deg)
                lo = dep_ap.ref_lon_deg + frac * (dst_ap.ref_lon_deg - dep_ap.ref_lon_deg)
                z = tg.elevation_ft(la, lo)
                if z > best_z:
                    best_z = z
                    mid_lat, mid_lon = la, lo
            local_centers.append(("local_pass", mid_lat, mid_lon))

        half_dlat = 0.14
        half_dlon = 0.16
        for pid, clat, clon in local_centers:
            patches.append(
                _sample_terrain_patch(
                    tg,
                    patch_id=pid,
                    lod="local",
                    lat_min=clat - half_dlat,
                    lat_max=clat + half_dlat,
                    lon_min=clon - half_dlon,
                    lon_max=clon + half_dlon,
                    n_lat=88,
                    n_lon=88,
                )
            )

        terrain_payload = {
            "emergency_fields": [ef.to_dict() for ef in tg.emergency_fields],
            "patches": patches,
        }

    airports_payload = [ap.to_dict() for ap in world.airports.values()]
    obstacles_payload = [obs.to_dict() for obs in world.obstacles.obstacles]
    waypoints = [
        {
            "name": wp.name,
            "lat_deg": round(wp.lat_deg, 6),
            "lon_deg": round(wp.lon_deg, 6),
            "alt_msl_ft": round(wp.target_alt_msl_ft, 1),
        }
        for wp in flight_plan.waypoints
    ]

    return {
        "scenario_id": scenario_id,
        "origin": {
            "icao": ref_ap.icao,
            "lat_deg": ref_lat,
            "lon_deg": ref_lon,
            "elevation_ft": ref_ap.elevation_ft,
        },
        "airports": airports_payload,
        "terrain": terrain_payload,
        "obstacles": obstacles_payload,
        "airspace": world.airspace.to_list(),
        "tracon_sectors": world.tracon.to_list(),
        "procedure": procedure.to_dict() if procedure is not None else None,
        "flight_plan": {
            "departure_icao": flight_plan.departure.icao,
            "destination_icao": flight_plan.destination.icao,
            "departure_runway_id": flight_plan.departure_runway_id,
            "destination_runway_id": flight_plan.destination_runway_id,
            "cruise_alt_msl_ft": round(flight_plan.cruise_alt_msl_ft, 1),
            "waypoints": waypoints,
        },
    }


def _copy_actuators(src: CockpitActuatorBus) -> CockpitActuatorBus:
    return copy.copy(src)


class SimulationSession:
    """Live 60 Hz simulation controller backing the FastAPI WebSocket & REST API."""

    def __init__(self, initial_scenario: str = "airborne_bay_cruise") -> None:
        self._lock = threading.RLock()
        self.scenario_id: str = initial_scenario
        self.control_mode: str = "AUTONOMOUS"  # "AUTONOMOUS" or "MANUAL"
        self.time_warp: float = 1.0
        self.paused: bool = False
        self.server_events: list[str] = []
        self._chaos_fog_active: bool = False
        self._chaos_microburst_active: bool = False
        self._chaos_crosswind_gale_active: bool = False
        self._timed_trigger_fired: bool = False
        self._base_wind: WindModel = WindModel.calm()
        self._world_cache: dict[str, Any] | None = None

        self.world: WorldModel
        self.atc: AtcEngine
        self.sim: C172PSimulation
        self.pilot: GateToGatePilot
        self.examiner: CheckrideExaminer
        self.manual_actuators: CockpitActuatorBus = CockpitActuatorBus.cold_and_dark()

        self.load_scenario(initial_scenario)

    def list_scenarios(self) -> list[dict[str, Any]]:
        return [
            {
                "id": s.id,
                "name": s.name,
                "description": s.description,
                "category": s.category,
                "departure_icao": s.departure_icao,
                "destination_icao": s.destination_icao,
                "departure_runway": s.departure_runway,
                "destination_runway": s.destination_runway,
                "start_airborne": s.start_airborne,
                "crosswind_kt": s.crosswind_kt,
            }
            for s in SCENARIOS.values()
        ]

    def load_scenario(self, scenario_id: str) -> dict[str, Any]:
        """Reset world, physics, pilot executive, ATC, and examiner for `scenario_id`."""
        if scenario_id not in SCENARIOS:
            raise ValueError(f"Unknown scenario_id: {scenario_id}")
        spec = SCENARIOS[scenario_id]

        with self._lock:
            self.scenario_id = spec.id
            self.control_mode = "AUTONOMOUS"
            self.paused = False
            self.server_events.clear()
            self._chaos_fog_active = False
            self._chaos_microburst_active = False
            self._chaos_crosswind_gale_active = False
            self._timed_trigger_fired = False

            base_world = WorldModel.norcal(spec.departure_icao)
            dep_ap = base_world.airports[spec.departure_icao]
            dst_ap = base_world.airports[spec.destination_icao]
            _, dep_thr, _ = dep_ap.get_runway_by_end(spec.departure_runway)
            _, dst_thr, _ = dst_ap.get_runway_by_end(spec.destination_runway)

            if spec.wind_from_true_deg is not None and spec.wind_speed_kt > 0.1:
                wind = WindModel(
                    wind_from_true_deg=spec.wind_from_true_deg,
                    speed_kt=spec.wind_speed_kt,
                    gust_kt=spec.gust_kt,
                    seed=spec.seed,
                )
            elif spec.crosswind_kt > 0.1:
                wind = WindModel.crosswind_for_runway(
                    dep_thr.heading_true_deg,
                    crosswind_kt=spec.crosswind_kt,
                    gust_kt=spec.gust_kt,
                    from_right=True,
                    headwind_kt=2.0,
                    seed=spec.seed,
                )
            else:
                wind = WindModel.calm()
            self._base_wind = wind

            weather_cells: list[WeatherCell] = []
            if spec.weather_profile == "kmry_imc":
                weather_cells.append(
                    WeatherCell(
                        name="MontereyMarineLayer",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=20.0,
                        wind=wind,
                        oat_sl_c=spec.oat_c,
                        dewpoint_sl_c=spec.oat_c - 0.5,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 350.0,
                        cloud_top_msl_ft=4500.0,
                        visibility_sm=1.2,
                    )
                )
            elif spec.weather_profile == "khaf_coastal_fog":
                weather_cells.append(
                    WeatherCell(
                        name="CoastalMarineFogKHAF",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=8.0,
                        oat_sl_c=12.0,
                        dewpoint_sl_c=11.8,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 200.0,
                        cloud_top_msl_ft=2500.0,
                        visibility_sm=0.5,
                    )
                )
            elif spec.weather_profile == "kpao_final_microburst":
                rwy_mb, thr_mb, _ = dst_ap.get_runway_by_end(spec.destination_runway)
                e_mb, n_mb = rwy_mb.enu_from_local(
                    spec.destination_runway,
                    -950.0,
                    0.0,
                    dst_ap.ref_lat_deg,
                    dst_ap.ref_lon_deg,
                )
                lat_mb, lon_mb = dst_ap.enu_to_latlon(e_mb, n_mb)
                weather_cells.append(
                    WeatherCell(
                        name="FinalMicroburstKPAO",
                        center_lat_deg=lat_mb,
                        center_lon_deg=lon_mb,
                        radius_nm=0.75,
                        wind=WindModel(
                            wind_from_true_deg=(thr_mb.heading_true_deg + 180.0) % 360.0,
                            speed_kt=15.0,
                            gust_kt=6.0,
                            seed=spec.seed,
                        ),
                        oat_sl_c=spec.oat_c,
                        dewpoint_sl_c=spec.oat_c - 1.5,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 1200.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 5000.0,
                        visibility_sm=3.0,
                        turbulence_intensity=0.70,
                        precipitation=True,
                        downdraft_fpm=1050.0,
                    )
                )
            elif spec.weather_profile == "ktvl_mountain_imc":
                weather_cells.append(
                    WeatherCell(
                        name="TahoeMountainImc",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=18.0,
                        wind=wind,
                        oat_sl_c=spec.oat_c + 12.0,
                        dewpoint_sl_c=spec.oat_c + 11.2,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 460.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 4200.0,
                        visibility_sm=1.6,
                    )
                )
            elif spec.weather_profile == "kccr_vor_imc":
                weather_cells.append(
                    WeatherCell(
                        name="ConcordStratusImc",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=18.0,
                        wind=wind,
                        oat_sl_c=spec.oat_c,
                        dewpoint_sl_c=spec.oat_c - 0.6,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 680.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 3800.0,
                        visibility_sm=1.8,
                    )
                )
            elif spec.weather_profile == "khaf_below_minimums_fog":
                weather_cells.append(
                    WeatherCell(
                        name="HalfMoonBayDenseFog",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=14.0,
                        wind=wind,
                        oat_sl_c=12.0,
                        dewpoint_sl_c=11.9,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 100.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 2800.0,
                        visibility_sm=0.25,
                    )
                )
            elif spec.weather_profile == "sierra_freezing_imc_icing":
                # Supercooled stratus deck over Sierra foothills (5,200-9,500 ft MSL, OAT ~ -5C at 7,500 ft)
                # Warm Sacramento Valley air below 4,500 ft MSL (+2 to +9.5C) melts accreted wing ice.
                weather_cells.append(
                    WeatherCell(
                        name="SierraFreezingStratusIcing",
                        center_lat_deg=dep_ap.ref_lat_deg,
                        center_lon_deg=dep_ap.ref_lon_deg,
                        radius_nm=24.0,
                        wind=wind,
                        oat_sl_c=spec.oat_c,
                        dewpoint_sl_c=spec.oat_c - 0.4,
                        cloud_base_msl_ft=5200.0,
                        cloud_top_msl_ft=9600.0,
                        visibility_sm=1.4,
                        precipitation=True,
                    )
                )
            elif spec.force_ils_approach or spec.weather_profile == "san_jose_imc":
                weather_cells.append(
                    WeatherCell(
                        name="SanJoseMarineLayer",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=22.0,
                        wind=wind,
                        oat_sl_c=spec.oat_c,
                        dewpoint_sl_c=spec.oat_c - 0.5,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 450.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 3400.0,
                        visibility_sm=1.5,
                    )
                )

            self.world = WorldModel.norcal(
                primary_icao=spec.departure_icao,
                wind=wind,
                weather_cells=weather_cells,
                oat_c=spec.oat_c,
                dewpoint_c=min(spec.oat_c - 3.0, 9.0),
                turbulence_intensity=spec.turbulence_intensity,
                surface_wet=spec.wet_runway,
                seed=spec.seed,
            )

            traffic = TrafficManager()
            if spec.spawn_pattern_traffic:
                pat_stage = "CROSSWIND" if (spec.start_airborne and dep_ap.icao == dst_ap.icao) else "DOWNWIND"
                pat_along = 0.0 if pat_stage == "CROSSWIND" else 400.0
                traffic.add(
                    TrafficAircraft.on_pattern(
                        icao_hex="A17201",
                        callsign="N482SP",
                        airport=dst_ap,
                        runway_end_id=spec.destination_runway,
                        stage=pat_stage,
                        along_m=pat_along,
                        touch_and_go=True,
                    )
                )
                if dep_ap.icao != dst_ap.icao:
                    traffic.add(
                        TrafficAircraft.on_pattern(
                            icao_hex="A17202",
                            callsign="N731CA",
                            airport=dep_ap,
                            runway_end_id=spec.departure_runway,
                            stage="CROSSWIND",
                            touch_and_go=True,
                        )
                    )

            init_faults = FaultConfig(**spec.initial_faults) if spec.initial_faults else FaultConfig()
            wb_cfg = (
                WeightAndBalanceConfig(**spec.weight_balance)
                if spec.weight_balance
                else WeightAndBalanceConfig()
            )
            wind_to_rad = math.radians((wind.wind_from_true_deg + 180.0) % 360.0)
            wind_spd_mps = wind.speed_kt * 0.514444
            wind_east_mps = wind_spd_mps * math.sin(wind_to_rad)
            wind_north_mps = wind_spd_mps * math.cos(wind_to_rad)

            init_fuel_l = (
                spec.initial_fuel_left_gal
                if spec.initial_fuel_left_gal is not None
                else (18.0 if spec.start_airborne else 20.0)
            )
            init_fuel_r = (
                spec.initial_fuel_right_gal
                if spec.initial_fuel_right_gal is not None
                else (18.0 if spec.start_airborne else 20.0)
            )

            if spec.traffic_profile == "far91113_gauntlet_klvk_kmod":
                # Sequential non-cooperative head-on intruder + right-crossing intruder along KLVK -> KMOD (east of R-2531)
                traffic.add(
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
                    )
                )
                traffic.add(
                    TrafficAircraft.enroute(
                        icao_hex="A11002",
                        callsign="N913CR",
                        waypoints=[
                            (37.5080, -121.2900, 3500.0),
                            (37.8200, -121.2900, 3500.0),
                        ],
                        speed_kt=95.0,
                        cooperative_far91113=False,
                    )
                )
            elif spec.traffic_profile == "ksjc_ground_queue_and_alpha_busy":
                # Busy Alpha traffic + lead aircraft queued on A1 ahead of HOLD_30L -> departs runway cleanly
                alpha_route = dep_ap.route_a_star("A_END", "A_RAMP_S", allow_runway=False)
                traffic.add(
                    TrafficAircraft.on_ground_taxi(
                        icao_hex="A11010",
                        callsign="N412AL",
                        airport=dep_ap,
                        route_nodes=alpha_route,
                        speed_kt=5.0,
                        hold_at_index=1,
                        hold_duration_s=160.0,
                    )
                )
                lead_route = dep_ap.route_a_star("D_2", f"HOLD_{spec.departure_runway}", allow_runway=False)
                traffic.add(
                    TrafficAircraft.on_ground_taxi(
                        icao_hex="A11011",
                        callsign="N618LD",
                        airport=dep_ap,
                        route_nodes=lead_route,
                        speed_kt=3.4,
                        hold_at_index=len(lead_route) - 2,
                        hold_duration_s=45.0,
                        depart_runway_id=spec.departure_runway,
                    )
                )
            elif spec.traffic_profile == "coastal_overtake_ksql_khaf":
                # Slower 68 kt coastal traffic directly ahead along KSQL -> KHAF for FAR 91.113(f) right overtake
                traffic.add(
                    TrafficAircraft.enroute(
                        icao_hex="A11020",
                        callsign="N680SL",
                        waypoints=[
                            (37.5128, -122.3050, 3000.0),
                            (37.5140, -122.5800, 3000.0),
                        ],
                        speed_kt=68.0,
                        cooperative_far91113=False,
                    )
                )

            self.atc = AtcEngine(
                world=self.world,
                traffic=traffic,
                player_callsign="N172LS",
                deny_bravo_transition=spec.deny_bravo_transition,
                hold_next_arrival_circuits=spec.hold_at_iaf_circuits,
                assigned_departure_taxiways=spec.assigned_departure_taxiways,
                assigned_arrival_taxiways=spec.assigned_arrival_taxiways,
                radar_vectors_arrival=spec.radar_vectors_arrival,
                destination_icao=spec.destination_icao,
                destination_runway_id=spec.destination_runway,
            )
            self.sim = C172PSimulation(
                world=self.world,
                parking_node_id="PARK_1",
                faults=init_faults,
                seed=spec.seed,
                noise_scale=1.0,
                fuel_left_gal=init_fuel_l,
                fuel_right_gal=init_fuel_r,
                weight_balance=wb_cfg,
                atc=self.atc,
            )
            self.pilot = GateToGatePilot(
                airport=dep_ap,
                destination_airport=dst_ap,
                runway_end_id=spec.departure_runway,
                destination_runway_id=spec.destination_runway,
                parking_node_id="PARK_1",
                destination_parking_id="PARK_1",
                cruise_alt_msl_ft=spec.cruise_alt_msl_ft,
                terrain=self.world.terrain,
                obstacles=self.world.obstacles,
                airspace=self.world.airspace,
                procedures=self.world.procedures,
                approach_procedure_id=spec.approach_procedure_id,
                avoid_class_b=spec.avoid_class_b,
                pattern_entry_mode=spec.pattern_entry_mode,
                hold_at_iaf_circuits=spec.hold_at_iaf_circuits,
                use_atc=True,
                callsign="N172LS",
                airports_catalog=self.world.airports,
                enable_emergencies=True,
                start_airborne=spec.start_airborne,
                force_ils_approach=spec.force_ils_approach,
                stop_after_diversion_landing=True,
                weight_balance=wb_cfg,
                initial_fuel_left_gal=init_fuel_l,
                initial_fuel_right_gal=init_fuel_r,
                field_ops_mode=spec.field_ops_mode,
                wet_runway=spec.wet_runway,
                wind_east_mps=wind_east_mps,
                wind_north_mps=wind_north_mps,
                mission_timeout_s=3000.0,
            )

            if spec.start_airborne:
                init_pitch = 1.0
                init_roll = 0.0
                init_flaps = 0.0
                init_throttle = 0.68

                if spec.airborne_preset:
                    preset = spec.airborne_preset
                    if "airport" in preset and "runway" in preset:
                        p_ap = self.world.airports[str(preset["airport"])]
                        p_rwy_id = str(preset["runway"])
                        p_rwy, p_thr, _ = p_ap.get_runway_by_end(p_rwy_id)
                        e0, n0 = p_rwy.enu_from_local(
                            p_rwy_id,
                            float(preset.get("along_m", -5000.0)),
                            float(preset.get("cross_m", 0.0)),
                            p_ap.ref_lat_deg,
                            p_ap.ref_lon_deg,
                        )
                        init_lat, init_lon = p_ap.enu_to_latlon(e0, n0)
                        init_hdg = float(preset.get("heading_true_deg", p_thr.heading_true_deg))
                    else:
                        init_lat = float(preset.get("lat_deg", dep_ap.ref_lat_deg))
                        init_lon = float(preset.get("lon_deg", dep_ap.ref_lon_deg))
                        init_hdg = float(preset.get("heading_true_deg", 250.0))
                    init_alt = float(preset.get("alt_msl_ft", spec.cruise_alt_msl_ft or 3500.0))
                    init_ias = float(preset.get("ias_kt", 88.0))
                    init_pitch = float(preset.get("pitch_deg", 1.0))
                    init_roll = float(preset.get("roll_deg", 0.0))
                    init_flaps = float(preset.get("flaps_deg", 0.0))
                    init_throttle = float(preset.get("throttle", 0.68))
                elif spec.force_ils_approach:
                    # Position ~9.5 nm out on ILS extended centerline
                    rwy, _, _ = dst_ap.get_runway_by_end(spec.destination_runway)
                    e0, n0 = rwy.enu_from_local(
                        spec.destination_runway,
                        -15500.0,
                        450.0,
                        dst_ap.ref_lat_deg,
                        dst_ap.ref_lon_deg,
                    )
                    init_lat, init_lon = dst_ap.enu_to_latlon(e0, n0)
                    init_alt = spec.cruise_alt_msl_ft or (dst_thr.elevation_ft + 2400.0)
                    init_hdg = dst_thr.heading_true_deg
                    init_ias = 88.0
                elif dep_ap.icao == dst_ap.icao:
                    # Position on left downwind for destination runway
                    rwy, _, _ = dst_ap.get_runway_by_end(spec.destination_runway)
                    e0, n0 = rwy.enu_from_local(
                        spec.destination_runway,
                        250.0,
                        -1150.0,
                        dst_ap.ref_lat_deg,
                        dst_ap.ref_lon_deg,
                    )
                    init_lat, init_lon = dst_ap.enu_to_latlon(e0, n0)
                    init_alt = spec.cruise_alt_msl_ft or (dst_ap.elevation_ft + 1000.0)
                    init_hdg = (dst_thr.heading_true_deg + 180.0) % 360.0
                    init_ias = 86.0
                else:
                    # Bay Area cruise KPAO -> KHAF: ~2.5 nm west of KPAO heading toward KHAF
                    init_lat = dep_ap.ref_lat_deg - 0.004
                    init_lon = dep_ap.ref_lon_deg - 0.032
                    init_alt = spec.cruise_alt_msl_ft or 3500.0
                    init_hdg = 250.0
                    init_ias = 92.0

                self.sim.reset_airborne(
                    lat_deg=init_lat,
                    lon_deg=init_lon,
                    alt_msl_ft=init_alt,
                    ias_kt=init_ias,
                    heading_true_deg=init_hdg,
                    pitch_deg=init_pitch,
                    roll_deg=init_roll,
                    flaps_deg=init_flaps,
                    throttle=init_throttle,
                    seed=spec.seed,
                    fuel_left_gal=init_fuel_l,
                    fuel_right_gal=init_fuel_r,
                    weight_balance=wb_cfg,
                )
                # Prime estimator + glide ring for immediate crisp 3D display on frame 0
                self.pilot.step_manual_shadow(self.sim.sensors, _copy_actuators(self.sim.actuators), self.sim.pilot_dt)

            self.manual_actuators = _copy_actuators(self.sim.actuators)
            ignore_stall_s = (
                float(spec.airborne_preset.get("ignore_initial_stall_s", 0.0))
                if spec.airborne_preset
                else 0.0
            )
            self.examiner = CheckrideExaminer(
                airport=dep_ap,
                target_runway_id=spec.departure_runway,
                parking_node_id="PARK_1",
                cruise_alt_msl_ft=self.pilot.flight_plan.cruise_alt_msl_ft,
                cruise_ias_kt=self.pilot.bb.cruise_ias_kt,
                require_gate_to_gate=not spec.start_airborne,
                destination_airport=dst_ap,
                destination_runway_id=spec.destination_runway,
                destination_parking_id="PARK_1",
                terrain=self.world.terrain,
                obstacles=self.world.obstacles,
                emergency_mode=spec.emergency_mode,
                ignore_initial_stall_s=ignore_stall_s,
                alternate_airports=self.world.airports,
                airspace=self.world.airspace,
                atc=self.atc,
                enforce_airspace=spec.enforce_airspace,
                allow_fuel_imbalance=spec.allow_fuel_imbalance,
            )
            self.examiner.update(self.sim.truth, self.sim.actuators, 0.0, pilot_phase=self.pilot.bb.phase)
            self._world_cache = None
            self.server_events.append(f"SCENARIO_LOADED_{spec.id.upper()}")
            return {"status": "ok", "scenario_id": spec.id}

    def set_time_warp(self, factor: float) -> float:
        with self._lock:
            self.time_warp = max(0.25, min(20.0, float(factor)))
            return self.time_warp

    def set_paused(self, paused: bool) -> bool:
        with self._lock:
            self.paused = bool(paused)
            return self.paused

    def set_control_mode(self, mode: str) -> dict[str, Any]:
        mode_u = mode.strip().upper()
        if mode_u not in ("AUTONOMOUS", "MANUAL"):
            raise ValueError(f"Unsupported control mode: {mode}")
        with self._lock:
            prev = self.control_mode
            if mode_u == "MANUAL":
                if prev != "MANUAL":
                    self.manual_actuators = _copy_actuators(self.sim.actuators)
                    self.control_mode = "MANUAL"
                    self.server_events.append("MANUAL_TAKEOVER_ENGAGED")
                return {"control_mode": self.control_mode, "ua_recovery_armed": False}

            # Transition to AUTONOMOUS ("Engage LeftSeat")
            ua_armed = False
            if prev == "MANUAL":
                ua_armed = self.pilot.engage_from_manual(
                    self.sim.sensors,
                    _copy_actuators(self.manual_actuators),
                )
                self.control_mode = "AUTONOMOUS"
                self.server_events.append(
                    "ENGAGE_LEFTSEAT_UA_RECOVERY" if ua_armed else "ENGAGE_LEFTSEAT_RESUMED"
                )
            else:
                self.control_mode = "AUTONOMOUS"
            return {"control_mode": self.control_mode, "ua_recovery_armed": ua_armed}

    def apply_manual_input(self, payload: dict[str, Any]) -> dict[str, Any]:
        """Update manual yoke/throttle/flaps/switches; optionally auto-switch to MANUAL."""
        with self._lock:
            if payload.get("takeover") and self.control_mode != "MANUAL":
                self.manual_actuators = _copy_actuators(self.sim.actuators)
                self.control_mode = "MANUAL"
                self.server_events.append("MANUAL_TAKEOVER_ENGAGED")

            act = self.manual_actuators
            float_fields = (
                "aileron",
                "elevator",
                "rudder",
                "elevator_trim",
                "left_brake",
                "right_brake",
                "throttle",
                "mixture",
                "kollsman_inhg",
                "com_freq_mhz",
                "nav_freq_mhz",
                "obs_deg",
            )
            for key in float_fields:
                if key in payload and payload[key] is not None:
                    setattr(act, key, float(payload[key]))

            bool_fields = (
                "parking_brake",
                "carb_heat",
                "primer_locked",
                "master_bat",
                "master_alt",
                "avionics_master",
                "pitot_heat",
                "beacon_light",
                "nav_lights",
                "strobe_lights",
                "taxi_light",
                "landing_light",
            )
            for key in bool_fields:
                if key in payload and payload[key] is not None:
                    setattr(act, key, bool(payload[key]))

            if "flaps_detent_deg" in payload and payload["flaps_detent_deg"] is not None:
                act.flaps_detent_deg = int(payload["flaps_detent_deg"])

            if "squawk_code" in payload and payload["squawk_code"] is not None:
                act.squawk_code = int(payload["squawk_code"])

            if "primer_stroke" in payload and payload["primer_stroke"]:
                act.primer_locked = False
                act.primer_stroke_count += 1

            if "fuel_selector" in payload and payload["fuel_selector"] is not None:
                act.fuel_selector = FuelSelector(str(payload["fuel_selector"]).upper())

            if "magneto_switch" in payload and payload["magneto_switch"] is not None:
                act.magneto_switch = MagnetoPosition(str(payload["magneto_switch"]).upper())

            act.clamp_inplace()
            return {"control_mode": self.control_mode, "applied": True}

    def inject_chaos(self, chaos_type: str) -> dict[str, Any]:
        """Execute a one-click Chaos Injector trigger on the live simulator."""
        key = chaos_type.strip().lower()
        with self._lock:
            f = self.sim.faults
            if key == "carb_ice":
                f.force_carb_icing_rate = 0.04
                self.sim.engine.carb_ice_fraction = max(self.sim.engine.carb_ice_fraction, 0.48)
                self.server_events.append("CHAOS_INJECTED_CARB_ICE")
            elif key == "block_pitot":
                f.pitot_blocked = True
                self.server_events.append("CHAOS_INJECTED_PITOT_BLOCKED")
            elif key == "fail_vacuum":
                f.vacuum_pump_failed = True
                self.server_events.append("CHAOS_INJECTED_VACUUM_FAILURE")
            elif key == "fail_alternator":
                f.alternator_failed = True
                self.server_events.append("CHAOS_INJECTED_ALTERNATOR_FAILURE")
            elif key == "kill_engine":
                f.engine_seized = True
                self.examiner.emergency_mode = True
                self.server_events.append("CHAOS_INJECTED_ENGINE_FAILURE")
            elif key == "coastal_fog":
                dst_icao = self.pilot.bb.destination_icao
                dst_ap = self.world.airports.get(dst_icao, self.world.airport)
                # Remove any prior chaos fog cell so repeated clicks refresh cleanly
                self.world.weather_cells = [
                    c for c in self.world.weather_cells if c.name != "ChaosCoastalFog"
                ]
                self.world.weather_cells.append(
                    WeatherCell(
                        name="ChaosCoastalFog",
                        center_lat_deg=dst_ap.ref_lat_deg,
                        center_lon_deg=dst_ap.ref_lon_deg,
                        radius_nm=20.0,
                        wind=WindModel(wind_from_true_deg=290.0, speed_kt=8.0, gust_kt=2.0, seed=77),
                        oat_sl_c=12.0,
                        dewpoint_sl_c=11.8,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 200.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 2600.0,
                        visibility_sm=0.5,
                        precipitation=False,
                    )
                )
                self.sim._metar_cached = None
                self.sim._metar_cache_t = -10.0
                self._chaos_fog_active = True
                self.examiner.emergency_mode = True
                self.server_events.append(f"CHAOS_INJECTED_200FT_COASTAL_FOG_{dst_ap.icao}")
            elif key == "runway_incursion":
                dst_icao = self.pilot.bb.diversion_airport_icao or self.pilot.bb.destination_icao
                dst_rwy = self.pilot.bb.diversion_runway_id or self.pilot.bb.destination_runway_id
                dst_ap = self.world.airports.get(dst_icao, self.world.airport)
                try:
                    dst_ap.get_runway_by_end(dst_rwy)
                except KeyError:
                    dst_rwy = next(iter(dst_ap.runways.values())).end_a.id
                # Remove any prior runway intruder so repeated clicks refresh cleanly without duplicate ICAO keys
                self.atc.traffic.aircraft = [
                    ac
                    for ac in self.atc.traffic.aircraft
                    if ac.stage != "RUNWAY_INCURSION" and ac.icao_hex != "A99999"
                ]
                intruder = TrafficAircraft.runway_intruder(
                    icao_hex="A99999",
                    callsign="N911RW",
                    airport=dst_ap,
                    runway_end_id=dst_rwy,
                    along_m=140.0,
                    hold_duration_s=35.0,
                )
                self.atc.traffic.add(intruder)
                self.server_events.append(f"CHAOS_INJECTED_RUNWAY_INCURSION_{dst_ap.icao}_RWY{dst_rwy}")
            elif key == "block_static":
                f.static_port_blocked = True
                self.server_events.append("CHAOS_INJECTED_STATIC_PORT_BLOCKED")
            elif key == "fail_oil_pump":
                f.oil_pump_failed = True
                self.examiner.emergency_mode = True
                self.server_events.append("CHAOS_INJECTED_OIL_PUMP_FAILED")
            elif key == "jam_flaps":
                f.flaps_inoperable = True
                self.examiner.emergency_mode = True
                self.server_events.append("CHAOS_INJECTED_FLAPS_INOPERABLE")
            elif key == "microburst":
                dst_icao = self.pilot.bb.diversion_airport_icao or self.pilot.bb.destination_icao
                dst_rwy = self.pilot.bb.diversion_runway_id or self.pilot.bb.destination_runway_id
                dst_ap = self.world.airports.get(dst_icao, self.world.airport)
                try:
                    _, dst_thr, _ = dst_ap.get_runway_by_end(dst_rwy)
                except KeyError:
                    first_rwy = next(iter(dst_ap.runways.values()))
                    dst_thr = first_rwy.end_a
                d_to_dst = distance_m(
                    self.sim.truth.lat_deg,
                    self.sim.truth.lon_deg,
                    dst_thr.lat_deg,
                    dst_thr.lon_deg,
                )
                if d_to_dst <= 5500.0:
                    mb_lat, mb_lon = dst_thr.lat_deg, dst_thr.lon_deg
                    mb_radius_nm = 3.5
                else:
                    mb_lat, mb_lon = self.sim.truth.lat_deg, self.sim.truth.lon_deg
                    mb_radius_nm = 3.0
                self.world.weather_cells = [
                    c for c in self.world.weather_cells if c.name != "ChaosMicroburst"
                ]
                self.world.weather_cells.append(
                    WeatherCell(
                        name="ChaosMicroburst",
                        center_lat_deg=mb_lat,
                        center_lon_deg=mb_lon,
                        radius_nm=mb_radius_nm,
                        wind=WindModel(
                            wind_from_true_deg=(dst_thr.heading_true_deg + 180.0) % 360.0,
                            speed_kt=14.0,
                            gust_kt=6.0,
                            seed=88,
                        ),
                        oat_sl_c=18.0,
                        dewpoint_sl_c=15.0,
                        cloud_base_msl_ft=dst_ap.elevation_ft + 1200.0,
                        cloud_top_msl_ft=dst_ap.elevation_ft + 5200.0,
                        visibility_sm=3.0,
                        turbulence_intensity=0.75,
                        precipitation=True,
                        downdraft_fpm=1050.0,
                    )
                )
                self.sim._metar_cached = None
                self.sim._metar_cache_t = -10.0
                self._chaos_microburst_active = True
                self.examiner.emergency_mode = True
                self.server_events.append(f"CHAOS_INJECTED_MICROBURST_{dst_ap.icao}")
            elif key == "crosswind_gale":
                dst_icao = self.pilot.bb.diversion_airport_icao or self.pilot.bb.destination_icao
                dst_rwy = self.pilot.bb.diversion_runway_id or self.pilot.bb.destination_runway_id
                dst_ap = self.world.airports.get(dst_icao, self.world.airport)
                try:
                    _, dst_thr, _ = dst_ap.get_runway_by_end(dst_rwy)
                except KeyError:
                    first_rwy = next(iter(dst_ap.runways.values()))
                    dst_rwy = first_rwy.end_a.id
                    dst_thr = first_rwy.end_a
                self.world.wind = WindModel.crosswind_for_runway(
                    dst_thr.heading_true_deg,
                    crosswind_kt=22.0,
                    gust_kt=5.0,
                    from_right=True,
                    headwind_kt=2.0,
                    seed=99,
                )
                self.sim._metar_cached = None
                self.sim._metar_cache_t = -10.0
                self._chaos_crosswind_gale_active = True
                self.examiner.emergency_mode = True
                self.server_events.append(f"CHAOS_INJECTED_CROSSWIND_GALE_{dst_ap.icao}_RWY{dst_rwy}")
            elif key == "fail_gps":
                f.gps_failed = True
                self.server_events.append("CHAOS_INJECTED_GPS_FAILED")
            elif key == "degrade_waas":
                f.waas_lpv_degraded = True
                self.server_events.append("CHAOS_INJECTED_WAAS_LPV_DEGRADED")
            elif key == "deny_bravo":
                self.atc.deny_bravo_transition = True
                self.atc.bravo_cleared_icaos.discard("KSFO")
                self.pilot.radio.state.bravo_denied_icaos.add("KSFO")
                self.pilot.radio.state.bravo_cleared_icaos.discard("KSFO")
                self.server_events.append("CHAOS_INJECTED_DENY_BRAVO_TRANSITION")
            elif key == "airframe_ice":
                f.force_airframe_icing_rate = 0.0015
                self.sim.airframe_ice_fraction = max(self.sim.airframe_ice_fraction, 0.20)
                alt_k = self.sim.truth.alt_msl_ft / 1000.0
                # Ensure freezing cloud cell at aircraft altitude while warm air (+2.5..+6 C) exists ~1,500 ft lower
                sl_oat = max(6.5, alt_k * 1.98 - 2.5)
                self.world.weather_cells = [
                    c for c in self.world.weather_cells if c.name != "ChaosFreezingCloud"
                ]
                self.world.weather_cells.append(
                    WeatherCell(
                        name="ChaosFreezingCloud",
                        center_lat_deg=self.sim.truth.lat_deg,
                        center_lon_deg=self.sim.truth.lon_deg,
                        radius_nm=18.0,
                        wind=self.world.wind,
                        oat_sl_c=sl_oat,
                        dewpoint_sl_c=sl_oat - 0.3,
                        cloud_base_msl_ft=max(1200.0, self.sim.truth.alt_msl_ft - 1200.0),
                        cloud_top_msl_ft=self.sim.truth.alt_msl_ft + 3000.0,
                        visibility_sm=1.5,
                        precipitation=True,
                    )
                )
                self.sim._metar_cached = None
                self.sim._metar_cache_t = -10.0
                self.examiner.emergency_mode = True
                self.server_events.append("CHAOS_INJECTED_AIRFRAME_ICE")
            elif key == "fuel_leak_left":
                f.fuel_leak_side = "LEFT"
                f.fuel_leak_rate_gph = 18.0
                self.examiner.allow_fuel_imbalance = True
                self.server_events.append("CHAOS_INJECTED_FUEL_LEAK_LEFT")
            elif key == "wet_runway":
                f.force_wet_runway = True
                self.world.surface_wet = True
                self.pilot.bb.wet_runway_active = True
                self.server_events.append("CHAOS_INJECTED_WET_RUNWAY")
            elif key == "enroute_traffic_conflict":
                t = self.sim.truth
                hdg = t.track_true_deg if t.groundspeed_kt >= 15.0 else t.heading_true_deg
                ue, un = heading_to_unit_en(hdg)
                spawn_m = 2.8 * M_PER_NM
                i_lat, i_lon = enu_to_latlon(spawn_m * ue, spawn_m * un, t.lat_deg, t.lon_deg)
                end_lat, end_lon = enu_to_latlon(-2.5 * M_PER_NM * ue, -2.5 * M_PER_NM * un, t.lat_deg, t.lon_deg)
                alt_ft = max(1500.0, t.alt_msl_ft)
                self.atc.traffic.aircraft = [
                    ac for ac in self.atc.traffic.aircraft if ac.icao_hex != "A88888"
                ]
                self.atc.traffic.add(
                    TrafficAircraft.enroute(
                        icao_hex="A88888",
                        callsign="N888TR",
                        waypoints=[(i_lat, i_lon, alt_ft), (end_lat, end_lon, alt_ft)],
                        speed_kt=105.0,
                        cooperative_far91113=False,
                    )
                )
                self.server_events.append("CHAOS_INJECTED_ENROUTE_TRAFFIC_CONFLICT")
            elif key == "atc_radar_vector":
                self.atc.issue_custom_vector(
                    sim_time_s=self.sim.truth.sim_time_s,
                    truth=self.sim.truth,
                    heading_delta_deg=35.0,
                    duration_s=45.0,
                    freq_mhz=self.sim.actuators.com_freq_mhz,
                )
                self.server_events.append("CHAOS_INJECTED_ATC_RADAR_VECTOR")
            elif key == "ground_taxi_conflict":
                near_ap = self.world.nearest_airport(self.sim.truth.lat_deg, self.sim.truth.lon_deg)
                self.atc.traffic.aircraft = [
                    ac for ac in self.atc.traffic.aircraft if ac.icao_hex != "A77777"
                ]
                try:
                    blk_route = near_ap.route_a_star("A_1_N", "A_RAMP_N", allow_runway=False)
                except Exception:
                    blk_route = [near_ap.nodes[nid] for nid in list(near_ap.nodes.keys())[:2]]
                self.atc.traffic.add(
                    TrafficAircraft.on_ground_taxi(
                        icao_hex="A77777",
                        callsign="N777TX",
                        airport=near_ap,
                        route_nodes=blk_route,
                        speed_kt=4.5,
                        yield_to_others=True,
                    )
                )
                self.server_events.append(f"CHAOS_INJECTED_GROUND_TAXI_CONFLICT_{near_ap.icao}")
            elif key == "clear_faults":
                f.pitot_blocked = False
                f.static_port_blocked = False
                f.vacuum_pump_failed = False
                f.alternator_failed = False
                f.alternator_overvoltage = False
                f.engine_seized = False
                f.oil_pump_failed = False
                f.flaps_inoperable = False
                f.elevator_trim_stuck = False
                f.stuck_elevator_trim_value = None
                f.gps_failed = False
                f.waas_lpv_degraded = False
                f.force_carb_icing_rate = 0.0
                f.force_airframe_icing_rate = 0.0
                f.initial_airframe_ice = 0.0
                f.fuel_leak_side = None
                f.fuel_leak_rate_gph = 0.0
                f.force_wet_runway = False
                self.world.surface_wet = False
                self.pilot.bb.wet_runway_active = False
                self.sim.airframe_ice_fraction = 0.0
                self.atc.deny_bravo_transition = False
                self.pilot.radio.state.bravo_denied_icaos.clear()
                self.sim.engine.carb_ice_fraction = 0.0
                self.world.weather_cells = [
                    c
                    for c in self.world.weather_cells
                    if c.name not in ("ChaosCoastalFog", "ChaosMicroburst", "ChaosFreezingCloud")
                ]
                self.world.wind = self._base_wind
                self.sim._metar_cached = None
                self.sim._metar_cache_t = -10.0
                self._chaos_fog_active = False
                self._chaos_microburst_active = False
                self._chaos_crosswind_gale_active = False
                self.atc.traffic.aircraft = [
                    ac
                    for ac in self.atc.traffic.aircraft
                    if ac.stage != "RUNWAY_INCURSION" and ac.icao_hex not in ("A99999", "A88888", "A77777")
                ]
                if self.atc.radar_vector_stage == "CUSTOM":
                    self.atc.radar_vector_stage = "NONE"
                    self.atc.radar_vector_heading_mag_deg = None
                    self.atc.radar_vector_alt_msl_ft = None
                    self.atc._custom_vector_release_t = None
                self.pilot.radio.state.radar_vector_active = False
                self.pilot.radio.state.vector_heading_mag_deg = None
                self.pilot.radio.state.vector_alt_msl_ft = None
                self.server_events.append("CHAOS_FAULTS_CLEARED")
            else:
                raise ValueError(f"Unknown chaos_type: {chaos_type}")

            return {"status": "ok", "chaos_type": key, "active_faults": self._active_faults_snapshot().model_dump()}

    def _evaluate_timed_trigger(self) -> None:
        spec = SCENARIOS[self.scenario_id]
        trig = spec.timed_trigger
        if not trig or self._timed_trigger_fired:
            return
        t_type = str(trig.get("type", ""))
        val = trig.get("value")
        truth = self.sim.truth
        fired = False
        if t_type == "sim_time_s":
            fired = truth.sim_time_s >= float(val)
        elif t_type == "alt_agl_ft":
            fired = (not truth.weight_on_wheels) and truth.alt_agl_ft >= float(val)
        elif t_type == "phase":
            fired = self.pilot.bb.phase == str(val)
        elif t_type == "dist_to_dest_m":
            dst_icao = self.pilot.bb.diversion_airport_icao or self.pilot.bb.destination_icao
            dst_ap = self.world.airports.get(dst_icao, self.world.airport)
            d_m = distance_m(truth.lat_deg, truth.lon_deg, dst_ap.ref_lat_deg, dst_ap.ref_lon_deg)
            fired = d_m <= float(val)
        elif t_type == "diversion_final_m":
            div_icao = self.pilot.bb.diversion_airport_icao
            if div_icao and div_icao in self.world.airports:
                div_ap = self.world.airports[div_icao]
                d_m = distance_m(truth.lat_deg, truth.lon_deg, div_ap.ref_lat_deg, div_ap.ref_lon_deg)
                fired = d_m <= float(val)

        if fired:
            self._timed_trigger_fired = True
            chaos = trig.get("chaos")
            if chaos:
                self.inject_chaos(str(chaos))
            self.server_events.append(f"TIMED_TRIGGER_{str(chaos or t_type).upper()}")

    def step_once(self, force: bool = False) -> None:
        """Advance simulation by one 60 Hz pilot cycle (2 x 120 Hz JSBSim substeps)."""
        with self._lock:
            if self.paused and not force:
                return
            self._evaluate_timed_trigger()
            dt = self.sim.pilot_dt
            if self.control_mode == "MANUAL":
                self.pilot.step_manual_shadow(self.sim.sensors, self.manual_actuators, dt)
                self.sim.step_pilot_cycle(
                    self.manual_actuators,
                    examiner=self.examiner,
                    pilot_phase="ManualTakeover",
                )
            else:
                actuators, _done = self.pilot.step(self.sim.sensors, dt)
                self.sim.step_pilot_cycle(
                    actuators,
                    examiner=self.examiner,
                    pilot_phase=self.pilot.bb.phase,
                )
                # Keep manual_actuators synced so pressing Manual Takeover is always bumpless
                self.manual_actuators = _copy_actuators(actuators)

    def step_n(self, count: int, force: bool = False) -> None:
        """Advance `count` 60 Hz pilot cycles (used by time-warp and deterministic tests)."""
        for _ in range(max(0, count)):
            self.step_once(force=force)

    def _active_faults_snapshot(self) -> ActiveFaultsSnapshot:
        return _build_active_faults_snapshot(
            sim=self.sim,
            atc=self.atc,
            chaos_fog_active=self._chaos_fog_active,
            chaos_microburst_active=self._chaos_microburst_active,
            chaos_crosswind_gale_active=self._chaos_crosswind_gale_active,
            world=self.world,
        )

    def telemetry_frame(self) -> FlightTelemetryFrame:
        """Build a complete deterministic `FlightTelemetryFrame` snapshot."""
        with self._lock:
            return build_telemetry_frame(
                sim=self.sim,
                pilot=self.pilot,
                examiner=self.examiner,
                world=self.world,
                scenario_id=self.scenario_id,
                atc=self.atc,
                control_mode=self.control_mode,
                time_warp=self.time_warp,
                paused=self.paused,
                server_events=self.server_events,
                chaos_fog_active=self._chaos_fog_active,
                chaos_microburst_active=self._chaos_microburst_active,
                chaos_crosswind_gale_active=self._chaos_crosswind_gale_active,
            )

    def world_data(self) -> dict[str, Any]:
        """Serialize static NorCal terrain patches, 25 airports, emergency fields, and active flight plan."""
        with self._lock:
            if self._world_cache is not None:
                return self._world_cache
            self._world_cache = build_world_data(
                world=self.world,
                flight_plan=self.pilot.flight_plan,
                scenario_id=self.scenario_id,
                procedure=self.pilot.approach_procedure,
            )
            return self._world_cache
