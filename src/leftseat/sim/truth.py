"""Simulator ground-truth state, environment, and fault-injection configs.

STRICT BOUNDARY: `pilot/` MUST NEVER import this module or inspect SimTruthState.
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass(slots=True)
class EnvironmentState:
    """Ambient atmospheric & local airport conditions at aircraft position."""

    oat_c: float = 15.0             # Outside air temperature (°C)
    dewpoint_c: float = 8.0         # Dewpoint (°C)
    relative_humidity: float = 0.60 # 0.0 .. 1.0
    static_pressure_inhg: float = 29.92
    field_elevation_ft: float = 4.0  # KPAO elevation ~4 ft MSL
    mag_variation_deg: float = 13.0  # NorCal ~13° East (+East: mag = true - var)
    wind_north_fps: float = 0.0
    wind_east_fps: float = 0.0
    wind_down_fps: float = 0.0
    visible_moisture: bool = False  # Clouds / precipitation for pitot & airframe icing
    precipitation: bool = False     # High-LWC supercooled precipitation / convective icing cloud
    isa_delta_t_c: float | None = None  # Optional explicit sea-level ISA delta-T (prevents double lapse over terrain)
    visibility_sm: float = 10.0
    ceiling_agl_ft: float = 12000.0
    orographic_vertical_fpm: float = 0.0  # + updraft, - lee downdraft (ground truth only)
    surface_type: str = "ASPHALT"
    surface_wet: bool = False


@dataclass(slots=True)
class FaultConfig:
    """Deterministic chaos / failure injection parameters."""

    # Electrical faults
    alternator_failed: bool = False
    alternator_overvoltage: bool = False
    battery_initial_soc: float = 0.95  # 0.0 .. 1.0

    # Engine / fuel faults
    oil_pump_failed: bool = False      # Prevents oil pressure from building
    left_mag_dead: bool = False        # Persistent hardware fault (not curable by burnoff)
    right_mag_dead: bool = False       # Persistent hardware fault (not curable by burnoff)
    left_mag_partial_fault: bool = False   # Non-curable degraded mag (~200 RPM drop, still fires)
    right_mag_partial_fault: bool = False  # Non-curable degraded mag (~200 RPM drop, still fires)
    initial_fouling_left: float = 0.0  # 0.0 .. 1.0 (curable via leaned high-RPM burnoff)
    initial_fouling_right: float = 0.0
    initial_carb_ice: float = 0.0      # 0.0 .. 1.0 throttle-area constriction
    force_carb_icing_rate: float = 0.0 # Optional accelerated carb icing injection
    initial_primer_fuel_g: float = 0.0 # Can pre-flood cylinders for testing
    engine_seized: bool = False

    # Instrument & avionics faults
    pitot_blocked: bool = False        # Freezes pitot total pressure
    static_port_blocked: bool = False  # Freezes static pressure
    vacuum_pump_failed: bool = False   # Zeroes vacuum suction -> gyro tumble
    gps_failed: bool = False           # Disables WAAS GPS receiver (VHF VOR/DME & ILS stay live)
    waas_lpv_degraded: bool = False    # Degrades WAAS LPV vertical guidance -> LNAV-only minima

    # Airframe / flight-control faults
    flaps_inoperable: bool = False     # Freezes electric flap actuator & zeroes motor load
    elevator_trim_stuck: bool = False  # Latches elevator trim position
    stuck_elevator_trim_value: float | None = None  # Explicit trim override when stuck (-1..+1)

    # Phase 10: Structural icing, asymmetric fuel leak & slick runway faults
    initial_airframe_ice: float = 0.0        # 0.0 .. 1.0 leading-edge wing/tail structural ice
    force_airframe_icing_rate: float = 0.0   # Optional accelerated structural icing rate (s^-1)
    fuel_leak_side: str | None = None        # "LEFT" or "RIGHT"
    fuel_leak_rate_gph: float = 0.0          # Asymmetric wing tank leak rate (gal/hr)
    force_wet_runway: bool = False           # Forces slick wet runway friction (mu=0.42 asphalt / 0.34 turf)


@dataclass(slots=True)
class SimTruthState:
    """Complete simulator ground truth (readable ONLY by sim, renderer, examiner)."""

    sim_time_s: float = 0.0

    # 6-DOF kinematics (from JSBSim)
    lat_deg: float = 37.4611
    lon_deg: float = -122.1150
    alt_msl_ft: float = 7.5
    alt_agl_ft: float = 3.5
    heading_true_deg: float = 310.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    tas_kt: float = 0.0
    ias_true_kt: float = 0.0
    groundspeed_kt: float = 0.0
    track_true_deg: float = 310.0
    vertical_speed_fpm: float = 0.0
    alpha_deg: float = 0.0
    beta_deg: float = 0.0
    p_rad_s: float = 0.0
    q_rad_s: float = 0.0
    r_rad_s: float = 0.0
    ax_body_fps2: float = 0.0
    ay_body_fps2: float = 0.0
    az_body_fps2: float = -32.174
    load_factor_g: float = 1.0
    weight_on_wheels: bool = True
    static_pressure_psf: float = 2116.22
    dynamic_pressure_psf: float = 0.0
    air_density_slug_ft3: float = 0.0023769

    # Electrical ground truth
    battery_soc: float = 0.95
    bus_voltage_v: float = 0.0
    alternator_current_a: float = 0.0
    total_load_a: float = 0.0
    battery_current_a: float = 0.0  # + charging, - discharging
    starter_engaged: bool = False
    avionics_powered: bool = False
    avionics_on_during_crank_events: int = 0
    overvoltage_relay_tripped: bool = False
    low_volts_light: bool = False
    flaps_deg: float = 0.0

    # Engine & fuel ground truth
    engine_running: bool = False
    rpm: float = 0.0
    bhp: float = 0.0
    thrust_lbs: float = 0.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0
    fuel_flow_gph: float = 0.0
    fuel_starved: bool = False
    primer_fuel_mass_g: float = 0.0
    cylinders_flooded: bool = False
    carb_ice_fraction: float = 0.0
    carb_throat_temp_c: float = 15.0
    fouling_left: float = 0.0
    fouling_right: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    roughness: float = 0.0

    # Instrument internal truth (for auditing & debugging)
    pitot_ice_fraction: float = 0.0
    vacuum_inhg: float = 0.0
    gyro_spin_fraction: float = 0.0
    dg_precession_deg: float = 0.0

    # Phase 10 ground-truth study physics (STRICTLY invisible to pilot/)
    airframe_ice_fraction: float = 0.0
    prop_windmilling: bool = False
    prop_drag_lbs: float = 0.0
    gross_weight_lbs: float = 1920.0
    baggage_lbs: float = 0.0
    cg_x_in: float = 42.41
    cg_y_in: float = -1.31
    gear_rolling_friction: float = 0.020
    gear_static_friction: float = 0.80

    # Environment snapshot
    env: EnvironmentState = field(default_factory=EnvironmentState)
