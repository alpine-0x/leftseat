"""Serializable telemetry frame schema for Web Console, Replay, and Logging."""

from __future__ import annotations

from pydantic import BaseModel, Field


class InstrumentsSnapshot(BaseModel):
    """Cockpit instrument & avionics telemetry strictly from `AvionicsSensorBus`."""

    ias_kt: float = 0.0
    altimeter_ft: float = 0.0
    vsi_fpm: float = 0.0
    attitude_pitch_deg: float = 0.0
    attitude_roll_deg: float = 0.0
    dg_heading_deg: float = 0.0
    vacuum_inhg: float = 0.0
    turn_rate_dps: float = 0.0
    slip_ball_norm: float = 0.0
    turn_coord_powered: bool = False
    mag_compass_deg: float = 0.0
    tach_rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0
    fuel_flow_gph: float = 0.0
    engine_roughness_g: float = 0.0
    engine_audible_firing: bool = False
    bus_voltage_v: float = 0.0
    ammeter_a: float = 0.0
    low_volts_annunciator: bool = False
    flaps_position_deg: float = 0.0
    oat_c: float = 15.0
    avionics_powered: bool = False
    gps_valid: bool = False
    gps_waas_lpv_valid: bool = True
    gps_groundspeed_kt: float = 0.0
    gps_track_deg: float = 0.0
    radar_alt_valid: bool = False
    radar_alt_agl_ft: float = 0.0
    ils_valid: bool = False
    ils_gs_valid: bool = False
    ils_ident: str = ""
    ils_loc_dots: float = 0.0
    ils_gs_dots: float = 0.0
    vor_valid: bool = False
    vor_ident: str = ""
    vor_radial_deg: float = 0.0
    vor_cdi_dots: float = 0.0
    vor_to_from: str = "OFF"
    dme_nm: float = 0.0
    stall_warning_horn: bool = False
    weight_on_wheels: bool = True
    runway_in_sight: bool = True


class ActuatorsSnapshot(BaseModel):
    """Physical cockpit actuator & switch state from `CockpitActuatorBus`."""

    aileron: float = 0.0
    elevator: float = 0.0
    rudder: float = 0.0
    elevator_trim: float = 0.0
    left_brake: float = 0.0
    right_brake: float = 0.0
    parking_brake: bool = True
    flaps_detent_deg: int = 0
    throttle: float = 0.0
    mixture: float = 0.0
    carb_heat: bool = False
    primer_stroke_count: int = 0
    primer_locked: bool = True
    fuel_selector: str = "BOTH"
    magneto_switch: str = "OFF"
    master_bat: bool = False
    master_alt: bool = False
    avionics_master: bool = False
    pitot_heat: bool = False
    beacon_light: bool = False
    nav_lights: bool = False
    strobe_lights: bool = False
    taxi_light: bool = False
    landing_light: bool = False
    kollsman_inhg: float = 29.92
    com_freq_mhz: float = 118.60
    nav_freq_mhz: float = 114.10
    obs_deg: float = 0.0
    squawk_code: int = 1200


class SensorVoterSnapshot(BaseModel):
    """Zero-cheat sensor-fusion & fault-isolating voter state from `StateEstimator`."""

    pitot_blocked: bool = False
    pitot_heat_recommended: bool = False
    vacuum_gyro_failed: bool = False
    partial_panel_active: bool = False
    raw_pitot_ias_kt: float = 0.0
    aero_ias_kt: float = 0.0
    gps_wind_ias_kt: float = 0.0
    estimated_ias_kt: float = 0.0
    estimated_pitch_deg: float = 0.0
    estimated_roll_deg: float = 0.0
    estimated_heading_true_deg: float = 0.0
    estimated_alt_msl_ft: float = 0.0
    estimated_vsi_fpm: float = 0.0
    wind_from_true_deg: float = 0.0
    wind_speed_kt: float = 0.0
    static_port_blocked: bool = False
    nav_position_source: str = "GPS"


class PilotMindSnapshot(BaseModel):
    """Autonomy stack executive state, behavior-tree path & emergency flags."""

    control_mode: str = "AUTONOMOUS"  # "AUTONOMOUS" or "MANUAL"
    phase: str = "ColdAndDark"
    active_checklist: str = ""
    active_node: str = ""
    bt_active_path: list[str] = Field(default_factory=list)
    outcome: str = "IN_PROGRESS"
    abort_reason: str | None = None
    active_waypoint: str = ""
    departure_icao: str = "KPAO"
    destination_icao: str = "KPAO"
    destination_runway_id: str = "31"
    diversion_airport_icao: str | None = None
    diversion_runway_id: str | None = None
    emergency_landing_site_id: str | None = None
    go_around_count: int = 0
    unusual_attitude_recovery_active: bool = False
    pitot_fault_detected: bool = False
    vacuum_fault_detected: bool = False
    partial_panel_active: bool = False
    alternator_failed_detected: bool = False
    electrical_load_shed_active: bool = False
    inflight_carb_ice_detected: bool = False
    engine_failure_detected: bool = False
    engine_restart_attempted: bool = False
    engine_restarted: bool = False
    efato_triggered: bool = False
    efato_turnback_rejected: bool = False
    weather_diversion_active: bool = False
    ils_approach_active: bool = False
    ils_loc_captured: bool = False
    ils_gs_captured: bool = False
    cruise_mixture_leaned: bool = False
    static_port_fault_detected: bool = False
    low_oil_pressure_inflight_detected: bool = False
    flaps_inoperable_detected: bool = False
    water_ditching_active: bool = False
    electrical_blackout_detected: bool = False
    active_procedure_id: str | None = None
    nav_cdi_source: str = "GPS"
    nav_cdi_dots: float = 0.0
    nav_gp_dots: float = 0.0
    holding_active: bool = False
    holding_fix: str = ""
    holding_entry_type: str = ""
    bravo_cleared: bool = False
    airspace_reroute_active: bool = False
    lpv_downgraded_to_lnav: bool = False
    missed_approach_hold_active: bool = False
    airframe_icing_detected: bool = False
    icing_escape_active: bool = False
    mountain_wave_escape_active: bool = False
    fuel_balance_active: bool = False
    field_ops_mode: str = "NORMAL"
    wb_within_envelope: bool = True
    active_tracon_sector: str = ""
    radar_vectors_active: bool = False
    vector_heading_mag_deg: float | None = None
    vector_alt_msl_ft: float | None = None
    assigned_taxi_route: list[str] = Field(default_factory=list)
    active_taxi_route: list[str] = Field(default_factory=list)
    traffic_alert_level: str = "NONE"
    traffic_threat_callsign: str = ""
    traffic_cpa_nm: float | None = None
    traffic_cpa_time_s: float | None = None
    traffic_avoidance_active: bool = False
    ground_traffic_yield_active: bool = False
    voter: SensorVoterSnapshot = Field(default_factory=SensorVoterSnapshot)


class AdsbTargetSnapshot(BaseModel):
    """Traffic aircraft target for 3D rendering and ADS-B display."""

    icao_hex: str
    callsign: str
    lat_deg: float
    lon_deg: float
    alt_msl_ft: float
    groundspeed_kt: float
    track_deg: float
    vertical_rate_fpm: float
    on_ground: bool = False
    threat_level: str = "NONE"


class RadioLogSnapshot(BaseModel):
    """ATC / CTAF radio transcript entry."""

    sim_time_s: float
    direction: str
    freq_mhz: float
    sender: str
    recipient: str
    intent: str
    phraseology: str


class WeatherCloudSnapshot(BaseModel):
    """3D spatial weather cell / coastal fog cloud layer."""

    name: str
    center_lat_deg: float
    center_lon_deg: float
    radius_nm: float
    cloud_base_msl_ft: float
    cloud_top_msl_ft: float
    visibility_sm: float
    precipitation: bool = False


class CheckrideViolationSnapshot(BaseModel):
    """Single POH or FAA ACS violation."""

    code: str
    severity: str
    sim_time_s: float
    message: str
    measured: float = 0.0
    limit: float = 0.0


class TouchdownSnapshot(BaseModel):
    """Touchdown precision record."""

    sim_time_s: float
    runway_end_id: str
    along_m: float
    cross_m: float
    sink_rate_fpm: float
    crab_deg: float
    ias_kt: float


class CheckrideSnapshot(BaseModel):
    """Live non-mutating FAA Checkride & POH Report Card snapshot."""

    passed: bool = True
    score: float = 100.0
    duration_s: float = 0.0
    max_ias_kt: float = 0.0
    max_load_factor_g: float = 1.0
    min_load_factor_g: float = 1.0
    taxi_max_straight_kt: float = 0.0
    taxi_max_turn_kt: float = 0.0
    taxi_centerline_rms_m: float = 0.0
    started_cold_and_dark: bool = False
    engine_started: bool = False
    took_off: bool = False
    landed_on_runway: bool = False
    exited_runway: bool = False
    returned_to_parking: bool = False
    shutdown_secured: bool = False
    runup_mag_right_checked: bool = False
    runup_mag_left_checked: bool = False
    runup_carb_heat_checked: bool = False
    carb_heat_used_on_approach: bool = False
    high_da_mixture_leaned: bool = False
    airspace_bust_count: int = 0
    min_airborne_traffic_sep_nm: float = 999.0
    min_ground_traffic_sep_m: float = 9999.0
    atc_handoffs_completed: int = 0
    touchdowns: list[TouchdownSnapshot] = Field(default_factory=list)
    violations: list[CheckrideViolationSnapshot] = Field(default_factory=list)


class ActiveFaultsSnapshot(BaseModel):
    """Active simulator chaos / fault flags (for Chaos Panel UI only)."""

    carb_ice: bool = False
    carb_ice_fraction: float = 0.0
    pitot_blocked: bool = False
    vacuum_pump_failed: bool = False
    alternator_failed: bool = False
    engine_seized: bool = False
    coastal_fog: bool = False
    runway_incursion: bool = False
    static_port_blocked: bool = False
    oil_pump_failed: bool = False
    flaps_inoperable: bool = False
    microburst_active: bool = False
    crosswind_gale: bool = False
    gps_failed: bool = False
    waas_lpv_degraded: bool = False
    deny_bravo_active: bool = False
    airframe_ice_active: bool = False
    fuel_leak_active: bool = False
    wet_runway_active: bool = False
    enroute_traffic_conflict: bool = False
    atc_radar_vector_active: bool = False
    ground_taxi_conflict: bool = False


class FlightTelemetryFrame(BaseModel):
    """Deterministic frame snapshot emitted by the simulator (live WS & static replay)."""

    sim_time_s: float = 0.0

    # Ground-truth pose (for 3D renderer & Checkride Examiner only)
    lat_deg: float = 0.0
    lon_deg: float = 0.0
    alt_msl_ft: float = 0.0
    alt_agl_ft: float = 0.0
    heading_true_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    tas_kt: float = 0.0
    ias_kt: float = 0.0
    groundspeed_kt: float = 0.0
    vertical_speed_fpm: float = 0.0
    load_factor_g: float = 1.0
    alpha_deg: float = 0.0
    weight_on_wheels: bool = True

    # Engine & electrical summary
    rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    bus_voltage_v: float = 0.0
    ammeter_a: float = 0.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0

    # Ambient weather & Phase 10 study-physics summary
    wind_from_deg: float = 0.0
    wind_speed_kt: float = 0.0
    visibility_sm: float = 10.0
    ceiling_agl_ft: float = 12000.0
    gross_weight_lbs: float = 1920.0
    cg_x_in: float = 42.41
    airframe_ice_fraction: float = 0.0
    orographic_vertical_fpm: float = 0.0
    runway_surface: str = "ASPHALT"
    surface_wet: bool = False
    prop_windmilling: bool = False

    # Executive event stream
    events: list[str] = Field(default_factory=list)

    # Console & replay metadata
    scenario_id: str = "kpao_gate_to_gate"
    time_warp: float = 1.0
    paused: bool = False

    # Rich structured sub-frames for Web Console & Replay
    instruments: InstrumentsSnapshot = Field(default_factory=InstrumentsSnapshot)
    actuators: ActuatorsSnapshot = Field(default_factory=ActuatorsSnapshot)
    pilot: PilotMindSnapshot = Field(default_factory=PilotMindSnapshot)
    adsb_targets: list[AdsbTargetSnapshot] = Field(default_factory=list)
    glide_footprint_ring: list[list[float]] = Field(default_factory=list)
    weather_clouds: list[WeatherCloudSnapshot] = Field(default_factory=list)
    radio_log: list[RadioLogSnapshot] = Field(default_factory=list)
    checkride: CheckrideSnapshot = Field(default_factory=CheckrideSnapshot)
    active_faults: ActiveFaultsSnapshot = Field(default_factory=ActiveFaultsSnapshot)
