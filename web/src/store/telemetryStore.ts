import type {
  ActiveFaultsSnapshot,
  ActuatorsSnapshot,
  AdsbTargetSnapshot,
  CheckrideSnapshot,
  CheckrideViolationSnapshot,
  FccStatusSnapshot,
  FlightTelemetryFrame,
  InstrumentsSnapshot,
  PilotMindSnapshot,
  PrecipType,
  RadioLogSnapshot,
  SensorVoterSnapshot,
  SurfaceContamination,
  TouchdownSnapshot,
  WeatherCloudSnapshot,
  WorldData,
} from "../types/telemetry";

export const PRECIP_TYPE_NAMES: readonly PrecipType[] = [
  "NONE",
  "DRIZZLE",
  "RAIN",
  "HEAVY_RAIN",
  "SNOW",
  "SLEET",
  "FREEZING_RAIN",
  "THUNDERSTORM_HAIL",
];

export const SURFACE_CONTAM_NAMES: readonly SurfaceContamination[] = [
  "DRY",
  "WET",
  "STANDING_WATER",
  "SLUSH",
  "COMPACTED_SNOW",
  "DRY_SNOW",
  "ICE",
  "WET_ICE",
];

export const MAX_TRAIL_POINTS = 1200;
export const MAX_ADSB_TARGETS = 64;
export const MAX_GLIDE_RING_POINTS = 64;
export const MAX_WEATHER_CLOUDS = 32;
export const PANEL_NOTIFY_INTERVAL_MS = 80; // ~12.5 Hz React panel updates

/**
 * Typed-array indices for high-frequency 60/120 Hz scalar telemetry (`Float64Array`).
 * Read directly inside `useFrame` and `rAF` gauge loops with ZERO JS object allocation.
 */
export const S = {
  SIM_TIME_S: 0,
  LAT_DEG: 1,
  LON_DEG: 2,
  ALT_MSL_FT: 3,
  ALT_AGL_FT: 4,
  HEADING_TRUE_DEG: 5,
  PITCH_DEG: 6,
  ROLL_DEG: 7,
  TAS_KT: 8,
  IAS_KT: 9,
  GROUNDSPEED_KT: 10,
  VS_FPM: 11,
  LOAD_G: 12,
  ALPHA_DEG: 13,
  RPM: 14,
  OIL_PSI: 15,
  OIL_TEMP_F: 16,
  CHT_F: 17,
  EGT_F: 18,
  BUS_V: 19,
  AMMETER_A: 20,
  FUEL_L_GAL: 21,
  FUEL_R_GAL: 22,
  WIND_FROM_DEG: 23,
  WIND_SPEED_KT: 24,
  VISIBILITY_SM: 25,
  CEILING_AGL_FT: 26,
  GROSS_WT_LBS: 27,
  CG_X_IN: 28,
  AIRFRAME_ICE: 29,
  OROGRAPHIC_FPM: 30,
  TIME_WARP: 31,
  CHECKRIDE_SCORE: 32,
  FD_PITCH_DEG: 33,
  FD_ROLL_DEG: 34,

  // Instruments
  INST_IAS_KT: 35,
  INST_ALT_FT: 36,
  INST_VSI_FPM: 37,
  INST_ATT_PITCH_DEG: 38,
  INST_ATT_ROLL_DEG: 39,
  INST_DG_HDG_DEG: 40,
  INST_VAC_INHG: 41,
  INST_TURN_DPS: 42,
  INST_SLIP_NORM: 43,
  INST_MAG_HDG_DEG: 44,
  INST_TACH_RPM: 45,
  INST_OIL_PSI: 46,
  INST_OIL_TEMP_F: 47,
  INST_CHT_F: 48,
  INST_EGT_F: 49,
  INST_FUEL_L_GAL: 50,
  INST_FUEL_R_GAL: 51,
  INST_FUEL_FLOW_GPH: 52,
  INST_ROUGHNESS_G: 53,
  INST_BUS_V: 54,
  INST_AMMETER_A: 55,
  INST_FLAPS_DEG: 56,
  INST_OAT_C: 57,
  INST_GPS_GS_KT: 58,
  INST_GPS_TRK_DEG: 59,
  INST_RADALT_FT: 60,
  INST_ILS_LOC_DOTS: 61,
  INST_ILS_GS_DOTS: 62,
  INST_VOR_CDI_DOTS: 63,
  INST_DME_NM: 64,
  VOR_RADIAL_DEG: 65,

  // Actuators
  ACT_AILERON: 66,
  ACT_ELEVATOR: 67,
  ACT_RUDDER: 68,
  ACT_ELEVATOR_TRIM: 69,
  ACT_LEFT_BRAKE: 70,
  ACT_RIGHT_BRAKE: 71,
  ACT_THROTTLE: 72,
  ACT_MIXTURE: 73,
  ACT_KOLLSMAN_INHG: 74,
  ACT_COM_MHZ: 75,
  ACT_NAV_MHZ: 76,
  ACT_OBS_DEG: 77,

  // Voter / Pilot
  RAW_PITOT_IAS_KT: 78,
  AERO_IAS_KT: 79,
  GPS_WIND_IAS_KT: 80,
  EST_IAS_KT: 81,
  EST_PITCH_DEG: 82,
  EST_ROLL_DEG: 83,
  EST_HDG_DEG: 84,
  EST_ALT_FT: 85,
  EST_VSI_FPM: 86,
  CARB_ICE_FRAC: 87,
  NAV_CDI_DOTS: 88,
  NAV_GP_DOTS: 89,
  TRAFFIC_CPA_NM: 90,
  TRAFFIC_CPA_TIME_S: 91,
  VECTOR_HDG_MAG_DEG: 92,
  VECTOR_ALT_FT: 93,

  // Examiner metrics
  MAX_IAS_KT: 94,
  MAX_LOAD_G: 95,
  MIN_LOAD_G: 96,
  TAXI_CL_RMS_M: 97,
  TAXI_MAX_STRAIGHT_KT: 98,
  TAXI_MAX_TURN_KT: 99,
  MIN_AIR_SEP_NM: 100,
  MIN_GND_SEP_M: 101,

  // Phase 13 All-Weather scalars
  PRECIP_RATE: 102,
  NEXRAD_DBZ: 103,
  TURB_INTENSITY: 104,
  CONVECTIVE_FPM: 105,
  LIGHTNING_INTENSITY: 106,
  GEAR_STATIC_MU: 107,
  DENSITY_ALT_FT: 108,
  ISA_DELTA_T_C: 109,

  COUNT: 110,
} as const;

export const U = {
  HEADER_VERSION: 0,
  HEADER_FLAGS: 1,
  TRUTH_FLAGS: 2,
  ACTIVE_FAULTS_MASK: 3,
  INST_FLAGS: 4,
  SQUAWK_CODE: 5,
  FLAPS_DETENT_DEG: 6,
  PRIMER_STROKES: 7,
  SWITCH_BITS: 8,
  PILOT_FLAGS_LO: 9,
  PILOT_FLAGS_HI: 10,
  FCC_REDUNDANCY_MODE: 11,
  ACTIVE_LANE: 12,
  LANE_HEALTH_MASK: 13,
  ADAHRS_HEALTH_MASK: 14,
  GFC_LAT_MODE: 15,
  GFC_VERT_MODE: 16,
  GFC_LAT_ARMED: 17,
  GFC_VERT_ARMED: 18,
  SCENARIO_INDEX: 19,
  WORLD_SEQ: 20,
  BT_SEQ: 21,
  TAXI_SEQ: 22,
  TRACON_SECTOR_ENUM: 23,
  ADAHRS_SSM_PACKED: 24,
  TAIL_BYTES: 25,
  ADSB_COUNT: 26,
  GLIDE_PTS: 27,
  CLOUD_CNT: 28,
  EVENT_CNT: 29,
  RADIO_CNT: 30,
  TOUCHDOWN_CNT: 31,
  VIOLATION_CNT: 32,
  RUNWAY_SURFACE: 33,
  PHASE_ENUM: 34,
  PRECIP_TYPE: 35,
  SURFACE_CONTAM: 36,
  RUNWAY_RCC: 37,

  COUNT: 38,
} as const;

function createDefaultInstruments(): InstrumentsSnapshot {
  return {
    ias_kt: 0,
    altimeter_ft: 0,
    vsi_fpm: 0,
    attitude_pitch_deg: 0,
    attitude_roll_deg: 0,
    dg_heading_deg: 0,
    vacuum_inhg: 5.0,
    turn_rate_dps: 0,
    slip_ball_norm: 0,
    turn_coord_powered: false,
    mag_compass_deg: 0,
    tach_rpm: 0,
    oil_pressure_psi: 0,
    oil_temp_f: 70,
    cht_f: 70,
    egt_f: 70,
    fuel_left_gal: 20,
    fuel_right_gal: 20,
    fuel_flow_gph: 0,
    engine_roughness_g: 0,
    engine_audible_firing: false,
    bus_voltage_v: 0,
    ammeter_a: 0,
    low_volts_annunciator: false,
    flaps_position_deg: 0,
    oat_c: 15,
    avionics_powered: false,
    gps_valid: false,
    gps_waas_lpv_valid: false,
    runway_in_sight: false,
    gps_groundspeed_kt: 0,
    gps_track_deg: 0,
    radar_alt_valid: false,
    radar_alt_agl_ft: 0,
    ils_valid: false,
    ils_gs_valid: false,
    ils_ident: "",
    ils_loc_dots: 0,
    ils_gs_dots: 0,
    vor_valid: false,
    vor_ident: "",
    vor_radial_deg: 0,
    vor_cdi_dots: 0,
    vor_to_from: "OFF",
    dme_nm: 0,
    stall_warning_horn: false,
    weight_on_wheels: true,
  };
}

function createDefaultActuators(): ActuatorsSnapshot {
  return {
    aileron: 0,
    elevator: 0,
    rudder: 0,
    elevator_trim: 0,
    left_brake: 0,
    right_brake: 0,
    parking_brake: true,
    flaps_detent_deg: 0,
    throttle: 0,
    mixture: 0,
    carb_heat: false,
    primer_stroke_count: 0,
    primer_locked: true,
    fuel_selector: "BOTH",
    magneto_switch: "OFF",
    master_bat: false,
    master_alt: false,
    avionics_master: false,
    pitot_heat: false,
    beacon_light: false,
    nav_lights: false,
    strobe_lights: false,
    taxi_light: false,
    landing_light: false,
    esp_enabled: true,
    starter_crank_lockout: false,
    kollsman_inhg: 29.92,
    com_freq_mhz: 118.6,
    nav_freq_mhz: 114.1,
    obs_deg: 0,
    squawk_code: 1200,
  };
}

function createDefaultVoter(): SensorVoterSnapshot {
  return {
    pitot_blocked: false,
    pitot_heat_recommended: false,
    vacuum_gyro_failed: false,
    partial_panel_active: false,
    raw_pitot_ias_kt: 0,
    aero_ias_kt: 0,
    gps_wind_ias_kt: 0,
    estimated_ias_kt: 0,
    estimated_pitch_deg: 0,
    estimated_roll_deg: 0,
    estimated_heading_true_deg: 0,
    estimated_alt_msl_ft: 0,
    estimated_vsi_fpm: 0,
    wind_from_true_deg: 0,
    wind_speed_kt: 0,
    static_port_blocked: false,
    nav_position_source: "GPS",
  };
}

function createDefaultFcc(): FccStatusSnapshot {
  return {
    redundancy_mode: "TRIPLEX",
    active_lane: "A",
    lane_health_mask: 0x0f,
    adahrs_health_mask: 0x07,
    adahrs_ssm: ["NO", "NO", "NO"],
    gfc_lat_mode: "NONE",
    gfc_vert_mode: "NONE",
    gfc_lat_armed: "NONE",
    gfc_vert_armed: "NONE",
    fd_active: false,
    fd_pitch_deg: 0,
    fd_roll_deg: 0,
    esp_enabled: true,
    esp_intervening: false,
  };
}

function createDefaultPilot(): PilotMindSnapshot {
  return {
    control_mode: "AUTONOMOUS",
    phase: "ColdAndDark",
    active_checklist: "",
    active_node: "",
    bt_active_path: [],
    outcome: "IN_PROGRESS",
    abort_reason: null,
    active_waypoint: "",
    departure_icao: "KPAO",
    destination_icao: "KPAO",
    destination_runway_id: "31",
    diversion_airport_icao: null,
    diversion_runway_id: null,
    emergency_landing_site_id: null,
    go_around_count: 0,
    unusual_attitude_recovery_active: false,
    pitot_fault_detected: false,
    vacuum_fault_detected: false,
    partial_panel_active: false,
    alternator_failed_detected: false,
    electrical_load_shed_active: false,
    inflight_carb_ice_detected: false,
    engine_failure_detected: false,
    engine_restart_attempted: false,
    engine_restarted: false,
    efato_triggered: false,
    efato_turnback_rejected: false,
    weather_diversion_active: false,
    ils_approach_active: false,
    ils_loc_captured: false,
    ils_gs_captured: false,
    cruise_mixture_leaned: false,
    static_port_fault_detected: false,
    low_oil_pressure_inflight_detected: false,
    flaps_inoperable_detected: false,
    water_ditching_active: false,
    electrical_blackout_detected: false,
    active_procedure_id: null,
    nav_cdi_source: "GPS",
    nav_cdi_dots: 0,
    nav_gp_dots: 0,
    holding_active: false,
    holding_fix: "",
    holding_entry_type: "",
    bravo_cleared: false,
    airspace_reroute_active: false,
    lpv_downgraded_to_lnav: false,
    missed_approach_hold_active: false,
    airframe_icing_detected: false,
    icing_escape_active: false,
    mountain_wave_escape_active: false,
    fuel_balance_active: false,
    field_ops_mode: "NORMAL",
    wb_within_envelope: true,
    active_tracon_sector: "",
    radar_vectors_active: false,
    vector_heading_mag_deg: null,
    vector_alt_msl_ft: null,
    assigned_taxi_route: [],
    active_taxi_route: [],
    traffic_alert_level: "NONE",
    traffic_threat_callsign: "",
    traffic_cpa_nm: null,
    traffic_cpa_time_s: null,
    traffic_avoidance_active: false,
    ground_traffic_yield_active: false,
    storm_avoidance_active: false,
    turbulence_va_mode_active: false,
    cold_temp_corr_active: false,
    thermal_cooling_climb_active: false,
    antiskid_active: false,
    cold_warmup_hold_active: false,
    voter: createDefaultVoter(),
    fcc: createDefaultFcc(),
  };
}

function createDefaultCheckride(): CheckrideSnapshot {
  return {
    passed: true,
    score: 100,
    duration_s: 0,
    max_ias_kt: 0,
    max_load_factor_g: 1,
    min_load_factor_g: 1,
    taxi_max_straight_kt: 0,
    taxi_max_turn_kt: 0,
    taxi_centerline_rms_m: 0,
    started_cold_and_dark: false,
    engine_started: false,
    took_off: false,
    landed_on_runway: false,
    exited_runway: false,
    returned_to_parking: false,
    shutdown_secured: false,
    runup_mag_right_checked: false,
    runup_mag_left_checked: false,
    runup_carb_heat_checked: false,
    carb_heat_used_on_approach: false,
    high_da_mixture_leaned: false,
    airspace_bust_count: 0,
    min_airborne_traffic_sep_nm: -1,
    min_ground_traffic_sep_m: -1,
    atc_handoffs_completed: 0,
    touchdowns: [],
    violations: [],
  };
}

function createDefaultActiveFaults(): ActiveFaultsSnapshot {
  return {
    carb_ice: false,
    carb_ice_fraction: 0,
    pitot_blocked: false,
    vacuum_pump_failed: false,
    alternator_failed: false,
    engine_seized: false,
    coastal_fog: false,
    runway_incursion: false,
    static_port_blocked: false,
    oil_pump_failed: false,
    flaps_inoperable: false,
    microburst_active: false,
    crosswind_gale: false,
    gps_failed: false,
    waas_lpv_degraded: false,
    deny_bravo_active: false,
    airframe_ice_active: false,
    fuel_leak_active: false,
    wet_runway_active: false,
    enroute_traffic_conflict: false,
    atc_radar_vector_active: false,
    ground_taxi_conflict: false,
    fault_fcc_lane_a: false,
    fault_fcc_lane_b: false,
    fault_fcc_lane_c: false,
    thunderstorm_cell_active: false,
    freezing_rain_active: false,
    blizzard_snow_active: false,
    extreme_heatwave_active: false,
    arctic_deep_freeze_active: false,
  };
}

export function createReusableTelemetryFrame(): FlightTelemetryFrame {
  return {
    sim_time_s: 0,
    lat_deg: 37.4611,
    lon_deg: -122.115,
    alt_msl_ft: 4,
    alt_agl_ft: 0,
    heading_true_deg: 310,
    pitch_deg: 0,
    roll_deg: 0,
    tas_kt: 0,
    ias_kt: 0,
    groundspeed_kt: 0,
    vertical_speed_fpm: 0,
    load_factor_g: 1,
    alpha_deg: 0,
    weight_on_wheels: true,
    rpm: 0,
    oil_pressure_psi: 0,
    oil_temp_f: 70,
    cht_f: 70,
    egt_f: 70,
    bus_voltage_v: 0,
    ammeter_a: 0,
    fuel_left_gal: 20,
    fuel_right_gal: 20,
    wind_from_deg: 0,
    wind_speed_kt: 0,
    visibility_sm: 10,
    ceiling_agl_ft: 12000,
    gross_weight_lbs: 1920,
    cg_x_in: 42,
    airframe_ice_fraction: 0,
    orographic_vertical_fpm: 0,
    runway_surface: "ASPHALT",
    surface_wet: false,
    precip_type: "NONE",
    precip_rate_norm: 0,
    nexrad_dbz: 0,
    turbulence_intensity: 0,
    convective_vertical_fpm: 0,
    lightning_intensity: 0,
    surface_contamination: "DRY",
    runway_rcc: 6,
    gear_static_friction: 0.8,
    density_altitude_ft: 0,
    isa_delta_t_c: 0,
    prop_windmilling: false,
    fd_pitch_deg: 0,
    fd_roll_deg: 0,
    fd_active: false,
    events: [],
    scenario_id: "airborne_bay_cruise",
    scenario_index: 0,
    time_warp: 1,
    paused: false,
    instruments: createDefaultInstruments(),
    actuators: createDefaultActuators(),
    pilot: createDefaultPilot(),
    adsb_targets: [],
    glide_footprint_ring: [],
    weather_clouds: [],
    radio_log: [],
    checkride: createDefaultCheckride(),
    active_faults: createDefaultActiveFaults(),
  };
}

/**
 * Zero-GC Telemetry Store:
 * - Holds preallocated typed-array scalar registers (`scalars: Float64Array`, `uints: Uint32Array`)
 *   and preallocated ring buffers for 3D flight trail, glide ring, ADS-B targets, and weather clouds.
 * - Mutates `liveFrame` in place during 60/120 Hz ingestion (`decodeLsfbFrame`) with ZERO heap churn.
 * - Emits throttled React panel notifications (~12.5 Hz, or immediately on discrete/tail changes).
 */
export class TelemetryStore {
  readonly scalars = new Float64Array(S.COUNT);
  readonly uints = new Uint32Array(U.COUNT);

  /** Reusable live frame object mutated in place for zero-GC hot path. */
  readonly liveFrame: FlightTelemetryFrame = createReusableTelemetryFrame();

  /** Preallocated ring buffer for trail `[lat, lon, alt_msl_ft]` triples. */
  readonly trailRing = new Float64Array(MAX_TRAIL_POINTS * 3);
  trailHead = 0;
  trailCount = 0;
  trailVersion = 0;
  private lastTrailTimeS = -1e9;

  /** Preallocated flat buffers for glide ring `[lat, lon]` pairs. */
  readonly glideRingBuf = new Float32Array(MAX_GLIDE_RING_POINTS * 2);
  glideRingCount = 0;
  glideRingVersion = 0;

  /** Preallocated ADS-B target objects & typed kinematics (avoid allocation on 60 Hz updates). */
  readonly adsbPool: AdsbTargetSnapshot[] = Array.from({ length: MAX_ADSB_TARGETS }, () => ({
    icao_hex: "",
    callsign: "",
    lat_deg: 0,
    lon_deg: 0,
    alt_msl_ft: 0,
    groundspeed_kt: 0,
    track_deg: 0,
    vertical_rate_fpm: 0,
    on_ground: false,
    threat_level: "NONE",
  }));
  adsbCount = 0;
  adsbVersion = 0;

  /** Preallocated weather cloud objects. */
  readonly cloudPool: WeatherCloudSnapshot[] = Array.from({ length: MAX_WEATHER_CLOUDS }, () => ({
    name: "",
    center_lat_deg: 0,
    center_lon_deg: 0,
    radius_nm: 0,
    cloud_base_msl_ft: 0,
    cloud_top_msl_ft: 0,
    visibility_sm: 10,
    precipitation: false,
    precip_type: "NONE",
    precip_rate_norm: 0,
    nexrad_dbz: 0,
    drift_heading_deg: 0,
    drift_speed_kt: 0,
    lightning_intensity: 0,
    is_convective: false,
    hail_likely: false,
  }));
  cloudCount = 0;
  cloudVersion = 0;

  /** World state & monotonic revision counters. */
  world: WorldData | null = null;
  worldVersion = 0;
  hasFrame = false;
  frameSeq = 0;

  /** Reusable scratch lists for accumulated TLV records (radio, events, touchdowns, violations). */
  readonly radioLog: RadioLogSnapshot[] = [];
  readonly eventsLog: string[] = [];
  readonly touchdowns: TouchdownSnapshot[] = [];
  readonly violations: CheckrideViolationSnapshot[] = [];

  /** Cached trailing scenario / seq tracking for discrete change detection. */
  private lastScenarioIndex = 0xffff;
  private lastDiscreteKey = 0;
  private lastNotifyMs = 0;
  private panelListeners = new Set<() => void>();
  private worldListeners = new Set<() => void>();
  private panelVersion = 0;

  constructor() {
    this.scalars[S.CHECKRIDE_SCORE] = 100;
    this.scalars[S.TIME_WARP] = 1;
    this.scalars[S.ACT_KOLLSMAN_INHG] = 29.92;
    this.scalars[S.ACT_COM_MHZ] = 118.6;
    this.scalars[S.ACT_NAV_MHZ] = 114.1;
    this.scalars[S.TRAFFIC_CPA_NM] = -1;
    this.scalars[S.TRAFFIC_CPA_TIME_S] = -1;
    this.scalars[S.VECTOR_HDG_MAG_DEG] = -1;
    this.scalars[S.VECTOR_ALT_FT] = -1;
    this.scalars[S.MIN_LOAD_G] = 1;
    this.scalars[S.MAX_LOAD_G] = 1;
    this.scalars[S.MIN_AIR_SEP_NM] = -1;
    this.scalars[S.MIN_GND_SEP_M] = -1;
    this.scalars[S.GEAR_STATIC_MU] = 0.8;
    this.uints[U.SQUAWK_CODE] = 1200;
    this.uints[U.LANE_HEALTH_MASK] = 0x0f;
    this.uints[U.ADAHRS_HEALTH_MASK] = 0x07;
    this.uints[U.RUNWAY_RCC] = 6;
    this.liveFrame.events = this.eventsLog;
    this.liveFrame.radio_log = this.radioLog;
    this.liveFrame.checkride.touchdowns = this.touchdowns;
    this.liveFrame.checkride.violations = this.violations;
  }

  getPanelVersion(): number {
    return this.panelVersion;
  }

  subscribePanel(listener: () => void): () => void {
    this.panelListeners.add(listener);
    return () => {
      this.panelListeners.delete(listener);
    };
  }

  subscribeWorld(listener: () => void): () => void {
    this.worldListeners.add(listener);
    return () => {
      this.worldListeners.delete(listener);
    };
  }

  setWorld(world: WorldData | null): void {
    this.world = world;
    this.worldVersion++;
    for (const cb of this.worldListeners) {
      cb();
    }
  }

  resetSessionData(): void {
    this.trailHead = 0;
    this.trailCount = 0;
    this.trailVersion++;
    this.lastTrailTimeS = -1e9;
    this.glideRingCount = 0;
    this.glideRingVersion++;
    this.adsbCount = 0;
    this.adsbVersion++;
    this.cloudCount = 0;
    this.cloudVersion++;
    this.radioLog.length = 0;
    this.eventsLog.length = 0;
    this.touchdowns.length = 0;
    this.violations.length = 0;
    this.liveFrame.adsb_targets.length = 0;
    this.liveFrame.glide_footprint_ring.length = 0;
    this.liveFrame.weather_clouds.length = 0;
    this.liveFrame.events.length = 0;
    this.liveFrame.radio_log.length = 0;
    this.liveFrame.checkride.touchdowns.length = 0;
    this.liveFrame.checkride.violations.length = 0;
    this.hasFrame = false;
    this.panelVersion++;
    this.emitPanel(true);
  }

  clearTrail(): void {
    this.trailHead = 0;
    this.trailCount = 0;
    this.trailVersion++;
    this.lastTrailTimeS = -1e9;
  }

  /**
   * Append `[lat, lon, alt_msl_ft]` to preallocated circular trail buffer when sample spacing >= 0.45s
   * or time jumps backwards (scenario reset / replay scrub). Zero allocation!
   */
  recordTrailPoint(simTimeS: number, latDeg: number, lonDeg: number, altMslFt: number): void {
    if (simTimeS < this.lastTrailTimeS - 1.0) {
      this.trailHead = 0;
      this.trailCount = 0;
      this.lastTrailTimeS = -1e9;
    }
    if (simTimeS - this.lastTrailTimeS < 0.45 && this.trailCount > 0) {
      return;
    }
    const writeSlot = (this.trailHead + this.trailCount) % MAX_TRAIL_POINTS;
    const base = writeSlot * 3;
    this.trailRing[base] = latDeg;
    this.trailRing[base + 1] = lonDeg;
    this.trailRing[base + 2] = altMslFt;
    if (this.trailCount < MAX_TRAIL_POINTS) {
      this.trailCount++;
    } else {
      this.trailHead = (this.trailHead + 1) % MAX_TRAIL_POINTS;
    }
    this.lastTrailTimeS = simTimeS;
    this.trailVersion++;
  }

  /**
   * Copy a complete `FlightTelemetryFrame` (e.g., from Replay Interpolator) into the store
   * without allocating new ring arrays so 3D scene & Six-Pack needles work identically in Replay mode.
   */
  ingestFrameObject(frame: FlightTelemetryFrame, nowMs = typeof performance !== "undefined" ? performance.now() : Date.now()): void {
    const s = this.scalars;
    s[S.SIM_TIME_S] = frame.sim_time_s;
    s[S.LAT_DEG] = frame.lat_deg;
    s[S.LON_DEG] = frame.lon_deg;
    s[S.ALT_MSL_FT] = frame.alt_msl_ft;
    s[S.ALT_AGL_FT] = frame.alt_agl_ft;
    s[S.HEADING_TRUE_DEG] = frame.heading_true_deg;
    s[S.PITCH_DEG] = frame.pitch_deg;
    s[S.ROLL_DEG] = frame.roll_deg;
    s[S.TAS_KT] = frame.tas_kt;
    s[S.IAS_KT] = frame.ias_kt;
    s[S.GROUNDSPEED_KT] = frame.groundspeed_kt;
    s[S.VS_FPM] = frame.vertical_speed_fpm;
    s[S.LOAD_G] = frame.load_factor_g;
    s[S.ALPHA_DEG] = frame.alpha_deg;
    s[S.RPM] = frame.rpm;
    s[S.AIRFRAME_ICE] = frame.airframe_ice_fraction;
    s[S.OROGRAPHIC_FPM] = frame.orographic_vertical_fpm;
    s[S.VISIBILITY_SM] = frame.visibility_sm;
    s[S.CEILING_AGL_FT] = frame.ceiling_agl_ft;
    s[S.WIND_FROM_DEG] = frame.wind_from_deg;
    s[S.WIND_SPEED_KT] = frame.wind_speed_kt;
    s[S.PRECIP_RATE] = frame.precip_rate_norm;
    s[S.NEXRAD_DBZ] = frame.nexrad_dbz;
    s[S.TURB_INTENSITY] = frame.turbulence_intensity;
    s[S.CONVECTIVE_FPM] = frame.convective_vertical_fpm;
    s[S.LIGHTNING_INTENSITY] = frame.lightning_intensity;
    s[S.GEAR_STATIC_MU] = frame.gear_static_friction;
    s[S.DENSITY_ALT_FT] = frame.density_altitude_ft;
    s[S.ISA_DELTA_T_C] = frame.isa_delta_t_c;
    const pIdx = PRECIP_TYPE_NAMES.indexOf(frame.precip_type);
    this.uints[U.PRECIP_TYPE] = pIdx >= 0 ? pIdx : 0;
    const scIdx = SURFACE_CONTAM_NAMES.indexOf(frame.surface_contamination);
    this.uints[U.SURFACE_CONTAM] = scIdx >= 0 ? scIdx : 0;
    this.uints[U.RUNWAY_RCC] = frame.runway_rcc;
    s[S.TIME_WARP] = frame.time_warp;
    s[S.FD_PITCH_DEG] = frame.fd_pitch_deg ?? frame.pilot.fcc?.fd_pitch_deg ?? 0;
    s[S.FD_ROLL_DEG] = frame.fd_roll_deg ?? frame.pilot.fcc?.fd_roll_deg ?? 0;

    const inst = frame.instruments;
    s[S.INST_IAS_KT] = inst.ias_kt;
    s[S.INST_ALT_FT] = inst.altimeter_ft;
    s[S.INST_VSI_FPM] = inst.vsi_fpm;
    s[S.INST_ATT_PITCH_DEG] = inst.attitude_pitch_deg;
    s[S.INST_ATT_ROLL_DEG] = inst.attitude_roll_deg;
    s[S.INST_DG_HDG_DEG] = inst.dg_heading_deg;
    s[S.INST_VAC_INHG] = inst.vacuum_inhg;
    s[S.INST_TURN_DPS] = inst.turn_rate_dps;
    s[S.INST_SLIP_NORM] = inst.slip_ball_norm;
    s[S.INST_MAG_HDG_DEG] = inst.mag_compass_deg;
    s[S.INST_TACH_RPM] = inst.tach_rpm;
    s[S.INST_FLAPS_DEG] = inst.flaps_position_deg;
    s[S.INST_ILS_LOC_DOTS] = inst.ils_loc_dots;
    s[S.INST_ILS_GS_DOTS] = inst.ils_gs_dots;
    s[S.INST_VOR_CDI_DOTS] = inst.vor_cdi_dots;
    s[S.INST_DME_NM] = inst.dme_nm;

    const act = frame.actuators;
    s[S.ACT_AILERON] = act.aileron;
    s[S.ACT_ELEVATOR] = act.elevator;
    s[S.ACT_RUDDER] = act.rudder;
    s[S.ACT_ELEVATOR_TRIM] = act.elevator_trim;
    s[S.ACT_THROTTLE] = act.throttle;
    s[S.ACT_MIXTURE] = act.mixture;
    s[S.ACT_KOLLSMAN_INHG] = act.kollsman_inhg;

    // Mirror essential scalars & nested refs into liveFrame without recreating liveFrame
    this.liveFrame.sim_time_s = frame.sim_time_s;
    this.liveFrame.lat_deg = frame.lat_deg;
    this.liveFrame.lon_deg = frame.lon_deg;
    this.liveFrame.alt_msl_ft = frame.alt_msl_ft;
    this.liveFrame.alt_agl_ft = frame.alt_agl_ft;
    this.liveFrame.heading_true_deg = frame.heading_true_deg;
    this.liveFrame.pitch_deg = frame.pitch_deg;
    this.liveFrame.roll_deg = frame.roll_deg;
    this.liveFrame.tas_kt = frame.tas_kt;
    this.liveFrame.ias_kt = frame.ias_kt;
    this.liveFrame.groundspeed_kt = frame.groundspeed_kt;
    this.liveFrame.vertical_speed_fpm = frame.vertical_speed_fpm;
    this.liveFrame.load_factor_g = frame.load_factor_g;
    this.liveFrame.alpha_deg = frame.alpha_deg;
    this.liveFrame.weight_on_wheels = frame.weight_on_wheels;
    this.liveFrame.rpm = frame.rpm;
    this.liveFrame.oil_pressure_psi = frame.oil_pressure_psi;
    this.liveFrame.oil_temp_f = frame.oil_temp_f;
    this.liveFrame.cht_f = frame.cht_f;
    this.liveFrame.egt_f = frame.egt_f;
    this.liveFrame.bus_voltage_v = frame.bus_voltage_v;
    this.liveFrame.ammeter_a = frame.ammeter_a;
    this.liveFrame.fuel_left_gal = frame.fuel_left_gal;
    this.liveFrame.fuel_right_gal = frame.fuel_right_gal;
    this.liveFrame.wind_from_deg = frame.wind_from_deg;
    this.liveFrame.wind_speed_kt = frame.wind_speed_kt;
    this.liveFrame.visibility_sm = frame.visibility_sm;
    this.liveFrame.ceiling_agl_ft = frame.ceiling_agl_ft;
    this.liveFrame.gross_weight_lbs = frame.gross_weight_lbs;
    this.liveFrame.cg_x_in = frame.cg_x_in;
    this.liveFrame.airframe_ice_fraction = frame.airframe_ice_fraction;
    this.liveFrame.orographic_vertical_fpm = frame.orographic_vertical_fpm;
    this.liveFrame.runway_surface = frame.runway_surface;
    this.liveFrame.surface_wet = frame.surface_wet;
    this.liveFrame.precip_type = frame.precip_type;
    this.liveFrame.precip_rate_norm = frame.precip_rate_norm;
    this.liveFrame.nexrad_dbz = frame.nexrad_dbz;
    this.liveFrame.turbulence_intensity = frame.turbulence_intensity;
    this.liveFrame.convective_vertical_fpm = frame.convective_vertical_fpm;
    this.liveFrame.lightning_intensity = frame.lightning_intensity;
    this.liveFrame.surface_contamination = frame.surface_contamination;
    this.liveFrame.runway_rcc = frame.runway_rcc;
    this.liveFrame.gear_static_friction = frame.gear_static_friction;
    this.liveFrame.density_altitude_ft = frame.density_altitude_ft;
    this.liveFrame.isa_delta_t_c = frame.isa_delta_t_c;
    this.liveFrame.prop_windmilling = frame.prop_windmilling;
    this.liveFrame.fd_pitch_deg = s[S.FD_PITCH_DEG];
    this.liveFrame.fd_roll_deg = s[S.FD_ROLL_DEG];
    this.liveFrame.fd_active = frame.fd_active ?? frame.pilot.fcc?.fd_active ?? false;
    this.liveFrame.scenario_id = frame.scenario_id;
    this.liveFrame.time_warp = frame.time_warp;
    this.liveFrame.paused = frame.paused;
    this.liveFrame.instruments = frame.instruments;
    this.liveFrame.actuators = frame.actuators;
    this.liveFrame.pilot = frame.pilot;
    this.liveFrame.adsb_targets = frame.adsb_targets;
    this.liveFrame.glide_footprint_ring = frame.glide_footprint_ring;
    this.liveFrame.weather_clouds = frame.weather_clouds;
    this.liveFrame.events = frame.events;
    this.liveFrame.radio_log = frame.radio_log;
    this.liveFrame.checkride = frame.checkride;
    this.liveFrame.active_faults = frame.active_faults;

    // Copy glide ring into typed buffer
    const gLen = Math.min(MAX_GLIDE_RING_POINTS, frame.glide_footprint_ring.length);
    for (let i = 0; i < gLen; i++) {
      this.glideRingBuf[i * 2] = frame.glide_footprint_ring[i][0];
      this.glideRingBuf[i * 2 + 1] = frame.glide_footprint_ring[i][1];
    }
    this.glideRingCount = gLen;
    this.glideRingVersion++;

    const aLen = Math.min(MAX_ADSB_TARGETS, frame.adsb_targets.length);
    for (let i = 0; i < aLen; i++) {
      const src = frame.adsb_targets[i];
      const dst = this.adsbPool[i];
      dst.icao_hex = src.icao_hex;
      dst.callsign = src.callsign;
      dst.lat_deg = src.lat_deg;
      dst.lon_deg = src.lon_deg;
      dst.alt_msl_ft = src.alt_msl_ft;
      dst.groundspeed_kt = src.groundspeed_kt;
      dst.track_deg = src.track_deg;
      dst.vertical_rate_fpm = src.vertical_rate_fpm;
      dst.on_ground = src.on_ground;
      dst.threat_level = src.threat_level;
    }
    this.adsbCount = aLen;
    this.adsbVersion++;

    const cLen = Math.min(MAX_WEATHER_CLOUDS, frame.weather_clouds.length);
    for (let i = 0; i < cLen; i++) {
      const src = frame.weather_clouds[i];
      const dst = this.cloudPool[i];
      dst.name = src.name;
      dst.center_lat_deg = src.center_lat_deg;
      dst.center_lon_deg = src.center_lon_deg;
      dst.radius_nm = src.radius_nm;
      dst.cloud_base_msl_ft = src.cloud_base_msl_ft;
      dst.cloud_top_msl_ft = src.cloud_top_msl_ft;
      dst.visibility_sm = src.visibility_sm;
      dst.precipitation = src.precipitation;
      dst.precip_type = src.precip_type;
      dst.precip_rate_norm = src.precip_rate_norm;
      dst.nexrad_dbz = src.nexrad_dbz;
      dst.drift_heading_deg = src.drift_heading_deg;
      dst.drift_speed_kt = src.drift_speed_kt;
      dst.lightning_intensity = src.lightning_intensity;
      dst.is_convective = src.is_convective;
      dst.hail_likely = src.hail_likely;
    }
    this.cloudCount = cLen;
    this.cloudVersion++;

    this.hasFrame = true;
    this.frameSeq++;
    this.emitPanel(false, nowMs);
  }

  /**
   * Called after `decodeLsfbFrame()` updates typed arrays and `liveFrame` in place.
   * Detects scenario resets & discrete transitions to trigger immediate React panel refresh,
   * while throttling continuous telemetry updates to ~12.5 Hz.
   */
  commitBinaryFrame(nowMs = typeof performance !== "undefined" ? performance.now() : Date.now()): void {
    const scenIdx = this.uints[U.SCENARIO_INDEX];
    if (scenIdx !== this.lastScenarioIndex && this.lastScenarioIndex !== 0xffff) {
      this.trailHead = 0;
      this.trailCount = 0;
      this.lastTrailTimeS = -1e9;
      this.radioLog.length = 0;
      this.eventsLog.length = 0;
      this.touchdowns.length = 0;
      this.violations.length = 0;
      this.liveFrame.radio_log.length = 0;
      this.liveFrame.events.length = 0;
      this.liveFrame.checkride.touchdowns.length = 0;
      this.liveFrame.checkride.violations.length = 0;
    }
    const scenarioChanged = scenIdx !== this.lastScenarioIndex;
    this.lastScenarioIndex = scenIdx;

    this.recordTrailPoint(
      this.scalars[S.SIM_TIME_S],
      this.scalars[S.LAT_DEG],
      this.scalars[S.LON_DEG],
      this.scalars[S.ALT_MSL_FT]
    );

    // Pack discrete state key to detect instant mode/fault/FCC/GFC/tail changes
    const discreteKey =
      (this.uints[U.TRUTH_FLAGS] & 0xfe000003) ^
      this.uints[U.ACTIVE_FAULTS_MASK] ^
      (this.uints[U.PILOT_FLAGS_LO] & 1) ^
      ((this.uints[U.PILOT_FLAGS_HI] >>> 18) << 1) ^
      (this.uints[U.FCC_REDUNDANCY_MODE] << 4) ^
      (this.uints[U.ACTIVE_LANE] << 6) ^
      (this.uints[U.GFC_LAT_MODE] << 8) ^
      (this.uints[U.GFC_VERT_MODE] << 12) ^
      (this.uints[U.TAIL_BYTES] << 16) ^
      (this.uints[U.PRECIP_TYPE] << 21) ^
      (this.uints[U.SURFACE_CONTAM] << 24) ^
      (this.uints[U.RUNWAY_RCC] << 27);

    const forceNotify =
      !this.hasFrame || scenarioChanged || discreteKey !== this.lastDiscreteKey;
    this.lastDiscreteKey = discreteKey;

    this.hasFrame = true;
    this.frameSeq++;
    this.emitPanel(forceNotify, nowMs);
  }

  emitPanel(force = false, nowMs = typeof performance !== "undefined" ? performance.now() : Date.now()): void {
    if (!force && nowMs - this.lastNotifyMs < PANEL_NOTIFY_INTERVAL_MS) {
      return;
    }
    this.lastNotifyMs = nowMs;
    this.panelVersion++;
    for (const cb of this.panelListeners) {
      cb();
    }
  }
}

export const sharedTelemetryStore = new TelemetryStore();
