export type ArincSsm = "NO" | "NCD" | "FT" | "FW";

export type PrecipType =
  | "NONE"
  | "DRIZZLE"
  | "RAIN"
  | "HEAVY_RAIN"
  | "SNOW"
  | "SLEET"
  | "FREEZING_RAIN"
  | "THUNDERSTORM_HAIL";

export type SurfaceContamination =
  | "DRY"
  | "WET"
  | "STANDING_WATER"
  | "SLUSH"
  | "COMPACTED_SNOW"
  | "DRY_SNOW"
  | "ICE"
  | "WET_ICE";

export type FccRedundancyMode = "TRIPLEX" | "DEGRADED_DUPLEX" | "SIMPLEX_MON";
export type FccActiveLane = "A" | "B" | "C" | "MON";

export type GfcLateralMode = "NONE" | "ROL" | "HDG" | "NAV" | "LOC" | "BC" | "TOGA";
export type GfcVerticalMode = "NONE" | "PIT" | "VS" | "ALT" | "ALTS" | "GS" | "GP" | "IAS" | "TOGA";

export interface InstrumentsSnapshot {
  ias_kt: number;
  altimeter_ft: number;
  vsi_fpm: number;
  attitude_pitch_deg: number;
  attitude_roll_deg: number;
  dg_heading_deg: number;
  vacuum_inhg: number;
  turn_rate_dps: number;
  slip_ball_norm: number;
  turn_coord_powered: boolean;
  mag_compass_deg: number;
  tach_rpm: number;
  oil_pressure_psi: number;
  oil_temp_f: number;
  cht_f: number;
  egt_f: number;
  fuel_left_gal: number;
  fuel_right_gal: number;
  fuel_flow_gph: number;
  engine_roughness_g: number;
  engine_audible_firing: boolean;
  bus_voltage_v: number;
  ammeter_a: number;
  low_volts_annunciator: boolean;
  flaps_position_deg: number;
  oat_c: number;
  avionics_powered: boolean;
  gps_valid: boolean;
  gps_waas_lpv_valid: boolean;
  runway_in_sight: boolean;
  gps_groundspeed_kt: number;
  gps_track_deg: number;
  radar_alt_valid: boolean;
  radar_alt_agl_ft: number;
  ils_valid: boolean;
  ils_gs_valid: boolean;
  ils_ident: string;
  ils_loc_dots: number;
  ils_gs_dots: number;
  vor_valid: boolean;
  vor_ident: string;
  vor_radial_deg: number;
  vor_cdi_dots: number;
  vor_to_from: string;
  dme_nm: number;
  stall_warning_horn: boolean;
  weight_on_wheels: boolean;
}

export interface ActuatorsSnapshot {
  aileron: number;
  elevator: number;
  rudder: number;
  elevator_trim: number;
  left_brake: number;
  right_brake: number;
  parking_brake: boolean;
  flaps_detent_deg: number;
  throttle: number;
  mixture: number;
  carb_heat: boolean;
  primer_stroke_count: number;
  primer_locked: boolean;
  fuel_selector: string;
  magneto_switch: string;
  master_bat: boolean;
  master_alt: boolean;
  avionics_master: boolean;
  pitot_heat: boolean;
  beacon_light: boolean;
  nav_lights: boolean;
  strobe_lights: boolean;
  taxi_light: boolean;
  landing_light: boolean;
  esp_enabled?: boolean;
  starter_crank_lockout?: boolean;
  kollsman_inhg: number;
  com_freq_mhz: number;
  nav_freq_mhz: number;
  obs_deg: number;
  squawk_code: number;
}

export interface SensorVoterSnapshot {
  pitot_blocked: boolean;
  pitot_heat_recommended: boolean;
  vacuum_gyro_failed: boolean;
  partial_panel_active: boolean;
  raw_pitot_ias_kt: number;
  aero_ias_kt: number;
  gps_wind_ias_kt: number;
  estimated_ias_kt: number;
  estimated_pitch_deg: number;
  estimated_roll_deg: number;
  estimated_heading_true_deg: number;
  estimated_alt_msl_ft: number;
  estimated_vsi_fpm: number;
  wind_from_true_deg: number;
  wind_speed_kt: number;
  static_port_blocked: boolean;
  nav_position_source: string;
}

export interface FccStatusSnapshot {
  redundancy_mode: FccRedundancyMode;
  active_lane: FccActiveLane;
  lane_health_mask: number; // bit0=A, bit1=B, bit2=C, bit3=MON
  adahrs_health_mask: number; // bit0=ch0, bit1=ch1, bit2=ch2
  adahrs_ssm: [ArincSsm, ArincSsm, ArincSsm];
  gfc_lat_mode: GfcLateralMode;
  gfc_vert_mode: GfcVerticalMode;
  gfc_lat_armed: GfcLateralMode;
  gfc_vert_armed: GfcVerticalMode;
  fd_active: boolean;
  fd_pitch_deg: number;
  fd_roll_deg: number;
  esp_enabled: boolean;
  esp_intervening: boolean;
}

export interface PilotMindSnapshot {
  control_mode: "AUTONOMOUS" | "MANUAL";
  phase: string;
  active_checklist: string;
  active_node: string;
  bt_active_path: string[];
  outcome: string;
  abort_reason: string | null;
  active_waypoint: string;
  departure_icao: string;
  destination_icao: string;
  destination_runway_id: string;
  diversion_airport_icao: string | null;
  diversion_runway_id: string | null;
  emergency_landing_site_id: string | null;
  go_around_count: number;
  unusual_attitude_recovery_active: boolean;
  pitot_fault_detected: boolean;
  vacuum_fault_detected: boolean;
  partial_panel_active: boolean;
  alternator_failed_detected: boolean;
  electrical_load_shed_active: boolean;
  inflight_carb_ice_detected: boolean;
  engine_failure_detected: boolean;
  engine_restart_attempted: boolean;
  engine_restarted: boolean;
  efato_triggered: boolean;
  efato_turnback_rejected: boolean;
  weather_diversion_active: boolean;
  ils_approach_active: boolean;
  ils_loc_captured: boolean;
  ils_gs_captured: boolean;
  cruise_mixture_leaned: boolean;
  static_port_fault_detected: boolean;
  low_oil_pressure_inflight_detected: boolean;
  flaps_inoperable_detected: boolean;
  water_ditching_active: boolean;
  electrical_blackout_detected: boolean;
  active_procedure_id: string | null;
  nav_cdi_source: string;
  nav_cdi_dots: number;
  nav_gp_dots: number;
  holding_active: boolean;
  holding_fix: string;
  holding_entry_type: string;
  bravo_cleared: boolean;
  airspace_reroute_active: boolean;
  lpv_downgraded_to_lnav: boolean;
  missed_approach_hold_active: boolean;
  airframe_icing_detected: boolean;
  icing_escape_active: boolean;
  mountain_wave_escape_active: boolean;
  fuel_balance_active: boolean;
  field_ops_mode: string;
  wb_within_envelope: boolean;
  active_tracon_sector: string;
  radar_vectors_active: boolean;
  vector_heading_mag_deg: number | null;
  vector_alt_msl_ft: number | null;
  assigned_taxi_route: string[];
  active_taxi_route: string[];
  traffic_alert_level: string;
  traffic_threat_callsign: string;
  traffic_cpa_nm: number | null;
  traffic_cpa_time_s: number | null;
  traffic_avoidance_active: boolean;
  ground_traffic_yield_active: boolean;
  storm_avoidance_active?: boolean;
  turbulence_va_mode_active?: boolean;
  cold_temp_corr_active?: boolean;
  thermal_cooling_climb_active?: boolean;
  antiskid_active?: boolean;
  cold_warmup_hold_active?: boolean;
  voter: SensorVoterSnapshot;
  fcc?: FccStatusSnapshot;
}

export interface AdsbTargetSnapshot {
  icao_hex: string;
  callsign: string;
  lat_deg: number;
  lon_deg: number;
  alt_msl_ft: number;
  groundspeed_kt: number;
  track_deg: number;
  vertical_rate_fpm: number;
  on_ground: boolean;
  threat_level: "NONE" | "PROXIMITY" | "TA" | "RA" | string;
}

export interface RadioLogSnapshot {
  sim_time_s: number;
  direction: string;
  freq_mhz: number;
  sender: string;
  recipient: string;
  intent: string;
  phraseology: string;
}

export interface WeatherCloudSnapshot {
  name: string;
  center_lat_deg: number;
  center_lon_deg: number;
  radius_nm: number;
  cloud_base_msl_ft: number;
  cloud_top_msl_ft: number;
  visibility_sm: number;
  precipitation: boolean;
  precip_rate_norm: number;
  nexrad_dbz: number;
  drift_heading_deg: number;
  drift_speed_kt: number;
  lightning_intensity: number;
  precip_type: PrecipType;
  is_convective: boolean;
  hail_likely: boolean;
}

export interface CheckrideViolationSnapshot {
  code: string;
  severity: string;
  sim_time_s: number;
  message: string;
  measured: number;
  limit: number;
}

export interface TouchdownSnapshot {
  sim_time_s: number;
  runway_end_id: string;
  along_m: number;
  cross_m: number;
  sink_rate_fpm: number;
  crab_deg: number;
  ias_kt: number;
}

export interface CheckrideSnapshot {
  passed: boolean;
  score: number;
  duration_s: number;
  max_ias_kt: number;
  max_load_factor_g: number;
  min_load_factor_g: number;
  taxi_max_straight_kt: number;
  taxi_max_turn_kt: number;
  taxi_centerline_rms_m: number;
  started_cold_and_dark: boolean;
  engine_started: boolean;
  took_off: boolean;
  landed_on_runway: boolean;
  exited_runway: boolean;
  returned_to_parking: boolean;
  shutdown_secured: boolean;
  runup_mag_right_checked: boolean;
  runup_mag_left_checked: boolean;
  runup_carb_heat_checked: boolean;
  carb_heat_used_on_approach: boolean;
  high_da_mixture_leaned: boolean;
  airspace_bust_count: number;
  min_airborne_traffic_sep_nm: number;
  min_ground_traffic_sep_m: number;
  atc_handoffs_completed: number;
  touchdowns: TouchdownSnapshot[];
  violations: CheckrideViolationSnapshot[];
}

export interface ActiveFaultsSnapshot {
  carb_ice: boolean;
  carb_ice_fraction: number;
  pitot_blocked: boolean;
  vacuum_pump_failed: boolean;
  alternator_failed: boolean;
  engine_seized: boolean;
  coastal_fog: boolean;
  runway_incursion: boolean;
  static_port_blocked: boolean;
  oil_pump_failed: boolean;
  flaps_inoperable: boolean;
  microburst_active: boolean;
  crosswind_gale: boolean;
  gps_failed: boolean;
  waas_lpv_degraded: boolean;
  deny_bravo_active: boolean;
  airframe_ice_active: boolean;
  fuel_leak_active: boolean;
  wet_runway_active: boolean;
  enroute_traffic_conflict: boolean;
  atc_radar_vector_active: boolean;
  ground_taxi_conflict: boolean;
  fault_fcc_lane_a?: boolean;
  fault_fcc_lane_b?: boolean;
  fault_fcc_lane_c?: boolean;
  thunderstorm_cell_active?: boolean;
  freezing_rain_active?: boolean;
  blizzard_snow_active?: boolean;
  extreme_heatwave_active?: boolean;
  arctic_deep_freeze_active?: boolean;
}

export interface FlightTelemetryFrame {
  sim_time_s: number;
  lat_deg: number;
  lon_deg: number;
  alt_msl_ft: number;
  alt_agl_ft: number;
  heading_true_deg: number;
  pitch_deg: number;
  roll_deg: number;
  tas_kt: number;
  ias_kt: number;
  groundspeed_kt: number;
  vertical_speed_fpm: number;
  load_factor_g: number;
  alpha_deg: number;
  weight_on_wheels: boolean;
  rpm: number;
  oil_pressure_psi: number;
  oil_temp_f: number;
  cht_f: number;
  egt_f: number;
  bus_voltage_v: number;
  ammeter_a: number;
  fuel_left_gal: number;
  fuel_right_gal: number;
  wind_from_deg: number;
  wind_speed_kt: number;
  visibility_sm: number;
  ceiling_agl_ft: number;
  gross_weight_lbs: number;
  cg_x_in: number;
  airframe_ice_fraction: number;
  orographic_vertical_fpm: number;
  runway_surface: string;
  surface_wet: boolean;
  surface_contamination: SurfaceContamination;
  runway_rcc: number;
  precip_type: PrecipType;
  precip_rate_norm: number;
  nexrad_dbz: number;
  turbulence_intensity: number;
  convective_vertical_fpm: number;
  lightning_intensity: number;
  gear_static_friction: number;
  density_altitude_ft: number;
  isa_delta_t_c: number;
  prop_windmilling: boolean;
  fd_pitch_deg?: number;
  fd_roll_deg?: number;
  fd_active?: boolean;
  events: string[];
  scenario_id: string;
  scenario_index?: number;
  time_warp: number;
  paused: boolean;
  instruments: InstrumentsSnapshot;
  actuators: ActuatorsSnapshot;
  pilot: PilotMindSnapshot;
  adsb_targets: AdsbTargetSnapshot[];
  glide_footprint_ring: [number, number][];
  weather_clouds: WeatherCloudSnapshot[];
  radio_log: RadioLogSnapshot[];
  checkride: CheckrideSnapshot;
  active_faults: ActiveFaultsSnapshot;
}

export interface ScenarioSummary {
  index?: number;
  id: string;
  name: string;
  description: string;
  category?: string;
  departure_icao: string;
  destination_icao: string;
  departure_runway?: string;
  destination_runway?: string;
  start_airborne?: boolean;
  crosswind_kt?: number;
}

export interface AirportNodeData {
  id: string;
  node_type: string;
  lat_deg: number;
  lon_deg: number;
  heading_deg: number | null;
  name: string;
  runway_id: string | null;
}

export interface TaxiwayEdgeData {
  u: string;
  v: string;
  name: string;
  width_m: number;
  is_runway: boolean;
}

export interface RunwayThresholdData {
  id: string;
  lat_deg: number;
  lon_deg: number;
  elevation_ft: number;
  heading_true_deg: number;
  heading_mag_deg: number;
  traffic_pattern?: string;
  papi?: {
    lat_deg: number;
    lon_deg: number;
    glidepath_deg: number;
    side?: string;
    along_m?: number;
  } | null;
  ils?: {
    ident: string;
    freq_mhz: number;
    course_true_deg: number;
    glideslope_deg: number;
  } | null;
}

export interface RunwayData {
  id: string;
  length_ft: number;
  width_ft: number;
  surface: string;
  end_a: RunwayThresholdData;
  end_b: RunwayThresholdData;
}

export interface AirportData {
  icao: string;
  name: string;
  ref_lat_deg: number;
  ref_lon_deg: number;
  elevation_ft: number;
  nodes: AirportNodeData[];
  edges: TaxiwayEdgeData[];
  runways: RunwayData[];
}

export interface EmergencyFieldData {
  id: string;
  name: string;
  lat_deg: number;
  lon_deg: number;
  elevation_ft: number;
  heading_true_deg: number;
  length_ft: number;
  width_ft: number;
  surface: string;
}

export interface TerrainPatchData {
  id: string;
  lod: "regional" | "local" | string;
  lat_min_deg: number;
  lat_max_deg: number;
  lon_min_deg: number;
  lon_max_deg: number;
  n_lat: number;
  n_lon: number;
  elev_ft: number[][];
  water_mask_rows?: string[];
  elev_ft_flat?: Int16Array;
  water_mask_bits?: Uint8Array;
}

export interface VerticalObstacleData {
  id: string;
  kind: "TOWER" | "HANGAR" | "TERMINAL" | "SKYSCRAPER" | "BRIDGE" | "MAST" | "TREES" | string;
  name: string;
  lat_deg: number;
  lon_deg: number;
  base_elev_ft: number;
  height_agl_ft: number;
  width_m: number;
  depth_m: number;
  heading_true_deg: number;
  lit_beacon: boolean;
  airport_icao?: string | null;
}

export interface WorldTerrainData {
  emergency_fields: EmergencyFieldData[];
  patches: TerrainPatchData[];
}

export interface AirspaceShelfData {
  id: string;
  name: string;
  airspace_class: "B" | "C" | "D" | "RESTRICTED" | string;
  primary_icao?: string | null;
  floor_msl_ft: number;
  ceiling_msl_ft: number;
  floor_is_surface?: boolean;
  center_lat_deg: number;
  center_lon_deg: number;
  inner_radius_nm: number;
  outer_radius_nm: number;
  azimuth_start_deg?: number | null;
  azimuth_end_deg?: number | null;
  polygon_latlon?: [number, number][];
}

export interface ApproachFixData {
  name: string;
  lat_deg: number;
  lon_deg: number;
  role: string;
  min_alt_msl_ft: number;
  dme_nm?: number | null;
}

export interface HoldingPatternData {
  fix_name: string;
  fix_lat_deg: number;
  fix_lon_deg: number;
  inbound_course_true_deg: number;
  inbound_course_mag_deg: number;
  turn_direction: "RIGHT" | "LEFT" | string;
  leg_time_s: number;
  leg_length_nm?: number | null;
  min_alt_msl_ft: number;
  nav_source: string;
  vor_ident?: string | null;
  vor_freq_mhz?: number | null;
}

export interface ProcedureData {
  id: string;
  airport_icao: string;
  runway_end_id: string;
  approach_type: "RNAV_LPV" | "RNAV_LNAV" | "VOR_DME" | "ILS" | string;
  title: string;
  iaf_fixes: ApproachFixData[];
  final_legs: ApproachFixData[];
  final_course_true_deg: number;
  final_course_mag_deg: number;
  glidepath_deg: number;
  da_msl_ft?: number | null;
  mda_msl_ft?: number | null;
  min_vis_sm: number;
  vor_ident?: string | null;
  vor_freq_mhz?: number | null;
  vor_to_from_final?: string;
  iaf_hold?: HoldingPatternData | null;
  missed_hold?: HoldingPatternData | null;
}

export interface TraconSectorData {
  id: string;
  name: string;
  facility_callsign: string;
  facility_type: string;
  freq_mhz: number;
  alt_freqs_mhz: number[];
  airports: string[];
  polygon: [number, number][];
  base_mva_ft: number;
  is_mountainous: boolean;
  centroid_lat_deg: number;
  centroid_lon_deg: number;
}

export interface WorldData {
  world_seq?: number;
  scenario_id: string;
  origin: {
    icao: string;
    lat_deg: number;
    lon_deg: number;
    elevation_ft: number;
  };
  airports: AirportData[];
  terrain: WorldTerrainData | null;
  obstacles: VerticalObstacleData[];
  airspace: AirspaceShelfData[];
  tracon_sectors: TraconSectorData[];
  procedure: ProcedureData | null;
  flight_plan: {
    departure_icao: string;
    destination_icao: string;
    departure_runway_id: string;
    destination_runway_id: string;
    cruise_alt_msl_ft: number;
    waypoints: { name: string; lat_deg: number; lon_deg: number; alt_msl_ft: number }[];
  };
  scenario_catalog?: ScenarioSummary[];
}

export type CameraMode = "chase" | "cockpit" | "orbit" | "tower";

export type ChaosType =
  | "carb_ice"
  | "block_pitot"
  | "fail_vacuum"
  | "fail_alternator"
  | "kill_engine"
  | "coastal_fog"
  | "runway_incursion"
  | "block_static"
  | "fail_oil_pump"
  | "jam_flaps"
  | "microburst"
  | "crosswind_gale"
  | "fail_gps"
  | "degrade_waas"
  | "deny_bravo"
  | "airframe_ice"
  | "fuel_leak_left"
  | "wet_runway"
  | "enroute_traffic_conflict"
  | "atc_radar_vector"
  | "ground_taxi_conflict"
  | "fault_fcc_lane_a"
  | "fault_fcc_lane_b"
  | "fault_fcc_lane_c"
  | "thunderstorm_cell"
  | "freezing_rain"
  | "blizzard_snow_runway"
  | "extreme_heatwave"
  | "arctic_deep_freeze"
  | "clear_faults";
