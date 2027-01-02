export type ArincSsm = "NO" | "NCD" | "FT" | "FW";
export const ARINC_SSM_NAMES: readonly ArincSsm[] = ["NO", "NCD", "FT", "FW"];

export const PRECIP_TYPE_NAMES = [
  "NONE",
  "DRIZZLE",
  "RAIN",
  "HEAVY_RAIN",
  "SNOW",
  "SLEET",
  "FREEZING_RAIN",
  "THUNDERSTORM_HAIL",
] as const;
export type PrecipType = (typeof PRECIP_TYPE_NAMES)[number];

export const SURFACE_CONTAM_NAMES = [
  "DRY",
  "WET",
  "STANDING_WATER",
  "SLUSH",
  "COMPACTED_SNOW",
  "DRY_SNOW",
  "ICE",
  "WET_ICE",
] as const;
export type SurfaceContamination = (typeof SURFACE_CONTAM_NAMES)[number];

export const SURFACE_TYPES = [
  "ASPHALT",
  "CONCRETE",
  "TURF",
  "GRASS",
  "GRAVEL",
  "DIRT",
  "DIRT_LEVEE",
  "HIGHWAY",
  "WATER",
  "MEADOW",
  "PASTURE",
  "AG_FIELD",
] as const;
export type SurfaceType = (typeof SURFACE_TYPES)[number];

export const RUNWAY_WIRE_SURFACES = [
  "ASPHALT",
  "CONCRETE",
  "TURF",
  "GRAVEL",
  "DIRT",
  "HIGHWAY",
  "WATER",
] as const satisfies readonly SurfaceType[];

export const FCC_REDUNDANCY_MODES = ["TRIPLEX", "DEGRADED_DUPLEX", "SIMPLEX_MON"] as const;
export type FccRedundancyMode = (typeof FCC_REDUNDANCY_MODES)[number];

export const FCC_LANES = ["A", "B", "C", "MON"] as const;
export type FccActiveLane = (typeof FCC_LANES)[number];

export const GFC_LAT_MODES = ["NONE", "ROL", "HDG", "NAV", "LOC", "BC", "TOGA"] as const;
export type GfcLateralMode = (typeof GFC_LAT_MODES)[number];

export const GFC_VERT_MODES = [
  "NONE",
  "PIT",
  "VS",
  "ALT",
  "ALTS",
  "GS",
  "GP",
  "IAS",
  "TOGA",
] as const;
export type GfcVerticalMode = (typeof GFC_VERT_MODES)[number];

export type ControlMode = "AUTONOMOUS" | "MANUAL";

export const FLIGHT_PHASES = [
  "ColdAndDark",
  "EngineStart",
  "FloodedStartRecovery",
  "PostStartCheck",
  "TaxiToRunup",
  "RunupDiagnostics",
  "PlugBurnoff",
  "HoldShort",
  "Lineup",
  "TakeoffRoll",
  "Climb",
  "CruiseNavigation",
  "ApproachAndLanding",
  "InstrumentApproach",
  "HoldingPattern",
  "MissedApproach",
  "GoAround",
  "RolloutAndExit",
  "TaxiToParking",
  "ShutdownAndSecure",
  "AbortedTakeoff",
  "EFATOForcedLanding",
  "EngineOutGlide",
  "WaterDitching",
  "WeatherDiversion",
  "AirframeIcingEscape",
  "TrafficAvoidance",
  "RadarVectors",
  "UnusualAttitudeRecovery",
  "MissedApproachDiversion",
  "TaxiAbortToRamp",
  "EmergencyShutdown",
  "ConvectiveStormEscape",
  "ColdOilWarmup",
  "PreflightRejected",
  "ManualTakeover",
] as const;
export type FlightPhase = (typeof FLIGHT_PHASES)[number];

export const TAXI_FLIGHT_PHASES: ReadonlySet<FlightPhase> = new Set<FlightPhase>([
  "TaxiToRunup",
  "HoldShort",
  "RolloutAndExit",
  "TaxiToParking",
]);

export function isTaxiFlightPhase(phase: FlightPhase): boolean {
  return TAXI_FLIGHT_PHASES.has(phase);
}

export const MISSION_OUTCOMES = [
  "IN_PROGRESS",
  "FLIGHT_COMPLETE",
  "DIVERSION_LANDING_SAFE",
  "EFATO_LANDING_SAFE",
  "DEAD_STICK_LANDING_SAFE",
  "WATER_DITCHING_SAFE",
  "DIVERTED_MAX_GO_AROUNDS",
  "MISSED_APPROACH_HOLD_ESTABLISHED",
  "SIMPLEX_SAFE_ENVELOPE_ACTIVE",
  "PREFLIGHT_WB_REJECTED",
  "READY_FOR_TAKEOFF",
  "SHUTDOWN_COMPLETE",
  "ABORTED_TAKEOFF",
  "ABORTED_ENGINE_STALL",
  "ABORTED_LOW_OIL_PRESSURE",
  "ABORTED_PREFLIGHT",
  "ABORTED_START_FAILURE",
  "ABORTED_MAG_FAULT",
  "ABORTED_SYSTEM_FAULT",
] as const;
export type MissionOutcome = (typeof MISSION_OUTCOMES)[number];

export const FIXED_CHECKLIST_IDS = [
  "",
  "ColdAndDarkStartup",
  "EngineStart",
  "FloodedStartRecovery",
  "PostStartCheck",
  "TaxiToRunup",
  "RunupDiagnostics",
  "PlugBurnoff",
  "HoldShort",
  "Lineup",
  "TakeoffRoll",
  "TakeoffAndClimb",
  "Climb",
  "CrossCountryClimb",
  "CruiseNavigation",
  "CrossCountryDescent",
  "ApproachAndLanding",
  "BeforeTakeoff",
  "BeforeLanding",
  "AfterLanding",
  "TrafficPattern",
  "HoldingPattern",
  "MissedApproach",
  "MissedApproachHold",
  "MissedApproachDiversion",
  "GoAround",
  "RolloutAndExit",
  "TaxiToParking",
  "ShutdownAndSecure",
  "AbortedTakeoff",
  "EFATOEmergency",
  "EngineOutEmergency",
  "WaterDitchingEmergency",
  "WeatherDiversionILS",
  "AirframeIcingEscape",
  "ConvectiveStormEscape",
  "ColdOilWarmup",
  "HighAltitudeTakeoffLean",
  "TerminalRadarVectors",
  "UnusualAttitudeRecovery",
  "AirborneMission",
  "PreflightWeightAndBalance",
  "ManualFlight",
] as const;
export type FixedChecklistId = (typeof FIXED_CHECKLIST_IDS)[number];

export type ChecklistId =
  | FixedChecklistId
  | FlightPhase
  | `FAR91113_${string}`
  | `IFR_${string}`
  | `ILS_${string}`
  | `PreflightWeightAndBalance_${string}`;

export const FIXED_ABORT_REASONS = [
  "NONE",
  "ENGINE_START_FAILED",
  "LOW_OIL_PRESSURE",
  "PERSISTENT_MAG_FAULT",
  "POST_START_ENGINE_STALL",
  "PREFLIGHT_BUS_OR_FUEL_FAIL",
  "RUNUP_ENGINE_STALL",
  "RUNUP_SYSTEM_FAULT",
  "TAKEOFF_ROLL_ANOMALY",
  "MAX_GO_AROUNDS_EXCEEDED",
  "PREFLIGHT_WB_REJECTED",
] as const;
export type FixedAbortReason = (typeof FIXED_ABORT_REASONS)[number];

export type AbortReason = FixedAbortReason | `PREFLIGHT_WB_REJECTED: ${string}`;

export const HOLDING_ENTRY_TYPES = ["", "NONE", "DIRECT", "PARALLEL", "TEARDROP"] as const;
export type HoldingEntryType = (typeof HOLDING_ENTRY_TYPES)[number];

export const VOR_TO_FROM_VALUES = ["OFF", "TO", "FROM"] as const;
export type VorToFrom = (typeof VOR_TO_FROM_VALUES)[number];

export const FUEL_SELECTORS = ["OFF", "LEFT", "BOTH", "RIGHT"] as const;
export type FuelSelector = (typeof FUEL_SELECTORS)[number];

export function isFuelSelector(value: unknown): value is FuelSelector {
  return typeof value === "string" && (FUEL_SELECTORS as readonly string[]).includes(value);
}

export const MAGNETO_POSITIONS = ["OFF", "RIGHT", "LEFT", "BOTH", "START"] as const;
export type MagnetoPosition = (typeof MAGNETO_POSITIONS)[number];

export function isMagnetoPosition(value: unknown): value is MagnetoPosition {
  return typeof value === "string" && (MAGNETO_POSITIONS as readonly string[]).includes(value);
}

export const FIELD_OPS_MODES = ["NORMAL", "SHORT", "SOFT"] as const;
export type FieldOpsMode = (typeof FIELD_OPS_MODES)[number];

export const NAV_POS_SOURCES = ["GPS", "VOR_DME", "DR"] as const;
export type NavPositionSource = (typeof NAV_POS_SOURCES)[number];

export const NAV_CDI_SOURCES = ["GPS", "ILS", "VOR", "LPV", "LNAV"] as const;
export type NavCdiSource = (typeof NAV_CDI_SOURCES)[number];

export const TRAFFIC_ALERT_LEVELS = ["NONE", "PROXIMITY", "TA", "RA"] as const;
export type TrafficAlertLevel = (typeof TRAFFIC_ALERT_LEVELS)[number];

export type LateralDirection = "LEFT" | "RIGHT";
export type TerrainLod = "regional" | "local";

export const OBSTACLE_KINDS = [
  "TOWER",
  "HANGAR",
  "TERMINAL",
  "SKYSCRAPER",
  "BRIDGE",
  "MAST",
  "TREES",
] as const;
export type ObstacleKind = (typeof OBSTACLE_KINDS)[number];

export const AIRSPACE_CLASSES = ["B", "C", "D", "RESTRICTED", "E", "G"] as const;
export type AirspaceClass = (typeof AIRSPACE_CLASSES)[number];

export const APPROACH_TYPES = ["ILS", "RNAV_LPV", "RNAV_LNAV", "VOR_DME"] as const;
export type ApproachType = (typeof APPROACH_TYPES)[number];

export const APPROACH_FIX_ROLES = [
  "IAF",
  "IF",
  "FAF",
  "STEPDOWN",
  "MAP",
  "MAHP",
  "FINAL",
] as const;
export type ApproachFixRole = (typeof APPROACH_FIX_ROLES)[number];

export const HOLDING_NAV_SOURCES = ["GPS", "VOR", "VOR_DME"] as const;
export type HoldingNavSource = (typeof HOLDING_NAV_SOURCES)[number];

export const NODE_TYPES = [
  "PARKING",
  "TAXIWAY",
  "RUNUP_PAD",
  "HOLD_SHORT",
  "RUNWAY_ENTRY",
  "RUNWAY_EXIT",
  "RUNWAY_THRESHOLD",
] as const;
export type NodeType = (typeof NODE_TYPES)[number];

export type TraconFacilityType = "APPROACH" | "CENTER";

export const TRACON_SECTOR_IDS = [
  "",
  "NCT_PENINSULA",
  "NCT_SOUTH_BAY",
  "NCT_EAST_BAY",
  "NCT_NORTH_BAY",
  "NCT_MONTEREY",
  "NCT_VALLEY",
  "NCT_SACRAMENTO",
  "ZOA_SIERRA_RENO",
] as const;
export type TraconSectorId = (typeof TRACON_SECTOR_IDS)[number];

export type RadioDirection = "TX" | "RX";

export const RADIO_INTENTS = [
  "REQ_TAXI",
  "REQ_TAKEOFF",
  "REQ_FLIGHT_FOLLOWING",
  "SECTOR_CHECK_IN",
  "UNABLE_VECTOR",
  "REQ_AIRSPACE_TRANSITION",
  "REQ_APPROACH",
  "REPORT_INBOUND",
  "REPORT_DOWNWIND",
  "REPORT_BASE",
  "REPORT_FINAL",
  "REPORT_GO_AROUND",
  "REPORT_ESTABLISHED_HOLD",
  "REPORT_MISSED_APPROACH",
  "REPORT_CLEAR_RUNWAY",
  "CTAF_ADVISORY",
  "READBACK",
  "TAXI_CLEARANCE",
  "CONTINUE_TAXI",
  "HOLD_SHORT",
  "LINE_UP_AND_WAIT",
  "CLEARED_FOR_TAKEOFF",
  "RADAR_CONTACT",
  "CONTACT_FREQUENCY",
  "FREQ_CHANGE_APPROVED",
  "RADAR_VECTOR",
  "RESUME_OWN_NAVIGATION",
  "CLEARED_BRAVO_TRANSITION",
  "BRAVO_TRANSITION_DENIED",
  "AIRSPACE_TRANSITION_ACK",
  "HOLD_AT_FIX",
  "CLEARED_APPROACH",
  "ENTER_PATTERN",
  "CLEARED_ILS",
  "EXTEND_DOWNWIND",
  "CLEARED_TO_LAND",
  "GO_AROUND",
  "TAXI_TO_PARKING",
  "TRAFFIC_ADVISORY",
] as const;
export type RadioIntent = (typeof RADIO_INTENTS)[number];

export type ViolationSeverity = "WARNING" | "CRITICAL";

export const CHECKRIDE_VIOLATION_CODES = [
  "AERODYNAMIC_STALL",
  "ATC_HANDOFF_MISSED",
  "AVIONICS_ON_DURING_START",
  "CARB_HEAT_NOT_USED_APPROACH",
  "CLASS_B_AIRSPACE_BUST",
  "CLASS_C_AIRSPACE_BUST",
  "COLD_OIL_RPM_ABUSE",
  "CONVECTIVE_CORE_PENETRATION",
  "CRUISE_AIRSPEED_DEVIATION",
  "CRUISE_ALTITUDE_DEVIATION",
  "CRUISE_HEADING_DEVIATION",
  "ENGINE_CHT_REDLINE_EXCEEDED",
  "ENGINE_OIL_TEMP_REDLINE_EXCEEDED",
  "FCC_FAULT_ISOLATION_TIMEOUT",
  "FCC_NON_FINITE_ACTUATOR",
  "FUEL_IMBALANCE_EXCESSIVE",
  "GROUND_TRAFFIC_COLLISION",
  "HARD_LANDING",
  "HIGH_DA_MIXTURE_NOT_LEANED",
  "HOLD_SHORT_BUST",
  "MAX_G_EXCEEDED",
  "MIN_G_EXCEEDED",
  "NEAR_MIDAIR_COLLISION",
  "NOT_COLD_AND_DARK",
  "NOT_RETURNED_TO_PARKING",
  "NOT_SHUTDOWN_SECURED",
  "NO_RUNWAY_EXIT",
  "NO_RUNWAY_LANDING",
  "NO_TAKEOFF",
  "OBSTACLE_COLLISION",
  "OIL_PRESSURE_TIMEOUT",
  "RESTRICTED_AIRSPACE_BUST",
  "RUNUP_INCOMPLETE",
  "RUNWAY_EXCURSION",
  "SEVERE_AIRFRAME_ICING_UNMITIGATED",
  "TAXI_CENTERLINE_DEVIATION",
  "TAXI_ROUTE_DEVIATION",
  "TAXI_STRAIGHT_OVERSPEED",
  "TAXI_TURN_OVERSPEED",
  "TERRAIN_CFIT_IMPACT",
  "TOUCHDOWN_CENTERLINE_OFFSET",
  "TOUCHDOWN_CRAB_EXCESSIVE",
  "TOUCHDOWN_ZONE_MISSED",
  "TURBULENCE_VA_EXCEEDED",
  "VFE_10_EXCEEDED",
  "VFE_30_EXCEEDED",
  "VNE_EXCEEDED",
  "WEIGHT_BALANCE_ENVELOPE_EXCEEDED",
] as const;
export type CheckrideViolationCode = (typeof CHECKRIDE_VIOLATION_CODES)[number];

export type TouchdownRunwayId = "OFF_" | "OFF_FIELD" | "WATE" | "WATER_DITCHING" | (string & {});
export type TouchdownKind = "RUNWAY" | "OFF_FIELD" | "WATER_DITCHING";

export function getTouchdownKind(runwayEndId: TouchdownRunwayId): TouchdownKind {
  if (runwayEndId === "OFF_FIELD" || runwayEndId === "OFF_") return "OFF_FIELD";
  if (runwayEndId === "WATER_DITCHING" || runwayEndId === "WATE") return "WATER_DITCHING";
  return "RUNWAY";
}

export type FlapDetentDeg = 0 | 10 | 20 | 30;

export function isFlapDetentDeg(value: unknown): value is FlapDetentDeg {
  return value === 0 || value === 10 || value === 20 || value === 30;
}

export interface ManualInputPayload {
  takeover?: boolean;
  esp_enabled?: boolean;
  aileron?: number;
  elevator?: number;
  rudder?: number;
  elevator_trim?: number;
  left_brake?: number;
  right_brake?: number;
  throttle?: number;
  mixture?: number;
  kollsman_inhg?: number;
  com_freq_mhz?: number;
  nav_freq_mhz?: number;
  obs_deg?: number;
  flaps_detent_deg?: FlapDetentDeg;
  fuel_selector?: FuelSelector | number;
  magneto_switch?: MagnetoPosition | number;
  primer_stroke_count?: number;
  parking_brake?: boolean;
  master_bat?: boolean;
  master_alt?: boolean;
  avionics_master?: boolean;
  pitot_heat?: boolean;
  carb_heat?: boolean;
  beacon_light?: boolean;
  nav_lights?: boolean;
  strobe_lights?: boolean;
  taxi_light?: boolean;
  landing_light?: boolean;
  primer_locked?: boolean;
}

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
  vor_to_from: VorToFrom;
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
  fuel_selector: FuelSelector;
  magneto_switch: MagnetoPosition;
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
  nav_position_source: NavPositionSource;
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
  control_mode: ControlMode;
  phase: FlightPhase;
  active_checklist: ChecklistId;
  active_node: string;
  bt_active_path: string[];
  outcome: MissionOutcome;
  abort_reason: AbortReason | null;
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
  nav_cdi_source: NavCdiSource;
  nav_cdi_dots: number;
  nav_gp_dots: number;
  holding_active: boolean;
  holding_fix: string;
  holding_entry_type: HoldingEntryType;
  bravo_cleared: boolean;
  airspace_reroute_active: boolean;
  lpv_downgraded_to_lnav: boolean;
  missed_approach_hold_active: boolean;
  airframe_icing_detected: boolean;
  icing_escape_active: boolean;
  mountain_wave_escape_active: boolean;
  fuel_balance_active: boolean;
  field_ops_mode: FieldOpsMode;
  wb_within_envelope: boolean;
  active_tracon_sector: TraconSectorId;
  radar_vectors_active: boolean;
  vector_heading_mag_deg: number | null;
  vector_alt_msl_ft: number | null;
  assigned_taxi_route: string[];
  active_taxi_route: string[];
  traffic_alert_level: TrafficAlertLevel;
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
  threat_level: TrafficAlertLevel;
}

export interface RadioLogSnapshot {
  sim_time_s: number;
  direction: RadioDirection;
  freq_mhz: number;
  sender: string;
  recipient: string;
  intent: RadioIntent;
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
  code: CheckrideViolationCode;
  severity: ViolationSeverity;
  sim_time_s: number;
  message: string;
  measured: number;
  limit: number;
}

export interface TouchdownSnapshot {
  sim_time_s: number;
  runway_end_id: TouchdownRunwayId;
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
  runway_surface: SurfaceType;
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
  node_type: NodeType;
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
  traffic_pattern?: LateralDirection;
  papi?: {
    lat_deg: number;
    lon_deg: number;
    glidepath_deg: number;
    side?: LateralDirection;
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
  surface: SurfaceType;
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
  surface: SurfaceType;
}

export interface TerrainPatchData {
  id: string;
  lod: TerrainLod;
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
  kind: ObstacleKind;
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
  airspace_class: AirspaceClass;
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
  role: ApproachFixRole;
  min_alt_msl_ft: number;
  dme_nm?: number | null;
}

export interface HoldingPatternData {
  fix_name: string;
  fix_lat_deg: number;
  fix_lon_deg: number;
  inbound_course_true_deg: number;
  inbound_course_mag_deg: number;
  turn_direction: LateralDirection;
  leg_time_s: number;
  leg_length_nm?: number | null;
  min_alt_msl_ft: number;
  nav_source: HoldingNavSource;
  vor_ident?: string | null;
  vor_freq_mhz?: number | null;
}

export interface ProcedureData {
  id: string;
  airport_icao: string;
  runway_end_id: string;
  approach_type: ApproachType;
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
  vor_to_from_final?: VorToFrom;
  iaf_hold?: HoldingPatternData | null;
  missed_hold?: HoldingPatternData | null;
}

export interface TraconSectorData {
  id: string;
  name: string;
  facility_callsign: string;
  facility_type: TraconFacilityType;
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
