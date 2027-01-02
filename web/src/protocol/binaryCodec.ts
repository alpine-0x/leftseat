import { PRECIP_TYPE_NAMES, S, SURFACE_CONTAM_NAMES, TelemetryStore, U } from "../store/telemetryStore";
import {
  AIRSPACE_CLASSES,
  APPROACH_FIX_ROLES,
  APPROACH_TYPES,
  ARINC_SSM_NAMES,
  CHECKRIDE_VIOLATION_CODES,
  FCC_LANES,
  FCC_REDUNDANCY_MODES,
  FIELD_OPS_MODES,
  FIXED_ABORT_REASONS,
  FIXED_CHECKLIST_IDS,
  FLIGHT_PHASES,
  FUEL_SELECTORS,
  GFC_LAT_MODES,
  GFC_VERT_MODES,
  HOLDING_ENTRY_TYPES,
  HOLDING_NAV_SOURCES,
  MAGNETO_POSITIONS,
  MISSION_OUTCOMES,
  NAV_CDI_SOURCES,
  NAV_POS_SOURCES,
  NODE_TYPES,
  OBSTACLE_KINDS,
  RADIO_INTENTS,
  RUNWAY_WIRE_SURFACES,
  SURFACE_TYPES,
  TRACON_SECTOR_IDS,
  TRAFFIC_ALERT_LEVELS,
  VOR_TO_FROM_VALUES,
  type AbortReason,
  type AirportData,
  type AirportNodeData,
  type AirspaceShelfData,
  type ApproachFixData,
  type ApproachFixRole,
  type ChaosType,
  type CheckrideViolationCode,
  type CheckrideViolationSnapshot,
  type ChecklistId,
  type ControlMode,
  type EmergencyFieldData,
  type FlapDetentDeg,
  type FlightTelemetryFrame,
  type FuelSelector,
  type HoldingEntryType,
  type HoldingPatternData,
  type LateralDirection,
  type MagnetoPosition,
  type MissionOutcome,
  type ObstacleKind,
  type ProcedureData,
  type RadioDirection,
  type RadioLogSnapshot,
  type RunwayData,
  type RunwayThresholdData,
  type ScenarioSummary,
  type SurfaceType,
  type TerrainLod,
  type TerrainPatchData,
  type TouchdownRunwayId,
  type TouchdownSnapshot,
  type TraconFacilityType,
  type TraconSectorData,
  type VerticalObstacleData,
  type ViolationSeverity,
  type VorToFrom,
  type WorldData,
} from "../types/telemetry";
import {
  REPLAY_HIGHLIGHT_KINDS,
  type FlightReplayArchive,
  type ReplayHighlight,
  type ReplayManifest,
  type ReplayManifestEntry,
  type ReplayMetadata,
} from "../types/replay";

export const LSRB_PROTOCOL_VERSION = 5;
export const LSFB_HEADER_BYTES = 544;
export const LSFB_CLOUD_ENTRY_BYTES = 64;
export const LSCB_PACKET_BYTES = 64;
export const LSWB_HEADER_BYTES = 32;
export const LSRB_HEADER_BYTES = 48;
export const LSMN_HEADER_BYTES = 16;

// LSFB Header Flags
export const LSFB_FLAG_KEYFRAME_FULL_TLV = 1 << 0;
export const LSFB_FLAG_REPLAY_MODE = 1 << 1;

// LSFB TLV Tags
export const LSFB_TAG_ADSB = 1;
export const LSFB_TAG_GLIDE_RING = 2;
export const LSFB_TAG_CLOUDS = 3;
export const LSFB_TAG_EVENTS = 4;
export const LSFB_TAG_RADIO = 5;
export const LSFB_TAG_PATHS_AND_STRINGS = 6;
export const LSFB_TAG_CHECKRIDE_FULL = 7;

// LSCB Command Opcodes
export const LSCB_OP_MANUAL_INPUT = 1;
export const LSCB_OP_LOAD_SCENARIO = 2;
export const LSCB_OP_SET_MODE = 3;
export const LSCB_OP_SET_TIME = 4;
export const LSCB_OP_INJECT_CHAOS = 5;
export const LSCB_OP_STEP_N = 6;
export const LSCB_OP_SET_ESP = 7;
export const LSCB_OP_INJECT_FCC_FAULT = 8;

// LSCB Sentinels
export const LSCB_ANALOG_UNCHANGED_I16 = -32768;
export const LSCB_ANALOG_UNCHANGED_U16 = 0xffff;
export const LSCB_U8_UNCHANGED = 0xff;
export const LSCB_SCENARIO_UNCHANGED = 0xffff;
export const LSCB_CHAOS_NONE = 254;
export const LSCB_CHAOS_CLEAR_FAULTS = 255;

// LSCB switch_mask / switch_values bit positions
export const LSCB_SW_PARK_BRK = 0;
export const LSCB_SW_MASTER_BAT = 1;
export const LSCB_SW_MASTER_ALT = 2;
export const LSCB_SW_AVIONICS = 3;
export const LSCB_SW_PITOT_HEAT = 4;
export const LSCB_SW_CARB_HEAT = 5;
export const LSCB_SW_BEACON = 6;
export const LSCB_SW_NAV = 7;
export const LSCB_SW_STROBE = 8;
export const LSCB_SW_TAXI = 9;
export const LSCB_SW_LANDING = 10;
export const LSCB_SW_PRIMER_LOCKED = 11;

// FCC Lane Fault Modes (fcc_fault_bus.h)
export const FCC_FAULT_NONE = 0;
export const FCC_FAULT_HARDOVER_POS = 1;
export const FCC_FAULT_HARDOVER_NEG = 2;
export const FCC_FAULT_FREEZE = 3;
export const FCC_FAULT_NAN_INF = 4;
export const FCC_FAULT_SLOW_DRIFT = 5;
export const FCC_FAULT_POLARITY_INV = 6;

const CHAOS_TYPE_TO_ID: Record<ChaosType, number> = {
  carb_ice: 0,
  block_pitot: 1,
  fail_vacuum: 2,
  fail_alternator: 3,
  kill_engine: 4,
  coastal_fog: 5,
  runway_incursion: 6,
  block_static: 7,
  fail_oil_pump: 8,
  jam_flaps: 9,
  microburst: 10,
  crosswind_gale: 11,
  fail_gps: 12,
  degrade_waas: 13,
  deny_bravo: 14,
  airframe_ice: 15,
  fuel_leak_left: 16,
  wet_runway: 17,
  enroute_traffic_conflict: 18,
  atc_radar_vector: 19,
  ground_taxi_conflict: 20,
  fault_fcc_lane_a: 21,
  fault_fcc_lane_b: 22,
  fault_fcc_lane_c: 23,
  thunderstorm_cell: 24,
  freezing_rain: 25,
  blizzard_snow_runway: 26,
  extreme_heatwave: 27,
  arctic_deep_freeze: 28,
  clear_faults: LSCB_CHAOS_CLEAR_FAULTS,
};

export function chaosTypeToId(chaos: ChaosType): number {
  return CHAOS_TYPE_TO_ID[chaos] ?? LSCB_CHAOS_NONE;
}

const MISSION_OUTCOME_SET: ReadonlySet<string> = new Set(MISSION_OUTCOMES);
const FIXED_CHECKLIST_SET: ReadonlySet<string> = new Set(FIXED_CHECKLIST_IDS);
const FLIGHT_PHASE_SET: ReadonlySet<string> = new Set(FLIGHT_PHASES);
const FIXED_ABORT_REASON_SET: ReadonlySet<string> = new Set(FIXED_ABORT_REASONS);
const HOLDING_ENTRY_SET: ReadonlySet<string> = new Set(HOLDING_ENTRY_TYPES);
const SURFACE_TYPE_SET: ReadonlySet<string> = new Set(SURFACE_TYPES);
const OBSTACLE_KIND_SET: ReadonlySet<string> = new Set(OBSTACLE_KINDS);
const APPROACH_FIX_ROLE_SET: ReadonlySet<string> = new Set(APPROACH_FIX_ROLES);
const VIOLATION_CODE_SET: ReadonlySet<string> = new Set(CHECKRIDE_VIOLATION_CODES);

export function parseMissionOutcome(raw: string): MissionOutcome {
  return MISSION_OUTCOME_SET.has(raw) ? (raw as MissionOutcome) : "IN_PROGRESS";
}

function hasNonWhitespaceDetail(raw: string, prefix: string): boolean {
  return raw.startsWith(prefix) && raw.slice(prefix.length).trim().length > 0;
}

export function parseChecklistId(raw: string): ChecklistId {
  if (
    FIXED_CHECKLIST_SET.has(raw) ||
    FLIGHT_PHASE_SET.has(raw) ||
    hasNonWhitespaceDetail(raw, "FAR91113_") ||
    hasNonWhitespaceDetail(raw, "IFR_") ||
    hasNonWhitespaceDetail(raw, "ILS_") ||
    hasNonWhitespaceDetail(raw, "PreflightWeightAndBalance_")
  ) {
    return raw as ChecklistId;
  }
  return "";
}

export function parseAbortReason(raw: string): AbortReason | null {
  if (!raw) return null;
  if (FIXED_ABORT_REASON_SET.has(raw) || raw.startsWith("PREFLIGHT_WB_REJECTED: ")) {
    return raw as AbortReason;
  }
  return "PREFLIGHT_WB_REJECTED";
}

export function parseHoldingEntryType(raw: string): HoldingEntryType {
  return HOLDING_ENTRY_SET.has(raw) ? (raw as HoldingEntryType) : "";
}

export function parseSurfaceType(raw: string, fallback: SurfaceType = "ASPHALT"): SurfaceType {
  const upper = raw.toUpperCase();
  return SURFACE_TYPE_SET.has(upper) ? (upper as SurfaceType) : fallback;
}

export function parseObstacleKind(raw: string): ObstacleKind {
  const upper = raw.toUpperCase();
  return OBSTACLE_KIND_SET.has(upper) ? (upper as ObstacleKind) : "TOWER";
}

export function parseApproachFixRole(raw: string): ApproachFixRole {
  const upper = raw.toUpperCase();
  return APPROACH_FIX_ROLE_SET.has(upper) ? (upper as ApproachFixRole) : "IAF";
}

export function parseCheckrideViolationCode(raw: string): CheckrideViolationCode {
  return VIOLATION_CODE_SET.has(raw) ? (raw as CheckrideViolationCode) : "VNE_EXCEEDED";
}

export function normalizeTouchdownRunwayEndId(raw: string): TouchdownRunwayId {
  if (raw === "OFF_") return "OFF_FIELD";
  if (raw === "WATE") return "WATER_DITCHING";
  return raw;
}

export type LsfbCommitMode = "commit" | "suppress";

const textDecoder = new TextDecoder("utf-8");

function readFixedAscii(bytes: Uint8Array, offset: number, width: number): string {
  let len = 0;
  while (len < width && bytes[offset + len] !== 0) {
    len++;
  }
  if (len === 0) return "";
  let s = "";
  for (let i = 0; i < len; i++) {
    s += String.fromCharCode(bytes[offset + i]);
  }
  return s;
}

function readUtf8(bytes: Uint8Array, offset: number, len: number): string {
  if (len <= 0) return "";
  return textDecoder.decode(bytes.subarray(offset, offset + len));
}

function matchMagic(bytes: Uint8Array, offset: number, m0: number, m1: number, m2: number, m3: number): boolean {
  return (
    bytes[offset] === m0 &&
    bytes[offset + 1] === m1 &&
    bytes[offset + 2] === m2 &&
    bytes[offset + 3] === m3
  );
}

/**
 * Zero-allocation DataView-backed decoder for a 544 B LSFB v5 header + optional TLV tail (tags 1..7).
 * Mutates `outStore` typed arrays and `outStore.liveFrame` in-place with zero per-frame object allocations
 * in the 60/120 Hz scalar hot path.
 */
export function decodeLsfbFrame(
  buf: ArrayBuffer | Uint8Array,
  outStore: TelemetryStore,
  baseOffset = 0,
  commitMode: LsfbCommitMode = "commit"
): number {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  if (bytes.byteLength - baseOffset < LSFB_HEADER_BYTES) {
    throw new Error(`LSFB buffer too small (${bytes.byteLength - baseOffset} B < ${LSFB_HEADER_BYTES} B)`);
  }
  if (!matchMagic(bytes, baseOffset, 0x4c, 0x53, 0x46, 0x42)) {
    throw new Error("Invalid LSFB magic header");
  }

  const view = new DataView(bytes.buffer, bytes.byteOffset + baseOffset, bytes.byteLength - baseOffset);
  const sc = outStore.scalars;
  const ui = outStore.uints;
  const lf = outStore.liveFrame;
  const inst = lf.instruments;
  const act = lf.actuators;
  const pilot = lf.pilot;
  const voter = pilot.voter;
  const fcc = pilot.fcc!;
  const faults = lf.active_faults;
  const cr = lf.checkride;

  const version = view.getUint16(0x004, true);
  if (version !== LSRB_PROTOCOL_VERSION) {
    throw new Error(
      `Unsupported LSFB protocol version ${version} (expected v${LSRB_PROTOCOL_VERSION})`
    );
  }
  const hdrFlags = view.getUint16(0x006, true);
  ui[U.HEADER_VERSION] = version;
  ui[U.HEADER_FLAGS] = hdrFlags;

  // 0x008..0x01F (3 x f64)
  sc[S.SIM_TIME_S] = view.getFloat64(0x008, true);
  sc[S.LAT_DEG] = view.getFloat64(0x010, true);
  sc[S.LON_DEG] = view.getFloat64(0x018, true);

  // 0x020..0x05F (16 x f32)
  sc[S.ALT_MSL_FT] = view.getFloat32(0x020, true);
  sc[S.ALT_AGL_FT] = view.getFloat32(0x024, true);
  sc[S.HEADING_TRUE_DEG] = view.getFloat32(0x028, true);
  sc[S.PITCH_DEG] = view.getFloat32(0x02c, true);
  sc[S.ROLL_DEG] = view.getFloat32(0x030, true);
  sc[S.TAS_KT] = view.getFloat32(0x034, true);
  sc[S.IAS_KT] = view.getFloat32(0x038, true);
  sc[S.GROUNDSPEED_KT] = view.getFloat32(0x03c, true);
  sc[S.VS_FPM] = view.getFloat32(0x040, true);
  sc[S.LOAD_G] = view.getFloat32(0x044, true);
  sc[S.ALPHA_DEG] = view.getFloat32(0x048, true);
  sc[S.RPM] = view.getFloat32(0x04c, true);
  sc[S.OIL_PSI] = view.getFloat32(0x050, true);
  sc[S.OIL_TEMP_F] = view.getFloat32(0x054, true);
  sc[S.CHT_F] = view.getFloat32(0x058, true);
  sc[S.EGT_F] = view.getFloat32(0x05c, true);

  // 0x060..0x08F (12 x f32)
  sc[S.BUS_V] = view.getFloat32(0x060, true);
  sc[S.AMMETER_A] = view.getFloat32(0x064, true);
  sc[S.FUEL_L_GAL] = view.getFloat32(0x068, true);
  sc[S.FUEL_R_GAL] = view.getFloat32(0x06c, true);
  sc[S.WIND_FROM_DEG] = view.getFloat32(0x070, true);
  sc[S.WIND_SPEED_KT] = view.getFloat32(0x074, true);
  sc[S.VISIBILITY_SM] = view.getFloat32(0x078, true);
  sc[S.CEILING_AGL_FT] = view.getFloat32(0x07c, true);
  sc[S.GROSS_WT_LBS] = view.getFloat32(0x080, true);
  sc[S.CG_X_IN] = view.getFloat32(0x084, true);
  sc[S.AIRFRAME_ICE] = view.getFloat32(0x088, true);
  sc[S.OROGRAPHIC_FPM] = view.getFloat32(0x08c, true);

  // 0x090..0x09F (4 x f32)
  sc[S.TIME_WARP] = view.getFloat32(0x090, true);
  sc[S.CHECKRIDE_SCORE] = view.getFloat32(0x094, true);
  sc[S.FD_PITCH_DEG] = view.getFloat32(0x098, true);
  sc[S.FD_ROLL_DEG] = view.getFloat32(0x09c, true);

  // 0x0A0..0x0A7 (2 x u32)
  const truthFlags = view.getUint32(0x0a0, true);
  const faultsMask = view.getUint32(0x0a4, true);
  ui[U.TRUTH_FLAGS] = truthFlags;
  ui[U.ACTIVE_FAULTS_MASK] = faultsMask;
  const rwySurfIdx = (truthFlags >>> 4) & 0x7;
  const phaseEnum = (truthFlags >>> 21) & 0x3f;
  ui[U.RUNWAY_SURFACE] = rwySurfIdx;
  ui[U.PHASE_ENUM] = phaseEnum;

  // 0x0A8..0x11F (30 x f32: Instruments)
  sc[S.INST_IAS_KT] = view.getFloat32(0x0a8, true);
  sc[S.INST_ALT_FT] = view.getFloat32(0x0ac, true);
  sc[S.INST_VSI_FPM] = view.getFloat32(0x0b0, true);
  sc[S.INST_ATT_PITCH_DEG] = view.getFloat32(0x0b4, true);
  sc[S.INST_ATT_ROLL_DEG] = view.getFloat32(0x0b8, true);
  sc[S.INST_DG_HDG_DEG] = view.getFloat32(0x0bc, true);
  sc[S.INST_VAC_INHG] = view.getFloat32(0x0c0, true);
  sc[S.INST_TURN_DPS] = view.getFloat32(0x0c4, true);
  sc[S.INST_SLIP_NORM] = view.getFloat32(0x0c8, true);
  sc[S.INST_MAG_HDG_DEG] = view.getFloat32(0x0cc, true);
  sc[S.INST_TACH_RPM] = view.getFloat32(0x0d0, true);
  sc[S.INST_OIL_PSI] = view.getFloat32(0x0d4, true);
  sc[S.INST_OIL_TEMP_F] = view.getFloat32(0x0d8, true);
  sc[S.INST_CHT_F] = view.getFloat32(0x0dc, true);
  sc[S.INST_EGT_F] = view.getFloat32(0x0e0, true);
  sc[S.INST_FUEL_L_GAL] = view.getFloat32(0x0e4, true);
  sc[S.INST_FUEL_R_GAL] = view.getFloat32(0x0e8, true);
  sc[S.INST_FUEL_FLOW_GPH] = view.getFloat32(0x0ec, true);
  sc[S.INST_ROUGHNESS_G] = view.getFloat32(0x0f0, true);
  sc[S.INST_BUS_V] = view.getFloat32(0x0f4, true);
  sc[S.INST_AMMETER_A] = view.getFloat32(0x0f8, true);
  sc[S.INST_FLAPS_DEG] = view.getFloat32(0x0fc, true);
  sc[S.INST_OAT_C] = view.getFloat32(0x100, true);
  sc[S.INST_GPS_GS_KT] = view.getFloat32(0x104, true);
  sc[S.INST_GPS_TRK_DEG] = view.getFloat32(0x108, true);
  sc[S.INST_RADALT_FT] = view.getFloat32(0x10c, true);
  sc[S.INST_ILS_LOC_DOTS] = view.getFloat32(0x110, true);
  sc[S.INST_ILS_GS_DOTS] = view.getFloat32(0x114, true);
  sc[S.INST_VOR_CDI_DOTS] = view.getFloat32(0x118, true);
  sc[S.INST_DME_NM] = view.getFloat32(0x11c, true);

  // 0x120..0x12F
  const instFlags = view.getUint32(0x120, true);
  ui[U.INST_FLAGS] = instFlags;
  sc[S.VOR_RADIAL_DEG] = view.getFloat32(0x124, true);

  // 0x130..0x15F (12 x f32: Actuators)
  sc[S.ACT_AILERON] = view.getFloat32(0x130, true);
  sc[S.ACT_ELEVATOR] = view.getFloat32(0x134, true);
  sc[S.ACT_RUDDER] = view.getFloat32(0x138, true);
  sc[S.ACT_ELEVATOR_TRIM] = view.getFloat32(0x13c, true);
  sc[S.ACT_LEFT_BRAKE] = view.getFloat32(0x140, true);
  sc[S.ACT_RIGHT_BRAKE] = view.getFloat32(0x144, true);
  sc[S.ACT_THROTTLE] = view.getFloat32(0x148, true);
  sc[S.ACT_MIXTURE] = view.getFloat32(0x14c, true);
  sc[S.ACT_KOLLSMAN_INHG] = view.getFloat32(0x150, true);
  sc[S.ACT_COM_MHZ] = view.getFloat32(0x154, true);
  sc[S.ACT_NAV_MHZ] = view.getFloat32(0x158, true);
  sc[S.ACT_OBS_DEG] = view.getFloat32(0x15c, true);

  // 0x160..0x167
  ui[U.SQUAWK_CODE] = view.getUint16(0x160, true);
  ui[U.FLAPS_DETENT_DEG] = view.getUint8(0x162);
  ui[U.PRIMER_STROKES] = view.getUint8(0x163);
  const switchBits = view.getUint32(0x164, true);
  ui[U.SWITCH_BITS] = switchBits;

  // 0x168..0x1A7 (16 x f32: Voter / Pilot)
  sc[S.RAW_PITOT_IAS_KT] = view.getFloat32(0x168, true);
  sc[S.AERO_IAS_KT] = view.getFloat32(0x16c, true);
  sc[S.GPS_WIND_IAS_KT] = view.getFloat32(0x170, true);
  sc[S.EST_IAS_KT] = view.getFloat32(0x174, true);
  sc[S.EST_PITCH_DEG] = view.getFloat32(0x178, true);
  sc[S.EST_ROLL_DEG] = view.getFloat32(0x17c, true);
  sc[S.EST_HDG_DEG] = view.getFloat32(0x180, true);
  sc[S.EST_ALT_FT] = view.getFloat32(0x184, true);
  sc[S.EST_VSI_FPM] = view.getFloat32(0x188, true);
  sc[S.CARB_ICE_FRAC] = view.getFloat32(0x18c, true);
  sc[S.NAV_CDI_DOTS] = view.getFloat32(0x190, true);
  sc[S.NAV_GP_DOTS] = view.getFloat32(0x194, true);
  const cpaNm = view.getFloat32(0x198, true);
  const cpaTimeS = view.getFloat32(0x19c, true);
  const vecHdg = view.getFloat32(0x1a0, true);
  const vecAlt = view.getFloat32(0x1a4, true);
  sc[S.TRAFFIC_CPA_NM] = cpaNm;
  sc[S.TRAFFIC_CPA_TIME_S] = cpaTimeS;
  sc[S.VECTOR_HDG_MAG_DEG] = vecHdg;
  sc[S.VECTOR_ALT_FT] = vecAlt;

  // 0x1A8..0x1AF
  const pLo = view.getUint32(0x1a8, true);
  const pHi = view.getUint32(0x1ac, true);
  ui[U.PILOT_FLAGS_LO] = pLo;
  ui[U.PILOT_FLAGS_HI] = pHi;

  // 0x1B0..0x1B7
  const fccRedund = view.getUint8(0x1b0);
  const activeLane = view.getUint8(0x1b1);
  const laneHealth = view.getUint8(0x1b2);
  const adahrsHealth = view.getUint8(0x1b3);
  const gfcLat = view.getUint8(0x1b4);
  const gfcVert = view.getUint8(0x1b5);
  const gfcLatArmed = view.getUint8(0x1b6);
  const gfcVertArmed = view.getUint8(0x1b7);
  ui[U.FCC_REDUNDANCY_MODE] = fccRedund;
  ui[U.ACTIVE_LANE] = activeLane;
  ui[U.LANE_HEALTH_MASK] = laneHealth;
  ui[U.ADAHRS_HEALTH_MASK] = adahrsHealth;
  ui[U.GFC_LAT_MODE] = gfcLat;
  ui[U.GFC_VERT_MODE] = gfcVert;
  ui[U.GFC_LAT_ARMED] = gfcLatArmed;
  ui[U.GFC_VERT_ARMED] = gfcVertArmed;

  // 0x1B8..0x1BF
  ui[U.SCENARIO_INDEX] = view.getUint16(0x1b8, true);
  ui[U.WORLD_SEQ] = view.getUint16(0x1ba, true);
  ui[U.BT_SEQ] = view.getUint16(0x1bc, true);
  ui[U.TAXI_SEQ] = view.getUint16(0x1be, true);

  // 0x1D4..0x1D7
  const traconEnum = view.getUint8(0x1d4);
  const ssmPacked = view.getUint8(0x1d5);
  const tailBytes = view.getUint16(0x1d6, true);
  ui[U.TRACON_SECTOR_ENUM] = traconEnum;
  ui[U.ADAHRS_SSM_PACKED] = ssmPacked;
  ui[U.TAIL_BYTES] = tailBytes;

  // 0x1D8..0x1F7 (8 x f32: Examiner metrics)
  sc[S.MAX_IAS_KT] = view.getFloat32(0x1d8, true);
  sc[S.MAX_LOAD_G] = view.getFloat32(0x1dc, true);
  sc[S.MIN_LOAD_G] = view.getFloat32(0x1e0, true);
  sc[S.TAXI_CL_RMS_M] = view.getFloat32(0x1e4, true);
  sc[S.TAXI_MAX_STRAIGHT_KT] = view.getFloat32(0x1e8, true);
  sc[S.TAXI_MAX_TURN_KT] = view.getFloat32(0x1ec, true);
  sc[S.MIN_AIR_SEP_NM] = view.getFloat32(0x1f0, true);
  sc[S.MIN_GND_SEP_M] = view.getFloat32(0x1f4, true);

  // 0x1F8..0x1FF (8 B counts)
  const adsbCount = view.getUint16(0x1f8, true);
  const glidePts = view.getUint8(0x1fa);
  const cloudCnt = view.getUint8(0x1fb);
  const eventCnt = view.getUint8(0x1fc);
  const radioCnt = view.getUint8(0x1fd);
  const touchdownCnt = view.getUint8(0x1fe);
  const violationCnt = view.getUint8(0x1ff);
  ui[U.ADSB_COUNT] = adsbCount;
  ui[U.GLIDE_PTS] = glidePts;
  ui[U.CLOUD_CNT] = cloudCnt;
  ui[U.EVENT_CNT] = eventCnt;
  ui[U.RADIO_CNT] = radioCnt;
  ui[U.TOUCHDOWN_CNT] = touchdownCnt;
  ui[U.VIOLATION_CNT] = violationCnt;

  // 0x200..0x21F (32 B Phase 13 All-Weather & Surface State Block)
  sc[S.PRECIP_RATE] = view.getFloat32(0x200, true);
  sc[S.NEXRAD_DBZ] = view.getFloat32(0x204, true);
  sc[S.TURB_INTENSITY] = view.getFloat32(0x208, true);
  sc[S.CONVECTIVE_FPM] = view.getFloat32(0x20c, true);
  sc[S.LIGHTNING_INTENSITY] = view.getFloat32(0x210, true);
  sc[S.GEAR_STATIC_MU] = view.getFloat32(0x214, true);
  sc[S.DENSITY_ALT_FT] = view.getFloat32(0x218, true);
  const precipTypeIdx = view.getUint8(0x21c);
  const surfContamIdx = view.getUint8(0x21d);
  const runwayRcc = view.getUint8(0x21e);
  const isaDeltaTC = view.getInt8(0x21f);
  ui[U.PRECIP_TYPE] = precipTypeIdx;
  ui[U.SURFACE_CONTAM] = surfContamIdx;
  ui[U.RUNWAY_RCC] = runwayRcc;
  sc[S.ISA_DELTA_T_C] = isaDeltaTC;

  // Populate reusable liveFrame in-place (zero object allocation!)
  lf.sim_time_s = sc[S.SIM_TIME_S];
  lf.lat_deg = sc[S.LAT_DEG];
  lf.lon_deg = sc[S.LON_DEG];
  lf.alt_msl_ft = sc[S.ALT_MSL_FT];
  lf.alt_agl_ft = sc[S.ALT_AGL_FT];
  lf.heading_true_deg = sc[S.HEADING_TRUE_DEG];
  lf.pitch_deg = sc[S.PITCH_DEG];
  lf.roll_deg = sc[S.ROLL_DEG];
  lf.tas_kt = sc[S.TAS_KT];
  lf.ias_kt = sc[S.IAS_KT];
  lf.groundspeed_kt = sc[S.GROUNDSPEED_KT];
  lf.vertical_speed_fpm = sc[S.VS_FPM];
  lf.load_factor_g = sc[S.LOAD_G];
  lf.alpha_deg = sc[S.ALPHA_DEG];
  lf.rpm = sc[S.RPM];
  lf.oil_pressure_psi = sc[S.OIL_PSI];
  lf.oil_temp_f = sc[S.OIL_TEMP_F];
  lf.cht_f = sc[S.CHT_F];
  lf.egt_f = sc[S.EGT_F];
  lf.bus_voltage_v = sc[S.BUS_V];
  lf.ammeter_a = sc[S.AMMETER_A];
  lf.fuel_left_gal = sc[S.FUEL_L_GAL];
  lf.fuel_right_gal = sc[S.FUEL_R_GAL];
  lf.wind_from_deg = sc[S.WIND_FROM_DEG];
  lf.wind_speed_kt = sc[S.WIND_SPEED_KT];
  lf.visibility_sm = sc[S.VISIBILITY_SM];
  lf.ceiling_agl_ft = sc[S.CEILING_AGL_FT];
  lf.gross_weight_lbs = sc[S.GROSS_WT_LBS];
  lf.cg_x_in = sc[S.CG_X_IN];
  lf.airframe_ice_fraction = sc[S.AIRFRAME_ICE];
  lf.orographic_vertical_fpm = sc[S.OROGRAPHIC_FPM];
  lf.time_warp = sc[S.TIME_WARP];
  lf.fd_pitch_deg = sc[S.FD_PITCH_DEG];
  lf.fd_roll_deg = sc[S.FD_ROLL_DEG];
  lf.fd_active = (truthFlags & (1 << 20)) !== 0;

  lf.weight_on_wheels = (truthFlags & (1 << 0)) !== 0;
  lf.paused = (truthFlags & (1 << 1)) !== 0;
  lf.prop_windmilling = (truthFlags & (1 << 3)) !== 0;
  lf.runway_surface = RUNWAY_WIRE_SURFACES[rwySurfIdx] ?? "ASPHALT";
  lf.precip_type = PRECIP_TYPE_NAMES[precipTypeIdx] ?? "NONE";
  lf.precip_rate_norm = sc[S.PRECIP_RATE];
  lf.nexrad_dbz = sc[S.NEXRAD_DBZ];
  lf.turbulence_intensity = sc[S.TURB_INTENSITY];
  lf.convective_vertical_fpm = sc[S.CONVECTIVE_FPM];
  lf.lightning_intensity = sc[S.LIGHTNING_INTENSITY];
  lf.surface_contamination = SURFACE_CONTAM_NAMES[surfContamIdx] ?? "DRY";
  lf.runway_rcc = runwayRcc;
  lf.gear_static_friction = sc[S.GEAR_STATIC_MU];
  lf.density_altitude_ft = sc[S.DENSITY_ALT_FT];
  lf.isa_delta_t_c = isaDeltaTC;
  lf.scenario_index = ui[U.SCENARIO_INDEX];

  // Instruments
  inst.ias_kt = sc[S.INST_IAS_KT];
  inst.altimeter_ft = sc[S.INST_ALT_FT];
  inst.vsi_fpm = sc[S.INST_VSI_FPM];
  inst.attitude_pitch_deg = sc[S.INST_ATT_PITCH_DEG];
  inst.attitude_roll_deg = sc[S.INST_ATT_ROLL_DEG];
  inst.dg_heading_deg = sc[S.INST_DG_HDG_DEG];
  inst.vacuum_inhg = sc[S.INST_VAC_INHG];
  inst.turn_rate_dps = sc[S.INST_TURN_DPS];
  inst.slip_ball_norm = sc[S.INST_SLIP_NORM];
  inst.mag_compass_deg = sc[S.INST_MAG_HDG_DEG];
  inst.tach_rpm = sc[S.INST_TACH_RPM];
  inst.oil_pressure_psi = sc[S.INST_OIL_PSI];
  inst.oil_temp_f = sc[S.INST_OIL_TEMP_F];
  inst.cht_f = sc[S.INST_CHT_F];
  inst.egt_f = sc[S.INST_EGT_F];
  inst.fuel_left_gal = sc[S.INST_FUEL_L_GAL];
  inst.fuel_right_gal = sc[S.INST_FUEL_R_GAL];
  inst.fuel_flow_gph = sc[S.INST_FUEL_FLOW_GPH];
  inst.engine_roughness_g = sc[S.INST_ROUGHNESS_G];
  inst.bus_voltage_v = sc[S.INST_BUS_V];
  inst.ammeter_a = sc[S.INST_AMMETER_A];
  inst.flaps_position_deg = sc[S.INST_FLAPS_DEG];
  inst.oat_c = sc[S.INST_OAT_C];
  inst.gps_groundspeed_kt = sc[S.INST_GPS_GS_KT];
  inst.gps_track_deg = sc[S.INST_GPS_TRK_DEG];
  inst.radar_alt_agl_ft = sc[S.INST_RADALT_FT];
  inst.ils_loc_dots = sc[S.INST_ILS_LOC_DOTS];
  inst.ils_gs_dots = sc[S.INST_ILS_GS_DOTS];
  inst.vor_cdi_dots = sc[S.INST_VOR_CDI_DOTS];
  inst.dme_nm = sc[S.INST_DME_NM];
  inst.vor_radial_deg = sc[S.VOR_RADIAL_DEG];

  inst.avionics_powered = (instFlags & (1 << 0)) !== 0;
  inst.turn_coord_powered = (instFlags & (1 << 1)) !== 0;
  inst.low_volts_annunciator = (instFlags & (1 << 2)) !== 0;
  inst.engine_audible_firing = (instFlags & (1 << 3)) !== 0;
  inst.gps_valid = (instFlags & (1 << 4)) !== 0;
  inst.gps_waas_lpv_valid = (instFlags & (1 << 5)) !== 0;
  inst.runway_in_sight = (instFlags & (1 << 6)) !== 0;
  inst.radar_alt_valid = (instFlags & (1 << 7)) !== 0;
  inst.ils_valid = (instFlags & (1 << 8)) !== 0;
  inst.ils_gs_valid = (instFlags & (1 << 9)) !== 0;
  inst.vor_valid = (instFlags & (1 << 10)) !== 0;
  inst.stall_warning_horn = (instFlags & (1 << 11)) !== 0;
  inst.weight_on_wheels = (instFlags & (1 << 12)) !== 0;
  inst.vor_to_from = VOR_TO_FROM_VALUES[(instFlags >>> 13) & 0x3] ?? "OFF";
  inst.ils_ident = readFixedAscii(bytes, baseOffset + 0x128, 4);
  inst.vor_ident = readFixedAscii(bytes, baseOffset + 0x12c, 4);

  // Actuators
  act.aileron = sc[S.ACT_AILERON];
  act.elevator = sc[S.ACT_ELEVATOR];
  act.rudder = sc[S.ACT_RUDDER];
  act.elevator_trim = sc[S.ACT_ELEVATOR_TRIM];
  act.left_brake = sc[S.ACT_LEFT_BRAKE];
  act.right_brake = sc[S.ACT_RIGHT_BRAKE];
  act.throttle = sc[S.ACT_THROTTLE];
  act.mixture = sc[S.ACT_MIXTURE];
  act.kollsman_inhg = sc[S.ACT_KOLLSMAN_INHG];
  act.com_freq_mhz = sc[S.ACT_COM_MHZ];
  act.nav_freq_mhz = sc[S.ACT_NAV_MHZ];
  act.obs_deg = sc[S.ACT_OBS_DEG];
  act.squawk_code = ui[U.SQUAWK_CODE];
  act.flaps_detent_deg = ui[U.FLAPS_DETENT_DEG];
  act.primer_stroke_count = ui[U.PRIMER_STROKES];

  act.parking_brake = (switchBits & (1 << 0)) !== 0;
  act.carb_heat = (switchBits & (1 << 1)) !== 0;
  act.primer_locked = (switchBits & (1 << 2)) !== 0;
  act.master_bat = (switchBits & (1 << 3)) !== 0;
  act.master_alt = (switchBits & (1 << 4)) !== 0;
  act.avionics_master = (switchBits & (1 << 5)) !== 0;
  act.pitot_heat = (switchBits & (1 << 6)) !== 0;
  act.beacon_light = (switchBits & (1 << 7)) !== 0;
  act.nav_lights = (switchBits & (1 << 8)) !== 0;
  act.strobe_lights = (switchBits & (1 << 9)) !== 0;
  act.taxi_light = (switchBits & (1 << 10)) !== 0;
  act.landing_light = (switchBits & (1 << 11)) !== 0;
  act.esp_enabled = (switchBits & (1 << 12)) !== 0;
  act.starter_crank_lockout = (switchBits & (1 << 13)) !== 0;
  act.fuel_selector = FUEL_SELECTORS[(switchBits >>> 14) & 0x3] ?? "BOTH";
  act.magneto_switch = MAGNETO_POSITIONS[(switchBits >>> 16) & 0x7] ?? "OFF";

  // Pilot & Voter
  pilot.control_mode = (pLo & 1) !== 0 ? "MANUAL" : "AUTONOMOUS";
  pilot.phase = FLIGHT_PHASES[phaseEnum] ?? "ColdAndDark";
  pilot.unusual_attitude_recovery_active = (pLo & (1 << 1)) !== 0;
  pilot.pitot_fault_detected = (pLo & (1 << 2)) !== 0;
  pilot.vacuum_fault_detected = (pLo & (1 << 3)) !== 0;
  pilot.partial_panel_active = (pLo & (1 << 4)) !== 0;
  pilot.alternator_failed_detected = (pLo & (1 << 5)) !== 0;
  pilot.electrical_load_shed_active = (pLo & (1 << 6)) !== 0;
  pilot.inflight_carb_ice_detected = (pLo & (1 << 7)) !== 0;
  pilot.engine_failure_detected = (pLo & (1 << 8)) !== 0;
  pilot.engine_restart_attempted = (pLo & (1 << 9)) !== 0;
  pilot.engine_restarted = (pLo & (1 << 10)) !== 0;
  pilot.efato_triggered = (pLo & (1 << 11)) !== 0;
  pilot.efato_turnback_rejected = (pLo & (1 << 12)) !== 0;
  pilot.weather_diversion_active = (pLo & (1 << 13)) !== 0;
  pilot.ils_approach_active = (pLo & (1 << 14)) !== 0;
  pilot.ils_loc_captured = (pLo & (1 << 15)) !== 0;
  pilot.ils_gs_captured = (pLo & (1 << 16)) !== 0;
  pilot.cruise_mixture_leaned = (pLo & (1 << 17)) !== 0;
  pilot.static_port_fault_detected = (pLo & (1 << 18)) !== 0;
  pilot.low_oil_pressure_inflight_detected = (pLo & (1 << 19)) !== 0;
  pilot.flaps_inoperable_detected = (pLo & (1 << 20)) !== 0;
  pilot.water_ditching_active = (pLo & (1 << 21)) !== 0;
  pilot.electrical_blackout_detected = (pLo & (1 << 22)) !== 0;
  pilot.holding_active = (pLo & (1 << 23)) !== 0;
  pilot.bravo_cleared = (pLo & (1 << 24)) !== 0;
  pilot.airspace_reroute_active = (pLo & (1 << 25)) !== 0;
  pilot.lpv_downgraded_to_lnav = (pLo & (1 << 26)) !== 0;
  pilot.missed_approach_hold_active = (pLo & (1 << 27)) !== 0;
  pilot.airframe_icing_detected = (pLo & (1 << 28)) !== 0;
  pilot.icing_escape_active = (pLo & (1 << 29)) !== 0;
  pilot.mountain_wave_escape_active = (pLo & (1 << 30)) !== 0;
  pilot.fuel_balance_active = (pLo & (1 << 31)) !== 0;

  pilot.wb_within_envelope = (pHi & (1 << 0)) !== 0;
  pilot.radar_vectors_active = (pHi & (1 << 1)) !== 0;
  pilot.traffic_avoidance_active = (pHi & (1 << 2)) !== 0;
  pilot.ground_traffic_yield_active = (pHi & (1 << 3)) !== 0;
  voter.pitot_blocked = (pHi & (1 << 4)) !== 0;
  voter.pitot_heat_recommended = (pHi & (1 << 5)) !== 0;
  voter.vacuum_gyro_failed = (pHi & (1 << 6)) !== 0;
  voter.static_port_blocked = (pHi & (1 << 7)) !== 0;
  voter.partial_panel_active = pilot.partial_panel_active;
  pilot.field_ops_mode = FIELD_OPS_MODES[(pHi >>> 8) & 0x3] ?? "NORMAL";
  voter.nav_position_source = NAV_POS_SOURCES[(pHi >>> 10) & 0x3] ?? "GPS";
  pilot.nav_cdi_source = NAV_CDI_SOURCES[(pHi >>> 12) & 0x7] ?? "GPS";
  pilot.traffic_alert_level = TRAFFIC_ALERT_LEVELS[(pHi >>> 15) & 0x3] ?? "NONE";
  pilot.storm_avoidance_active = (pHi & (1 << 18)) !== 0;
  pilot.turbulence_va_mode_active = (pHi & (1 << 19)) !== 0;
  pilot.cold_temp_corr_active = (pHi & (1 << 20)) !== 0;
  pilot.thermal_cooling_climb_active = (pHi & (1 << 21)) !== 0;
  pilot.antiskid_active = (pHi & (1 << 22)) !== 0;
  pilot.cold_warmup_hold_active = (pHi & (1 << 23)) !== 0;

  voter.raw_pitot_ias_kt = sc[S.RAW_PITOT_IAS_KT];
  voter.aero_ias_kt = sc[S.AERO_IAS_KT];
  voter.gps_wind_ias_kt = sc[S.GPS_WIND_IAS_KT];
  voter.estimated_ias_kt = sc[S.EST_IAS_KT];
  voter.estimated_pitch_deg = sc[S.EST_PITCH_DEG];
  voter.estimated_roll_deg = sc[S.EST_ROLL_DEG];
  voter.estimated_heading_true_deg = sc[S.EST_HDG_DEG];
  voter.estimated_alt_msl_ft = sc[S.EST_ALT_FT];
  voter.estimated_vsi_fpm = sc[S.EST_VSI_FPM];
  voter.wind_from_true_deg = sc[S.WIND_FROM_DEG];
  voter.wind_speed_kt = sc[S.WIND_SPEED_KT];

  pilot.nav_cdi_dots = sc[S.NAV_CDI_DOTS];
  pilot.nav_gp_dots = sc[S.NAV_GP_DOTS];
  pilot.traffic_cpa_nm = cpaNm >= 0 ? cpaNm : null;
  pilot.traffic_cpa_time_s = cpaTimeS >= 0 ? cpaTimeS : null;
  pilot.vector_heading_mag_deg = vecHdg >= 0 ? vecHdg : null;
  pilot.vector_alt_msl_ft = vecAlt >= 0 ? vecAlt : null;

  // Phase 12 Triplex FCC & GFC-500 status
  fcc.redundancy_mode = FCC_REDUNDANCY_MODES[fccRedund] ?? "TRIPLEX";
  fcc.active_lane = FCC_LANES[activeLane] ?? "A";
  fcc.lane_health_mask = laneHealth;
  fcc.adahrs_health_mask = adahrsHealth;
  fcc.adahrs_ssm[0] = ARINC_SSM_NAMES[ssmPacked & 0x3] ?? "NO";
  fcc.adahrs_ssm[1] = ARINC_SSM_NAMES[(ssmPacked >>> 2) & 0x3] ?? "NO";
  fcc.adahrs_ssm[2] = ARINC_SSM_NAMES[(ssmPacked >>> 4) & 0x3] ?? "NO";
  fcc.gfc_lat_mode = GFC_LAT_MODES[gfcLat] ?? "NONE";
  fcc.gfc_vert_mode = GFC_VERT_MODES[gfcVert] ?? "NONE";
  fcc.gfc_lat_armed = GFC_LAT_MODES[gfcLatArmed] ?? "NONE";
  fcc.gfc_vert_armed = GFC_VERT_MODES[gfcVertArmed] ?? "NONE";
  fcc.fd_active = lf.fd_active;
  fcc.fd_pitch_deg = sc[S.FD_PITCH_DEG];
  fcc.fd_roll_deg = sc[S.FD_ROLL_DEG];
  fcc.esp_enabled = act.esp_enabled;
  fcc.esp_intervening = (pHi & (1 << 17)) !== 0;

  // Airport / Runway strings & TRACON
  pilot.departure_icao = readFixedAscii(bytes, baseOffset + 0x1c0, 4) || pilot.departure_icao;
  pilot.destination_icao = readFixedAscii(bytes, baseOffset + 0x1c4, 4) || pilot.destination_icao;
  const divIcao = readFixedAscii(bytes, baseOffset + 0x1c8, 4);
  pilot.diversion_airport_icao = divIcao || null;
  pilot.destination_runway_id = readFixedAscii(bytes, baseOffset + 0x1cc, 4) || pilot.destination_runway_id;
  const divRwy = readFixedAscii(bytes, baseOffset + 0x1d0, 4);
  pilot.diversion_runway_id = divRwy || null;
  pilot.active_tracon_sector = TRACON_SECTOR_IDS[traconEnum] ?? "";

  // Checkride scalars & milestone bits
  cr.duration_s = sc[S.SIM_TIME_S];
  cr.score = sc[S.CHECKRIDE_SCORE];
  cr.passed = (truthFlags & (1 << 7)) !== 0;
  cr.started_cold_and_dark = (truthFlags & (1 << 8)) !== 0;
  cr.engine_started = (truthFlags & (1 << 9)) !== 0;
  cr.took_off = (truthFlags & (1 << 10)) !== 0;
  cr.landed_on_runway = (truthFlags & (1 << 11)) !== 0;
  cr.exited_runway = (truthFlags & (1 << 12)) !== 0;
  cr.returned_to_parking = (truthFlags & (1 << 13)) !== 0;
  cr.shutdown_secured = (truthFlags & (1 << 14)) !== 0;
  cr.runup_mag_right_checked = (truthFlags & (1 << 15)) !== 0;
  cr.runup_mag_left_checked = (truthFlags & (1 << 16)) !== 0;
  cr.runup_carb_heat_checked = (truthFlags & (1 << 17)) !== 0;
  cr.carb_heat_used_on_approach = (truthFlags & (1 << 18)) !== 0;
  cr.high_da_mixture_leaned = (truthFlags & (1 << 19)) !== 0;
  cr.max_ias_kt = sc[S.MAX_IAS_KT];
  cr.max_load_factor_g = sc[S.MAX_LOAD_G];
  cr.min_load_factor_g = sc[S.MIN_LOAD_G];
  cr.taxi_centerline_rms_m = sc[S.TAXI_CL_RMS_M];
  cr.taxi_max_straight_kt = sc[S.TAXI_MAX_STRAIGHT_KT];
  cr.taxi_max_turn_kt = sc[S.TAXI_MAX_TURN_KT];
  cr.min_airborne_traffic_sep_nm = sc[S.MIN_AIR_SEP_NM];
  cr.min_ground_traffic_sep_m = sc[S.MIN_GND_SEP_M];

  // Active faults mask (29 bits)
  faults.carb_ice = (faultsMask & (1 << 0)) !== 0;
  faults.carb_ice_fraction = sc[S.CARB_ICE_FRAC];
  faults.pitot_blocked = (faultsMask & (1 << 1)) !== 0;
  faults.vacuum_pump_failed = (faultsMask & (1 << 2)) !== 0;
  faults.alternator_failed = (faultsMask & (1 << 3)) !== 0;
  faults.engine_seized = (faultsMask & (1 << 4)) !== 0;
  faults.coastal_fog = (faultsMask & (1 << 5)) !== 0;
  faults.runway_incursion = (faultsMask & (1 << 6)) !== 0;
  faults.static_port_blocked = (faultsMask & (1 << 7)) !== 0;
  faults.oil_pump_failed = (faultsMask & (1 << 8)) !== 0;
  faults.flaps_inoperable = (faultsMask & (1 << 9)) !== 0;
  faults.microburst_active = (faultsMask & (1 << 10)) !== 0;
  faults.crosswind_gale = (faultsMask & (1 << 11)) !== 0;
  faults.gps_failed = (faultsMask & (1 << 12)) !== 0;
  faults.waas_lpv_degraded = (faultsMask & (1 << 13)) !== 0;
  faults.deny_bravo_active = (faultsMask & (1 << 14)) !== 0;
  faults.airframe_ice_active = (faultsMask & (1 << 15)) !== 0;
  faults.fuel_leak_active = (faultsMask & (1 << 16)) !== 0;
  faults.wet_runway_active = (faultsMask & (1 << 17)) !== 0;
  faults.enroute_traffic_conflict = (faultsMask & (1 << 18)) !== 0;
  faults.atc_radar_vector_active = (faultsMask & (1 << 19)) !== 0;
  faults.ground_taxi_conflict = (faultsMask & (1 << 20)) !== 0;
  faults.fault_fcc_lane_a = (faultsMask & (1 << 21)) !== 0;
  faults.fault_fcc_lane_b = (faultsMask & (1 << 22)) !== 0;
  faults.fault_fcc_lane_c = (faultsMask & (1 << 23)) !== 0;
  faults.thunderstorm_cell_active = (faultsMask & (1 << 24)) !== 0;
  faults.freezing_rain_active = (faultsMask & (1 << 25)) !== 0;
  faults.blizzard_snow_active = (faultsMask & (1 << 26)) !== 0;
  faults.extreme_heatwave_active = (faultsMask & (1 << 27)) !== 0;
  faults.arctic_deep_freeze_active = (faultsMask & (1 << 28)) !== 0;

  // Reset transient per-frame lists unconditionally before parsing TLV tail so corrupt frames
  // missing TLV payloads never leak stale prior-frame items.
  void adsbCount;
  void glidePts;
  void cloudCnt;
  if (outStore.adsbCount !== 0) {
    outStore.adsbCount = 0;
    outStore.adsbVersion++;
  }
  lf.adsb_targets.length = 0;
  if (outStore.glideRingCount !== 0) {
    outStore.glideRingCount = 0;
    outStore.glideRingVersion++;
  }
  lf.glide_footprint_ring.length = 0;
  if (outStore.cloudCount !== 0) {
    outStore.cloudCount = 0;
    outStore.cloudVersion++;
  }
  lf.weather_clouds.length = 0;

  // Parse sequence-gated TLV tail (0x220 .. 0x220 + tailBytes)
  const isKeyframe = (hdrFlags & LSFB_FLAG_KEYFRAME_FULL_TLV) !== 0;
  const maxAvailableTail = Math.max(0, bytes.byteLength - baseOffset - LSFB_HEADER_BYTES);
  const clampedTailBytes = Math.min(tailBytes, maxAvailableTail);
  let ptr = LSFB_HEADER_BYTES;
  const endPtr = LSFB_HEADER_BYTES + clampedTailBytes;

  while (ptr + 8 <= endPtr) {
    const tag = view.getUint16(ptr, true);
    const count = view.getUint16(ptr + 2, true);
    const byteLen = view.getUint32(ptr + 4, true);
    ptr += 8;
    const payloadEnd = Math.min(endPtr, ptr + byteLen);
    const payloadAbs = baseOffset + ptr;

    if (tag === LSFB_TAG_ADSB) {
      const n = Math.min(count, Math.floor((payloadEnd - ptr) / 48), outStore.adsbPool.length);
      lf.adsb_targets.length = 0;
      for (let i = 0; i < n; i++) {
        const recOff = ptr + i * 48;
        const absOff = baseOffset + recOff;
        const dst = outStore.adsbPool[i];
        dst.lat_deg = view.getFloat64(recOff, true);
        dst.lon_deg = view.getFloat64(recOff + 8, true);
        dst.alt_msl_ft = view.getFloat32(recOff + 16, true);
        dst.groundspeed_kt = view.getFloat32(recOff + 20, true);
        dst.track_deg = view.getFloat32(recOff + 24, true);
        dst.vertical_rate_fpm = view.getFloat32(recOff + 28, true);
        dst.icao_hex = readFixedAscii(bytes, absOff + 32, 6);
        dst.on_ground = view.getUint8(recOff + 38) !== 0;
        const threatIdx = view.getUint8(recOff + 39);
        dst.threat_level = TRAFFIC_ALERT_LEVELS[threatIdx] ?? "NONE";
        dst.callsign = readFixedAscii(bytes, absOff + 40, 8);
        lf.adsb_targets.push(dst);
      }
      outStore.adsbCount = n;
      outStore.adsbVersion++;
    } else if (tag === LSFB_TAG_GLIDE_RING) {
      const n = Math.min(count, Math.floor((payloadEnd - ptr) / 8), outStore.glideRingBuf.length / 2);
      lf.glide_footprint_ring.length = 0;
      for (let i = 0; i < n; i++) {
        const recOff = ptr + i * 8;
        const lat = view.getFloat32(recOff, true);
        const lon = view.getFloat32(recOff + 4, true);
        outStore.glideRingBuf[i * 2] = lat;
        outStore.glideRingBuf[i * 2 + 1] = lon;
        lf.glide_footprint_ring.push([lat, lon]);
      }
      outStore.glideRingCount = n;
      outStore.glideRingVersion++;
    } else if (tag === LSFB_TAG_CLOUDS) {
      const n = Math.min(
        count,
        Math.floor((payloadEnd - ptr) / LSFB_CLOUD_ENTRY_BYTES),
        outStore.cloudPool.length
      );
      lf.weather_clouds.length = 0;
      for (let i = 0; i < n; i++) {
        const recOff = ptr + i * LSFB_CLOUD_ENTRY_BYTES;
        const absOff = baseOffset + recOff;
        const dst = outStore.cloudPool[i];
        dst.name = readFixedAscii(bytes, absOff, 16);
        dst.center_lat_deg = view.getFloat32(recOff + 16, true);
        dst.center_lon_deg = view.getFloat32(recOff + 20, true);
        dst.radius_nm = view.getFloat32(recOff + 24, true);
        dst.cloud_base_msl_ft = view.getFloat32(recOff + 28, true);
        dst.cloud_top_msl_ft = view.getFloat32(recOff + 32, true);
        dst.visibility_sm = view.getFloat32(recOff + 36, true);
        dst.precip_rate_norm = view.getFloat32(recOff + 40, true);
        dst.nexrad_dbz = view.getFloat32(recOff + 44, true);
        dst.drift_heading_deg = view.getFloat32(recOff + 48, true);
        dst.drift_speed_kt = view.getFloat32(recOff + 52, true);
        dst.lightning_intensity = view.getFloat32(recOff + 56, true);
        const cPrecipIdx = view.getUint8(recOff + 60);
        dst.precip_type = PRECIP_TYPE_NAMES[cPrecipIdx] ?? "NONE";
        dst.is_convective = view.getUint8(recOff + 61) !== 0;
        dst.hail_likely = view.getUint8(recOff + 62) !== 0;
        lf.weather_clouds.push(dst);
      }
      outStore.cloudCount = n;
      outStore.cloudVersion++;
    } else if (tag === LSFB_TAG_EVENTS) {
      if (isKeyframe) {
        outStore.eventsLog.length = 0;
      }
      let p = ptr;
      for (let i = 0; i < count && p + 2 <= payloadEnd; i++) {
        const len = view.getUint16(p, true);
        p += 2;
        if (p + len > payloadEnd) break;
        const ev = readUtf8(bytes, baseOffset + p, len);
        p += len;
        outStore.eventsLog.push(ev);
      }
      if (outStore.eventsLog.length > 200) {
        outStore.eventsLog.splice(0, outStore.eventsLog.length - 200);
      }
      lf.events = outStore.eventsLog;
    } else if (tag === LSFB_TAG_RADIO) {
      if (isKeyframe) {
        outStore.radioLog.length = 0;
      }
      let p = ptr;
      for (let i = 0; i < count && p + 48 <= payloadEnd; i++) {
        const simTimeS = view.getFloat64(p, true);
        const freqMhz = view.getFloat32(p + 8, true);
        const dir: RadioDirection = view.getUint8(p + 12) === 0 ? "TX" : "RX";
        const intentIdx = view.getUint8(p + 13);
        const tlen = view.getUint16(p + 14, true);
        const sender = readFixedAscii(bytes, baseOffset + p + 16, 16);
        const recipient = readFixedAscii(bytes, baseOffset + p + 32, 16);
        p += 48;
        if (p + tlen > payloadEnd) break;
        const phraseology = readUtf8(bytes, baseOffset + p, tlen);
        p += tlen;
        outStore.radioLog.push({
          sim_time_s: simTimeS,
          direction: dir,
          freq_mhz: freqMhz,
          sender,
          recipient,
          intent: RADIO_INTENTS[intentIdx] ?? "CTAF_ADVISORY",
          phraseology,
        });
      }
      if (outStore.radioLog.length > 250) {
        outStore.radioLog.splice(0, outStore.radioLog.length - 250);
      }
      lf.radio_log = outStore.radioLog;
    } else if (tag === LSFB_TAG_PATHS_AND_STRINGS) {
      let p = ptr;
      const readStr16 = (): string => {
        if (p + 2 > payloadEnd) return "";
        const len = view.getUint16(p, true);
        p += 2;
        if (p + len > payloadEnd) {
          p = payloadEnd;
          return "";
        }
        const s = readUtf8(bytes, baseOffset + p, len);
        p += len;
        return s;
      };
      const readStrList = (dst: string[]): string[] => {
        if (p + 1 > payloadEnd) return dst;
        const n = view.getUint8(p);
        p += 1;
        dst.length = 0;
        for (let i = 0; i < n && p + 2 <= payloadEnd; i++) {
          dst.push(readStr16());
        }
        return dst;
      };

      const scenarioId = readStr16();
      if (scenarioId) lf.scenario_id = scenarioId;
      pilot.active_waypoint = readStr16();
      pilot.active_checklist = parseChecklistId(readStr16());
      pilot.active_node = readStr16();
      pilot.outcome = parseMissionOutcome(readStr16());
      pilot.abort_reason = parseAbortReason(readStr16());
      const activeProc = readStr16();
      pilot.active_procedure_id = activeProc || null;
      pilot.holding_fix = readStr16();
      pilot.holding_entry_type = parseHoldingEntryType(readStr16());
      const emergSite = readStr16();
      pilot.emergency_landing_site_id = emergSite || null;
      pilot.traffic_threat_callsign = readStr16();
      readStrList(pilot.bt_active_path);
      readStrList(pilot.assigned_taxi_route);
      readStrList(pilot.active_taxi_route);
    } else if (tag === LSFB_TAG_CHECKRIDE_FULL) {
      let p = ptr;
      outStore.touchdowns.length = 0;
      for (let i = 0; i < touchdownCnt && p + 32 <= payloadEnd; i++) {
        outStore.touchdowns.push({
          sim_time_s: view.getFloat64(p, true),
          along_m: view.getFloat32(p + 8, true),
          cross_m: view.getFloat32(p + 12, true),
          sink_rate_fpm: view.getFloat32(p + 16, true),
          crab_deg: view.getFloat32(p + 20, true),
          ias_kt: view.getFloat32(p + 24, true),
          runway_end_id: normalizeTouchdownRunwayEndId(readFixedAscii(bytes, baseOffset + p + 28, 4)),
        });
        p += 32;
      }
      outStore.violations.length = 0;
      for (let i = 0; i < violationCnt && p + 20 <= payloadEnd; i++) {
        const simTimeS = view.getFloat64(p, true);
        const measured = view.getFloat32(p + 8, true);
        const limit = view.getFloat32(p + 12, true);
        const sev = view.getUint8(p + 16);
        const clen = view.getUint8(p + 17);
        const mlen = view.getUint16(p + 18, true);
        p += 20;
        if (p + clen + mlen > payloadEnd) break;
        const code = parseCheckrideViolationCode(readUtf8(bytes, baseOffset + p, clen));
        p += clen;
        const message = readUtf8(bytes, baseOffset + p, mlen);
        p += mlen;
        const severity: ViolationSeverity = sev === 1 ? "CRITICAL" : "WARNING";
        outStore.violations.push({
          sim_time_s: simTimeS,
          measured,
          limit,
          severity,
          code,
          message,
        });
      }
      cr.touchdowns = outStore.touchdowns;
      cr.violations = outStore.violations;
    } else if (payloadAbs < 0) {
      // unreachable guard
      break;
    }

    ptr = payloadEnd;
  }

  if (commitMode === "commit") {
    outStore.commitBinaryFrame();
  }
  return LSFB_HEADER_BYTES + clampedTailBytes;
}

class BinaryReader {
  private readonly bytes: Uint8Array;
  private readonly view: DataView;
  pos = 0;

  constructor(buf: ArrayBuffer | Uint8Array, byteOffset = 0, byteLength?: number) {
    const raw = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
    const len = byteLength ?? raw.byteLength - byteOffset;
    this.bytes = raw.subarray(byteOffset, byteOffset + len);
    this.view = new DataView(this.bytes.buffer, this.bytes.byteOffset, this.bytes.byteLength);
  }

  get length(): number {
    return this.bytes.byteLength;
  }

  seek(offset: number): void {
    if (offset < 0 || offset > this.bytes.byteLength) {
      throw new Error(`BinaryReader seek out of bounds: ${offset}`);
    }
    this.pos = offset;
  }

  u8(): number {
    const v = this.view.getUint8(this.pos);
    this.pos += 1;
    return v;
  }

  u16(): number {
    const v = this.view.getUint16(this.pos, true);
    this.pos += 2;
    return v;
  }

  i16(): number {
    const v = this.view.getInt16(this.pos, true);
    this.pos += 2;
    return v;
  }

  u32(): number {
    const v = this.view.getUint32(this.pos, true);
    this.pos += 4;
    return v;
  }

  u64(): number {
    const lo = this.view.getUint32(this.pos, true);
    const hi = this.view.getUint32(this.pos + 4, true);
    this.pos += 8;
    return hi * 4294967296 + lo;
  }

  f32(): number {
    const v = this.view.getFloat32(this.pos, true);
    this.pos += 4;
    return v;
  }

  f64(): number {
    const v = this.view.getFloat64(this.pos, true);
    this.pos += 8;
    return v;
  }

  private ensureAvailable(len: number, label: string): void {
    if (!Number.isInteger(len) || len < 0 || this.pos + len > this.bytes.byteLength) {
      throw new Error(
        `BinaryReader ${label} out of bounds: need ${len} bytes at ${this.pos} of ${this.bytes.byteLength}`
      );
    }
  }

  fixedAscii(width: number): string {
    this.ensureAvailable(width, "fixedAscii");
    const s = readFixedAscii(this.bytes, this.pos, width);
    this.pos += width;
    return s;
  }

  str16(): string {
    const len = this.u16();
    this.ensureAvailable(len, "str16");
    const s = readUtf8(this.bytes, this.pos, len);
    this.pos += len;
    return s;
  }

  str8(): string {
    const len = this.u8();
    this.ensureAvailable(len, "str8");
    const s = readUtf8(this.bytes, this.pos, len);
    this.pos += len;
    return s;
  }

  optF32(): number | null {
    const present = this.u8() !== 0;
    return present ? this.f32() : null;
  }

  subBytes(len: number): Uint8Array {
    this.ensureAvailable(len, "subBytes");
    const copy = this.bytes.slice(this.pos, this.pos + len);
    this.pos += len;
    return copy;
  }
}

function readHoldingPattern(r: BinaryReader): HoldingPatternData {
  const fix_name = r.str8();
  const fix_lat_deg = r.f64();
  const fix_lon_deg = r.f64();
  const inbound_course_true_deg = r.f32();
  const inbound_course_mag_deg = r.f32();
  const turn_direction: LateralDirection = r.u8() === 1 ? "LEFT" : "RIGHT";
  const leg_time_s = r.f32();
  const leg_length_nm = r.optF32();
  const min_alt_msl_ft = r.f32();
  const nav_source = HOLDING_NAV_SOURCES[r.u8()] ?? "GPS";
  const vorIdent = r.str8();
  const vor_freq_mhz = r.optF32();
  return {
    fix_name,
    fix_lat_deg,
    fix_lon_deg,
    inbound_course_true_deg,
    inbound_course_mag_deg,
    turn_direction,
    leg_time_s,
    leg_length_nm,
    min_alt_msl_ft,
    nav_source,
    vor_ident: vorIdent || null,
    vor_freq_mhz,
  };
}

function readProcedure(r: BinaryReader): ProcedureData {
  const id = r.str16();
  const airport_icao = r.fixedAscii(4);
  const runway_end_id = r.str8();
  const appIdx = r.u8();
  const approach_type = APPROACH_TYPES[appIdx] ?? "RNAV_LPV";
  const title = r.str16();
  const final_course_true_deg = r.f32();
  const final_course_mag_deg = r.f32();
  const glidepath_deg = r.f32();
  const da_msl_ft = r.optF32();
  const mda_msl_ft = r.optF32();
  const min_vis_sm = r.f32();
  const vorIdent = r.str8();
  const vor_freq_mhz = r.optF32();
  const vor_to_from_final: VorToFrom = VOR_TO_FROM_VALUES[r.u8()] ?? "OFF";

  const readFixes = (): ApproachFixData[] => {
    const n = r.u16();
    const out: ApproachFixData[] = [];
    for (let i = 0; i < n; i++) {
      out.push({
        name: r.str8(),
        lat_deg: r.f64(),
        lon_deg: r.f64(),
        role: parseApproachFixRole(r.str8()),
        min_alt_msl_ft: r.f32(),
        dme_nm: r.optF32(),
      });
    }
    return out;
  };

  const iaf_fixes = readFixes();
  const final_legs = readFixes();
  const missed_hold = readHoldingPattern(r);
  const hasIafHold = r.u8() !== 0;
  const iaf_hold = hasIafHold ? readHoldingPattern(r) : null;

  return {
    id,
    airport_icao,
    runway_end_id,
    approach_type,
    title,
    iaf_fixes,
    final_legs,
    final_course_true_deg,
    final_course_mag_deg,
    glidepath_deg,
    da_msl_ft,
    mda_msl_ft,
    min_vis_sm,
    vor_ident: vorIdent || null,
    vor_freq_mhz,
    vor_to_from_final,
    iaf_hold,
    missed_hold,
  };
}

/**
 * Decode an LSWB v5 binary static world payload (`GET /api/world.bin` or embedded inside `LSRB` v5).
 */
export function decodeLswbWorld(buf: ArrayBuffer | Uint8Array): WorldData {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  if (bytes.byteLength < LSWB_HEADER_BYTES + 9 * 8) {
    throw new Error(`LSWB buffer too small (${bytes.byteLength} B)`);
  }
  if (!matchMagic(bytes, 0, 0x4c, 0x53, 0x57, 0x42)) {
    throw new Error("Invalid LSWB magic header");
  }

  const r = new BinaryReader(bytes);
  r.pos = 4;
  const version = r.u16();
  if (version !== LSRB_PROTOCOL_VERSION) {
    throw new Error(
      `Unsupported LSWB protocol version ${version} (expected v${LSRB_PROTOCOL_VERSION})`
    );
  }
  const world_seq = r.u16();
  const origin_lat_deg = r.f64();
  const origin_lon_deg = r.f64();
  const origin_elev_ft = r.f32();
  const origin_icao = r.fixedAscii(4);

  const sections: { offset: number; count: number }[] = [];
  for (let i = 0; i < 9; i++) {
    sections.push({ offset: r.u32(), count: r.u32() });
  }

  // Section 0: airports
  r.seek(sections[0].offset);
  const airports: AirportData[] = [];
  for (let a = 0; a < sections[0].count; a++) {
    const icao = r.fixedAscii(4);
    const name = r.str16();
    const ref_lat_deg = r.f64();
    const ref_lon_deg = r.f64();
    const elevation_ft = r.f32();
    const _magVar = r.f32();
    const _patAlt = r.f32();
    const _towered = r.u8();
    const _airspaceClass = r.str8();
    const _atis = r.optF32();
    const _gnd = r.optF32();
    const _twr = r.optF32();
    const _ctaf = r.optF32();
    const _app = r.optF32();
    void _magVar;
    void _patAlt;
    void _towered;
    void _airspaceClass;
    void _atis;
    void _gnd;
    void _twr;
    void _ctaf;
    void _app;

    const rwyCount = r.u16();
    const runways: RunwayData[] = [];
    for (let j = 0; j < rwyCount; j++) {
      const id = r.str8();
      const length_ft = r.f32();
      const width_ft = r.f32();
      const surface = parseSurfaceType(r.str8(), "ASPHALT");

      const readThreshold = (): RunwayThresholdData => {
        const tid = r.str8();
        const lat_deg = r.f64();
        const lon_deg = r.f64();
        const thrElevFt = r.f32();
        const heading_true_deg = r.f32();
        const heading_mag_deg = r.f32();
        const _displacedM = r.f32();
        void _displacedM;
        const traffic_pattern: LateralDirection = r.u8() === 1 ? "RIGHT" : "LEFT";
        const hasPapi = r.u8() !== 0;
        const papiSide: LateralDirection | undefined = hasPapi
          ? (r.u8() === 1 ? "RIGHT" : "LEFT")
          : undefined;
        const papi = hasPapi
          ? {
              lat_deg: r.f64(),
              lon_deg: r.f64(),
              glidepath_deg: r.f32(),
              side: papiSide!,
              along_m: r.f32(),
            }
          : null;
        const hasIls = r.u8() !== 0;
        let ils: RunwayThresholdData["ils"] = null;
        if (hasIls) {
          const ident = r.str8();
          const freq_mhz = r.f32();
          const course_true_deg = r.f32();
          const _courseMag = r.f32();
          const glideslope_deg = r.f32();
          const _locLat = r.f64();
          const _locLon = r.f64();
          const _gsLat = r.f64();
          const _gsLon = r.f64();
          const _gsElev = r.f32();
          const _rangeNm = r.f32();
          void _courseMag;
          void _locLat;
          void _locLon;
          void _gsLat;
          void _gsLon;
          void _gsElev;
          void _rangeNm;
          ils = { ident, freq_mhz, course_true_deg, glideslope_deg };
        }
        return {
          id: tid,
          lat_deg,
          lon_deg,
          elevation_ft: thrElevFt,
          heading_true_deg,
          heading_mag_deg,
          traffic_pattern,
          papi,
          ils,
        };
      };

      const end_a = readThreshold();
      const end_b = readThreshold();
      runways.push({ id, length_ft, width_ft, surface, end_a, end_b });
    }

    const nodeCount = r.u16();
    const nodes: AirportNodeData[] = [];
    for (let j = 0; j < nodeCount; j++) {
      const nid = r.str8();
      const ntIdx = r.u8();
      const lat_deg = r.f64();
      const lon_deg = r.f64();
      const heading_deg = r.optF32();
      const nname = r.str8();
      const rwyId = r.str8();
      nodes.push({
        id: nid,
        node_type: NODE_TYPES[ntIdx] ?? "TAXIWAY",
        lat_deg,
        lon_deg,
        heading_deg,
        name: nname,
        runway_id: rwyId || null,
      });
    }

    const edgeCount = r.u16();
    const edges: AirportData["edges"] = [];
    for (let j = 0; j < edgeCount; j++) {
      const u = r.str8();
      const v = r.str8();
      const ename = r.str8();
      const width_m = r.f32();
      const _maxSpd = r.f32();
      void _maxSpd;
      const flags = r.u8();
      edges.push({
        u,
        v,
        name: ename,
        width_m,
        is_runway: (flags & 2) !== 0,
      });
    }

    airports.push({
      icao,
      name,
      ref_lat_deg,
      ref_lon_deg,
      elevation_ft,
      nodes,
      edges,
      runways,
    });
  }

  // Section 1: emergency_fields
  r.seek(sections[1].offset);
  const emergency_fields: EmergencyFieldData[] = [];
  for (let i = 0; i < sections[1].count; i++) {
    emergency_fields.push({
      id: r.str8(),
      name: r.str16(),
      lat_deg: r.f64(),
      lon_deg: r.f64(),
      elevation_ft: r.f32(),
      heading_true_deg: r.f32(),
      length_ft: r.f32(),
      width_ft: r.f32(),
      surface: parseSurfaceType(r.str8(), "AG_FIELD"),
    });
  }

  // Section 2: terrain_patches
  r.seek(sections[2].offset);
  const patches: TerrainPatchData[] = [];
  for (let i = 0; i < sections[2].count; i++) {
    const pid = r.str8();
    const lod: TerrainLod = r.u8() === 1 ? "local" : "regional";
    const lat_min_deg = r.f64();
    const lat_max_deg = r.f64();
    const lon_min_deg = r.f64();
    const lon_max_deg = r.f64();
    const n_lat = r.u16();
    const n_lon = r.u16();
    const nCells = n_lat * n_lon;
    const elevBytes = nCells * 2;
    if (r.pos + elevBytes > bytes.byteLength) {
      throw new Error(
        `LSWB terrain patch elevation grid out of bounds: need ${elevBytes} bytes at ${r.pos} of ${bytes.byteLength}`
      );
    }
    const elev_ft_flat = new Int16Array(nCells);
    for (let c = 0; c < nCells; c++) {
      elev_ft_flat[c] = r.i16();
    }
    const maskLen = r.u32();
    const water_mask_bits = r.subBytes(maskLen);
    patches.push({
      id: pid,
      lod,
      lat_min_deg,
      lat_max_deg,
      lon_min_deg,
      lon_max_deg,
      n_lat,
      n_lon,
      elev_ft: [],
      elev_ft_flat,
      water_mask_bits,
    });
  }

  // Section 3: obstacles
  r.seek(sections[3].offset);
  const obstacles: VerticalObstacleData[] = [];
  for (let i = 0; i < sections[3].count; i++) {
    const oid = r.str8();
    const kind = parseObstacleKind(r.str8());
    const oname = r.str16();
    const lat_deg = r.f64();
    const lon_deg = r.f64();
    const base_elev_ft = r.f32();
    const height_agl_ft = r.f32();
    const width_m = r.f32();
    const depth_m = r.f32();
    const heading_true_deg = r.f32();
    const lit_beacon = r.u8() !== 0;
    const apIcao = r.str8();
    obstacles.push({
      id: oid,
      kind,
      name: oname,
      lat_deg,
      lon_deg,
      base_elev_ft,
      height_agl_ft,
      width_m,
      depth_m,
      heading_true_deg,
      lit_beacon,
      airport_icao: apIcao || null,
    });
  }

  // Section 4: airspace
  r.seek(sections[4].offset);
  const airspace: AirspaceShelfData[] = [];
  for (let i = 0; i < sections[4].count; i++) {
    const sid = r.str8();
    const sname = r.str16();
    const clsIdx = r.u8();
    const primaryIcao = r.str8();
    const floor_msl_ft = r.f32();
    const ceiling_msl_ft = r.f32();
    const floor_is_surface = r.u8() !== 0;
    const center_lat_deg = r.f64();
    const center_lon_deg = r.f64();
    const inner_radius_nm = r.f32();
    const outer_radius_nm = r.f32();
    const azimuth_start_deg = r.optF32();
    const azimuth_end_deg = r.optF32();
    const polyCount = r.u16();
    const polygon_latlon: [number, number][] = [];
    for (let k = 0; k < polyCount; k++) {
      polygon_latlon.push([r.f64(), r.f64()]);
    }
    airspace.push({
      id: sid,
      name: sname,
      airspace_class: AIRSPACE_CLASSES[clsIdx] ?? "B",
      primary_icao: primaryIcao || null,
      floor_msl_ft,
      ceiling_msl_ft,
      floor_is_surface,
      center_lat_deg,
      center_lon_deg,
      inner_radius_nm,
      outer_radius_nm,
      azimuth_start_deg,
      azimuth_end_deg,
      polygon_latlon: polygon_latlon.length > 0 ? polygon_latlon : undefined,
    });
  }

  // Section 5: tracon_sectors
  r.seek(sections[5].offset);
  const tracon_sectors: TraconSectorData[] = [];
  for (let i = 0; i < sections[5].count; i++) {
    const id = r.str8();
    const name = r.str16();
    const facility_callsign = r.str8();
    const facility_type: TraconFacilityType = r.u8() === 1 ? "CENTER" : "APPROACH";
    const freq_mhz = r.f32();
    const altCount = r.u8();
    const alt_freqs_mhz: number[] = [];
    for (let k = 0; k < altCount; k++) alt_freqs_mhz.push(r.f32());
    const apCount = r.u8();
    const secAirports: string[] = [];
    for (let k = 0; k < apCount; k++) secAirports.push(r.str8());
    const polyCount = r.u16();
    const polygon: [number, number][] = [];
    for (let k = 0; k < polyCount; k++) polygon.push([r.f64(), r.f64()]);
    const base_mva_ft = r.f32();
    const is_mountainous = r.u8() !== 0;
    const centroid_lat_deg = r.f64();
    const centroid_lon_deg = r.f64();
    tracon_sectors.push({
      id,
      name,
      facility_callsign,
      facility_type,
      freq_mhz,
      alt_freqs_mhz,
      airports: secAirports,
      polygon,
      base_mva_ft,
      is_mountainous,
      centroid_lat_deg,
      centroid_lon_deg,
    });
  }

  // Section 6: procedure (0 or 1)
  r.seek(sections[6].offset);
  const procedure = sections[6].count > 0 ? readProcedure(r) : null;

  // Section 7: flight_plan
  let flight_plan: WorldData["flight_plan"] = {
    departure_icao: origin_icao,
    destination_icao: origin_icao,
    departure_runway_id: "",
    destination_runway_id: "",
    cruise_alt_msl_ft: 3500,
    waypoints: [],
  };
  if (sections[7].count > 0) {
    r.seek(sections[7].offset);
    const departure_icao = r.fixedAscii(4);
    const destination_icao = r.fixedAscii(4);
    const departure_runway_id = r.str8();
    const destination_runway_id = r.str8();
    const cruise_alt_msl_ft = r.f32();
    const wpCount = r.u16();
    const waypoints: WorldData["flight_plan"]["waypoints"] = [];
    for (let k = 0; k < wpCount; k++) {
      waypoints.push({
        name: r.str8(),
        lat_deg: r.f64(),
        lon_deg: r.f64(),
        alt_msl_ft: r.f32(),
      });
    }
    flight_plan = {
      departure_icao,
      destination_icao,
      departure_runway_id,
      destination_runway_id,
      cruise_alt_msl_ft,
      waypoints,
    };
  }

  // Section 8: scenario_catalog
  const scenario_catalog: ScenarioSummary[] = [];
  if (sections[8].count > 0) {
    r.seek(sections[8].offset);
    for (let i = 0; i < sections[8].count; i++) {
      const index = r.u16();
      const id = r.str16();
      const title = r.str16();
      const category = r.str8();
      const departure_icao = r.fixedAscii(4);
      const destination_icao = r.fixedAscii(4);
      const description = r.str16();
      scenario_catalog.push({
        index,
        id,
        name: title,
        description,
        category,
        departure_icao,
        destination_icao,
      });
    }
  }

  return {
    world_seq,
    scenario_id: flight_plan.departure_icao,
    origin: {
      icao: origin_icao,
      lat_deg: origin_lat_deg,
      lon_deg: origin_lon_deg,
      elevation_ft: origin_elev_ft,
    },
    airports,
    terrain: {
      emergency_fields,
      patches,
    },
    obstacles,
    airspace,
    tracon_sectors,
    procedure,
    flight_plan,
    scenario_catalog: scenario_catalog.length > 0 ? scenario_catalog : undefined,
  };
}

/**
 * Decompress gzip payload if gzip magic bytes (0x1f, 0x8b) are present.
 * Uses browser DecompressionStream("gzip"), with Node zlib fallback for Vitest environments.
 */
export async function gunzipIfNeeded(buf: ArrayBuffer | Uint8Array): Promise<Uint8Array> {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  if (bytes.byteLength === 0) {
    throw new Error("Replay file is empty.");
  }
  const isGzip = bytes.byteLength >= 2 && bytes[0] === 0x1f && bytes[1] === 0x8b;
  if (!isGzip) {
    return bytes;
  }

  if (typeof DecompressionStream !== "undefined") {
    const ab = new ArrayBuffer(bytes.byteLength);
    new Uint8Array(ab).set(bytes);
    const stream = new Blob([ab]).stream().pipeThrough(new DecompressionStream("gzip"));
    const arr = await new Response(stream).arrayBuffer();
    return new Uint8Array(arr);
  }

  // Fallback for Node test environments lacking global DecompressionStream
  const dynamicImport = new Function("m", "return import(m)") as (
    m: string
  ) => Promise<{ gunzipSync: (b: Uint8Array) => Uint8Array }>;
  const nodeZlib = await dynamicImport("node:zlib");
  const out = nodeZlib.gunzipSync(bytes);
  return new Uint8Array(out.buffer, out.byteOffset, out.byteLength);
}

function cloneDecodedFrame(src: FlightTelemetryFrame, radioSnapshot: RadioLogSnapshot[], eventsSnapshot: string[], touchdownsSnapshot: TouchdownSnapshot[], violationsSnapshot: CheckrideViolationSnapshot[]): FlightTelemetryFrame {
  return {
    ...src,
    events: eventsSnapshot,
    instruments: { ...src.instruments },
    actuators: { ...src.actuators },
    pilot: {
      ...src.pilot,
      bt_active_path: src.pilot.bt_active_path.slice(),
      assigned_taxi_route: src.pilot.assigned_taxi_route.slice(),
      active_taxi_route: src.pilot.active_taxi_route.slice(),
      voter: { ...src.pilot.voter },
      fcc: src.pilot.fcc
        ? {
            ...src.pilot.fcc,
            adahrs_ssm: [...src.pilot.fcc.adahrs_ssm],
          }
        : undefined,
    },
    adsb_targets: src.adsb_targets.map((t) => ({ ...t })),
    glide_footprint_ring: src.glide_footprint_ring.map((pt) => [pt[0], pt[1]] as [number, number]),
    weather_clouds: src.weather_clouds.map((c) => ({ ...c })),
    radio_log: radioSnapshot,
    checkride: {
      ...src.checkride,
      touchdowns: touchdownsSnapshot,
      violations: violationsSnapshot,
    },
    active_faults: { ...src.active_faults },
  };
}

/**
 * Decode an `LSRB` v5 binary replay archive (gzipped or plain) with keyframe carry-forward
 * for `bt_active_path`, `taxi_route`, accumulated `radio_log`, `touchdowns`, and `violations`.
 */
export async function decodeLsrbArchive(gzippedBytes: ArrayBuffer | Uint8Array): Promise<FlightReplayArchive> {
  const raw = await gunzipIfNeeded(gzippedBytes);
  if (raw.byteLength < LSRB_HEADER_BYTES) {
    throw new Error(`LSRB archive too small (${raw.byteLength} B)`);
  }
  if (!matchMagic(raw, 0, 0x4c, 0x53, 0x52, 0x42)) {
    throw new Error("Invalid LSRB magic header");
  }

  const r = new BinaryReader(raw);
  r.pos = 4;
  const version = r.u16();
  if (version !== LSRB_PROTOCOL_VERSION) {
    throw new Error(
      `Unsupported LSRB protocol version ${version} (expected v${LSRB_PROTOCOL_VERSION})`
    );
  }
  const _flags = r.u16();
  void _flags;
  const duration_s = r.f64();
  const sample_hz = r.f32();
  const frame_count = r.u32();
  const seed = r.u32();
  const checkride_score = r.f32();
  const checkride_passed = r.u8() !== 0;
  r.pos += 3; // _pad[3]
  const meta_bytes = r.u16();
  const highlights_count = r.u16();
  const world_bytes = r.u32();
  const frames_bytes = r.u32();

  if (frame_count === 0) {
    throw new Error("LSRB archive contains zero telemetry frames.");
  }

  // MetaBlock
  const metaStart = LSRB_HEADER_BYTES;
  if (metaStart + meta_bytes > raw.byteLength) {
    throw new Error("LSRB metadata block exceeds buffer size.");
  }
  const metaReader = new BinaryReader(raw, metaStart, meta_bytes);
  const id = metaReader.str16();
  const title = metaReader.str16();
  const subtitle = metaReader.str16();
  const description = metaReader.str16();
  const category = metaReader.str16();
  const departure_icao = metaReader.str16();
  const destination_icao = metaReader.str16();
  const departure_runway = metaReader.str16();
  const destination_runway = metaReader.str16();
  const outcome = parseMissionOutcome(metaReader.str16());

  // Highlights
  r.seek(metaStart + meta_bytes);
  if (r.pos + highlights_count * 16 > raw.byteLength) {
    throw new Error(
      `LSRB highlights count (${highlights_count}) exceeds remaining buffer bytes`
    );
  }
  const highlights: ReplayHighlight[] = [];
  for (let i = 0; i < highlights_count; i++) {
    const sim_time_s = r.f64();
    const kindIdx = r.u8();
    r.u8(); // _pad0
    const labelLen = r.u16();
    r.u32(); // _pad1
    if (r.pos + labelLen > raw.byteLength) {
      throw new Error(
        `LSRB highlight label out of bounds: need ${labelLen} bytes at ${r.pos} of ${raw.byteLength}`
      );
    }
    const label = readUtf8(raw, r.pos, labelLen);
    r.pos += labelLen;
    highlights.push({
      sim_time_s,
      kind: REPLAY_HIGHLIGHT_KINDS[kindIdx] ?? "milestone",
      label,
    });
  }

  // LSWB World Block
  const worldStart = r.pos;
  if (worldStart + world_bytes > raw.byteLength) {
    throw new Error("LSRB world block exceeds buffer size.");
  }
  const world = decodeLswbWorld(raw.subarray(worldStart, worldStart + world_bytes));
  world.scenario_id = id;

  // Contiguous LSFB frames + keyframe carry-forward accumulation
  const framesStart = worldStart + world_bytes;
  const framesEnd = Math.min(raw.byteLength, framesStart + frames_bytes);
  const availableFrameBytes = Math.max(0, framesEnd - framesStart);
  if (frame_count < 0 || frame_count * LSFB_HEADER_BYTES > availableFrameBytes) {
    throw new Error(
      `LSRB frame_count (${frame_count}) exceeds available frame bytes (${availableFrameBytes} B)`
    );
  }
  const scratchStore = new TelemetryStore();
  const frames: FlightTelemetryFrame[] = new Array(frame_count);
  const keyframeIndex = new Int32Array(frame_count);

  let offset = framesStart;
  let lastKeyframeIdx = 0;
  let prevRadioSnapshot: RadioLogSnapshot[] = [];
  let prevTouchdownsSnapshot: TouchdownSnapshot[] = [];
  let prevViolationsSnapshot: CheckrideViolationSnapshot[] = [];

  for (let i = 0; i < frame_count; i++) {
    if (offset + LSFB_HEADER_BYTES > framesEnd) {
      throw new Error(`LSRB truncated at frame ${i}/${frame_count}`);
    }
    const prevRadioLen = scratchStore.radioLog.length;
    const prevTdLen = scratchStore.touchdowns.length;
    const prevViolLen = scratchStore.violations.length;

    const frameSize = decodeLsfbFrame(raw, scratchStore, offset, "suppress");
    offset += frameSize;

    const isKeyframe = (scratchStore.uints[U.HEADER_FLAGS] & LSFB_FLAG_KEYFRAME_FULL_TLV) !== 0;
    if (isKeyframe) {
      lastKeyframeIdx = i;
    }
    keyframeIndex[i] = lastKeyframeIdx;

    if (
      isKeyframe ||
      scratchStore.radioLog.length !== prevRadioLen ||
      i === 0
    ) {
      prevRadioSnapshot = scratchStore.radioLog.slice();
    }
    if (
      isKeyframe ||
      scratchStore.touchdowns.length !== prevTdLen ||
      i === 0
    ) {
      prevTouchdownsSnapshot = scratchStore.touchdowns.slice();
    }
    if (
      isKeyframe ||
      scratchStore.violations.length !== prevViolLen ||
      i === 0
    ) {
      prevViolationsSnapshot = scratchStore.violations.slice();
    }
    const eventsSnapshot = scratchStore.eventsLog.slice(-16);

    scratchStore.liveFrame.scenario_id = id;
    frames[i] = cloneDecodedFrame(
      scratchStore.liveFrame,
      prevRadioSnapshot,
      eventsSnapshot,
      prevTouchdownsSnapshot,
      prevViolationsSnapshot
    );
  }

  const meta: ReplayMetadata = {
    id,
    title,
    subtitle,
    description,
    category,
    departure_icao,
    destination_icao,
    departure_runway,
    destination_runway,
    duration_s,
    sample_hz,
    frame_count,
    seed,
    outcome,
    checkride_passed,
    checkride_score,
    highlights,
  };

  return {
    format_version: `${version}.0`,
    meta,
    world,
    frames,
    keyframeIndex,
  };
}

/**
 * Decode `LSMN` binary replay manifest (`replays/manifest.bin`).
 */
export function decodeLsmnManifest(buf: ArrayBuffer | Uint8Array): ReplayManifest {
  const bytes = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  if (bytes.byteLength < LSMN_HEADER_BYTES) {
    throw new Error(`LSMN buffer too small (${bytes.byteLength} B)`);
  }
  if (!matchMagic(bytes, 0, 0x4c, 0x53, 0x4d, 0x4e)) {
    throw new Error("Invalid LSMN magic header");
  }

  const r = new BinaryReader(bytes);
  r.pos = 4;
  const version = r.u16();
  if (version !== LSRB_PROTOCOL_VERSION) {
    throw new Error(
      `Unsupported LSMN protocol version ${version} (expected v${LSRB_PROTOCOL_VERSION})`
    );
  }
  const count = r.u16();
  const generated_epoch_s = r.u64();

  const replays: ReplayManifestEntry[] = [];
  for (let i = 0; i < count; i++) {
    const id = r.str16();
    const title = r.str16();
    const subtitle = r.str16();
    const description = r.str16();
    const category = r.str16();
    const file = r.str16();
    const size_bytes = r.u32();
    const duration_s = r.f32();
    const frame_count = r.u32();
    const departure_icao = r.str16();
    const destination_icao = r.str16();
    const outcome = parseMissionOutcome(r.str16());
    const checkride_passed = r.u8() !== 0;
    const checkride_score = r.f32();
    replays.push({
      id,
      title,
      subtitle,
      description,
      category,
      file,
      size_bytes,
      duration_s,
      frame_count,
      departure_icao,
      destination_icao,
      outcome,
      checkride_passed,
      checkride_score,
    });
  }

  return {
    format_version: `${version}.0`,
    generated_at_utc:
      generated_epoch_s > 0 ? new Date(generated_epoch_s * 1000).toISOString() : "",
    generated_epoch_s,
    replays,
  };
}

export interface LscbCommandInput {
  cmd_opcode?: number;
  control_mode?: ControlMode | number;
  paused?: boolean;
  esp_enabled?: boolean;
  time_warp?: number;
  step_count?: number;
  scenario_index?: number;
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
  switches?: Partial<{
    parking_brake: boolean;
    master_bat: boolean;
    master_alt: boolean;
    avionics_master: boolean;
    pitot_heat: boolean;
    carb_heat: boolean;
    beacon_light: boolean;
    nav_lights: boolean;
    strobe_lights: boolean;
    taxi_light: boolean;
    landing_light: boolean;
    primer_locked: boolean;
  }>;
  flaps_detent_deg?: FlapDetentDeg;
  fuel_selector?: FuelSelector | number;
  magneto_switch?: MagnetoPosition | number;
  primer_stroke_count?: number;
  takeover?: boolean;
  chaos?: ChaosType | number;
  fcc_fault_lane?: number;
  fcc_fault_mode?: number;
  fcc_fault_param?: number;
  client_seq?: number;
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function wrap360(deg: number): number {
  const m = deg % 360;
  return m < 0 ? m + 360 : m;
}

/**
 * Pack an exact 64-byte `LscbCommand_t` command frame matching `lscb_command_pack()` byte-for-byte.
 */
export function encodeLscbCommand(
  cmd: LscbCommandInput,
  outBuf64: Uint8Array = new Uint8Array(LSCB_PACKET_BYTES)
): Uint8Array {
  if (outBuf64.byteLength < LSCB_PACKET_BYTES) {
    throw new Error("outBuf64 must be at least 64 bytes");
  }
  const view = new DataView(outBuf64.buffer, outBuf64.byteOffset, LSCB_PACKET_BYTES);

  // Magic "LSCB"
  outBuf64[0x00] = 0x4c;
  outBuf64[0x01] = 0x53;
  outBuf64[0x02] = 0x43;
  outBuf64[0x03] = 0x42;

  outBuf64[0x04] = (cmd.cmd_opcode ?? LSCB_OP_MANUAL_INPUT) & 0xff;
  if (cmd.control_mode === undefined) {
    outBuf64[0x05] = LSCB_U8_UNCHANGED;
  } else if (typeof cmd.control_mode === "number") {
    outBuf64[0x05] = cmd.control_mode & 0xff;
  } else {
    outBuf64[0x05] = cmd.control_mode === "MANUAL" ? 1 : 0;
  }
  outBuf64[0x06] = cmd.paused === undefined ? LSCB_U8_UNCHANGED : cmd.paused ? 1 : 0;
  outBuf64[0x07] = cmd.esp_enabled === undefined ? LSCB_U8_UNCHANGED : cmd.esp_enabled ? 1 : 0;

  view.setFloat32(0x08, cmd.time_warp ?? -1.0, true);
  view.setUint16(0x0c, cmd.step_count ?? 0, true);
  view.setUint16(0x0e, cmd.scenario_index ?? LSCB_SCENARIO_UNCHANGED, true);

  // Signed [-1, +1] -> [-10000, +10000]
  view.setInt16(
    0x10,
    cmd.aileron !== undefined && Number.isFinite(cmd.aileron)
      ? Math.round(clamp(cmd.aileron, -1, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_I16,
    true
  );
  view.setInt16(
    0x12,
    cmd.elevator !== undefined && Number.isFinite(cmd.elevator)
      ? Math.round(clamp(cmd.elevator, -1, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_I16,
    true
  );
  view.setInt16(
    0x14,
    cmd.rudder !== undefined && Number.isFinite(cmd.rudder)
      ? Math.round(clamp(cmd.rudder, -1, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_I16,
    true
  );
  view.setInt16(
    0x16,
    cmd.elevator_trim !== undefined && Number.isFinite(cmd.elevator_trim)
      ? Math.round(clamp(cmd.elevator_trim, -1, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_I16,
    true
  );

  // Unsigned [0, 1] -> [0, 10000]
  view.setUint16(
    0x18,
    cmd.left_brake !== undefined && Number.isFinite(cmd.left_brake)
      ? Math.round(clamp(cmd.left_brake, 0, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x1a,
    cmd.right_brake !== undefined && Number.isFinite(cmd.right_brake)
      ? Math.round(clamp(cmd.right_brake, 0, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x1c,
    cmd.throttle !== undefined && Number.isFinite(cmd.throttle)
      ? Math.round(clamp(cmd.throttle, 0, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x1e,
    cmd.mixture !== undefined && Number.isFinite(cmd.mixture)
      ? Math.round(clamp(cmd.mixture, 0, 1) * 10000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );

  // Avionics knobs
  view.setUint16(
    0x20,
    cmd.kollsman_inhg !== undefined && Number.isFinite(cmd.kollsman_inhg)
      ? Math.round(clamp(cmd.kollsman_inhg, 28, 31) * 100)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x22,
    cmd.com_freq_mhz !== undefined && Number.isFinite(cmd.com_freq_mhz)
      ? Math.round(clamp(cmd.com_freq_mhz - 108.0, 0, 30) * 1000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x24,
    cmd.nav_freq_mhz !== undefined && Number.isFinite(cmd.nav_freq_mhz)
      ? Math.round(clamp(cmd.nav_freq_mhz - 108.0, 0, 30) * 1000)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );
  view.setUint16(
    0x26,
    cmd.obs_deg !== undefined && Number.isFinite(cmd.obs_deg)
      ? Math.round(wrap360(cmd.obs_deg) * 10)
      : LSCB_ANALOG_UNCHANGED_U16,
    true
  );

  // Switch mask & values
  let swMask = 0;
  let swVals = 0;
  if (cmd.switches) {
    const sw = cmd.switches;
    const setBit = (bit: number, val: boolean | undefined) => {
      if (val !== undefined) {
        swMask |= 1 << bit;
        if (val) swVals |= 1 << bit;
      }
    };
    setBit(LSCB_SW_PARK_BRK, sw.parking_brake);
    setBit(LSCB_SW_MASTER_BAT, sw.master_bat);
    setBit(LSCB_SW_MASTER_ALT, sw.master_alt);
    setBit(LSCB_SW_AVIONICS, sw.avionics_master);
    setBit(LSCB_SW_PITOT_HEAT, sw.pitot_heat);
    setBit(LSCB_SW_CARB_HEAT, sw.carb_heat);
    setBit(LSCB_SW_BEACON, sw.beacon_light);
    setBit(LSCB_SW_NAV, sw.nav_lights);
    setBit(LSCB_SW_STROBE, sw.strobe_lights);
    setBit(LSCB_SW_TAXI, sw.taxi_light);
    setBit(LSCB_SW_LANDING, sw.landing_light);
    setBit(LSCB_SW_PRIMER_LOCKED, sw.primer_locked);
  }
  view.setUint32(0x28, swMask >>> 0, true);
  view.setUint32(0x2c, swVals >>> 0, true);

  outBuf64[0x30] =
    cmd.flaps_detent_deg !== undefined ? cmd.flaps_detent_deg & 0xff : LSCB_U8_UNCHANGED;

  if (cmd.fuel_selector === undefined) {
    outBuf64[0x31] = LSCB_U8_UNCHANGED;
  } else if (typeof cmd.fuel_selector === "number") {
    outBuf64[0x31] = cmd.fuel_selector & 0xff;
  } else {
    const idx = FUEL_SELECTORS.indexOf(cmd.fuel_selector as (typeof FUEL_SELECTORS)[number]);
    outBuf64[0x31] = idx >= 0 ? idx : LSCB_U8_UNCHANGED;
  }

  if (cmd.magneto_switch === undefined) {
    outBuf64[0x32] = LSCB_U8_UNCHANGED;
  } else if (typeof cmd.magneto_switch === "number") {
    outBuf64[0x32] = cmd.magneto_switch & 0xff;
  } else {
    const idx = MAGNETO_POSITIONS.indexOf(cmd.magneto_switch as (typeof MAGNETO_POSITIONS)[number]);
    outBuf64[0x32] = idx >= 0 ? idx : LSCB_U8_UNCHANGED;
  }

  outBuf64[0x33] =
    cmd.primer_stroke_count !== undefined ? cmd.primer_stroke_count & 0xff : LSCB_U8_UNCHANGED;
  outBuf64[0x34] = cmd.takeover ? 1 : 0;

  if (cmd.chaos === undefined) {
    outBuf64[0x35] = LSCB_CHAOS_NONE;
  } else if (typeof cmd.chaos === "number") {
    outBuf64[0x35] = cmd.chaos & 0xff;
  } else {
    outBuf64[0x35] = chaosTypeToId(cmd.chaos);
  }

  outBuf64[0x36] =
    cmd.fcc_fault_lane !== undefined ? cmd.fcc_fault_lane & 0xff : LSCB_U8_UNCHANGED;
  outBuf64[0x37] = (cmd.fcc_fault_mode ?? FCC_FAULT_NONE) & 0xff;
  view.setFloat32(0x38, cmd.fcc_fault_param ?? 0.0, true);
  view.setUint32(0x3c, (cmd.client_seq ?? 0) >>> 0, true);

  return outBuf64;
}
