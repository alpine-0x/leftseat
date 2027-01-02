import { describe, expect, it } from "vitest";
import {
  FCC_FAULT_HARDOVER_POS,
  LSCB_ANALOG_UNCHANGED_I16,
  LSCB_ANALOG_UNCHANGED_U16,
  LSCB_CHAOS_CLEAR_FAULTS,
  LSCB_OP_INJECT_FCC_FAULT,
  LSCB_OP_MANUAL_INPUT,
  LSCB_PACKET_BYTES,
  LSCB_SW_AVIONICS,
  LSCB_SW_MASTER_BAT,
  LSFB_FLAG_KEYFRAME_FULL_TLV,
  LSFB_HEADER_BYTES,
  LSFB_TAG_ADSB,
  LSFB_TAG_CHECKRIDE_FULL,
  LSFB_TAG_CLOUDS,
  LSFB_TAG_EVENTS,
  LSFB_TAG_GLIDE_RING,
  LSFB_TAG_PATHS_AND_STRINGS,
  LSFB_TAG_RADIO,
  LSMN_HEADER_BYTES,
  LSRB_HEADER_BYTES,
  LSRB_PROTOCOL_VERSION,
  LSWB_HEADER_BYTES,
  decodeLsfbFrame,
  decodeLsmnManifest,
  decodeLsrbArchive,
  decodeLswbWorld,
  encodeLscbCommand,
  normalizeTouchdownRunwayEndId,
  parseAbortReason,
  parseApproachFixRole,
  parseCheckrideViolationCode,
  parseChecklistId,
  parseHoldingEntryType,
  parseMissionOutcome,
  parseObstacleKind,
  parseSurfaceType,
} from "./binaryCodec";
import { S, TelemetryStore, U } from "../store/telemetryStore";
import type { FuelSelector, MagnetoPosition } from "../types/telemetry";

class BufBuilder {
  private buf: number[] = [];

  get length(): number {
    return this.buf.length;
  }

  u8(v: number): void {
    this.buf.push(v & 0xff);
  }
  u16(v: number): void {
    const b = new ArrayBuffer(2);
    new DataView(b).setUint16(0, v, true);
    this.bytes(new Uint8Array(b));
  }
  i16(v: number): void {
    const b = new ArrayBuffer(2);
    new DataView(b).setInt16(0, v, true);
    this.bytes(new Uint8Array(b));
  }
  u32(v: number): void {
    const b = new ArrayBuffer(4);
    new DataView(b).setUint32(0, v, true);
    this.bytes(new Uint8Array(b));
  }
  u64(v: number): void {
    const lo = v >>> 0;
    const hi = Math.floor(v / 4294967296) >>> 0;
    this.u32(lo);
    this.u32(hi);
  }
  f32(v: number): void {
    const b = new ArrayBuffer(4);
    new DataView(b).setFloat32(0, v, true);
    this.bytes(new Uint8Array(b));
  }
  f64(v: number): void {
    const b = new ArrayBuffer(8);
    new DataView(b).setFloat64(0, v, true);
    this.bytes(new Uint8Array(b));
  }
  bytes(arr: Uint8Array): void {
    for (let i = 0; i < arr.length; i++) this.buf.push(arr[i]);
  }
  fixedAscii(s: string, width: number): void {
    const enc = new TextEncoder().encode(s);
    for (let i = 0; i < width; i++) {
      this.buf.push(i < enc.length ? enc[i] : 0);
    }
  }
  str8(s: string): void {
    const enc = new TextEncoder().encode(s);
    this.u8(enc.length);
    this.bytes(enc);
  }
  str16(s: string): void {
    const enc = new TextEncoder().encode(s);
    this.u16(enc.length);
    this.bytes(enc);
  }
  patchU32(offset: number, v: number): void {
    const b = new ArrayBuffer(4);
    new DataView(b).setUint32(0, v, true);
    const u = new Uint8Array(b);
    for (let i = 0; i < 4; i++) this.buf[offset + i] = u[i];
  }
  toUint8Array(): Uint8Array {
    return new Uint8Array(this.buf);
  }
}

function buildSampleLsfbFrame(opts: {
  simTimeS?: number;
  keyframe?: boolean;
  includeTlv?: boolean;
} = {}): Uint8Array {
  const hdr = new Uint8Array(LSFB_HEADER_BYTES);
  const v = new DataView(hdr.buffer);
  hdr[0] = 0x4c;
  hdr[1] = 0x53;
  hdr[2] = 0x46;
  hdr[3] = 0x42; // "LSFB"
  v.setUint16(0x004, LSRB_PROTOCOL_VERSION, true);
  v.setUint16(0x006, opts.keyframe ? LSFB_FLAG_KEYFRAME_FULL_TLV : 0, true);

  v.setFloat64(0x008, opts.simTimeS ?? 12.5, true);
  v.setFloat64(0x010, 37.4611, true);
  v.setFloat64(0x018, -122.115, true);
  v.setFloat32(0x020, 3500, true);
  v.setFloat32(0x024, 3496, true);
  v.setFloat32(0x028, 310, true);
  v.setFloat32(0x02c, 2.5, true);
  v.setFloat32(0x030, -12.0, true);
  v.setFloat32(0x038, 102.5, true);
  v.setFloat32(0x090, 2.0, true); // time_warp
  v.setFloat32(0x094, 98.5, true); // checkride_score
  v.setFloat32(0x098, 4.2, true); // fd_pitch_deg
  v.setFloat32(0x09c, -15.0, true); // fd_roll_deg

  // truth_flags: bit7=passed, bit20=fd_active, phase=11 (CruiseNavigation)
  v.setUint32(0x0a0, (1 << 7) | (1 << 20) | (11 << 21), true);
  // active_faults_mask: bit21 = fault_fcc_lane_a, bit24 = thunderstorm_cell_active, bit26 = blizzard_snow_active
  v.setUint32(0x0a4, (1 << 21) | (1 << 24) | (1 << 26), true);

  v.setFloat32(0x0a8, 101.0, true); // inst_ias_kt
  v.setFloat32(0x0ac, 3500.0, true); // inst_altimeter_ft
  v.setFloat32(0x150, 29.94, true); // act_kollsman_inhg
  v.setFloat32(0x154, 120.1, true); // act_com_freq_mhz
  v.setUint16(0x160, 4210, true); // squawk
  hdr[0x162] = 10; // flaps_detent_deg
  // switch_bits: bat, alt, avionics, esp_enabled, crank_lockout, fuel=BOTH(2), mag=BOTH(3)
  v.setUint32(
    0x164,
    (1 << 3) | (1 << 4) | (1 << 5) | (1 << 12) | (1 << 13) | (2 << 14) | (3 << 16),
    true
  );

  // pilot_flags_hi: bit17 esp_intervening, bit18 storm_avoidance, bit19 turb_va, bit20 cold_corr, bit22 antiskid
  v.setUint32(0x1ac, (1 << 17) | (1 << 18) | (1 << 19) | (1 << 20) | (1 << 22), true);

  hdr[0x1b0] = 1; // DEGRADED_DUPLEX
  hdr[0x1b1] = 1; // LANE B
  hdr[0x1b2] = 0b1110; // B, C, MON healthy; A isolated
  hdr[0x1b3] = 0b0111; // ADAHRS 1..3 healthy
  hdr[0x1b4] = 2; // GFC_LAT_HDG
  hdr[0x1b5] = 3; // GFC_VERT_ALT
  hdr[0x1b6] = 3; // GFC_LAT_NAV armed
  hdr[0x1b7] = 4; // GFC_VERT_ALTS armed

  hdr.set(new TextEncoder().encode("KPAO"), 0x1c0);
  hdr.set(new TextEncoder().encode("KHAF"), 0x1c4);
  hdr[0x1d4] = 1; // NCT_PENINSULA
  hdr[0x1d5] = 0 | (2 << 2) | (0 << 4); // ch0=NO, ch1=FT, ch2=NO

  // 0x200..0x21F (32 B Phase 13 All-Weather & Surface State Block)
  v.setFloat32(0x200, 0.82, true); // precip_rate_norm
  v.setFloat32(0x204, 54.0, true); // nexrad_dbz
  v.setFloat32(0x208, 0.65, true); // turbulence_intensity
  v.setFloat32(0x20c, 720.0, true); // convective_vertical_fpm
  v.setFloat32(0x210, 0.85, true); // lightning_intensity
  v.setFloat32(0x214, 0.28, true); // gear_static_friction
  v.setFloat32(0x218, 6400.0, true); // density_altitude_ft
  hdr[0x21c] = 7; // THUNDERSTORM_HAIL
  hdr[0x21d] = 4; // COMPACTED_SNOW
  hdr[0x21e] = 3; // RCC 3
  v.setInt8(0x21f, -12); // isa_delta_t_c

  if (!opts.includeTlv) {
    return hdr;
  }

  const tail = new BufBuilder();
  const appendTlv = (tag: number, count: number, payload: Uint8Array) => {
    tail.u16(tag);
    tail.u16(count);
    tail.u32(payload.length);
    tail.bytes(payload);
  };

  // TAG_ADSB (48 B)
  const adsb = new BufBuilder();
  adsb.f64(37.5);
  adsb.f64(-122.2);
  adsb.f32(3600);
  adsb.f32(110);
  adsb.f32(180);
  adsb.f32(-100);
  adsb.fixedAscii("A12345", 6);
  adsb.u8(0);
  adsb.u8(2); // TA
  adsb.fixedAscii("N123AB", 8);
  appendTlv(LSFB_TAG_ADSB, 1, adsb.toUint8Array());
  v.setUint16(0x1f8, 1, true);

  // TAG_GLIDE_RING (3 * 8 B)
  const glide = new BufBuilder();
  for (let i = 0; i < 3; i++) {
    glide.f32(37.4 + i * 0.01);
    glide.f32(-122.1 - i * 0.01);
  }
  appendTlv(LSFB_TAG_GLIDE_RING, 3, glide.toUint8Array());
  hdr[0x1fa] = 3;

  // TAG_CLOUDS (64 B LsfbCloudEntry_t)
  const cloud = new BufBuilder();
  cloud.fixedAscii("STRATUS_1", 16);
  cloud.f32(37.47);
  cloud.f32(-122.4);
  cloud.f32(2.5);
  cloud.f32(400);
  cloud.f32(18000);
  cloud.f32(0.5);
  cloud.f32(0.88); // precip_rate_norm
  cloud.f32(54.0); // nexrad_dbz
  cloud.f32(85.0); // drift_heading_deg
  cloud.f32(18.0); // drift_speed_kt
  cloud.f32(0.90); // lightning_intensity
  cloud.u8(7); // THUNDERSTORM_HAIL
  cloud.u8(1); // is_convective
  cloud.u8(1); // hail_likely
  cloud.u8(0); // _pad
  appendTlv(LSFB_TAG_CLOUDS, 1, cloud.toUint8Array());
  hdr[0x1fb] = 1;

  // TAG_EVENTS
  const ev = new BufBuilder();
  ev.str16("LANE_A_ISOLATED");
  appendTlv(LSFB_TAG_EVENTS, 1, ev.toUint8Array());
  hdr[0x1fc] = 1;

  // TAG_RADIO
  const rad = new BufBuilder();
  rad.f64(12.0);
  rad.f32(135.65);
  rad.u8(0); // TX
  rad.u8(3); // SECTOR_CHECK_IN
  const phrase = new TextEncoder().encode("NorCal Approach, Skyhawk N172SP level 3,500.");
  rad.u16(phrase.length);
  rad.fixedAscii("N172SP", 16);
  rad.fixedAscii("NCT_PENINSULA", 16);
  rad.bytes(phrase);
  appendTlv(LSFB_TAG_RADIO, 1, rad.toUint8Array());
  hdr[0x1fd] = 1;

  // TAG_PATHS_AND_STRINGS
  const ps = new BufBuilder();
  ps.str16("triplex_fcc_single_lane_failover");
  ps.str16("KHAF");
  ps.str16("CruiseNavigation");
  ps.str16("EnrouteNav");
  ps.str16("IN_PROGRESS");
  ps.str16("");
  ps.str16("RNAV_30");
  ps.str16("");
  ps.str16("");
  ps.str16("");
  ps.str16("N123AB");
  ps.u8(2);
  ps.str16("Mission");
  ps.str16("Cruise");
  ps.u8(1);
  ps.str16("A");
  ps.u8(1);
  ps.str16("A_1");
  appendTlv(LSFB_TAG_PATHS_AND_STRINGS, 1, ps.toUint8Array());

  // TAG_CHECKRIDE_FULL (1 touchdown 32B + 1 violation)
  const chk = new BufBuilder();
  chk.f64(9.5);
  chk.f32(120);
  chk.f32(-0.8);
  chk.f32(115);
  chk.f32(1.1);
  chk.f32(54);
  chk.fixedAscii("30", 4);
  const vCode = new TextEncoder().encode("FUEL_IMBALANCE_EXCESSIVE");
  const vMsg = new TextEncoder().encode("Sample warning");
  chk.f64(10.0);
  chk.f32(112);
  chk.f32(110);
  chk.u8(0);
  chk.u8(vCode.length);
  chk.u16(vMsg.length);
  chk.bytes(vCode);
  chk.bytes(vMsg);
  appendTlv(LSFB_TAG_CHECKRIDE_FULL, 1, chk.toUint8Array());
  hdr[0x1fe] = 1;
  hdr[0x1ff] = 1;

  const tailBytes = tail.toUint8Array();
  v.setUint16(0x1d6, tailBytes.length, true);
  const out = new Uint8Array(LSFB_HEADER_BYTES + tailBytes.length);
  out.set(hdr, 0);
  out.set(tailBytes, LSFB_HEADER_BYTES);
  return out;
}

function buildSampleLswbWorld(): Uint8Array {
  const w = new BufBuilder();
  w.fixedAscii("LSWB", 4);
  w.u16(LSRB_PROTOCOL_VERSION);
  w.u16(7); // world_seq
  w.f64(37.4611);
  w.f64(-122.115);
  w.f32(4.0);
  w.fixedAscii("KPAO", 4);

  const dirOff = LSWB_HEADER_BYTES;
  for (let i = 0; i < 9; i++) {
    w.u32(0);
    w.u32(0);
  }
  const dir: { off: number; cnt: number }[] = [];
  const begin = (cnt: number) => {
    dir.push({ off: w.length, cnt });
  };

  // 0: airports (1)
  begin(1);
  w.fixedAscii("KPAO", 4);
  w.str16("Palo Alto");
  w.f64(37.4611);
  w.f64(-122.115);
  w.f32(4);
  w.f32(13);
  w.f32(800);
  w.u8(1);
  w.str8("D");
  w.u8(0);
  w.u8(0);
  w.u8(0);
  w.u8(0);
  w.u8(0);
  w.u16(1); // 1 runway
  w.str8("13/31");
  w.f32(2443);
  w.f32(70);
  w.str8("ASPHALT");
  for (const [id, lat, lon, hdg] of [
    ["13", 37.463, -122.117, 143],
    ["31", 37.459, -122.113, 323],
  ] as const) {
    w.str8(id);
    w.f64(lat);
    w.f64(lon);
    w.f32(4);
    w.f32(hdg);
    w.f32(hdg - 13);
    w.f32(0);
    w.u8(id === "31" ? 1 : 0);
    w.u8(0); // papi
    w.u8(0); // ils
  }
  w.u16(0); // nodes
  w.u16(0); // edges

  // 1: emergency_fields (1)
  begin(1);
  w.str8("EF_BAY");
  w.str16("Baylands Strip");
  w.f64(37.45);
  w.f64(-122.1);
  w.f32(2);
  w.f32(310);
  w.f32(1800);
  w.f32(100);
  w.str8("TURF");

  // 2: terrain_patches (1: 2x2)
  begin(1);
  w.str8("local_kpao");
  w.u8(1); // local
  w.f64(37.4);
  w.f64(37.5);
  w.f64(-122.2);
  w.f64(-122.0);
  w.u16(2);
  w.u16(2);
  w.i16(-10);
  w.i16(6225);
  w.i16(100);
  w.i16(500);
  w.u32(1);
  w.u8(0b01000000); // cell (0,1) is water (MSB-first)

  // 3: obstacles (0)
  begin(0);
  // 4: airspace (0)
  begin(0);
  // 5: tracon_sectors (0)
  begin(0);
  // 6: procedure (0)
  begin(0);

  // 7: flight_plan (1)
  begin(1);
  w.fixedAscii("KPAO", 4);
  w.fixedAscii("KHAF", 4);
  w.str8("31");
  w.str8("30");
  w.f32(4500);
  w.u16(1);
  w.str8("WPT1");
  w.f64(37.48);
  w.f64(-122.25);
  w.f32(4500);

  // 8: scenario_catalog (1)
  begin(1);
  w.u16(39);
  w.str16("triplex_fcc_single_lane_failover");
  w.str16("Phase 12: FCC Lane-A Failover");
  w.str8("DAL-A FCC");
  w.fixedAscii("KPAO", 4);
  w.fixedAscii("KHAF", 4);
  w.str16("Single lane fault isolation");

  for (let i = 0; i < 9; i++) {
    w.patchU32(dirOff + i * 8, dir[i].off);
    w.patchU32(dirOff + i * 8 + 4, dir[i].cnt);
  }
  return w.toUint8Array();
}

describe("binaryCodec", () => {
  it("decodes 544 B LSFB v5 header + all 7 TLV tags byte-for-byte into TelemetryStore", () => {
    const store = new TelemetryStore();
    const frameBytes = buildSampleLsfbFrame({ simTimeS: 12.5, keyframe: true, includeTlv: true });
    const consumed = decodeLsfbFrame(frameBytes, store);
    expect(consumed).toBe(frameBytes.length);

    expect(store.scalars[S.SIM_TIME_S]).toBeCloseTo(12.5, 6);
    expect(store.scalars[S.FD_PITCH_DEG]).toBeCloseTo(4.2, 4);
    expect(store.scalars[S.FD_ROLL_DEG]).toBeCloseTo(-15.0, 4);
    expect(store.uints[U.TRUTH_FLAGS] & (1 << 20)).not.toBe(0);
    expect(store.liveFrame.fd_active).toBe(true);
    expect(store.liveFrame.pilot.phase).toBe("CruiseNavigation");
    expect(store.liveFrame.pilot.active_tracon_sector).toBe("NCT_PENINSULA");

    // Phase 12 FCC & GFC fields
    const fcc = store.liveFrame.pilot.fcc!;
    expect(fcc.redundancy_mode).toBe("DEGRADED_DUPLEX");
    expect(fcc.active_lane).toBe("B");
    expect(fcc.lane_health_mask).toBe(0b1110);
    expect(fcc.adahrs_ssm).toEqual(["NO", "FT", "NO"]);
    expect(fcc.gfc_lat_mode).toBe("HDG");
    expect(fcc.gfc_vert_mode).toBe("ALT");
    expect(fcc.gfc_lat_armed).toBe("NAV");
    expect(fcc.gfc_vert_armed).toBe("ALTS");
    expect(fcc.esp_enabled).toBe(true);
    expect(fcc.esp_intervening).toBe(true);
    expect(store.liveFrame.actuators.starter_crank_lockout).toBe(true);
    expect(store.liveFrame.active_faults.fault_fcc_lane_a).toBe(true);

    // TLV tags 1..7
    expect(store.liveFrame.adsb_targets.length).toBe(1);
    expect(store.liveFrame.adsb_targets[0].callsign).toBe("N123AB");
    expect(store.liveFrame.adsb_targets[0].threat_level).toBe("TA");
    expect(store.liveFrame.glide_footprint_ring.length).toBe(3);
    expect(store.liveFrame.weather_clouds[0].name).toBe("STRATUS_1");
    expect(store.liveFrame.weather_clouds[0].precip_type).toBe("THUNDERSTORM_HAIL");
    expect(store.liveFrame.weather_clouds[0].nexrad_dbz).toBeCloseTo(54.0, 3);
    expect(store.liveFrame.weather_clouds[0].is_convective).toBe(true);
    expect(store.liveFrame.weather_clouds[0].hail_likely).toBe(true);
    expect(store.liveFrame.precip_type).toBe("THUNDERSTORM_HAIL");
    expect(store.liveFrame.surface_contamination).toBe("COMPACTED_SNOW");
    expect("surface_wet" in store.liveFrame).toBe(false);
    expect("precipitation" in store.liveFrame.weather_clouds[0]).toBe(false);
    expect(store.liveFrame.runway_rcc).toBe(3);
    expect(store.liveFrame.isa_delta_t_c).toBe(-12);
    expect(store.liveFrame.pilot.storm_avoidance_active).toBe(true);
    expect(store.liveFrame.pilot.turbulence_va_mode_active).toBe(true);
    expect(store.liveFrame.pilot.cold_temp_corr_active).toBe(true);
    expect(store.liveFrame.pilot.antiskid_active).toBe(true);
    expect(store.liveFrame.active_faults.thunderstorm_cell_active).toBe(true);
    expect(store.liveFrame.active_faults.blizzard_snow_active).toBe(true);
    expect(store.liveFrame.events).toEqual(["LANE_A_ISOLATED"]);
    expect(store.liveFrame.radio_log[0].intent).toBe("SECTOR_CHECK_IN");
    expect(store.liveFrame.pilot.active_checklist).toBe("CruiseNavigation");
    expect(store.liveFrame.pilot.bt_active_path).toEqual(["Mission", "Cruise"]);
    expect(store.liveFrame.pilot.active_taxi_route).toEqual(["A_1"]);
    expect(store.liveFrame.checkride.touchdowns[0].runway_end_id).toBe("30");
    expect(store.liveFrame.checkride.violations[0].code).toBe("FUEL_IMBALANCE_EXCESSIVE");
    expect(store.liveFrame.checkride.violations[0].severity).toBe("WARNING");
  });

  it("decodes LSWB binary world including Dual-LOD flat terrain & scenario catalog", () => {
    const lswb = buildSampleLswbWorld();
    const world = decodeLswbWorld(lswb);
    expect(world.world_seq).toBe(7);
    expect(world.origin.icao).toBe("KPAO");
    expect(world.airports.length).toBe(1);
    expect(world.airports[0].runways[0].end_b.traffic_pattern).toBe("RIGHT");
    expect(world.terrain?.emergency_fields.length).toBe(1);
    expect(world.terrain?.patches[0].elev_ft_flat?.[1]).toBe(6225);
    expect(world.terrain?.patches[0].water_mask_bits?.[0]).toBe(0b01000000);
    expect(world.flight_plan.destination_icao).toBe("KHAF");
    expect(world.scenario_catalog?.[0].index).toBe(39);
    expect(world.scenario_catalog?.[0].id).toBe("triplex_fcc_single_lane_failover");
  });

  it("decodes gzipped LSRB v5 replay archive with keyframe carry-forward on delta frames", async () => {
    const f0 = buildSampleLsfbFrame({ simTimeS: 0.0, keyframe: true, includeTlv: true });
    const f1 = buildSampleLsfbFrame({ simTimeS: 1.0, keyframe: false, includeTlv: false });
    const framesConcat = new Uint8Array(f0.length + f1.length);
    framesConcat.set(f0, 0);
    framesConcat.set(f1, f0.length);

    const meta = new BufBuilder();
    for (const s of [
      "triplex_fcc_lane_a_fault_failover",
      "FCC Lane-A Failover",
      "KPAO -> KHAF",
      "Test desc",
      "DAL-A FCC",
      "KPAO",
      "KHAF",
      "31",
      "30",
      "FLIGHT_COMPLETE",
    ]) {
      meta.str16(s);
    }
    const metaBytes = meta.toUint8Array();
    const lswb = buildSampleLswbWorld();

    const lsrb = new BufBuilder();
    lsrb.fixedAscii("LSRB", 4);
    lsrb.u16(LSRB_PROTOCOL_VERSION);
    lsrb.u16(0);
    lsrb.f64(1.0);
    lsrb.f32(1.0);
    lsrb.u32(2); // frame_count
    lsrb.u32(42); // seed
    lsrb.f32(100);
    lsrb.u8(1); // passed
    lsrb.u8(0);
    lsrb.u8(0);
    lsrb.u8(0);
    lsrb.u16(metaBytes.length);
    lsrb.u16(1); // 1 highlight
    lsrb.u32(lswb.length);
    lsrb.u32(framesConcat.length);
    lsrb.bytes(metaBytes);
    // 16B highlight header + label
    const lbl = new TextEncoder().encode("Lane A Isolated");
    lsrb.f64(0.5);
    lsrb.u8(3); // recovery
    lsrb.u8(0);
    lsrb.u16(lbl.length);
    lsrb.u32(0);
    lsrb.bytes(lbl);
    lsrb.bytes(lswb);
    lsrb.bytes(framesConcat);
    expect(LSRB_HEADER_BYTES).toBe(48);

    const raw = lsrb.toUint8Array();
    const ab = new ArrayBuffer(raw.byteLength);
    new Uint8Array(ab).set(raw);
    const gz = await new Response(
      new Blob([ab]).stream().pipeThrough(new CompressionStream("gzip"))
    ).arrayBuffer();
    const archive = await decodeLsrbArchive(gz);

    expect(archive.meta.id).toBe("triplex_fcc_lane_a_fault_failover");
    expect(archive.meta.highlights[0].kind).toBe("recovery");
    expect(archive.frames.length).toBe(2);
    expect(archive.keyframeIndex?.[0]).toBe(0);
    expect(archive.keyframeIndex?.[1]).toBe(0);
    // Frame 1 (no TLV tail) carries forward bt_active_path, taxi_route, radio_log, touchdowns & violations!
    expect(archive.frames[1].pilot.bt_active_path).toEqual(["Mission", "Cruise"]);
    expect(archive.frames[1].radio_log.length).toBe(1);
    expect(archive.frames[1].checkride.touchdowns.length).toBe(1);
    expect(archive.frames[1].checkride.violations.length).toBe(1);
  });

  it("decodes LSMN manifest.bin", () => {
    const m = new BufBuilder();
    m.fixedAscii("LSMN", 4);
    m.u16(LSRB_PROTOCOL_VERSION);
    m.u16(1);
    m.u64(1735689600);
    m.str16("nominal_kpao_khaf_xc");
    m.str16("Nominal Cross-Country");
    m.str16("KPAO 31 -> KHAF 30");
    m.str16("Desc");
    m.str16("Nominal");
    m.str16("nominal_kpao_khaf_xc.flightreplay.bin.gz");
    m.u32(123456);
    m.f32(420.5);
    m.u32(630);
    m.str16("KPAO");
    m.str16("KHAF");
    m.str16("FLIGHT_COMPLETE");
    m.u8(1);
    m.f32(100.0);

    expect(LSMN_HEADER_BYTES).toBe(16);
    const manifest = decodeLsmnManifest(m.toUint8Array());
    expect(manifest.replays.length).toBe(1);
    expect(manifest.replays[0].id).toBe("nominal_kpao_khaf_xc");
    expect(manifest.replays[0].checkride_passed).toBe(true);
    expect(manifest.replays[0].checkride_score).toBeCloseTo(100, 4);
  });

  it("encodes exact 64 B LSCB commands with sentinels, 12 analog channels, switches, and FCC faults", () => {
    const unchanged = encodeLscbCommand({ cmd_opcode: LSCB_OP_MANUAL_INPUT });
    expect(unchanged.byteLength).toBe(LSCB_PACKET_BYTES);
    const uv = new DataView(unchanged.buffer);
    expect(String.fromCharCode(unchanged[0], unchanged[1], unchanged[2], unchanged[3])).toBe("LSCB");
    expect(uv.getInt16(0x10, true)).toBe(LSCB_ANALOG_UNCHANGED_I16);
    expect(uv.getUint16(0x1c, true)).toBe(LSCB_ANALOG_UNCHANGED_U16);
    expect(uv.getUint16(0x20, true)).toBe(LSCB_ANALOG_UNCHANGED_U16);

    const buf = new Uint8Array(64);
    encodeLscbCommand(
      {
        cmd_opcode: LSCB_OP_INJECT_FCC_FAULT,
        control_mode: "MANUAL",
        paused: false,
        esp_enabled: true,
        time_warp: 2.0,
        scenario_index: 41,
        aileron: 0.5,
        elevator: -0.25,
        throttle: 0.8,
        kollsman_inhg: 30.12,
        com_freq_mhz: 120.1,
        obs_deg: 310.5,
        switches: { master_bat: true, avionics_master: false },
        chaos: "clear_faults",
        fcc_fault_lane: 0,
        fcc_fault_mode: FCC_FAULT_HARDOVER_POS,
        fcc_fault_param: 1.0,
        client_seq: 99,
      },
      buf
    );
    const dv = new DataView(buf.buffer);
    expect(buf[0x04]).toBe(LSCB_OP_INJECT_FCC_FAULT);
    expect(buf[0x05]).toBe(1);
    expect(buf[0x06]).toBe(0);
    expect(buf[0x07]).toBe(1);
    expect(dv.getFloat32(0x08, true)).toBeCloseTo(2.0, 5);
    expect(dv.getUint16(0x0e, true)).toBe(41);
    expect(dv.getInt16(0x10, true)).toBe(5000);
    expect(dv.getInt16(0x12, true)).toBe(-2500);
    expect(dv.getUint16(0x1c, true)).toBe(8000);
    expect(dv.getUint16(0x20, true)).toBe(3012);
    expect(dv.getUint16(0x22, true)).toBe(12100);
    expect(dv.getUint16(0x26, true)).toBe(3105);
    expect(dv.getUint32(0x28, true)).toBe((1 << LSCB_SW_MASTER_BAT) | (1 << LSCB_SW_AVIONICS));
    expect(dv.getUint32(0x2c, true)).toBe(1 << LSCB_SW_MASTER_BAT);
    expect(buf[0x35]).toBe(LSCB_CHAOS_CLEAR_FAULTS);
    expect(buf[0x36]).toBe(0);
    expect(buf[0x37]).toBe(FCC_FAULT_HARDOVER_POS);
    expect(dv.getFloat32(0x38, true)).toBeCloseTo(1.0, 5);
    expect(dv.getUint32(0x3c, true)).toBe(99);
  });

  it("rejects malformed/truncated LSFB, LSWB, LSRB, LSMN headers and overflowing TLV tails safely", async () => {
    const store = new TelemetryStore();

    // Truncated, bad-magic & legacy-version (v4) LSFB
    expect(() => decodeLsfbFrame(new Uint8Array(100), store)).toThrow(/too small/i);
    expect(() => decodeLsfbFrame(new Uint8Array(LSFB_HEADER_BYTES), store)).toThrow(/magic/i);
    const v4Lsfb = buildSampleLsfbFrame({ simTimeS: 1.0, keyframe: false, includeTlv: false });
    new DataView(v4Lsfb.buffer).setUint16(0x004, 4, true);
    expect(() => decodeLsfbFrame(v4Lsfb, store)).toThrow(/LSFB protocol version 4/i);

    // Overflowing TLV byte_len, unknown TLV tag, truncated events/radio/paths/checkride
    const badTlvFrame = buildSampleLsfbFrame({ simTimeS: 5.0, keyframe: true, includeTlv: false });
    const dv = new DataView(badTlvFrame.buffer);
    const tail = new BufBuilder();
    // 1. Unknown tag with valid length (skipped safely)
    tail.u16(999);
    tail.u16(1);
    tail.u32(4);
    tail.u32(0xdeadbeef);
    // 2. Truncated PATHS_AND_STRINGS
    tail.u16(LSFB_TAG_PATHS_AND_STRINGS);
    tail.u16(1);
    tail.u32(5);
    tail.u16(200); // string length > remaining payload -> clamped safely
    tail.u8(65);
    tail.u8(66);
    tail.u8(67);
    // 3. Overflowing byte_len beyond frame size
    tail.u16(LSFB_TAG_EVENTS);
    tail.u16(2);
    tail.u32(0x00ffffff);
    tail.u16(100);
    tail.u8(90);

    const tailBytes = tail.toUint8Array();
    dv.setUint16(0x1d6, tailBytes.length, true);
    const combined = new Uint8Array(LSFB_HEADER_BYTES + tailBytes.length);
    combined.set(badTlvFrame, 0);
    combined.set(tailBytes, LSFB_HEADER_BYTES);
    expect(decodeLsfbFrame(combined, store)).toBe(combined.length);

    // Truncated, bad-magic & legacy-version (v4) LSWB / LSRB / LSMN
    expect(() => decodeLswbWorld(new Uint8Array(32))).toThrow(/too small/i);
    expect(() => decodeLswbWorld(new Uint8Array(200))).toThrow(/magic/i);
    const v4Lswb = buildSampleLswbWorld();
    new DataView(v4Lswb.buffer).setUint16(4, 4, true);
    expect(() => decodeLswbWorld(v4Lswb)).toThrow(/LSWB protocol version 4/i);

    expect(() => decodeLsmnManifest(new Uint8Array(8))).toThrow(/too small/i);
    expect(() => decodeLsmnManifest(new Uint8Array(32))).toThrow(/magic/i);
    const v4Lsmn = new Uint8Array(16);
    v4Lsmn.set(new TextEncoder().encode("LSMN"), 0);
    new DataView(v4Lsmn.buffer).setUint16(4, 4, true);
    expect(() => decodeLsmnManifest(v4Lsmn)).toThrow(/LSMN protocol version 4/i);

    await expect(decodeLsrbArchive(new Uint8Array(16))).rejects.toThrow(/too small/i);
    const badMagicLsrb = new Uint8Array(64);
    await expect(decodeLsrbArchive(badMagicLsrb)).rejects.toThrow(/magic/i);
    const v4Lsrb = new Uint8Array(48);
    v4Lsrb.set(new TextEncoder().encode("LSRB"), 0);
    new DataView(v4Lsrb.buffer).setUint16(4, 4, true);
    await expect(decodeLsrbArchive(v4Lsrb)).rejects.toThrow(/LSRB protocol version 4/i);

    // LSRB with frame_count == 0 rejected
    const zeroFrames = new Uint8Array(48);
    zeroFrames.set(new TextEncoder().encode("LSRB"), 0);
    new DataView(zeroFrames.buffer).setUint16(4, LSRB_PROTOCOL_VERSION, true);
    await expect(decodeLsrbArchive(zeroFrames)).rejects.toThrow(/zero telemetry frames/i);

    // LSRB with truncated world block rejected cleanly (meta_bytes=20 for 10 empty str16)
    const truncWorld = new Uint8Array(256);
    truncWorld.set(new TextEncoder().encode("LSRB"), 0);
    const tv = new DataView(truncWorld.buffer);
    tv.setUint16(4, LSRB_PROTOCOL_VERSION, true);
    tv.setUint32(20, 1, true); // frame_count = 1
    tv.setUint16(36, 20, true); // meta_bytes = 20 (10 empty uint16 lengths)
    tv.setUint16(38, 0, true); // highlights_count = 0
    tv.setUint32(40, 200, true); // world_bytes exceeds buffer (48 + 20 + 200 > 256)
    await expect(decodeLsrbArchive(truncWorld)).rejects.toThrow(/world block exceeds/i);

    // encodeLscbCommand buffer size check + NaN analog fallbacks + numeric enums
    expect(() => encodeLscbCommand({}, new Uint8Array(16))).toThrow(/at least 64 bytes/i);
    const nanCmd = encodeLscbCommand({
      control_mode: 0,
      aileron: Number.NaN,
      throttle: Number.POSITIVE_INFINITY,
      fuel_selector: "LEFT",
      magneto_switch: "START",
      chaos: 5,
      flaps_detent_deg: 20,
      primer_stroke_count: 3,
      takeover: true,
    });
    const ndv = new DataView(nanCmd.buffer);
    expect(nanCmd[0x05]).toBe(0);
    expect(ndv.getInt16(0x10, true)).toBe(LSCB_ANALOG_UNCHANGED_I16);
    expect(ndv.getUint16(0x1c, true)).toBe(LSCB_ANALOG_UNCHANGED_U16);
    expect(nanCmd[0x30]).toBe(20);
    expect(nanCmd[0x31]).toBe(1);
    expect(nanCmd[0x32]).toBe(4);
    expect(nanCmd[0x33]).toBe(3);
    expect(nanCmd[0x34]).toBe(1);
    expect(nanCmd[0x35]).toBe(5);

    // Exercise all LSCB switches, remaining analog channels, unknown enum fallback, and out-of-range LSFB enums
    const fullCmd = encodeLscbCommand({
      control_mode: "AUTONOMOUS",
      paused: true,
      esp_enabled: false,
      rudder: -0.5,
      elevator_trim: 0.25,
      left_brake: 0.2,
      right_brake: 0.3,
      mixture: 0.75,
      nav_freq_mhz: 114.1,
      obs_deg: -45,
      fuel_selector: "UNKNOWN_SEL" as unknown as FuelSelector,
      magneto_switch: "UNKNOWN_MAG" as unknown as MagnetoPosition,
      chaos: "carb_ice",
      switches: {
        parking_brake: true,
        master_bat: false,
        master_alt: true,
        avionics_master: true,
        pitot_heat: true,
        carb_heat: false,
        beacon_light: true,
        nav_lights: false,
        strobe_lights: true,
        taxi_light: false,
        landing_light: true,
        primer_locked: false,
      },
    });
    expect(fullCmd[0x05]).toBe(0);
    expect(fullCmd[0x06]).toBe(1);
    expect(fullCmd[0x07]).toBe(0);
    expect(fullCmd[0x31]).toBe(0xff);
    expect(fullCmd[0x32]).toBe(0xff);

    const wxChaosCmd = encodeLscbCommand({ chaos: "thunderstorm_cell" });
    expect(wxChaosCmd[0x35]).toBe(24);
    const fzChaosCmd = encodeLscbCommand({ chaos: "arctic_deep_freeze" });
    expect(fzChaosCmd[0x35]).toBe(28);

    // Out-of-range LSFB enum indices fall back safely to default strings
    const weirdLsfb = buildSampleLsfbFrame({ simTimeS: 1.0, keyframe: true, includeTlv: true });
    weirdLsfb[0x1b0] = 99;
    weirdLsfb[0x1b1] = 99;
    weirdLsfb[0x1b4] = 99;
    weirdLsfb[0x1b5] = 99;
    weirdLsfb[0x1b6] = 99;
    weirdLsfb[0x1b7] = 99;
    weirdLsfb[0x1d4] = 99;
    weirdLsfb[0x21c] = 99;
    weirdLsfb[0x21d] = 99;
    // TAG_CLOUDS starts after TAG_ADSB (8+48=56 B) and TAG_GLIDE_RING (8+24=32 B) -> 544 + 88 + 8 + 60
    weirdLsfb[LSFB_HEADER_BYTES + 56 + 32 + 8 + 60] = 99;
    const wStore = new TelemetryStore();
    decodeLsfbFrame(weirdLsfb, wStore);
    expect(wStore.liveFrame.pilot.fcc?.redundancy_mode).toBe("TRIPLEX");
    expect(wStore.liveFrame.pilot.fcc?.active_lane).toBe("A");
    expect(wStore.liveFrame.pilot.active_tracon_sector).toBe("");
    expect(wStore.liveFrame.precip_type).toBe("NONE");
    expect(wStore.liveFrame.surface_contamination).toBe("DRY");
    expect(wStore.liveFrame.weather_clouds[0].precip_type).toBe("NONE");
  });

  it("decodes LSWB worlds containing PAPI, ILS, taxiway nodes/edges, obstacles, airspace, TRACON, and IFR procedures", () => {
    const w = new BufBuilder();
    w.fixedAscii("LSWB", 4);
    w.u16(LSRB_PROTOCOL_VERSION);
    w.u16(9);
    w.f64(37.6);
    w.f64(-122.3);
    w.f32(13);
    w.fixedAscii("KSFO", 4);

    const dirOff = LSWB_HEADER_BYTES;
    for (let i = 0; i < 9; i++) {
      w.u32(0);
      w.u32(0);
    }
    const dir: { off: number; cnt: number }[] = [];
    const begin = (cnt: number) => dir.push({ off: w.length, cnt });

    // 0: airports (1 with PAPI + ILS + 2 nodes + 1 edge)
    begin(1);
    w.fixedAscii("KSFO", 4);
    w.str16("San Francisco");
    w.f64(37.6188);
    w.f64(-122.3754);
    w.f32(13);
    w.f32(13);
    w.f32(1000);
    w.u8(1);
    w.str8("B");
    for (let k = 0; k < 5; k++) {
      w.u8(1);
      w.f32(120.5);
    }
    w.u16(1);
    w.str8("10L/28R");
    w.f32(11870);
    w.f32(200);
    w.str8("ASPHALT");
    for (let end = 0; end < 2; end++) {
      w.str8(end === 0 ? "10L" : "28R");
      w.f64(37.61);
      w.f64(-122.37);
      w.f32(13);
      w.f32(293);
      w.f32(280);
      w.f32(0);
      w.u8(end);
      w.u8(1); // hasPapi
      w.f64(37.611);
      w.f64(-122.371);
      w.f32(3.0);
      w.u8(0);
      w.f32(300);
      w.u8(1); // hasIls
      w.str8("ISFO");
      w.f32(111.7);
      w.f32(293);
      w.f32(280);
      w.f32(3.0);
      w.f64(37.62);
      w.f64(-122.38);
      w.f64(37.61);
      w.f64(-122.37);
      w.f32(13);
      w.f32(18);
    }
    w.u16(2); // nodes
    w.str8("N1");
    w.u8(0);
    w.f64(37.61);
    w.f64(-122.37);
    w.u8(1);
    w.f32(90);
    w.str8("Gate");
    w.str8("");
    w.str8("N2");
    w.u8(3);
    w.f64(37.62);
    w.f64(-122.38);
    w.u8(0);
    w.str8("Hold");
    w.str8("28R");
    w.u16(1); // edges
    w.str8("N1");
    w.str8("N2");
    w.str8("A");
    w.f32(15);
    w.f32(12);
    w.u8(2);

    begin(0); // 1: emergency fields
    begin(0); // 2: terrain patches

    // 3: obstacles (1)
    begin(1);
    w.str8("OBS1");
    w.str8("TOWER");
    w.str16("SFO Tower");
    w.f64(37.619);
    w.f64(-122.376);
    w.f32(13);
    w.f32(190);
    w.f32(14);
    w.f32(14);
    w.f32(298);
    w.u8(1);
    w.str8("KSFO");

    // 4: airspace (1 polygon)
    begin(1);
    w.str8("SFO_B");
    w.str16("SFO Class B");
    w.u8(0);
    w.str8("KSFO");
    w.f32(0);
    w.f32(10000);
    w.u8(1);
    w.f64(37.6188);
    w.f64(-122.3754);
    w.f32(0);
    w.f32(10);
    w.u8(0);
    w.u8(0);
    w.u16(3);
    w.f64(37.6);
    w.f64(-122.4);
    w.f64(37.7);
    w.f64(-122.4);
    w.f64(37.65);
    w.f64(-122.3);

    // 5: tracon_sectors (1)
    begin(1);
    w.str8("NCT_PENINSULA");
    w.str16("NorCal Peninsula");
    w.str8("NORCAL APPROACH");
    w.u8(0);
    w.f32(135.65);
    w.u8(1);
    w.f32(120.9);
    w.u8(1);
    w.str8("KSFO");
    w.u16(3);
    w.f64(37.4);
    w.f64(-122.5);
    w.f64(37.8);
    w.f64(-122.5);
    w.f64(37.6);
    w.f64(-122.1);
    w.f32(2500);
    w.u8(1);
    w.f64(37.6);
    w.f64(-122.35);

    // 6: procedure (1)
    begin(1);
    w.str16("KSFO_RNAV_28R");
    w.fixedAscii("KSFO", 4);
    w.str8("28R");
    w.u8(1);
    w.str16("RNAV (GPS) RWY 28R");
    w.f32(293);
    w.f32(280);
    w.f32(3.0);
    w.u8(1);
    w.f32(213);
    w.u8(0);
    w.f32(0.75);
    w.str8("");
    w.u8(0);
    w.u8(1);
    // iaf_fixes (1)
    w.u16(1);
    w.str8("CEPIN");
    w.f64(37.5);
    w.f64(-122.2);
    w.str8("IAF");
    w.f32(3000);
    w.u8(0);
    // final_legs (1)
    w.u16(1);
    w.str8("RW28R");
    w.f64(37.61);
    w.f64(-122.37);
    w.str8("MAP");
    w.f32(213);
    w.u8(1);
    w.f32(0.0);
    // missed_hold
    w.str8("MAHP");
    w.f64(37.7);
    w.f64(-122.5);
    w.f32(293);
    w.f32(280);
    w.u8(0);
    w.f32(60);
    w.u8(1);
    w.f32(4.0);
    w.f32(3000);
    w.u8(0);
    w.str8("");
    w.u8(0);
    // hasIafHold = 0
    w.u8(0);

    begin(0); // 7: flight_plan
    begin(0); // 8: scenario_catalog

    for (let i = 0; i < 9; i++) {
      w.patchU32(dirOff + i * 8, dir[i].off);
      w.patchU32(dirOff + i * 8 + 4, dir[i].cnt);
    }
    const world = decodeLswbWorld(w.toUint8Array());
    expect(world.airports[0].runways[0].end_b.ils?.ident).toBe("ISFO");
    expect(world.obstacles.length).toBe(1);
    expect(world.airspace[0].polygon_latlon?.length).toBe(3);
    expect(world.tracon_sectors?.[0].id).toBe("NCT_PENINSULA");
    expect(world.procedure?.id).toBe("KSFO_RNAV_28R");
  });

  it("throws explicit bounds errors on truncated LSWB terrain maskLen and str16/str8 fields", () => {
    // Craft a 148-byte LSWB v5 payload with 1 terrain patch claiming maskLen = 99999
    const makeLswbHeader = (b: BufBuilder) => {
      b.fixedAscii("LSWB", 4);
      b.u16(LSRB_PROTOCOL_VERSION);
      b.u16(1);
      b.f64(37.4611);
      b.f64(-122.115);
      b.f32(4.4);
      b.fixedAscii("KPAO", 4);
    };

    const w = new BufBuilder();
    makeLswbHeader(w);
    const dirOff = w.length;
    for (let i = 0; i < 9; i++) {
      w.u32(0);
      w.u32(0);
    }
    const patchOff = w.length; // 104
    w.str8(""); // 1 B (105)
    w.u8(0); // 1 B (106)
    w.f64(37.4);
    w.f64(37.5);
    w.f64(-122.2);
    w.f64(-122.1); // 32 B (138)
    w.u16(0); // n_lat (140)
    w.u16(0); // n_lon (142)
    w.u32(99999); // overflowing maskLen! (146)
    while (w.length < 148) {
      w.u8(0);
    }
    const bytes = w.toUint8Array();
    const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    for (let i = 0; i < 9; i++) {
      dv.setUint32(dirOff + i * 8, i === 2 ? patchOff : bytes.length, true);
      dv.setUint32(dirOff + i * 8 + 4, i === 2 ? 1 : 0, true);
    }
    expect(bytes.length).toBe(148);
    expect(() => decodeLswbWorld(bytes)).toThrow(/out of bounds|subBytes/i);

    // Truncated str8 in section 0 (via str8 after fixedAscii icao) and truncated str16 (airport name)
    const truncStr8 = new BufBuilder();
    makeLswbHeader(truncStr8);
    const dir8 = truncStr8.length;
    for (let i = 0; i < 9; i++) {
      truncStr8.u32(0);
      truncStr8.u32(0);
    }
    const apOff8 = truncStr8.length;
    truncStr8.u8(50); // patch id str8 in section 2 claiming 50 bytes when 0 left!
    const b8 = truncStr8.toUint8Array();
    const dv8 = new DataView(b8.buffer, b8.byteOffset, b8.byteLength);
    for (let i = 0; i < 9; i++) {
      dv8.setUint32(dir8 + i * 8, i === 2 ? apOff8 : b8.length, true);
      dv8.setUint32(dir8 + i * 8 + 4, i === 2 ? 1 : 0, true);
    }
    expect(() => decodeLswbWorld(b8)).toThrow(/out of bounds|str8/i);

    const truncStr16 = new BufBuilder();
    makeLswbHeader(truncStr16);
    const dir16 = truncStr16.length;
    for (let i = 0; i < 9; i++) {
      truncStr16.u32(0);
      truncStr16.u32(0);
    }
    const apOff16 = truncStr16.length;
    truncStr16.fixedAscii("KPAO", 4);
    truncStr16.u16(500); // airport name str16 claiming 500 bytes when 0 left!
    const b16 = truncStr16.toUint8Array();
    const dv16 = new DataView(b16.buffer, b16.byteOffset, b16.byteLength);
    for (let i = 0; i < 9; i++) {
      dv16.setUint32(dir16 + i * 8, i === 0 ? apOff16 : b16.length, true);
      dv16.setUint32(dir16 + i * 8 + 4, i === 0 ? 1 : 0, true);
    }
    expect(() => decodeLswbWorld(b16)).toThrow(/out of bounds|str16/i);
  });

  it("decodes 6-bit LSRB v5 phase_enum values >= 32 (ConvectiveStormEscape, ColdOilWarmup, PreflightRejected, ManualTakeover)", () => {
    const store = new TelemetryStore();
    const f32 = buildSampleLsfbFrame({ simTimeS: 10.0, keyframe: false, includeTlv: false });
    const dv32 = new DataView(f32.buffer, f32.byteOffset, f32.byteLength);
    const baseFlags = dv32.getUint32(0x0a0, true) & ~(0x3f << 21);
    dv32.setUint32(0x0a0, (baseFlags | (32 << 21)) >>> 0, true);
    decodeLsfbFrame(f32, store);
    expect(store.liveFrame.pilot.phase).toBe("ConvectiveStormEscape");

    dv32.setUint32(0x0a0, (baseFlags | (33 << 21)) >>> 0, true);
    decodeLsfbFrame(f32, store);
    expect(store.liveFrame.pilot.phase).toBe("ColdOilWarmup");

    dv32.setUint32(0x0a0, (baseFlags | (34 << 21)) >>> 0, true);
    decodeLsfbFrame(f32, store);
    expect(store.liveFrame.pilot.phase).toBe("PreflightRejected");

    dv32.setUint32(0x0a0, (baseFlags | (35 << 21)) >>> 0, true);
    decodeLsfbFrame(f32, store);
    expect(store.liveFrame.pilot.phase).toBe("ManualTakeover");
  });

  it("supports decodeLsfbFrame commitMode='suppress' and strict wire enum parsers/normalizers", () => {
    const store = new TelemetryStore();
    const frameBytes = buildSampleLsfbFrame({ simTimeS: 4.0, keyframe: true, includeTlv: true });

    decodeLsfbFrame(frameBytes, store, 0, "suppress");
    expect(store.hasFrame).toBe(false);
    expect(store.trailCount).toBe(0);

    decodeLsfbFrame(frameBytes, store, 0, "commit");
    expect(store.hasFrame).toBe(true);
    expect(store.trailCount).toBe(1);

    // Wire enum parsers & fallbacks
    expect(parseMissionOutcome("DIVERSION_LANDING_SAFE")).toBe("DIVERSION_LANDING_SAFE");
    expect(parseMissionOutcome("SIMPLEX_SAFE_ENVELOPE_ACTIVE")).toBe("SIMPLEX_SAFE_ENVELOPE_ACTIVE");
    expect(parseMissionOutcome("BOGUS_OUTCOME")).toBe("IN_PROGRESS");

    expect(parseChecklistId("ColdAndDarkStartup")).toBe("ColdAndDarkStartup");
    expect(parseChecklistId("Climb")).toBe("Climb");
    expect(parseChecklistId("FAR91113_HEAD_ON")).toBe("FAR91113_HEAD_ON");
    expect(parseChecklistId("IFR_RNAV_LPV_Final")).toBe("IFR_RNAV_LPV_Final");
    expect(parseChecklistId("ILS_KSJC_30L")).toBe("ILS_KSJC_30L");
    expect(parseChecklistId("PreflightWeightAndBalance_OVER_GROSS")).toBe(
      "PreflightWeightAndBalance_OVER_GROSS"
    );
    expect(parseChecklistId("PreflightWeightAndBalance_")).toBe("");
    expect(parseChecklistId("PreflightWeightAndBalance_   ")).toBe("");
    expect(parseChecklistId("FAR91113_   ")).toBe("");
    expect(parseChecklistId("IFR_")).toBe("");
    expect(parseChecklistId("ILS_  ")).toBe("");
    expect(parseChecklistId("UNRECOGNIZED")).toBe("");

    expect(parseAbortReason("")).toBeNull();
    expect(parseAbortReason("LOW_OIL_PRESSURE")).toBe("LOW_OIL_PRESSURE");
    expect(parseAbortReason("PREFLIGHT_WB_REJECTED: OVER_GROSS")).toBe(
      "PREFLIGHT_WB_REJECTED: OVER_GROSS"
    );
    expect(parseAbortReason("OTHER_ABORT")).toBe("PREFLIGHT_WB_REJECTED");

    expect(parseHoldingEntryType("TEARDROP")).toBe("TEARDROP");
    expect(parseHoldingEntryType("INVALID")).toBe("");

    expect(parseSurfaceType("turf")).toBe("TURF");
    expect(parseSurfaceType("AG_FIELD")).toBe("AG_FIELD");
    expect(parseSurfaceType("MUD", "DIRT")).toBe("DIRT");

    expect(parseObstacleKind("bridge")).toBe("BRIDGE");
    expect(parseObstacleKind("UNKNOWN")).toBe("TOWER");

    expect(parseApproachFixRole("faf")).toBe("FAF");
    expect(parseApproachFixRole("UNKNOWN")).toBe("IAF");

    expect(parseCheckrideViolationCode("HARD_LANDING")).toBe("HARD_LANDING");
    expect(parseCheckrideViolationCode("UNKNOWN_CODE")).toBe("VNE_EXCEEDED");

    expect(normalizeTouchdownRunwayEndId("OFF_")).toBe("OFF_FIELD");
    expect(normalizeTouchdownRunwayEndId("WATE")).toBe("WATER_DITCHING");
    expect(normalizeTouchdownRunwayEndId("31")).toBe("31");
  });

  it("decodes AirspaceClass E/G, HoldingNavSource VOR_DME, VorToFrom OFF, and non-zero LSFB bitfields", () => {
    // Build an LSWB with Class E & Class G airspace, VOR_DME holding pattern, and vor_to_from_final=OFF (0)
    const w = new BufBuilder();
    w.fixedAscii("LSWB", 4);
    w.u16(LSRB_PROTOCOL_VERSION);
    w.u16(10);
    w.f64(37.5);
    w.f64(-122.1);
    w.f32(10);
    w.fixedAscii("KPAO", 4);

    const dirOff = LSWB_HEADER_BYTES;
    for (let i = 0; i < 9; i++) {
      w.u32(0);
      w.u32(0);
    }
    const dir: { off: number; cnt: number }[] = [];
    const begin = (cnt: number) => dir.push({ off: w.length, cnt });

    begin(0); // 0: airports
    begin(0); // 1: emergency fields
    begin(0); // 2: terrain patches
    begin(0); // 3: obstacles

    // 4: airspace (E=4, G=5)
    begin(2);
    for (const [id, cls] of [
      ["CLASS_E_1", 4],
      ["CLASS_G_1", 5],
    ] as const) {
      w.str8(id);
      w.str16(id);
      w.u8(cls);
      w.str8("");
      w.f32(700);
      w.f32(17999);
      w.u8(0);
      w.f64(37.5);
      w.f64(-122.1);
      w.f32(0);
      w.f32(10);
      w.u8(0);
      w.u8(0);
      w.u16(0);
    }

    begin(0); // 5: tracon

    // 6: procedure with vor_to_from_final = 0 (OFF) and missed_hold nav_source = 2 (VOR_DME)
    begin(1);
    w.str16("KCCR_VOR_19R");
    w.fixedAscii("KCCR", 4);
    w.str8("19R");
    w.u8(2); // VOR_DME
    w.str16("VOR/DME RWY 19R");
    w.f32(205);
    w.f32(192);
    w.f32(3.0);
    w.u8(0);
    w.u8(1);
    w.f32(420);
    w.f32(1.0);
    w.str8("CCR");
    w.u8(1);
    w.f32(117.0);
    w.u8(0); // vor_to_from_final = OFF
    w.u16(0); // iaf_fixes
    w.u16(0); // final_legs
    // missed_hold
    w.str8("CCR");
    w.f64(37.98);
    w.f64(-122.05);
    w.f32(205);
    w.f32(192);
    w.u8(0);
    w.f32(60);
    w.u8(0);
    w.f32(2000);
    w.u8(2); // VOR_DME
    w.str8("CCR");
    w.u8(1);
    w.f32(117.0);
    w.u8(0); // hasIafHold

    begin(0); // 7: flight_plan
    begin(0); // 8: scenario_catalog

    for (let i = 0; i < 9; i++) {
      w.patchU32(dirOff + i * 8, dir[i].off);
      w.patchU32(dirOff + i * 8 + 4, dir[i].cnt);
    }
    const world = decodeLswbWorld(w.toUint8Array());
    expect(world.airspace[0].airspace_class).toBe("E");
    expect(world.airspace[1].airspace_class).toBe("G");
    expect(world.procedure?.vor_to_from_final).toBe("OFF");
    expect(world.procedure?.missed_hold?.nav_source).toBe("VOR_DME");

    // Non-zero LSFB field_ops_mode, nav_position_source, nav_cdi_source, and vor_to_from bitfields
    const store = new TelemetryStore();
    const frame = buildSampleLsfbFrame({ simTimeS: 5.0, keyframe: false, includeTlv: false });
    const dv = new DataView(frame.buffer, frame.byteOffset, frame.byteLength);
    // inst_flags: vor_to_from = 2 (FROM) at bits 13..14
    dv.setUint32(0x120, 2 << 13, true);
    // pilot_flags_hi: field_ops_mode=2 (SOFT) bits 8..9, nav_pos_source=1 (VOR_DME) bits 10..11, nav_cdi_source=3 (LPV) bits 12..14, traffic_alert=3 (RA) bits 15..16
    dv.setUint32(0x1ac, (2 << 8) | (1 << 10) | (3 << 12) | (3 << 15), true);
    decodeLsfbFrame(frame, store);
    expect(store.liveFrame.instruments.vor_to_from).toBe("FROM");
    expect(store.liveFrame.pilot.field_ops_mode).toBe("SOFT");
    expect(store.liveFrame.pilot.voter.nav_position_source).toBe("VOR_DME");
    expect(store.liveFrame.pilot.nav_cdi_source).toBe("LPV");
    expect(store.liveFrame.pilot.traffic_alert_level).toBe("RA");

    // Second frame with SHORT, DR, LNAV, TO
    dv.setUint32(0x120, 1 << 13, true);
    dv.setUint32(0x1ac, (1 << 8) | (2 << 10) | (4 << 12) | (1 << 15), true);
    decodeLsfbFrame(frame, store);
    expect(store.liveFrame.instruments.vor_to_from).toBe("TO");
    expect(store.liveFrame.pilot.field_ops_mode).toBe("SHORT");
    expect(store.liveFrame.pilot.voter.nav_position_source).toBe("DR");
    expect(store.liveFrame.pilot.nav_cdi_source).toBe("LNAV");
    expect(store.liveFrame.pilot.traffic_alert_level).toBe("PROXIMITY");
  });

  it("rejects corrupt LSRB/LSWB sizes before allocation and prevents stale TLV/phase leaks on corrupt LSFB frames", async () => {
    // 1. Out-of-range phaseEnum >= FLIGHT_PHASES.length resets to ColdAndDark without retaining stale phase,
    //    and missing TLV tail resets transient adsb_targets / glide_footprint_ring / weather_clouds unconditionally.
    const store = new TelemetryStore();
    const validWithTlv = buildSampleLsfbFrame({ simTimeS: 1.0, keyframe: true, includeTlv: true });
    decodeLsfbFrame(validWithTlv, store);
    expect(store.liveFrame.pilot.phase).toBe("CruiseNavigation");
    expect(store.liveFrame.adsb_targets.length).toBe(1);
    expect(store.liveFrame.glide_footprint_ring.length).toBe(3);
    expect(store.liveFrame.weather_clouds.length).toBe(1);

    const corruptNoTlv = buildSampleLsfbFrame({ simTimeS: 2.0, keyframe: false, includeTlv: false });
    const dv = new DataView(corruptNoTlv.buffer, corruptNoTlv.byteOffset, corruptNoTlv.byteLength);
    // Header claims non-zero counts while tailBytes == 0, and sets phaseEnum = 63 (out of range)
    dv.setUint16(0x1f8, 2, true);
    corruptNoTlv[0x1fa] = 4;
    corruptNoTlv[0x1fb] = 2;
    const baseFlags = dv.getUint32(0x0a0, true) & ~(0x3f << 21);
    dv.setUint32(0x0a0, (baseFlags | (63 << 21)) >>> 0, true);
    decodeLsfbFrame(corruptNoTlv, store);
    expect(store.liveFrame.pilot.phase).toBe("ColdAndDark");
    expect(store.liveFrame.adsb_targets).toEqual([]);
    expect(store.liveFrame.glide_footprint_ring).toEqual([]);
    expect(store.liveFrame.weather_clouds).toEqual([]);
    expect(store.adsbCount).toBe(0);
    expect(store.glideRingCount).toBe(0);
    expect(store.cloudCount).toBe(0);

    // 2. Corrupt LSWB terrain patch with huge n_lat * n_lon rejected BEFORE Int16Array allocation
    const w = new BufBuilder();
    w.fixedAscii("LSWB", 4);
    w.u16(LSRB_PROTOCOL_VERSION);
    w.u16(1);
    w.f64(37.4611);
    w.f64(-122.115);
    w.f32(4);
    w.fixedAscii("KPAO", 4);
    const dirOff = LSWB_HEADER_BYTES;
    for (let i = 0; i < 9; i++) {
      w.u32(0);
      w.u32(0);
    }
    const patchOff = w.length;
    w.str8("bad_patch");
    w.u8(1);
    w.f64(37.4);
    w.f64(37.5);
    w.f64(-122.2);
    w.f64(-122.1);
    w.u16(60000);
    w.u16(60000); // 3.6e9 cells * 2 bytes!
    const badPatchBytes = w.toUint8Array();
    const bdv = new DataView(badPatchBytes.buffer);
    for (let i = 0; i < 9; i++) {
      bdv.setUint32(dirOff + i * 8, i === 2 ? patchOff : badPatchBytes.length, true);
      bdv.setUint32(dirOff + i * 8 + 4, i === 2 ? 1 : 0, true);
    }
    expect(() => decodeLswbWorld(badPatchBytes)).toThrow(/elevation grid out of bounds/i);

    // 3. Corrupt LSRB frame_count (e.g. 0xffffffff on tiny buffer) rejected BEFORE Array allocation
    const lswb = buildSampleLswbWorld();
    const lsrbBadFrames = new BufBuilder();
    lsrbBadFrames.fixedAscii("LSRB", 4);
    lsrbBadFrames.u16(LSRB_PROTOCOL_VERSION);
    lsrbBadFrames.u16(0);
    lsrbBadFrames.f64(1.0);
    lsrbBadFrames.f32(1.0);
    lsrbBadFrames.u32(0x10000000); // huge frame_count
    lsrbBadFrames.u32(1);
    lsrbBadFrames.f32(100);
    lsrbBadFrames.u8(1);
    lsrbBadFrames.u8(0);
    lsrbBadFrames.u8(0);
    lsrbBadFrames.u8(0);
    lsrbBadFrames.u16(20); // 10 empty str16
    lsrbBadFrames.u16(0); // 0 highlights
    lsrbBadFrames.u32(lswb.length);
    lsrbBadFrames.u32(LSFB_HEADER_BYTES);
    for (let k = 0; k < 10; k++) lsrbBadFrames.u16(0);
    lsrbBadFrames.bytes(lswb);
    lsrbBadFrames.bytes(new Uint8Array(LSFB_HEADER_BYTES));
    await expect(decodeLsrbArchive(lsrbBadFrames.toUint8Array())).rejects.toThrow(
      /frame_count.*exceeds available frame bytes/i
    );

    // 4. Corrupt LSRB highlight labelLen exceeding buffer rejected cleanly
    const lsrbBadLabel = new BufBuilder();
    lsrbBadLabel.fixedAscii("LSRB", 4);
    lsrbBadLabel.u16(LSRB_PROTOCOL_VERSION);
    lsrbBadLabel.u16(0);
    lsrbBadLabel.f64(1.0);
    lsrbBadLabel.f32(1.0);
    lsrbBadLabel.u32(1);
    lsrbBadLabel.u32(1);
    lsrbBadLabel.f32(100);
    lsrbBadLabel.u8(1);
    lsrbBadLabel.u8(0);
    lsrbBadLabel.u8(0);
    lsrbBadLabel.u8(0);
    lsrbBadLabel.u16(20);
    lsrbBadLabel.u16(1); // 1 highlight
    lsrbBadLabel.u32(0);
    lsrbBadLabel.u32(0);
    for (let k = 0; k < 10; k++) lsrbBadLabel.u16(0);
    lsrbBadLabel.f64(0.5);
    lsrbBadLabel.u8(0);
    lsrbBadLabel.u8(0);
    lsrbBadLabel.u16(50000); // labelLen > buffer
    lsrbBadLabel.u32(0);
    await expect(decodeLsrbArchive(lsrbBadLabel.toUint8Array())).rejects.toThrow(
      /highlight label out of bounds/i
    );
  });
});
