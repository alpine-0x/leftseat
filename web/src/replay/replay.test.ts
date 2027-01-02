import { describe, expect, it } from "vitest";
import { formatClock } from "../console/ReplayTimelineBar";
import {
  decodeLsmnManifest,
  LSFB_HEADER_BYTES,
  LSRB_PROTOCOL_VERSION,
  LSWB_HEADER_BYTES,
} from "../protocol/binaryCodec";
import type { FlightTelemetryFrame } from "../types/telemetry";
import {
  buildTrailUpToTime,
  findFrameBracket,
  interpolateTelemetryFrame,
  lerpAngleDeg,
} from "./replayInterpolator";
import {
  decodeReplayArrayBuffer,
  fetchReplayArchive,
  fetchReplayManifest,
  resolveReplayAssetUrl,
} from "./replayLoader";

function makeFrame(
  t: number,
  overrides: Partial<FlightTelemetryFrame> = {}
): FlightTelemetryFrame {
  return {
    sim_time_s: t,
    lat_deg: 37.46 + t * 0.001,
    lon_deg: -122.11 - t * 0.001,
    alt_msl_ft: 100 + t * 10,
    alt_agl_ft: 96 + t * 10,
    heading_true_deg: 350,
    pitch_deg: 2,
    roll_deg: -5,
    tas_kt: 85,
    ias_kt: 84,
    groundspeed_kt: 83,
    vertical_speed_fpm: 500,
    load_factor_g: 1.0,
    alpha_deg: 4.5,
    weight_on_wheels: false,
    rpm: 2400,
    oil_pressure_psi: 75,
    oil_temp_f: 185,
    cht_f: 360,
    egt_f: 1320,
    bus_voltage_v: 28.0,
    ammeter_a: 2.0,
    fuel_left_gal: 19.5,
    fuel_right_gal: 19.5,
    wind_from_deg: 310,
    wind_speed_kt: 6,
    visibility_sm: 10,
    ceiling_agl_ft: 12000,
    gross_weight_lbs: 1920,
    cg_x_in: 42.4,
    airframe_ice_fraction: 0,
    orographic_vertical_fpm: 0,
    runway_surface: "ASPHALT",
    precip_type: "NONE",
    precip_rate_norm: 0,
    nexrad_dbz: 0,
    turbulence_intensity: 0,
    convective_vertical_fpm: 0,
    lightning_intensity: 0,
    surface_contamination: "DRY",
    runway_rcc: 6,
    gear_static_friction: 0.8,
    density_altitude_ft: 100,
    isa_delta_t_c: 0,
    prop_windmilling: false,
    fd_pitch_deg: 3.0,
    fd_roll_deg: -4.0,
    fd_active: true,
    events: ["LIFTOFF"],
    scenario_id: "test_replay",
    time_warp: 1,
    paused: false,
    instruments: {
      ias_kt: 84,
      altimeter_ft: 100 + t * 10,
      vsi_fpm: 500,
      attitude_pitch_deg: 2,
      attitude_roll_deg: -5,
      dg_heading_deg: 350,
      vacuum_inhg: 5.0,
      turn_rate_dps: 0,
      slip_ball_norm: 0,
      turn_coord_powered: true,
      mag_compass_deg: 336,
      tach_rpm: 2400,
      oil_pressure_psi: 75,
      oil_temp_f: 185,
      cht_f: 360,
      egt_f: 1320,
      fuel_left_gal: 19.5,
      fuel_right_gal: 19.5,
      fuel_flow_gph: 8.5,
      engine_roughness_g: 0.01,
      engine_audible_firing: true,
      bus_voltage_v: 28.0,
      ammeter_a: 2.0,
      low_volts_annunciator: false,
      flaps_position_deg: 0,
      oat_c: 15,
      avionics_powered: true,
      gps_valid: true,
      gps_waas_lpv_valid: true,
      runway_in_sight: true,
      gps_groundspeed_kt: 83,
      gps_track_deg: 350,
      radar_alt_valid: true,
      radar_alt_agl_ft: 96 + t * 10,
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
      weight_on_wheels: false,
    },
    actuators: {
      aileron: -0.1,
      elevator: 0.05,
      rudder: 0.02,
      elevator_trim: 0,
      left_brake: 0,
      right_brake: 0,
      parking_brake: false,
      flaps_detent_deg: 0,
      throttle: 1.0,
      mixture: 1.0,
      carb_heat: false,
      primer_stroke_count: 2,
      primer_locked: true,
      fuel_selector: "BOTH",
      magneto_switch: "BOTH",
      master_bat: true,
      master_alt: true,
      avionics_master: true,
      pitot_heat: false,
      beacon_light: true,
      nav_lights: true,
      strobe_lights: true,
      taxi_light: false,
      landing_light: true,
      esp_enabled: true,
      starter_crank_lockout: false,
      kollsman_inhg: 29.92,
      com_freq_mhz: 118.6,
      nav_freq_mhz: 114.1,
      obs_deg: 310,
      squawk_code: 1200,
    },
    pilot: {
      control_mode: "AUTONOMOUS",
      phase: "Climb",
      active_checklist: "Climb",
      active_node: "ClimbOut",
      bt_active_path: ["Mission", "Climb"],
      outcome: "IN_PROGRESS",
      abort_reason: null,
      active_waypoint: "WPT1",
      departure_icao: "KPAO",
      destination_icao: "KHAF",
      destination_runway_id: "30",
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
      voter: {
        pitot_blocked: false,
        pitot_heat_recommended: false,
        vacuum_gyro_failed: false,
        partial_panel_active: false,
        raw_pitot_ias_kt: 84,
        aero_ias_kt: 84,
        gps_wind_ias_kt: 84,
        estimated_ias_kt: 84,
        estimated_pitch_deg: 2,
        estimated_roll_deg: -5,
        estimated_heading_true_deg: 350,
        estimated_alt_msl_ft: 100 + t * 10,
        estimated_vsi_fpm: 500,
        wind_from_true_deg: 310,
        wind_speed_kt: 6,
        static_port_blocked: false,
        nav_position_source: "GPS",
      },
    },
    adsb_targets: [
      {
        icao_hex: "A17201",
        callsign: "N441HF",
        lat_deg: 37.5,
        lon_deg: -122.5,
        alt_msl_ft: 1000,
        groundspeed_kt: 80,
        track_deg: 355,
        vertical_rate_fpm: 0,
        on_ground: false,
        threat_level: "NONE",
      },
    ],
    glide_footprint_ring: [],
    weather_clouds: [
      {
        name: "SQUALL_1",
        center_lat_deg: 37.9,
        center_lon_deg: -121.7,
        radius_nm: 6.0,
        cloud_base_msl_ft: 2200,
        cloud_top_msl_ft: 28000,
        visibility_sm: 0.8,
        precip_type: "THUNDERSTORM_HAIL",
        precip_rate_norm: 0.8,
        nexrad_dbz: 52.0,
        drift_heading_deg: 85,
        drift_speed_kt: 18,
        lightning_intensity: 0.7,
        is_convective: true,
        hail_likely: true,
      },
    ],
    radio_log: [],
    checkride: {
      passed: true,
      score: 100,
      duration_s: t,
      max_ias_kt: 84,
      max_load_factor_g: 1.05,
      min_load_factor_g: 0.95,
      taxi_max_straight_kt: 9.5,
      taxi_max_turn_kt: 4.0,
      taxi_centerline_rms_m: 0.4,
      started_cold_and_dark: true,
      engine_started: true,
      took_off: true,
      landed_on_runway: false,
      exited_runway: false,
      returned_to_parking: false,
      shutdown_secured: false,
      runup_mag_right_checked: true,
      runup_mag_left_checked: true,
      runup_carb_heat_checked: true,
      carb_heat_used_on_approach: false,
      high_da_mixture_leaned: false,
      airspace_bust_count: 0,
      min_airborne_traffic_sep_nm: 999.0,
      min_ground_traffic_sep_m: 9999.0,
      atc_handoffs_completed: 0,
      touchdowns: [],
      violations: [],
    },
    active_faults: {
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
    },
    ...overrides,
  };
}

function buildMinimalBinaryLsrb(id: string): Uint8Array {
  const enc = new TextEncoder();
  const str16 = (s: string) => {
    const b = enc.encode(s);
    const out = new Uint8Array(2 + b.length);
    new DataView(out.buffer).setUint16(0, b.length, true);
    out.set(b, 2);
    return out;
  };
  const concat = (...parts: Uint8Array[]) => {
    const total = parts.reduce((acc, p) => acc + p.length, 0);
    const out = new Uint8Array(total);
    let off = 0;
    for (const p of parts) {
      out.set(p, off);
      off += p.length;
    }
    return out;
  };

  const meta = concat(
    str16(id),
    str16("Binary Test"),
    str16("KPAO -> KHAF"),
    str16("Desc"),
    str16("Nominal"),
    str16("KPAO"),
    str16("KHAF"),
    str16("31"),
    str16("30"),
    str16("FLIGHT_COMPLETE")
  );

  // Minimal 104 B LSWB (32 B header + 9*8 B section dir pointing to end)
  const lswb = new Uint8Array(LSWB_HEADER_BYTES + 9 * 8);
  const wv = new DataView(lswb.buffer);
  lswb.set(enc.encode("LSWB"), 0);
  wv.setUint16(4, LSRB_PROTOCOL_VERSION, true);
  wv.setUint16(6, 1, true);
  wv.setFloat64(8, 37.4611, true);
  wv.setFloat64(16, -122.115, true);
  wv.setFloat32(24, 4, true);
  lswb.set(enc.encode("KPAO"), 28);
  for (let i = 0; i < 9; i++) {
    wv.setUint32(LSWB_HEADER_BYTES + i * 8, lswb.length, true);
    wv.setUint32(LSWB_HEADER_BYTES + i * 8 + 4, 0, true);
  }

  // 1 minimal 544 B LSFB v5 frame
  const lsfb = new Uint8Array(LSFB_HEADER_BYTES);
  lsfb.set(enc.encode("LSFB"), 0);
  const fv = new DataView(lsfb.buffer);
  fv.setUint16(4, LSRB_PROTOCOL_VERSION, true);
  fv.setFloat64(8, 0.0, true);
  fv.setFloat64(16, 37.4611, true);
  fv.setFloat64(24, -122.115, true);

  const hdr = new Uint8Array(48);
  hdr.set(enc.encode("LSRB"), 0);
  const hv = new DataView(hdr.buffer);
  hv.setUint16(4, LSRB_PROTOCOL_VERSION, true);
  hv.setFloat64(8, 2.0, true);
  hv.setFloat32(16, 1.0, true);
  hv.setUint32(20, 1, true);
  hv.setUint32(24, 1, true);
  hv.setFloat32(28, 100.0, true);
  hdr[32] = 1;
  hv.setUint16(36, meta.length, true);
  hv.setUint16(38, 0, true);
  hv.setUint32(40, lswb.length, true);
  hv.setUint32(44, lsfb.length, true);

  return concat(hdr, meta, lswb, lsfb);
}

describe("replayInterpolator", () => {
  it("interpolates angles along shortest arc across 0/360 boundary", () => {
    expect(lerpAngleDeg(350, 10, 0.5)).toBeCloseTo(0, 6);
    expect(lerpAngleDeg(10, 350, 0.5)).toBeCloseTo(0, 6);
    expect(lerpAngleDeg(350, 10, 0.25)).toBeCloseTo(355, 6);
    expect(lerpAngleDeg(350, 10, 0.75)).toBeCloseTo(5, 6);
  });

  it("brackets timestamps cleanly across boundary and midpoint cases", () => {
    const frames = [makeFrame(0), makeFrame(2), makeFrame(6)];
    expect(findFrameBracket([], 1)).toEqual({ indexA: 0, indexB: 0, alpha: 0 });
    expect(findFrameBracket(frames, -5)).toEqual({ indexA: 0, indexB: 0, alpha: 0 });
    expect(findFrameBracket(frames, 10)).toEqual({ indexA: 2, indexB: 2, alpha: 0 });
    const mid = findFrameBracket(frames, 4);
    expect(mid.indexA).toBe(1);
    expect(mid.indexB).toBe(2);
    expect(mid.alpha).toBeCloseTo(0.5, 6);
  });

  it("interpolates pose, gauges, engine cluster, FD V-bars, voter, actuators, and ADS-B targets smoothly", () => {
    const f0 = makeFrame(0, {
      heading_true_deg: 350,
      pitch_deg: 0,
      roll_deg: -10,
      fd_pitch_deg: 2,
      fd_roll_deg: -8,
    });
    const f1 = makeFrame(2, {
      heading_true_deg: 10,
      pitch_deg: 8,
      roll_deg: 10,
      fd_pitch_deg: 6,
      fd_roll_deg: 8,
      instruments: {
        ...makeFrame(2).instruments,
        oil_pressure_psi: 85,
        egt_f: 1420,
        fuel_left_gal: 18.5,
        bus_voltage_v: 27.0,
        radar_alt_agl_ft: 296,
      },
      pilot: {
        ...makeFrame(2).pilot,
        voter: {
          ...makeFrame(2).pilot.voter,
          estimated_ias_kt: 94,
          estimated_heading_true_deg: 10,
        },
      },
      adsb_targets: [
        {
          icao_hex: "A17201",
          callsign: "N441HF",
          lat_deg: 37.6,
          lon_deg: -122.4,
          alt_msl_ft: 1200,
          groundspeed_kt: 84,
          track_deg: 5,
          vertical_rate_fpm: 200,
          on_ground: false,
          threat_level: "PROXIMITY",
        },
      ],
      weather_clouds: [
        {
          name: "SQUALL_1",
          center_lat_deg: 38.1,
          center_lon_deg: -121.5,
          radius_nm: 6.0,
          cloud_base_msl_ft: 2200,
          cloud_top_msl_ft: 28000,
          visibility_sm: 0.8,
          precip_type: "THUNDERSTORM_HAIL",
          precip_rate_norm: 1.0,
          nexrad_dbz: 56.0,
          drift_heading_deg: 85,
          drift_speed_kt: 18,
          lightning_intensity: 0.9,
          is_convective: true,
          hail_likely: true,
        },
      ],
    });

    const mid = interpolateTelemetryFrame(f0, f1, 0.5);
    expect(mid.sim_time_s).toBeCloseTo(1.0, 5);
    expect(mid.heading_true_deg).toBeCloseTo(0.0, 5);
    expect(mid.pitch_deg).toBeCloseTo(4.0, 5);
    expect(mid.roll_deg).toBeCloseTo(0.0, 5);
    expect(mid.fd_pitch_deg).toBeCloseTo(4.0, 5);
    expect(mid.fd_roll_deg).toBeCloseTo(0.0, 5);
    expect(mid.instruments.oil_pressure_psi).toBeCloseTo(80, 5);
    expect(mid.instruments.egt_f).toBeCloseTo(1370, 5);
    expect(mid.instruments.fuel_left_gal).toBeCloseTo(19.0, 5);
    expect(mid.instruments.bus_voltage_v).toBeCloseTo(27.5, 5);
    expect(mid.instruments.radar_alt_agl_ft).toBeCloseTo(196, 5);
    expect(mid.pilot.voter.estimated_ias_kt).toBeCloseTo(89, 5);
    expect(mid.pilot.voter.estimated_heading_true_deg).toBeCloseTo(0.0, 5);
    expect(mid.adsb_targets[0].track_deg).toBeCloseTo(0.0, 5);
    expect(mid.adsb_targets[0].alt_msl_ft).toBeCloseTo(1100, 5);
    expect(mid.weather_clouds[0].center_lat_deg).toBeCloseTo(38.0, 5);
    expect(mid.weather_clouds[0].nexrad_dbz).toBeCloseTo(54.0, 5);
  });

  it("formats replay timecodes without IEEE-754 tenth truncation artifacts", () => {
    expect(formatClock(341.2)).toBe("05:41.2");
    expect(formatClock(384.08)).toBe("06:24.1");
    expect(formatClock(59.96)).toBe("01:00.0");
    expect(formatClock(-2)).toBe("00:00.0");
  });

  it("reconstructs 3D flight trail up to scrubbed timestamp", () => {
    const frames = [makeFrame(0), makeFrame(1), makeFrame(2), makeFrame(3)];
    const trail = buildTrailUpToTime(frames, 1.5, 100);
    expect(trail.length).toBe(3);
    expect(trail[2][2]).toBeCloseTo(115, 5);
  });
});

describe("replayLoader (LSRB v5)", () => {
  it("resolves asset URLs cleanly for relative, root, and GitHub Pages subpaths", () => {
    expect(resolveReplayAssetUrl("replays/manifest.bin", "./")).toBe("./replays/manifest.bin");
    expect(resolveReplayAssetUrl("/replays/manifest.bin", "/")).toBe("/replays/manifest.bin");
    expect(resolveReplayAssetUrl("replays/manifest.bin", "/leftseat/")).toBe(
      "/leftseat/replays/manifest.bin"
    );
    expect(resolveReplayAssetUrl("replays/manifest.bin", "/leftseat")).toBe(
      "/leftseat/replays/manifest.bin"
    );
  });

  it("decodes both plain and gzipped LSRB v5 archives and rejects invalid buffers", async () => {
    const raw = buildMinimalBinaryLsrb("lsrb_test");
    const decodedPlain = await decodeReplayArrayBuffer(raw.buffer as ArrayBuffer);
    expect(decodedPlain.format_version).toBe(`${LSRB_PROTOCOL_VERSION}.0`);
    expect(decodedPlain.meta.id).toBe("lsrb_test");
    expect(decodedPlain.frames.length).toBe(1);

    const ab = new ArrayBuffer(raw.byteLength);
    new Uint8Array(ab).set(raw);
    const gzBuf = await new Response(
      new Blob([ab]).stream().pipeThrough(new CompressionStream("gzip"))
    ).arrayBuffer();
    const decodedGz = await decodeReplayArrayBuffer(gzBuf);
    expect(decodedGz.meta.id).toBe("lsrb_test");
    expect(decodedGz.meta.checkride_passed).toBe(true);

    await expect(decodeReplayArrayBuffer(new ArrayBuffer(0))).rejects.toThrow(/empty/i);
    await expect(decodeReplayArrayBuffer(new Uint8Array(64).buffer)).rejects.toThrow(/magic/i);

    // Legacy LSRB v4 archive rejected cleanly without backwards-compat fallback
    const v4Raw = raw.slice();
    new DataView(v4Raw.buffer).setUint16(4, 4, true);
    await expect(decodeReplayArrayBuffer(v4Raw.buffer as ArrayBuffer)).rejects.toThrow(
      /LSRB protocol version 4/i
    );

    // Corrupt gzip payload (valid gzip magic 0x1f 0x8b followed by garbage)
    const corruptGz = new Uint8Array([0x1f, 0x8b, 0x08, 0x00, 0xde, 0xad, 0xbe, 0xef, 0x01, 0x02]);
    await expect(decodeReplayArrayBuffer(corruptGz.buffer)).rejects.toThrow();
  });

  it("handles replayInterpolator and buildTrailUpToTime edge cases cleanly", () => {
    // Empty & identical timestamps in findFrameBracket / buildTrailUpToTime
    expect(buildTrailUpToTime([], 5.0)).toEqual([]);
    const f0 = makeFrame(10.0, {
      fd_pitch_deg: undefined,
      fd_roll_deg: undefined,
      instruments: { ...makeFrame(10.0).instruments, gps_valid: false, radar_alt_valid: false },
      pilot: {
        ...makeFrame(10.0).pilot,
        traffic_cpa_nm: null,
        traffic_cpa_time_s: null,
      },
    });
    const f1 = makeFrame(10.0, {
      adsb_targets: [],
    });
    expect(findFrameBracket([f0], 10.0)).toEqual({ indexA: 0, indexB: 0, alpha: 0 });
    expect(findFrameBracket([f0, f1], 10.0)).toEqual({ indexA: 0, indexB: 0, alpha: 0 });

    // Duplicate timestamps with midpoint search
    const dupFrames = [makeFrame(0), makeFrame(2), makeFrame(2), makeFrame(5)];
    const br = findFrameBracket(dupFrames, 2.0);
    expect(br.alpha).toBe(0);

    // alpha boundary returns exact frameA / frameB
    expect(interpolateTelemetryFrame(f0, f1, 0.0)).toBe(f0);
    expect(interpolateTelemetryFrame(f0, f1, 1.0)).toBe(f1);

    // Midpoint with missing optional fields and unmatched ADS-B targets
    const mid = interpolateTelemetryFrame(f0, f1, 0.5);
    expect(mid.fd_pitch_deg).toBeUndefined();
    expect(mid.instruments.gps_groundspeed_kt).toBe(f0.instruments.gps_groundspeed_kt);
    expect(mid.adsb_targets.length).toBe(1);

    // Stride downsampling on buildTrailUpToTime
    const many = Array.from({ length: 10 }, (_, idx) => makeFrame(idx));
    const sampled = buildTrailUpToTime(many, 8.5, 3);
    expect(sampled.length).toBeLessThanOrEqual(5);
    expect(sampled[sampled.length - 1][2]).toBeCloseTo(185, 5);

    // Non-finite simTimeS & NaN frame timestamps must stay finite without propagating NaNs
    const nanBracket = findFrameBracket([makeFrame(0), makeFrame(10)], Number.NaN);
    expect(nanBracket).toEqual({ indexA: 0, indexB: 0, alpha: 0 });
    expect(Number.isFinite(nanBracket.alpha)).toBe(true);

    const nanFrameA = makeFrame(Number.NaN);
    const nanFrameB = makeFrame(10.0);
    const nanMidBracket = findFrameBracket([makeFrame(0), nanFrameA, nanFrameB], 5.0);
    expect(Number.isFinite(nanMidBracket.alpha)).toBe(true);
    const interpOnNan = interpolateTelemetryFrame(f0, f1, Number.NaN);
    expect(Number.isFinite(interpOnNan.sim_time_s)).toBe(true);
    expect(Number.isFinite(interpOnNan.lat_deg)).toBe(true);
  });

  it("handles fetchReplayManifest and fetchReplayArchive HTTP failures and binary responses", async () => {
    const origFetch = globalThis.fetch;
    try {
      const raw = buildMinimalBinaryLsrb("fetch_ok");
      globalThis.fetch = (async () =>
        new Response(null, { status: 404, statusText: "Not Found" })) as typeof fetch;
      await expect(fetchReplayManifest("/")).rejects.toThrow(/404/);
      await expect(fetchReplayArchive("missing.bin.gz", "/")).rejects.toThrow(/404/);

      globalThis.fetch = (async (input: RequestInfo | URL) => {
        const url = String(input);
        if (url.includes("manifest.bin")) {
          const mb = new Uint8Array(16);
          mb.set(new TextEncoder().encode("LSMN"), 0);
          new DataView(mb.buffer).setUint16(4, LSRB_PROTOCOL_VERSION, true);
          return new Response(mb.buffer, { status: 200 });
        }
        return new Response(raw.buffer as ArrayBuffer, { status: 200 });
      }) as typeof fetch;
      const mf = await fetchReplayManifest("/");
      expect(mf.format_version).toBe(`${LSRB_PROTOCOL_VERSION}.0`);
      const arch = await fetchReplayArchive("fetch_ok.flightreplay.bin.gz", "/");
      expect(arch.meta.id).toBe("fetch_ok");
    } finally {
      globalThis.fetch = origFetch;
    }
  });

  it("decodes the real C++ exported manifest.bin and all 36 LSRB v5 .flightreplay.bin.gz archives", async () => {
    type NodeFsSubset = {
      existsSync(p: string): boolean;
      readFileSync(p: string): Uint8Array;
    };
    const fsModName: string = "node:fs";
    const fs = (await import(/* @vite-ignore */ fsModName)) as NodeFsSubset;
    const replaysDir = "public/replays";
    const manifestPath = `${replaysDir}/manifest.bin`;
    if (!fs.existsSync(manifestPath)) {
      return;
    }
    const manifestBuf = fs.readFileSync(manifestPath);
    const manifest = decodeLsmnManifest(
      manifestBuf.buffer.slice(manifestBuf.byteOffset, manifestBuf.byteOffset + manifestBuf.byteLength) as ArrayBuffer
    );
    expect(manifest.format_version).toBe(`${LSRB_PROTOCOL_VERSION}.0`);
    expect(manifest.replays.length).toBe(36);

    const seenIds = new Set<string>();
    for (const entry of manifest.replays) {
      seenIds.add(entry.id);
      expect(entry.checkride_passed).toBe(true);
      const gzBuf = fs.readFileSync(`${replaysDir}/${entry.file}`);
      const arch = await decodeReplayArrayBuffer(
        gzBuf.buffer.slice(gzBuf.byteOffset, gzBuf.byteOffset + gzBuf.byteLength) as ArrayBuffer
      );
      expect(arch.meta.id).toBe(entry.id);
      expect(arch.meta.checkride_passed).toBe(true);
      expect(arch.frames.length).toBe(entry.frame_count);
      expect(arch.frames.length).toBeGreaterThan(20);
      const fLast = arch.frames[arch.frames.length - 1];
      expect(fLast.runway_rcc).toBeGreaterThanOrEqual(0);
      expect(fLast.runway_rcc).toBeLessThanOrEqual(6);
      expect(Number.isFinite(fLast.density_altitude_ft)).toBe(true);
    }

    for (const p13Id of [
      "squall_line_nexrad_reroute_xc",
      "freezing_rain_inversion_clear_ice_escape",
      "tahoe_blizzard_compacted_snow_rnav",
      "arctic_cold_soak_gate_to_gate_ktrk",
      "valley_extreme_heatwave_high_da_climb",
      "heavy_rain_hydroplaning_short_field_kpao",
    ]) {
      expect(seenIds.has(p13Id)).toBe(true);
    }
  });
});
