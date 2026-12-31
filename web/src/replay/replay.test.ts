import { describe, expect, it } from "vitest";
import { formatClock } from "../console/ReplayTimelineBar";
import type { FlightTelemetryFrame } from "../types/telemetry";
import {
  buildTrailUpToTime,
  findFrameBracket,
  interpolateTelemetryFrame,
  lerpAngleDeg,
} from "./replayInterpolator";
import { decodeReplayArrayBuffer, resolveReplayAssetUrl } from "./replayLoader";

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
    surface_wet: false,
    prop_windmilling: false,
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
    weather_clouds: [],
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
    },
    ...overrides,
  };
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

  it("interpolates pose, gauges, engine cluster, voter, actuators, and ADS-B targets smoothly", () => {
    const f0 = makeFrame(0, { heading_true_deg: 350, pitch_deg: 0, roll_deg: -10 });
    const f1 = makeFrame(2, {
      heading_true_deg: 10,
      pitch_deg: 8,
      roll_deg: 10,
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
    });

    const mid = interpolateTelemetryFrame(f0, f1, 0.5);
    expect(mid.sim_time_s).toBeCloseTo(1.0, 5);
    expect(mid.heading_true_deg).toBeCloseTo(0.0, 5);
    expect(mid.pitch_deg).toBeCloseTo(4.0, 5);
    expect(mid.roll_deg).toBeCloseTo(0.0, 5);
    expect(mid.instruments.oil_pressure_psi).toBeCloseTo(80, 5);
    expect(mid.instruments.egt_f).toBeCloseTo(1370, 5);
    expect(mid.instruments.fuel_left_gal).toBeCloseTo(19.0, 5);
    expect(mid.instruments.bus_voltage_v).toBeCloseTo(27.5, 5);
    expect(mid.instruments.radar_alt_agl_ft).toBeCloseTo(196, 5);
    expect(mid.pilot.voter.estimated_ias_kt).toBeCloseTo(89, 5);
    expect(mid.pilot.voter.estimated_heading_true_deg).toBeCloseTo(0.0, 5);
    expect(mid.adsb_targets[0].track_deg).toBeCloseTo(0.0, 5);
    expect(mid.adsb_targets[0].alt_msl_ft).toBeCloseTo(1100, 5);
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
    expect(trail.length).toBe(3); // t=0, t=1, interpolated t=1.5
    expect(trail[2][2]).toBeCloseTo(115, 5);
  });
});

describe("replayLoader", () => {
  it("resolves asset URLs cleanly for relative, root, and GitHub Pages subpaths", () => {
    expect(resolveReplayAssetUrl("replays/manifest.json", "./")).toBe("./replays/manifest.json");
    expect(resolveReplayAssetUrl("/replays/manifest.json", "/")).toBe("/replays/manifest.json");
    expect(resolveReplayAssetUrl("replays/manifest.json", "/leftseat/")).toBe(
      "/leftseat/replays/manifest.json"
    );
    expect(resolveReplayAssetUrl("replays/manifest.json", "/leftseat")).toBe(
      "/leftseat/replays/manifest.json"
    );
  });

  it("decodes both plain JSON and real gzipped .flightreplay.json.gz archives", async () => {
    const sample = {
      format_version: "3.0",
      meta: {
        id: "plain_test",
        title: "Plain Test",
        subtitle: "Sub",
        description: "Desc",
        category: "Nominal",
        departure_icao: "KPAO",
        destination_icao: "KHAF",
        departure_runway: "31",
        destination_runway: "30",
        duration_s: 2,
        sample_hz: 1,
        frame_count: 1,
        seed: 1,
        outcome: "FLIGHT_COMPLETE",
        checkride_passed: true,
        checkride_score: 100,
        highlights: [],
      },
      world: { scenario_id: "plain_test", origin: { icao: "KPAO", lat_deg: 37.46, lon_deg: -122.11, elevation_ft: 4 }, airports: [], terrain: null, obstacles: [], airspace: [], tracon_sectors: [], procedure: null, flight_plan: { departure_icao: "KPAO", destination_icao: "KHAF", departure_runway_id: "31", destination_runway_id: "30", cruise_alt_msl_ft: 4500, waypoints: [] } },
      frames: [makeFrame(0)],
    };

    // 1. Plain JSON buffer (simulates transparent server decompression)
    const plainBytes = new TextEncoder().encode(JSON.stringify(sample));
    const decodedPlain = await decodeReplayArrayBuffer(plainBytes.buffer);
    expect(decodedPlain.meta.id).toBe("plain_test");
    expect(decodedPlain.frames.length).toBe(1);

    // 2. Real gzipped .flightreplay.json.gz payload (gzip magic 0x1f 0x8b)
    const compressedStream = new Blob([plainBytes])
      .stream()
      .pipeThrough(new CompressionStream("gzip"));
    const gzArrBuf = await new Response(compressedStream).arrayBuffer();
    expect(new Uint8Array(gzArrBuf)[0]).toBe(0x1f);
    expect(new Uint8Array(gzArrBuf)[1]).toBe(0x8b);
    const decodedGz = await decodeReplayArrayBuffer(gzArrBuf);
    expect(decodedGz.meta.id).toBe("plain_test");
    expect(decodedGz.meta.checkride_passed).toBe(true);
    expect(decodedGz.frames.length).toBe(1);

    // 3. Rejects empty, malformed nested payloads, and zero-frame buffers cleanly
    await expect(decodeReplayArrayBuffer(new ArrayBuffer(0))).rejects.toThrow(/empty/i);
    const badNullMeta = new TextEncoder().encode('{"meta":null,"world":{},"frames":[{}]}');
    await expect(decodeReplayArrayBuffer(badNullMeta.buffer)).rejects.toThrow(/metadata/i);
    const badWorld = new TextEncoder().encode('{"meta":{"id":"x"},"world":{},"frames":[{}]}');
    await expect(decodeReplayArrayBuffer(badWorld.buffer)).rejects.toThrow(/world payload/i);
    const badZeroFrames = new TextEncoder().encode(
      JSON.stringify({ meta: sample.meta, world: sample.world, frames: [] })
    );
    await expect(decodeReplayArrayBuffer(badZeroFrames.buffer)).rejects.toThrow(
      /zero telemetry frames/i
    );
    const badFrameShape = new TextEncoder().encode(
      JSON.stringify({ meta: sample.meta, world: sample.world, frames: [{ sim_time_s: 0 }] })
    );
    await expect(decodeReplayArrayBuffer(badFrameShape.buffer)).rejects.toThrow(
      /telemetry frame structure/i
    );

    // 4. v2.0 Dual-LOD terrain patches & 3D obstacles round-trip cleanly without legacy grid_size/span_m
    const v2Sample = {
      ...sample,
      world: {
        ...sample.world,
        terrain: {
          emergency_fields: [],
          patches: [
            {
              id: "regional_norcal",
              lod: "regional",
              lat_min_deg: 36.2,
              lat_max_deg: 39.8,
              lon_min_deg: -123.3,
              lon_max_deg: -119.5,
              n_lat: 2,
              n_lon: 2,
              elev_ft: [
                [0, 500],
                [6225, 9000],
              ],
              water_mask_rows: ["10", "10"],
            },
          ],
        },
        obstacles: [
          {
            id: "KSFO_TOWER",
            kind: "TOWER",
            name: "KSFO Control Tower",
            lat_deg: 37.619,
            lon_deg: -122.375,
            base_elev_ft: 13,
            height_agl_ft: 190,
            width_m: 14,
            depth_m: 14,
            heading_true_deg: 298,
            lit_beacon: true,
            airport_icao: "KSFO",
          },
        ],
      },
    };
    const v2Bytes = new TextEncoder().encode(JSON.stringify(v2Sample));
    const v2Decoded = await decodeReplayArrayBuffer(v2Bytes.buffer);
    expect(v2Decoded.format_version).toBe("3.0");
    expect(v2Decoded.world.terrain?.patches.length).toBe(1);
    expect(v2Decoded.world.obstacles?.length).toBe(1);
    expect(v2Decoded.world.obstacles?.[0].id).toBe("KSFO_TOWER");

    // Phase 9/10 replay interpolation for RNAV LPV/LNAV CDI, VOR/DME, W&B, airframe ice & orographic wave
    const p10A = makeFrame(10, {
      gross_weight_lbs: 2380,
      cg_x_in: 46.0,
      airframe_ice_fraction: 0.2,
      orographic_vertical_fpm: -400,
      instruments: { ...makeFrame(10).instruments, vor_cdi_dots: -1.0, dme_nm: 4.0 },
      pilot: { ...makeFrame(10).pilot, nav_cdi_source: "LPV", nav_cdi_dots: -0.8, nav_gp_dots: 0.4 },
    });
    const p10B = makeFrame(12, {
      gross_weight_lbs: 2360,
      cg_x_in: 45.6,
      airframe_ice_fraction: 0.4,
      orographic_vertical_fpm: 200,
      instruments: { ...makeFrame(12).instruments, vor_cdi_dots: 1.0, dme_nm: 2.0 },
      pilot: { ...makeFrame(12).pilot, nav_cdi_source: "LPV", nav_cdi_dots: 0.8, nav_gp_dots: -0.4 },
    });
    const p10Mid = interpolateTelemetryFrame(p10A, p10B, 0.5);
    expect(p10Mid.instruments.vor_cdi_dots).toBeCloseTo(0.0, 5);
    expect(p10Mid.instruments.dme_nm).toBeCloseTo(3.0, 5);
    expect(p10Mid.pilot.nav_cdi_dots).toBeCloseTo(0.0, 5);
    expect(p10Mid.pilot.nav_gp_dots).toBeCloseTo(0.0, 5);
    expect(p10Mid.gross_weight_lbs).toBeCloseTo(2370, 5);
    expect(p10Mid.cg_x_in).toBeCloseTo(45.8, 5);
    expect(p10Mid.airframe_ice_fraction).toBeCloseTo(0.3, 5);
    expect(p10Mid.orographic_vertical_fpm).toBeCloseTo(-100, 5);
  });
});
