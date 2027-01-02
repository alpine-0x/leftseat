import { describe, expect, it, vi } from "vitest";
import { LSFB_HEADER_BYTES, LSRB_PROTOCOL_VERSION, decodeLsfbFrame } from "../protocol/binaryCodec";
import {
  MAX_TRAIL_POINTS,
  S,
  TelemetryStore,
  U,
  createReusableTelemetryFrame,
} from "./telemetryStore";
import { getTouchdownKind, isTaxiFlightPhase } from "../types/telemetry";

function makeMinimalLsfb(simTimeS: number, scenarioIndex = 0, faultsMask = 0): Uint8Array {
  const buf = new Uint8Array(LSFB_HEADER_BYTES);
  const v = new DataView(buf.buffer);
  buf[0] = 0x4c;
  buf[1] = 0x53;
  buf[2] = 0x46;
  buf[3] = 0x42;
  v.setUint16(0x004, LSRB_PROTOCOL_VERSION, true);
  v.setFloat64(0x008, simTimeS, true);
  v.setFloat64(0x010, 37.46 + simTimeS * 0.0001, true);
  v.setFloat64(0x018, -122.11, true);
  v.setFloat32(0x020, 1000 + simTimeS, true);
  v.setUint32(0x0a4, faultsMask, true);
  v.setUint16(0x1b8, scenarioIndex, true);
  return buf;
}

describe("TelemetryStore (Zero-GC)", () => {
  it("reuses typed arrays & liveFrame identity across 500 frames without growing unbounded trail", () => {
    const store = new TelemetryStore();
    const initialFrameRef = store.liveFrame;
    const initialInstRef = store.liveFrame.instruments;
    const initialPilotRef = store.liveFrame.pilot;

    for (let i = 0; i < MAX_TRAIL_POINTS + 250; i++) {
      const pkt = makeMinimalLsfb(i * 0.5, 0, 0);
      decodeLsfbFrame(pkt, store, 0, "suppress");
      store.commitBinaryFrame(i * 16);
    }

    expect(store.liveFrame).toBe(initialFrameRef);
    expect(store.liveFrame.instruments).toBe(initialInstRef);
    expect(store.liveFrame.pilot).toBe(initialPilotRef);
    expect(store.trailCount).toBe(MAX_TRAIL_POINTS);
    expect(store.trailHead).toBe(250);
    expect(store.scalars[S.SIM_TIME_S]).toBeCloseTo((MAX_TRAIL_POINTS + 249) * 0.5, 4);
  });

  it("throttles continuous React panel notifications while firing immediately on discrete fault/scenario changes", () => {
    const store = new TelemetryStore();
    const listener = vi.fn();
    store.subscribePanel(listener);

    // Frame 0 at t=0ms -> initial notify
    decodeLsfbFrame(makeMinimalLsfb(0.0, 0, 0), store, 0, "suppress");
    store.commitBinaryFrame(100);
    expect(listener).toHaveBeenCalledTimes(1);

    // Continuous frames within 80 ms throttle window -> suppressed
    decodeLsfbFrame(makeMinimalLsfb(0.5, 0, 0), store, 0, "suppress");
    store.commitBinaryFrame(116);
    decodeLsfbFrame(makeMinimalLsfb(1.0, 0, 0), store, 0, "suppress");
    store.commitBinaryFrame(132);
    expect(listener).toHaveBeenCalledTimes(1);

    // Beyond 80 ms window -> fires
    decodeLsfbFrame(makeMinimalLsfb(1.5, 0, 0), store, 0, "suppress");
    store.commitBinaryFrame(190);
    expect(listener).toHaveBeenCalledTimes(2);

    // Discrete fault change within 16ms -> fires immediately
    decodeLsfbFrame(makeMinimalLsfb(1.6, 0, 1 << 21), store, 0, "suppress");
    store.commitBinaryFrame(206);
    expect(listener).toHaveBeenCalledTimes(3);
    expect(store.uints[U.ACTIVE_FAULTS_MASK]).toBe(1 << 21);

    // Scenario index change resets trail and fires immediately
    decodeLsfbFrame(makeMinimalLsfb(0.0, 1, 0), store, 0, "suppress");
    store.commitBinaryFrame(220);
    expect(listener).toHaveBeenCalledTimes(4);
    expect(store.trailCount).toBe(1);
  });

  it("ingests interpolated FlightTelemetryFrame objects (including LSRB v5 weather, clouds, ADS-B, and glide ring) and resets cleanly", () => {
    const store = new TelemetryStore();
    const worldCb = vi.fn();
    const unsubWorld = store.subscribeWorld(worldCb);
    store.setWorld(null);
    expect(worldCb).toHaveBeenCalledTimes(1);
    unsubWorld();

    const frame = createReusableTelemetryFrame();
    frame.sim_time_s = 42.0;
    frame.precip_type = "FREEZING_RAIN";
    frame.precip_rate_norm = 0.74;
    frame.nexrad_dbz = 38.5;
    frame.surface_contamination = "ICE";
    frame.runway_rcc = 1;
    frame.gear_static_friction = 0.12;
    frame.density_altitude_ft = 4100;
    frame.isa_delta_t_c = -18;
    frame.glide_footprint_ring = [
      [37.46, -122.11],
      [37.47, -122.12],
    ];
    frame.adsb_targets = [
      {
        icao_hex: "A12345",
        callsign: "N123AB",
        lat_deg: 37.48,
        lon_deg: -122.13,
        alt_msl_ft: 2500,
        groundspeed_kt: 95,
        track_deg: 180,
        vertical_rate_fpm: 0,
        on_ground: false,
        threat_level: "TA",
      },
    ];
    frame.weather_clouds = [
      {
        name: "FZRA_1",
        center_lat_deg: 38.6,
        center_lon_deg: -120.8,
        radius_nm: 14,
        cloud_base_msl_ft: 4500,
        cloud_top_msl_ft: 10500,
        visibility_sm: 1.2,
        precip_type: "FREEZING_RAIN",
        precip_rate_norm: 0.74,
        nexrad_dbz: 38.5,
        drift_heading_deg: 90,
        drift_speed_kt: 14,
        lightning_intensity: 0,
        is_convective: false,
        hail_likely: false,
      },
    ];

    store.ingestFrameObject(frame, 500);
    expect(store.scalars[S.PRECIP_RATE]).toBeCloseTo(0.74, 4);
    expect(store.scalars[S.GEAR_STATIC_MU]).toBeCloseTo(0.12, 4);
    expect(store.uints[U.PRECIP_TYPE]).toBe(6);
    expect(store.uints[U.SURFACE_CONTAM]).toBe(6);
    expect(store.uints[U.RUNWAY_RCC]).toBe(1);
    expect(store.cloudCount).toBe(1);
    expect(store.cloudPool[0].precip_type).toBe("FREEZING_RAIN");
    expect(store.adsbCount).toBe(1);
    expect(store.glideRingCount).toBe(2);

    store.clearTrail();
    expect(store.trailCount).toBe(0);
    store.resetSessionData();
    expect(store.hasFrame).toBe(false);
    expect(store.cloudCount).toBe(0);
    expect(store.adsbCount).toBe(0);

    expect(isTaxiFlightPhase("TaxiToRunup")).toBe(true);
    expect(isTaxiFlightPhase("CruiseNavigation")).toBe(false);
    expect(getTouchdownKind("OFF_")).toBe("OFF_FIELD");
    expect(getTouchdownKind("OFF_FIELD")).toBe("OFF_FIELD");
    expect(getTouchdownKind("WATE")).toBe("WATER_DITCHING");
    expect(getTouchdownKind("WATER_DITCHING")).toBe("WATER_DITCHING");
    expect(getTouchdownKind("31")).toBe("RUNWAY");
  });
});
