import type {
  AdsbTargetSnapshot,
  FlightTelemetryFrame,
  WeatherCloudSnapshot,
} from "../types/telemetry";

export interface FrameBracket {
  indexA: number;
  indexB: number;
  alpha: number;
}

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/**
 * Shortest-arc linear interpolation for compass/heading angles in [0, 360).
 */
export function lerpAngleDeg(a: number, b: number, t: number): number {
  const delta = (((b - a) % 360) + 540) % 360 - 180;
  return (((a + delta * t) % 360) + 360) % 360;
}

/**
 * Binary-search monotonic `frames` to locate the bracketing pair around `simTimeS`.
 */
export function findFrameBracket(
  frames: readonly FlightTelemetryFrame[],
  simTimeS: number
): FrameBracket {
  const n = frames.length;
  if (n <= 1 || !Number.isFinite(simTimeS)) {
    return { indexA: 0, indexB: 0, alpha: 0 };
  }
  if (!Number.isFinite(frames[0].sim_time_s) || simTimeS <= frames[0].sim_time_s) {
    return { indexA: 0, indexB: 0, alpha: 0 };
  }
  if (!Number.isFinite(frames[n - 1].sim_time_s) || simTimeS >= frames[n - 1].sim_time_s) {
    return { indexA: n - 1, indexB: n - 1, alpha: 0 };
  }

  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >>> 1;
    if (frames[mid].sim_time_s <= simTimeS) {
      lo = mid;
    } else {
      hi = mid;
    }
  }

  const t0 = frames[lo].sim_time_s;
  const t1 = frames[hi].sim_time_s;
  if (!Number.isFinite(t0) || !Number.isFinite(t1)) {
    return { indexA: lo, indexB: lo, alpha: 0 };
  }
  const span = t1 - t0;
  const rawAlpha = span > 1e-6 ? Math.max(0, Math.min(1, (simTimeS - t0) / span)) : 0;
  const alpha = Number.isFinite(rawAlpha) ? rawAlpha : 0;
  return { indexA: lo, indexB: hi, alpha };
}

function interpolateAdsbTargets(
  targetsA: readonly AdsbTargetSnapshot[],
  targetsB: readonly AdsbTargetSnapshot[],
  alpha: number
): AdsbTargetSnapshot[] {
  if (targetsA.length === 0) return [];
  const mapB = new Map<string, AdsbTargetSnapshot>();
  for (const tb of targetsB) {
    mapB.set(tb.icao_hex, tb);
  }
  return targetsA.map((ta) => {
    const tb = mapB.get(ta.icao_hex);
    if (!tb) return ta;
    return {
      ...ta,
      lat_deg: lerp(ta.lat_deg, tb.lat_deg, alpha),
      lon_deg: lerp(ta.lon_deg, tb.lon_deg, alpha),
      alt_msl_ft: lerp(ta.alt_msl_ft, tb.alt_msl_ft, alpha),
      groundspeed_kt: lerp(ta.groundspeed_kt, tb.groundspeed_kt, alpha),
      track_deg: lerpAngleDeg(ta.track_deg, tb.track_deg, alpha),
      vertical_rate_fpm: lerp(ta.vertical_rate_fpm, tb.vertical_rate_fpm, alpha),
    };
  });
}

function interpolateWeatherClouds(
  cloudsA: readonly WeatherCloudSnapshot[],
  cloudsB: readonly WeatherCloudSnapshot[],
  alpha: number
): WeatherCloudSnapshot[] {
  if (cloudsA.length === 0) return [];
  const mapB = new Map<string, WeatherCloudSnapshot>();
  for (const cb of cloudsB) {
    mapB.set(cb.name, cb);
  }
  return cloudsA.map((ca) => {
    const cb = mapB.get(ca.name);
    if (!cb) return ca;
    return {
      ...ca,
      center_lat_deg: lerp(ca.center_lat_deg, cb.center_lat_deg, alpha),
      center_lon_deg: lerp(ca.center_lon_deg, cb.center_lon_deg, alpha),
      precip_rate_norm: lerp(ca.precip_rate_norm, cb.precip_rate_norm, alpha),
      nexrad_dbz: lerp(ca.nexrad_dbz, cb.nexrad_dbz, alpha),
      lightning_intensity: lerp(ca.lightning_intensity, cb.lightning_intensity, alpha),
    };
  });
}

/**
 * Smoothly interpolate continuous pose, cockpit gauges, control surfaces, weather, and ADS-B traffic
 * between adjacent recorded keyframes for buttery 60 FPS replay playback while preserving
 * exact discrete switches, checklists, events, radio logs, and Checkride Examiner snapshots.
 */
export function interpolateTelemetryFrame(
  frameA: FlightTelemetryFrame,
  frameB: FlightTelemetryFrame,
  alpha: number
): FlightTelemetryFrame {
  if (!Number.isFinite(alpha) || alpha <= 1e-4 || frameA === frameB) return frameA;
  if (alpha >= 1 - 1e-4) return frameB;

  return {
    ...frameA,
    sim_time_s: lerp(frameA.sim_time_s, frameB.sim_time_s, alpha),
    lat_deg: lerp(frameA.lat_deg, frameB.lat_deg, alpha),
    lon_deg: lerp(frameA.lon_deg, frameB.lon_deg, alpha),
    alt_msl_ft: lerp(frameA.alt_msl_ft, frameB.alt_msl_ft, alpha),
    alt_agl_ft: lerp(frameA.alt_agl_ft, frameB.alt_agl_ft, alpha),
    heading_true_deg: lerpAngleDeg(frameA.heading_true_deg, frameB.heading_true_deg, alpha),
    pitch_deg: lerp(frameA.pitch_deg, frameB.pitch_deg, alpha),
    roll_deg: lerp(frameA.roll_deg, frameB.roll_deg, alpha),
    tas_kt: lerp(frameA.tas_kt, frameB.tas_kt, alpha),
    ias_kt: lerp(frameA.ias_kt, frameB.ias_kt, alpha),
    groundspeed_kt: lerp(frameA.groundspeed_kt, frameB.groundspeed_kt, alpha),
    vertical_speed_fpm: lerp(frameA.vertical_speed_fpm, frameB.vertical_speed_fpm, alpha),
    load_factor_g: lerp(frameA.load_factor_g, frameB.load_factor_g, alpha),
    alpha_deg: lerp(frameA.alpha_deg, frameB.alpha_deg, alpha),
    rpm: lerp(frameA.rpm, frameB.rpm, alpha),
    oil_pressure_psi: lerp(frameA.oil_pressure_psi, frameB.oil_pressure_psi, alpha),
    oil_temp_f: lerp(frameA.oil_temp_f, frameB.oil_temp_f, alpha),
    cht_f: lerp(frameA.cht_f, frameB.cht_f, alpha),
    egt_f: lerp(frameA.egt_f, frameB.egt_f, alpha),
    bus_voltage_v: lerp(frameA.bus_voltage_v, frameB.bus_voltage_v, alpha),
    ammeter_a: lerp(frameA.ammeter_a, frameB.ammeter_a, alpha),
    fuel_left_gal: lerp(frameA.fuel_left_gal, frameB.fuel_left_gal, alpha),
    fuel_right_gal: lerp(frameA.fuel_right_gal, frameB.fuel_right_gal, alpha),
    wind_from_deg: lerpAngleDeg(frameA.wind_from_deg, frameB.wind_from_deg, alpha),
    wind_speed_kt: lerp(frameA.wind_speed_kt, frameB.wind_speed_kt, alpha),
    gross_weight_lbs: lerp(frameA.gross_weight_lbs, frameB.gross_weight_lbs, alpha),
    cg_x_in: lerp(frameA.cg_x_in, frameB.cg_x_in, alpha),
    airframe_ice_fraction: lerp(frameA.airframe_ice_fraction, frameB.airframe_ice_fraction, alpha),
    orographic_vertical_fpm: lerp(
      frameA.orographic_vertical_fpm,
      frameB.orographic_vertical_fpm,
      alpha
    ),
    precip_rate_norm: lerp(frameA.precip_rate_norm, frameB.precip_rate_norm, alpha),
    nexrad_dbz: lerp(frameA.nexrad_dbz, frameB.nexrad_dbz, alpha),
    turbulence_intensity: lerp(frameA.turbulence_intensity, frameB.turbulence_intensity, alpha),
    convective_vertical_fpm: lerp(
      frameA.convective_vertical_fpm,
      frameB.convective_vertical_fpm,
      alpha
    ),
    lightning_intensity: lerp(frameA.lightning_intensity, frameB.lightning_intensity, alpha),
    gear_static_friction: lerp(frameA.gear_static_friction, frameB.gear_static_friction, alpha),
    density_altitude_ft: lerp(frameA.density_altitude_ft, frameB.density_altitude_ft, alpha),
    fd_pitch_deg:
      frameA.fd_pitch_deg !== undefined && frameB.fd_pitch_deg !== undefined
        ? lerp(frameA.fd_pitch_deg, frameB.fd_pitch_deg, alpha)
        : frameA.fd_pitch_deg,
    fd_roll_deg:
      frameA.fd_roll_deg !== undefined && frameB.fd_roll_deg !== undefined
        ? lerp(frameA.fd_roll_deg, frameB.fd_roll_deg, alpha)
        : frameA.fd_roll_deg,
    instruments: {
      ...frameA.instruments,
      ias_kt: lerp(frameA.instruments.ias_kt, frameB.instruments.ias_kt, alpha),
      altimeter_ft: lerp(frameA.instruments.altimeter_ft, frameB.instruments.altimeter_ft, alpha),
      vsi_fpm: lerp(frameA.instruments.vsi_fpm, frameB.instruments.vsi_fpm, alpha),
      attitude_pitch_deg: lerp(
        frameA.instruments.attitude_pitch_deg,
        frameB.instruments.attitude_pitch_deg,
        alpha
      ),
      attitude_roll_deg: lerp(
        frameA.instruments.attitude_roll_deg,
        frameB.instruments.attitude_roll_deg,
        alpha
      ),
      dg_heading_deg: lerpAngleDeg(
        frameA.instruments.dg_heading_deg,
        frameB.instruments.dg_heading_deg,
        alpha
      ),
      vacuum_inhg: lerp(frameA.instruments.vacuum_inhg, frameB.instruments.vacuum_inhg, alpha),
      turn_rate_dps: lerp(frameA.instruments.turn_rate_dps, frameB.instruments.turn_rate_dps, alpha),
      slip_ball_norm: lerp(
        frameA.instruments.slip_ball_norm,
        frameB.instruments.slip_ball_norm,
        alpha
      ),
      mag_compass_deg: lerpAngleDeg(
        frameA.instruments.mag_compass_deg,
        frameB.instruments.mag_compass_deg,
        alpha
      ),
      tach_rpm: lerp(frameA.instruments.tach_rpm, frameB.instruments.tach_rpm, alpha),
      oil_pressure_psi: lerp(
        frameA.instruments.oil_pressure_psi,
        frameB.instruments.oil_pressure_psi,
        alpha
      ),
      oil_temp_f: lerp(frameA.instruments.oil_temp_f, frameB.instruments.oil_temp_f, alpha),
      cht_f: lerp(frameA.instruments.cht_f, frameB.instruments.cht_f, alpha),
      egt_f: lerp(frameA.instruments.egt_f, frameB.instruments.egt_f, alpha),
      fuel_left_gal: lerp(frameA.instruments.fuel_left_gal, frameB.instruments.fuel_left_gal, alpha),
      fuel_right_gal: lerp(
        frameA.instruments.fuel_right_gal,
        frameB.instruments.fuel_right_gal,
        alpha
      ),
      fuel_flow_gph: lerp(frameA.instruments.fuel_flow_gph, frameB.instruments.fuel_flow_gph, alpha),
      bus_voltage_v: lerp(frameA.instruments.bus_voltage_v, frameB.instruments.bus_voltage_v, alpha),
      ammeter_a: lerp(frameA.instruments.ammeter_a, frameB.instruments.ammeter_a, alpha),
      flaps_position_deg: lerp(
        frameA.instruments.flaps_position_deg,
        frameB.instruments.flaps_position_deg,
        alpha
      ),
      gps_groundspeed_kt:
        frameA.instruments.gps_valid && frameB.instruments.gps_valid
          ? lerp(
              frameA.instruments.gps_groundspeed_kt,
              frameB.instruments.gps_groundspeed_kt,
              alpha
            )
          : frameA.instruments.gps_groundspeed_kt,
      gps_track_deg:
        frameA.instruments.gps_valid && frameB.instruments.gps_valid
          ? lerpAngleDeg(frameA.instruments.gps_track_deg, frameB.instruments.gps_track_deg, alpha)
          : frameA.instruments.gps_track_deg,
      radar_alt_agl_ft:
        frameA.instruments.radar_alt_valid && frameB.instruments.radar_alt_valid
          ? lerp(frameA.instruments.radar_alt_agl_ft, frameB.instruments.radar_alt_agl_ft, alpha)
          : frameA.instruments.radar_alt_agl_ft,
      ils_loc_dots: lerp(frameA.instruments.ils_loc_dots, frameB.instruments.ils_loc_dots, alpha),
      ils_gs_dots: lerp(frameA.instruments.ils_gs_dots, frameB.instruments.ils_gs_dots, alpha),
      vor_cdi_dots: lerp(frameA.instruments.vor_cdi_dots, frameB.instruments.vor_cdi_dots, alpha),
      dme_nm: lerp(frameA.instruments.dme_nm, frameB.instruments.dme_nm, alpha),
    },
    actuators: {
      ...frameA.actuators,
      aileron: lerp(frameA.actuators.aileron, frameB.actuators.aileron, alpha),
      elevator: lerp(frameA.actuators.elevator, frameB.actuators.elevator, alpha),
      rudder: lerp(frameA.actuators.rudder, frameB.actuators.rudder, alpha),
      elevator_trim: lerp(frameA.actuators.elevator_trim, frameB.actuators.elevator_trim, alpha),
      left_brake: lerp(frameA.actuators.left_brake, frameB.actuators.left_brake, alpha),
      right_brake: lerp(frameA.actuators.right_brake, frameB.actuators.right_brake, alpha),
      throttle: lerp(frameA.actuators.throttle, frameB.actuators.throttle, alpha),
      mixture: lerp(frameA.actuators.mixture, frameB.actuators.mixture, alpha),
    },
    pilot: {
      ...frameA.pilot,
      nav_cdi_dots: lerp(frameA.pilot.nav_cdi_dots, frameB.pilot.nav_cdi_dots, alpha),
      nav_gp_dots: lerp(frameA.pilot.nav_gp_dots, frameB.pilot.nav_gp_dots, alpha),
      traffic_cpa_nm:
        frameA.pilot.traffic_cpa_nm !== null && frameB.pilot.traffic_cpa_nm !== null
          ? lerp(frameA.pilot.traffic_cpa_nm, frameB.pilot.traffic_cpa_nm, alpha)
          : frameA.pilot.traffic_cpa_nm,
      traffic_cpa_time_s:
        frameA.pilot.traffic_cpa_time_s !== null && frameB.pilot.traffic_cpa_time_s !== null
          ? lerp(frameA.pilot.traffic_cpa_time_s, frameB.pilot.traffic_cpa_time_s, alpha)
          : frameA.pilot.traffic_cpa_time_s,
      voter: {
        ...frameA.pilot.voter,
        raw_pitot_ias_kt: lerp(
          frameA.pilot.voter.raw_pitot_ias_kt,
          frameB.pilot.voter.raw_pitot_ias_kt,
          alpha
        ),
        aero_ias_kt: lerp(frameA.pilot.voter.aero_ias_kt, frameB.pilot.voter.aero_ias_kt, alpha),
        gps_wind_ias_kt: lerp(
          frameA.pilot.voter.gps_wind_ias_kt,
          frameB.pilot.voter.gps_wind_ias_kt,
          alpha
        ),
        estimated_ias_kt: lerp(
          frameA.pilot.voter.estimated_ias_kt,
          frameB.pilot.voter.estimated_ias_kt,
          alpha
        ),
        estimated_pitch_deg: lerp(
          frameA.pilot.voter.estimated_pitch_deg,
          frameB.pilot.voter.estimated_pitch_deg,
          alpha
        ),
        estimated_roll_deg: lerp(
          frameA.pilot.voter.estimated_roll_deg,
          frameB.pilot.voter.estimated_roll_deg,
          alpha
        ),
        estimated_heading_true_deg: lerpAngleDeg(
          frameA.pilot.voter.estimated_heading_true_deg,
          frameB.pilot.voter.estimated_heading_true_deg,
          alpha
        ),
        estimated_alt_msl_ft: lerp(
          frameA.pilot.voter.estimated_alt_msl_ft,
          frameB.pilot.voter.estimated_alt_msl_ft,
          alpha
        ),
        estimated_vsi_fpm: lerp(
          frameA.pilot.voter.estimated_vsi_fpm,
          frameB.pilot.voter.estimated_vsi_fpm,
          alpha
        ),
        wind_from_true_deg: lerpAngleDeg(
          frameA.pilot.voter.wind_from_true_deg,
          frameB.pilot.voter.wind_from_true_deg,
          alpha
        ),
        wind_speed_kt: lerp(
          frameA.pilot.voter.wind_speed_kt,
          frameB.pilot.voter.wind_speed_kt,
          alpha
        ),
      },
    },
    adsb_targets: interpolateAdsbTargets(frameA.adsb_targets, frameB.adsb_targets, alpha),
    weather_clouds: interpolateWeatherClouds(frameA.weather_clouds, frameB.weather_clouds, alpha),
  };
}

/**
 * Reconstruct the 3D flight trail `[lat, lon, alt_msl_ft][]` up to `simTimeS`, capped smoothly
 * at `maxPoints` for constant-time Three.js ribbon rendering while scrubbing.
 */
export function buildTrailUpToTime(
  frames: readonly FlightTelemetryFrame[],
  simTimeS: number,
  maxPoints = 1200
): [number, number, number][] {
  if (frames.length === 0) return [];
  const { indexA, indexB, alpha } = findFrameBracket(frames, simTimeS);
  const count = indexA + 1;
  const stride = count > maxPoints ? Math.ceil(count / maxPoints) : 1;

  const trail: [number, number, number][] = [];
  for (let i = 0; i <= indexA; i += stride) {
    const f = frames[i];
    trail.push([f.lat_deg, f.lon_deg, f.alt_msl_ft]);
  }
  const fA = frames[indexA];
  const fB = frames[indexB];
  const curLat = lerp(fA.lat_deg, fB.lat_deg, alpha);
  const curLon = lerp(fA.lon_deg, fB.lon_deg, alpha);
  const curAlt = lerp(fA.alt_msl_ft, fB.alt_msl_ft, alpha);
  const last = trail[trail.length - 1];
  if (!last || last[0] !== curLat || last[1] !== curLon || last[2] !== curAlt) {
    trail.push([curLat, curLon, curAlt]);
  }
  return trail;
}
