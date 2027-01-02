import { useMemo, useRef, useState } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { OrbitControls, Sky } from "@react-three/drei";
import * as THREE from "three";
import { S, sharedTelemetryStore } from "../store/telemetryStore";
import type {
  AirportData,
  CameraMode,
  FlightTelemetryFrame,
  VerticalObstacleData,
  WorldData,
} from "../types/telemetry";
import { AirportsLayer } from "./AirportsLayer";
import { AirspaceLayer } from "./AirspaceLayer";
import { BuildingsAndObstaclesLayer } from "./BuildingsAndObstaclesLayer";
import { C172AircraftModel } from "./C172AircraftModel";
import { TerrainMesh } from "./TerrainMesh";
import { TrajectoryAndGlide } from "./TrajectoryAndGlide";
import { WeatherAndTraffic } from "./WeatherAndTraffic";
import {
  degToRad,
  geoToScenePos,
  geoToScenePosInto,
  selectNearestTowerEyePos,
  type GeoOrigin,
} from "./geo3d";

interface WorldSceneProps {
  frame: FlightTelemetryFrame | null;
  world: WorldData | null;
  trail?: [number, number, number][];
  cameraMode: CameraMode;
}

const camAcScratch = new Float32Array(3);

function CameraRig({
  cameraMode,
  originElevationFt,
  airports,
  obstacles,
  origin,
  aircraftPosFallback,
}: {
  cameraMode: CameraMode;
  originElevationFt: number;
  airports: AirportData[];
  obstacles: VerticalObstacleData[];
  origin: GeoOrigin;
  aircraftPosFallback: [number, number, number];
}) {
  const { camera } = useThree();
  const targetVec = useRef(new THREE.Vector3());
  const desiredPos = useRef(new THREE.Vector3());
  const towerTupleRef = useRef<[number, number, number]>([0, 0, 0]);
  const cockpitEuler = useRef(new THREE.Euler(0, 0, 0, "YXZ"));
  const eyeOffset = useRef(new THREE.Vector3());
  const lookAhead = useRef(new THREE.Vector3());
  const cockpitUp = useRef(new THREE.Vector3());

  useFrame((_, delta) => {
    const store = sharedTelemetryStore;
    let ax = aircraftPosFallback[0];
    let ay = aircraftPosFallback[1];
    let az = aircraftPosFallback[2];
    let headingTrueDeg = 310;
    let pitchDeg = 0;
    let rollDeg = 0;

    if (store.hasFrame) {
      const sc = store.scalars;
      geoToScenePosInto(sc[S.LAT_DEG], sc[S.LON_DEG], sc[S.ALT_MSL_FT], origin, camAcScratch, 0);
      ax = camAcScratch[0];
      ay = camAcScratch[1];
      az = camAcScratch[2];
      headingTrueDeg = sc[S.HEADING_TRUE_DEG];
      pitchDeg = sc[S.PITCH_DEG];
      rollDeg = sc[S.ROLL_DEG];
    }

    targetVec.current.set(ax, ay + 0.8, az);

    if (cameraMode === "orbit") {
      camera.up.set(0, 1, 0);
      return;
    }

    const hdgRad = degToRad(headingTrueDeg);
    const sinH = Math.sin(hdgRad);
    const cosH = Math.cos(hdgRad);

    if (cameraMode === "chase") {
      camera.up.set(0, 1, 0);
      const backM = 20.0;
      const upM = 6.2;
      desiredPos.current.set(ax - sinH * backM, ay + upM, az + cosH * backM);
      if (camera.position.distanceTo(desiredPos.current) > 400.0) {
        camera.position.copy(desiredPos.current);
      } else {
        const lerp = 1 - Math.exp(-6.0 * Math.min(0.1, delta));
        camera.position.lerp(desiredPos.current, lerp);
      }
      camera.lookAt(targetVec.current);
    } else if (cameraMode === "cockpit") {
      cockpitEuler.current.set(degToRad(pitchDeg), -hdgRad, -degToRad(rollDeg), "YXZ");
      eyeOffset.current.set(-0.24, 0.56, -0.85).applyEuler(cockpitEuler.current);
      lookAhead.current.set(0, 0.35, -60).applyEuler(cockpitEuler.current);
      cockpitUp.current.set(0, 1, 0).applyEuler(cockpitEuler.current);
      camera.position.set(ax + eyeOffset.current.x, ay + eyeOffset.current.y, az + eyeOffset.current.z);
      camera.up.copy(cockpitUp.current);
      camera.lookAt(ax + lookAhead.current.x, ay + lookAhead.current.y, az + lookAhead.current.z);
    } else if (cameraMode === "tower") {
      camera.up.set(0, 1, 0);
      towerTupleRef.current[0] = ax;
      towerTupleRef.current[1] = ay;
      towerTupleRef.current[2] = az;
      const [tx, ty, tz] = selectNearestTowerEyePos(
        towerTupleRef.current,
        airports,
        obstacles,
        origin,
        originElevationFt
      );
      camera.position.set(tx, ty, tz);
      camera.lookAt(targetVec.current);
    }
  });

  return cameraMode === "orbit" ? (
    <OrbitControls target={aircraftPosFallback} maxDistance={160000} minDistance={8} enableDamping />
  ) : null;
}

export function WorldScene({ frame, world, cameraMode }: WorldSceneProps) {
  const [showAirspace, setShowAirspace] = useState(true);
  const origin: GeoOrigin = useMemo(
    () =>
      world?.origin ?? {
        lat_deg: 37.4611,
        lon_deg: -122.115,
      },
    [world]
  );

  const hasFrame = frame !== null;
  const frameLatDeg = frame?.lat_deg ?? 0;
  const frameLonDeg = frame?.lon_deg ?? 0;
  const frameAltMslFt = frame?.alt_msl_ft ?? 0;
  const aircraftPos: [number, number, number] = useMemo(() => {
    if (!hasFrame) return [0, 2, 0];
    return geoToScenePos(frameLatDeg, frameLonDeg, frameAltMslFt, origin);
  }, [hasFrame, frameLatDeg, frameLonDeg, frameAltMslFt, origin]);

  const visMeters = useMemo(() => {
    const sm = frame?.visibility_sm ?? 10.0;
    if (sm >= 9.0) return 240000;
    return Math.max(450, Math.min(180000, sm * 1609.34 * 2.5));
  }, [frame?.visibility_sm]);

  const foggy = (frame?.visibility_sm ?? 10) < 3.0;
  const precipType = frame?.precip_type ?? "NONE";
  const isStormSky =
    precipType === "THUNDERSTORM_HAIL" ||
    (frame?.nexrad_dbz ?? 0) >= 42 ||
    Boolean(frame?.active_faults.thunderstorm_cell_active);
  const isSnowSky = precipType === "SNOW";
  const isHeatwave = (frame?.instruments.oat_c ?? 15) >= 36;
  const fogColor = isStormSky
    ? "#334155"
    : isSnowSky
      ? "#e2e8f0"
      : foggy
        ? "#cbd5e1"
        : isHeatwave
          ? "#bfdbfe"
          : "#8fbce6";

  return (
    <div style={{ width: "100%", height: "100%", position: "relative" }}>
      <Canvas
        shadows
        camera={{ fov: 55, near: 0.4, far: 320000, position: [-18, 12, 18] }}
        gl={{ antialias: true, logarithmicDepthBuffer: true }}
      >
        <color attach="background" args={[fogColor]} />
        <fog attach="fog" args={[fogColor, Math.min(240, visMeters * 0.12), visMeters]} />

        {!foggy && !isStormSky && (
          <Sky
            sunPosition={[100, 42, -60]}
            turbidity={isHeatwave ? 10.5 : 4.5}
            rayleigh={isHeatwave ? 1.8 : 1.2}
          />
        )}

        <ambientLight intensity={isStormSky ? 0.42 : foggy ? 0.85 : 0.55} />
        <directionalLight
          position={[1200, 2400, -900]}
          intensity={isStormSky ? 0.55 : 1.15}
          castShadow
        />
        <hemisphereLight args={["#bae6fd", "#1e293b", 0.5]} />

        <TerrainMesh terrain={world?.terrain ?? null} origin={origin} />

        {world && (
          <AirportsLayer
            airports={world.airports}
            emergencyFields={world.terrain?.emergency_fields ?? []}
            origin={origin}
            aircraftPos={aircraftPos}
            departureIcao={world.flight_plan.departure_icao}
            activeDestinationIcao={frame?.pilot.destination_icao ?? world.flight_plan.destination_icao}
            diversionIcao={frame?.pilot.diversion_airport_icao ?? null}
            cameraMode={cameraMode}
            activeTaxiRoute={frame?.pilot.active_taxi_route ?? []}
            isTaxiPhase={Boolean(
              frame?.weight_on_wheels &&
                frame?.pilot.phase &&
                ["TaxiToRunup", "HoldShort", "RolloutAndExit", "TaxiToParking"].includes(
                  frame.pilot.phase
                )
            )}
            surfaceContamination={frame?.surface_contamination ?? "DRY"}
          />
        )}

        {world?.obstacles && world.obstacles.length > 0 && (
          <BuildingsAndObstaclesLayer obstacles={world.obstacles} origin={origin} />
        )}

        {world?.airspace && world.airspace.length > 0 && (
          <AirspaceLayer shelves={world.airspace} origin={origin} visible={showAirspace} />
        )}

        <C172AircraftModel origin={origin} />

        <TrajectoryAndGlide
          origin={origin}
          waypoints={world?.flight_plan.waypoints ?? []}
          procedure={world?.procedure ?? null}
          holdingActive={Boolean(frame?.pilot.holding_active)}
          missedHoldActive={Boolean(frame?.pilot.missed_approach_hold_active)}
        />

        <WeatherAndTraffic
          origin={origin}
          aircraftPos={aircraftPos}
          adsbTargets={frame?.adsb_targets ?? []}
          adsbVersion={sharedTelemetryStore.adsbVersion}
          trafficCpaNm={frame?.pilot.traffic_cpa_nm ?? null}
          trafficThreatCallsign={frame?.pilot.traffic_threat_callsign ?? ""}
        />

        <CameraRig
          cameraMode={cameraMode}
          originElevationFt={world?.origin.elevation_ft ?? 0}
          airports={world?.airports ?? []}
          obstacles={world?.obstacles ?? []}
          origin={origin}
          aircraftPosFallback={aircraftPos}
        />
      </Canvas>

      {/* Lightweight HUD overlay in top-left corner of 3D viewport */}
      {frame && (
        <div className="viewport-hud">
          <span>
            ALT <strong>{Math.round(frame.alt_msl_ft)}</strong> ft MSL (
            <strong>{Math.round(frame.alt_agl_ft)}</strong> AGL)
          </span>
          <span>
            IAS <strong>{frame.instruments.ias_kt.toFixed(0)}</strong> kt
          </span>
          <span>
            HDG <strong>{Math.round(frame.heading_true_deg).toString().padStart(3, "0")}°</strong>
          </span>
          <span>
            VS <strong>{frame.vertical_speed_fpm >= 0 ? "+" : ""}{Math.round(frame.vertical_speed_fpm)}</strong> fpm
          </span>
          <span>
            G <strong>{frame.load_factor_g.toFixed(2)}</strong>
          </span>
          <span>
            WND <strong>{Math.round(frame.wind_from_deg).toString().padStart(3, "0")}°/{Math.round(frame.wind_speed_kt)}kt</strong>
          </span>
          <span>
            OAT <strong>{frame.instruments.oat_c >= 0 ? "+" : ""}{frame.instruments.oat_c.toFixed(0)}°C</strong>
            {frame.density_altitude_ft >= 2500 && (
              <> · DA <strong>{Math.round(frame.density_altitude_ft)}</strong>ft</>
            )}
          </span>
          {frame.precip_type !== "NONE" && frame.precip_rate_norm > 0.02 && (
            <span className={frame.nexrad_dbz >= 45 ? "hud-danger" : "hud-alert"}>
              {frame.precip_type}
              {frame.nexrad_dbz >= 15 ? ` ${Math.round(frame.nexrad_dbz)}dBZ` : ""}
            </span>
          )}
          {frame.surface_contamination !== "DRY" && (
            <span className={frame.runway_rcc <= 2 ? "hud-danger" : "hud-alert"}>
              RWY {frame.surface_contamination} · RCC {frame.runway_rcc}
            </span>
          )}
          {frame.pilot.storm_avoidance_active && (
            <span className="hud-danger">4D NEXRAD AVOID</span>
          )}
          {frame.pilot.turbulence_va_mode_active && (
            <span className="hud-alert">TURB Va MODE</span>
          )}
          {frame.pilot.cold_temp_corr_active && (
            <span className="hud-alert">COLD ALT CORR</span>
          )}
          {frame.pilot.thermal_cooling_climb_active && (
            <span className="hud-alert">COOLING CLIMB</span>
          )}
          {frame.pilot.antiskid_active && (
            <span className="hud-alert">ANTI-SKID</span>
          )}
          {Math.abs(frame.orographic_vertical_fpm) >= 80 && (
            <span>
              ORO{" "}
              <strong>
                {frame.orographic_vertical_fpm >= 0 ? "+" : ""}
                {Math.round(frame.orographic_vertical_fpm)}
              </strong>{" "}
              fpm
            </span>
          )}
          {(frame.pilot.airframe_icing_detected || frame.airframe_ice_fraction > 0.15) && (
            <span className="hud-alert">
              WING ICE {(frame.airframe_ice_fraction * 100).toFixed(0)}%
            </span>
          )}
          {world?.airspace && world.airspace.length > 0 && (
            <button
              type="button"
              onClick={() => setShowAirspace((v) => !v)}
              title="Toggle 3D Class B / Class C / Restricted airspace volumes"
              style={{
                background: showAirspace ? "rgba(37, 99, 235, 0.35)" : "rgba(30, 41, 59, 0.65)",
                border: showAirspace ? "1px solid #60a5fa" : "1px solid #475569",
                color: showAirspace ? "#dbeafe" : "#94a3b8",
                borderRadius: 4,
                padding: "1px 6px",
                fontSize: "10px",
                fontFamily: "monospace",
                cursor: "pointer",
                pointerEvents: "auto",
              }}
            >
              3D AIRSPACE {showAirspace ? "ON" : "OFF"}
            </button>
          )}
          <span>
            XPDR <strong>{String(frame.actuators.squawk_code).padStart(4, "0")}</strong>
          </span>
          {frame.pilot.active_tracon_sector && (
            <span>
              ATC <strong>{frame.pilot.active_tracon_sector}</strong>
            </span>
          )}
          {frame.pilot.traffic_avoidance_active && (
            <span className="hud-danger">
              FAR 91.113 AVOID {frame.pilot.traffic_threat_callsign}
            </span>
          )}
          {frame.pilot.ground_traffic_yield_active && (
            <span className="hud-alert">GND TRAFFIC YIELD</span>
          )}
          {frame.pilot.unusual_attitude_recovery_active && (
            <span className="hud-alert">UPSET RECOVERY ACTIVE</span>
          )}
          {frame.instruments.stall_warning_horn && (
            <span className="hud-danger">STALL HORN</span>
          )}
        </div>
      )}
    </div>
  );
}
