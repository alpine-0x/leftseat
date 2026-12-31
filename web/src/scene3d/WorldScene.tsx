import { useMemo, useRef, useState } from "react";
import { Canvas, useFrame, useThree } from "@react-three/fiber";
import { OrbitControls, Sky } from "@react-three/drei";
import * as THREE from "three";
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
  selectNearestTowerEyePos,
  type GeoOrigin,
} from "./geo3d";

interface WorldSceneProps {
  frame: FlightTelemetryFrame | null;
  world: WorldData | null;
  trail: [number, number, number][];
  cameraMode: CameraMode;
}

function CameraRig({
  aircraftPos,
  headingTrueDeg,
  pitchDeg,
  rollDeg,
  cameraMode,
  originElevationFt,
  airports,
  obstacles,
  origin,
}: {
  aircraftPos: [number, number, number];
  headingTrueDeg: number;
  pitchDeg: number;
  rollDeg: number;
  cameraMode: CameraMode;
  originElevationFt: number;
  airports: AirportData[];
  obstacles: VerticalObstacleData[];
  origin: GeoOrigin;
}) {
  const { camera } = useThree();
  const targetVec = useRef(new THREE.Vector3());
  const desiredPos = useRef(new THREE.Vector3());

  useFrame((_, delta) => {
    const [ax, ay, az] = aircraftPos;
    targetVec.current.set(ax, ay + 0.8, az);

    if (cameraMode === "orbit") {
      camera.up.set(0, 1, 0);
      return;
    }

    const hdgRad = degToRad(headingTrueDeg);
    const sinH = Math.sin(hdgRad);
    const cosH = Math.cos(hdgRad);

    if (cameraMode === "chase") {
      // Smooth trailing chase camera behind & slightly above tail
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
      // Pilot left-seat eye view looking out over engine cowling with true bank/roll horizon
      const euler = new THREE.Euler(
        degToRad(pitchDeg),
        -hdgRad,
        -degToRad(rollDeg),
        "YXZ"
      );
      const eyeOffset = new THREE.Vector3(-0.24, 0.56, -0.85).applyEuler(euler);
      const lookAhead = new THREE.Vector3(0, 0.35, -60).applyEuler(euler);
      const cockpitUp = new THREE.Vector3(0, 1, 0).applyEuler(euler);
      camera.position.set(ax + eyeOffset.x, ay + eyeOffset.y, az + eyeOffset.z);
      camera.up.copy(cockpitUp);
      camera.lookAt(ax + lookAhead.x, ay + lookAhead.y, az + lookAhead.z);
    } else if (cameraMode === "tower") {
      // Dynamic tower view from the nearest airport's 3D Control Tower cab (or CTAF pattern view)
      camera.up.set(0, 1, 0);
      const [tx, ty, tz] = selectNearestTowerEyePos(
        aircraftPos,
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
    <OrbitControls target={aircraftPos} maxDistance={160000} minDistance={8} enableDamping />
  ) : null;
}

export function WorldScene({ frame, world, trail, cameraMode }: WorldSceneProps) {
  const [showAirspace, setShowAirspace] = useState(true);
  const origin: GeoOrigin = useMemo(
    () =>
      world?.origin ?? {
        lat_deg: 37.4611,
        lon_deg: -122.115,
      },
    [world]
  );

  const aircraftPos: [number, number, number] = useMemo(() => {
    if (!frame) return [0, 2, 0];
    return geoToScenePos(frame.lat_deg, frame.lon_deg, frame.alt_msl_ft, origin);
  }, [frame, origin]);

  const visMeters = useMemo(() => {
    const sm = frame?.visibility_sm ?? 10.0;
    if (sm >= 9.0) return 240000;
    return Math.max(450, Math.min(180000, sm * 1609.34 * 2.5));
  }, [frame?.visibility_sm]);

  const foggy = (frame?.visibility_sm ?? 10) < 3.0;
  const fogColor = foggy ? "#cbd5e1" : "#8fbce6";

  return (
    <div style={{ width: "100%", height: "100%", position: "relative" }}>
      <Canvas
        shadows
        camera={{ fov: 55, near: 0.4, far: 320000, position: [-18, 12, 18] }}
        gl={{ antialias: true, logarithmicDepthBuffer: true }}
      >
        <color attach="background" args={[fogColor]} />
        <fog attach="fog" args={[fogColor, Math.min(240, visMeters * 0.12), visMeters]} />

        {!foggy && <Sky sunPosition={[100, 42, -60]} turbidity={4.5} rayleigh={1.2} />}

        <ambientLight intensity={foggy ? 0.85 : 0.55} />
        <directionalLight position={[1200, 2400, -900]} intensity={1.15} castShadow />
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
          />
        )}

        {world?.obstacles && world.obstacles.length > 0 && (
          <BuildingsAndObstaclesLayer obstacles={world.obstacles} origin={origin} />
        )}

        {world?.airspace && world.airspace.length > 0 && (
          <AirspaceLayer shelves={world.airspace} origin={origin} visible={showAirspace} />
        )}

        {frame && (
          <C172AircraftModel
            position={aircraftPos}
            headingTrueDeg={frame.heading_true_deg}
            pitchDeg={frame.pitch_deg}
            rollDeg={frame.roll_deg}
            rpm={frame.rpm}
            flapsDeg={frame.instruments.flaps_position_deg}
            actuators={frame.actuators}
            airframeIceFraction={frame.airframe_ice_fraction}
          />
        )}

        <TrajectoryAndGlide
          origin={origin}
          localGroundElevFt={
            frame ? Math.max(0, frame.alt_msl_ft - frame.alt_agl_ft) : (world?.origin.elevation_ft ?? 0)
          }
          trail={trail}
          waypoints={world?.flight_plan.waypoints ?? []}
          glideRingLatLon={frame?.glide_footprint_ring ?? []}
          aircraftPos={aircraftPos}
          aircraftAltMslFt={frame?.alt_msl_ft ?? 0}
          aircraftAltAglFt={frame?.alt_agl_ft ?? 0}
          engineOut={Boolean(frame?.pilot.engine_failure_detected || frame?.active_faults.engine_seized)}
          procedure={world?.procedure ?? null}
          holdingActive={Boolean(frame?.pilot.holding_active)}
          missedHoldActive={Boolean(frame?.pilot.missed_approach_hold_active)}
          radarVectorsActive={Boolean(frame?.pilot.radar_vectors_active)}
          vectorHeadingMagDeg={frame?.pilot.vector_heading_mag_deg ?? null}
          vectorAltMslFt={frame?.pilot.vector_alt_msl_ft ?? null}
        />

        <WeatherAndTraffic
          origin={origin}
          aircraftPos={aircraftPos}
          clouds={frame?.weather_clouds ?? []}
          adsbTargets={frame?.adsb_targets ?? []}
          trafficCpaNm={frame?.pilot.traffic_cpa_nm ?? null}
          trafficThreatCallsign={frame?.pilot.traffic_threat_callsign ?? ""}
        />

        <CameraRig
          aircraftPos={aircraftPos}
          headingTrueDeg={frame?.heading_true_deg ?? 310}
          pitchDeg={frame?.pitch_deg ?? 0}
          rollDeg={frame?.roll_deg ?? 0}
          cameraMode={cameraMode}
          originElevationFt={world?.origin.elevation_ft ?? 0}
          airports={world?.airports ?? []}
          obstacles={world?.obstacles ?? []}
          origin={origin}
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
