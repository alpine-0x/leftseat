import { memo, useEffect, useRef } from "react";
import { S, U, sharedTelemetryStore } from "../store/telemetryStore";
import type {
  ActuatorsSnapshot,
  InstrumentsSnapshot,
  NavCdiSource,
  PilotMindSnapshot,
} from "../types/telemetry";

interface SixPackPanelProps {
  instruments: InstrumentsSnapshot;
  actuators: ActuatorsSnapshot;
  pilot?: PilotMindSnapshot;
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

const StaticSixPackFaces = memo(function StaticSixPackFaces({
  refs,
}: {
  refs: {
    iasNeedle: React.RefObject<SVGGElement>;
    iasText: React.RefObject<SVGTextElement>;
    aiHorizon: React.RefObject<SVGGElement>;
    aiFdBars: React.RefObject<SVGGElement>;
    aiVacFlag: React.RefObject<SVGGElement>;
    alt100: React.RefObject<SVGGElement>;
    alt1000: React.RefObject<SVGGElement>;
    altText: React.RefObject<SVGTextElement>;
    kollsmanText: React.RefObject<SVGTextElement>;
    tcPlane: React.RefObject<SVGGElement>;
    tcBall: React.RefObject<SVGCircleElement>;
    tcText: React.RefObject<SVGTextElement>;
    tcOffFlag: React.RefObject<SVGGElement>;
    dgRose: React.RefObject<SVGGElement>;
    dgText: React.RefObject<SVGTextElement>;
    dgVacFlag: React.RefObject<SVGGElement>;
    vsiNeedle: React.RefObject<SVGGElement>;
    vsiText: React.RefObject<SVGTextElement>;
  };
}) {
  const dgLabels: Record<number, string> = {
    0: "N",
    30: "3",
    60: "6",
    90: "E",
    120: "12",
    150: "15",
    180: "S",
    210: "21",
    240: "24",
    270: "W",
    300: "30",
    330: "33",
  };

  return (
    <div className="six-pack-grid">
      {/* 1. Airspeed Indicator */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Airspeed Indicator">
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        <circle
          cx="60"
          cy="60"
          r="46"
          fill="none"
          stroke="#22c55e"
          strokeWidth="4.5"
          strokeDasharray="114 290"
          transform="rotate(-5 60 60)"
        />
        <circle
          cx="60"
          cy="60"
          r="46"
          fill="none"
          stroke="#eab308"
          strokeWidth="4.5"
          strokeDasharray="44 290"
          transform="rotate(138 60 60)"
        />
        <circle
          cx="60"
          cy="60"
          r="41"
          fill="none"
          stroke="#e2e8f0"
          strokeWidth="3"
          strokeDasharray="62 260"
          transform="rotate(-18 60 60)"
        />
        <line x1="60" y1="12" x2="60" y2="23" stroke="#ef4444" strokeWidth="3" transform="rotate(281 60 60)" />
        {[40, 60, 80, 100, 120, 140, 160].map((kt) => {
          const deg = kt * (320 / 180);
          const rad = ((deg - 90) * Math.PI) / 180;
          const tx = 60 + Math.cos(rad) * 33;
          const ty = 60 + Math.sin(rad) * 33;
          return (
            <g key={kt}>
              <line x1="60" y1="12" x2="60" y2="18" stroke="#cbd5e1" strokeWidth="1.5" transform={`rotate(${deg} 60 60)`} />
              <text x={tx} y={ty + 3} textAnchor="middle" fill="#cbd5e1" fontSize="8" fontFamily="monospace">
                {kt}
              </text>
            </g>
          );
        })}
        <text x="60" y="42" textAnchor="middle" fill="#94a3b8" fontSize="7" fontFamily="monospace">
          AIRSPEED
        </text>
        <text ref={refs.iasText} x="60" y="86" textAnchor="middle" fill="#38bdf8" fontSize="11" fontWeight="bold" fontFamily="monospace">
          0 KT
        </text>
        <g ref={refs.iasNeedle} transform="rotate(0 60 60)">
          <polygon points="60,16 57.5,64 62.5,64" fill="#f8fafc" />
        </g>
        <circle cx="60" cy="60" r="5" fill="#64748b" />
      </svg>

      {/* 2. Attitude Indicator + Magenta Flight-Director V-Bars */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Attitude Indicator">
        <defs>
          <clipPath id="ai-clip">
            <circle cx="60" cy="60" r="50" />
          </clipPath>
        </defs>
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        <g clipPath="url(#ai-clip)">
          <g ref={refs.aiHorizon} transform="rotate(0 60 60) translate(0 0)">
            <rect x="-40" y="-100" width="200" height="160" fill="#1d6fb8" />
            <rect x="-40" y="60" width="200" height="160" fill="#7c4a24" />
            <line x1="-40" y1="60" x2="160" y2="60" stroke="#f8fafc" strokeWidth="2" />
            {[-20, -10, 10, 20].map((p) => (
              <line
                key={p}
                x1="44"
                y1={60 - p * 1.45}
                x2="76"
                y2={60 - p * 1.45}
                stroke="#e2e8f0"
                strokeWidth="1.2"
              />
            ))}
          </g>
          {/* Bank angle tick marks */}
          {[-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60].map((deg) => (
            <line
              key={deg}
              x1="60"
              y1="10"
              x2="60"
              y2={deg % 30 === 0 ? "18" : "15"}
              stroke="#f8fafc"
              strokeWidth={deg === 0 ? "2" : "1.2"}
              transform={`rotate(${deg} 60 60)`}
            />
          ))}
          {/* Magenta Flight-Director Command V-Bars (GFC-500) */}
          <g ref={refs.aiFdBars} style={{ display: "none" }} transform="rotate(0 60 60) translate(0 0)">
            <path
              d="M 33 67 L 60 59 L 87 67 L 83 70 L 60 63 L 37 70 Z"
              fill="#e879f9"
              stroke="#86198f"
              strokeWidth="0.9"
            />
          </g>
          {/* Miniature aircraft reference delta */}
          <path d="M 32 60 L 51 60 L 51 65 M 88 60 L 69 60 L 69 65" stroke="#f59e0b" strokeWidth="3" fill="none" />
          <circle cx="60" cy="60" r="2.5" fill="#f59e0b" />
          <g ref={refs.aiVacFlag} style={{ display: "none" }}>
            <rect x="34" y="20" width="52" height="15" rx="2" fill="#dc2626" />
            <text x="60" y="31" textAnchor="middle" fill="#fff" fontSize="9" fontWeight="bold" fontFamily="monospace">
              VAC FAIL
            </text>
          </g>
        </g>
      </svg>

      {/* 3. Altimeter */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Altimeter">
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        {[0, 1, 2, 3, 4, 5, 6, 7, 8, 9].map((d) => {
          const deg = d * 36;
          const rad = ((deg - 90) * Math.PI) / 180;
          const tx = 60 + Math.cos(rad) * 38;
          const ty = 60 + Math.sin(rad) * 38;
          return (
            <g key={d}>
              <line x1="60" y1="10" x2="60" y2="17" stroke="#e2e8f0" strokeWidth="1.6" transform={`rotate(${deg} 60 60)`} />
              <text x={tx} y={ty + 3.5} textAnchor="middle" fill="#e2e8f0" fontSize="10" fontFamily="monospace">
                {d}
              </text>
            </g>
          );
        })}
        <rect x="74" y="53" width="28" height="14" rx="2" fill="#1e293b" stroke="#64748b" strokeWidth="1" />
        <text ref={refs.kollsmanText} x="88" y="63" textAnchor="middle" fill="#f8fafc" fontSize="7.5" fontFamily="monospace">
          29.92
        </text>
        <text ref={refs.altText} x="60" y="84" textAnchor="middle" fill="#38bdf8" fontSize="9.5" fontWeight="bold" fontFamily="monospace">
          0 FT
        </text>
        <g ref={refs.alt1000} transform="rotate(0 60 60)">
          <polygon points="60,28 56,60 64,60" fill="#cbd5e1" />
        </g>
        <g ref={refs.alt100} transform="rotate(0 60 60)">
          <polygon points="60,15 58,64 62,64" fill="#f8fafc" />
        </g>
        <circle cx="60" cy="60" r="5" fill="#64748b" />
      </svg>

      {/* 4. Turn Coordinator */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Turn Coordinator">
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        <text x="60" y="25" textAnchor="middle" fill="#94a3b8" fontSize="7" fontFamily="monospace">
          TURN COORD (28V)
        </text>
        <line x1="16" y1="56" x2="25" y2="56" stroke="#f8fafc" strokeWidth="2" />
        <line x1="95" y1="56" x2="104" y2="56" stroke="#f8fafc" strokeWidth="2" />
        <line x1="18" y1="68" x2="27" y2="65" stroke="#38bdf8" strokeWidth="2" />
        <line x1="102" y1="68" x2="93" y2="65" stroke="#38bdf8" strokeWidth="2" />
        <g ref={refs.tcPlane} transform="rotate(0 60 56)">
          <line x1="28" y1="56" x2="92" y2="56" stroke="#f8fafc" strokeWidth="3.5" />
          <line x1="60" y1="45" x2="60" y2="56" stroke="#f8fafc" strokeWidth="3" />
          <line x1="51" y1="50" x2="69" y2="50" stroke="#f8fafc" strokeWidth="2" />
          <circle cx="60" cy="56" r="4.5" fill="#f8fafc" />
        </g>
        <rect x="34" y="79" width="52" height="12" rx="6" fill="#1e293b" stroke="#94a3b8" strokeWidth="1.2" />
        <line x1="55" y1="79" x2="55" y2="91" stroke="#64748b" strokeWidth="1.2" />
        <line x1="65" y1="79" x2="65" y2="91" stroke="#64748b" strokeWidth="1.2" />
        <circle ref={refs.tcBall} cx="60" cy="85" r="4.6" fill="#f8fafc" />
        <text ref={refs.tcText} x="60" y="103" textAnchor="middle" fill="#94a3b8" fontSize="7" fontFamily="monospace">
          0.0°/s
        </text>
        <g ref={refs.tcOffFlag} style={{ display: "none" }}>
          <rect x="44" y="34" width="32" height="13" rx="2" fill="#dc2626" />
          <text x="60" y="43.5" textAnchor="middle" fill="#fff" fontSize="8" fontFamily="monospace">
            OFF
          </text>
        </g>
      </svg>

      {/* 5. Heading Indicator */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Heading Indicator">
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        <g ref={refs.dgRose} transform="rotate(0 60 60)">
          {Object.entries(dgLabels).map(([degStr, lbl]) => {
            const deg = Number(degStr);
            return (
              <g key={deg} transform={`rotate(${deg} 60 60)`}>
                <line x1="60" y1="10" x2="60" y2="17" stroke="#e2e8f0" strokeWidth="1.5" />
                <text
                  x="60"
                  y="27"
                  textAnchor="middle"
                  fill={deg % 90 === 0 ? "#38bdf8" : "#cbd5e1"}
                  fontSize={deg % 90 === 0 ? "10" : "8"}
                  fontWeight={deg % 90 === 0 ? "bold" : "normal"}
                  fontFamily="monospace"
                >
                  {lbl}
                </text>
              </g>
            );
          })}
        </g>
        <polygon points="60,8 56,16 64,16" fill="#f59e0b" />
        <path d="M 60 44 L 60 76 M 44 60 L 76 60 M 54 71 L 66 71" stroke="#f59e0b" strokeWidth="2.4" />
        <rect x="44" y="88" width="32" height="14" rx="2" fill="#0f172a" stroke="#475569" />
        <text ref={refs.dgText} x="60" y="98.5" textAnchor="middle" fill="#f8fafc" fontSize="9.5" fontFamily="monospace">
          000°
        </text>
        <g ref={refs.dgVacFlag} style={{ display: "none" }}>
          <rect x="38" y="34" width="44" height="13" rx="2" fill="#dc2626" />
          <text x="60" y="43.5" textAnchor="middle" fill="#fff" fontSize="8" fontFamily="monospace">
            VAC LOW
          </text>
        </g>
      </svg>

      {/* 6. Vertical Speed Indicator */}
      <svg viewBox="0 0 120 120" className="gauge-svg" aria-label="Vertical Speed Indicator">
        <circle cx="60" cy="60" r="56" fill="#0b1120" stroke="#475569" strokeWidth="3" />
        {[-20, -15, -10, -5, 0, 5, 10, 15, 20].map((v) => {
          const deg = -90 + (v / 20) * 165;
          const rad = ((deg - 90) * Math.PI) / 180;
          const tx = 60 + Math.cos(rad) * 35;
          const ty = 60 + Math.sin(rad) * 35;
          return (
            <g key={v}>
              <line x1="60" y1="10" x2="60" y2="17" stroke="#cbd5e1" strokeWidth="1.4" transform={`rotate(${deg} 60 60)`} />
              <text x={tx} y={ty + 3} textAnchor="middle" fill="#cbd5e1" fontSize="7.5" fontFamily="monospace">
                {Math.abs(v)}
              </text>
            </g>
          );
        })}
        <text x="60" y="45" textAnchor="middle" fill="#94a3b8" fontSize="7" fontFamily="monospace">
          VERT SPD
        </text>
        <text ref={refs.vsiText} x="60" y="80" textAnchor="middle" fill="#38bdf8" fontSize="9.5" fontWeight="bold" fontFamily="monospace">
          +0
        </text>
        <g ref={refs.vsiNeedle} transform="rotate(-90 60 60)">
          <polygon points="60,16 58,64 62,64" fill="#f8fafc" />
        </g>
        <circle cx="60" cy="60" r="5" fill="#64748b" />
      </svg>
    </div>
  );
});

export function SixPackPanel({ instruments, actuators: _actuators, pilot }: SixPackPanelProps) {
  const iasNeedle = useRef<SVGGElement>(null);
  const iasText = useRef<SVGTextElement>(null);
  const aiHorizon = useRef<SVGGElement>(null);
  const aiFdBars = useRef<SVGGElement>(null);
  const aiVacFlag = useRef<SVGGElement>(null);
  const alt100 = useRef<SVGGElement>(null);
  const alt1000 = useRef<SVGGElement>(null);
  const altText = useRef<SVGTextElement>(null);
  const kollsmanText = useRef<SVGTextElement>(null);
  const tcPlane = useRef<SVGGElement>(null);
  const tcBall = useRef<SVGCircleElement>(null);
  const tcText = useRef<SVGTextElement>(null);
  const tcOffFlag = useRef<SVGGElement>(null);
  const dgRose = useRef<SVGGElement>(null);
  const dgText = useRef<SVGTextElement>(null);
  const dgVacFlag = useRef<SVGGElement>(null);
  const vsiNeedle = useRef<SVGGElement>(null);
  const vsiText = useRef<SVGTextElement>(null);

  const refs = useRef({
    iasNeedle,
    iasText,
    aiHorizon,
    aiFdBars,
    aiVacFlag,
    alt100,
    alt1000,
    altText,
    kollsmanText,
    tcPlane,
    tcBall,
    tcText,
    tcOffFlag,
    dgRose,
    dgText,
    dgVacFlag,
    vsiNeedle,
    vsiText,
  });

  // Direct 60/120 FPS rAF DOM needle & FD V-bar updates reading sharedTelemetryStore
  useEffect(() => {
    let rafId = 0;

    const updateNeedles = () => {
      const store = sharedTelemetryStore;
      if (store.hasFrame) {
        const sc = store.scalars;
        const truthFlags = store.uints[U.TRUTH_FLAGS];
        const instFlags = store.uints[U.INST_FLAGS];

        const ias = sc[S.INST_IAS_KT];
        const iasAngle = clamp(ias, 0, 180) * (320 / 180);
        iasNeedle.current?.setAttribute("transform", `rotate(${iasAngle.toFixed(2)} 60 60)`);
        if (iasText.current) iasText.current.textContent = `${ias.toFixed(0)} KT`;

        const pitch = sc[S.INST_ATT_PITCH_DEG];
        const roll = sc[S.INST_ATT_ROLL_DEG];
        const vac = sc[S.INST_VAC_INHG];
        const pitchPx = clamp(pitch, -35, 35) * 1.45;
        aiHorizon.current?.setAttribute(
          "transform",
          `rotate(${(-roll).toFixed(2)} 60 60) translate(0 ${pitchPx.toFixed(2)})`
        );
        if (aiVacFlag.current) {
          aiVacFlag.current.style.display = vac < 3.5 ? "inline" : "none";
        }

        // Magenta Flight-Director V-Bars (fd_active = truth_flags bit 20)
        const fdActive = (truthFlags & (1 << 20)) !== 0;
        if (aiFdBars.current) {
          if (fdActive) {
            aiFdBars.current.style.display = "inline";
            const fdPitchDelta = clamp(sc[S.FD_PITCH_DEG] - pitch, -25, 25) * 1.45;
            const fdRollDelta = clamp(sc[S.FD_ROLL_DEG] - roll, -45, 45);
            aiFdBars.current.setAttribute(
              "transform",
              `rotate(${fdRollDelta.toFixed(2)} 60 60) translate(0 ${(-fdPitchDelta).toFixed(2)})`
            );
          } else {
            aiFdBars.current.style.display = "none";
          }
        }

        const alt = sc[S.INST_ALT_FT];
        const angle100 = ((alt % 1000) / 1000) * 360;
        const angle1000 = ((alt % 10000) / 10000) * 360;
        alt100.current?.setAttribute("transform", `rotate(${angle100.toFixed(2)} 60 60)`);
        alt1000.current?.setAttribute("transform", `rotate(${angle1000.toFixed(2)} 60 60)`);
        if (altText.current) altText.current.textContent = `${Math.round(alt)} FT`;
        if (kollsmanText.current) {
          kollsmanText.current.textContent = sc[S.ACT_KOLLSMAN_INHG].toFixed(2);
        }

        const turnRate = sc[S.INST_TURN_DPS];
        const slip = sc[S.INST_SLIP_NORM];
        const tcPowered = (instFlags & (1 << 1)) !== 0;
        const wingDeg = clamp(turnRate * 6.8, -32, 32);
        const ballX = 60 + clamp(slip, -1, 1) * 18;
        tcPlane.current?.setAttribute("transform", `rotate(${wingDeg.toFixed(2)} 60 56)`);
        tcBall.current?.setAttribute("cx", ballX.toFixed(2));
        if (tcText.current) tcText.current.textContent = `${turnRate.toFixed(1)}°/s`;
        if (tcOffFlag.current) tcOffFlag.current.style.display = tcPowered ? "none" : "inline";

        const dgHdg = sc[S.INST_DG_HDG_DEG];
        dgRose.current?.setAttribute("transform", `rotate(${(-dgHdg).toFixed(2)} 60 60)`);
        if (dgText.current) {
          dgText.current.textContent = `${Math.round(((dgHdg % 360) + 360) % 360)
            .toString()
            .padStart(3, "0")}°`;
        }
        if (dgVacFlag.current) dgVacFlag.current.style.display = vac < 3.5 ? "inline" : "none";

        const vsi = sc[S.INST_VSI_FPM];
        const vsiAngle = -90 + clamp(vsi / 2000, -1, 1) * 165;
        vsiNeedle.current?.setAttribute("transform", `rotate(${vsiAngle.toFixed(2)} 60 60)`);
        if (vsiText.current) {
          vsiText.current.textContent = `${vsi >= 0 ? "+" : ""}${Math.round(vsi)}`;
        }
      }
      rafId = window.requestAnimationFrame(updateNeedles);
    };

    rafId = window.requestAnimationFrame(updateNeedles);
    return () => window.cancelAnimationFrame(rafId);
  }, []);

  const cdiSrc: NavCdiSource | undefined = pilot?.nav_cdi_source;
  const isRnav = cdiSrc === "LPV" || cdiSrc === "LNAV";
  const isVor = cdiSrc === "VOR" || (!instruments.ils_valid && !isRnav && instruments.vor_valid);
  const lateralDots = isRnav
    ? (pilot?.nav_cdi_dots ?? 0)
    : instruments.ils_valid
      ? instruments.ils_loc_dots
      : isVor
        ? instruments.vor_cdi_dots
        : 0;
  const verticalDots =
    cdiSrc === "LPV"
      ? (pilot?.nav_gp_dots ?? 0)
      : instruments.ils_gs_valid
        ? instruments.ils_gs_dots
        : 0;
  const hasLateral = isRnav || instruments.ils_valid || isVor;
  const hasVertical = cdiSrc === "LPV" || instruments.ils_gs_valid;
  const locPx = clamp(lateralDots, -2.5, 2.5) * 12;
  const gsPx = clamp(-verticalDots, -2.5, 2.5) * 12;
  const cdiLabel = isRnav
    ? cdiSrc
    : instruments.ils_valid
      ? `ILS ${instruments.ils_ident}`
      : isVor
        ? `VOR ${instruments.vor_ident || ""} ${instruments.dme_nm > 0.05 ? `${instruments.dme_nm.toFixed(1)}D` : ""}`.trim()
        : "CDI";
  const cdiStroke = isRnav
    ? "#e879f9"
    : instruments.ils_valid
      ? "#22d3ee"
      : isVor
        ? "#34d399"
        : "#475569";

  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>C172P SIX-PACK & ENGINE CLUSTER</span>
        <span className="badge-row">
          {pilot?.fcc?.fd_active && <span className="annun annun-magenta">FD V-BAR</span>}
          {pilot?.partial_panel_active && <span className="annun annun-amber">PARTIAL PANEL</span>}
          {instruments.low_volts_annunciator && <span className="annun annun-red">LOW VOLTS</span>}
          {instruments.vacuum_inhg < 3.5 && instruments.tach_rpm > 500 && (
            <span className="annun annun-amber">VAC FAIL</span>
          )}
          {instruments.avionics_powered && !instruments.gps_valid && (
            <span className="annun annun-red">GPS FAIL</span>
          )}
          {instruments.gps_valid && instruments.gps_waas_lpv_valid === false && (
            <span className="annun annun-amber">WAAS LNAV</span>
          )}
          {instruments.stall_warning_horn && <span className="annun annun-red">STALL</span>}
          {isRnav && <span className="annun annun-cyan">RNAV {cdiSrc}</span>}
          {!isRnav && instruments.ils_valid && (
            <span className="annun annun-cyan">ILS {instruments.ils_ident || "LOC"}</span>
          )}
          {!isRnav && !instruments.ils_valid && isVor && (
            <span className="annun annun-cyan">
              VOR {instruments.vor_ident} {instruments.vor_to_from}
            </span>
          )}
        </span>
      </div>

      <StaticSixPackFaces refs={refs.current} />

      {/* Engine, Electrical & ILS CDI telemetry strip */}
      <div className="engine-strip">
        <div className="metric-box">
          <label>RPM</label>
          <strong>{Math.round(instruments.tach_rpm)}</strong>
        </div>
        <div className="metric-box">
          <label>OIL PSI</label>
          <strong className={instruments.oil_pressure_psi < 25 && instruments.tach_rpm > 500 ? "txt-red" : ""}>
            {instruments.oil_pressure_psi.toFixed(0)}
          </strong>
        </div>
        <div className="metric-box">
          <label>EGT / CHT</label>
          <strong>
            {Math.round(instruments.egt_f)}° / {Math.round(instruments.cht_f)}°
          </strong>
        </div>
        <div className="metric-box">
          <label>FUEL L/R</label>
          <strong>
            {instruments.fuel_left_gal.toFixed(1)} / {instruments.fuel_right_gal.toFixed(1)}g
          </strong>
        </div>
        <div className="metric-box">
          <label>BUS / AMP</label>
          <strong className={instruments.low_volts_annunciator ? "txt-red" : ""}>
            {instruments.bus_voltage_v.toFixed(1)}V ({instruments.ammeter_a >= 0 ? "+" : ""}
            {instruments.ammeter_a.toFixed(0)}A)
          </strong>
        </div>
        <div className="metric-box">
          <label>VAC / RAD</label>
          <strong>
            {instruments.vacuum_inhg.toFixed(1)}" /{" "}
            {instruments.radar_alt_valid ? `${Math.round(instruments.radar_alt_agl_ft)}ft` : "—"}
          </strong>
        </div>
        {/* Mini ILS/RNAV/VOR CDI crosshair */}
        <div className="metric-box cdi-box">
          <label>{cdiLabel}</label>
          <svg viewBox="0 0 80 42" className="cdi-svg">
            <rect x="2" y="2" width="76" height="38" rx="4" fill="#0b1120" stroke="#334155" />
            <circle cx="40" cy="21" r="3" fill="none" stroke="#64748b" />
            <line
              x1={40 + locPx}
              y1="4"
              x2={40 + locPx}
              y2="38"
              stroke={hasLateral ? cdiStroke : "#475569"}
              strokeWidth="2"
            />
            <line
              x1="6"
              y1={21 + gsPx}
              x2="74"
              y2={21 + gsPx}
              stroke={hasVertical ? "#f59e0b" : "#334155"}
              strokeWidth="2"
            />
          </svg>
        </div>
      </div>
    </div>
  );
}
