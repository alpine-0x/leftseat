import type { ActiveFaultsSnapshot, ChaosType } from "../types/telemetry";

interface ChaosPanelProps {
  activeFaults: ActiveFaultsSnapshot;
  onInjectChaos: (type: ChaosType) => void;
}

const CHAOS_BUTTONS: {
  type: ChaosType;
  label: string;
  hint: string;
  isActive: (f: ActiveFaultsSnapshot) => boolean;
  danger?: boolean;
}[] = [
  {
    type: "carb_ice",
    label: "Inject Carb Ice",
    hint: "Constricts venturi throat; LeftSeat detects RPM sag & applies Carb Heat",
    isActive: (f) => f.carb_ice,
  },
  {
    type: "block_pitot",
    label: "Block Pitot Tube",
    hint: "Freezes pitot ram pressure; Voter switches to synthetic V_aero + Pitot Heat ON",
    isActive: (f) => f.pitot_blocked,
  },
  {
    type: "fail_vacuum",
    label: "Fail Vacuum Pump",
    hint: "Tumbles AI & DG; LeftSeat switches to 28V Electric Turn Coordinator Partial-Panel",
    isActive: (f) => f.vacuum_pump_failed,
  },
  {
    type: "fail_alternator",
    label: "Fail Alternator",
    hint: "Triggers LOW VOLTS & battery drain; LeftSeat attempts reset & sheds non-essential loads",
    isActive: (f) => f.alternator_failed,
  },
  {
    type: "kill_engine",
    label: "Kill Engine Now",
    hint: "Seizes O-320 engine; triggers 2 Hz Glide-Footprint / EFATO solver & restart checklist",
    isActive: (f) => f.engine_seized,
    danger: true,
  },
  {
    type: "coastal_fog",
    label: "Roll In 200ft Coastal Fog",
    hint: "Drops destination to 200 ft / 0.5 SM IMC; triggers VFR-into-IMC diversion to KSJC ILS",
    isActive: (f) => f.coastal_fog,
  },
  {
    type: "runway_incursion",
    label: "Spawn Runway Incursion",
    hint: "Places intruder N911RW on active destination runway; forces ADS-B/ATC Go-Around",
    isActive: (f) => f.runway_incursion,
  },
];

export function ChaosPanel({ activeFaults, onInjectChaos }: ChaosPanelProps) {
  return (
    <div className="panel-card">
      <div className="panel-header">
        <span>CHAOS INJECTOR (LIVE FAULTS)</span>
        <button
          type="button"
          className="clear-faults-btn"
          onClick={() => onInjectChaos("clear_faults")}
        >
          RESET FAULTS
        </button>
      </div>
      <div className="chaos-grid">
        {CHAOS_BUTTONS.map((btn) => {
          const active = btn.isActive(activeFaults);
          return (
            <button
              type="button"
              key={btn.type}
              title={btn.hint}
              className={`chaos-btn ${btn.danger ? "chaos-danger" : ""} ${active ? "chaos-active" : ""}`}
              onClick={() => onInjectChaos(btn.type)}
            >
              <span>{btn.label}</span>
              {active && <span className="chaos-dot">LIVE</span>}
            </button>
          );
        })}
      </div>
    </div>
  );
}
