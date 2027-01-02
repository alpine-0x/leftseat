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
  {
    type: "block_static",
    label: "Block Static Port",
    hint: "Freezes static pressure; Voter detects GPS/baro divergence & switches to WAAS GPS alt",
    isActive: (f) => f.static_port_blocked,
  },
  {
    type: "fail_oil_pump",
    label: "Fail Oil Pump",
    hint: "Drops oil pressure < 25 psi; LeftSeat executes precautionary diversion before seizure",
    isActive: (f) => f.oil_pump_failed,
    danger: true,
  },
  {
    type: "jam_flaps",
    label: "Jam Flaps",
    hint: "Trips flap motor breaker; adapts no-flap final (+7 kt) or enforces Vfe <= 85 KIAS",
    isActive: (f) => f.flaps_inoperable,
  },
  {
    type: "microburst",
    label: "Trigger Microburst",
    hint: "Spawns 1,050 fpm downdraft & tailwind shear; triggers WIND_SHEAR_ESCAPE go-around",
    isActive: (f) => f.microburst_active,
    danger: true,
  },
  {
    type: "crosswind_gale",
    label: "22 kt Crosswind Gale",
    hint: "Sets 22 kt beam crosswind exceeding C172P limit; triggers wind-diversion go-around",
    isActive: (f) => f.crosswind_gale,
  },
  {
    type: "fail_gps",
    label: "Fail WAAS GPS",
    hint: "Kills GPS satellite receiver; Estimator falls back to raw VHF VOR/DME radio navigation",
    isActive: (f) => f.gps_failed,
    danger: true,
  },
  {
    type: "degrade_waas",
    label: "Degrade WAAS LPV",
    hint: "Drops WAAS vertical integrity; RNAV approach dynamically downgrades from LPV to LNAV MDA",
    isActive: (f) => f.waas_lpv_degraded,
  },
  {
    type: "deny_bravo",
    label: "Deny Class B",
    hint: "Forces NorCal Approach to deny KSFO Class B transition; triggers live 3D A* shelf reroute",
    isActive: (f) => f.deny_bravo_active,
  },
  {
    type: "airframe_ice",
    label: "Structural Wing Ice",
    hint: "Spawns supercooled freezing cloud & wing rime accretion; zero-cheat detector caps flaps <= 10 deg & descends to warm air",
    isActive: (f) => f.airframe_ice_active,
    danger: true,
  },
  {
    type: "fuel_leak_left",
    label: "Left Fuel Leak",
    hint: "Opens 18 GPH left wing tank leak; FuelBalanceSupervisor manages tank selector & imbalance",
    isActive: (f) => f.fuel_leak_active,
    danger: true,
  },
  {
    type: "wet_runway",
    label: "Wet Slick Runway",
    hint: "Reduces runway tire friction (μ=0.42); enables progressive slip-guarded wet rollout braking",
    isActive: (f) => f.wet_runway_active,
  },
  {
    type: "enroute_traffic_conflict",
    label: "Converging Traffic",
    hint: "Spawns a non-cooperative intruder 2.8 nm ahead on a collision course; triggers FAR 91.113 3D CPA right-hand avoidance",
    isActive: (f) => f.enroute_traffic_conflict,
    danger: true,
  },
  {
    type: "atc_radar_vector",
    label: "TRACON Radar Vector",
    hint: "Issues an MVA-safe 35° traffic-sequencing TRACON heading & altitude vector (auto-resumes own nav after 45 s)",
    isActive: (f) => f.atc_radar_vector_active,
  },
  {
    type: "ground_taxi_conflict",
    label: "Taxiway Conflict",
    hint: "Spawns opposing surface traffic on Taxiway Alpha; triggers zero-cheat progressive braking yield & dynamic Delta reroute",
    isActive: (f) => f.ground_taxi_conflict,
  },
  {
    type: "fault_fcc_lane_a",
    label: "Fault FCC Lane A",
    hint: "Injects DAL-A FCC Lane-A hardover/freeze; MVS isolates Lane A within <=0.25s -> DEGRADED DUPLEX",
    isActive: (f) => Boolean(f.fault_fcc_lane_a),
    danger: true,
  },
  {
    type: "fault_fcc_lane_b",
    label: "Fault FCC Lane B",
    hint: "Injects DAL-A FCC Lane-B fault; combined with Lane A trips MON SIMPLEX_SAFE_ENVELOPE",
    isActive: (f) => Boolean(f.fault_fcc_lane_b),
    danger: true,
  },
  {
    type: "fault_fcc_lane_c",
    label: "Fault FCC Lane C",
    hint: "Injects DAL-A FCC Lane-C polarity/drift fault; MVS isolates faulted channel",
    isActive: (f) => Boolean(f.fault_fcc_lane_c),
    danger: true,
  },
  {
    type: "thunderstorm_cell",
    label: "54 dBZ Thunderstorm",
    hint: "Spawns an advecting 54 dBZ convective storm cell with hail, lightning & outflow; triggers 4D FIS-B NEXRAD reroute & Va mode",
    isActive: (f) => Boolean(f.thunderstorm_cell_active),
    danger: true,
  },
  {
    type: "freezing_rain",
    label: "Freezing Rain (FZRA)",
    hint: "Creates warm-nose inversion aloft (+4°C over -4°C) & 2.6x clear glaze icing; DAL-A FCC locks flaps <=10° & escapes",
    isActive: (f) => Boolean(f.freezing_rain_active),
    danger: true,
  },
  {
    type: "blizzard_snow_runway",
    label: "Blizzard & Snow RCC 3",
    hint: "Rolls in sub-zero snowstorm & RCC 3 compacted-snow runway (μ=0.28); activates AIM 7-3-1 cold-alt & TALPA anti-skid",
    isActive: (f) => Boolean(f.blizzard_snow_active),
  },
  {
    type: "extreme_heatwave",
    label: "+44°C Extreme Heatwave",
    hint: "Raises OAT to +44°C (111°F) with PBL thermal plumes & high DA; ThermalManagementSupervisor guards 500°F CHT redline",
    isActive: (f) => Boolean(f.extreme_heatwave_active),
  },
  {
    type: "arctic_deep_freeze",
    label: "-20°C Arctic Freeze",
    hint: "Drops OAT to -20°C with RCC 1 glare ice, cold-soaked battery sag, 6-stroke prime & 1000 RPM cold-oil warmup hold",
    isActive: (f) => Boolean(f.arctic_deep_freeze_active),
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
