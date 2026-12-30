# LeftSeat — Autonomous Ramp-to-Ramp Cessna 172P

[![Checkride CI](https://github.com/alpine-0x/leftseat/actions/workflows/ci.yml/badge.svg)](https://github.com/alpine-0x/leftseat/actions/workflows/ci.yml)
[![3D Replay Showcase](https://github.com/alpine-0x/leftseat/actions/workflows/pages.yml/badge.svg)](https://alpine-0x.github.io/leftseat/)
![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776ab)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

**LeftSeat** is an open-source, standalone simulation of a study-level **1982 Cessna 172P Skyhawk (Lycoming O-320-D2J, 160 BHP)** paired with a full-authority, ramp-to-ramp autonomous pilot-in-command stack. LeftSeat executes complete flights from a **cold-and-dark parking spot** through priming, startup, 1700 RPM run-up diagnostics, A* ground taxi, ATC/CTAF radio coordination, takeoff, cross-country navigation with Peak-EGT leaning, crosswind de-crab flare landing, taxi-to-ramp, and shutdown—while surviving the classic human-factor emergencies behind General Aviation accidents.

> **[Launch the Zero-Backend 3D Replay Showcase on GitHub Pages →](https://alpine-0x.github.io/leftseat/)**
> Scrub full 3D flights directly in your browser with animated C172P six-pack steam gauges, cockpit switches, live Behavior-Tree & Sensor-Voter introspection, ATC transcripts, and FAA Checkride Report Cards—recorded directly from our headless 120 Hz JSBSim CI suite.

---

## Curated 3D Flight Replay Showcase

All four curated `.flightreplay.json.gz` archives are generated headlessly by [`scripts/export_replays.py`](scripts/export_replays.py) and audited against the independent ground-truth **FAA Checkride Examiner**:

| Curated Showcase Flight | What It Demonstrates | Checkride Result | Direct Replay Link |
| :--- | :--- | :---: | :--- |
| **Nominal Cross-Country (`KPAO → KHAF`)** | Cold-and-dark startup, 1700 RPM run-up, Palo Alto Tower departure, Santa Cruz Mountain ridge crossing (`4,500 ft MSL`), Peak-EGT cruise leaning, Half Moon Bay CTAF + ADS-B pattern traffic, `98 fpm` touchdown (`0.8 m` centerline), taxi to ramp, shutdown | **PASS · 100/100** (0 violations) | [Watch in 3D →](https://alpine-0x.github.io/leftseat/?replay=nominal_kpao_khaf_xc) |
| **EFATO Impossible-Turn Save (`KPAO RWY 31`)** | Engine seizure at `350 ft AGL` in an `8 kt` gusting crosswind; 2 Hz glide-footprint solver rejects fatal `180°` turnback, holds `65 KIAS` best glide, attempts POH restart, completes off-field securing (`Mixture ICO / Fuel OFF / Mags OFF / Flaps 30° / Master OFF`), touches down safely with zero stall | **PASS · 99/100** (0 violations) | [Watch in 3D →](https://alpine-0x.github.io/leftseat/?replay=efato_kpao_save) |
| **IMC Vacuum-Out ILS Autoland (`KSJC 30L`)** | Failed engine dry vacuum pump in `400 ft` / `1.5 SM` IMC overcast; Attitude Indicator & DG tumble while the fault-isolating voter seamlessly switches to 28V electric Turn Coordinator partial-panel, captures `ISJC` localizer & `3.0°` glideslope, and lands `149 fpm` (`1.6 m` centerline) | **PASS · 99/100** (0 violations) | [Watch in 3D →](https://alpine-0x.github.io/leftseat/?replay=imc_vacuum_out_ksjc_ils) |
| **Carb-Ice & Fouled-Mag Run-Up Runbook (`KPAO`)** | Cold-and-dark departure with simultaneous `70%` carburetor venturi icing and `80%` lead-fouled right magneto; LeftSeat detects & melts carb ice, executes POH `2100 RPM` leaned peak-EGT spark-plug burnoff, passes magneto re-test, and completes the full pattern (`88 fpm`, `0.02 m` centerline) | **PASS · 100/100** (0 violations) | [Watch in 3D →](https://alpine-0x.github.io/leftseat/?replay=carb_ice_fouled_mag_runbook) |

---

## Core Architectural Invariant — Zero-Cheat Hardware Boundary

The autonomy stack (`src/leftseat/pilot/`) is **strictly prohibited** from importing `leftseat.sim`, `jsbsim`, or reading simulator ground truth (`SimTruthState`, `FaultConfig`, `EnvironmentState`)—enforced automatically in CI via AST inspection ([`tests/unit/test_architecture_boundary.py`](tests/unit/test_architecture_boundary.py)).

All perception flows exclusively through a realistic `AvionicsSensorBus` (subject to noise, pitot icing, Kollsman baro error, 6-second VSI lag, gyro spin-up/precession/tumble, and magnetic compass ANDS/UNOS errors), and all control flows back through a physical `CockpitActuatorBus`. Only the 3D renderer and the independent **FAA Checkride Examiner** read ground truth.

```mermaid
flowchart TB
    subgraph SIM["Simulation Core (Python @ 120 Hz)"]
        JSB["JSBSim 6-DOF Core (c172p Aero & Gear)"]
        SYS["C172P Study Subsystems (O-320, 28V Bus, Fuel, Carb Ice, Mags)"]
        INST["Instrument Physics (Pitot-Static, Vacuum Gyros, GPS, RadAlt, ILS)"]
        WORLD["NorCal World (7 apt.dat Graphs, SRTM Terrain, 3D Weather)"]
        TRAF["Rule-Based Ground/Tower/Approach/CTAF & ADS-B Traffic"]
        EXAM["Independent FAA Checkride & POH Examiner"]
    end

    subgraph BUS["Strict Zero-Cheat Hardware Boundary"]
        SBUS["AvionicsSensorBus (Noisy / Failable Telemetry + Radio)"]
        ABUS["CockpitActuatorBus (Yoke, Rudder, Brakes, Switches, Levers)"]
    end

    subgraph PILOT["LeftSeat Autonomy Stack (Python @ 60 Hz)"]
        EST["Sensor Fusion & Fault Voter (Pitot / Gyro Cross-Check)"]
        PLAN["Route A*, Weather Diversion & 2 Hz Glide/EFATO Solver"]
        EXEC["POH Behavior-Tree Executive (Normal & Emergency Checklists)"]
        GNC["60 Hz GNC Laws (Stanley Taxi, TECS, L1 Path, ILS, De-Crab Flare)"]
        RADIO["ATC Client + Optional Pluggable LLM Phraseology Adapter"]
    end

    subgraph WEB["3D Web Console & Static Replay Showcase (React + Three.js)"]
        VIEW3D["Three.js 3D NorCal World + Trajectory & Glide-Ring Ribbons"]
        PANEL["Animated SVG C172P Six-Pack Gauges & Switch/Lever Panel"]
        MIND["Mind View, Checkride Report Card, Chaos Panel & Timeline Scrubber"]
    end

    WORLD --> JSB & SYS & INST
    ABUS --> SYS & JSB
    SYS --> JSB & INST
    JSB --> INST & EXAM
    SYS --> EXAM
    INST & TRAF --> SBUS
    SBUS --> EST & RADIO
    EST & PLAN & RADIO --> EXEC
    EST & PLAN & EXEC --> GNC
    EXEC & GNC --> ABUS
    SIM <-->|"FastAPI WebSocket (30–60 Hz) / Manual Takeover"| WEB
    SIM -.->|"scripts/export_replays.py → .flightreplay.json.gz"| WEB
```

---

## System Overview

### 1. Study-Level C172P Physics & Subsystems (`src/leftseat/sim/`)
- **6-DOF Airframe (`jsbsim_bridge.py`):** 120 Hz JSBSim `c172p` rigid-body aerodynamics (stall hysteresis, P-factor, ground effect, flap pitching moments) and tricycle landing gear coupled to custom propulsion.
- **28V DC Electrical (`electrical.py`):** 24V lead-acid battery SOC & internal resistance voltage sag under `150–180 A` starter cranking, split Master (`BAT`/`ALT`), Avionics Master (with crank-violation audit), `60 A / 28.0 V` alternator with over-voltage relay and `LOW VOLTS` annunciator, pitot heater, lights, and electric flap jackscrew.
- **Lycoming O-320-D2J (`engine_o320.py`):** Dual `20.0 gal` wing tanks (`LEFT/RIGHT/BOTH/OFF` selector + low-fuel slip uncovering), cold/warm/flooded manual priming thermodynamics, carburetor venturi icing & carb-heat melt transients, dual magnetos (`OFF/R/L/BOTH/START`) with lead/carbon fouling & leaned peak-EGT burnoff, and coupled `Oil Pressure / Oil Temp / CHT / EGT` ODEs.
- **Zero-Cheat Instruments (`instruments.py`):** Pitot-static icing (freezes ram pressure -> altimeter effect), Kollsman baro altimeter, 6-second VSI lag, dry vacuum pump (`4.5–5.3 inHg`) gyro spin-up / DG precession / vacuum-failure tumble, 28V DC electric Turn Coordinator, magnetic compass ANDS/UNOS errors, and avionics-gated 10 Hz WAAS GPS, Radar Altimeter, VOR/ILS, ADS-B In, and FIS-B METAR.

### 2. Northern California World, Weather, ATC & Traffic (`data/`, `sim/world.py`, `sim/atc_traffic.py`)
- **7 Verified NorCal Airports:** `KPAO` (Palo Alto), `KSQL` (San Carlos), `KHAF` (Half Moon Bay — non-towered CTAF & coastal fog), `KSJC` (San Jose — parallel runways & ILS), `KLVK` (Livermore — inland crosswinds & ILS), `KMRY` (Monterey — coastal ILS), and `KTVL` (South Lake Tahoe — `6,268 ft MSL` high-density-altitude mountain ops).
- **Terrain & Emergency Fields:** Downsampled NorCal SRTM elevation grid (`36.4°N–39.2°N`, `123.0°W–119.8°W`) plus surveyed off-airport forced-landing fields.
- **3D Weather & Rule-Based ATC:** Spatial weather cells (wind/gusts/Dryden turbulence, ceilings, visibility, dewpoint/icing), Ground/Tower/Approach/CTAF state machines, kinematic ADS-B pattern traffic (hold-short waits, downwind spacing, runway-incursion go-arounds), and an optional async `LLMRadioAdapter` for natural-language phraseology without blocking the 60 Hz flight loop.

### 3. LeftSeat Autonomy Stack (`src/leftseat/pilot/`)
- **Fault-Isolating Sensor Voter (`estimator.py`):** Cross-validates pitot `IAS` against aerodynamic model $\hat{V}_{\text{aero}}$ and GPS-minus-wind (detecting `PITOT_BLOCKED`, auto-enabling Pitot Heat, and switching to synthetic IAS) and cross-checks vacuum AI/DG against the electric Turn Coordinator, magnetic compass, and GPS track (switching smoothly to partial-panel IMC control on `VACUUM_GYRO_FAILED`).
- **60 Hz Guidance & Control (`pilot/control/`):** A* taxiway routing + Stanley centerline steering/differential braking + POH crosswind taxi ailerons; takeoff roll + high-DA peak-RPM leaning; TECS longitudinal energy control with stall protection & engine-out best-glide priority; L1 lateral guidance & ILS localizer/glideslope capture; stabilized approach gate (`200 ft AGL` automatic go-around); and radar-altimeter exponential flare with rudder de-crab + upwind wing-low sideslip.
- **POH Behavior-Tree Executive & Emergency Solvers (`pilot/executive/`, `pilot/planner.py`):** Complete normal & emergency checklists (cold/warm/flooded start, `<30 s` low-oil-pressure abort, run-up carb-ice clearing & fouled-plug burnoff, `2 Hz` wind-adjusted reachable glide-footprint & EFATO impossible-turn solver, parallel engine-restart & dead-stick slip/flap energy management, alternator load-shedding, VFR-into-IMC ILS weather diversion, and manual unusual-attitude upset recovery).

### 4. Independent FAA Checkride & POH Examiner (`src/leftseat/sim/examiner.py`)
Audits every flight continuously on ground truth against C172P POH limits ($V_{ne} = 158\text{ KIAS}$, $V_{fe,10^\circ} = 110\text{ KIAS}$, $V_{fe,30^\circ} = 85\text{ KIAS}$, $[-1.52G, +3.8G]$, avionics off during crank, run-up verification, high-DA leaning) and FAA ACS precision tolerances (taxi centerline `< 1.5 m`, cruise altitude `±100 ft`, airspeed `±10 kt`, touchdown sink rate `< 250 fpm`, centerline `< 3.0 m`, crab `< 3.0°`).

### 5. Unified 3D Web Console & Static Replay Player (`web/`, `src/leftseat/server/app.py`)
- **Live Interactive Mode:** FastAPI `60 Hz` WebSocket server with `1×–20×` time-warp, one-click **Chaos Injector** (*Carb Ice*, *Block Pitot*, *Fail Vacuum*, *Fail Alternator*, *Kill Engine*, *200 ft Coastal Fog*, *Runway Incursion*), interactive cockpit switches, and keyboard/gamepad **Manual Takeover** with one-click *Engage LeftSeat* automatic unusual-attitude upset recovery.
- **Static GitHub Pages Replay Mode:** Zero-backend browser player loading compressed `.flightreplay.json.gz` recordings with `DecompressionStream('gzip')`, 60 FPS keyframe interpolation, timeline scrubbing, clickable narrative bookmarks, local `.flightreplay.json.gz` drag/file loading, and Chase / Cockpit / Orbit / Tower 3D cameras.

---

## Quickstart

### 1. Install & Run the Headless `pytest` Checkride Suite (100× Real-Time)

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"

# Verify Zero-Cheat Hardware Boundary + all unit & headless checkride suites
pytest tests/unit tests/checkrides
```

### 2. Launch the Live 3D Autonomy Console (FastAPI + React/Three.js)

```bash
# Terminal 1: Start the 60 Hz FastAPI telemetry & chaos server
uvicorn leftseat.server.app:app --host 0.0.0.0 --port 8000

# Terminal 2: Start the React + Three.js 3D console (proxies /api & /ws to :8000)
cd web
npm install
npm run dev
```

Open `http://localhost:5173` for Live Mode (or click **3D REPLAYS** in the top bar—or open `?mode=replay`—to scrub exported flights).
To serve the built frontend directly from FastAPI on port `8000`:

```bash
cd web && npm run build
cd .. && uvicorn leftseat.server.app:app --host 0.0.0.0 --port 8000
```

### 3. Generate Curated `.flightreplay.json.gz` Recordings

```bash
# Export all 4 curated showcase flights directly from the headless simulator
python scripts/export_replays.py --output-dir web/public/replays

# Or export a specific subset
python scripts/export_replays.py --scenarios efato_kpao_save imc_vacuum_out_ksjc_ils
```

### 4. Build Zero-Backend Static Replay Showcase (GitHub Pages)

```bash
cd web
npm test
npm run build:pages   # Builds web/dist with VITE_STATIC_REPLAY=true & bundled replays
npm run preview
```

### 5. Import New Airports from Open FAA / X-Plane `apt.dat`

```bash
python scripts/import_apt_dat.py --apt-dat /path/to/apt.dat --icao KSQL --output data/airports/KSQL.json
```

### 6. Optional Pluggable LLM ATC Phraseology Adapter

All ATC & radio logic runs 100% offline on structured `RadioMessage` packets. To optionally enhance radio transcripts with an OpenAI-compatible local or cloud LLM endpoint without ever blocking the 60 Hz loop, instantiate `LLMRadioAdapter` (see [`src/leftseat/pilot/radio.py`](src/leftseat/pilot/radio.py)) and pass it to `GateToGatePilot`.

---

## Repository Structure

```text
leftseat/
├── .github/workflows/
│   ├── ci.yml                     # Python 100x checkrides + Vitest + live & pages builds
│   └── pages.yml                  # Auto-exports .flightreplay.json.gz & deploys GitHub Pages
├── pyproject.toml                 # Python package & dependencies (JSBSim, NumPy, FastAPI)
├── scripts/
│   ├── import_apt_dat.py          # Open FAA / X-Plane apt.dat airport graph importer
│   └── export_replays.py          # Headless curated .flightreplay.json.gz exporter
├── data/
│   ├── airports/                  # 7 verified NorCal graphs (KPAO, KSQL, KHAF, KSJC, KLVK, KMRY, KTVL)
│   └── terrain/                   # Compact NorCal SRTM terrain grid & emergency landing fields
├── src/leftseat/
│   ├── core/                      # AvionicsSensorBus, CockpitActuatorBus, Telemetry, Replay schemas
│   ├── sim/                       # 120 Hz JSBSim bridge, O-320, 28V bus, instruments, world, ATC, examiner
│   ├── pilot/                     # Zero-cheat estimator, GNC controllers, BT executive, glide/EFATO planner, radio
│   └── server/                    # FastAPI 60 Hz WebSocket server, Chaos Injector & Manual Takeover arbitration
├── tests/
│   ├── unit/                      # Boundary AST check, subsystems, voter, GNC, server & replay unit tests
│   └── checkrides/                # 100x headless gate-to-gate, NorCal XC & GA Accident-Killer Monte Carlo suites
└── web/                           # React + TypeScript + Three.js 3D Console & Static Replay Showcase
    ├── public/replays/            # Curated .flightreplay.json.gz archives + manifest.json
    └── src/
        ├── scene3d/               # Three.js C172P, NorCal terrain, 7 airports, clouds, traffic, ribbons
        ├── cockpit/               # Animated SVG C172P six-pack gauges & switch/lever panel
        ├── console/               # Mind view, Checkride card, Chaos panel, ATC log, Replay timeline & brief
        ├── replay/                # Gzip/JSON archive decoder, 60 FPS keyframe interpolator & Vitest tests
        └── hooks/                 # Live WebSocket, Static Replay Player, keyboard/gamepad manual controls
```

---

## License

Released under the [MIT License](LICENSE).
