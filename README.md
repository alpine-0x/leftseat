# LeftSeat — Formally Verified C11/C++20 Autonomous Cessna 172P

[![LeftSeat CI](https://github.com/alpine-0x/leftseat/actions/workflows/ci.yml/badge.svg)](https://github.com/alpine-0x/leftseat/actions/workflows/ci.yml)
[![3D Cockpit & Replay Showcase](https://github.com/alpine-0x/leftseat/actions/workflows/pages.yml/badge.svg)](https://alpine-0x.github.io/leftseat/)
![C11 DAL-A + C++20](https://img.shields.io/badge/core-C11%20DAL--A%20%2B%20C%2B%2B20-0f172a)
![Formal: CBMC 6.6 + Z3 4.13](https://img.shields.io/badge/formal-CBMC%206.6%20%2B%20Z3%204.13-2563eb)
![Emscripten WASM](https://img.shields.io/badge/wasm-Emscripten%20ES6%20Worker-654ff0)
![License: MIT](https://img.shields.io/badge/license-MIT-22c55e)

**LeftSeat** is a pure **C11 + C++20 + WebAssembly** flight simulation and autonomous pilot-in-command stack for a study-level **1982 Cessna 172P Skyhawk (Lycoming O-320-D2J, 160 BHP)** powered by **JSBSim v1.3.3**—with **zero Python runtime dependencies**.

LeftSeat executes full ramp-to-ramp flights from a cold-and-dark parking spot through priming, startup, 1700 RPM run-up diagnostics, A* ground taxi, TRACON/Tower/CTAF radio coordination, takeoff, Peak-EGT cruise leaning, crosswind de-crab flare landing, and shutdown, while running a **formally verified Pure C11 DAL-A Triplex Flight Control Computer (FCC)** and **ARINC-429 Triplex ADAHRS Voter** behind a compile- and link-time **Zero-Cheat Hardware Boundary**.

> **[Launch Live WASM Cockpit & 3D Replay Showcase on GitHub Pages →](https://alpine-0x.github.io/leftseat/)**
> Run the full **120 Hz JSBSim + C11 DAL-A Triplex FCC** simulator live in your browser via an Emscripten Web Worker (`LIVE (WASM)`), or scrub all **36 binary `LSRB` v5 `.flightreplay.bin.gz` checkride recordings** (`3D REPLAYS`) at 60/120 FPS.

---

## Architecture & Zero-Cheat Hardware Boundary

Both `leftseat_fcc_dal_a` (Pure C11) and `leftseat_pilot` (C++20) have zero include paths or linker visibility into `leftseat_sim` or `libJSBSim`. All perception arrives strictly via `TriplexAdahrsBus_t` / `AvionicsSensorBus` (ARINC-429 `SSM` labels, pitot/static lag, vacuum spin-up/tumble, ANDS/UNOS compass errors, WAAS GPS, ILS/VOR), and all commands pass unconditionally through `fcc_actuators.c` interlocks before reaching `CockpitActuatorBus_t`. This boundary is enforced at compile/link time and verified by `test_zero_cheat_boundary` (`nm -u`) and `test_zero_heap_dal_a` (`--wrap=malloc`).

```mermaid
flowchart TB
    subgraph SIM["Truth Simulation Core (C++20 + JSBSim v1.3.3 @ 120 Hz)"]
        JSB["libJSBSim v1.3.3 Static Core (c172p Aero & Gear)"]
        SYS["C172P Subsystems (O-320, 28V Bus, Fuel, Carb Ice, Mags)"]
        INST["Sensor Physics (Pitot-Static, Vacuum Gyros, GPS, RadAlt, ILS)"]
        CHART["leftseat_chart (25 NorCal Airports, norcal_srtm.bin, OBBs, Airspace, TRACON)"]
        EXAM["Independent FAA Checkride & POH Examiner"]
    end

    subgraph BUS["leftseat_bus (Pure C11 Zero-Heap Hardware Boundary)"]
        ADAHRS["TriplexAdahrsBus_t (ARINC-429 SSM + Discrete Flags)"]
        ACT["CockpitActuatorBus_t (Surfaces, Throttle, Mixture, Switches)"]
        FAULT["FccFaultInjectionBus_t (Isolated Lane/ADAHRS Fault Injection)"]
    end

    subgraph DAL["leftseat_fcc_dal_a (Pure C11 NASA/JPL Power-of-10 @ 60 Hz)"]
        VOTER["Triplex ADAHRS Voter (0-Tick NaN/SSM Isolation + Hysteresis)"]
        LANES["3 Dissimilar Lanes: LANE_A (TECS+L1), LANE_B (PI/PD), LANE_C (Rate Cascade)"]
        MVS["Mid-Value Selector (0.25s Comparator -> Duplex -> MON Simplex)"]
        INTERLOCK["Unconditional Interlocks (qbar Rate, [-1.2G,+3.5G], Vfe, Crank Lockout, ESP)"]
    end

    subgraph PILOT["leftseat_pilot (C++20 @ 60 Hz, Zero JSBSim Visibility)"]
        EST["Sensor Estimator & Fault Cross-Check"]
        PLAN["3D A* Route, Weather Diversion & 36-Azimuth Glide/EFATO Solver"]
        EXEC["POH Behavior-Tree Executive & Garmin GFC-500 Mode Logic"]
    end

    subgraph APP["Binary Apps & Zero-GC 3D Cockpit Console"]
        SRV["leftseat_server (POSIX poll HTTP/1.1 + Binary WS /ws/telemetry)"]
        WASM["leftseat_wasm (Emscripten ES6 Worker, Embedded Assets)"]
        EXP["leftseat_export (MT LSRB v5 .flightreplay.bin.gz + manifest.bin)"]
        WEB["web/ (React + Three.js Instanced/Ref-Driven 3D + rAF SVG Six-Pack)"]
    end

    CHART --> JSB & SYS & INST & PLAN
    JSB & SYS --> INST --> ADAHRS
    JSB & SYS --> EXAM
    ADAHRS --> VOTER & EST
    EST & PLAN --> EXEC --> LANES
    FAULT --> VOTER & LANES
    VOTER --> LANES --> MVS --> INTERLOCK --> ACT
    ACT --> SYS & JSB
    SIM <-->|"LSRB v5 / LSFB 544B + LSCB 64B"| SRV & WASM & EXP
    SRV & WASM & EXP <-->|"DataView Zero-GC Store"| WEB
```

---

## Key Subsystems

- **Pure C11 DAL-A Triplex FCC (`cpp/src/fcc/`, `cpp/src/bus/`):** Compiled with `-std=c11 -Wall -Wextra -Werror -Wconversion -Wdouble-promotion -fno-fast-math`, zero heap allocation, zero recursion, bounded loops, and explicit `isfinite()` barriers:
  - **Triplex ADAHRS Voter (`adahrs_voter.c`):** ARINC-429 `SSM` (`NO`/`NCD`/`FT`/`FW`) + 0-tick non-finite isolation + 0.25 s (`15` ticks) miscompare latching with hysteresis.
  - **3 Dissimilar Control Lanes (`fcc_lanes.c`):** `LANE_A` (TECS + L1 nonlinear guidance), `LANE_B` (decoupled state-feedback PI/PD), `LANE_C` (inner-outer attitude/rate cascade).
  - **MVS & `MON` Simplex (`fcc_mvs_simplex.c`):** Component-wise median selection with 0-tick NaN isolation, 0.25 s duplex failover, and `MON` `SIMPLEX_SAFE_ENVELOPE` wings-level / `1.3 * Vs` safe recovery on dual-lane fault.
  - **Unconditional Actuator Interlocks (`fcc_actuators.c`):** Executes on both `AUTONOMOUS` and `MANUAL` paths—dynamic-pressure (`qbar`) servo rate scaling, `[-1.2G, +3.5G]` load-factor clamp, `Vfe` flap overspeed lockout (`85`/`110 KIAS`), starter-crank `avionics_master` lockout, and toggleable manual-mode Garmin `ESP`.
- **Formal Verification & Safety Suite (`formal/`, `cpp/tests/fcc_safety/`):**
  - **7 CBMC 6.6.0 Harnesses (+7 Vacuity Checks)** directly over production C11 DAL-A sources (`proof_fcc_end_to_end`, `proof_actuator_interlocks`, `proof_fcc_lanes_safety`, `proof_mvs_single_fault`, `proof_simplex_dual_fault`, `proof_adahrs_nan_freedom`, `proof_bus_protocol_safety`).
  - **9 Z3 4.13.3 Unbounded SMT Theorems (`verify_z3_theorems.cpp`):** voter hysteresis, TECS priority dominance, `QF_NRA` EFATO impossible-turn energy, FAR 91.113 partition completeness, triplex fault-masking, IEEE-754 `QF_FP` NaN-freedom, MVS/MON liveness, 120 Hz load-factor bound, and **Theorem 9 All-Weather Envelope Soundness** ($V_A(w)$ turbulence cap, `+8 kt` icing stall margin, and `<= 10°` tailplane-ice flap lockout).
  - **Runtime & Sanitizer Gates:** `--wrap=malloc` zero-heap trap (`test_zero_heap_dal_a`), `nm -u` symbol boundary check (`test_zero_cheat_boundary`), Clang 19 MC/DC (`>=95%` DAL-A), GCC `.su <= 4096 B` stack audit, and full `ASan`/`UBSan`/`float-divide-by-zero` CTest coverage.
- **C++20 NorCal World, All-Weather Physics & Study Simulation (`cpp/src/chart/`, `cpp/src/sim/`, `cpp/src/pilot/`):**
  - **25 NorCal Airports (`data/airports/*.json`):** Full runway/taxiway graphs (`KPAO`, `KSJC`, `KHAF`, `KLVK`, `KMRY`, `KSQL`, `KTVL`, `KTRK`, `KCCR`, `KOAK`, `KSFO`, `KRNO`, `O22`, etc.), `norcal_srtm.bin` (`NSRM` terrain + water mask), 16 surveyed emergency fields, 36-azimuth raycast glide ring, OBB skylines/bridges/masts, Class B/C/Restricted airspace, 25 RNAV + 8 VOR/DME procedures, and 8 TRACON sectors.
  - **120 Hz JSBSim v1.3.3 + All-Weather Subsystems:** Spatio-temporal advecting `WeatherCell`s (`54 dBZ` thunderstorm squall lines, hail, lightning, outflow shear), `VerticalAtmosphereProfile` (`FZRA` warm-nose melting inversions, LLWS, `+44 °C` PBL thermal plumes), FAA TALPA/RCAM `RCC 6..0` runway contamination (`DRY`..`WET_ICE`) with Horne dynamic tire hydroplaning ($V_p = 9\sqrt{p_{\text{tire}}}$), heavy-rain water-film aero penalty, `-20 °C` cold-soaked 28V battery & Vernatherm cold-oil warmup hold, `+44 °C` CHT/Oil cooling climb, asymmetric probe icing, 10s FIS-B NEXRAD + enhanced FIS-B METAR, and zero-cheat 4D NEXRAD A* storm avoidance + AIM 7-3-1 cold-temperature altitude compensation + closed-loop TALPA anti-skid braking.
- **All-Binary `LSRB` v5 Protocol & Dual Live Runtimes (`cpp/apps/`):**
  - Fixed-stride little-endian `LSFB` (544 B header including 32 B weather/surface block + sequence-gated TLV tail with 64 B `LsfbCloudEntry_t`), `LSWB` world payload, `LSRB` v5 `.flightreplay.bin.gz` + `LSMN` `manifest.bin`, and `LSCB` (64 B client command).
  - **`leftseat_server`:** Non-blocking POSIX `poll` HTTP/1.1 + binary WebSocket server serving `web/dist/`, `/api/world.bin`, `/api/scenarios.bin`, `/replays/*`, and `/ws/telemetry`.
  - **`leftseat_wasm`:** Emscripten ES6 Web Worker (`web/public/wasm/leftseat_wasm.{js,wasm}`) with embedded aircraft XMLs, `norcal_srtm.bin`, emergency fields, and all 25 airports—supporting all **48 live scenarios** and **29 Chaos triggers** (including `thunderstorm_cell`, `freezing_rain`, `blizzard_snow_runway`, `extreme_heatwave`, `arctic_deep_freeze`) with zero backend.
  - **`leftseat_export` & `leftseat_import_apt`:** Multi-threaded replay exporter (all **36 curated checkride replays** with `--verify`) and X-Plane `apt.dat` / `earth_nav.dat` importer.
- **Zero-GC 60/120 FPS Cockpit Console (`web/`):**
  - `DataView`-backed `telemetryStore.ts` ring buffers, ref-driven Three.js `useFrame` updates, zero-GC camera-wrapped 1,200-streak 3D precipitation volume (rain/snow/FZRA/hail) + cumulonimbus lightning illumination + contaminated runway tinting, batched `AirportsLayer` (`~5` draw calls), memoized `SixPackPanel` SVG faces with `requestAnimationFrame` needle refs and magenta Flight-Director V-bars, `GfcScoreboard.tsx`, `SwitchPanel.tsx`, `MindViewPanel.tsx`, `ChaosPanel.tsx`, and `TopBar.tsx`.

---

## Curated 3D Showcase Replays (`36` Verified `LSRB` v5 Archives)

Generated and verified with **0 violations** and checkride score `>= 95/100` by `leftseat_export --verify`:

- **Phase 1–11 Parity (`27`):** `nominal_kpao_khaf_xc`, `efato_kpao_save`, `imc_vacuum_out_ksjc_ils`, `carb_ice_fouled_mag_runbook`, `dead_stick_ksjc_runway`, `pacific_water_ditching`, `triple_fault_kmry_ils`, `double_diversion_fog_klvk`, `static_port_blocked_recovery`, `inoperable_flaps_kpao`, `microburst_windshear_escape`, `gust_go_around_wind_diversion`, `deep_stall_and_inverted_recovery`, `extreme_crosswind_15kt_kpao`, `oil_loss_to_dead_stick_save`, `sierra_crossing_kpvf_to_ktvl`, `tahoe_alpine_water_ditching`, `echo_summit_pass_right_teardrop`, `ktvl_rnav_lpv_to_lnav_downgrade`, `kccr_gps_denied_vor_dme_19r`, `khaf_rnav_missed_approach_hold`, `sierra_lee_wave_and_ridge_lift`, `freezing_imc_structural_icing_escape`, `o22_columbia_soft_field_turf`, `tracon_multi_sector_vectors_ksjc_ils`, `far91113_enroute_cpa_collision_avoidance`, `ground_taxi_clearance_and_traffic_yield`
- **Phase 12 Triplex FCC / ADAHRS (`3`):** `triplex_fcc_lane_a_fault_failover` (0.25s `TRIPLEX -> DUPLEX`), `triplex_fcc_dual_fault_simplex_mon` (dual-lane fault -> `MON` Simplex safe recovery), `triplex_adahrs_ssm_voter_recovery` (ADAHRS-1 `SSM=FT` + ADAHRS-2 `NaN` 0-tick isolation)
- **Phase 13 All-Weather Modeling & Stress (`6`):** `squall_line_nexrad_reroute_xc` (moving 54 dBZ squall line + 4D FIS-B NEXRAD A* reroute & $V_A$ mode), `freezing_rain_inversion_clear_ice_escape` (+3.9 °C warm-nose FZRA inversion + DAL-A `<= 10°` flap lockout & warm-valley escape), `tahoe_blizzard_compacted_snow_rnav` (-14 °C KTVL RNAV 18 + AIM 7-3-1 cold-temp compensation + RCC 3 anti-skid), `arctic_cold_soak_gate_to_gate_ktrk` (-20 °C cold-and-dark battery sag, 6-stroke prime & 1000 RPM cold-oil warmup hold), `valley_extreme_heatwave_high_da_climb` (+44 °C DA > 8,800 ft PBL thermals & CHT/Oil cooling climb), `heavy_rain_hydroplaning_short_field_kpao` (29 mm/hr downpour + RCC 2 Horne hydroplaning short-field)

---

## Quickstart

> **Android Terminal / Linux VM Cache Note:** When working in `/storage/emulated/10`, redirect CMake build trees and caches onto local VM `ext4` storage under `$HOME/.cache/projects/...` for fast builds (`cmake/Dependencies.cmake` also auto-detects cached JSBSim/nlohmann_json under `$HOME/.cache/projects/leftseat-4d5ba97d/deps/`).

### 1. Build & Run Formal Proofs, Sanitizers & Checkrides (Native C11/C++20)

Dependencies on Ubuntu 24.04+: `cmake`, `ninja-build`, `cbmc`, `z3`, `libz3-dev`, `zlib1g-dev`.

```bash
# Release build + all 32 CTest gates (7 CBMC proofs + 7 vacuity, Z3 theorems, traceability, zero-heap, boundary, 9 unit/fuzz, 5 checkrides)
cmake -S . -B "$HOME/.cache/projects/leftseat-4d5ba97d/build-release" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$HOME/.cache/projects/leftseat-4d5ba97d/build-release" --parallel
ctest --test-dir "$HOME/.cache/projects/leftseat-4d5ba97d/build-release" --output-on-failure

# ASan + UBSan build & sanitizer CTest gate
cmake -S . -B "$HOME/.cache/projects/leftseat-4d5ba97d/build-asan" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo \
  -DCMAKE_C_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer"
cmake --build "$HOME/.cache/projects/leftseat-4d5ba97d/build-asan" --parallel
ctest --test-dir "$HOME/.cache/projects/leftseat-4d5ba97d/build-asan" --output-on-failure \
  -R "test_zero_|verify_z3_theorems|test_chart_world|test_sim_physics|test_triplex_fcc_dal_a|test_lsrb_binary_protocol"
```

### 2. Export & Verify All 36 `LSRB` v5 Flight Replays

```bash
"$HOME/.cache/projects/leftseat-4d5ba97d/build-release/cpp/apps/leftseat_export" \
  --output-dir web/public/replays --verify
```

### 3. Build Emscripten WASM Worker & 3D Web Console

```bash
# Build web/public/wasm/leftseat_wasm.{js,wasm} (Emscripten 3.1.69+)
emcmake cmake -S . -B "$HOME/.cache/projects/leftseat-4d5ba97d/build-wasm" -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build "$HOME/.cache/projects/leftseat-4d5ba97d/build-wasm" --target leftseat_wasm --parallel

# Test & build web console (use --cache "$HOME/.cache/npm" on shared storage if desired)
cd web
npm ci
npm test
npm run build         # Full bundle (LIVE WASM + LIVE SERVER + 3D REPLAYS)
npm run build:pages   # Static GitHub Pages bundle (LIVE WASM + 3D REPLAYS)
```

### 4. Launch Native Live Server + Web Console

```bash
# Serve built web/dist, binary WebSocket (/ws/telemetry), and /replays/
"$HOME/.cache/projects/leftseat-4d5ba97d/build-release/cpp/apps/leftseat_server" \
  --host 0.0.0.0 --port 8000 --web-dir web/dist --replays-dir web/public/replays

# Or run Vite dev server (proxies /api & /ws to 127.0.0.1:8000)
cd web && npm run dev
```

### 5. Import New Airports from X-Plane `apt.dat` / `earth_nav.dat`

```bash
"$HOME/.cache/projects/leftseat-4d5ba97d/build-release/cpp/apps/leftseat_import_apt" \
  --apt-dat /path/to/apt.dat --nav-dat /path/to/earth_nav.dat --icao KSQL --output data/airports/KSQL.json
```

---

## Repository Structure

```text
leftseat/
├── .github/workflows/
│   ├── ci.yml                     # Release + ASan/UBSan + CBMC + Z3 + WASM + Vitest + Vite builds
│   └── pages.yml                  # Exports 36 LSRB v5 replays + builds WASM + deploys GitHub Pages
├── CMakeLists.txt & cmake/        # Partitioned C11/C++20 build, strict DAL-A flags & JSBSim v1.3.3 setup
├── cpp/
│   ├── include/leftseat/          # Public headers: bus/, fcc/, chart/, sim/, pilot/
│   ├── src/
│   │   ├── bus/                   # Pure C11 ARINC-429, LSRB/LSFB/LSCB & fault bus helpers
│   │   ├── fcc/                   # Pure C11 DAL-A ADAHRS voter, 3 lanes, MVS/MON simplex & interlocks
│   │   ├── chart/                 # C++20 NorCal world, SRTM binary terrain, A*, TRACON & LSRB codec
│   │   ├── sim/                   # C++20 120 Hz JSBSim bridge, O-320, 28V bus, ATC, examiner, 48 scenarios
│   │   └── pilot/                 # C++20 zero-cheat estimator, planner, GNC & BT executive
│   ├── apps/
│   │   ├── server/                # Native POSIX HTTP/1.1 + binary WebSocket server (leftseat_server)
│   │   ├── export/                # Multi-threaded LSRB v5 replay exporter & verifier (leftseat_export)
│   │   ├── import_apt/            # X-Plane apt.dat/nav.dat importer & validator (leftseat_import_apt)
│   │   └── wasm/                  # Emscripten ES6 worker entrypoint (leftseat_wasm)
│   └── tests/
│       ├── fcc_safety/            # test_zero_heap_dal_a (--wrap=malloc) & test_zero_cheat_boundary
│       ├── unit/                  # chart/world, sim/physics, triplex FCC DAL-A, LSRB binary protocol
│       └── checkrides/            # Phase 1–13 headless checkride parity & all-weather stress suites
├── formal/
│   ├── cbmc/                      # 7 CBMC 6.6.0 harnesses (+7 vacuity checks) over DAL-A C11 sources
│   └── z3/                        # 9 unbounded Z3 4.13.3 SMT theorems (verify_z3_theorems.cpp)
├── data/
│   ├── aircraft/                  # Patched c172p.xml, eng_io320.xml, prop_75in2f.xml
│   ├── airports/                  # 25 validated NorCal airport graphs (*.json)
│   └── terrain/                   # norcal_srtm.bin (NSRM binary DEM + water mask) & emergency_fields.json
└── web/
    ├── public/replays/            # 36 LSRB v5 .flightreplay.bin.gz archives + manifest.bin
    ├── public/wasm/               # Embedded Emscripten worker artifacts (leftseat_wasm.{js,wasm})
    └── src/                       # Zero-GC DataView store, Three.js scene, rAF SVG gauges & Vitest specs
```

---

## License

Released under the [MIT License](LICENSE).
