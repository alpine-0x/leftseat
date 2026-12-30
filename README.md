# LeftSeat

**LeftSeat** is an open-source, standalone simulation of a study-level **1982 Cessna 172P Skyhawk (Lycoming O-320-D2J, 160 BHP)** paired with a full-authority, gate-to-gate autonomous pilot-in-command stack.

## Core Architectural Invariant — Zero-Cheat Hardware Boundary

The autonomy stack (`src/leftseat/pilot/`) is strictly prohibited from importing or reading simulator ground truth (`SimTruthState`). All perception flows exclusively across `AvionicsSensorBus` (subject to instrument lag, noise, precession, icing, and hardware failures), and all control flows back across `CockpitActuatorBus`.

## Current Milestone: Phase 1

Phase 1 delivers the study-level C172P physics core, subsystems, Behavior-Tree executive, and headless ground-operations verification suite:

- **6-DOF Airframe & Gear (`sim/jsbsim_bridge.py`)**: 120 Hz JSBSim `c172p` aerodynamics & tricycle gear wrapper coupled to our custom propulsion model.
- **28V DC Electrical System (`sim/electrical.py`)**: 24V lead-acid battery SOC & starter voltage sag (`150–180 A` cranking), split Master (`BAT`/`ALT`), Avionics Master (with crank-violation audit), `60 A / 28.0 V` alternator with over-voltage relay and `LOW VOLTS` annunciator, pitot heater, lights, and electric flap jackscrew.
- **Study-Level Lycoming O-320-D2J (`sim/engine_o320.py`)**: Dual `20.0 gal` wing tanks with `LEFT/RIGHT/BOTH/OFF` selector and low-fuel slip uncovering, cold/warm/flooded manual priming thermodynamics, carburetor venturi icing & carb-heat melt transients, dual magnetos (`OFF/R/L/BOTH/START`) with lead/carbon spark plug fouling & leaned peak-EGT burnoff, and coupled `EGT / CHT / Oil Temp / Oil Pressure` ODEs.
- **Zero-Cheat Instruments (`sim/instruments.py`)**: Pitot-static icing & Kollsman baro altimeter, 6-second VSI lag, vacuum gyro spin-up / DG precession / vacuum-failure tumble, 28V electric Turn Coordinator, magnetic compass ANDS/UNOS errors, and avionics-gated 10 Hz WAAS GPS / Radar Altimeter / ILS / ADS-B / FIS-B.
- **POH Behavior-Tree Executive (`pilot/executive/`)**: Cold-and-dark startup, flooded-start recovery, low-oil-pressure auto-shutdown (`< 30 s`), 1700 RPM run-up diagnostics (carb-ice clearing, fouled-plug leaned burnoff vs. persistent magneto fault abort), and shutdown/secure checklists.

## Quickstart

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"
pytest
```
