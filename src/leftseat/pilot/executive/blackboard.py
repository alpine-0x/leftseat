"""Pilot Executive Blackboard — strictly bounded to AvionicsSensorBus & CockpitActuatorBus."""

from __future__ import annotations

from dataclasses import dataclass, field

from leftseat.core.bus import AvionicsSensorBus, CockpitActuatorBus


@dataclass(slots=True)
class PilotBlackboard:
    """Shared state for Behavior-Tree nodes inside `pilot/executive/`.

    ZERO-CHEAT INVARIANT: Only reads `AvionicsSensorBus` and writes `CockpitActuatorBus`.
    """

    sensors: AvionicsSensorBus = field(default_factory=AvionicsSensorBus)
    actuators: CockpitActuatorBus = field(default_factory=CockpitActuatorBus.cold_and_dark)
    dt: float = 1.0 / 60.0

    # Executive phase & telemetry
    phase: str = "ColdAndDark"
    active_checklist: str = "ColdAndDarkStartup"
    outcome: str = "IN_PROGRESS"
    abort_reason: str | None = None
    events: list[str] = field(default_factory=list)

    # Mission directive for Phase 1 ground operations
    shutdown_after_runup: bool = False

    # Startup diagnostics
    start_attempts: int = 0
    priming_strokes_done: int = 0
    flooded_recovery_used: bool = False
    oil_pressure_ok: bool = False

    # Run-up diagnostics (measured purely from cockpit gauges)
    baseline_runup_rpm: float = 0.0
    carb_heat_pre_rpm: float = 0.0
    carb_heat_min_rpm: float = 0.0
    carb_heat_post_rpm: float = 0.0
    carb_ice_detected: bool = False
    left_mag_drop_rpm: float = 0.0
    right_mag_drop_rpm: float = 0.0
    left_mag_dead_detected: bool = False
    right_mag_dead_detected: bool = False
    engine_stall_detected: bool = False
    burnoff_attempts: int = 0
    runup_passed: bool = False
    idle_check_rpm: float = 0.0

    # Phase 2 Flight mission state & diagnostics (zero-cheat)
    runway_end_id: str = "31"
    parking_node_id: str = "PARK_1"
    pattern_alt_msl_ft: float = 1004.0
    cruise_ias_kt: float = 90.0
    go_around_count: int = 0
    max_go_arounds: int = 2
    last_go_around_reason: str | None = None
    active_taxi_route: list[str] = field(default_factory=list)
    selected_exit_node: str | None = None
    flight_completed: bool = False

    # Phase 3 Cross-Country, Mixture Leaning & ATC state (zero-cheat)
    departure_icao: str = "KPAO"
    destination_icao: str = "KPAO"
    destination_runway_id: str = "31"
    is_cross_country: bool = False
    cruise_alt_msl_ft: float = 1004.0
    takeoff_mixture: float = 1.0
    cruise_mixture_leaned: bool = False
    takeoff_mixture_leaned: bool = False
    atc_hold_short_waited: bool = False
    pattern_downwind_extended: bool = False
    active_waypoint: str = ""

    def log_event(self, event: str) -> None:
        if not self.events or self.events[-1] != event:
            self.events.append(event)
