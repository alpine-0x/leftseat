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

    # Phase 4 Emergency, Sensor-Fault, Glide & Diversion diagnostics (zero-cheat)
    pitot_fault_detected: bool = False
    vacuum_fault_detected: bool = False
    partial_panel_active: bool = False
    alternator_failed_detected: bool = False
    electrical_load_shed_active: bool = False
    inflight_carb_ice_detected: bool = False
    engine_failure_detected: bool = False
    engine_restart_attempted: bool = False
    engine_restarted: bool = False
    efato_triggered: bool = False
    efato_turnback_rejected: bool = False
    emergency_landing_site_id: str | None = None
    forward_slip_used: bool = False
    weather_diversion_active: bool = False
    diversion_airport_icao: str | None = None
    diversion_runway_id: str | None = None
    ils_approach_active: bool = False
    ils_loc_captured: bool = False
    ils_gs_captured: bool = False
    glide_footprint_ring: tuple[tuple[float, float], ...] = field(default_factory=tuple)

    # Phase 7 Extreme Edge-Case & Torture diagnostics (zero-cheat)
    static_port_fault_detected: bool = False
    low_oil_pressure_inflight_detected: bool = False
    flaps_inoperable_detected: bool = False
    flaps_stuck_deg: float | None = None
    water_ditching_active: bool = False
    wind_shear_escape_triggered: bool = False
    electrical_blackout_detected: bool = False

    # Phase 9 Complex Navigation, 3D Airspace & IFR Procedure diagnostics (zero-cheat)
    active_procedure_id: str | None = None
    nav_cdi_source: str = "GPS"  # "ILS" | "LPV" | "LNAV" | "VOR" | "GPS"
    nav_cdi_dots: float = 0.0
    nav_gp_dots: float = 0.0
    holding_active: bool = False
    holding_fix: str = ""
    holding_entry_type: str = ""
    bravo_cleared: bool = False
    airspace_reroute_active: bool = False
    lpv_downgraded_to_lnav: bool = False
    missed_approach_hold_active: bool = False

    # Phase 10 Study Physics, Mountain Winds, Airframe Icing, W&B & Runway Surface diagnostics (zero-cheat)
    airframe_icing_detected: bool = False
    icing_escape_active: bool = False
    icing_ceiling_msl_ft: float | None = None
    mountain_wave_escape_active: bool = False
    fuel_balance_active: bool = False
    field_ops_mode: str = "NORMAL"  # "NORMAL" | "SHORT_FIELD" | "SOFT_FIELD"
    wet_runway_active: bool = False
    wb_within_envelope: bool = True
    gross_weight_lbs: float = 1920.0
    cg_x_in: float = 42.41

    # Phase 11 Multi-Sector TRACON ATC, Radar Vectors, Explicit Taxi & FAR 91.113 Traffic (zero-cheat)
    active_tracon_sector: str = ""
    radar_vectors_active: bool = False
    vector_heading_mag_deg: float | None = None
    vector_alt_msl_ft: float | None = None
    assigned_taxi_route: list[str] = field(default_factory=list)
    traffic_alert_level: str = "NONE"  # "NONE" | "PROXIMITY" | "TA" | "RA"
    traffic_threat_callsign: str = ""
    traffic_cpa_nm: float | None = None
    traffic_cpa_time_s: float | None = None
    traffic_avoidance_active: bool = False
    ground_traffic_yield_active: bool = False

    def log_event(self, event: str) -> None:
        if not self.events or self.events[-1] != event:
            self.events.append(event)
