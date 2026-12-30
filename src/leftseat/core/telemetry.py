"""Serializable telemetry frame schema for Web Console, Replay, and Logging."""

from __future__ import annotations

from pydantic import BaseModel, Field


class FlightTelemetryFrame(BaseModel):
    """Deterministic frame snapshot emitted by the simulator."""

    sim_time_s: float = 0.0

    # Ground-truth pose (for 3D renderer & Checkride Examiner only)
    lat_deg: float = 0.0
    lon_deg: float = 0.0
    alt_msl_ft: float = 0.0
    alt_agl_ft: float = 0.0
    heading_true_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    tas_kt: float = 0.0
    ias_kt: float = 0.0
    groundspeed_kt: float = 0.0
    vertical_speed_fpm: float = 0.0

    # Engine & electrical summary
    rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    bus_voltage_v: float = 0.0
    ammeter_a: float = 0.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0

    # Pilot executive state
    pilot_phase: str = "ColdAndDark"
    active_checklist: str = ""
    active_node: str = ""
    events: list[str] = Field(default_factory=list)
