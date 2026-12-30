"""Structured aviation radio packet contracts across the Zero-Cheat Hardware Boundary.

All simulation ATC logic runs 100% deterministically on structured `RadioMessage` packets.
An optional pluggable `LLMRadioAdapter` may asynchronously enrich `phraseology` text without
ever blocking or altering the deterministic 60 Hz flight loop.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class RadioFacility(str, Enum):
    AIRCRAFT = "AIRCRAFT"
    GROUND = "GROUND"
    TOWER = "TOWER"
    APPROACH = "APPROACH"
    CTAF = "CTAF"
    TRAFFIC = "TRAFFIC"


class RadioIntent(str, Enum):
    # Pilot -> ATC / CTAF requests & reports
    REQ_TAXI = "REQ_TAXI"
    REQ_TAKEOFF = "REQ_TAKEOFF"
    REPORT_INBOUND = "REPORT_INBOUND"
    REPORT_DOWNWIND = "REPORT_DOWNWIND"
    REPORT_BASE = "REPORT_BASE"
    REPORT_FINAL = "REPORT_FINAL"
    REPORT_GO_AROUND = "REPORT_GO_AROUND"
    REPORT_CLEAR_RUNWAY = "REPORT_CLEAR_RUNWAY"
    CTAF_ADVISORY = "CTAF_ADVISORY"
    READBACK = "READBACK"

    # ATC -> Pilot clearances & directives
    TAXI_CLEARANCE = "TAXI_CLEARANCE"
    HOLD_SHORT = "HOLD_SHORT"
    LINE_UP_AND_WAIT = "LINE_UP_AND_WAIT"
    CLEARED_FOR_TAKEOFF = "CLEARED_FOR_TAKEOFF"
    ENTER_PATTERN = "ENTER_PATTERN"
    CLEARED_ILS = "CLEARED_ILS"
    EXTEND_DOWNWIND = "EXTEND_DOWNWIND"
    CLEARED_TO_LAND = "CLEARED_TO_LAND"
    GO_AROUND = "GO_AROUND"
    TAXI_TO_PARKING = "TAXI_TO_PARKING"
    TRAFFIC_ADVISORY = "TRAFFIC_ADVISORY"


@dataclass(frozen=True, slots=True)
class RadioMessage:
    """Single VHF aviation radio transmission crossing COM1."""

    sim_time_s: float
    freq_mhz: float
    sender: str
    recipient: str
    facility: RadioFacility
    intent: RadioIntent
    airport_icao: str = ""
    runway_id: str = ""
    altimeter_inhg: float | None = None
    heading_deg: float | None = None
    altitude_ft: float | None = None
    phraseology: str = ""
    msg_id: int = 0
