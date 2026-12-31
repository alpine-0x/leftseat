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
    CENTER = "CENTER"
    CTAF = "CTAF"
    TRAFFIC = "TRAFFIC"


class RadioIntent(str, Enum):
    # Pilot -> ATC / CTAF requests & reports
    REQ_TAXI = "REQ_TAXI"
    REQ_TAKEOFF = "REQ_TAKEOFF"
    REQ_FLIGHT_FOLLOWING = "REQ_FLIGHT_FOLLOWING"
    SECTOR_CHECK_IN = "SECTOR_CHECK_IN"
    UNABLE_VECTOR = "UNABLE_VECTOR"
    REQ_AIRSPACE_TRANSITION = "REQ_AIRSPACE_TRANSITION"
    REQ_APPROACH = "REQ_APPROACH"
    REPORT_INBOUND = "REPORT_INBOUND"
    REPORT_DOWNWIND = "REPORT_DOWNWIND"
    REPORT_BASE = "REPORT_BASE"
    REPORT_FINAL = "REPORT_FINAL"
    REPORT_GO_AROUND = "REPORT_GO_AROUND"
    REPORT_ESTABLISHED_HOLD = "REPORT_ESTABLISHED_HOLD"
    REPORT_MISSED_APPROACH = "REPORT_MISSED_APPROACH"
    REPORT_CLEAR_RUNWAY = "REPORT_CLEAR_RUNWAY"
    CTAF_ADVISORY = "CTAF_ADVISORY"
    READBACK = "READBACK"

    # ATC -> Pilot clearances & directives
    TAXI_CLEARANCE = "TAXI_CLEARANCE"
    CONTINUE_TAXI = "CONTINUE_TAXI"
    HOLD_SHORT = "HOLD_SHORT"
    LINE_UP_AND_WAIT = "LINE_UP_AND_WAIT"
    CLEARED_FOR_TAKEOFF = "CLEARED_FOR_TAKEOFF"
    RADAR_CONTACT = "RADAR_CONTACT"
    CONTACT_FREQUENCY = "CONTACT_FREQUENCY"
    FREQ_CHANGE_APPROVED = "FREQ_CHANGE_APPROVED"
    RADAR_VECTOR = "RADAR_VECTOR"
    RESUME_OWN_NAVIGATION = "RESUME_OWN_NAVIGATION"
    CLEARED_BRAVO_TRANSITION = "CLEARED_BRAVO_TRANSITION"
    BRAVO_TRANSITION_DENIED = "BRAVO_TRANSITION_DENIED"
    AIRSPACE_TRANSITION_ACK = "AIRSPACE_TRANSITION_ACK"
    HOLD_AT_FIX = "HOLD_AT_FIX"
    CLEARED_APPROACH = "CLEARED_APPROACH"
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
    fix_name: str = ""
    procedure_id: str = ""
    taxi_route: tuple[str, ...] = ()
    hold_short_of: str = ""
    handoff_freq_mhz: float | None = None
    handoff_facility: str = ""
    sector_id: str = ""
    squawk_code: int | None = None
