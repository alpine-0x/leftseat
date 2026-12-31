"""Zero-cheat ATC Radio Client and optional non-blocking pluggable LLMRadioAdapter.

All flight control & executive decisions run 100% offline on structured `RadioMessage`
packets flowing across `AvionicsSensorBus.radio_rx` and `CockpitActuatorBus.radio_tx`.
When an optional `LLMRadioAdapter` is attached (with an API endpoint or custom callable),
it translates packets to/from realistic FAA phraseology asynchronously on a background
thread without ever blocking the 60 Hz flight loop.
"""

from __future__ import annotations

import json
import queue
import re
import threading
import urllib.request
from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, field

from leftseat.core.airport import Airport
from leftseat.core.bus import AvionicsSensorBus, CockpitActuatorBus
from leftseat.core.radio import RadioFacility, RadioIntent, RadioMessage


def format_default_phraseology(msg: RadioMessage) -> str:
    """Deterministic offline FAA phraseology generator for any `RadioMessage`."""
    if msg.phraseology:
        return msg.phraseology
    rwy = f"Runway {msg.runway_id}" if msg.runway_id else "active runway"
    if msg.intent == RadioIntent.REQ_TAXI:
        return f"{msg.airport_icao} Ground, {msg.sender}, at GA ramp, ready to taxi {rwy}."
    if msg.intent == RadioIntent.REQ_TAKEOFF:
        return f"{msg.airport_icao} Tower, {msg.sender}, holding short {rwy}, ready for departure."
    if msg.intent == RadioIntent.REQ_FLIGHT_FOLLOWING:
        dest_txt = f" to {msg.airport_icao}" if msg.airport_icao else ""
        alt_txt = f" at {msg.altitude_ft:.0f}" if msg.altitude_ft else ""
        return f"NorCal Approach, {msg.sender}, Cessna 172{alt_txt}, request VFR flight following{dest_txt}."
    if msg.intent == RadioIntent.SECTOR_CHECK_IN:
        alt_txt = f" level {msg.altitude_ft:.0f}" if msg.altitude_ft else ""
        return f"{msg.recipient.title()}, {msg.sender}{alt_txt}."
    if msg.intent == RadioIntent.UNABLE_VECTOR:
        return f"{msg.recipient.title()}, {msg.sender}, unable assigned altitude due to terrain."
    if msg.intent == RadioIntent.READBACK:
        return f"{msg.sender}, roger."
    if msg.intent == RadioIntent.REQ_AIRSPACE_TRANSITION:
        return f"NorCal Approach, {msg.sender}, request {msg.airport_icao} airspace transition."
    if msg.intent == RadioIntent.REQ_APPROACH:
        proc_lbl = msg.procedure_id or f"approach {rwy}"
        return f"NorCal Approach, {msg.sender}, request {proc_lbl} into {msg.airport_icao}."
    if msg.intent == RadioIntent.REPORT_ESTABLISHED_HOLD:
        return f"NorCal Approach, {msg.sender}, established in the hold at {msg.fix_name or 'fix'}."
    if msg.intent == RadioIntent.REPORT_MISSED_APPROACH:
        return f"NorCal Approach, {msg.sender}, executing missed approach {rwy}, climbing to {msg.fix_name or 'holding fix'}."
    if msg.intent == RadioIntent.REPORT_INBOUND:
        return f"{msg.airport_icao} Tower, {msg.sender}, 10 miles out, inbound full stop {rwy}."
    if msg.intent == RadioIntent.REPORT_DOWNWIND:
        return f"{msg.airport_icao} Tower, {msg.sender}, midfield left downwind {rwy}."
    if msg.intent == RadioIntent.REPORT_FINAL:
        return f"{msg.airport_icao} Tower, {msg.sender}, turning final {rwy}."
    if msg.intent == RadioIntent.REPORT_GO_AROUND:
        return f"{msg.airport_icao} Tower, {msg.sender}, going around {rwy}."
    if msg.intent == RadioIntent.REPORT_CLEAR_RUNWAY:
        return f"{msg.airport_icao} Ground, {msg.sender}, clear of {rwy}, request taxi to parking."
    if msg.intent == RadioIntent.CTAF_ADVISORY:
        return f"{msg.airport_icao} traffic, {msg.sender}, {rwy}."
    return f"{msg.sender} -> {msg.recipient}: {msg.intent.value} ({rwy})"


def parse_phraseology_intent(text: str) -> RadioIntent | None:
    """Parse an FAA ATC radio transcript into a structured `RadioIntent`."""
    t = text.lower()
    if "go around" in t or "going around" in t:
        return RadioIntent.GO_AROUND
    if "cleared for takeoff" in t:
        return RadioIntent.CLEARED_FOR_TAKEOFF
    if "hold short" in t and "taxi" not in t:
        return RadioIntent.HOLD_SHORT
    if "extend downwind" in t:
        return RadioIntent.EXTEND_DOWNWIND
    if "cleared to land" in t:
        return RadioIntent.CLEARED_TO_LAND
    if "cleared ils" in t:
        return RadioIntent.CLEARED_ILS
    if "unable" in t and "bravo" in t:
        return RadioIntent.BRAVO_TRANSITION_DENIED
    if "cleared through" in t and "bravo" in t:
        return RadioIntent.CLEARED_BRAVO_TRANSITION
    if "charlie" in t and "transition" in t:
        return RadioIntent.AIRSPACE_TRANSITION_ACK
    if "hold as published" in t or "continue holding" in t:
        return RadioIntent.HOLD_AT_FIX
    if "cleared" in t and "approach" in t:
        return RadioIntent.CLEARED_APPROACH
    if "enter left downwind" in t or "enter right downwind" in t or "enter pattern" in t:
        return RadioIntent.ENTER_PATTERN
    if "taxi to parking" in t:
        return RadioIntent.TAXI_TO_PARKING
    if "continue taxi" in t:
        return RadioIntent.CONTINUE_TAXI
    if "taxi via" in t:
        return RadioIntent.TAXI_CLEARANCE
    if "resume own navigation" in t:
        return RadioIntent.RESUME_OWN_NAVIGATION
    if "fly heading" in t or "turn heading" in t:
        return RadioIntent.RADAR_VECTOR
    if "frequency change" in t and "approved" in t:
        return RadioIntent.FREQ_CHANGE_APPROVED
    if "contact " in t and " on " in t:
        return RadioIntent.CONTACT_FREQUENCY
    if "radar contact" in t or "squawk " in t:
        return RadioIntent.RADAR_CONTACT
    return None


@dataclass(slots=True)
class RadioLogEntry:
    """Timestamped cockpit radio log entry (with optional LLM-enriched phraseology)."""

    sim_time_s: float
    direction: str  # "TX" or "RX"
    freq_mhz: float
    sender: str
    recipient: str
    intent: RadioIntent
    phraseology: str
    llm_phraseology: str | None = None


class LLMRadioAdapter:
    """Optional, non-blocking async adapter translating `RadioMessage` <-> FAA transcripts.

    Never blocks the 60 Hz flight loop: callers enqueue messages via `submit_async()` and
    poll completed translations via `drain_completed()`. Works with either:
    - a custom `transport_fn(prompt: str) -> str` (great for local models or unit tests), OR
    - an OpenAI-compatible HTTP chat-completions endpoint (`endpoint_url`, `api_key`, `model`).
    """

    def __init__(
        self,
        transport_fn: Callable[[str], str] | None = None,
        endpoint_url: str | None = None,
        api_key: str | None = None,
        model: str = "gpt-4o-mini",
        timeout_s: float = 4.0,
    ) -> None:
        self._transport_fn = transport_fn
        self._endpoint_url = endpoint_url
        self._api_key = api_key
        self._model = model
        self._timeout_s = timeout_s

        self._in_q: queue.Queue[tuple[int, RadioMessage] | None] = queue.Queue(maxsize=64)
        self._out_q: queue.Queue[tuple[int, str]] = queue.Queue(maxsize=64)
        self._worker: threading.Thread | None = None
        self._running = False

    @property
    def enabled(self) -> bool:
        return (self._transport_fn is not None) or bool(self._endpoint_url)

    def start(self) -> None:
        if not self.enabled or self._running:
            return
        self._running = True
        self._worker = threading.Thread(target=self._run_loop, name="leftseat-llm-radio", daemon=True)
        self._worker.start()

    def stop(self) -> None:
        if not self._running:
            return
        self._running = False
        try:
            self._in_q.put_nowait(None)
        except queue.Full:
            pass
        if self._worker is not None:
            self._worker.join(timeout=1.0)
            self._worker = None

    def submit_async(self, log_index: int, msg: RadioMessage) -> bool:
        """Non-blocking enqueue for async phraseology translation (returns immediately)."""
        if not self.enabled:
            return False
        if not self._running:
            self.start()
        try:
            self._in_q.put_nowait((log_index, msg))
            return True
        except queue.Full:
            return False

    def drain_completed(self) -> list[tuple[int, str]]:
        """Non-blocking poll for finished LLM translations."""
        done: list[tuple[int, str]] = []
        while True:
            try:
                done.append(self._out_q.get_nowait())
            except queue.Empty:
                break
        return done

    def parse_incoming_text(self, text: str, fallback: RadioMessage) -> RadioMessage:
        """Parse an ATC transcript string into a structured `RadioMessage`."""
        intent = parse_phraseology_intent(text) or fallback.intent
        m_rwy = re.search(r"runway\s+(\d{1,2}[lrc]?)", text, flags=re.IGNORECASE)
        rwy = m_rwy.group(1).upper() if m_rwy else fallback.runway_id
        m_baro = re.search(r"altimeter\s+(\d{2}\.\d{2})", text, flags=re.IGNORECASE)
        baro = float(m_baro.group(1)) if m_baro else fallback.altimeter_inhg
        return RadioMessage(
            sim_time_s=fallback.sim_time_s,
            freq_mhz=fallback.freq_mhz,
            sender=fallback.sender,
            recipient=fallback.recipient,
            facility=fallback.facility,
            intent=intent,
            airport_icao=fallback.airport_icao,
            runway_id=rwy,
            altimeter_inhg=baro,
            heading_deg=fallback.heading_deg,
            altitude_ft=fallback.altitude_ft,
            phraseology=text.strip() or fallback.phraseology,
            msg_id=fallback.msg_id,
        )

    def _build_prompt(self, msg: RadioMessage) -> str:
        return (
            "Translate this structured aviation radio packet into concise, realistic FAA "
            "ATC/pilot radio phraseology (one single sentence):\n"
            f"sender={msg.sender}, recipient={msg.recipient}, facility={msg.facility.value}, "
            f"intent={msg.intent.value}, airport={msg.airport_icao}, runway={msg.runway_id}, "
            f"altimeter={msg.altimeter_inhg}, default='{format_default_phraseology(msg)}'"
        )

    def _call_provider(self, prompt: str, fallback: str) -> str:
        try:
            if self._transport_fn is not None:
                res = self._transport_fn(prompt)
                return res.strip() if res and res.strip() else fallback
            if self._endpoint_url:
                payload = json.dumps(
                    {
                        "model": self._model,
                        "messages": [
                            {"role": "system", "content": "You are an FAA ATC radio phraseology formatter."},
                            {"role": "user", "content": prompt},
                        ],
                        "max_tokens": 64,
                        "temperature": 0.2,
                    }
                ).encode("utf-8")
                headers = {"Content-Type": "application/json"}
                if self._api_key:
                    headers["Authorization"] = f"Bearer {self._api_key}"
                req = urllib.request.Request(self._endpoint_url, data=payload, headers=headers, method="POST")
                with urllib.request.urlopen(req, timeout=self._timeout_s) as resp:
                    body = json.loads(resp.read().decode("utf-8"))
                    content = body["choices"][0]["message"]["content"]
                    return str(content).strip() or fallback
        except Exception:
            return fallback
        return fallback

    def _run_loop(self) -> None:
        while self._running:
            try:
                item = self._in_q.get(timeout=0.1)
            except queue.Empty:
                continue
            if item is None:
                break
            idx, msg = item
            fallback = format_default_phraseology(msg)
            translated = self._call_provider(self._build_prompt(msg), fallback)
            try:
                self._out_q.put_nowait((idx, translated))
            except queue.Full:
                pass


@dataclass(slots=True)
class AtcClearanceState:
    """Structured ATC clearances & directives decoded strictly from COM1 radio_rx."""

    taxi_cleared_airports: set[str] = field(default_factory=set)
    takeoff_cleared_keys: set[tuple[str, str]] = field(default_factory=set)
    hold_short_active: bool = False
    pattern_entry_airports: set[str] = field(default_factory=set)
    extend_downwind_active: bool = False
    landing_cleared_keys: set[tuple[str, str]] = field(default_factory=set)
    taxi_to_parking_airports: set[str] = field(default_factory=set)
    go_around_directed: bool = False
    last_altimeter_inhg: float | None = None
    last_rx_intent: RadioIntent | None = None
    bravo_cleared_icaos: set[str] = field(default_factory=set)
    bravo_denied_icaos: set[str] = field(default_factory=set)
    charlie_comms_icaos: set[str] = field(default_factory=set)
    hold_active: bool = False
    hold_fix: str = ""
    approach_cleared_ids: set[str] = field(default_factory=set)

    # Phase 11: Multi-sector TRACON, discrete squawk, radar vectors & explicit taxi routes
    assigned_taxi_routes: dict[str, tuple[str, ...]] = field(default_factory=dict)
    assigned_hold_short: dict[str, str] = field(default_factory=dict)
    continue_taxi_received: bool = False
    assigned_squawk: int = 1200
    radar_contact_active: bool = False
    active_sector_id: str = ""
    active_sector_freq_mhz: float = 0.0
    pending_handoff_freq_mhz: float | None = None
    pending_handoff_facility: str = ""
    pending_handoff_sector_id: str = ""
    pending_handoff_airport_icao: str = ""
    freq_change_approved: bool = False
    radar_vector_active: bool = False
    vector_heading_mag_deg: float | None = None
    vector_alt_msl_ft: float | None = None
    vector_cleared_approach: bool = False


class RadioClient:
    """Zero-cheat cockpit COM1 transceiver & structured ATC clearance tracker."""

    def __init__(
        self,
        callsign: str = "N172LS",
        llm_adapter: LLMRadioAdapter | None = None,
    ) -> None:
        self.callsign = callsign
        self.llm_adapter = llm_adapter
        self.state = AtcClearanceState()
        self.log: list[RadioLogEntry] = []
        self._msg_seq = 1
        self._seen_rx_ids: set[int] = set()
        self._last_tx_key: tuple[str, str, str] | None = None
        self._last_tx_time_s: float = -100.0
        self._pending_tx_queue: deque[tuple[float, RadioMessage]] = deque()
        self._last_queue_flush_t: float = -100.0

    def reset(self) -> None:
        self.state = AtcClearanceState()
        self.log.clear()
        self._seen_rx_ids.clear()
        self._last_tx_key = None
        self._last_tx_time_s = -100.0
        self._pending_tx_queue.clear()
        self._last_queue_flush_t = -100.0

    def tune(self, actuators: CockpitActuatorBus, freq_mhz: float) -> None:
        actuators.com_freq_mhz = round(freq_mhz, 3)

    def tune_facility(self, actuators: CockpitActuatorBus, airport: Airport, facility: str) -> float:
        """Tune COM1 to Ground, Tower, Approach, or CTAF of `airport`."""
        f = airport.frequencies
        fac = facility.upper()
        if fac == "GROUND":
            freq = f.primary_ground_freq()
        elif fac == "APPROACH" and f.approach_mhz is not None:
            freq = f.approach_mhz
        elif fac == "CTAF":
            freq = f.ctaf_mhz or f.primary_tower_freq()
        else:
            freq = f.primary_tower_freq()
        self.tune(actuators, freq)
        return freq

    def transmit(
        self,
        actuators: CockpitActuatorBus,
        sim_time_s: float,
        airport: Airport,
        facility: str,
        intent: RadioIntent,
        runway_id: str = "",
        phraseology: str = "",
        min_repeat_s: float = 8.0,
        fix_name: str = "",
        procedure_id: str = "",
    ) -> RadioMessage | None:
        """Tune COM1 and transmit a structured `RadioMessage` (rate-limited by intent)."""
        freq = self.tune_facility(actuators, airport, facility)
        tx_key = (airport.icao, intent.value, runway_id or procedure_id or fix_name)
        if tx_key == self._last_tx_key and (sim_time_s - self._last_tx_time_s) < min_repeat_s:
            return None

        self._last_tx_key = tx_key
        self._last_tx_time_s = sim_time_s
        self._msg_seq += 1

        recipient = (
            f"{airport.icao} TRAFFIC"
            if not airport.frequencies.towered and facility.upper() != "APPROACH"
            else f"{airport.icao} {facility.upper()}"
        )
        msg = RadioMessage(
            sim_time_s=sim_time_s,
            freq_mhz=freq,
            sender=self.callsign,
            recipient=recipient,
            facility=RadioFacility.AIRCRAFT,
            intent=intent,
            airport_icao=airport.icao,
            runway_id=runway_id,
            phraseology=phraseology,
            msg_id=self._msg_seq,
            fix_name=fix_name,
            procedure_id=procedure_id,
        )
        rendered = format_default_phraseology(msg)
        msg = RadioMessage(
            sim_time_s=msg.sim_time_s,
            freq_mhz=msg.freq_mhz,
            sender=msg.sender,
            recipient=msg.recipient,
            facility=msg.facility,
            intent=msg.intent,
            airport_icao=msg.airport_icao,
            runway_id=msg.runway_id,
            phraseology=rendered,
            msg_id=msg.msg_id,
            fix_name=msg.fix_name,
            procedure_id=msg.procedure_id,
        )
        actuators.radio_tx = msg
        entry_idx = len(self.log)
        self.log.append(
            RadioLogEntry(
                sim_time_s=sim_time_s,
                direction="TX",
                freq_mhz=freq,
                sender=msg.sender,
                recipient=msg.recipient,
                intent=msg.intent,
                phraseology=rendered,
            )
        )
        if self.llm_adapter is not None and self.llm_adapter.enabled:
            self.llm_adapter.submit_async(entry_idx, msg)
        return msg

    def transmit_on_freq(
        self,
        actuators: CockpitActuatorBus,
        sim_time_s: float,
        freq_mhz: float,
        recipient: str,
        intent: RadioIntent,
        airport_icao: str = "",
        runway_id: str = "",
        phraseology: str = "",
        altitude_ft: float | None = None,
        sector_id: str = "",
        squawk_code: int | None = None,
        min_repeat_s: float = 4.0,
        enqueue_if_busy: bool = False,
    ) -> RadioMessage | None:
        """Tune COM1 to an explicit VHF frequency and transmit (or queue) a structured packet."""
        freq = round(float(freq_mhz), 3)
        tx_key = (f"{freq:.3f}", intent.value, airport_icao or sector_id or recipient)
        if min_repeat_s > 0.0 and tx_key == self._last_tx_key and (sim_time_s - self._last_tx_time_s) < min_repeat_s:
            return None

        self._msg_seq += 1
        draft = RadioMessage(
            sim_time_s=sim_time_s,
            freq_mhz=freq,
            sender=self.callsign,
            recipient=recipient,
            facility=RadioFacility.AIRCRAFT,
            intent=intent,
            airport_icao=airport_icao,
            runway_id=runway_id,
            altitude_ft=altitude_ft,
            phraseology=phraseology,
            msg_id=self._msg_seq,
            sector_id=sector_id,
            squawk_code=squawk_code,
        )
        rendered = format_default_phraseology(draft)
        msg = RadioMessage(
            sim_time_s=draft.sim_time_s,
            freq_mhz=draft.freq_mhz,
            sender=draft.sender,
            recipient=draft.recipient,
            facility=draft.facility,
            intent=draft.intent,
            airport_icao=draft.airport_icao,
            runway_id=draft.runway_id,
            altitude_ft=draft.altitude_ft,
            phraseology=rendered,
            msg_id=draft.msg_id,
            sector_id=draft.sector_id,
            squawk_code=draft.squawk_code,
        )

        if enqueue_if_busy:
            self._pending_tx_queue.append((freq, msg))
            return msg

        self._last_tx_key = tx_key
        self._last_tx_time_s = sim_time_s
        self.tune(actuators, freq)
        actuators.radio_tx = msg
        entry_idx = len(self.log)
        self.log.append(
            RadioLogEntry(
                sim_time_s=sim_time_s,
                direction="TX",
                freq_mhz=freq,
                sender=msg.sender,
                recipient=msg.recipient,
                intent=msg.intent,
                phraseology=rendered,
            )
        )
        if self.llm_adapter is not None and self.llm_adapter.enabled:
            self.llm_adapter.submit_async(entry_idx, msg)
        return msg

    def flush_pending_tx(
        self,
        actuators: CockpitActuatorBus,
        sim_time_s: float,
        min_gap_s: float = 0.25,
    ) -> RadioMessage | None:
        """Pop and transmit one queued radio packet if spacing allows (1 packet per 60 Hz cycle)."""
        if not self._pending_tx_queue:
            return None
        if (sim_time_s - self._last_queue_flush_t) < min_gap_s:
            return None
        freq, msg = self._pending_tx_queue.popleft()
        self._last_queue_flush_t = sim_time_s
        self._last_tx_time_s = sim_time_s
        self.tune(actuators, freq)
        msg_now = RadioMessage(
            sim_time_s=sim_time_s,
            freq_mhz=freq,
            sender=msg.sender,
            recipient=msg.recipient,
            facility=msg.facility,
            intent=msg.intent,
            airport_icao=msg.airport_icao,
            runway_id=msg.runway_id,
            altitude_ft=msg.altitude_ft,
            phraseology=msg.phraseology,
            msg_id=msg.msg_id,
            sector_id=msg.sector_id,
            squawk_code=msg.squawk_code,
        )
        actuators.radio_tx = msg_now
        entry_idx = len(self.log)
        self.log.append(
            RadioLogEntry(
                sim_time_s=sim_time_s,
                direction="TX",
                freq_mhz=freq,
                sender=msg_now.sender,
                recipient=msg_now.recipient,
                intent=msg_now.intent,
                phraseology=msg_now.phraseology,
            )
        )
        if self.llm_adapter is not None and self.llm_adapter.enabled:
            self.llm_adapter.submit_async(entry_idx, msg_now)
        return msg_now

    def update(self, sensors: AvionicsSensorBus) -> list[RadioMessage]:
        """Process incoming COM1 `radio_rx` messages and poll non-blocking LLM enrichments."""
        if self.llm_adapter is not None and self.llm_adapter.enabled:
            for idx, translated in self.llm_adapter.drain_completed():
                if 0 <= idx < len(self.log):
                    self.log[idx].llm_phraseology = translated

        received: list[RadioMessage] = []
        for msg in sensors.radio_rx:
            if msg.msg_id in self._seen_rx_ids:
                continue
            self._seen_rx_ids.add(msg.msg_id)
            received.append(msg)

            entry_idx = len(self.log)
            self.log.append(
                RadioLogEntry(
                    sim_time_s=msg.sim_time_s,
                    direction="RX",
                    freq_mhz=msg.freq_mhz,
                    sender=msg.sender,
                    recipient=msg.recipient,
                    intent=msg.intent,
                    phraseology=format_default_phraseology(msg),
                )
            )
            if self.llm_adapter is not None and self.llm_adapter.enabled:
                self.llm_adapter.submit_async(entry_idx, msg)

            # Only apply ATC clearances addressed to our callsign (ignore other traffic CTAF calls)
            if msg.recipient.upper() != self.callsign.upper():
                continue

            st = self.state
            st.last_rx_intent = msg.intent
            if msg.altimeter_inhg is not None:
                st.last_altimeter_inhg = msg.altimeter_inhg

            icao = msg.airport_icao.upper()
            rwy = msg.runway_id.upper()
            if msg.intent == RadioIntent.TAXI_CLEARANCE:
                st.taxi_cleared_airports.add(icao)
                if msg.taxi_route:
                    st.assigned_taxi_routes[icao] = msg.taxi_route
                if msg.hold_short_of:
                    st.assigned_hold_short[icao] = msg.hold_short_of
                st.continue_taxi_received = False
            elif msg.intent == RadioIntent.CONTINUE_TAXI:
                st.continue_taxi_received = True
                if icao in st.assigned_hold_short:
                    st.assigned_hold_short.pop(icao, None)
            elif msg.intent == RadioIntent.HOLD_SHORT:
                st.hold_short_active = True
            elif msg.intent == RadioIntent.CLEARED_FOR_TAKEOFF:
                st.hold_short_active = False
                st.takeoff_cleared_keys.add((icao, rwy))
            elif msg.intent in (RadioIntent.ENTER_PATTERN, RadioIntent.CLEARED_ILS):
                st.pattern_entry_airports.add(icao)
                if msg.intent == RadioIntent.CLEARED_ILS and msg.heading_deg is not None:
                    st.radar_vector_active = True
                    st.vector_heading_mag_deg = msg.heading_deg
                    st.vector_alt_msl_ft = msg.altitude_ft
                    st.vector_cleared_approach = True
            elif msg.intent == RadioIntent.EXTEND_DOWNWIND:
                st.extend_downwind_active = True
            elif msg.intent == RadioIntent.CLEARED_TO_LAND:
                st.extend_downwind_active = False
                st.go_around_directed = False
                st.landing_cleared_keys.add((icao, rwy))
            elif msg.intent == RadioIntent.GO_AROUND:
                st.go_around_directed = True
                st.landing_cleared_keys.discard((icao, rwy))
            elif msg.intent == RadioIntent.TAXI_TO_PARKING:
                st.taxi_to_parking_airports.add(icao)
                if msg.taxi_route:
                    st.assigned_taxi_routes[icao] = msg.taxi_route
            elif msg.intent == RadioIntent.CLEARED_BRAVO_TRANSITION:
                st.bravo_cleared_icaos.add(icao)
                st.bravo_denied_icaos.discard(icao)
            elif msg.intent == RadioIntent.BRAVO_TRANSITION_DENIED:
                st.bravo_denied_icaos.add(icao)
                st.bravo_cleared_icaos.discard(icao)
            elif msg.intent == RadioIntent.AIRSPACE_TRANSITION_ACK:
                st.charlie_comms_icaos.add(icao)
            elif msg.intent == RadioIntent.HOLD_AT_FIX:
                st.hold_active = True
                if msg.fix_name:
                    st.hold_fix = msg.fix_name
            elif msg.intent == RadioIntent.CLEARED_APPROACH:
                st.hold_active = False
                if msg.procedure_id:
                    st.approach_cleared_ids.add(msg.procedure_id.upper())
                st.pattern_entry_airports.add(icao)
                if msg.heading_deg is not None:
                    st.radar_vector_active = True
                    st.vector_heading_mag_deg = msg.heading_deg
                    st.vector_alt_msl_ft = msg.altitude_ft
                    st.vector_cleared_approach = True
            elif msg.intent == RadioIntent.RADAR_CONTACT:
                st.radar_contact_active = True
                st.freq_change_approved = False
                if msg.sector_id:
                    st.active_sector_id = msg.sector_id
                st.active_sector_freq_mhz = msg.freq_mhz
                if msg.squawk_code is not None:
                    st.assigned_squawk = int(msg.squawk_code)
            elif msg.intent == RadioIntent.CONTACT_FREQUENCY:
                if msg.handoff_freq_mhz is not None:
                    st.pending_handoff_freq_mhz = float(msg.handoff_freq_mhz)
                    st.pending_handoff_facility = msg.handoff_facility or msg.sender
                    st.pending_handoff_sector_id = msg.sector_id
                    st.pending_handoff_airport_icao = icao
            elif msg.intent == RadioIntent.FREQ_CHANGE_APPROVED:
                st.freq_change_approved = True
                st.radar_contact_active = False
                st.radar_vector_active = False
                st.vector_heading_mag_deg = None
                st.vector_alt_msl_ft = None
                st.vector_cleared_approach = False
                st.assigned_squawk = int(msg.squawk_code) if msg.squawk_code is not None else 1200
                if msg.handoff_freq_mhz is not None:
                    st.pending_handoff_freq_mhz = float(msg.handoff_freq_mhz)
                    st.pending_handoff_facility = msg.handoff_facility or "CTAF"
                    st.pending_handoff_sector_id = ""
                    st.pending_handoff_airport_icao = icao
            elif msg.intent == RadioIntent.RADAR_VECTOR:
                st.radar_vector_active = True
                if msg.heading_deg is not None:
                    st.vector_heading_mag_deg = float(msg.heading_deg)
                if msg.altitude_ft is not None:
                    st.vector_alt_msl_ft = float(msg.altitude_ft)
                if msg.sector_id:
                    st.active_sector_id = msg.sector_id
            elif msg.intent == RadioIntent.RESUME_OWN_NAVIGATION:
                st.radar_vector_active = False
                st.vector_heading_mag_deg = None
                st.vector_alt_msl_ft = None
                st.vector_cleared_approach = False

        return received

    def consume_go_around_directive(self) -> bool:
        if self.state.go_around_directed:
            self.state.go_around_directed = False
            return True
        return False
