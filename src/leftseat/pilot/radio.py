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
    if "taxi via" in t:
        return RadioIntent.TAXI_CLEARANCE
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

    def reset(self) -> None:
        self.state = AtcClearanceState()
        self.log.clear()
        self._seen_rx_ids.clear()
        self._last_tx_key = None
        self._last_tx_time_s = -100.0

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
            elif msg.intent == RadioIntent.HOLD_SHORT:
                st.hold_short_active = True
            elif msg.intent == RadioIntent.CLEARED_FOR_TAKEOFF:
                st.hold_short_active = False
                st.takeoff_cleared_keys.add((icao, rwy))
            elif msg.intent in (RadioIntent.ENTER_PATTERN, RadioIntent.CLEARED_ILS):
                st.pattern_entry_airports.add(icao)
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

        return received

    def consume_go_around_directive(self) -> bool:
        if self.state.go_around_directed:
            self.state.go_around_directed = False
            return True
        return False
