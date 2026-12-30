"""C172P POH Normal & Abnormal Ground Checklists built on the LeftSeat BT engine.

Implements Phase 1 checklists strictly across the Zero-Cheat Hardware Boundary:
- Cold-and-Dark Before-Start & Priming
- Normal Engine Start & POH Flooded-Start Recovery
- Post-Start Oil Pressure Verification & Low-Oil-Pressure Auto-Shutdown (< 30 s)
- 1700 RPM Run-Up Diagnostics:
  - Carburetor Heat Check & Carb-Ice Clearing
  - Dual Magneto Check (POH <= 125 RPM drop, <= 50 RPM diff)
  - High-RPM Leaned Peak-EGT Spark Plug Burnoff vs. Persistent Fault Abort
  - Vacuum / Ammeter / Oil / Idle Checks
- Shutdown and Secure
"""

from __future__ import annotations

from leftseat.core.bus import FuelSelector, MagnetoPosition
from leftseat.pilot.executive.blackboard import PilotBlackboard
from leftseat.pilot.executive.bt import (
    Action,
    BTNode,
    Condition,
    Selector,
    Sequence,
    Status,
    Timeout,
    WaitDuration,
)


def _engine_stalled_cue(bb: PilotBlackboard) -> bool:
    """Observable cockpit cue of unexpected engine flameout/stall (zero-cheat)."""
    return (not bb.sensors.engine_audible_firing) or (bb.sensors.tach_rpm < 380.0)


class SetTargetRpm(BTNode):
    """Smoothly modulates throttle to hold a target tachometer RPM for `hold_s`."""

    def __init__(
        self,
        name: str,
        target_rpm: float,
        tolerance_rpm: float = 30.0,
        hold_s: float = 1.5,
        timeout_s: float = 15.0,
        min_throttle: float = 0.0,
        max_throttle: float = 0.90,
        fail_on_stall: bool = True,
    ) -> None:
        super().__init__(name)
        self.target_rpm = target_rpm
        self.tolerance_rpm = tolerance_rpm
        self.hold_s = hold_s
        self.timeout_s = timeout_s
        self.min_throttle = min_throttle
        self.max_throttle = max_throttle
        self.fail_on_stall = fail_on_stall
        self._start_t: float | None = None
        self._in_band_since: float | None = None
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._start_t is None:
            self._start_t = now
            self._stall_since = None

        if self.fail_on_stall:
            if _engine_stalled_cue(bb):
                self._in_band_since = None
                if self._stall_since is None:
                    self._stall_since = now
                elif now - self._stall_since >= 0.35:
                    bb.engine_stall_detected = True
                    bb.log_event("RUNUP_ENGINE_STALL_DETECTED")
                    self.reset()
                    self.last_status = Status.FAILURE
                    return Status.FAILURE
                self.last_status = Status.RUNNING
                return Status.RUNNING
            self._stall_since = None

        rpm = bb.sensors.tach_rpm
        err = self.target_rpm - rpm
        # Gentle integral-like rate control calibrated to O-320 throttle authority
        delta = max(-0.35, min(0.35, err * 0.00055)) * bb.dt
        bb.actuators.throttle = max(
            self.min_throttle,
            min(self.max_throttle, bb.actuators.throttle + delta),
        )

        if abs(err) <= self.tolerance_rpm:
            if self._in_band_since is None:
                self._in_band_since = now
            elif now - self._in_band_since >= self.hold_s:
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
        else:
            self._in_band_since = None

        if now - self._start_t >= self.timeout_s:
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._start_t = None
        self._in_band_since = None
        self._stall_since = None


class PrimeEngineNode(BTNode):
    """POH temperature-based manual priming using cockpit OAT & CHT gauges."""

    def __init__(self, name: str = "PrimeEngine", extra_strokes: int = 0) -> None:
        super().__init__(name)
        self.extra_strokes = extra_strokes
        self._target_strokes: int | None = None
        self._strokes_given = 0
        self._last_stroke_t: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._target_strokes is None:
            # POH priming schedule based purely on cockpit CHT & OAT gauges
            cht_f = bb.sensors.cht_f
            oat_c = bb.sensors.oat_c
            if cht_f >= 120.0:
                base = 0  # Warm engine: no prime needed
            elif oat_c <= 5.0:
                base = 3  # Cold ambient
            elif oat_c <= 22.0:
                base = 2  # Standard cool start
            else:
                base = 1  # Warm ambient
            self._target_strokes = max(0, base + self.extra_strokes)
            self._strokes_given = 0
            self._last_stroke_t = now
            if self._target_strokes == 0:
                bb.actuators.primer_locked = True
                bb.priming_strokes_done = 0
                bb.log_event("PRIME_NOT_REQUIRED_WARM")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            bb.actuators.primer_locked = False
            bb.log_event(f"PRIMING_{self._target_strokes}_STROKES")

        assert self._last_stroke_t is not None
        if self._strokes_given < self._target_strokes:
            if now - self._last_stroke_t >= 0.35:
                bb.actuators.primer_stroke_count += 1
                self._strokes_given += 1
                bb.priming_strokes_done += 1
                self._last_stroke_t = now
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Wait 0.25 s after final stroke, then lock primer in
        if now - self._last_stroke_t < 0.25:
            self.last_status = Status.RUNNING
            return Status.RUNNING

        bb.actuators.primer_locked = True
        bb.log_event("PRIMER_IN_AND_LOCKED")
        self.reset()
        self.last_status = Status.SUCCESS
        return Status.SUCCESS

    def reset(self) -> None:
        super().reset()
        self._target_strokes = None
        self._strokes_given = 0
        self._last_stroke_t = None


class NormalCrankNode(BTNode):
    """Engages starter on normal start settings; succeeds once engine catches & sustains."""

    def __init__(self, name: str = "NormalCrank", max_crank_s: float = 5.0) -> None:
        super().__init__(name)
        self.max_crank_s = max_crank_s
        self._phase = "INIT"
        self._t0: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._phase == "INIT":
            bb.phase = "EngineStart"
            bb.start_attempts += 1
            bb.actuators.avionics_master = False  # POH invariant: avionics OFF during crank
            bb.actuators.throttle = 0.16          # ~1/4 inch open
            bb.actuators.mixture = 1.0            # Full rich
            bb.actuators.carb_heat = False
            bb.actuators.primer_locked = True
            bb.actuators.magneto_switch = MagnetoPosition.START
            self._t0 = now
            self._phase = "CRANKING"
            bb.log_event("STARTER_ENGAGED")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        assert self._t0 is not None
        if self._phase == "CRANKING":
            if bb.sensors.tach_rpm >= 520.0:
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._phase = "VERIFY_RUN"
                bb.log_event("ENGINE_CAUGHT")
                self.last_status = Status.RUNNING
                return Status.RUNNING

            if now - self._t0 >= self.max_crank_s:
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                bb.log_event("NORMAL_START_NO_CATCH")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE

            self.last_status = Status.RUNNING
            return Status.RUNNING

        # VERIFY_RUN: ensure engine stays self-sustaining after releasing starter
        if now - self._t0 >= 1.2:
            if bb.sensors.tach_rpm >= 600.0 and bb.sensors.engine_audible_firing:
                bb.log_event("ENGINE_STARTED")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            bb.log_event("ENGINE_STALLED_AFTER_CATCH")
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._phase = "INIT"
        self._t0 = None


class FloodedStartRecoveryNode(BTNode):
    """POH Flooded Start: Mixture ICO, Throttle FULL OPEN, crank until clear/fires, then catch."""

    def __init__(self, name: str = "FloodedStartRecovery", max_purge_s: float = 9.0) -> None:
        super().__init__(name)
        self.max_purge_s = max_purge_s
        self._stage = "REST"
        self._t0: float | None = None
        self._purge_cycles = 0

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._t0 is None:
            self._t0 = now
            self._stage = "REST"
            self._purge_cycles = 0
            bb.phase = "FloodedStartRecovery"
            bb.flooded_recovery_used = True
            bb.actuators.magneto_switch = MagnetoPosition.BOTH
            bb.actuators.avionics_master = False
            bb.log_event("FLOODED_START_RECOVERY_INITIATED")

        # Brief 1.0 s starter pause while configuring controls
        if self._stage == "REST":
            bb.actuators.mixture = 0.0        # Idle Cut-Off
            bb.actuators.throttle = 1.0       # Full Open
            bb.actuators.carb_heat = False
            bb.actuators.primer_locked = True
            if now - self._t0 >= 1.0:
                bb.actuators.magneto_switch = MagnetoPosition.START
                self._t0 = now
                self._stage = "PURGE_CRANK"
                self._purge_cycles += 1
                bb.log_event("FLOODED_PURGE_CRANKING")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Crank full-open ICO until engine fires strongly past cranking speed (RPM >= 340)
        # or a sufficient purge window has cleared excess liquid fuel
        if self._stage == "PURGE_CRANK":
            elapsed = now - self._t0
            if bb.sensors.tach_rpm >= 340.0 or elapsed >= 3.5:
                # Cylinders clearing! Smoothly retard throttle and advance mixture to FULL RICH
                bb.actuators.throttle = 0.22
                bb.actuators.mixture = 1.0
                self._t0 = now
                self._stage = "CATCH"
                bb.log_event("FLOODED_CLEARED_ADVANCING_MIXTURE")
                self.last_status = Status.RUNNING
                return Status.RUNNING

            if elapsed >= self.max_purge_s:
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                bb.actuators.throttle = 0.0
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE

            self.last_status = Status.RUNNING
            return Status.RUNNING

        # CATCH: continue cranking with normal throttle/rich mixture until engine catches;
        # if still wet after 2.5 s, perform one additional wide-open ICO purge cycle
        if self._stage == "CATCH":
            if bb.sensors.tach_rpm >= 520.0:
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._stage = "VERIFY"
                bb.log_event("FLOODED_RECOVERY_CAUGHT")
                self.last_status = Status.RUNNING
                return Status.RUNNING
            if now - self._t0 >= 2.5:
                if self._purge_cycles < 3:
                    bb.actuators.mixture = 0.0
                    bb.actuators.throttle = 1.0
                    self._t0 = now
                    self._stage = "PURGE_CRANK"
                    self._purge_cycles += 1
                    bb.log_event("FLOODED_EXTENDED_PURGE")
                    self.last_status = Status.RUNNING
                    return Status.RUNNING
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                bb.actuators.throttle = 0.0
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # VERIFY self-sustaining idle
        if now - self._t0 >= 1.2:
            if bb.sensors.tach_rpm >= 600.0 and bb.sensors.engine_audible_firing:
                bb.log_event("FLOODED_RECOVERY_SUCCESS")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._stage = "REST"
        self._t0 = None
        self._purge_cycles = 0


class PostStartOilPressureCheck(BTNode):
    """Holds ~1000 RPM warm-up and verifies oil pressure >= 25 psi within 26 s (POH 30 s max)."""

    def __init__(self, name: str = "VerifyOilPressure", timeout_s: float = 26.0) -> None:
        super().__init__(name)
        self.timeout_s = timeout_s
        self._start_t: float | None = None
        self._green_since: float | None = None
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._start_t is None:
            self._start_t = now
            self._stall_since = None
            bb.phase = "PostStartCheck"
            bb.log_event("CHECKING_OIL_PRESSURE")

        # Fail fast on unexpected post-start engine flameout/seizure
        if _engine_stalled_cue(bb):
            self._green_since = None
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= 0.35:
                bb.oil_pressure_ok = False
                bb.engine_stall_detected = True
                bb.abort_reason = "POST_START_ENGINE_STALL"
                bb.outcome = "ABORTED_ENGINE_STALL"
                bb.phase = "EmergencyShutdown"
                bb.log_event("POST_START_ENGINE_STALL_ABORT")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None

        # Keep engine smoothly near 1000 RPM while monitoring oil pressure
        err = 1000.0 - bb.sensors.tach_rpm
        bb.actuators.throttle = max(
            0.05,
            min(0.45, bb.actuators.throttle + max(-0.25, min(0.25, err * 0.0005)) * bb.dt),
        )

        if bb.sensors.oil_pressure_psi >= 25.0:
            if self._green_since is None:
                self._green_since = now
            elif now - self._green_since >= 1.0:
                bb.oil_pressure_ok = True
                bb.log_event("OIL_PRESSURE_GREEN")
                self.reset()
                self.last_status = Status.SUCCESS
                return Status.SUCCESS
        else:
            self._green_since = None

        if now - self._start_t >= self.timeout_s:
            bb.oil_pressure_ok = False
            bb.abort_reason = "LOW_OIL_PRESSURE"
            bb.outcome = "ABORTED_LOW_OIL_PRESSURE"
            bb.phase = "EmergencyShutdown"
            bb.log_event("LOW_OIL_PRESSURE_ABORT")
            self.reset()
            self.last_status = Status.FAILURE
            return Status.FAILURE

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._start_t = None
        self._green_since = None
        self._stall_since = None


class WaitEngineRunningNode(BTNode):
    """Waits `duration_s` while engine stays running; fails fast on post-start stall."""

    def __init__(self, name: str, duration_s: float) -> None:
        super().__init__(name)
        self.duration_s = duration_s
        self._start_t: float | None = None
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._start_t is None:
            self._start_t = now
            self._stall_since = None

        if _engine_stalled_cue(bb):
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= 0.35:
                bb.engine_stall_detected = True
                bb.abort_reason = "POST_START_ENGINE_STALL"
                bb.outcome = "ABORTED_ENGINE_STALL"
                bb.phase = "EmergencyShutdown"
                bb.log_event("POST_START_ENGINE_STALL_ABORT")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None

        if now - self._start_t >= self.duration_s:
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._start_t = None
        self._stall_since = None


class CarbHeatRunupCheckNode(BTNode):
    """POH 1700 RPM Carb Heat check with automatic carb-ice detection and clearing."""

    def __init__(self, name: str = "CarbHeatCheck", max_clear_s: float = 35.0) -> None:
        super().__init__(name)
        self.max_clear_s = max_clear_s
        self._stage = "INIT"
        self._t0: float | None = None
        self._rpm_ema = 0.0
        self._rough_ema = 0.0
        self._min_ch_rpm = 9999.0
        self._stable_since: float | None = None
        self._rate_sample_t: float | None = None
        self._rate_sample_rpm = 0.0
        self._rpm_rate_s = 999.0
        self._ice_suspected = False
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        rpm = bb.sensors.tach_rpm
        rough = bb.sensors.engine_roughness_g

        if self._stage == "INIT":
            self._rpm_ema = rpm
            self._rough_ema = rough
            bb.carb_heat_pre_rpm = rpm
            bb.actuators.carb_heat = True
            self._t0 = now
            self._min_ch_rpm = rpm
            self._rate_sample_t = now
            self._rate_sample_rpm = rpm
            self._rpm_rate_s = 999.0
            self._stable_since = None
            self._ice_suspected = False
            self._stall_since = None
            self._stage = "HEAT_ON"
            bb.log_event("CARB_HEAT_ON_CHECK")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Fail fast on unexpected mid-node engine stall/flameout; never declare
        # stage completion while a stall cue is active during debounce
        if _engine_stalled_cue(bb):
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= 0.35:
                bb.actuators.carb_heat = False
                bb.engine_stall_detected = True
                bb.log_event("RUNUP_ENGINE_STALL_DETECTED")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None

        # Short EMA filters suppress tachometer and accelerometer sensor noise
        alpha = bb.dt / (0.35 + bb.dt)
        self._rpm_ema += alpha * (rpm - self._rpm_ema)
        self._rough_ema += (bb.dt / (0.15 + bb.dt)) * (rough - self._rough_ema)

        assert self._t0 is not None
        assert self._rate_sample_t is not None
        if now - self._rate_sample_t >= 0.5:
            self._rpm_rate_s = abs(self._rpm_ema - self._rate_sample_rpm) / max(
                now - self._rate_sample_t, 1e-4
            )
            self._rate_sample_t = now
            self._rate_sample_rpm = self._rpm_ema

        if self._stage == "HEAT_ON":
            elapsed = now - self._t0
            if elapsed >= 0.8:
                self._min_ch_rpm = min(self._min_ch_rpm, self._rpm_ema)

            # Detect carb ice purely from observable cockpit cues:
            # 1) Smoothed roughness during melting water ingestion, OR
            # 2) Filtered RPM recovering upwards > 25 RPM above the initial carb-heat dip
            if elapsed >= 1.0 and (self._rough_ema > 0.16 or (self._rpm_ema - self._min_ch_rpm) > 25.0):
                if not self._ice_suspected:
                    self._ice_suspected = True
                    bb.carb_ice_detected = True
                    bb.log_event("CARB_ICE_DETECTED_CLEARING")

            if self._ice_suspected:
                # Hold carb heat ON until roughness subsides and smoothed RPM rate stabilizes
                if self._rough_ema < 0.09 and self._rpm_rate_s < 10.0 and elapsed >= 3.5:
                    if self._stable_since is None:
                        self._stable_since = now
                    elif now - self._stable_since >= 2.0:
                        bb.carb_heat_min_rpm = self._min_ch_rpm
                        bb.actuators.carb_heat = False
                        self._t0 = now
                        self._stage = "HEAT_OFF_VERIFY"
                        bb.log_event("CARB_ICE_CLEARED_HEAT_OFF")
                else:
                    self._stable_since = None

                if elapsed >= self.max_clear_s:
                    bb.carb_heat_min_rpm = self._min_ch_rpm
                    bb.actuators.carb_heat = False
                    self._t0 = now
                    self._stage = "HEAT_OFF_VERIFY"
                    bb.log_event("CARB_ICE_CLEAR_TIMEOUT_HEAT_OFF")
            else:
                # Nominal check: observe ~50-75 RPM drop for 3.5 s, then return COLD
                if elapsed >= 3.5:
                    bb.carb_heat_min_rpm = self._min_ch_rpm
                    bb.actuators.carb_heat = False
                    self._t0 = now
                    self._stage = "HEAT_OFF_VERIFY"

            self.last_status = Status.RUNNING
            return Status.RUNNING

        # HEAT_OFF_VERIFY: wait 2.5 s for RPM to recover with Carb Heat COLD
        if now - self._t0 >= 2.5:
            bb.carb_heat_post_rpm = self._rpm_ema
            # Even if melting was gentle, net RPM gain > 35 RPM proves ice was cleared
            if bb.carb_heat_post_rpm > bb.carb_heat_pre_rpm + 35.0:
                bb.carb_ice_detected = True
                bb.log_event("CARB_ICE_CONFIRMED_BY_RPM_RECOVERY")
            bb.log_event("CARB_HEAT_CHECK_COMPLETE")
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._t0 = None
        self._rpm_ema = 0.0
        self._rough_ema = 0.0
        self._min_ch_rpm = 9999.0
        self._stable_since = None
        self._rate_sample_t = None
        self._rate_sample_rpm = 0.0
        self._rpm_rate_s = 999.0
        self._ice_suspected = False
        self._stall_since = None


class MagnetoRunupCheckNode(BTNode):
    """POH 1700 RPM Dual Magneto Check (BOTH -> R -> BOTH -> L -> BOTH).

    Uses EMA-filtered tachometer and roughness readings so sensor noise does not
    bias measured RPM drops, while preserving immediate dead-magneto cutoff
    protection and fast unexpected-flameout abort on BOTH.

    Returns:
        SUCCESS if both drops <= 125 RPM, diff <= 50 RPM, and engine smooth.
        FAILURE if out of limits or stalled (with diagnostics written to blackboard
        so the executive decides between Plug Burnoff, Mag Fault Abort, or
        RunupFailureShutdown).
    """

    MAX_DROP_RPM = 125.0
    MAX_DIFF_RPM = 50.0

    def __init__(self, name: str = "MagnetoCheck") -> None:
        super().__init__(name)
        self._stage = "INIT"
        self._t0: float | None = None
        self._rpm_ema = 1700.0
        self._rough_ema = 0.0
        self._base_right_rpm = 1700.0
        self._base_left_rpm = 1700.0
        self._r_rpm_settled = 1700.0
        self._l_rpm_settled = 1700.0
        self._r_rough_max = 0.0
        self._l_rough_max = 0.0
        self._r_dead = False
        self._l_dead = False
        self._stall_since: float | None = None

    def _check_both_stall(self, bb: PilotBlackboard, now: float, grace_s: float) -> Status | None:
        """Detect unexpected engine flameout/seizure while magneto switch is BOTH.

        Returns FAILURE on confirmed stall, RUNNING while debouncing an active stall
        cue (preventing false stage completion), or None when running normally.
        """
        if _engine_stalled_cue(bb):
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= grace_s:
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                bb.engine_stall_detected = True
                bb.log_event("RUNUP_ENGINE_STALL_DETECTED")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None
        return None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        rpm = bb.sensors.tach_rpm
        rough = bb.sensors.engine_roughness_g

        if self._stage == "INIT":
            self._rpm_ema = rpm
            self._rough_ema = rough
            self._r_rough_max = 0.0
            self._l_rough_max = 0.0
            self._r_dead = False
            self._l_dead = False
            self._stall_since = None
            self._t0 = now
            self._stage = "SAMPLE_BASE"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Short EMA filters remove Gaussian tach/vibration noise without hiding drops
        alpha = bb.dt / (0.25 + bb.dt)
        self._rpm_ema += alpha * (rpm - self._rpm_ema)
        self._rough_ema += (bb.dt / (0.15 + bb.dt)) * (rough - self._rough_ema)

        assert self._t0 is not None
        elapsed = now - self._t0

        if self._stage == "SAMPLE_BASE":
            stall_st = self._check_both_stall(bb, now, grace_s=0.35)
            if stall_st is not None:
                return stall_st
            if elapsed >= 0.4:
                self._base_right_rpm = self._rpm_ema
                bb.baseline_runup_rpm = self._rpm_ema
                bb.actuators.magneto_switch = MagnetoPosition.RIGHT
                self._t0 = now
                self._stall_since = None
                self._stage = "TEST_RIGHT"
                bb.log_event("MAG_CHECK_RIGHT")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "TEST_RIGHT":
            self._r_rough_max = max(self._r_rough_max, self._rough_ema)
            # Immediate dead-mag guard: never let engine die completely!
            if (elapsed >= 0.35 and not bb.sensors.engine_audible_firing) or self._rpm_ema < 1050.0:
                self._r_dead = not bb.sensors.engine_audible_firing
                self._r_rpm_settled = min(self._rpm_ema, rpm)
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._stall_since = None
                self._stage = "RECOVER_BOTH_1"
                bb.log_event("MAG_RIGHT_SEVERE_DROP")
            elif elapsed >= 3.0:
                self._r_rpm_settled = self._rpm_ema
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._stall_since = None
                self._stage = "RECOVER_BOTH_1"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "RECOVER_BOTH_1":
            stall_st = self._check_both_stall(bb, now, grace_s=0.50)
            if stall_st is not None:
                return stall_st
            if elapsed >= 2.5:
                self._base_left_rpm = self._rpm_ema
                bb.actuators.magneto_switch = MagnetoPosition.LEFT
                self._t0 = now
                self._stall_since = None
                self._stage = "TEST_LEFT"
                bb.log_event("MAG_CHECK_LEFT")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "TEST_LEFT":
            self._l_rough_max = max(self._l_rough_max, self._rough_ema)
            if (elapsed >= 0.35 and not bb.sensors.engine_audible_firing) or self._rpm_ema < 1050.0:
                self._l_dead = not bb.sensors.engine_audible_firing
                self._l_rpm_settled = min(self._rpm_ema, rpm)
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._stall_since = None
                self._stage = "RECOVER_BOTH_2"
                bb.log_event("MAG_LEFT_SEVERE_DROP")
            elif elapsed >= 3.0:
                self._l_rpm_settled = self._rpm_ema
                bb.actuators.magneto_switch = MagnetoPosition.BOTH
                self._t0 = now
                self._stall_since = None
                self._stage = "RECOVER_BOTH_2"
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # RECOVER_BOTH_2: let engine stabilize on BOTH, then evaluate POH tolerances
        stall_st = self._check_both_stall(bb, now, grace_s=0.50)
        if stall_st is not None:
            return stall_st
        if elapsed < 2.0:
            self.last_status = Status.RUNNING
            return Status.RUNNING

        bb.right_mag_drop_rpm = max(0.0, self._base_right_rpm - self._r_rpm_settled)
        bb.left_mag_drop_rpm = max(0.0, self._base_left_rpm - self._l_rpm_settled)
        bb.right_mag_dead_detected = self._r_dead
        bb.left_mag_dead_detected = self._l_dead

        diff = abs(bb.left_mag_drop_rpm - bb.right_mag_drop_rpm)
        passed = (
            not self._r_dead
            and not self._l_dead
            and bb.right_mag_drop_rpm <= self.MAX_DROP_RPM
            and bb.left_mag_drop_rpm <= self.MAX_DROP_RPM
            and diff <= self.MAX_DIFF_RPM
            and self._r_rough_max < 0.22
            and self._l_rough_max < 0.22
        )

        self.reset()
        if passed:
            bb.log_event("MAG_CHECK_PASSED")
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        bb.log_event("MAG_CHECK_OUT_OF_LIMITS")
        self.last_status = Status.FAILURE
        return Status.FAILURE

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._t0 = None
        self._rpm_ema = 1700.0
        self._rough_ema = 0.0
        self._base_right_rpm = 1700.0
        self._base_left_rpm = 1700.0
        self._r_rpm_settled = 1700.0
        self._l_rpm_settled = 1700.0
        self._r_rough_max = 0.0
        self._l_rough_max = 0.0
        self._r_dead = False
        self._l_dead = False
        self._stall_since = None


class PlugBurnoffNode(BTNode):
    """POH Spark Plug Burnoff: 2100 RPM, lean to peak EGT (gauge-sensed) for 20 s, then rich."""

    def __init__(self, name: str = "PlugBurnoff", burn_duration_s: float = 20.0) -> None:
        super().__init__(name)
        self.burn_duration_s = burn_duration_s
        self._stage = "INIT"
        self._t0: float | None = None
        self._egt_ema = 0.0
        self._rpm_ema = 1700.0
        self._peak_egt = 0.0
        self._peak_mixture = 0.74
        self._last_step_t: float | None = None
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        rpm = bb.sensors.tach_rpm
        egt = bb.sensors.egt_f

        if self._stage == "INIT":
            bb.phase = "PlugBurnoff"
            bb.burnoff_attempts += 1
            bb.actuators.magneto_switch = MagnetoPosition.BOTH
            bb.actuators.carb_heat = False
            bb.actuators.mixture = 1.0
            self._t0 = now
            self._egt_ema = egt
            self._rpm_ema = rpm
            self._peak_egt = egt
            self._peak_mixture = 1.0
            self._stall_since = None
            self._stage = "SET_2100"
            bb.log_event("PLUG_BURNOFF_STARTED")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # Fail fast on unexpected mid-burnoff engine stall/flameout; hold RUNNING
        # during stall debounce so stage timers cannot declare false SUCCESS
        if _engine_stalled_cue(bb):
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= 0.35:
                bb.actuators.mixture = 1.0
                bb.actuators.carb_heat = False
                bb.engine_stall_detected = True
                bb.log_event("RUNUP_ENGINE_STALL_DETECTED")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None

        # EMA filters suppress EGT/tach sensor noise during peak-finding
        self._egt_ema += (bb.dt / (0.35 + bb.dt)) * (egt - self._egt_ema)
        self._rpm_ema += (bb.dt / (0.25 + bb.dt)) * (rpm - self._rpm_ema)

        assert self._t0 is not None
        if self._stage == "SET_2100":
            err = 2100.0 - self._rpm_ema
            bb.actuators.throttle = max(
                0.20,
                min(0.95, bb.actuators.throttle + max(-0.40, min(0.40, err * 0.0007)) * bb.dt),
            )
            if abs(err) <= 45.0 or (now - self._t0 >= 6.0):
                self._stage = "LEAN_TO_PEAK_EGT"
                self._t0 = now
                self._last_step_t = now
                self._peak_egt = self._egt_ema
                self._peak_mixture = bb.actuators.mixture
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "LEAN_TO_PEAK_EGT":
            # Hold ~2100 RPM while stepping mixture leaner every 0.75 s until smoothed EGT peaks
            err = 2100.0 - self._rpm_ema
            bb.actuators.throttle = max(
                0.20,
                min(0.95, bb.actuators.throttle + max(-0.25, min(0.25, err * 0.0004)) * bb.dt),
            )
            if self._egt_ema > self._peak_egt:
                self._peak_egt = self._egt_ema
                self._peak_mixture = bb.actuators.mixture

            assert self._last_step_t is not None
            if now - self._last_step_t >= 0.75:
                self._last_step_t = now
                # Stop leaning once smoothed EGT drops >= 12 F past peak, RPM sags, or safety floor
                if (
                    (self._peak_egt - self._egt_ema) >= 12.0
                    or bb.actuators.mixture <= 0.40
                    or self._rpm_ema < 1800.0
                ):
                    bb.actuators.mixture = min(1.0, self._peak_mixture + 0.02)
                    self._t0 = now
                    self._stage = "HOLD_BURN"
                    bb.log_event("PLUG_BURNOFF_PEAK_EGT_HOLD")
                else:
                    bb.actuators.mixture = max(0.38, bb.actuators.mixture - 0.035)
            self.last_status = Status.RUNNING
            return Status.RUNNING

        if self._stage == "HOLD_BURN":
            # Maintain 2100 RPM at peak EGT for burn_duration_s
            err = 2100.0 - self._rpm_ema
            bb.actuators.throttle = max(
                0.20,
                min(0.95, bb.actuators.throttle + max(-0.25, min(0.25, err * 0.0004)) * bb.dt),
            )
            if now - self._t0 >= self.burn_duration_s:
                bb.actuators.mixture = 1.0  # Restore FULL RICH
                self._t0 = now
                self._stage = "ENRICH_RECOVER"
                bb.log_event("PLUG_BURNOFF_COMPLETE_ENRICHING")
            self.last_status = Status.RUNNING
            return Status.RUNNING

        # ENRICH_RECOVER: return mixture to rich and wait 1.5 s before re-testing mags
        bb.actuators.mixture = 1.0
        if now - self._t0 >= 1.5:
            bb.phase = "RunupDiagnostics"
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._stage = "INIT"
        self._t0 = None
        self._last_step_t = None
        self._stall_since = None


class IdleCheckNode(BTNode):
    """POH Idle Check: pull throttle to idle stop for 2.5 s, verify stable 550-820 RPM."""

    def __init__(self, name: str = "IdleCheck") -> None:
        super().__init__(name)
        self._t0: float | None = None
        self._stall_since: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._t0 is None:
            self._t0 = now
            self._stall_since = None
            bb.actuators.throttle = 0.0
            # Keep carb heat ON during closed-throttle idle if carb ice was encountered
            bb.actuators.carb_heat = bb.carb_ice_detected
            bb.log_event("RUNUP_IDLE_CHECK")

        if _engine_stalled_cue(bb):
            if self._stall_since is None:
                self._stall_since = now
            elif now - self._stall_since >= 0.35:
                bb.actuators.carb_heat = False
                bb.engine_stall_detected = True
                bb.log_event("RUNUP_ENGINE_STALL_DETECTED")
                self.reset()
                self.last_status = Status.FAILURE
                return Status.FAILURE
            self.last_status = Status.RUNNING
            return Status.RUNNING
        self._stall_since = None

        if now - self._t0 < 2.8:
            self.last_status = Status.RUNNING
            return Status.RUNNING

        bb.idle_check_rpm = bb.sensors.tach_rpm
        bb.actuators.carb_heat = False
        ok = 500.0 <= bb.idle_check_rpm <= 850.0
        self.reset()
        if ok:
            bb.log_event("IDLE_CHECK_PASSED")
            self.last_status = Status.SUCCESS
            return Status.SUCCESS
        bb.log_event("IDLE_CHECK_FAILED")
        self.last_status = Status.FAILURE
        return Status.FAILURE

    def reset(self) -> None:
        super().reset()
        self._t0 = None
        self._stall_since = None


class WaitPropStoppedNode(BTNode):
    """Pulls mixture ICO & throttle closed, waits until tachometer reads < 30 RPM."""

    def __init__(self, name: str = "MixtureIcoWaitPropStop", timeout_s: float = 15.0) -> None:
        super().__init__(name)
        self.timeout_s = timeout_s
        self._t0: float | None = None

    def tick(self, bb: PilotBlackboard) -> Status:
        now = bb.sensors.sim_time_s
        if self._t0 is None:
            self._t0 = now
            bb.actuators.throttle = 0.0
            bb.actuators.mixture = 0.0
            bb.actuators.carb_heat = False
            bb.log_event("MIXTURE_ICO")

        if bb.sensors.tach_rpm < 30.0 or (now - self._t0 >= self.timeout_s):
            self.reset()
            self.last_status = Status.SUCCESS
            return Status.SUCCESS

        self.last_status = Status.RUNNING
        return Status.RUNNING

    def reset(self) -> None:
        super().reset()
        self._t0 = None


def build_shutdown_tree(name: str = "ShutdownAndSecure") -> BTNode:
    """POH Shutdown & Securing Airplane checklist."""

    def _pre_shutdown(bb: PilotBlackboard) -> Status:
        if bb.phase not in ("EmergencyShutdown", "TaxiAbortToRamp"):
            bb.phase = "ShutdownAndSecure"
        bb.active_checklist = "ShutdownAndSecure"
        bb.actuators.parking_brake = True
        bb.actuators.left_brake = 0.0
        bb.actuators.right_brake = 0.0
        bb.actuators.avionics_master = False
        bb.actuators.pitot_heat = False
        bb.actuators.landing_light = False
        bb.actuators.taxi_light = False
        bb.actuators.nav_lights = False
        bb.actuators.strobe_lights = False
        bb.log_event("AVIONICS_AND_LIGHTS_OFF")
        return Status.SUCCESS

    def _secure_switches(bb: PilotBlackboard) -> Status:
        bb.actuators.magneto_switch = MagnetoPosition.OFF
        bb.actuators.beacon_light = False
        bb.actuators.master_alt = False
        bb.actuators.master_bat = False
        bb.actuators.flaps_detent_deg = 0
        if bb.outcome == "IN_PROGRESS":
            bb.outcome = "SHUTDOWN_COMPLETE"
        bb.log_event("SHUTDOWN_COMPLETE")
        return Status.SUCCESS

    return Sequence(
        name,
        [
            Action("PreShutdownSwitchesOff", _pre_shutdown),
            WaitPropStoppedNode("MixtureIcoWaitPropStop"),
            Action("SecureMagsAndMasterOff", _secure_switches),
        ],
        memory=True,
    )


def build_cold_start_tree(extra_prime_strokes: int = 0) -> BTNode:
    """POH Cold-and-Dark Before-Start + Normal Start with automatic Flooded-Start Recovery."""

    def _before_start_config(bb: PilotBlackboard) -> Status:
        bb.phase = "ColdAndDark"
        bb.active_checklist = "ColdAndDarkStartup"
        bb.actuators.parking_brake = True
        bb.actuators.left_brake = 0.0
        bb.actuators.right_brake = 0.0
        bb.actuators.avionics_master = False  # Strictly OFF during engine start!
        bb.actuators.pitot_heat = False
        bb.actuators.landing_light = False
        bb.actuators.taxi_light = False
        bb.actuators.nav_lights = False
        bb.actuators.strobe_lights = False
        bb.actuators.carb_heat = False
        bb.actuators.flaps_detent_deg = 0
        bb.actuators.fuel_selector = FuelSelector.BOTH
        bb.actuators.throttle = 0.0
        bb.actuators.mixture = 0.0
        bb.actuators.magneto_switch = MagnetoPosition.OFF
        bb.actuators.master_bat = True
        bb.actuators.master_alt = True
        bb.actuators.beacon_light = True
        bb.log_event("BEFORE_START_CHECKLIST_SET")
        return Status.SUCCESS

    def _check_bus_and_fuel(bb: PilotBlackboard) -> bool:
        return (
            bb.sensors.bus_voltage_v >= 21.0
            and (bb.sensors.fuel_left_gal + bb.sensors.fuel_right_gal) > 2.0
        )

    def _mark_preflight_abort(bb: PilotBlackboard) -> Status:
        bb.abort_reason = "PREFLIGHT_BUS_OR_FUEL_FAIL"
        bb.outcome = "ABORTED_PREFLIGHT"
        bb.phase = "EmergencyShutdown"
        bb.log_event("PREFLIGHT_BUS_OR_FUEL_ABORT")
        return Status.SUCCESS

    def _mark_start_failed(bb: PilotBlackboard) -> Status:
        bb.abort_reason = "ENGINE_START_FAILED"
        bb.outcome = "ABORTED_START_FAILURE"
        bb.phase = "EmergencyShutdown"
        bb.log_event("ENGINE_START_ABORT")
        return Status.SUCCESS

    start_selector = Selector(
        "StartOrFloodedRecovery",
        [
            NormalCrankNode("NormalCrank", max_crank_s=5.0),
            FloodedStartRecoveryNode("FloodedStartRecovery", max_purge_s=9.0),
            Sequence(
                "AbortStart",
                [Action("MarkStartAbort", _mark_start_failed), build_shutdown_tree("StartAbortShutdown")],
                memory=True,
            ),
        ],
        memory=True,
    )

    return Sequence(
        "ColdAndDarkStartup",
        [
            Action("ConfigureBeforeStart", _before_start_config),
            WaitDuration("WaitBusSettle", 0.2),
            Selector(
                "PreflightCheckOrAbort",
                [
                    Sequence(
                        "PreflightNominal",
                        [
                            Condition("VerifyBusAndFuel", _check_bus_and_fuel),
                            PrimeEngineNode("PrimeEngine", extra_strokes=extra_prime_strokes),
                            start_selector,
                        ],
                        memory=True,
                    ),
                    Sequence(
                        "PreflightAbort",
                        [
                            Action("MarkPreflightAbort", _mark_preflight_abort),
                            build_shutdown_tree("PreflightAbortShutdown"),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            ),
        ],
        memory=True,
    )


def build_post_start_tree() -> BTNode:
    """Post-start oil-pressure check (aborts to shutdown < 30s on failure), then avionics ON."""

    def _enable_avionics(bb: PilotBlackboard) -> Status:
        bb.actuators.avionics_master = True
        bb.log_event("AVIONICS_MASTER_ON")
        return Status.SUCCESS

    return Selector(
        "PostStartOrAbort",
        [
            Sequence(
                "PostStartNominal",
                [
                    PostStartOilPressureCheck("VerifyOilPressure", timeout_s=26.0),
                    Action("EnableAvionicsAfterStart", _enable_avionics),
                    WaitEngineRunningNode("WaitAvionicsAndGyros", 2.0),
                ],
                memory=True,
            ),
            build_shutdown_tree("PostStartAbortShutdown"),
        ],
        memory=True,
    )


def build_runup_tree() -> BTNode:
    """POH 1700 RPM Run-Up Diagnostics: Carb Heat, Mags, Burnoff vs. Abort, Systems, Idle."""

    def _enter_runup(bb: PilotBlackboard) -> Status:
        bb.phase = "RunupDiagnostics"
        bb.active_checklist = "RunupDiagnostics"
        bb.engine_stall_detected = False
        bb.actuators.parking_brake = True
        bb.actuators.left_brake = 0.85
        bb.actuators.right_brake = 0.85
        bb.actuators.aileron = 0.0
        bb.actuators.elevator = 0.0
        bb.actuators.rudder = 0.0
        bb.actuators.mixture = 1.0
        bb.actuators.fuel_selector = FuelSelector.BOTH
        bb.actuators.carb_heat = False
        bb.log_event("RUNUP_INITIATED")
        return Status.SUCCESS

    def _can_attempt_burnoff(bb: PilotBlackboard) -> bool:
        # Only attempt burnoff if engine hasn't stalled, neither mag is completely dead
        # (loss of all spark), and we haven't already tried a burnoff
        return (
            bb.burnoff_attempts == 0
            and not bb.engine_stall_detected
            and not bb.left_mag_dead_detected
            and not bb.right_mag_dead_detected
        )

    def _mark_mag_abort(bb: PilotBlackboard) -> Status:
        bb.phase = "TaxiAbortToRamp"
        bb.abort_reason = "PERSISTENT_MAG_FAULT"
        bb.outcome = "ABORTED_MAG_FAULT"
        bb.log_event("PERSISTENT_MAG_FAULT_ABORT")
        return Status.SUCCESS

    def _verify_gauges(bb: PilotBlackboard) -> bool:
        return (
            bb.sensors.oil_pressure_psi >= 25.0
            and bb.sensors.vacuum_inhg >= 4.2
            and bb.sensors.bus_voltage_v >= 26.0
        )

    def _mark_runup_passed(bb: PilotBlackboard) -> Status:
        bb.runup_passed = True
        bb.actuators.left_brake = 0.0
        bb.actuators.right_brake = 0.0
        bb.log_event("RUNUP_PASSED")
        if not bb.shutdown_after_runup:
            bb.phase = "HoldShort"
            bb.outcome = "READY_FOR_TAKEOFF"
        return Status.SUCCESS

    # Magneto check with automatic fouled-plug burnoff + re-test, else abort to ramp
    mag_branch = Selector(
        "MagCheckWithBurnoff",
        [
            MagnetoRunupCheckNode("InitialMagnetoCheck"),
            Sequence(
                "BurnoffAndRetest",
                [
                    Condition("EligibleForPlugBurnoff", _can_attempt_burnoff),
                    PlugBurnoffNode("HighRpmLeanBurnoff", burn_duration_s=20.0),
                    SetTargetRpm("ReturnTo1700ForRetest", target_rpm=1700.0, hold_s=1.5),
                    MagnetoRunupCheckNode("PostBurnoffMagnetoRetest"),
                ],
                memory=True,
            ),
            Sequence(
                "PersistentMagFaultAbort",
                [
                    Condition("NotEngineStall", lambda bb: not bb.engine_stall_detected),
                    Action("DeclareMagAbort", _mark_mag_abort),
                    build_shutdown_tree("MagAbortShutdown"),
                ],
                memory=True,
            ),
        ],
        memory=True,
    )

    def _mark_sys_abort(bb: PilotBlackboard) -> Status:
        if bb.engine_stall_detected:
            bb.phase = "EmergencyShutdown"
            bb.abort_reason = "RUNUP_ENGINE_STALL"
            bb.outcome = "ABORTED_ENGINE_STALL"
            bb.log_event("RUNUP_ENGINE_STALL_ABORT")
        else:
            bb.phase = "TaxiAbortToRamp"
            bb.abort_reason = "RUNUP_SYSTEM_FAULT"
            bb.outcome = "ABORTED_SYSTEM_FAULT"
            bb.log_event("RUNUP_SYSTEM_FAULT_ABORT")
        return Status.SUCCESS

    nominal_post_mag = Selector(
        "PostMagChecksOrAbort",
        [
            Sequence(
                "PostMagChecks",
                [
                    Condition("NotAbortedDuringMagCheck", lambda bb: bb.abort_reason is None),
                    Condition("VerifyVacuumOilVolts", _verify_gauges),
                    IdleCheckNode("IdleCheck"),
                    SetTargetRpm("Restore1000Rpm", target_rpm=1000.0, hold_s=1.0),
                    Action("MarkRunupPassed", _mark_runup_passed),
                ],
                memory=True,
            ),
            Sequence(
                "SystemFaultAbort",
                [
                    Action("DeclareSystemAbort", _mark_sys_abort),
                    build_shutdown_tree("SystemAbortShutdown"),
                ],
                memory=True,
            ),
        ],
        memory=True,
    )

    def _suspect_carb_ice_on_low_power(bb: PilotBlackboard) -> Status:
        bb.log_event("LOW_RUNUP_POWER_CHECKING_CARB_HEAT")
        return Status.SUCCESS

    runup_sequence = Sequence(
        "RunupDiagnostics",
        [
            Action("EnterRunupConfig", _enter_runup),
            # If severe carb ice prevents reaching 1700 RPM initially, proceed straight
            # into CarbHeatCheck to melt it before re-trimming to 1700 RPM (unless stalled)
            Selector(
                "Set1700OrSuspectCarbIce",
                [
                    SetTargetRpm("Set1700RpmInitial", target_rpm=1700.0, hold_s=1.5, timeout_s=10.0),
                    Sequence(
                        "SuspectCarbIceIfRunning",
                        [
                            Condition("EngineNotStalled", lambda bb: not bb.engine_stall_detected),
                            Action("LowPowerSuspectCarbIce", _suspect_carb_ice_on_low_power),
                        ],
                        memory=True,
                    ),
                ],
                memory=True,
            ),
            CarbHeatRunupCheckNode("CarbHeatCheck"),
            # Re-trim to 1700 RPM in case clearing carb ice raised RPM significantly
            SetTargetRpm("ReTrim1700AfterCarbHeat", target_rpm=1700.0, hold_s=1.2),
            mag_branch,
            Selector(
                "FinishOrAlreadyAborted",
                [
                    Condition("AlreadyAborted", lambda bb: bb.abort_reason is not None),
                    nominal_post_mag,
                ],
                memory=True,
            ),
        ],
        memory=True,
    )

    return Selector(
        "RunupOrAbortShutdown",
        [
            runup_sequence,
            Sequence(
                "RunupFailureShutdown",
                [
                    Action("DeclareRunupAbort", _mark_sys_abort),
                    build_shutdown_tree("RunupAbortShutdown"),
                ],
                memory=True,
            ),
        ],
        memory=True,
    )


def build_phase1_ground_mission_tree(
    extra_prime_strokes: int = 0,
    shutdown_after_runup: bool = False,
) -> BTNode:
    """Complete Phase 1 ground operations executive:
    Cold-and-Dark -> Startup (or Flooded Recovery) -> Post-Start Oil Check (or Abort)
    -> 1700 RPM Run-Up (Carb Ice, Mag Check, Fouled-Plug Burnoff vs. Abort)
    -> Optional Shutdown & Secure.
    """

    def _should_shutdown(bb: PilotBlackboard) -> bool:
        return bb.shutdown_after_runup or shutdown_after_runup

    steps: list[BTNode] = [
        build_cold_start_tree(extra_prime_strokes=extra_prime_strokes),
        Selector(
            "PostStartGate",
            [
                Condition("AbortedInStart", lambda bb: bb.abort_reason is not None),
                build_post_start_tree(),
            ],
            memory=True,
        ),
        Selector(
            "RunupGate",
            [
                Condition("AbortedBeforeRunup", lambda bb: bb.abort_reason is not None),
                build_runup_tree(),
            ],
            memory=True,
        ),
        Selector(
            "OptionalShutdownGate",
            [
                Condition("SkipShutdown", lambda bb: (bb.abort_reason is not None) or (not _should_shutdown(bb))),
                build_shutdown_tree("MissionShutdownAndSecure"),
            ],
            memory=True,
        ),
    ]

    return Timeout(
        "Phase1GroundMissionTimeout",
        Sequence("Phase1GroundMission", steps, memory=True),
        duration_s=240.0,
    )
