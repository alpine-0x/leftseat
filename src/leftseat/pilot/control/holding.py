"""Zero-Cheat FAA AIM 5-3-8 Holding Pattern Entry & Wind-Corrected Racetrack Controller.

Supports:
- Standard RIGHT-turn and non-standard LEFT-turn holding patterns
- Exact AIM 5-3-8 70-deg Teardrop / 110-deg Parallel / 180-deg Direct entry selection
- Wind-corrected outbound crab (3x inbound WCA, capped +-30 deg) & wind-compensated leg timing
- Both WAAS GPS fix holds and GPS-denied raw VOR/DME station holds
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import (
    KT_TO_MPS,
    MPS_TO_KT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM
from leftseat.core.procedures import HoldingPattern
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState


def select_hold_entry(
    track_true_deg: float,
    inbound_course_true_deg: float,
    turn_direction: str = "RIGHT",
) -> str:
    """Select FAA AIM 5-3-8 holding pattern entry: `"DIRECT"`, `"PARALLEL"`, or `"TEARDROP"`.

    For a standard RIGHT-turn hold (holding side to the RIGHT of inbound / LEFT of outbound):
    - Teardrop (Sector 2, 70 deg): arrival track within `[-70, 0]` deg relative to outbound course
      (aircraft crosses fix heading into the protected holding side)
    - Parallel (Sector 1, 110 deg): arrival track within `(0, +110]` deg relative to outbound course
      (aircraft crosses fix into the non-holding side and parallels outbound)
    - Direct (Sector 3, 180 deg): remaining 180-deg sector (`> +110` or `< -70` deg)

    For a non-standard LEFT-turn hold, the Teardrop and Parallel sectors mirror cleanly.
    """
    outbound_deg = wrap_360(inbound_course_true_deg + 180.0)
    rel = heading_diff_deg(track_true_deg, outbound_deg)
    signed_rel = rel if turn_direction.strip().upper() != "LEFT" else -rel

    if -70.0 <= signed_rel <= 0.0:
        return "TEARDROP"
    if 0.0 < signed_rel <= 110.0:
        return "PARALLEL"
    return "DIRECT"


@dataclass(slots=True)
class HoldingStatus:
    """Diagnostic telemetry from one 60 Hz holding-pattern control cycle."""

    subphase: str
    entry_type: str
    circuits_completed: int
    established: bool
    dist_to_fix_nm: float
    leg_elapsed_s: float
    exit_ready: bool


class HoldingPatternController:
    """60 Hz Zero-Cheat AIM 5-3-8 Holding Pattern Entry & Racetrack Controller."""

    def __init__(
        self,
        hold: HoldingPattern,
        airport: Airport,
        tecs: TECSController,
        lateral: L1LateralController,
        target_alt_msl_ft: float | None = None,
        hold_ias_kt: float = 85.0,
        approach_mixture: float = 1.0,
    ) -> None:
        self.hold = hold
        self.airport = airport
        self.tecs = tecs
        self.lateral = lateral
        self.target_alt_msl_ft = (
            hold.min_alt_msl_ft if target_alt_msl_ft is None else max(hold.min_alt_msl_ft, target_alt_msl_ft)
        )
        self.hold_ias_kt = hold_ias_kt
        self.approach_mixture = max(0.55, min(1.0, approach_mixture))

        self.turn_sign = -1.0 if hold.turn_direction.strip().upper() == "LEFT" else 1.0
        self.inbound_true = wrap_360(hold.inbound_course_true_deg)
        self.outbound_true = wrap_360(self.inbound_true + 180.0)

        # Precompute inbound segment endpoints in local reference frame (4 nm back -> fix)
        ue, un = heading_to_unit_en(self.inbound_true)
        in_start_lat, in_start_lon = enu_to_latlon(
            -4.0 * M_PER_NM * ue,
            -4.0 * M_PER_NM * un,
            hold.fix_lat_deg,
            hold.fix_lon_deg,
        )
        self._in_start_lat = in_start_lat
        self._in_start_lon = in_start_lon

        self._subphase = "ENROUTE_TO_FIX"
        self._entry_type = ""
        self._circuits_completed = 0
        self._established = False
        self._leg_timer_s = 0.0
        self._abeam_passed = False
        self._prev_vor_tf = "OFF"
        self._vor_cdi_int = 0.0
        self._prev_vor_cdi = 0.0
        self._vor_cdi_rate = 0.0

    @property
    def subphase(self) -> str:
        return self._subphase

    @property
    def entry_type(self) -> str:
        return self._entry_type

    @property
    def circuits_completed(self) -> int:
        return self._circuits_completed

    @property
    def established(self) -> bool:
        return self._established

    def reset(self) -> None:
        self._subphase = "ENROUTE_TO_FIX"
        self._entry_type = ""
        self._circuits_completed = 0
        self._established = False
        self._leg_timer_s = 0.0
        self._abeam_passed = False
        self._prev_vor_tf = "OFF"
        self._vor_cdi_int = 0.0
        self._prev_vor_cdi = 0.0
        self._vor_cdi_rate = 0.0

    def _compute_wind_corrections(self, est: EstimatedState) -> tuple[float, float]:
        """Compute (outbound_crab_deg, target_outbound_time_s) from estimated wind."""
        v_tas_mps = max(32.0, self.hold_ias_kt * KT_TO_MPS)
        ue, un = heading_to_unit_en(self.inbound_true)
        re, rn = un, -ue
        # Crosswind from right of inbound pushes aircraft left -> +WCA crabs right on inbound
        w_cross_in = est.wind_east_mps * re + est.wind_north_mps * rn
        w_along_in = est.wind_east_mps * ue + est.wind_north_mps * un  # + = tailwind on inbound
        sin_wca = max(-0.45, min(0.45, -w_cross_in / v_tas_mps))
        inbound_wca_deg = math.degrees(math.asin(sin_wca))
        # AIM 5-3-8: apply 3x inbound wind correction angle on outbound leg (capped +-30 deg)
        outbound_wca_deg = max(-30.0, min(30.0, -3.0 * inbound_wca_deg))

        # Wind-compensated outbound timing so inbound leg runs ~leg_time_s (60 s nominal)
        headwind_in_kt = -w_along_in * MPS_TO_KT
        # Positive headwind on inbound => shorten outbound leg (~1 s per kt headwind)
        target_out_s = max(35.0, min(85.0, self.hold.leg_time_s - 0.85 * headwind_in_kt))
        return outbound_wca_deg, target_out_s

    def _turn_toward_heading(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target_hdg_deg: float,
        forced_turn_sign: float | None,
        max_bank_deg: float,
    ) -> float:
        """Command heading turn, optionally enforcing left/right turn direction for large turns."""
        ref = est.heading_true_deg
        err = heading_diff_deg(target_hdg_deg, ref)
        if forced_turn_sign is not None and abs(err) > 45.0:
            # Force direction while far from target so 180-deg turns always stay on protected holding side
            bank_cmd = forced_turn_sign * max_bank_deg
            self.lateral.apply_bank_and_yaw(est, actuators, dt, bank_cmd, max_bank_deg=max_bank_deg)
        else:
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=target_hdg_deg,
                use_track=False,
                max_bank_deg=max_bank_deg,
            )
        return abs(err)

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        exit_requested: bool = False,
    ) -> HoldingStatus:
        """Advance holding pattern entry & wind-corrected racetrack by one 60 Hz cycle."""
        dt = max(1e-4, dt)
        use_vor_nav = (
            (self.hold.nav_source == "VOR" or not est.gps_valid)
            and self.hold.vor_freq_mhz is not None
        )
        if self.hold.vor_freq_mhz is not None:
            actuators.nav_freq_mhz = self.hold.vor_freq_mhz
            actuators.obs_deg = self.hold.inbound_course_mag_deg

        actuators.parking_brake = False
        actuators.carb_heat = est.alt_msl_ft > self.target_alt_msl_ft + 250.0
        actuators.mixture = self.approach_mixture
        if (not est.flaps_inoperable) and (est.bus_voltage_v >= 16.0 or est.avionics_powered):
            actuators.flaps_detent_deg = 0

        # Position relative to holding fix in fix-local frame aligned with inbound course
        ac_lat, ac_lon = est.lat_deg, est.lon_deg
        e_fix, n_fix = latlon_to_enu_m(ac_lat, ac_lon, self.hold.fix_lat_deg, self.hold.fix_lon_deg)
        ue, un = heading_to_unit_en(self.inbound_true)
        re, rn = un, -ue
        along_fix_m = e_fix * ue + n_fix * un  # Negative approaching fix inbound, 0 abeam fix
        cross_fix_m = e_fix * re + n_fix * rn  # +right of inbound (holding side for RIGHT hold)
        dist_fix_m = math.hypot(e_fix, n_fix)
        dist_fix_nm = (
            est.dme_nm
            if (use_vor_nav and est.vor_valid and not est.gps_valid and est.dme_nm > 0.0)
            else (dist_fix_m / M_PER_NM)
        )

        # Update VOR CDI rate when tracking VOR
        if est.vor_valid:
            raw_r = (est.vor_cdi_dots - self._prev_vor_cdi) / dt
            self._prev_vor_cdi = est.vor_cdi_dots
            self._vor_cdi_rate += (dt / (0.45 + dt)) * (max(-3.0, min(3.0, raw_r)) - self._vor_cdi_rate)

        vor_flipped_to_from = (
            use_vor_nav
            and est.vor_valid
            and self._prev_vor_tf == "TO"
            and est.vor_to_from == "FROM"
            and dist_fix_nm < 1.2
        )
        if est.vor_valid:
            self._prev_vor_tf = est.vor_to_from

        max_bank = 15.0 if est.partial_panel_active else 21.0
        outbound_wca_deg, target_out_s = self._compute_wind_corrections(est)
        outbound_hdg_deg = wrap_360(self.outbound_true + outbound_wca_deg)
        exit_ready = False

        # --- HOLD STATE MACHINE ---
        if self._subphase == "ENROUTE_TO_FIX":
            brg_fix = bearing_deg(ac_lat, ac_lon, self.hold.fix_lat_deg, self.hold.fix_lon_deg)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=brg_fix,
                use_track=est.gps_valid,
                max_bank_deg=max_bank,
            )
            at_fix = (dist_fix_m <= 480.0) or vor_flipped_to_from
            if at_fix:
                arr_trk = est.track_true_deg if est.groundspeed_kt > 15.0 else est.heading_true_deg
                self._entry_type = select_hold_entry(
                    arr_trk, self.inbound_true, self.hold.turn_direction
                )
                self._leg_timer_s = 0.0
                self._abeam_passed = False
                if self._entry_type == "TEARDROP":
                    self._subphase = "ENTRY_TEARDROP"
                elif self._entry_type == "PARALLEL":
                    self._subphase = "ENTRY_PARALLEL"
                else:
                    self._subphase = "TURN_OUTBOUND"

        elif self._subphase == "ENTRY_TEARDROP":
            # Fly 30 deg into the holding side of outbound course for leg_time_s, then turn in hold direction
            td_hdg = wrap_360(self.outbound_true - self.turn_sign * 30.0 + 0.5 * outbound_wca_deg)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=td_hdg,
                use_track=False,
                max_bank_deg=max_bank,
            )
            self._leg_timer_s += dt
            leg_done = (
                (self.hold.leg_length_nm is not None and dist_fix_nm >= self.hold.leg_length_nm)
                or (self.hold.leg_length_nm is None and self._leg_timer_s >= target_out_s)
                or (self._leg_timer_s >= 90.0)
            )
            if leg_done:
                self._subphase = "TURN_INBOUND"
                self._leg_timer_s = 0.0

        elif self._subphase == "ENTRY_PARALLEL":
            # Fly outbound heading on non-holding side for leg_time_s, then turn OPPOSITE hold dir back to inbound
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=outbound_hdg_deg,
                use_track=False,
                max_bank_deg=max_bank,
            )
            self._leg_timer_s += dt
            leg_done = (
                (self.hold.leg_length_nm is not None and dist_fix_nm >= self.hold.leg_length_nm)
                or (self.hold.leg_length_nm is None and self._leg_timer_s >= target_out_s)
                or (self._leg_timer_s >= 90.0)
            )
            if leg_done:
                self._subphase = "PARALLEL_TURN_INBOUND"
                self._leg_timer_s = 0.0

        elif self._subphase == "PARALLEL_TURN_INBOUND":
            # Turn in opposite direction (-turn_sign) by ~225 deg to intercept inbound course
            intercept_hdg = wrap_360(self.inbound_true - self.turn_sign * 35.0)
            err = self._turn_toward_heading(
                est, actuators, dt, intercept_hdg, forced_turn_sign=-self.turn_sign, max_bank_deg=max_bank
            )
            if err <= 28.0:
                self._subphase = "INBOUND"
                self._leg_timer_s = 0.0

        elif self._subphase == "TURN_OUTBOUND":
            err = self._turn_toward_heading(
                est, actuators, dt, outbound_hdg_deg, forced_turn_sign=self.turn_sign, max_bank_deg=max_bank
            )
            if err <= 22.0:
                self._subphase = "OUTBOUND"
                self._leg_timer_s = 0.0
                self._abeam_passed = along_fix_m <= 150.0

        elif self._subphase == "OUTBOUND":
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=outbound_hdg_deg,
                use_track=False,
                max_bank_deg=max_bank,
            )
            if (not self._abeam_passed) and along_fix_m <= 100.0:
                self._abeam_passed = True
                self._leg_timer_s = 0.0
            if self._abeam_passed:
                self._leg_timer_s += dt
            else:
                # Fallback if geometry started well past abeam
                self._leg_timer_s += dt * 0.5

            if self.hold.leg_length_nm is not None:
                leg_done = (dist_fix_nm >= self.hold.leg_length_nm) or (self._leg_timer_s >= 110.0)
            else:
                leg_done = (self._abeam_passed and self._leg_timer_s >= target_out_s) or (
                    self._leg_timer_s >= 95.0
                )
            if leg_done:
                self._subphase = "TURN_INBOUND"
                self._leg_timer_s = 0.0

        elif self._subphase == "TURN_INBOUND":
            err = self._turn_toward_heading(
                est, actuators, dt, self.inbound_true, forced_turn_sign=self.turn_sign, max_bank_deg=max_bank
            )
            if err <= 35.0:
                self._subphase = "INBOUND"
                self._leg_timer_s = 0.0
                self._vor_cdi_int = 0.0

        else:
            # INBOUND leg: track inbound course to fix via GPS L1 or raw VOR CDI
            self._leg_timer_s += dt
            if use_vor_nav and est.vor_valid and not est.gps_valid:
                if dist_fix_nm > 0.60 and abs(est.vor_cdi_dots) < 4.9:
                    if abs(est.vor_cdi_dots) < 2.0:
                        self._vor_cdi_int = max(
                            -10.0, min(10.0, self._vor_cdi_int + 0.45 * est.vor_cdi_dots * dt)
                        )
                    delta = max(
                        -35.0,
                        min(35.0, 9.5 * est.vor_cdi_dots + 12.0 * self._vor_cdi_rate + self._vor_cdi_int),
                    )
                    tgt_hdg = wrap_360(self.inbound_true + delta)
                else:
                    # Inside cone of confusion: hold steady inbound heading
                    tgt_hdg = self.inbound_true
                self.lateral.track_heading(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_heading_true_deg=tgt_hdg,
                    use_track=False,
                    max_bank_deg=max_bank,
                )
            else:
                e1, n1 = self.airport.latlon_to_enu(self._in_start_lat, self._in_start_lon)
                e2, n2 = self.airport.latlon_to_enu(self.hold.fix_lat_deg, self.hold.fix_lon_deg)
                self.lateral.track_line(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    e1=e1,
                    n1=n1,
                    e2=e2,
                    n2=n2,
                    l1_period_s=20.0,
                    l1_damping=0.90,
                    min_l1_m=160.0,
                    max_bank_deg=max_bank,
                )

            passed_fix = (
                (dist_fix_m <= 480.0)
                or (along_fix_m >= -120.0 and abs(cross_fix_m) < 1600.0 and self._leg_timer_s > 12.0)
                or (vor_flipped_to_from and self._leg_timer_s > 10.0)
            )
            if passed_fix:
                self._established = True
                self._circuits_completed += 1
                if exit_requested:
                    exit_ready = True
                else:
                    self._subphase = "TURN_OUTBOUND"
                    self._leg_timer_s = 0.0
                    self._abeam_passed = False

        # Vertical & airspeed hold via TECS (protect Vfe if flaps stuck)
        cmd_ias = self.hold_ias_kt
        if est.flaps_deg > 12.0:
            cmd_ias = min(cmd_ias, 75.0)
        elif est.flaps_deg > 2.0:
            cmd_ias = min(cmd_ias, 98.0)
        self.tecs.step(
            est=est,
            actuators=actuators,
            dt=dt,
            target_ias_kt=cmd_ias,
            target_alt_ft=self.target_alt_msl_ft,
            min_vs_fpm=-500.0,
            max_vs_fpm=650.0,
            min_pitch_deg=-6.0,
            max_pitch_deg=10.0,
        )

        return HoldingStatus(
            subphase=self._subphase,
            entry_type=self._entry_type or "PENDING",
            circuits_completed=self._circuits_completed,
            established=self._established,
            dist_to_fix_nm=dist_fix_nm,
            leg_elapsed_s=self._leg_timer_s,
            exit_ready=exit_ready,
        )
