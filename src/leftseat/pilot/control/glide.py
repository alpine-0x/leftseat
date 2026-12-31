"""Zero-Cheat Dead-Stick Best-Glide, Slip/Flap Energy Management & Forced-Landing Controller.

Executes engine-out flight exclusively across `AvionicsSensorBus` / `CockpitActuatorBus`:
- Holds C172P best-glide airspeed Vg = 65 KIAS via TECS `engine_out=True` (zero-stall)
- High-altitude energy dissipation: high-key orbit, staged flaps (10 -> 20 -> 30 deg),
  and controlled forward slip (bank + opposite rudder) to steepen glide when high
- EFATO low-altitude straight/gentle forward landing without impossible turnbacks
- Dead-stick flare & rollout that survives both vacuum gyro loss AND pre-touchdown Master OFF
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.bus import CockpitActuatorBus
from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    bearing_deg,
    distance_m,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    project_onto_segment_m,
    wrap_360,
)
from leftseat.pilot.control.lateral import L1LateralController
from leftseat.pilot.control.tecs import TECSController
from leftseat.pilot.estimator import EstimatedState
from leftseat.pilot.planner import GlideCandidate, compute_effective_glide_ratio


@dataclass(slots=True)
class DeadStickStatus:
    """Diagnostic telemetry from one 60 Hz dead-stick glide cycle."""

    subphase: str  # "GLIDE_ENROUTE", "HIGH_KEY_ORBIT", "FINAL_GLIDE", "FLARE", "ROLLOUT", "STOPPED"
    target_site_id: str
    distance_m: float
    height_above_target_ft: float
    height_excess_ft: float
    flaps_cmd_deg: int
    forward_slip_active: bool
    touchdown_detected: bool
    stopped: bool


class DeadStickGlideController:
    """60 Hz Zero-Cheat Dead-Stick Glide, Energy Management, Flare & Rollout Controller."""

    BEST_GLIDE_KIAS = 65.0
    FINAL_FLAP_GLIDE_KIAS = 65.0
    FLARE_START_AGL_FT = 26.0

    def __init__(
        self,
        tecs: TECSController,
        lateral: L1LateralController,
        initial_agl_ft: float = 1000.0,
        wet_runway: bool = False,
    ) -> None:
        self.tecs = tecs
        self.lateral = lateral
        self.initial_agl_ft = initial_agl_ft
        self.is_efato = initial_agl_ft < 700.0
        self.wet_runway = bool(wet_runway)

        self._subphase = "GLIDE_ENROUTE"
        self._orbiting = False
        self._sturn_side = -1.0
        self._slip_active = False
        self._wow_s = 0.0
        self._flare_wow_latched = False
        self._rollout_s = 0.0
        self._flare_ele_int = 0.0
        self._flare_entry_h_ft = self.FLARE_START_AGL_FT
        self._flare_entry_vs_fpm = -850.0
        self._flare_prev_vs_fpm = -850.0
        self._flare_vs_dot_fpm_s = 0.0
        self._flare_ele_prev = 0.0
        self._rad_baro_bias_ft = 0.0
        self._tecs_seeded = False

        # Diagnostic flags for verification & telemetry
        self.forward_slip_used = False
        self.flaps_energy_mgmt_used = False
        self.high_key_orbit_used = False
        self.touchdown_detected = False

    @property
    def orbiting(self) -> bool:
        """True while executing high-key S-turn energy dissipation."""
        return self._orbiting

    def reset(self, initial_agl_ft: float = 1000.0) -> None:
        self.initial_agl_ft = initial_agl_ft
        self.is_efato = initial_agl_ft < 700.0
        self._subphase = "GLIDE_ENROUTE"
        self._orbiting = False
        self._sturn_side = -1.0
        self._slip_active = False
        self._wow_s = 0.0
        self._flare_wow_latched = False
        self._rollout_s = 0.0
        self._flare_ele_int = 0.0
        self._flare_entry_h_ft = self.FLARE_START_AGL_FT
        self._flare_entry_vs_fpm = -850.0
        self._flare_prev_vs_fpm = -850.0
        self._flare_vs_dot_fpm_s = 0.0
        self._flare_ele_prev = 0.0
        self._rad_baro_bias_ft = 0.0
        self._tecs_seeded = False
        self.forward_slip_used = False
        self.flaps_energy_mgmt_used = False
        self.high_key_orbit_used = False
        self.touchdown_detected = False

    def _site_local_frame(
        self,
        ac_lat: float,
        ac_lon: float,
        target: GlideCandidate,
    ) -> tuple[float, float, float, float]:
        """Return `(along_m, cross_m, e_ac, n_ac)` in local frame anchored at `target` threshold."""
        e_ac, n_ac = latlon_to_enu_m(ac_lat, ac_lon, target.lat_deg, target.lon_deg)
        ue, un = heading_to_unit_en(target.heading_true_deg)
        re, rn = un, -ue
        along_m = e_ac * ue + n_ac * un
        cross_m = e_ac * re + n_ac * rn
        return along_m, cross_m, e_ac, n_ac

    def step(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target: GlideCandidate,
        allow_flaps: bool = True,
    ) -> DeadStickStatus:
        """Advance dead-stick best-glide / slip-flap energy management / flare / rollout."""
        dt = max(1e-4, dt)
        if not self._tecs_seeded:
            self._tecs_seeded = True
            self.tecs.reset(
                initial_throttle=0.0,
                initial_pitch_deg=min(1.5, est.pitch_deg),
                initial_trim=actuators.elevator_trim,
            )

        ac_lat, ac_lon = est.lat_deg, est.lon_deg
        along_m, cross_m, _, _ = self._site_local_frame(ac_lat, ac_lon, target)
        aim_along_m = min(100.0, 0.25 * target.length_ft * M_PER_FT)
        dist_aim_m = math.hypot(aim_along_m - along_m, cross_m)

        # Height above target landing surface (use crisp radar altimeter when close & valid,
        # and keep baro-to-radar elevation bias synced so cutting Master BAT at 4 ft stays bumpless!)
        baro_h_ft = max(0.0, est.alt_msl_ft - target.elevation_ft - 4.4)
        if est.radar_alt_valid and (est.wheel_agl_ft < 120.0 or dist_aim_m < 1800.0):
            h_agl_ft = est.wheel_agl_ft
            self._rad_baro_bias_ft += (dt / (0.25 + dt)) * (
                (baro_h_ft - est.wheel_agl_ft) - self._rad_baro_bias_ft
            )
        else:
            h_agl_ft = max(0.0, baro_h_ft - self._rad_baro_bias_ft)

        # Effective clean glide ratio along bearing to aimpoint (windmilling vs seized & ice-aware)
        brg_aim = bearing_deg(ac_lat, ac_lon, target.lat_deg, target.lon_deg) if dist_aim_m > 10.0 else target.heading_true_deg
        base_ld = 7.7 if est.prop_windmilling else 8.8
        if est.airframe_icing_suspected:
            base_ld *= 0.78
        w_scale = max(1.0, min(1.15, est.weight_scale_factor))
        eff_best_glide_kt = self.BEST_GLIDE_KIAS * w_scale + (6.0 if est.airframe_icing_suspected else 0.0)
        eff_ld = compute_effective_glide_ratio(
            bearing_true_deg=brg_aim,
            wind_east_mps=est.wind_east_mps,
            wind_north_mps=est.wind_north_mps,
            alt_msl_ft=est.alt_msl_ft,
            oat_c=est.oat_c,
            flaps_deg=0.0,
            base_clean_ld=base_ld,
            best_glide_ias_kt=eff_best_glide_kt,
        )
        h_req_ft = (dist_aim_m * FT_PER_M) / eff_ld
        h_excess_ft = h_agl_ft - h_req_ft

        # --- TOUCHDOWN & ROLLOUT ---
        if self._subphase in ("ROLLOUT", "STOPPED"):
            return self._step_rollout(est, actuators, dt, target, dist_aim_m, h_agl_ft, h_excess_ft)

        # Physical squat switch: once wheels touch ground (even on elevated/sloping off-field
        # terrain after Master OFF drops radar altimeter), transition immediately to ROLLOUT braking.
        if est.weight_on_wheels and (h_agl_ft < 12.0 or (not est.radar_alt_valid) or self._subphase == "FLARE"):
            self._wow_s += dt
            if self._wow_s >= 0.08:
                self._subphase = "ROLLOUT"
                self.touchdown_detected = True
                self._rollout_s = 0.0
                return self._step_rollout(est, actuators, dt, target, dist_aim_m, h_agl_ft, h_excess_ft)
        else:
            self._wow_s = 0.0

        # High-density-altitude TAS/IAS compensation (only active > 4,000 ft DA like KTVL; sea level unchanged)
        t_k = max(220.0, est.oat_c + 273.15)
        p_ratio = max(0.1, 1.0 - 6.8756e-6 * max(0.0, est.alt_msl_ft)) ** 5.2559
        sigma = max(0.45, min(1.20, p_ratio * (288.15 / t_k)))
        da_scale = max(1.0, 1.0 / math.sqrt(sigma))
        eff_flare_start_agl = 29.5 if (da_scale > 1.08 and est.vsi_fpm < -550.0) else self.FLARE_START_AGL_FT

        # --- FLARE ENTRY (< 26 ft wheel AGL, or 34 ft at high DA > 4,000 ft) ---
        if self._subphase != "FLARE" and h_agl_ft <= eff_flare_start_agl:
            self._subphase = "FLARE"
            self._slip_active = False
            self._flare_entry_h_ft = max(12.0, h_agl_ft)
            vs_entry = est.flare_vs_fpm if est.radar_alt_valid else est.vsi_fpm
            self._flare_entry_vs_fpm = max(-1150.0, min(-420.0, vs_entry))
            self._flare_prev_vs_fpm = vs_entry
            self._flare_vs_dot_fpm_s = 0.0
            self._flare_ele_int = max(0.0, min(0.14, actuators.elevator))
            self._flare_ele_prev = max(0.0, actuators.elevator)

        if self._subphase == "FLARE":
            return self._step_flare(est, actuators, dt, target, dist_aim_m, h_agl_ft, h_excess_ft)

        # Subphase selection: EFATO vs Centerline-Bounded Energy S-Turns vs Final Glide
        max_bank = 14.0 if (self.is_efato or h_agl_ft < 400.0) else (15.0 if est.partial_panel_active else 20.0)
        hdg_align_err = abs(heading_diff_deg(target.heading_true_deg, est.track_true_deg))

        if self.is_efato or target.site_type in ("FORWARD_CORRIDOR", "WATER_DITCHING"):
            self._subphase = "FINAL_GLIDE"
            self._orbiting = False
        else:
            # High-altitude energy management: centerline-bounded S-turns bleed excess
            # altitude while keeping the aircraft right over the approach corridor!
            if self._orbiting:
                if h_excess_ft <= 220.0 or h_agl_ft <= 700.0 or along_m >= -2100.0:
                    self._orbiting = False
                    self._subphase = "FINAL_GLIDE"
            else:
                if (
                    dist_aim_m <= 4200.0
                    and along_m <= -2300.0
                    and h_excess_ft >= 420.0
                    and h_agl_ft >= 900.0
                ):
                    self._orbiting = True
                    self.high_key_orbit_used = True
                    self._subphase = "HIGH_KEY_ORBIT"
                elif dist_aim_m <= 4200.0 and along_m < target.length_ft * M_PER_FT * 0.85 and abs(cross_m) < 1200.0:
                    self._subphase = "FINAL_GLIDE"
                else:
                    self._subphase = "GLIDE_ENROUTE"

        # --- FLAP ENERGY MANAGEMENT (strictly < Vfe, only when field is guaranteed made!) ---
        desired_flaps = actuators.flaps_detent_deg
        if allow_flaps and (not est.flaps_inoperable) and est.bus_voltage_v >= 16.0:
            if self._subphase == "FINAL_GLIDE":
                if target.site_type != "RUNWAY" and h_agl_ft <= 165.0 and est.ias_kt < 80.0:
                    # POH Off-field forced landing: Flaps 30 deg before touchdown for minimum groundspeed
                    desired_flaps = 30
                    self.flaps_energy_mgmt_used = True
                elif h_excess_ft >= 190.0 and dist_aim_m < 2200.0 and est.ias_kt < 79.0:
                    desired_flaps = max(desired_flaps, 30)
                    self.flaps_energy_mgmt_used = True
                elif h_excess_ft >= 120.0 and dist_aim_m < 2400.0 and est.ias_kt < 80.0:
                    desired_flaps = max(desired_flaps, 20)
                    self.flaps_energy_mgmt_used = True
                elif h_excess_ft >= 65.0 and dist_aim_m < 2600.0 and est.ias_kt < 98.0:
                    desired_flaps = max(desired_flaps, 10)
                    self.flaps_energy_mgmt_used = True
                elif h_agl_ft <= 180.0 and h_excess_ft >= 20.0 and est.ias_kt < 79.0:
                    desired_flaps = max(desired_flaps, 30)
                    self.flaps_energy_mgmt_used = True
            else:
                # Keep clean (0 deg) while gliding enroute or orbiting for maximum L/D
                desired_flaps = 0
            # Vfe & airframe-icing safety guard (never exceed 10 deg flaps with wing/tail icing)
            if est.airframe_icing_suspected and desired_flaps > 10:
                desired_flaps = 10
            if est.ias_kt > 82.0 and desired_flaps > 10:
                desired_flaps = 10
            actuators.flaps_detent_deg = desired_flaps

        # --- FORWARD SLIP FOR STEEP EXCESS-ENERGY DISSIPATION ON FINAL ---
        slip_ok = (
            self._subphase == "FINAL_GLIDE"
            and actuators.flaps_detent_deg >= 20
            and h_excess_ft >= 85.0
            and h_agl_ft >= 200.0
            and dist_aim_m <= 2400.0
            and abs(cross_m) <= 130.0
            and hdg_align_err <= 22.0
        )
        if self._slip_active:
            if h_agl_ft <= 180.0 or h_excess_ft <= 35.0 or abs(cross_m) > 150.0:
                self._slip_active = False
        elif slip_ok:
            self._slip_active = True
            self.forward_slip_used = True

        # --- LONGITUDINAL BEST-GLIDE CONTROL (100% airspeed priority -> ZERO STALL!) ---
        base_ias = self.FINAL_FLAP_GLIDE_KIAS if actuators.flaps_detent_deg >= 20 else self.BEST_GLIDE_KIAS
        target_ias = base_ias * w_scale + (6.0 if est.airframe_icing_suspected else 0.0)
        if self._slip_active:
            target_ias = 63.0 * w_scale
        if est.flaps_deg > 12.0:
            target_ias = min(target_ias, 74.0)
        self.tecs.step(
            est=est,
            actuators=actuators,
            dt=dt,
            target_ias_kt=target_ias,
            engine_out=True,
            min_pitch_deg=-9.5,
            max_pitch_deg=6.0,
        )

        # --- LATERAL GUIDANCE ---
        if self._subphase == "HIGH_KEY_ORBIT":
            # Centerline-bounded S-turns (+-55 deg across extended runway centerline, |cross| <= 500 m)
            # Bleeds excess altitude rapidly without ever turning away from the runway!
            if cross_m <= -280.0:
                self._sturn_side = 1.0
            elif cross_m >= 280.0:
                self._sturn_side = -1.0
            sturn_hdg = wrap_360(target.heading_true_deg + self._sturn_side * 52.0)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=sturn_hdg,
                use_track=True,
                max_bank_deg=max_bank,
            )
        elif self._slip_active:
            # Controlled forward slip: moderate opposite rudder (+0.32) builds fuselage sideslip drag,
            # while smooth bounded aileron holds exact runway centerline track (roll ~ -6..-10 deg)!
            cross_corr = max(-14.0, min(14.0, -0.09 * cross_m))
            trk_err = heading_diff_deg(wrap_360(target.heading_true_deg + cross_corr), est.track_true_deg)
            rud_cmd = max(0.16, min(0.42, 0.30 + 0.008 * trk_err))
            ail_cmd = max(-0.14, min(0.14, -0.04 + 0.012 * trk_err - 0.020 * est.yaw_rate_dps))
            actuators.aileron = ail_cmd
            actuators.rudder = rud_cmd
        elif self._subphase == "FINAL_GLIDE" and (
            self.is_efato
            or h_agl_ft <= 220.0
            or along_m < target.length_ft * M_PER_FT * 0.85
        ):
            # Track extended landing axis cleanly onto touchdown zone
            ue, un = heading_to_unit_en(target.heading_true_deg)
            e_ac, n_ac = latlon_to_enu_m(ac_lat, ac_lon, target.lat_deg, target.lon_deg)
            rwy_len_m = max(600.0, target.length_ft * M_PER_FT)
            e1, n1 = -3000.0 * ue, -3000.0 * un
            e2, n2 = rwy_len_m * ue, rwy_len_m * un
            if self.is_efato and (along_m >= aim_along_m - 40.0 or h_agl_ft <= 120.0):
                # Never turn back toward a passed threshold during low-AGL EFATO:
                # keep wings level & fly straight ahead along the landing corridor!
                self.lateral.track_heading(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_heading_true_deg=target.heading_true_deg,
                    use_track=True,
                    max_bank_deg=10.0,
                )
            elif self.is_efato and abs(cross_m) < 90.0:
                # Direct gentle bearing to field aimpoint during low-AGL EFATO
                aim_lat, aim_lon = enu_to_latlon(aim_along_m * ue, aim_along_m * un, target.lat_deg, target.lon_deg)
                brg = bearing_deg(ac_lat, ac_lon, aim_lat, aim_lon) if dist_aim_m > 30.0 else target.heading_true_deg
                # Clamp heading change gently in low-AGL EFATO
                self.lateral.track_heading(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_heading_true_deg=brg,
                    use_track=True,
                    max_bank_deg=max_bank,
                )
            else:
                # Construct lightweight local tracking call using project_onto_segment
                al, cr, _, _ = project_onto_segment_m(e_ac, n_ac, e1, n1, e2, n2)
                la_m = max(140.0, min(320.0, 1.45 * abs(cr) + 140.0))
                la_e = e1 + (al + la_m) * ue
                la_n = n1 + (al + la_m) * un
                brg_la = wrap_360(math.degrees(math.atan2(la_e - e_ac, la_n - n_ac)))
                self.lateral.track_heading(
                    est=est,
                    actuators=actuators,
                    dt=dt,
                    target_heading_true_deg=brg_la,
                    use_track=True,
                    max_bank_deg=max_bank,
                )
        else:
            # GLIDE_ENROUTE: steer toward a clean 1.3 km final approach intercept point if well above,
            # or directly toward the landing threshold if margins are tighter.
            ue, un = heading_to_unit_en(target.heading_true_deg)
            if h_excess_ft > 280.0 and dist_aim_m > 1600.0:
                ip_lat, ip_lon = enu_to_latlon(-1350.0 * ue, -1350.0 * un, target.lat_deg, target.lon_deg)
                brg_tgt = bearing_deg(ac_lat, ac_lon, ip_lat, ip_lon)
            else:
                brg_tgt = bearing_deg(ac_lat, ac_lon, target.lat_deg, target.lon_deg)
            self.lateral.track_heading(
                est=est,
                actuators=actuators,
                dt=dt,
                target_heading_true_deg=brg_tgt,
                use_track=True,
                max_bank_deg=max_bank,
            )

        return DeadStickStatus(
            subphase=self._subphase,
            target_site_id=target.site_id,
            distance_m=dist_aim_m,
            height_above_target_ft=h_agl_ft,
            height_excess_ft=h_excess_ft,
            flaps_cmd_deg=actuators.flaps_detent_deg,
            forward_slip_active=self._slip_active,
            touchdown_detected=False,
            stopped=False,
        )

    def _step_flare(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target: GlideCandidate,
        dist_aim_m: float,
        h_agl_ft: float,
        h_excess_ft: float,
    ) -> DeadStickStatus:
        """Smooth dead-stick flare (< 26 ft AGL) resilient to vacuum loss & Master OFF."""
        actuators.throttle = 0.0
        actuators.left_brake = 0.0
        actuators.right_brake = 0.0
        actuators.parking_brake = False

        t_k = max(220.0, est.oat_c + 273.15)
        p_ratio = max(0.1, 1.0 - 6.8756e-6 * max(0.0, est.alt_msl_ft)) ** 5.2559
        sigma = max(0.45, min(1.20, p_ratio * (288.15 / t_k)))
        da_scale = max(1.0, 1.0 / math.sqrt(sigma))

        # Calibrated C172P dead-stick flare (< 26 ft wheel AGL):
        # Smooth zero-step height-scheduled roundout with phase-lead vertical-acceleration
        # damping cancels sensor lag so high-sink Flaps-30 glides arrest smoothly without ballooning.
        progress = max(0.0, min(1.0, 1.0 - h_agl_ft / self._flare_entry_h_ft))
        vs_meas_fpm = est.flare_vs_fpm if est.radar_alt_valid else est.vsi_fpm
        raw_vs_dot = max(-3000.0, min(3000.0, (vs_meas_fpm - self._flare_prev_vs_fpm) / dt))
        self._flare_prev_vs_fpm = vs_meas_fpm
        self._flare_vs_dot_fpm_s += min(1.0, dt / 0.14) * (raw_vs_dot - self._flare_vs_dot_fpm_s)
        vs_pred_fpm = vs_meas_fpm + 0.52 * self._flare_vs_dot_fpm_s

        vs_target_fpm = (-60.0 if da_scale > 1.08 else -100.0) + (self._flare_entry_vs_fpm + (60.0 if da_scale > 1.08 else 100.0)) * ((1.0 - progress) ** 1.15)
        vs_err_fpm = vs_target_fpm - vs_pred_fpm

        if vs_err_fpm > 0.0:
            self._flare_ele_int = max(0.0, min(0.32 if da_scale > 1.08 else 0.26, self._flare_ele_int + 0.00022 * vs_err_fpm * dt))
            ele_p = 0.00038 * vs_err_fpm
        else:
            self._flare_ele_int = max(0.0, self._flare_ele_int + 0.00030 * vs_err_fpm * dt)
            ele_p = 0.00042 * vs_err_fpm
        ele_ff = 0.05 + 0.22 * (progress ** 1.15)
        ele_cmd = ele_ff + ele_p + self._flare_ele_int

        # Smooth height-scheduled ceiling + anti-balloon guard + rate limiter
        # High-DA (>4,000 ft DA) boost helps arrest high-TAS sink without altering sea-level EFATO!
        da_ele_boost = 0.21 if da_scale > 1.08 else 0.0

        ele_cap = (0.16 + da_ele_boost) + (0.14 + 0.5 * da_ele_boost) * progress
        if vs_pred_fpm > 10.0:
            ele_cap = min(ele_cap, -0.08 if da_scale > 1.08 else 0.08)
        elif vs_pred_fpm > -180.0:
            ele_cap = min(ele_cap, 0.22 if da_scale > 1.08 else 0.20)
        if est.stall_warning:
            ele_cap = min(ele_cap, 0.22)
        if self._wow_s > 0.0:
            ele_cap = min(ele_cap, 0.0)
        ele_floor = -0.12 if (da_scale > 1.08 and vs_pred_fpm > 140.0 and h_agl_ft > 7.5) else 0.0
        ele_target = max(ele_floor, min(ele_cap, ele_cmd))
        ele_up_rate = 0.65 if da_scale > 1.08 else 0.38
        ele_down_rate = 0.90 if self._wow_s > 0.0 else 0.55
        ele_limited = max(
            self._flare_ele_prev - ele_down_rate * dt,
            min(self._flare_ele_prev + ele_up_rate * dt, ele_target),
        )
        self._flare_ele_prev = ele_limited
        actuators.elevator = ele_limited

        # Wings-level lateral stabilization during flare
        hdg_err = heading_diff_deg(target.heading_true_deg, est.heading_true_deg)
        rud_cmd = max(-0.30, min(0.30, 0.04 * hdg_err - 0.055 * est.yaw_rate_dps))
        if est.turn_coord_powered or not est.partial_panel_active:
            self.lateral.apply_bank_and_yaw(
                est=est,
                actuators=actuators,
                dt=dt,
                bank_cmd_deg=0.0,
                max_bank_deg=4.0,
                rudder_override=rud_cmd,
            )
        else:
            # Master OFF final 1.5 s: gentle dihedral-stable neutral aileron + rudder alignment
            actuators.aileron = 0.0
            actuators.rudder = rud_cmd

        return DeadStickStatus(
            subphase="FLARE",
            target_site_id=target.site_id,
            distance_m=dist_aim_m,
            height_above_target_ft=h_agl_ft,
            height_excess_ft=h_excess_ft,
            flaps_cmd_deg=actuators.flaps_detent_deg,
            forward_slip_active=False,
            touchdown_detected=False,
            stopped=False,
        )

    def _step_rollout(
        self,
        est: EstimatedState,
        actuators: CockpitActuatorBus,
        dt: float,
        target: GlideCandidate,
        dist_aim_m: float,
        h_agl_ft: float,
        h_excess_ft: float,
    ) -> DeadStickStatus:
        """Firm dead-stick rollout braking to a complete stop (works with or without GPS/Master)."""
        self._rollout_s += dt
        actuators.throttle = 0.0
        if not est.weight_on_wheels:
            # Keep nose from ballooning if climbing, yet smoothly re-flare if settling into valley/runway
            vs_chk = est.flare_vs_fpm if est.radar_alt_valid else est.vsi_fpm
            if vs_chk > -60.0 or est.pitch_deg > 11.5:
                actuators.elevator = -0.06 if est.pitch_deg > 4.0 else 0.0
            elif vs_chk < -200.0:
                actuators.elevator = max(0.0, min(0.55, -0.00085 * vs_chk))
            else:
                actuators.elevator = 0.12
        elif self._rollout_s < 3.5 and est.pitch_deg < 6.0:
            actuators.elevator = 0.08
        else:
            actuators.elevator = 0.0
        actuators.aileron = 0.0

        if target.site_type == "RUNWAY" and est.valid_position:
            _, cross_m, _, _ = self._site_local_frame(est.lat_deg, est.lon_deg, target)
            v_mps = max(4.0, est.groundspeed_mps)
            ct_corr_deg = max(-14.0, min(14.0, math.degrees(math.atan2(0.55 * cross_m, v_mps + 4.0))))
        else:
            ct_corr_deg = 0.0
        hdg_err = heading_diff_deg(target.heading_true_deg, est.heading_true_deg) - ct_corr_deg
        actuators.rudder = max(-0.65, min(0.65, 0.065 * hdg_err - 0.035 * est.yaw_rate_dps))

        # Determine if stopped using GPS groundspeed (when avionics on) OR mechanical pitot ASI + timer
        spd_low = (
            (est.valid_position and est.groundspeed_kt <= 1.2)
            or ((not est.valid_position) and est.raw_pitot_ias_kt <= 8.0 and self._rollout_s >= 7.0)
            or (self._rollout_s >= 14.0)
        )
        if spd_low and self._rollout_s >= 1.5:
            actuators.left_brake = 0.0
            actuators.right_brake = 0.0
            actuators.parking_brake = True
            self._subphase = "STOPPED"
        else:
            actuators.parking_brake = False
            if self.wet_runway:
                # Slip-guarded progressive braking + aerodynamic back-pressure on wet slick runway (mu=0.42)
                if est.weight_on_wheels and est.groundspeed_kt > 12.0:
                    actuators.elevator = max(actuators.elevator, 0.42)
                brk = 0.45 if est.groundspeed_kt > 28.0 else 0.62
            else:
                brk = 0.75
            actuators.left_brake = brk
            actuators.right_brake = brk

        return DeadStickStatus(
            subphase=self._subphase,
            target_site_id=target.site_id,
            distance_m=dist_aim_m,
            height_above_target_ft=0.0,
            height_excess_ft=0.0,
            flaps_cmd_deg=actuators.flaps_detent_deg,
            forward_slip_active=False,
            touchdown_detected=True,
            stopped=(self._subphase == "STOPPED"),
        )
