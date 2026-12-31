"""Zero-cheat 60 Hz avionics state estimator & fault-isolating voter for LeftSeat.

Consumes ONLY `AvionicsSensorBus` and published `Airport` chart parameters.
Fuses 10 Hz noisy WAAS GPS with 60 Hz dead-reckoning for sub-meter taxi precision,
extracts low-lag vertical speed from baro/radar altimeters for TECS & flare,
estimates local wind from FIS-B METAR and in-flight air/ground velocity triangles,
and runs independent physical fault-isolation voters for:
- `PITOT_BLOCKED`: cross-checks pitot IAS against aerodynamic model V_aero(RPM, theta,
  flaps, hdot) and GPS-minus-wind airspeed; flags blockage > 10 kt, recommends Pitot
  Heat ON, and seamlessly hands speed control over to synthetic IAS until thawed.
- `VACUUM_GYRO_FAILED`: cross-checks vacuum suction (< 3.5 inHg) and vacuum AI/DG rates
  against the 28V DC electric Turn Coordinator and GPS track; seamlessly switches inner
  pitch/roll/heading loops to partial-panel estimation (electric TC roll, TC+GPS-wind
  heading, and flight-path + trim-alpha pitch).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import AvionicsSensorBus
from leftseat.core.geo import (
    G_MPS2,
    KT_TO_MPS,
    M_PER_FT,
    MPS_TO_KT,
    enu_to_latlon,
    heading_diff_deg,
    heading_to_unit_en,
    wind_from_to_ne_fps,
    wrap_360,
)
from leftseat.core.nav import M_PER_NM, NORCAL_VORS
from leftseat.core.weight_balance import WeightAndBalanceConfig

_NORCAL_VOR_BY_IDENT = {v.ident.upper(): v for v in NORCAL_VORS}


def _flap_alpha_shift_deg(flaps_deg: float) -> float:
    """Calibrated JSBSim C172P trim angle-of-attack shift vs flap deflection (0..30 deg)."""
    f = max(0.0, min(30.0, flaps_deg))
    if f <= 10.0:
        return -1.89 * (f / 10.0)
    if f <= 20.0:
        return -1.89 - 1.05 * ((f - 10.0) / 10.0)
    return -2.94 - 0.51 * ((f - 20.0) / 10.0)


def c172p_trim_alpha_deg(ias_kt: float, flaps_deg: float, roll_deg: float = 0.0) -> float:
    """Calibrated C172P steady 1G/banked trim angle of attack alpha(IAS, flaps, bank)."""
    v = max(44.0, min(160.0, ias_kt))
    cos_phi = max(0.55, math.cos(math.radians(max(-55.0, min(55.0, roll_deg)))))
    alpha = -3.26 + 8.77 / (((v / 65.0) ** 2) * cos_phi) + _flap_alpha_shift_deg(flaps_deg)
    return max(-3.5, min(14.5, alpha))


def c172p_clean_icing_polar_ias_kt(
    rpm: float,
    flaps_deg: float,
    vs_mps: float,
    sigma: float,
    weight_scale_factor: float = 1.0,
) -> float:
    """JSBSim-calibrated clean C172P energy-equilibrium IAS for zero-cheat airframe icing detection.

    Uses the true aerodynamic thrust/drag scaling (`rpm * sqrt(sigma)`, since `T ~ sigma * RPM^2`
    and `D ~ IAS^2`) plus weight-scaled excess climb power (`s_w**2 * vs_fpm`) from 2,000–10,000 ft.
    """
    f = max(0.0, min(30.0, flaps_deg))
    vs_fpm = vs_mps * (60.0 / M_PER_FT)
    sig = max(0.45, min(1.20, sigma))
    s_w = max(1.0, min(1.20, weight_scale_factor))

    rpm_eff = rpm * math.sqrt(sig)
    weight_drag_kt = 24.0 * max(0.0, s_w - 1.0)
    v_level = 73.5 + 0.068 * max(0.0, rpm_eff - 1680.0) - 0.42 * f - weight_drag_kt
    vs_slope = (0.039 * (s_w ** 2)) if vs_fpm >= 0.0 else 0.036
    v_clean = v_level - vs_slope * vs_fpm
    return max(45.0, min(145.0, v_clean))


def c172p_power_polar_ias_kt(
    rpm: float,
    flaps_deg: float,
    vs_mps: float,
    sigma: float,
    weight_scale_factor: float = 1.0,
) -> float:
    """Clean C172P power-glide energy polar V_power(RPM, flaps, hdot, sigma, weight) in KIAS."""
    f = max(0.0, min(30.0, flaps_deg))
    vs_fpm = vs_mps * (60.0 / M_PER_FT)
    sig = max(0.45, min(1.20, sigma))
    s_w = max(1.0, min(1.20, weight_scale_factor))

    if rpm < 950.0:
        nominal_sink = (-720.0 - 8.2 * f) * s_w
        extra_sink = max(-300.0, min(900.0, nominal_sink - vs_fpm))
        v_power = 65.0 * s_w + 0.032 * extra_sink - 0.12 * f
    else:
        rpm_eff = rpm * (sig ** 0.22)
        weight_drag_kt = 28.0 * max(0.0, s_w - 1.0)
        v_level = 65.0 + 0.088 * max(0.0, rpm_eff - 1780.0) - 0.42 * f - weight_drag_kt
        v_power = v_level - 0.035 * vs_fpm
    return max(45.0, min(145.0, v_power))


def c172p_aero_model_ias_kt(
    rpm: float,
    pitch_deg: float,
    roll_deg: float,
    flaps_deg: float,
    vs_mps: float,
    sigma: float,
    attitude_valid: bool = True,
    ref_v_mps: float = 38.0,
    weight_scale_factor: float = 1.0,
) -> float:
    """Aerodynamic model airspeed estimate V_aero(RPM, theta, flaps, hdot) in KIAS.

    Combines:
    1. Power-glide energy polar (independent of vacuum gyros — works even in dual failure).
    2. Lift-trim AoA inversion from pitch minus flight-path angle (when attitude gyro valid).
    """
    f = max(0.0, min(30.0, flaps_deg))
    sig = max(0.45, min(1.20, sigma))
    s_w = max(1.0, min(1.20, weight_scale_factor))

    v_power = c172p_power_polar_ias_kt(rpm, f, vs_mps, sig, weight_scale_factor=s_w)

    if not attitude_valid:
        return v_power

    # 2. Lift-trim AoA inversion: alpha = theta - gamma -> V_lift
    v_tas_ref = max(24.0, ref_v_mps / math.sqrt(sig))
    gamma_deg = math.degrees(math.atan2(vs_mps, v_tas_ref))
    alpha_obs = pitch_deg - gamma_deg
    cos_phi = max(0.60, math.cos(math.radians(max(-50.0, min(50.0, roll_deg)))))
    denom = (alpha_obs - _flap_alpha_shift_deg(f) + 3.26) * cos_phi
    if denom >= 2.2:
        v_lift = 65.0 * s_w * math.sqrt(8.77 / denom)
        v_lift = max(45.0, min(145.0, v_lift))
        w_lift = 0.65 if denom >= 3.2 else 0.40
        return w_lift * v_lift + (1.0 - w_lift) * v_power
    return v_power


@dataclass(slots=True)
class EstimatedState:
    """Filtered 60 Hz aircraft state estimated purely from cockpit instruments."""

    sim_time_s: float = 0.0
    valid_position: bool = False

    # Position & velocity in airport local ENU (meters) + geodetic
    lat_deg: float = 0.0
    lon_deg: float = 0.0
    east_m: float = 0.0
    north_m: float = 0.0
    vel_east_mps: float = 0.0
    vel_north_mps: float = 0.0
    groundspeed_kt: float = 0.0
    groundspeed_mps: float = 0.0
    track_true_deg: float = 0.0

    # Altitude & vertical speed
    alt_msl_ft: float = 0.0
    wheel_agl_ft: float = 0.0
    radar_alt_valid: bool = False
    vsi_fpm: float = 0.0
    vs_mps: float = 0.0
    flare_vs_fpm: float = 0.0

    # Airspeed & acceleration
    ias_kt: float = 0.0
    ias_mps: float = 0.0
    ias_dot_mps2: float = 0.0
    raw_pitot_ias_kt: float = 0.0
    aero_ias_kt: float = 0.0
    gps_wind_ias_kt: float = 0.0

    # Attitude & angular rates
    heading_mag_deg: float = 0.0
    heading_true_deg: float = 0.0
    mag_compass_avg_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    pitch_rate_dps: float = 0.0
    roll_rate_dps: float = 0.0
    yaw_rate_dps: float = 0.0
    slip_ball_norm: float = 0.0

    # Airframe, engine & electrical cues
    weight_on_wheels: bool = True
    flaps_deg: float = 0.0
    rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    egt_f: float = 59.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0
    fuel_flow_gph: float = 0.0
    oat_c: float = 15.0
    engine_roughness_g: float = 0.0
    engine_audible_firing: bool = False
    prop_windmilling: bool = False
    stall_warning: bool = False
    vacuum_inhg: float = 0.0
    bus_voltage_v: float = 0.0
    ammeter_a: float = 0.0
    low_volts_annunciator: bool = False
    avionics_powered: bool = False
    turn_coord_powered: bool = False

    # Radio nav cues (ILS, VOR/DME, WAAS GPS & Visual Breakout)
    ils_valid: bool = False
    ils_gs_valid: bool = False
    ils_ident: str = ""
    ils_loc_dots: float = 0.0
    ils_gs_dots: float = 0.0
    vor_valid: bool = False
    vor_ident: str = ""
    vor_radial_deg: float = 0.0
    vor_cdi_dots: float = 0.0
    vor_to_from: str = "OFF"
    dme_nm: float = 0.0
    gps_valid: bool = False
    gps_waas_lpv_valid: bool = True
    runway_in_sight: bool = True
    nav_position_source: str = "GPS"  # "GPS", "VOR_DME", "DR"

    # Fault-isolation voter flags (inferred strictly from AvionicsSensorBus)
    pitot_blocked: bool = False
    pitot_heat_recommended: bool = False
    static_port_blocked: bool = False
    raw_baro_alt_msl_ft: float = 0.0
    vacuum_gyro_failed: bool = False
    partial_panel_active: bool = False
    flaps_inoperable: bool = False
    airframe_icing_suspected: bool = False
    estimated_drag_penalty_kt: float = 0.0
    mountain_downdraft_active: bool = False
    weight_scale_factor: float = 1.0

    # Wind estimate (from FIS-B METAR + in-flight wind triangle)
    wind_from_true_deg: float = 0.0
    wind_speed_kt: float = 0.0
    wind_east_mps: float = 0.0
    wind_north_mps: float = 0.0


class StateEstimator:
    """60 Hz zero-cheat complementary / alpha-beta estimator & fault-isolating voter."""

    DEFAULT_RESTING_RAD_ALT_FT = 4.39
    PITOT_DISAGREE_KT = 10.0
    PITOT_DETECT_S = 0.75
    PITOT_RECOVER_KT = 3.5
    PITOT_RECOVER_S = 3.0
    VACUUM_LOW_INHG = 3.5
    VACUUM_FAIL_DETECT_S = 0.40
    VACUUM_RECOVER_INHG = 4.2
    VACUUM_RECOVER_S = 10.0

    def __init__(
        self,
        airport: Airport,
        weight_balance: WeightAndBalanceConfig | None = None,
    ) -> None:
        self.airport = airport
        self.weight_balance = weight_balance if weight_balance is not None else WeightAndBalanceConfig()
        self.state = EstimatedState()
        self.resting_rad_alt_ft = self.DEFAULT_RESTING_RAD_ALT_FT

        self._initialized = False
        self._pos_initialized = False
        self._airborne_s = 0.0
        self._last_gps_lat = 0.0
        self._last_gps_lon = 0.0
        self._last_gps_gs = 0.0
        self._last_gps_trk = 0.0
        self._prev_gps_trk = 0.0
        self._gps_trk_rate_dps = 0.0
        self._gps_last_update_t = 0.0

        # Alpha-beta filter states for altitude, 10 Hz WAAS GPS altitude, & radar altitude
        self._baro_alt_ft = airport.elevation_ft
        self._baro_vs_fps = 0.0
        self._gps_alt_ft = airport.elevation_ft
        self._gps_vs_fps = 0.0
        self._gps_alt_initialized = False
        self._last_gps_alt_meas = airport.elevation_ft
        self._gps_alt_last_t = 0.0
        self._baro_gps_bias_ft = 0.0
        self._rad_alt_ft = 0.0
        self._rad_vs_fps = 0.0
        self._rad_initialized = False

        # Airspeed & attitude derivative states
        self._ias_filt_kt = 0.0
        self._prev_ias_mps = 0.0
        self._ias_dot_mps2 = 0.0
        self._prev_pitch_deg = 0.0
        self._prev_roll_deg = 0.0
        self._pitch_rate_dps = 0.0
        self._roll_rate_dps = 0.0
        self._hdg_mag_filt_deg = 0.0
        self._prev_dg_mag_deg = 0.0
        self._dg_rate_dps = 0.0
        self._yaw_rate_filt_dps = 0.0
        self._compass_sin_ema = 0.0
        self._compass_cos_ema = 1.0
        self._compass_initialized = False

        # Fault-isolating voter states
        self._static_port_blocked = False
        self._static_disagree_s = 0.0
        self._static_vsi_frozen_s = 0.0
        self._static_recover_s = 0.0
        self._static_blocked_baro_ft = 0.0
        self._static_rec_start_baro_ft = 0.0
        self._static_rec_start_gps_ft = 0.0
        self._pitot_blocked = False
        self._pitot_disagree_s = 0.0
        self._pitot_extreme_s = 0.0
        self._pitot_recover_s = 0.0
        self._pitot_blocked_alt_ft = 0.0
        self._prev_raw_pitot_mps = 0.0
        self._raw_pitot_dot_mps2 = 0.0
        self._prev_synth_ias_mps = 0.0
        self._synth_ias_dot_mps2 = 0.0
        self._pitot_rec_start_kt = 0.0
        self._pitot_rec_start_synth_kt = 0.0
        self._aero_ias_ema_kt = 0.0

        self._vacuum_gyro_failed = False
        self._vac_low_s = 0.0
        self._gyro_disagree_s = 0.0
        self._frozen_ai_s = 0.0
        self._vac_recover_s = 0.0
        self._pp_pitch_deg = 0.0
        self._pp_roll_deg = 0.0
        self._pp_hdg_true_deg = 0.0
        self._pp_initialized = False

        # Wind estimate state (airmass velocity in ENU m/s)
        self._wind_east_mps = 0.0
        self._wind_north_mps = 0.0
        self._wind_initialized = False

        # Phase 10: Zero-cheat structural airframe icing & mountain downdraft voter states
        self._airframe_icing_suspected = False
        self._airframe_ice_detect_s = 0.0
        self._airframe_ice_clear_s = 0.0
        self._drag_deficit_ema_kt = 0.0
        self._mountain_downdraft_active = False
        self._downdraft_detect_s = 0.0
        self._downdraft_clear_s = 0.0

    def set_reference_airport(self, airport: Airport) -> None:
        """Seamlessly switch local ENU frame to `airport` (for cross-country arrival handoff)."""
        if airport.icao == self.airport.icao:
            self.airport = airport
            return
        if self._pos_initialized:
            lat, lon = self.airport.enu_to_latlon(self.state.east_m, self.state.north_m)
            new_e, new_n = airport.latlon_to_enu(lat, lon)
            self.state.east_m = new_e
            self.state.north_m = new_n
            self.state.lat_deg = lat
            self.state.lon_deg = lon
        self.airport = airport

    def reset(self) -> None:
        self.state = EstimatedState()
        self.resting_rad_alt_ft = self.DEFAULT_RESTING_RAD_ALT_FT
        self._initialized = False
        self._pos_initialized = False
        self._airborne_s = 0.0
        self._prev_gps_trk = 0.0
        self._gps_trk_rate_dps = 0.0
        self._gps_last_update_t = 0.0
        self._rad_initialized = False
        self._wind_initialized = False
        self._baro_alt_ft = self.airport.elevation_ft
        self._baro_vs_fps = 0.0
        self._gps_alt_ft = self.airport.elevation_ft
        self._gps_vs_fps = 0.0
        self._gps_alt_initialized = False
        self._last_gps_alt_meas = self.airport.elevation_ft
        self._gps_alt_last_t = 0.0
        self._baro_gps_bias_ft = 0.0
        self._rad_vs_fps = 0.0
        self._ias_filt_kt = 0.0
        self._prev_ias_mps = 0.0
        self._ias_dot_mps2 = 0.0
        self._pitch_rate_dps = 0.0
        self._roll_rate_dps = 0.0
        self._hdg_mag_filt_deg = 0.0
        self._prev_dg_mag_deg = 0.0
        self._dg_rate_dps = 0.0
        self._yaw_rate_filt_dps = 0.0
        self._compass_sin_ema = 0.0
        self._compass_cos_ema = 1.0
        self._compass_initialized = False
        self._static_port_blocked = False
        self._static_disagree_s = 0.0
        self._static_vsi_frozen_s = 0.0
        self._static_recover_s = 0.0
        self._static_blocked_baro_ft = 0.0
        self._static_rec_start_baro_ft = 0.0
        self._static_rec_start_gps_ft = 0.0
        self._pitot_blocked = False
        self._pitot_disagree_s = 0.0
        self._pitot_extreme_s = 0.0
        self._pitot_recover_s = 0.0
        self._pitot_blocked_alt_ft = 0.0
        self._prev_raw_pitot_mps = 0.0
        self._raw_pitot_dot_mps2 = 0.0
        self._prev_synth_ias_mps = 0.0
        self._synth_ias_dot_mps2 = 0.0
        self._pitot_rec_start_kt = 0.0
        self._pitot_rec_start_synth_kt = 0.0
        self._aero_ias_ema_kt = 0.0
        self._vacuum_gyro_failed = False
        self._vac_low_s = 0.0
        self._gyro_disagree_s = 0.0
        self._frozen_ai_s = 0.0
        self._vac_recover_s = 0.0
        self._pp_pitch_deg = 0.0
        self._pp_roll_deg = 0.0
        self._pp_hdg_true_deg = 0.0
        self._pp_initialized = False
        self._wind_east_mps = 0.0
        self._wind_north_mps = 0.0
        self._airframe_icing_suspected = False
        self._airframe_ice_detect_s = 0.0
        self._airframe_ice_clear_s = 0.0
        self._drag_deficit_ema_kt = 0.0
        self._mountain_downdraft_active = False
        self._downdraft_detect_s = 0.0
        self._downdraft_clear_s = 0.0

    @staticmethod
    def _air_density_ratio(alt_msl_ft: float, oat_c: float) -> float:
        h_ft = max(0.0, alt_msl_ft)
        sigma_isa = max(0.45, (1.0 - 6.8756e-6 * h_ft) ** 4.256)
        t_isa_k = max(216.65, 288.15 - 0.0019812 * h_ft)
        t_oat_k = max(200.0, oat_c + 273.15)
        return max(0.40, min(1.25, sigma_isa * (t_isa_k / t_oat_k)))

    def update(self, sensors: AvionicsSensorBus, dt: float) -> EstimatedState:
        """Advance state estimate & fault voters by one 60 Hz cycle using only `AvionicsSensorBus`."""
        dt = max(1e-4, dt)
        st = self.state
        st.sim_time_s = sensors.sim_time_s
        st.weight_on_wheels = sensors.weight_on_wheels
        st.flaps_deg = sensors.flaps_position_deg
        st.rpm = sensors.tach_rpm
        st.oil_pressure_psi = sensors.oil_pressure_psi
        st.egt_f = sensors.egt_f
        st.fuel_left_gal = sensors.fuel_left_gal
        st.fuel_right_gal = sensors.fuel_right_gal
        st.fuel_flow_gph = sensors.fuel_flow_gph
        st.oat_c = sensors.oat_c
        st.engine_roughness_g = sensors.engine_roughness_g
        st.engine_audible_firing = sensors.engine_audible_firing
        st.prop_windmilling = (
            (not sensors.weight_on_wheels)
            and (not sensors.engine_audible_firing)
            and (sensors.tach_rpm >= 350.0)
        )
        if sensors.bus_voltage_v >= 12.0 and (sensors.fuel_left_gal > 0.05 or sensors.fuel_right_gal > 0.05):
            wb_rep = self.weight_balance.evaluate(sensors.fuel_left_gal, sensors.fuel_right_gal)
            st.weight_scale_factor = max(0.92, min(1.15, wb_rep.speed_scale_factor))
        else:
            wb_rep = self.weight_balance.evaluate(18.0, 18.0)
            st.weight_scale_factor = max(0.92, min(1.15, wb_rep.speed_scale_factor))
        st.stall_warning = sensors.stall_warning_horn
        st.slip_ball_norm = sensors.slip_ball_norm
        st.raw_pitot_ias_kt = sensors.ias_kt
        st.raw_baro_alt_msl_ft = sensors.altimeter_ft
        st.vacuum_inhg = sensors.vacuum_inhg
        st.bus_voltage_v = sensors.bus_voltage_v
        st.ammeter_a = sensors.ammeter_a
        st.low_volts_annunciator = sensors.low_volts_annunciator
        st.avionics_powered = sensors.avionics_powered
        st.turn_coord_powered = sensors.turn_coord_powered
        st.ils_valid = sensors.ils_valid
        st.ils_gs_valid = sensors.ils_gs_valid
        st.ils_ident = sensors.ils_ident
        st.ils_loc_dots = sensors.ils_loc_dots
        st.ils_gs_dots = sensors.ils_gs_dots
        st.vor_valid = sensors.vor_valid
        st.vor_ident = sensors.vor_ident
        st.vor_radial_deg = sensors.vor_radial_deg
        st.vor_cdi_dots = sensors.vor_cdi_dots
        st.vor_to_from = sensors.vor_to_from
        st.dme_nm = sensors.dme_nm
        st.gps_valid = sensors.gps_valid
        st.gps_waas_lpv_valid = sensors.gps_waas_lpv_valid
        st.runway_in_sight = sensors.runway_in_sight

        if not sensors.weight_on_wheels:
            self._airborne_s += dt
        else:
            self._airborne_s = 0.0

        # 1. Responsive altitude & vertical speed (baro alpha-beta + 10 Hz WAAS GPS + radar alt)
        #    Computed early so partial-panel pitch and aerodynamic V_aero have fresh VSI!
        if not self._initialized:
            self._baro_alt_ft = sensors.altimeter_ft
            self._baro_vs_fps = sensors.vsi_fpm / 60.0
        else:
            pred_alt = self._baro_alt_ft + self._baro_vs_fps * dt
            resid_baro = sensors.altimeter_ft - pred_alt
            # Guard against initial airborne high-elevation non-ISA pressure settlement jump (< 0.1 s)
            if sensors.sim_time_s <= 0.10 and abs(resid_baro) > 50.0:
                self._baro_alt_ft = sensors.altimeter_ft
                self._baro_vs_fps = 0.0
                if sensors.gps_valid and abs(sensors.altimeter_ft - sensors.gps_alt_msl_ft) < 300.0:
                    self._baro_gps_bias_ft = sensors.altimeter_ft - sensors.gps_alt_msl_ft
            else:
                alpha_b = 0.085
                beta_b = 0.0022
                self._baro_alt_ft = pred_alt + alpha_b * resid_baro
                self._baro_vs_fps = self._baro_vs_fps + (beta_b / dt) * resid_baro

        # Parallel 10 Hz WAAS GPS altitude alpha-beta filter & slow baro-GPS bias tracker
        baro_tracking_gps = (
            abs(self._baro_vs_fps) > 1.8
            and abs(self._gps_vs_fps) > 1.8
            and (self._baro_vs_fps * self._gps_vs_fps) > 0.0
            and 0.45 <= (self._baro_vs_fps / self._gps_vs_fps) <= 2.2
        )

        if sensors.gps_valid:
            if not self._gps_alt_initialized:
                self._gps_alt_initialized = True
                self._gps_alt_ft = sensors.gps_alt_msl_ft
                self._gps_vs_fps = 0.0 if self._static_port_blocked else self._baro_vs_fps
                self._last_gps_alt_meas = sensors.gps_alt_msl_ft
                self._gps_alt_last_t = sensors.sim_time_s
                if (not self._static_port_blocked) and abs(sensors.altimeter_ft - sensors.gps_alt_msl_ft) < 300.0:
                    self._baro_gps_bias_ft = sensors.altimeter_ft - sensors.gps_alt_msl_ft
            else:
                self._gps_alt_ft += self._gps_vs_fps * dt
                dt_g = sensors.sim_time_s - self._gps_alt_last_t
                if dt_g >= 0.095:
                    dt_meas = max(0.08, dt_g)
                    resid_g = sensors.gps_alt_msl_ft - self._gps_alt_ft
                    self._gps_alt_ft += 0.12 * resid_g
                    self._gps_vs_fps = max(
                        -250.0, min(250.0, self._gps_vs_fps + (0.0072 / dt_meas) * resid_g)
                    )
                    self._last_gps_alt_meas = sensors.gps_alt_msl_ft
                    self._gps_alt_last_t = sensors.sim_time_s

            if not self._static_port_blocked:
                bias_meas = sensors.altimeter_ft - self._gps_alt_ft
                resid_bias = (sensors.altimeter_ft - self._baro_gps_bias_ft) - self._gps_alt_ft
                if sensors.weight_on_wheels and sensors.gps_groundspeed_kt < 15.0:
                    self._baro_gps_bias_ft += (dt / (2.0 + dt)) * (bias_meas - self._baro_gps_bias_ft)
                elif baro_tracking_gps:
                    # Proven unblocked vertical motion: track non-ISA hot/cold altimetry scale offset cleanly
                    self._baro_gps_bias_ft += (dt / (8.0 + dt)) * (bias_meas - self._baro_gps_bias_ft)
                elif (
                    abs(resid_bias) < 8.0
                    and abs(self._baro_vs_fps - self._gps_vs_fps) < 0.8
                    and not (abs(self._baro_vs_fps) < 0.35 and abs(self._gps_vs_fps) > 0.45)
                ):
                    self._baro_gps_bias_ft += (dt / (15.0 + dt)) * (bias_meas - self._baro_gps_bias_ft)
        else:
            self._gps_alt_initialized = False

        # Static Port Blockage Voter (evaluated BEFORE Pitot Voter)
        if (not sensors.weight_on_wheels) and self._airborne_s >= 3.0 and sensors.gps_valid:
            baro_corr_ft = sensors.altimeter_ft - self._baro_gps_bias_ft
            alt_disagree_ft = abs(baro_corr_ft - self._gps_alt_ft)
            raw_alt_disagree_ft = abs(baro_corr_ft - sensors.gps_alt_msl_ft)
            vsi_frozen = (
                abs(sensors.vsi_fpm) < 40.0
                and abs(self._baro_vs_fps * 60.0) < 45.0
                and abs(self._gps_vs_fps * 60.0) > 220.0
            )
            if not self._static_port_blocked:
                if alt_disagree_ft > 65.0 and raw_alt_disagree_ft > 60.0 and (not baro_tracking_gps):
                    self._static_disagree_s += dt
                else:
                    self._static_disagree_s = max(0.0, self._static_disagree_s - 2.0 * dt)

                if vsi_frozen:
                    self._static_vsi_frozen_s += dt
                else:
                    self._static_vsi_frozen_s = max(0.0, self._static_vsi_frozen_s - 2.0 * dt)

                if self._static_disagree_s >= 1.0 or self._static_vsi_frozen_s >= 1.2:
                    self._static_port_blocked = True
                    self._static_recover_s = 0.0
                    self._static_blocked_baro_ft = sensors.altimeter_ft
            else:
                vsi_agree = (
                    abs(sensors.vsi_fpm - self._gps_vs_fps * 60.0) <= 120.0
                    and abs(self._baro_vs_fps - self._gps_vs_fps) * 60.0 <= 90.0
                )
                baro_unfrozen = (
                    abs(sensors.altimeter_ft - self._static_blocked_baro_ft) > 15.0
                    or (
                        abs(self._baro_vs_fps) > 1.8
                        and abs(self._gps_vs_fps) > 1.8
                        and (self._baro_vs_fps * self._gps_vs_fps) > 0.0
                    )
                )
                if alt_disagree_ft <= 22.0 and raw_alt_disagree_ft <= 22.0 and vsi_agree and baro_unfrozen:
                    if self._static_recover_s == 0.0:
                        self._static_rec_start_baro_ft = sensors.altimeter_ft
                        self._static_rec_start_gps_ft = sensors.gps_alt_msl_ft
                    rel_alt_drift_ft = abs(
                        (sensors.altimeter_ft - self._static_rec_start_baro_ft)
                        - (sensors.gps_alt_msl_ft - self._static_rec_start_gps_ft)
                    )
                    if rel_alt_drift_ft > 12.0:
                        self._static_recover_s = 0.0
                    else:
                        self._static_recover_s += dt
                        if self._static_recover_s >= 3.0:
                            self._static_port_blocked = False
                            self._static_disagree_s = 0.0
                            self._static_vsi_frozen_s = 0.0
                            self._static_recover_s = 0.0
                else:
                    self._static_recover_s = 0.0
        elif sensors.weight_on_wheels and (
            sensors.gps_groundspeed_kt < 15.0 if sensors.gps_valid else st.groundspeed_kt < 15.0
        ):
            self._static_port_blocked = False
            self._static_disagree_s = 0.0
            self._static_vsi_frozen_s = 0.0
            self._static_recover_s = 0.0

        st.static_port_blocked = self._static_port_blocked
        if self._static_port_blocked and sensors.gps_valid:
            st.alt_msl_ft = self._gps_alt_ft
            st.vsi_fpm = self._gps_vs_fps * 60.0
            st.vs_mps = self._gps_vs_fps * M_PER_FT
        else:
            non_isa_bias_ft = self._baro_gps_bias_ft if abs(self._baro_gps_bias_ft) > 260.0 else 0.0
            st.alt_msl_ft = self._baro_alt_ft - non_isa_bias_ft
            st.vsi_fpm = self._baro_vs_fps * 60.0
            st.vs_mps = self._baro_vs_fps * M_PER_FT

        # Radar altimeter calibration & crisp flare sink-rate filter (with smooth baro blackout fallback)
        st.radar_alt_valid = sensors.radar_alt_valid
        if sensors.radar_alt_valid:
            if sensors.weight_on_wheels and sensors.gps_groundspeed_kt < 2.0:
                self.resting_rad_alt_ft += (dt / (1.0 + dt)) * (
                    sensors.radar_alt_agl_ft - self.resting_rad_alt_ft
                )
            raw_wheel_agl = max(0.0, sensors.radar_alt_agl_ft - self.resting_rad_alt_ft)
            if not self._rad_initialized:
                self._rad_initialized = True
                self._rad_alt_ft = raw_wheel_agl
                self._rad_vs_fps = self._baro_vs_fps
            else:
                pred_r = self._rad_alt_ft + self._rad_vs_fps * dt
                resid_r = raw_wheel_agl - pred_r
                self._rad_alt_ft = max(0.0, pred_r + 0.16 * resid_r)
                self._rad_vs_fps = self._rad_vs_fps + (0.0075 / dt) * resid_r
            st.wheel_agl_ft = self._rad_alt_ft
            st.flare_vs_fpm = self._rad_vs_fps * 60.0
        else:
            self._rad_initialized = False
            if self._static_port_blocked and sensors.gps_valid:
                st.wheel_agl_ft = max(0.0, self._gps_alt_ft - self.airport.elevation_ft - self.resting_rad_alt_ft)
                st.flare_vs_fpm = self._gps_vs_fps * 60.0
            else:
                non_isa_bias_ft = self._baro_gps_bias_ft if abs(self._baro_gps_bias_ft) > 260.0 else 0.0
                st.wheel_agl_ft = max(0.0, (self._baro_alt_ft - non_isa_bias_ft) - self.airport.elevation_ft - self.resting_rad_alt_ft)
                st.flare_vs_fpm = self._baro_vs_fps * 60.0

        # 2. Horizontal position & velocity: 60 Hz dead-reckoning + 10 Hz WAAS GPS fusion
        #    (Also updates GPS track rate for partial-panel backup & GPS-wind airspeed!)
        raw_hdg_mag = wrap_360(sensors.dg_heading_deg)
        if not self._initialized:
            self._initialized = True
            self._ias_filt_kt = sensors.ias_kt
            self._aero_ias_ema_kt = sensors.ias_kt
            self._prev_ias_mps = sensors.ias_kt * KT_TO_MPS
            self._prev_raw_pitot_mps = sensors.ias_kt * KT_TO_MPS
            self._prev_synth_ias_mps = sensors.ias_kt * KT_TO_MPS
            self._prev_pitch_deg = sensors.attitude_pitch_deg
            self._prev_roll_deg = sensors.attitude_roll_deg
            self._hdg_mag_filt_deg = raw_hdg_mag
            self._prev_dg_mag_deg = raw_hdg_mag
            self._yaw_rate_filt_dps = sensors.turn_rate_dps
            st.pitch_deg = sensors.attitude_pitch_deg
            st.roll_deg = sensors.attitude_roll_deg
            st.heading_mag_deg = raw_hdg_mag
            st.heading_true_deg = wrap_360(raw_hdg_mag + self.airport.mag_variation_deg)
            self._pp_pitch_deg = sensors.attitude_pitch_deg
            self._pp_roll_deg = sensors.attitude_roll_deg
            self._pp_hdg_true_deg = st.heading_true_deg
            self._pp_initialized = True

        # Smooth electric turn-coordinator yaw rate (survives vacuum pump failure!)
        self._yaw_rate_filt_dps += (dt / (0.05 + dt)) * (sensors.turn_rate_dps - self._yaw_rate_filt_dps)
        st.yaw_rate_dps = self._yaw_rate_filt_dps

        # Track raw DG angular rate for gyro-tumble voting
        dg_step = heading_diff_deg(raw_hdg_mag, self._prev_dg_mag_deg)
        self._prev_dg_mag_deg = raw_hdg_mag
        self._dg_rate_dps += (dt / (0.20 + dt)) * ((dg_step / dt) - self._dg_rate_dps)

        # Update GPS position, velocity & track rate before attitude/pitot voters
        if sensors.gps_valid:
            gps_e, gps_n = self.airport.latlon_to_enu(sensors.gps_lat_deg, sensors.gps_lon_deg)
            gps_changed = (
                (not self._pos_initialized)
                or (sensors.gps_lat_deg != self._last_gps_lat)
                or (sensors.gps_lon_deg != self._last_gps_lon)
            )
            if not self._pos_initialized:
                self._pos_initialized = True
                st.east_m = gps_e
                st.north_m = gps_n
                st.groundspeed_kt = sensors.gps_groundspeed_kt
                st.groundspeed_mps = sensors.gps_groundspeed_kt * KT_TO_MPS
                st.track_true_deg = (
                    sensors.gps_track_deg if sensors.gps_groundspeed_kt > 2.0 else st.heading_true_deg
                )
                self._last_gps_lat = sensors.gps_lat_deg
                self._last_gps_lon = sensors.gps_lon_deg
                self._last_gps_gs = sensors.gps_groundspeed_kt
                self._last_gps_trk = sensors.gps_track_deg
                self._prev_gps_trk = sensors.gps_track_deg
                self._gps_last_update_t = sensors.sim_time_s
            else:
                if gps_changed:
                    dt_gps = max(dt, sensors.sim_time_s - self._gps_last_update_t)
                    if sensors.gps_groundspeed_kt > 25.0 and dt_gps < 1.5:
                        dtrk = heading_diff_deg(sensors.gps_track_deg, self._prev_gps_trk)
                        alpha_trk = min(0.35, dt_gps / (0.25 + dt_gps))
                        self._gps_trk_rate_dps += alpha_trk * ((dtrk / dt_gps) - self._gps_trk_rate_dps)
                    self._prev_gps_trk = sensors.gps_track_deg
                    self._gps_last_update_t = sensors.sim_time_s
                    self._last_gps_lat = sensors.gps_lat_deg
                    self._last_gps_lon = sensors.gps_lon_deg
                    self._last_gps_gs = sensors.gps_groundspeed_kt
                    self._last_gps_trk = sensors.gps_track_deg

                a_gs = dt / (0.12 + dt)
                st.groundspeed_kt += a_gs * (self._last_gps_gs - st.groundspeed_kt)
                st.groundspeed_mps = max(0.0, st.groundspeed_kt * KT_TO_MPS)

                if sensors.weight_on_wheels or st.groundspeed_kt < 4.0:
                    travel_hdg = st.heading_true_deg
                else:
                    diff_trk = heading_diff_deg(self._last_gps_trk, st.track_true_deg)
                    travel_hdg = wrap_360(st.track_true_deg + (dt / (0.12 + dt)) * diff_trk)
                st.track_true_deg = travel_hdg

                ue, un = heading_to_unit_en(travel_hdg)
                st.vel_east_mps = st.groundspeed_mps * ue
                st.vel_north_mps = st.groundspeed_mps * un

                # 60 Hz dead-reckoning prediction
                st.east_m += st.vel_east_mps * dt
                st.north_m += st.vel_north_mps * dt

                # 10 Hz WAAS GPS measurement update
                if gps_changed:
                    gain = 0.24 if sensors.weight_on_wheels else 0.42
                    st.east_m += gain * (gps_e - st.east_m)
                    st.north_m += gain * (gps_n - st.north_m)

            st.lat_deg, st.lon_deg = self.airport.enu_to_latlon(st.east_m, st.north_m)
            st.valid_position = True
            st.nav_position_source = "GPS"
        else:
            # Dead-reckon position cleanly if GPS/avionics lost (GPS denial, electrical blackout, or flare)
            if self._pos_initialized:
                sigma_dr = self._air_density_ratio(st.alt_msl_ft, st.oat_c)
                ue, un = heading_to_unit_en(st.heading_true_deg)
                if not sensors.weight_on_wheels:
                    v_dr = max(0.0, st.ias_mps / math.sqrt(max(0.45, sigma_dr)))
                else:
                    # On ground without GPS, preserve rolling speed using mechanical pitot ASI (>15 kt)
                    v_decay = max(0.0, st.groundspeed_mps * (1.0 - 0.25 * dt))
                    if (not self._pitot_blocked) and (not self._static_port_blocked) and sensors.ias_kt > 15.0:
                        v_pitot = max(0.0, (sensors.ias_kt - 0.35 * st.wind_speed_kt) * KT_TO_MPS)
                        v_dr = max(v_decay, v_pitot)
                    else:
                        v_dr = v_decay
                st.vel_east_mps = v_dr * ue + self._wind_east_mps * (0.0 if sensors.weight_on_wheels else 1.0)
                st.vel_north_mps = v_dr * un + self._wind_north_mps * (0.0 if sensors.weight_on_wheels else 1.0)
                st.groundspeed_mps = math.hypot(st.vel_east_mps, st.vel_north_mps)
                st.groundspeed_kt = st.groundspeed_mps * MPS_TO_KT
                if (not sensors.weight_on_wheels) and st.groundspeed_kt > 4.0:
                    st.track_true_deg = wrap_360(math.degrees(math.atan2(st.vel_east_mps, st.vel_north_mps)))
                else:
                    st.track_true_deg = st.heading_true_deg
                st.east_m += st.vel_east_mps * dt
                st.north_m += st.vel_north_mps * dt
                st.lat_deg, st.lon_deg = self.airport.enu_to_latlon(st.east_m, st.north_m)

            # Zero-Cheat VOR/DME Radio Position Fusion Fallback when GPS is failed but NAV1 VOR/DME is live
            vor_fused = False
            if sensors.vor_valid and sensors.dme_nm > 0.25 and sensors.vor_ident:
                vor = _NORCAL_VOR_BY_IDENT.get(sensors.vor_ident.upper())
                if vor is not None and vor.has_dme:
                    slant_m = sensors.dme_nm * M_PER_NM
                    dh_m = (st.alt_msl_ft - vor.elevation_ft) * M_PER_FT
                    horiz_m = math.sqrt(max(0.0, slant_m * slant_m - dh_m * dh_m))
                    true_brg_from = wrap_360(sensors.vor_radial_deg + vor.mag_variation_deg)
                    ue_v, un_v = heading_to_unit_en(true_brg_from)
                    vor_lat, vor_lon = enu_to_latlon(
                        horiz_m * ue_v, horiz_m * un_v, vor.lat_deg, vor.lon_deg
                    )
                    vor_e, vor_n = self.airport.latlon_to_enu(vor_lat, vor_lon)
                    if not self._pos_initialized:
                        self._pos_initialized = True
                        st.east_m = vor_e
                        st.north_m = vor_n
                        if not sensors.weight_on_wheels:
                            sigma_v = self._air_density_ratio(st.alt_msl_ft, st.oat_c)
                            v_v = max(25.0, st.ias_mps / math.sqrt(max(0.45, sigma_v)))
                            ue_h, un_h = heading_to_unit_en(st.heading_true_deg)
                            st.vel_east_mps = v_v * ue_h + self._wind_east_mps
                            st.vel_north_mps = v_v * un_h + self._wind_north_mps
                            st.groundspeed_mps = math.hypot(st.vel_east_mps, st.vel_north_mps)
                            st.groundspeed_kt = st.groundspeed_mps * MPS_TO_KT
                            st.track_true_deg = wrap_360(math.degrees(math.atan2(st.vel_east_mps, st.vel_north_mps)))
                    else:
                        # Smooth complementary VOR/DME fusion (~1.8 s tau) to bound DR drift without
                        # passing 60 Hz radial jitter into flare; freeze below 60 ft AGL during flare.
                        if (not sensors.weight_on_wheels) and st.wheel_agl_ft >= 60.0:
                            gain_v = dt / (1.8 + dt)
                            st.east_m += gain_v * (vor_e - st.east_m)
                            st.north_m += gain_v * (vor_n - st.north_m)
                    st.lat_deg, st.lon_deg = self.airport.enu_to_latlon(st.east_m, st.north_m)
                    vor_fused = True

            st.valid_position = vor_fused
            st.nav_position_source = "VOR_DME" if vor_fused else "DR"

        # 3. Vacuum Gyro Failure Voter (Suction + Electric Turn Coordinator / DG Cross-Check)
        sigma = self._air_density_ratio(st.alt_msl_ft, st.oat_c)
        v_tas_est_mps = max(22.0, (max(45.0, self._ias_filt_kt) * KT_TO_MPS) / math.sqrt(sigma))

        if not sensors.weight_on_wheels:
            # Criterion A: Vacuum pump suction below 3.5 inHg while airborne
            if sensors.vacuum_inhg < self.VACUUM_LOW_INHG:
                self._vac_low_s += dt
            else:
                self._vac_low_s = max(0.0, self._vac_low_s - 2.0 * dt)

            # Criterion B: Vacuum AI implied turn rate vs Electric Turn Coordinator (or DG rate vs TC)
            # Immune to gusty crosswind de-crab rudder kicks (which create transient yaw rate at low
            # bank) while catching genuine silent AI/DG gyro tumbles without suction loss.
            if (
                sensors.turn_coord_powered
                and self._airborne_s >= 2.0
                and self._ias_filt_kt > 45.0
                and abs(sensors.slip_ball_norm) < 0.14
            ):
                ai_roll_clamped = max(-65.0, min(65.0, sensors.attitude_roll_deg))
                ai_omega_dps = math.degrees(G_MPS2 * math.tan(math.radians(ai_roll_clamped)) / v_tas_est_mps)
                rate_disagree = (
                    abs(sensors.attitude_roll_deg) > 18.0
                    and abs(ai_omega_dps - self._yaw_rate_filt_dps) > 7.5
                )
                dg_disagree = (
                    abs(self._yaw_rate_filt_dps) < 4.0
                    and abs(self._dg_rate_dps - self._yaw_rate_filt_dps) > 12.0
                )
                if rate_disagree or dg_disagree:
                    self._gyro_disagree_s += dt
                else:
                    self._gyro_disagree_s = max(0.0, self._gyro_disagree_s - 2.0 * dt)

                # Criterion C: Silent frozen AI (e.g. AI stuck near 0 deg while aircraft executes
                # a sustained coordinated turn at altitude). Gated by AGL > 120 ft, tight slip
                # ball (< 0.08), and GPS track-rate corroboration to remain immune to crosswinds.
                gps_turn_corroborated = (
                    (not sensors.gps_valid)
                    or (
                        abs(self._gps_trk_rate_dps) > 1.6
                        and (self._gps_trk_rate_dps * self._yaw_rate_filt_dps > 0.0)
                    )
                )
                frozen_ai = (
                    st.wheel_agl_ft > 120.0
                    and abs(sensors.slip_ball_norm) < 0.08
                    and abs(self._yaw_rate_filt_dps) > 2.0
                    and abs(ai_omega_dps - self._yaw_rate_filt_dps) > 2.0
                    and gps_turn_corroborated
                )
                if frozen_ai:
                    self._frozen_ai_s += dt
                else:
                    self._frozen_ai_s = max(0.0, self._frozen_ai_s - 2.0 * dt)
            else:
                self._gyro_disagree_s = max(0.0, self._gyro_disagree_s - dt)
                self._frozen_ai_s = max(0.0, self._frozen_ai_s - dt)

            if (not self._vacuum_gyro_failed) and (
                self._vac_low_s >= self.VACUUM_FAIL_DETECT_S
                or self._gyro_disagree_s >= 1.10
                or self._frozen_ai_s >= 1.80
            ):
                self._vacuum_gyro_failed = True
                self._vac_recover_s = 0.0
                # Seed partial-panel attitude directly from healthy independent sensors
                # (Electric TC roll & gamma+alpha pitch) so a pre-tumbled AI never biases startup!
                tc_src = self._yaw_rate_filt_dps if sensors.turn_coord_powered else self._gps_trk_rate_dps
                self._pp_roll_deg = max(
                    -45.0,
                    min(45.0, math.degrees(math.atan2(math.radians(tc_src) * v_tas_est_mps, G_MPS2))),
                )
                gamma_seed = math.degrees(math.atan2(st.vs_mps, v_tas_est_mps))
                alpha_seed = c172p_trim_alpha_deg(
                    max(44.0, self._ias_filt_kt), st.flaps_deg, self._pp_roll_deg
                )
                self._pp_pitch_deg = max(-18.0, min(18.0, gamma_seed + alpha_seed))
                self._pp_hdg_true_deg = st.track_true_deg if (sensors.gps_valid and st.groundspeed_kt > 15.0) else st.heading_true_deg
                self._pp_initialized = True
            elif self._vacuum_gyro_failed:
                # Recovery only once vacuum stays healthy >= 4.2 inHg long enough for gyros to spin up
                if (
                    sensors.vacuum_inhg >= self.VACUUM_RECOVER_INHG
                    and self._gyro_disagree_s < 0.1
                    and self._frozen_ai_s < 0.1
                ):
                    self._vac_recover_s += dt
                    if self._vac_recover_s >= self.VACUUM_RECOVER_S:
                        self._vacuum_gyro_failed = False
                        self._vac_low_s = 0.0
                        self._hdg_mag_filt_deg = raw_hdg_mag
                else:
                    self._vac_recover_s = 0.0
        else:
            self._vac_low_s = 0.0
            self._gyro_disagree_s = 0.0
            self._frozen_ai_s = 0.0
            # Keep partial panel active through landing rollout if vacuum failed in flight;
            # clear only if vacuum actually recovers on ground
            if self._vacuum_gyro_failed and sensors.vacuum_inhg >= self.VACUUM_RECOVER_INHG:
                self._vac_recover_s += dt
                if self._vac_recover_s >= self.VACUUM_RECOVER_S:
                    self._vacuum_gyro_failed = False

        st.vacuum_gyro_failed = self._vacuum_gyro_failed
        st.partial_panel_active = self._vacuum_gyro_failed

        # 4. Attitude & Heading Estimation (Normal Vacuum Gyros vs Partial-Panel Fallback)
        if not self._vacuum_gyro_failed:
            a_att = dt / (0.04 + dt)
            st.pitch_deg += a_att * (sensors.attitude_pitch_deg - st.pitch_deg)
            st.roll_deg += a_att * (sensors.attitude_roll_deg - st.roll_deg)

            hdg_err = heading_diff_deg(raw_hdg_mag, self._hdg_mag_filt_deg)
            if abs(hdg_err) > 15.0:
                self._hdg_mag_filt_deg = raw_hdg_mag
            else:
                self._hdg_mag_filt_deg = wrap_360(
                    self._hdg_mag_filt_deg + (dt / (0.045 + dt)) * hdg_err
                )
            hdg_mag = self._hdg_mag_filt_deg
            hdg_true = wrap_360(hdg_mag + self.airport.mag_variation_deg)
            self._pp_pitch_deg = st.pitch_deg
            self._pp_roll_deg = st.roll_deg
            self._pp_hdg_true_deg = hdg_true
        else:
            # PARTIAL-PANEL ESTIMATION (Vacuum AI & DG tumbled -> ignore them completely!)
            # 4a. Roll from 28V DC Electric Turn Coordinator (or GPS track rate if TC unpowered)
            if sensors.weight_on_wheels:
                raw_pp_roll = 0.0
                turn_rate_src = self._yaw_rate_filt_dps if sensors.turn_coord_powered else self._gps_trk_rate_dps
            else:
                if sensors.turn_coord_powered:
                    turn_rate_src = self._yaw_rate_filt_dps
                else:
                    turn_rate_src = self._gps_trk_rate_dps
                raw_pp_roll = math.degrees(
                    math.atan2(math.radians(turn_rate_src) * v_tas_est_mps, G_MPS2)
                )
                raw_pp_roll = max(-45.0, min(45.0, raw_pp_roll))

            a_pp_roll = dt / (0.35 + dt)
            self._pp_roll_deg += a_pp_roll * (raw_pp_roll - self._pp_roll_deg)
            st.roll_deg = self._pp_roll_deg

            # 4b. Heading from 60 Hz Turn-Coordinator integration + GPS-wind heading fusion
            self._pp_hdg_true_deg = wrap_360(self._pp_hdg_true_deg + turn_rate_src * dt)
            if sensors.gps_valid and st.groundspeed_kt > 15.0:
                if sensors.weight_on_wheels:
                    gps_hdg_true = st.track_true_deg
                else:
                    air_e = st.vel_east_mps - self._wind_east_mps
                    air_n = st.vel_north_mps - self._wind_north_mps
                    if math.hypot(air_e, air_n) > 12.0:
                        gps_hdg_true = wrap_360(math.degrees(math.atan2(air_e, air_n)))
                    else:
                        gps_hdg_true = st.track_true_deg
                hdg_corr = heading_diff_deg(gps_hdg_true, self._pp_hdg_true_deg)
                tau_hdg = 0.8 if sensors.weight_on_wheels else 1.25
                self._pp_hdg_true_deg = wrap_360(self._pp_hdg_true_deg + (dt / (tau_hdg + dt)) * hdg_corr)
            elif abs(self._pp_roll_deg) < 4.0 and abs(turn_rate_src) < 1.5:
                comp_true = wrap_360(st.mag_compass_avg_deg + self.airport.mag_variation_deg)
                hdg_corr = heading_diff_deg(comp_true, self._pp_hdg_true_deg)
                self._pp_hdg_true_deg = wrap_360(self._pp_hdg_true_deg + (dt / (2.5 + dt)) * hdg_corr)

            hdg_true = self._pp_hdg_true_deg
            hdg_mag = wrap_360(hdg_true - self.airport.mag_variation_deg)
            self._hdg_mag_filt_deg = hdg_mag

            # 4c. Pitch from flight-path angle gamma (baro/radar VSI) + calibrated trim alpha(IAS, flaps)
            if sensors.weight_on_wheels:
                raw_pp_pitch = 2.6
            else:
                vs_for_pitch_mps = (
                    (st.flare_vs_fpm / 60.0) * M_PER_FT
                    if (st.radar_alt_valid and st.wheel_agl_ft < 60.0)
                    else st.vs_mps
                )
                gamma_deg = math.degrees(math.atan2(vs_for_pitch_mps, v_tas_est_mps))
                alpha_est = c172p_trim_alpha_deg(
                    max(44.0, self._ias_filt_kt), st.flaps_deg, self._pp_roll_deg
                )
                raw_pp_pitch = max(-18.0, min(18.0, gamma_deg + alpha_est))
            tau_pp_pitch = 0.08 if (st.radar_alt_valid and st.wheel_agl_ft < 50.0) else 0.14
            self._pp_pitch_deg += (dt / (tau_pp_pitch + dt)) * (raw_pp_pitch - self._pp_pitch_deg)
            st.pitch_deg = self._pp_pitch_deg

        # Attitude rate derivatives (used by TECS & L1 inner PD loops)
        raw_p_rate = (st.pitch_deg - self._prev_pitch_deg) / dt
        raw_r_rate = (st.roll_deg - self._prev_roll_deg) / dt
        self._prev_pitch_deg = st.pitch_deg
        self._prev_roll_deg = st.roll_deg
        a_rate = dt / (0.07 + dt)
        self._pitch_rate_dps += a_rate * (max(-60.0, min(60.0, raw_p_rate)) - self._pitch_rate_dps)
        self._roll_rate_dps += a_rate * (max(-90.0, min(90.0, raw_r_rate)) - self._roll_rate_dps)

        st.heading_mag_deg = hdg_mag
        st.heading_true_deg = hdg_true
        st.pitch_rate_dps = self._pitch_rate_dps
        st.roll_rate_dps = self._roll_rate_dps

        # Noise-averaged magnetic compass (updated when level & unaccelerated to avoid ANDS/UNOS)
        comp_deg = wrap_360(sensors.mag_compass_deg)
        comp_rad = math.radians(comp_deg)
        level_unaccel = (sensors.weight_on_wheels and st.groundspeed_kt < 1.5) or (
            abs(st.roll_deg) < 2.5
            and abs(st.ias_dot_mps2) < 0.25
            and abs(st.yaw_rate_dps) < 1.5
            and abs(st.vsi_fpm) < 750.0
        )
        cur_avg_deg = wrap_360(math.degrees(math.atan2(self._compass_sin_ema, self._compass_cos_ema)))
        if (not self._compass_initialized) or (not level_unaccel) or abs(heading_diff_deg(comp_deg, cur_avg_deg)) > 12.0:
            self._compass_initialized = True
            self._compass_sin_ema = math.sin(comp_rad)
            self._compass_cos_ema = math.cos(comp_rad)
        else:
            tau_comp = 0.65 if (sensors.weight_on_wheels and st.groundspeed_kt < 1.5) else 2.5
            a_comp = dt / (tau_comp + dt)
            self._compass_sin_ema += a_comp * (math.sin(comp_rad) - self._compass_sin_ema)
            self._compass_cos_ema += a_comp * (math.cos(comp_rad) - self._compass_cos_ema)
        st.mag_compass_avg_deg = wrap_360(math.degrees(math.atan2(self._compass_sin_ema, self._compass_cos_ema)))

        # 5. Synthetic Airspeed Channels & Pitot-Blockage Fault Voter
        # Channel A: Aerodynamic Model Airspeed V_aero(RPM, theta, flaps, hdot)
        aero_raw_kt = c172p_aero_model_ias_kt(
            rpm=st.rpm,
            pitch_deg=st.pitch_deg,
            roll_deg=st.roll_deg,
            flaps_deg=st.flaps_deg,
            vs_mps=st.vs_mps,
            sigma=sigma,
            attitude_valid=(not self._vacuum_gyro_failed) and (not sensors.weight_on_wheels),
            ref_v_mps=max(22.0, self._ias_filt_kt * KT_TO_MPS),
            weight_scale_factor=st.weight_scale_factor,
        )
        if sensors.weight_on_wheels:
            self._aero_ias_ema_kt = sensors.ias_kt
        else:
            # Without vacuum attitude gyros, power-polar V_aero uses steady energy balance;
            # heavier filtering prevents transient VSI-to-IAS phugoid coupling on approach.
            tau_aero = 2.2 if self._vacuum_gyro_failed else 0.35
            self._aero_ias_ema_kt += (dt / (tau_aero + dt)) * (aero_raw_kt - self._aero_ias_ema_kt)
        st.aero_ias_kt = self._aero_ias_ema_kt

        # Channel B: GPS-minus-Wind Airspeed
        gps_wind_ias_kt = self._aero_ias_ema_kt
        has_gps_wind = sensors.gps_valid and (not sensors.weight_on_wheels) and st.groundspeed_kt > 20.0
        if has_gps_wind:
            air_e = st.vel_east_mps - self._wind_east_mps
            air_n = st.vel_north_mps - self._wind_north_mps
            gps_tas_mps = math.sqrt(air_e * air_e + air_n * air_n + st.vs_mps * st.vs_mps)
            gps_wind_ias_kt = max(0.0, gps_tas_mps * math.sqrt(sigma) * MPS_TO_KT)
        st.gps_wind_ias_kt = gps_wind_ias_kt

        # Reference synthetic IAS combining independent non-pitot channels
        if has_gps_wind:
            if self._vacuum_gyro_failed:
                w_gps = 0.92 if self._wind_initialized else 0.85
            else:
                w_gps = 0.78 if self._wind_initialized else 0.65
            synth_ias_kt = w_gps * gps_wind_ias_kt + (1.0 - w_gps) * self._aero_ias_ema_kt
        else:
            synth_ias_kt = self._aero_ias_ema_kt

        # Track independent raw-pitot vs synthetic-IAS rates to detect trapped-pitot altimeter drift
        raw_pitot_mps = sensors.ias_kt * KT_TO_MPS
        synth_ias_mps = synth_ias_kt * KT_TO_MPS
        a_pdot = dt / (0.45 + dt)
        self._raw_pitot_dot_mps2 += a_pdot * (
            max(-5.0, min(5.0, (raw_pitot_mps - self._prev_raw_pitot_mps) / dt))
            - self._raw_pitot_dot_mps2
        )
        self._synth_ias_dot_mps2 += a_pdot * (
            max(-5.0, min(5.0, (synth_ias_mps - self._prev_synth_ias_mps) / dt))
            - self._synth_ias_dot_mps2
        )
        self._prev_raw_pitot_mps = raw_pitot_mps
        self._prev_synth_ias_mps = synth_ias_mps

        # Airspeed Integrity 2-of-3 Voter (pitot vs GPS-wind vs aerodynamic model V_aero)
        # Requiring corroboration from V_aero prevents false triggers during sudden wind shear!
        pitot_err_kt = abs(sensors.ias_kt - synth_ias_kt)
        aero_err_kt = abs(sensors.ias_kt - self._aero_ias_ema_kt)
        if (not sensors.weight_on_wheels) and self._airborne_s >= 2.5:
            extreme_bad = (
                (sensors.ias_kt < 25.0 and synth_ias_kt > 45.0)
                or (sensors.ias_kt > 138.0 and synth_ias_kt < 115.0)
            )
            if not self._pitot_blocked:
                # Gate off new pitot-disagree transitions when static port is blocked/suspect
                # (since trapped static pressure corrupts raw IAS inversely with altitude)
                static_suspect = self._static_port_blocked or (
                    sensors.gps_valid
                    and (not baro_tracking_gps)
                    and abs((sensors.altimeter_ft - self._baro_gps_bias_ft) - self._gps_alt_ft) > 35.0
                    and abs((sensors.altimeter_ft - self._baro_gps_bias_ft) - sensors.gps_alt_msl_ft) > 35.0
                )
                if extreme_bad and (not static_suspect):
                    self._pitot_extreme_s += dt
                else:
                    self._pitot_extreme_s = max(0.0, self._pitot_extreme_s - 2.0 * dt)

                # Require GPS-wind + V_aero corroboration (avoids false positives during brief
                # avionics-off starter cranking deceleration), unless reading is extreme/impossible.
                if (not static_suspect) and has_gps_wind and pitot_err_kt > self.PITOT_DISAGREE_KT and aero_err_kt > 7.5:
                    self._pitot_disagree_s += dt
                elif (not static_suspect) and (not has_gps_wind) and abs(self._ias_dot_mps2) < 0.35 and aero_err_kt > 14.0:
                    self._pitot_disagree_s += dt
                else:
                    self._pitot_disagree_s = max(0.0, self._pitot_disagree_s - 2.0 * dt)

                if self._pitot_disagree_s >= self.PITOT_DETECT_S or self._pitot_extreme_s >= 0.30:
                    self._pitot_blocked = True
                    self._pitot_recover_s = 0.0
                    self._pitot_blocked_alt_ft = st.alt_msl_ft
            else:
                # Stay on synthetic IAS until pitot agrees closely & consistently (after thawing!),
                # and is NOT drifting diagonally across synthetic IAS like a trapped altimeter!
                trapped_ias_dot_mps2 = (sigma * G_MPS2 * st.vs_mps) / max(18.0, raw_pitot_mps)
                altimeter_like_drift = (
                    abs(st.vsi_fpm) > 120.0
                    and abs(trapped_ias_dot_mps2) > 0.14
                    and abs(self._raw_pitot_dot_mps2 - trapped_ias_dot_mps2) < 0.55 * abs(trapped_ias_dot_mps2)
                    and abs(self._raw_pitot_dot_mps2 - self._synth_ias_dot_mps2) > 0.35 * abs(trapped_ias_dot_mps2)
                )
                if pitot_err_kt <= self.PITOT_RECOVER_KT and sensors.ias_kt >= 35.0 and (not altimeter_like_drift):
                    if self._pitot_recover_s == 0.0:
                        self._pitot_rec_start_kt = sensors.ias_kt
                        self._pitot_rec_start_synth_kt = synth_ias_kt
                    rel_drift_kt = abs(
                        (sensors.ias_kt - self._pitot_rec_start_kt)
                        - (synth_ias_kt - self._pitot_rec_start_synth_kt)
                    )
                    if rel_drift_kt > 2.8:
                        # Pitot is merely crossing through synthetic IAS (e.g. descending past
                        # the trapping altitude) rather than tracking true airspeed in parallel.
                        self._pitot_recover_s = 0.0
                    else:
                        self._pitot_recover_s += dt
                        if self._pitot_recover_s >= self.PITOT_RECOVER_S:
                            self._pitot_blocked = False
                            self._pitot_disagree_s = 0.0
                            self._pitot_extreme_s = 0.0
                            self._pitot_recover_s = 0.0
                else:
                    self._pitot_recover_s = 0.0
        elif sensors.weight_on_wheels and st.groundspeed_kt < 15.0:
            self._pitot_blocked = False
            self._pitot_disagree_s = 0.0
            self._pitot_extreme_s = 0.0
            self._pitot_recover_s = 0.0

        st.pitot_blocked = self._pitot_blocked
        st.pitot_heat_recommended = self._pitot_blocked

        # Filtered IAS & acceleration (uses synthetic IAS seamlessly when PITOT_BLOCKED or STATIC_PORT_BLOCKED!)
        use_synth_ias = self._pitot_blocked or self._static_port_blocked
        ias_source_kt = synth_ias_kt if use_synth_ias else sensors.ias_kt
        tau_ias = 0.18 if use_synth_ias else 0.12
        a_ias = dt / (tau_ias + dt)
        self._ias_filt_kt += a_ias * (ias_source_kt - self._ias_filt_kt)
        ias_mps = self._ias_filt_kt * KT_TO_MPS
        raw_ias_dot = (ias_mps - self._prev_ias_mps) / dt
        self._prev_ias_mps = ias_mps
        a_dot = dt / (0.30 + dt)
        self._ias_dot_mps2 += a_dot * (max(-5.0, min(5.0, raw_ias_dot)) - self._ias_dot_mps2)
        st.ias_kt = self._ias_filt_kt
        st.ias_mps = ias_mps
        st.ias_dot_mps2 = self._ias_dot_mps2

        # 6. Wind estimation (FIS-B METAR on ground + in-flight wind triangle)
        #    FREEZE wind-triangle updates whenever pitot or vacuum gyros are suspect/failed!
        if sensors.fisb_metar is not None and not self._wind_initialized:
            vn_fps, ve_fps = wind_from_to_ne_fps(
                sensors.fisb_metar.wind_dir_deg, sensors.fisb_metar.wind_speed_kt
            )
            self._wind_north_mps = vn_fps * M_PER_FT
            self._wind_east_mps = ve_fps * M_PER_FT
            self._wind_initialized = True
        elif sensors.fisb_metar is not None and sensors.weight_on_wheels:
            vn_fps, ve_fps = wind_from_to_ne_fps(
                sensors.fisb_metar.wind_dir_deg, sensors.fisb_metar.wind_speed_kt
            )
            a_w = dt / (1.0 + dt)
            self._wind_north_mps += a_w * (vn_fps * M_PER_FT - self._wind_north_mps)
            self._wind_east_mps += a_w * (ve_fps * M_PER_FT - self._wind_east_mps)
        elif (
            not sensors.weight_on_wheels
            and sensors.gps_valid
            and not self._pitot_blocked
            and not self._static_port_blocked
            and not self._vacuum_gyro_failed
            and self._pitot_disagree_s < 0.10
            and self._static_disagree_s < 0.10
            and (not self._wind_initialized or aero_err_kt < 7.5)
            and sensors.vacuum_inhg >= 4.0
            and st.ias_kt > 45.0
            and abs(st.roll_deg) < 8.0
            and abs(sensors.slip_ball_norm) < 0.12
            and st.wheel_agl_ft > 60.0
        ):
            tas_mps = st.ias_mps / math.sqrt(sigma)
            he, hn = heading_to_unit_en(st.heading_true_deg)
            w_e_meas = st.vel_east_mps - tas_mps * he
            w_n_meas = st.vel_north_mps - tas_mps * hn
            a_w = dt / (6.0 + dt)
            self._wind_east_mps += a_w * (w_e_meas - self._wind_east_mps)
            self._wind_north_mps += a_w * (w_n_meas - self._wind_north_mps)
            self._wind_initialized = True

        st.wind_east_mps = self._wind_east_mps
        st.wind_north_mps = self._wind_north_mps
        w_spd_mps = math.hypot(self._wind_east_mps, self._wind_north_mps)
        st.wind_speed_kt = w_spd_mps * MPS_TO_KT
        if w_spd_mps > 0.2:
            to_deg = math.degrees(math.atan2(self._wind_east_mps, self._wind_north_mps))
            st.wind_from_true_deg = wrap_360(to_deg + 180.0)
        else:
            st.wind_from_true_deg = 0.0

        # 7. Phase 10 Zero-Cheat Structural Airframe Icing Performance-Deficit Voter
        # Uses signed low-pass filtering (tau=4.5s) + kinetic-energy acceleration compensation
        # so zero-mean mountain gusts never rectify into false deficits, while genuine structural
        # icing is detected cleanly across cruise, climb, descent, and even pitot-blocked flight
        # (via GPS-minus-wind synthetic IAS).
        if (not sensors.weight_on_wheels) and self._airborne_s >= 4.0:
            v_clean_power_kt = c172p_clean_icing_polar_ias_kt(
                rpm=st.rpm,
                flaps_deg=st.flaps_deg,
                vs_mps=st.vs_mps,
                sigma=sigma,
                weight_scale_factor=st.weight_scale_factor,
            )
            pitot_agrees_gps = (not has_gps_wind) or (abs(sensors.ias_kt - gps_wind_ias_kt) < 7.0)
            ias_obs_valid = ((not self._pitot_blocked) and pitot_agrees_gps) or (
                self._pitot_blocked and has_gps_wind
            )
            ias_meas_kt = gps_wind_ias_kt if (self._pitot_blocked and has_gps_wind) else self._ias_filt_kt
            healthy_power = sensors.engine_audible_firing and (st.rpm >= 1900.0) and (st.flaps_deg < 2.0)
            above_pattern_agl = (not sensors.radar_alt_valid) or (st.wheel_agl_ft > 900.0)
            steady_wings = abs(st.roll_deg) < 25.0
            in_valid_vs_band = (not self._mountain_downdraft_active) and (-650.0 <= st.vsi_fpm <= 1150.0)
            metar = sensors.fisb_metar
            # Structural airframe icing requires visible moisture (clouds/precip); CAVOK clear dry skies
            # reported via FIS-B METAR (vis >= 8 SM, ceiling >= 10,000 ft AGL) with unblocked pitot
            # cannot accrete structural wing ice even in cold clear air or mountain lee waves.
            clear_dry_vmc = (
                metar is not None
                and metar.visibility_sm >= 8.0
                and metar.ceiling_agl_ft >= 10000.0
                and (not self._pitot_blocked)
            )
            if (
                ias_obs_valid
                and healthy_power
                and above_pattern_agl
                and steady_wings
                and in_valid_vs_band
            ):
                # Signed residual minus kinetic acceleration term (~14 kt per m/s^2) so gusts average to 0
                raw_residual_kt = v_clean_power_kt - ias_meas_kt - 14.0 * st.ias_dot_mps2
                raw_residual_kt = max(-14.0, min(32.0, raw_residual_kt))
                self._drag_deficit_ema_kt = max(
                    -3.5,
                    self._drag_deficit_ema_kt
                    + (dt / (5.0 + dt)) * (raw_residual_kt - self._drag_deficit_ema_kt),
                )
            else:
                self._drag_deficit_ema_kt *= math.exp(-dt / 3.0)

            if not self._airframe_icing_suspected:
                if (
                    ias_obs_valid
                    and healthy_power
                    and above_pattern_agl
                    and steady_wings
                    and in_valid_vs_band
                    and (not clear_dry_vmc)
                    and (sensors.oat_c <= 2.5)
                    and (self._drag_deficit_ema_kt >= 6.5)
                ):
                    self._airframe_ice_detect_s += dt
                    if self._airframe_ice_detect_s >= 4.0:
                        self._airframe_icing_suspected = True
                        self._airframe_ice_clear_s = 0.0
                else:
                    self._airframe_ice_detect_s = max(0.0, self._airframe_ice_detect_s - 1.5 * dt)
            else:
                if sensors.oat_c >= 2.5 and self._drag_deficit_ema_kt < 3.0:
                    self._airframe_ice_clear_s += dt
                    if self._airframe_ice_clear_s >= 4.5:
                        self._airframe_icing_suspected = False
                        self._airframe_ice_detect_s = 0.0
                        self._airframe_ice_clear_s = 0.0
                else:
                    self._airframe_ice_clear_s = max(0.0, self._airframe_ice_clear_s - dt)
        else:
            self._drag_deficit_ema_kt *= math.exp(-dt / 1.5)
            self._airframe_ice_detect_s = 0.0
            if sensors.oat_c >= 2.5:
                self._airframe_ice_clear_s += dt
                if self._airframe_ice_clear_s >= 3.0:
                    self._airframe_icing_suspected = False

        st.airframe_icing_suspected = self._airframe_icing_suspected
        st.estimated_drag_penalty_kt = max(0.0, self._drag_deficit_ema_kt)

        # 8. Phase 10 Zero-Cheat Severe Mountain Lee-Wave Downdraft Voter
        if (not sensors.weight_on_wheels) and self._airborne_s >= 4.0:
            high_power = sensors.engine_audible_firing and st.rpm >= 2200.0
            severe_sink = (not self._airframe_icing_suspected) and (
                (high_power and st.vsi_fpm < -380.0 and st.pitch_deg >= 0.5 and st.wind_speed_kt >= 14.0)
                or (high_power and st.rpm >= 2320.0 and st.vsi_fpm < -480.0 and st.pitch_deg >= 0.5)
            )
            if not self._mountain_downdraft_active:
                if severe_sink:
                    self._downdraft_detect_s += dt
                    if self._downdraft_detect_s >= 1.8:
                        self._mountain_downdraft_active = True
                        self._downdraft_clear_s = 0.0
                else:
                    self._downdraft_detect_s = max(0.0, self._downdraft_detect_s - 2.0 * dt)
            else:
                if st.vsi_fpm >= -120.0:
                    self._downdraft_clear_s += dt
                    if self._downdraft_clear_s >= 3.5:
                        self._mountain_downdraft_active = False
                        self._downdraft_detect_s = 0.0
                        self._downdraft_clear_s = 0.0
                else:
                    self._downdraft_clear_s = 0.0
        else:
            self._mountain_downdraft_active = False
            self._downdraft_detect_s = 0.0
            self._downdraft_clear_s = 0.0
        st.mountain_downdraft_active = self._mountain_downdraft_active

        return st
