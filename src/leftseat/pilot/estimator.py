"""Zero-cheat 60 Hz avionics state estimator for the LeftSeat autonomy stack.

Consumes ONLY `AvionicsSensorBus` and published `Airport` chart parameters.
Fuses 10 Hz noisy WAAS GPS with 60 Hz dead-reckoning for sub-meter taxi precision,
extracts low-lag vertical speed from baro/radar altimeters for TECS & flare,
and estimates local wind from FIS-B METAR and in-flight air/ground velocity triangles.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.airport import Airport
from leftseat.core.bus import AvionicsSensorBus
from leftseat.core.geo import (
    KT_TO_MPS,
    M_PER_FT,
    MPS_TO_KT,
    heading_diff_deg,
    heading_to_unit_en,
    wind_from_to_ne_fps,
    wrap_360,
)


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

    # Airframe & engine cues
    weight_on_wheels: bool = True
    flaps_deg: float = 0.0
    rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    egt_f: float = 59.0
    fuel_flow_gph: float = 0.0
    oat_c: float = 15.0
    engine_roughness_g: float = 0.0
    engine_audible_firing: bool = False
    stall_warning: bool = False

    # Wind estimate (from FIS-B METAR + in-flight wind triangle)
    wind_from_true_deg: float = 0.0
    wind_speed_kt: float = 0.0
    wind_east_mps: float = 0.0
    wind_north_mps: float = 0.0


class StateEstimator:
    """60 Hz zero-cheat complementary / alpha-beta state estimator."""

    DEFAULT_RESTING_RAD_ALT_FT = 4.39

    def __init__(self, airport: Airport) -> None:
        self.airport = airport
        self.state = EstimatedState()
        self.resting_rad_alt_ft = self.DEFAULT_RESTING_RAD_ALT_FT

        self._initialized = False
        self._pos_initialized = False
        self._last_gps_lat = 0.0
        self._last_gps_lon = 0.0
        self._last_gps_gs = 0.0
        self._last_gps_trk = 0.0

        # Alpha-beta filter states for altitude & radar altitude
        self._baro_alt_ft = airport.elevation_ft
        self._baro_vs_fps = 0.0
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
        self._yaw_rate_filt_dps = 0.0
        self._compass_sin_ema = 0.0
        self._compass_cos_ema = 1.0
        self._compass_initialized = False

        # Wind estimate state (airmass velocity in ENU m/s)
        self._wind_east_mps = 0.0
        self._wind_north_mps = 0.0
        self._wind_initialized = False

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
        self._rad_initialized = False
        self._wind_initialized = False
        self._baro_alt_ft = self.airport.elevation_ft
        self._baro_vs_fps = 0.0
        self._rad_vs_fps = 0.0
        self._ias_filt_kt = 0.0
        self._prev_ias_mps = 0.0
        self._ias_dot_mps2 = 0.0
        self._pitch_rate_dps = 0.0
        self._roll_rate_dps = 0.0
        self._hdg_mag_filt_deg = 0.0
        self._yaw_rate_filt_dps = 0.0
        self._compass_sin_ema = 0.0
        self._compass_cos_ema = 1.0
        self._compass_initialized = False
        self._wind_east_mps = 0.0
        self._wind_north_mps = 0.0

    def update(self, sensors: AvionicsSensorBus, dt: float) -> EstimatedState:
        """Advance state estimate by one 60 Hz cycle using only `AvionicsSensorBus`."""
        dt = max(1e-4, dt)
        st = self.state
        st.sim_time_s = sensors.sim_time_s
        st.weight_on_wheels = sensors.weight_on_wheels
        st.flaps_deg = sensors.flaps_position_deg
        st.rpm = sensors.tach_rpm
        st.oil_pressure_psi = sensors.oil_pressure_psi
        st.egt_f = sensors.egt_f
        st.fuel_flow_gph = sensors.fuel_flow_gph
        st.oat_c = sensors.oat_c
        st.engine_roughness_g = sensors.engine_roughness_g
        st.engine_audible_firing = sensors.engine_audible_firing
        st.stall_warning = sensors.stall_warning_horn
        st.slip_ball_norm = sensors.slip_ball_norm

        # 1. Heading & attitude with low-noise rate filtering
        raw_hdg_mag = wrap_360(sensors.dg_heading_deg)
        if not self._initialized:
            self._initialized = True
            self._baro_alt_ft = sensors.altimeter_ft
            self._baro_vs_fps = sensors.vsi_fpm / 60.0
            self._ias_filt_kt = sensors.ias_kt
            self._prev_ias_mps = sensors.ias_kt * KT_TO_MPS
            self._prev_pitch_deg = sensors.attitude_pitch_deg
            self._prev_roll_deg = sensors.attitude_roll_deg
            self._hdg_mag_filt_deg = raw_hdg_mag
            self._yaw_rate_filt_dps = sensors.turn_rate_dps
            st.pitch_deg = sensors.attitude_pitch_deg
            st.roll_deg = sensors.attitude_roll_deg
        else:
            a_att = dt / (0.04 + dt)
            st.pitch_deg += a_att * (sensors.attitude_pitch_deg - st.pitch_deg)
            st.roll_deg += a_att * (sensors.attitude_roll_deg - st.roll_deg)

            # Light circular smoothing on DG heading & turn-coordinator yaw rate
            hdg_err = heading_diff_deg(raw_hdg_mag, self._hdg_mag_filt_deg)
            if abs(hdg_err) > 15.0:
                self._hdg_mag_filt_deg = raw_hdg_mag
            else:
                self._hdg_mag_filt_deg = wrap_360(self._hdg_mag_filt_deg + (dt / (0.045 + dt)) * hdg_err)
            self._yaw_rate_filt_dps += (dt / (0.05 + dt)) * (sensors.turn_rate_dps - self._yaw_rate_filt_dps)

            raw_p_rate = (st.pitch_deg - self._prev_pitch_deg) / dt
            raw_r_rate = (st.roll_deg - self._prev_roll_deg) / dt
            self._prev_pitch_deg = st.pitch_deg
            self._prev_roll_deg = st.roll_deg
            a_rate = dt / (0.07 + dt)
            self._pitch_rate_dps += a_rate * (raw_p_rate - self._pitch_rate_dps)
            self._roll_rate_dps += a_rate * (raw_r_rate - self._roll_rate_dps)

        hdg_mag = self._hdg_mag_filt_deg
        hdg_true = wrap_360(hdg_mag + self.airport.mag_variation_deg)
        st.heading_mag_deg = hdg_mag
        st.heading_true_deg = hdg_true
        st.yaw_rate_dps = self._yaw_rate_filt_dps
        st.pitch_rate_dps = self._pitch_rate_dps
        st.roll_rate_dps = self._roll_rate_dps

        # Noise-averaged magnetic compass (updated when reasonably level & unaccelerated to avoid ANDS/UNOS)
        comp_deg = wrap_360(sensors.mag_compass_deg)
        comp_rad = math.radians(comp_deg)
        level_unaccel = (sensors.weight_on_wheels and st.groundspeed_kt < 1.5) or (
            abs(st.roll_deg) < 3.5
            and abs(st.ias_dot_mps2) < 0.35
            and abs(st.yaw_rate_dps) < 1.8
            and abs(st.vsi_fpm) < 250.0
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

        # 2. Filtered IAS and acceleration (ias_dot)
        a_ias = dt / (0.12 + dt)
        self._ias_filt_kt += a_ias * (sensors.ias_kt - self._ias_filt_kt)
        ias_mps = self._ias_filt_kt * KT_TO_MPS
        raw_ias_dot = (ias_mps - self._prev_ias_mps) / dt
        self._prev_ias_mps = ias_mps
        a_dot = dt / (0.30 + dt)
        self._ias_dot_mps2 += a_dot * (max(-5.0, min(5.0, raw_ias_dot)) - self._ias_dot_mps2)
        st.ias_kt = self._ias_filt_kt
        st.ias_mps = ias_mps
        st.ias_dot_mps2 = self._ias_dot_mps2

        # 3. Responsive altitude & vertical speed (baro alpha-beta + radar altimeter fusion)
        pred_alt = self._baro_alt_ft + self._baro_vs_fps * dt
        resid_baro = sensors.altimeter_ft - pred_alt
        # Alpha-beta tuned for 1.5 ft 1-sigma noise @ 60 Hz (~0.5 s effective lag, < 25 fpm jitter)
        alpha_b = 0.085
        beta_b = 0.0022
        self._baro_alt_ft = pred_alt + alpha_b * resid_baro
        self._baro_vs_fps = self._baro_vs_fps + (beta_b / dt) * resid_baro
        st.alt_msl_ft = self._baro_alt_ft
        st.vsi_fpm = self._baro_vs_fps * 60.0
        st.vs_mps = self._baro_vs_fps * M_PER_FT

        # Radar altimeter calibration & crisp flare sink-rate filter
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
                # Radar alt noise is only 0.35 ft -> fast, crisp vertical rate for flare!
                self._rad_alt_ft = max(0.0, pred_r + 0.16 * resid_r)
                self._rad_vs_fps = self._rad_vs_fps + (0.0075 / dt) * resid_r
            st.wheel_agl_ft = self._rad_alt_ft
            st.flare_vs_fpm = self._rad_vs_fps * 60.0
        else:
            self._rad_initialized = False
            st.wheel_agl_ft = max(0.0, st.alt_msl_ft - self.airport.elevation_ft - self.resting_rad_alt_ft)
            st.flare_vs_fpm = st.vsi_fpm

        # 4. Horizontal position & velocity: 60 Hz dead-reckoning + 10 Hz WAAS GPS fusion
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
                st.track_true_deg = sensors.gps_track_deg if sensors.gps_groundspeed_kt > 2.0 else hdg_true
                self._last_gps_lat = sensors.gps_lat_deg
                self._last_gps_lon = sensors.gps_lon_deg
                self._last_gps_gs = sensors.gps_groundspeed_kt
                self._last_gps_trk = sensors.gps_track_deg
            else:
                # Smooth groundspeed & track on new GPS update
                if gps_changed:
                    self._last_gps_lat = sensors.gps_lat_deg
                    self._last_gps_lon = sensors.gps_lon_deg
                    self._last_gps_gs = sensors.gps_groundspeed_kt
                    self._last_gps_trk = sensors.gps_track_deg

                a_gs = dt / (0.12 + dt)
                st.groundspeed_kt += a_gs * (self._last_gps_gs - st.groundspeed_kt)
                st.groundspeed_mps = max(0.0, st.groundspeed_kt * KT_TO_MPS)

                if sensors.weight_on_wheels or st.groundspeed_kt < 4.0:
                    # On ground, tires move along fuselage heading (no crab), immune to GPS track noise!
                    travel_hdg = hdg_true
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

                # 10 Hz WAAS GPS measurement update (suppresses 1.5 m Gaussian jitter cleanly)
                if gps_changed:
                    gain = 0.24 if sensors.weight_on_wheels else 0.42
                    st.east_m += gain * (gps_e - st.east_m)
                    st.north_m += gain * (gps_n - st.north_m)

            st.lat_deg, st.lon_deg = self.airport.enu_to_latlon(st.east_m, st.north_m)
            st.valid_position = True
        else:
            st.valid_position = False

        # 5. Wind estimation (FIS-B METAR on ground/startup + in-flight wind triangle)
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
            and st.ias_kt > 45.0
            and abs(st.roll_deg) < 8.0
            and abs(sensors.slip_ball_norm) < 0.12
            and st.wheel_agl_ft > 60.0
        ):
            # In-flight wind triangle (only when coordinated & above flare/de-crab sideslip!)
            # Account for cockpit OAT so hot high-DA airports (e.g. KTVL) get accurate TAS
            h_ft = max(0.0, st.alt_msl_ft)
            sigma_isa = max(0.45, (1.0 - 6.8756e-6 * h_ft) ** 4.256)
            t_isa_k = max(216.65, 288.15 - 0.0019812 * h_ft)
            t_oat_k = max(200.0, st.oat_c + 273.15)
            sigma = max(0.40, min(1.25, sigma_isa * (t_isa_k / t_oat_k)))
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

        return st
