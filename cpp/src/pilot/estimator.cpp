#include "leftseat/pilot/estimator.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace leftseat::pilot {
namespace {

double flap_alpha_shift_deg(double flaps_deg) noexcept {
    const double f = std::clamp(flaps_deg, 0.0, 30.0);
    if (f <= 10.0) {
        return -1.89 * (f / 10.0);
    }
    if (f <= 20.0) {
        return -1.89 - 1.05 * ((f - 10.0) / 10.0);
    }
    return -2.94 - 0.51 * ((f - 20.0) / 10.0);
}

std::string upper_copy(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

const chart::VorBeacon* find_norcal_vor_by_ident(const std::string& ident) {
    if (ident.empty()) {
        return nullptr;
    }
    const std::string u = upper_copy(ident);
    for (const auto& v : chart::norcal_vors()) {
        if (upper_copy(v.ident) == u) {
            return &v;
        }
    }
    return nullptr;
}

double finite_or(double v, double fallback) noexcept {
    return std::isfinite(v) ? v : fallback;
}

}  // namespace

double c172p_trim_alpha_deg(double ias_kt, double flaps_deg, double roll_deg) noexcept {
    const double v = std::clamp(ias_kt, 44.0, 160.0);
    const double cos_phi = std::max(0.55, std::cos(std::clamp(roll_deg, -55.0, 55.0) * chart::DEG_TO_RAD));
    const double ratio = v / 65.0;
    const double alpha = -3.26 + 8.77 / ((ratio * ratio) * cos_phi) + flap_alpha_shift_deg(flaps_deg);
    return std::clamp(alpha, -3.5, 14.5);
}

double c172p_clean_icing_polar_ias_kt(const PolarFlightState& state) noexcept {
    const double f = std::clamp(state.flaps_deg, 0.0, 30.0);
    const double vs_fpm = state.vs_mps * (60.0 / chart::M_PER_FT);
    const double sig = std::clamp(state.sigma, 0.45, 1.20);
    const double s_w = std::clamp(state.weight_scale_factor, 1.0, 1.20);

    const double rpm_eff = state.rpm * std::sqrt(sig);
    const double weight_drag_kt = 24.0 * std::max(0.0, s_w - 1.0);
    const double v_level = 73.5 + 0.068 * std::max(0.0, rpm_eff - 1680.0) - 0.42 * f - weight_drag_kt;
    const double vs_slope = (vs_fpm >= 0.0) ? (0.039 * s_w * s_w) : 0.036;
    const double v_clean = v_level - vs_slope * vs_fpm;
    return std::clamp(v_clean, 45.0, 145.0);
}

double c172p_power_polar_ias_kt(const PolarFlightState& state) noexcept {
    const double f = std::clamp(state.flaps_deg, 0.0, 30.0);
    const double vs_fpm = state.vs_mps * (60.0 / chart::M_PER_FT);
    const double sig = std::clamp(state.sigma, 0.45, 1.20);
    const double s_w = std::clamp(state.weight_scale_factor, 1.0, 1.20);

    double v_power = 65.0;
    if (state.rpm < 950.0) {
        const double nominal_sink = (-720.0 - 8.2 * f) * s_w;
        const double extra_sink = std::clamp(nominal_sink - vs_fpm, -300.0, 900.0);
        v_power = 65.0 * s_w + 0.032 * extra_sink - 0.12 * f;
    } else {
        const double rpm_eff = state.rpm * std::pow(sig, 0.22);
        const double weight_drag_kt = 28.0 * std::max(0.0, s_w - 1.0);
        const double v_level = 65.0 + 0.088 * std::max(0.0, rpm_eff - 1780.0) - 0.42 * f - weight_drag_kt;
        v_power = v_level - 0.035 * vs_fpm;
    }
    return std::clamp(v_power, 45.0, 145.0);
}

double c172p_aero_model_ias_kt(const AeroModelInput& input) noexcept {
    const double f = std::clamp(input.flaps_deg, 0.0, 30.0);
    const double sig = std::clamp(input.sigma, 0.45, 1.20);
    const double s_w = std::clamp(input.weight_scale_factor, 1.0, 1.20);

    const double v_power = c172p_power_polar_ias_kt(
        PolarFlightState{input.rpm, f, input.vs_mps, sig, s_w});
    if (input.attitude_validity == AttitudeValidity::INVALID) {
        return v_power;
    }

    const double v_tas_ref = std::max(24.0, input.ref_v_mps / std::sqrt(sig));
    const double gamma_deg = std::atan2(input.vs_mps, v_tas_ref) * chart::RAD_TO_DEG;
    const double alpha_obs = input.pitch_deg - gamma_deg;
    const double cos_phi = std::max(
        0.60, std::cos(std::clamp(input.roll_deg, -50.0, 50.0) * chart::DEG_TO_RAD));
    const double denom = (alpha_obs - flap_alpha_shift_deg(f) + 3.26) * cos_phi;
    if (denom >= 2.2) {
        const double v_lift = std::clamp(65.0 * s_w * std::sqrt(8.77 / denom), 45.0, 145.0);
        const double w_lift = (denom >= 3.2) ? 0.65 : 0.40;
        return w_lift * v_lift + (1.0 - w_lift) * v_power;
    }
    return v_power;
}

StateEstimator::StateEstimator(
    const chart::Airport& airport,
    const chart::WeightAndBalanceConfig& weight_balance)
    : airport_(airport),
      weight_balance_(weight_balance),
      baro_alt_ft_(airport.elevation_ft),
      gps_alt_ft_(airport.elevation_ft),
      last_gps_alt_meas_(airport.elevation_ft) {}

void StateEstimator::set_reference_airport(const chart::Airport& airport) {
    if (airport.icao == airport_.icao) {
        airport_ = airport;
        return;
    }
    if (pos_initialized_) {
        const auto ll = airport_.enu_to_latlon(chart::EnuCoord{state_.east_m, state_.north_m});
        const auto en = airport.latlon_to_enu(chart::LatLon{ll.lat_deg, ll.lon_deg});
        state_.east_m = en.east_m;
        state_.north_m = en.north_m;
        state_.lat_deg = ll.lat_deg;
        state_.lon_deg = ll.lon_deg;
    }
    airport_ = airport;
}

void StateEstimator::reset() {
    state_ = EstimatedState{};
    resting_rad_alt_ft_ = DEFAULT_RESTING_RAD_ALT_FT;
    initialized_ = false;
    pos_initialized_ = false;
    airborne_s_ = 0.0;
    last_gps_lat_ = 0.0;
    last_gps_lon_ = 0.0;
    last_gps_gs_ = 0.0;
    last_gps_trk_ = 0.0;
    prev_gps_trk_ = 0.0;
    gps_trk_rate_dps_ = 0.0;
    gps_last_update_t_ = 0.0;

    baro_alt_ft_ = airport_.elevation_ft;
    baro_vs_fps_ = 0.0;
    gps_alt_ft_ = airport_.elevation_ft;
    gps_vs_fps_ = 0.0;
    gps_alt_initialized_ = false;
    last_gps_alt_meas_ = airport_.elevation_ft;
    gps_alt_last_t_ = 0.0;
    baro_gps_bias_ft_ = 0.0;
    rad_alt_ft_ = 0.0;
    rad_vs_fps_ = 0.0;
    rad_initialized_ = false;

    ias_filt_kt_ = 0.0;
    prev_ias_mps_ = 0.0;
    ias_dot_mps2_ = 0.0;
    prev_pitch_deg_ = 0.0;
    prev_roll_deg_ = 0.0;
    pitch_rate_dps_ = 0.0;
    roll_rate_dps_ = 0.0;
    hdg_mag_filt_deg_ = 0.0;
    prev_dg_mag_deg_ = 0.0;
    dg_rate_dps_ = 0.0;
    yaw_rate_filt_dps_ = 0.0;
    compass_sin_ema_ = 0.0;
    compass_cos_ema_ = 1.0;
    compass_initialized_ = false;

    static_port_blocked_ = false;
    static_disagree_s_ = 0.0;
    static_vsi_frozen_s_ = 0.0;
    static_recover_s_ = 0.0;
    static_blocked_baro_ft_ = 0.0;
    static_rec_start_baro_ft_ = 0.0;
    static_rec_start_gps_ft_ = 0.0;

    pitot_blocked_ = false;
    pitot_disagree_s_ = 0.0;
    pitot_extreme_s_ = 0.0;
    pitot_recover_s_ = 0.0;
    pitot_blocked_alt_ft_ = 0.0;
    prev_raw_pitot_mps_ = 0.0;
    raw_pitot_dot_mps2_ = 0.0;
    prev_synth_ias_mps_ = 0.0;
    synth_ias_dot_mps2_ = 0.0;
    pitot_rec_start_kt_ = 0.0;
    pitot_rec_start_synth_kt_ = 0.0;
    aero_ias_ema_kt_ = 0.0;

    vacuum_gyro_failed_ = false;
    vac_low_s_ = 0.0;
    gyro_disagree_s_ = 0.0;
    frozen_ai_s_ = 0.0;
    vac_recover_s_ = 0.0;
    pp_pitch_deg_ = 0.0;
    pp_roll_deg_ = 0.0;
    pp_hdg_true_deg_ = 0.0;
    pp_initialized_ = false;

    wind_east_mps_ = 0.0;
    wind_north_mps_ = 0.0;
    wind_initialized_ = false;

    airframe_icing_suspected_ = false;
    airframe_ice_detect_s_ = 0.0;
    airframe_ice_clear_s_ = 0.0;
    drag_deficit_ema_kt_ = 0.0;
    mountain_downdraft_active_ = false;
    downdraft_detect_s_ = 0.0;
    downdraft_clear_s_ = 0.0;
    turb_g_mean_ = 1.0;
    turb_g_var_ = 0.0;
    severe_turb_detected_ = false;
    severe_turb_hold_s_ = 0.0;
}

double StateEstimator::air_density_ratio(double alt_msl_ft, double oat_c) noexcept {
    const double h_ft = std::max(0.0, alt_msl_ft);
    const double sigma_isa = std::max(0.45, std::pow(1.0 - 6.8756e-6 * h_ft, 4.256));
    const double t_isa_k = std::max(216.65, 288.15 - 0.0019812 * h_ft);
    const double t_oat_k = std::max(200.0, oat_c + 273.15);
    return std::clamp(sigma_isa * (t_isa_k / t_oat_k), 0.40, 1.25);
}

const EstimatedState& StateEstimator::update(
    const AvionicsSensorInput& sensors,
    double dt,
    const AdahrsVoterOutput_t* voted_adahrs) {
    dt = std::max(1e-4, dt);
    EstimatedState& st = state_;

    const double meas_ias_kt = finite_or(
        sensors.ias_kt, voted_adahrs ? static_cast<double>(voted_adahrs->ias_kt) : state_.ias_kt);
    const double meas_alt_ft = finite_or(
        sensors.altimeter_ft, voted_adahrs ? static_cast<double>(voted_adahrs->alt_msl_ft) : state_.alt_msl_ft);
    const double meas_vsi_fpm = finite_or(
        sensors.vsi_fpm, voted_adahrs ? static_cast<double>(voted_adahrs->vsi_fpm) : state_.vsi_fpm);
    const double meas_pitch_deg = finite_or(
        sensors.attitude_pitch_deg, voted_adahrs ? static_cast<double>(voted_adahrs->pitch_deg) : state_.pitch_deg);
    const double meas_roll_deg = finite_or(
        sensors.attitude_roll_deg, voted_adahrs ? static_cast<double>(voted_adahrs->roll_deg) : state_.roll_deg);
    const double meas_dg_deg = finite_or(
        sensors.dg_heading_deg,
        voted_adahrs ? chart::wrap_360(static_cast<double>(voted_adahrs->heading_true_deg) - airport_.mag_variation_deg)
                     : state_.heading_mag_deg);
    const double meas_turn_rate = finite_or(
        sensors.turn_rate_dps, voted_adahrs ? static_cast<double>(voted_adahrs->yaw_rate_dps) : state_.yaw_rate_dps);
    const double meas_slip = finite_or(
        sensors.slip_ball_norm, voted_adahrs ? static_cast<double>(voted_adahrs->slip_ball_norm) : 0.0);
    const double meas_oat_c = finite_or(
        sensors.oat_c, voted_adahrs ? static_cast<double>(voted_adahrs->oat_c) : 15.0);

    st.sim_time_s = sensors.sim_time_s;
    st.weight_on_wheels = sensors.weight_on_wheels;
    st.flaps_deg = finite_or(sensors.flaps_position_deg, 0.0);
    st.rpm = finite_or(sensors.tach_rpm, 0.0);
    st.oil_pressure_psi = finite_or(sensors.oil_pressure_psi, 0.0);
    st.oil_temp_f = finite_or(sensors.oil_temp_f, 59.0);
    st.cht_f = finite_or(sensors.cht_f, 59.0);
    st.egt_f = finite_or(sensors.egt_f, 59.0);
    st.fuel_left_gal = finite_or(sensors.fuel_left_gal, 0.0);
    st.fuel_right_gal = finite_or(sensors.fuel_right_gal, 0.0);
    st.fuel_flow_gph = finite_or(sensors.fuel_flow_gph, 0.0);
    st.oat_c = meas_oat_c;
    st.engine_roughness_g = finite_or(sensors.engine_roughness_g, 0.0);
    st.engine_audible_firing = sensors.engine_audible_firing;
    st.prop_windmilling =
        (!sensors.weight_on_wheels) && (!sensors.engine_audible_firing) && (st.rpm >= 350.0);

    if (sensors.bus_voltage_v >= 12.0 && (st.fuel_left_gal > 0.05 || st.fuel_right_gal > 0.05)) {
        const auto wb_rep = weight_balance_.evaluate(st.fuel_left_gal, st.fuel_right_gal);
        st.weight_scale_factor = std::clamp(wb_rep.speed_scale_factor, 0.92, 1.15);
    } else {
        const auto wb_rep = weight_balance_.evaluate(18.0, 18.0);
        st.weight_scale_factor = std::clamp(wb_rep.speed_scale_factor, 0.92, 1.15);
    }

    st.stall_warning = sensors.stall_warning_horn;
    st.slip_ball_norm = meas_slip;
    st.raw_pitot_ias_kt = meas_ias_kt;
    st.raw_baro_alt_msl_ft = meas_alt_ft;
    st.vacuum_inhg = finite_or(sensors.vacuum_inhg, 0.0);
    st.bus_voltage_v = finite_or(sensors.bus_voltage_v, 0.0);
    st.ammeter_a = finite_or(sensors.ammeter_a, 0.0);
    st.low_volts_annunciator = sensors.low_volts_annunciator;
    st.avionics_powered = sensors.avionics_powered;
    st.turn_coord_powered = sensors.turn_coord_powered;
    st.ils_valid = sensors.ils_valid;
    st.ils_gs_valid = sensors.ils_gs_valid;
    st.ils_ident = sensors.ils_ident;
    st.ils_loc_dots = finite_or(sensors.ils_loc_dots, 0.0);
    st.ils_gs_dots = finite_or(sensors.ils_gs_dots, 0.0);
    st.vor_valid = sensors.vor_valid;
    st.vor_ident = sensors.vor_ident;
    st.vor_radial_deg = finite_or(sensors.vor_radial_deg, 0.0);
    st.vor_cdi_dots = finite_or(sensors.vor_cdi_dots, 0.0);
    st.vor_to_from = sensors.vor_to_from;
    st.dme_nm = finite_or(sensors.dme_nm, 0.0);
    st.gps_valid = sensors.gps_valid;
    st.gps_waas_lpv_valid = sensors.gps_waas_lpv_valid;
    st.runway_in_sight = sensors.runway_in_sight;

    if (!sensors.weight_on_wheels) {
        airborne_s_ += dt;
    } else {
        airborne_s_ = 0.0;
    }

    const double h_g_est =
        sensors.gps_valid ? std::max(0.0, finite_or(sensors.gps_alt_msl_ft, airport_.elevation_ft))
                          : std::max(0.0, meas_alt_ft);
    const double t_isa_est_k = std::max(216.65, 288.15 - 0.0019812 * h_g_est);
    const double t_oat_est_k = std::max(200.0, meas_oat_c + 273.15);
    const double h_above_ref_ft = std::max(0.0, h_g_est - airport_.elevation_ft);
    const double expected_non_isa_ft = h_above_ref_ft * ((t_isa_est_k - t_oat_est_k) / t_oat_est_k);
    const double non_isa_gate_ft =
        300.0 + std::abs(h_g_est * ((t_isa_est_k - t_oat_est_k) / t_oat_est_k));

    // 1. Responsive altitude & vertical speed (baro alpha-beta + 10 Hz WAAS GPS + radar alt)
    if (!initialized_) {
        baro_alt_ft_ = meas_alt_ft;
        baro_vs_fps_ = meas_vsi_fpm / 60.0;
    } else {
        const double pred_alt = baro_alt_ft_ + baro_vs_fps_ * dt;
        const double resid_baro = meas_alt_ft - pred_alt;
        if (sensors.sim_time_s <= 0.10 && std::abs(resid_baro) > 50.0) {
            baro_alt_ft_ = meas_alt_ft;
            baro_vs_fps_ = 0.0;
            if (sensors.gps_valid &&
                std::abs((meas_alt_ft - sensors.gps_alt_msl_ft) - expected_non_isa_ft) < non_isa_gate_ft) {
                baro_gps_bias_ft_ = meas_alt_ft - sensors.gps_alt_msl_ft;
            }
        } else {
            const double alpha_b = 0.085;
            const double beta_b = 0.0022;
            baro_alt_ft_ = pred_alt + alpha_b * resid_baro;
            baro_vs_fps_ = baro_vs_fps_ + (beta_b / dt) * resid_baro;
        }
    }

    const bool baro_tracking_gps =
        std::abs(baro_vs_fps_) > 1.8 &&
        std::abs(gps_vs_fps_) > 1.8 &&
        (baro_vs_fps_ * gps_vs_fps_) > 0.0 &&
        (baro_vs_fps_ / gps_vs_fps_) >= 0.45 &&
        (baro_vs_fps_ / gps_vs_fps_) <= 2.2;

    if (sensors.gps_valid) {
        if (!gps_alt_initialized_) {
            gps_alt_initialized_ = true;
            gps_alt_ft_ = sensors.gps_alt_msl_ft;
            gps_vs_fps_ = static_port_blocked_ ? 0.0 : baro_vs_fps_;
            last_gps_alt_meas_ = sensors.gps_alt_msl_ft;
            gps_alt_last_t_ = sensors.sim_time_s;
            if ((!static_port_blocked_) &&
                std::abs((meas_alt_ft - sensors.gps_alt_msl_ft) - expected_non_isa_ft) < non_isa_gate_ft) {
                baro_gps_bias_ft_ = meas_alt_ft - sensors.gps_alt_msl_ft;
            }
        } else {
            gps_alt_ft_ += gps_vs_fps_ * dt;
            const double dt_g = sensors.sim_time_s - gps_alt_last_t_;
            if (dt_g >= 0.095) {
                const double dt_meas = std::max(0.08, dt_g);
                const double resid_g = sensors.gps_alt_msl_ft - gps_alt_ft_;
                gps_alt_ft_ += 0.12 * resid_g;
                gps_vs_fps_ = std::clamp(gps_vs_fps_ + (0.0072 / dt_meas) * resid_g, -250.0, 250.0);
                last_gps_alt_meas_ = sensors.gps_alt_msl_ft;
                gps_alt_last_t_ = sensors.sim_time_s;
            }
        }

        if (!static_port_blocked_) {
            const double bias_meas = meas_alt_ft - gps_alt_ft_;
            const double resid_bias = (meas_alt_ft - baro_gps_bias_ft_) - gps_alt_ft_;
            if (sensors.weight_on_wheels && sensors.gps_groundspeed_kt < 15.0) {
                baro_gps_bias_ft_ += (dt / (2.0 + dt)) * (bias_meas - baro_gps_bias_ft_);
            } else if (baro_tracking_gps) {
                baro_gps_bias_ft_ += (dt / (4.0 + dt)) * (bias_meas - baro_gps_bias_ft_);
            } else if (
                std::abs(resid_bias) < 8.0 &&
                std::abs(baro_vs_fps_ - gps_vs_fps_) < 0.8 &&
                !(std::abs(baro_vs_fps_) < 0.35 && std::abs(gps_vs_fps_) > 0.45)) {
                baro_gps_bias_ft_ += (dt / (15.0 + dt)) * (bias_meas - baro_gps_bias_ft_);
            }
        }
    } else {
        gps_alt_initialized_ = false;
    }

    // Static Port Blockage Voter (evaluated BEFORE Pitot Voter)
    if ((!sensors.weight_on_wheels) && airborne_s_ >= 3.0 && sensors.gps_valid) {
        const double baro_corr_ft = meas_alt_ft - baro_gps_bias_ft_;
        const double alt_disagree_ft = std::abs(baro_corr_ft - gps_alt_ft_);
        const double raw_alt_disagree_ft = std::abs(baro_corr_ft - sensors.gps_alt_msl_ft);
        const bool vsi_frozen =
            std::abs(meas_vsi_fpm) < 40.0 &&
            std::abs(baro_vs_fps_ * 60.0) < 45.0 &&
            std::abs(gps_vs_fps_ * 60.0) > 220.0;
        if (!static_port_blocked_) {
            if (alt_disagree_ft > 65.0 && raw_alt_disagree_ft > 60.0 && (!baro_tracking_gps)) {
                static_disagree_s_ += dt;
            } else {
                static_disagree_s_ = std::max(0.0, static_disagree_s_ - 2.0 * dt);
            }

            if (vsi_frozen) {
                static_vsi_frozen_s_ += dt;
            } else {
                static_vsi_frozen_s_ = std::max(0.0, static_vsi_frozen_s_ - 2.0 * dt);
            }

            if (static_disagree_s_ >= 1.0 || static_vsi_frozen_s_ >= 1.2) {
                static_port_blocked_ = true;
                static_recover_s_ = 0.0;
                static_blocked_baro_ft_ = meas_alt_ft;
            }
        } else {
            const bool vsi_agree =
                std::abs(meas_vsi_fpm - gps_vs_fps_ * 60.0) <= 120.0 &&
                std::abs(baro_vs_fps_ - gps_vs_fps_) * 60.0 <= 90.0;
            const bool baro_unfrozen =
                std::abs(meas_alt_ft - static_blocked_baro_ft_) > 15.0 ||
                (std::abs(baro_vs_fps_) > 1.8 && std::abs(gps_vs_fps_) > 1.8 && (baro_vs_fps_ * gps_vs_fps_) > 0.0);
            if (alt_disagree_ft <= 22.0 && raw_alt_disagree_ft <= 22.0 && vsi_agree && baro_unfrozen) {
                if (static_recover_s_ == 0.0) {
                    static_rec_start_baro_ft_ = meas_alt_ft;
                    static_rec_start_gps_ft_ = sensors.gps_alt_msl_ft;
                }
                const double rel_alt_drift_ft = std::abs(
                    (meas_alt_ft - static_rec_start_baro_ft_) -
                    (sensors.gps_alt_msl_ft - static_rec_start_gps_ft_));
                if (rel_alt_drift_ft > 12.0) {
                    static_recover_s_ = 0.0;
                } else {
                    static_recover_s_ += dt;
                    if (static_recover_s_ >= 3.0) {
                        static_port_blocked_ = false;
                        static_disagree_s_ = 0.0;
                        static_vsi_frozen_s_ = 0.0;
                        static_recover_s_ = 0.0;
                    }
                }
            } else {
                static_recover_s_ = 0.0;
            }
        }
    } else if (sensors.weight_on_wheels &&
               (sensors.gps_valid ? sensors.gps_groundspeed_kt < 15.0 : st.groundspeed_kt < 15.0)) {
        static_port_blocked_ = false;
        static_disagree_s_ = 0.0;
        static_vsi_frozen_s_ = 0.0;
        static_recover_s_ = 0.0;
    }

    const bool use_non_isa_bias =
        sensors.gps_valid &&
        (std::abs(baro_gps_bias_ft_) > 260.0 ||
         (h_above_ref_ft > 2500.0 && std::abs(expected_non_isa_ft) > 140.0 &&
          std::abs(baro_gps_bias_ft_) > 90.0));
    st.static_port_blocked = static_port_blocked_ || (voted_adahrs && voted_adahrs->static_port_blocked != 0u);
    st.gps_alt_valid = sensors.gps_valid;
    st.gps_alt_msl_ft = sensors.gps_valid ? gps_alt_ft_ : baro_alt_ft_;
    if (st.static_port_blocked && sensors.gps_valid) {
        st.alt_msl_ft = gps_alt_ft_;
        st.vsi_fpm = gps_vs_fps_ * 60.0;
        st.vs_mps = gps_vs_fps_ * chart::M_PER_FT;
    } else {
        // Keep alt_msl_ft on indicated barometric MSL (FAR 91.121) so TECS and DAL-A FCC
        // track the exact same barometric reference at all altitudes; geometric GPS altitude
        // is exposed via gps_alt_msl_ft for WAAS LPV glidepath & terrain/AGL geometry.
        st.alt_msl_ft = baro_alt_ft_;
        st.vsi_fpm = baro_vs_fps_ * 60.0;
        st.vs_mps = baro_vs_fps_ * chart::M_PER_FT;
    }

    // Radar altimeter calibration & crisp flare sink-rate filter
    st.radar_alt_valid = sensors.radar_alt_valid;
    if (sensors.radar_alt_valid) {
        if (sensors.weight_on_wheels && sensors.gps_groundspeed_kt < 2.0) {
            resting_rad_alt_ft_ += (dt / (1.0 + dt)) * (sensors.radar_alt_agl_ft - resting_rad_alt_ft_);
        }
        const double raw_wheel_agl = std::max(0.0, sensors.radar_alt_agl_ft - resting_rad_alt_ft_);
        if (!rad_initialized_) {
            rad_initialized_ = true;
            rad_alt_ft_ = raw_wheel_agl;
            rad_vs_fps_ = baro_vs_fps_;
        } else {
            const double pred_r = rad_alt_ft_ + rad_vs_fps_ * dt;
            const double resid_r = raw_wheel_agl - pred_r;
            rad_alt_ft_ = std::max(0.0, pred_r + 0.16 * resid_r);
            rad_vs_fps_ = rad_vs_fps_ + (0.0075 / dt) * resid_r;
        }
        st.wheel_agl_ft = rad_alt_ft_;
        st.flare_vs_fpm = rad_vs_fps_ * 60.0;
    } else {
        rad_initialized_ = false;
        if (st.static_port_blocked && sensors.gps_valid) {
            st.wheel_agl_ft = std::max(0.0, gps_alt_ft_ - airport_.elevation_ft - resting_rad_alt_ft_);
            st.flare_vs_fpm = gps_vs_fps_ * 60.0;
        } else {
            const double non_isa_bias_ft = use_non_isa_bias ? baro_gps_bias_ft_ : 0.0;
            st.wheel_agl_ft = std::max(0.0, (baro_alt_ft_ - non_isa_bias_ft) - airport_.elevation_ft - resting_rad_alt_ft_);
            st.flare_vs_fpm = baro_vs_fps_ * 60.0;
        }
    }

    // 2. Horizontal position & velocity: 60 Hz dead-reckoning + 10 Hz WAAS GPS fusion
    const double raw_hdg_mag = chart::wrap_360(meas_dg_deg);
    if (!initialized_) {
        initialized_ = true;
        ias_filt_kt_ = meas_ias_kt;
        aero_ias_ema_kt_ = meas_ias_kt;
        prev_ias_mps_ = meas_ias_kt * chart::KT_TO_MPS;
        prev_raw_pitot_mps_ = meas_ias_kt * chart::KT_TO_MPS;
        prev_synth_ias_mps_ = meas_ias_kt * chart::KT_TO_MPS;
        prev_pitch_deg_ = meas_pitch_deg;
        prev_roll_deg_ = meas_roll_deg;
        hdg_mag_filt_deg_ = raw_hdg_mag;
        prev_dg_mag_deg_ = raw_hdg_mag;
        yaw_rate_filt_dps_ = meas_turn_rate;
        st.pitch_deg = meas_pitch_deg;
        st.roll_deg = meas_roll_deg;
        st.heading_mag_deg = raw_hdg_mag;
        st.heading_true_deg = chart::wrap_360(raw_hdg_mag + airport_.mag_variation_deg);
        pp_pitch_deg_ = meas_pitch_deg;
        pp_roll_deg_ = meas_roll_deg;
        pp_hdg_true_deg_ = st.heading_true_deg;
        pp_initialized_ = true;
    }

    yaw_rate_filt_dps_ += (dt / (0.05 + dt)) * (meas_turn_rate - yaw_rate_filt_dps_);
    st.yaw_rate_dps = yaw_rate_filt_dps_;

    const double dg_step = chart::heading_diff_deg(raw_hdg_mag, prev_dg_mag_deg_);
    prev_dg_mag_deg_ = raw_hdg_mag;
    dg_rate_dps_ += (dt / (0.20 + dt)) * ((dg_step / dt) - dg_rate_dps_);

    if (sensors.gps_valid) {
        const auto gps_en = airport_.latlon_to_enu(chart::LatLon{sensors.gps_lat_deg, sensors.gps_lon_deg});
        const bool gps_changed =
            (!pos_initialized_) ||
            (sensors.gps_lat_deg != last_gps_lat_) ||
            (sensors.gps_lon_deg != last_gps_lon_);
        if (!pos_initialized_) {
            pos_initialized_ = true;
            st.east_m = gps_en.east_m;
            st.north_m = gps_en.north_m;
            st.groundspeed_kt = sensors.gps_groundspeed_kt;
            st.groundspeed_mps = sensors.gps_groundspeed_kt * chart::KT_TO_MPS;
            st.track_true_deg =
                (sensors.gps_groundspeed_kt > 2.0) ? sensors.gps_track_deg : st.heading_true_deg;
            last_gps_lat_ = sensors.gps_lat_deg;
            last_gps_lon_ = sensors.gps_lon_deg;
            last_gps_gs_ = sensors.gps_groundspeed_kt;
            last_gps_trk_ = sensors.gps_track_deg;
            prev_gps_trk_ = sensors.gps_track_deg;
            gps_last_update_t_ = sensors.sim_time_s;
        } else {
            if (gps_changed) {
                const double dt_gps = std::max(dt, sensors.sim_time_s - gps_last_update_t_);
                if (sensors.gps_groundspeed_kt > 25.0 && dt_gps < 1.5) {
                    const double dtrk = chart::heading_diff_deg(sensors.gps_track_deg, prev_gps_trk_);
                    const double alpha_trk = std::min(0.35, dt_gps / (0.25 + dt_gps));
                    gps_trk_rate_dps_ += alpha_trk * ((dtrk / dt_gps) - gps_trk_rate_dps_);
                }
                prev_gps_trk_ = sensors.gps_track_deg;
                gps_last_update_t_ = sensors.sim_time_s;
                last_gps_lat_ = sensors.gps_lat_deg;
                last_gps_lon_ = sensors.gps_lon_deg;
                last_gps_gs_ = sensors.gps_groundspeed_kt;
                last_gps_trk_ = sensors.gps_track_deg;
            }

            const double a_gs = dt / (0.12 + dt);
            st.groundspeed_kt += a_gs * (last_gps_gs_ - st.groundspeed_kt);
            st.groundspeed_mps = std::max(0.0, st.groundspeed_kt * chart::KT_TO_MPS);

            double travel_hdg = st.heading_true_deg;
            if (!sensors.weight_on_wheels && st.groundspeed_kt >= 4.0) {
                const double diff_trk = chart::heading_diff_deg(last_gps_trk_, st.track_true_deg);
                travel_hdg = chart::wrap_360(st.track_true_deg + (dt / (0.12 + dt)) * diff_trk);
            }
            st.track_true_deg = travel_hdg;

            const auto u_tr = chart::heading_to_unit_en(travel_hdg);
            st.vel_east_mps = st.groundspeed_mps * u_tr.east_m;
            st.vel_north_mps = st.groundspeed_mps * u_tr.north_m;

            st.east_m += st.vel_east_mps * dt;
            st.north_m += st.vel_north_mps * dt;

            if (gps_changed) {
                const double gain = sensors.weight_on_wheels ? 0.24 : 0.42;
                st.east_m += gain * (gps_en.east_m - st.east_m);
                st.north_m += gain * (gps_en.north_m - st.north_m);
            }
        }

        const auto ll = airport_.enu_to_latlon(chart::EnuCoord{st.east_m, st.north_m});
        st.lat_deg = ll.lat_deg;
        st.lon_deg = ll.lon_deg;
        st.valid_position = true;
        st.nav_position_source = chart::NavPositionSource::GPS;
    } else {
        if (pos_initialized_) {
            const double sigma_dr = air_density_ratio(st.alt_msl_ft, st.oat_c);
            const auto u_hdg = chart::heading_to_unit_en(st.heading_true_deg);
            double v_dr = 0.0;
            if (!sensors.weight_on_wheels) {
                v_dr = std::max(0.0, st.ias_mps / std::sqrt(std::max(0.45, sigma_dr)));
            } else {
                const double v_decay = std::max(0.0, st.groundspeed_mps * (1.0 - 0.25 * dt));
                if ((!pitot_blocked_) && (!static_port_blocked_) && meas_ias_kt > 15.0) {
                    const double v_pitot = std::max(0.0, (meas_ias_kt - 0.35 * st.wind_speed_kt) * chart::KT_TO_MPS);
                    v_dr = std::max(v_decay, v_pitot);
                } else {
                    v_dr = v_decay;
                }
            }
            const double w_scale_dr = sensors.weight_on_wheels ? 0.0 : 1.0;
            st.vel_east_mps = v_dr * u_hdg.east_m + wind_east_mps_ * w_scale_dr;
            st.vel_north_mps = v_dr * u_hdg.north_m + wind_north_mps_ * w_scale_dr;
            st.groundspeed_mps = std::hypot(st.vel_east_mps, st.vel_north_mps);
            st.groundspeed_kt = st.groundspeed_mps * chart::MPS_TO_KT;
            if ((!sensors.weight_on_wheels) && st.groundspeed_kt > 4.0) {
                st.track_true_deg = chart::wrap_360(std::atan2(st.vel_east_mps, st.vel_north_mps) * chart::RAD_TO_DEG);
            } else {
                st.track_true_deg = st.heading_true_deg;
            }
            st.east_m += st.vel_east_mps * dt;
            st.north_m += st.vel_north_mps * dt;
            const auto ll = airport_.enu_to_latlon(chart::EnuCoord{st.east_m, st.north_m});
            st.lat_deg = ll.lat_deg;
            st.lon_deg = ll.lon_deg;
        }

        bool vor_fused = false;
        if (sensors.vor_valid && sensors.dme_nm > 0.25 && !sensors.vor_ident.empty()) {
            const chart::VorBeacon* vor = find_norcal_vor_by_ident(sensors.vor_ident);
            if (vor != nullptr && vor->has_dme) {
                const double slant_m = sensors.dme_nm * chart::M_PER_NM;
                const double dh_m = (st.alt_msl_ft - vor->elevation_ft) * chart::M_PER_FT;
                const double horiz_m = std::sqrt(std::max(0.0, slant_m * slant_m - dh_m * dh_m));
                const double true_brg_from = chart::wrap_360(sensors.vor_radial_deg + vor->mag_variation_deg);
                const auto u_v = chart::heading_to_unit_en(true_brg_from);
                const auto vor_ll = chart::enu_to_latlon(
                    chart::EnuCoord{horiz_m * u_v.east_m, horiz_m * u_v.north_m},
                    chart::LatLonRef{chart::LatLon{vor->lat_deg, vor->lon_deg}});
                const auto vor_en = airport_.latlon_to_enu(chart::LatLon{vor_ll.lat_deg, vor_ll.lon_deg});
                if (!pos_initialized_) {
                    pos_initialized_ = true;
                    st.east_m = vor_en.east_m;
                    st.north_m = vor_en.north_m;
                    if (!sensors.weight_on_wheels) {
                        const double sigma_v = air_density_ratio(st.alt_msl_ft, st.oat_c);
                        const double v_v = std::max(25.0, st.ias_mps / std::sqrt(std::max(0.45, sigma_v)));
                        const auto u_h = chart::heading_to_unit_en(st.heading_true_deg);
                        st.vel_east_mps = v_v * u_h.east_m + wind_east_mps_;
                        st.vel_north_mps = v_v * u_h.north_m + wind_north_mps_;
                        st.groundspeed_mps = std::hypot(st.vel_east_mps, st.vel_north_mps);
                        st.groundspeed_kt = st.groundspeed_mps * chart::MPS_TO_KT;
                        st.track_true_deg = chart::wrap_360(
                            std::atan2(st.vel_east_mps, st.vel_north_mps) * chart::RAD_TO_DEG);
                    }
                } else {
                    if ((!sensors.weight_on_wheels) && st.wheel_agl_ft >= 60.0) {
                        const double gain_v = dt / (1.8 + dt);
                        st.east_m += gain_v * (vor_en.east_m - st.east_m);
                        st.north_m += gain_v * (vor_en.north_m - st.north_m);
                    }
                }
                const auto ll = airport_.enu_to_latlon(chart::EnuCoord{st.east_m, st.north_m});
                st.lat_deg = ll.lat_deg;
                st.lon_deg = ll.lon_deg;
                vor_fused = true;
            }
        }
        st.valid_position = vor_fused;
        st.nav_position_source = vor_fused
                                     ? chart::NavPositionSource::VOR_DME
                                     : chart::NavPositionSource::DR;
    }

    // 3. Vacuum Gyro Failure Voter
    const double sigma = air_density_ratio(st.alt_msl_ft, st.oat_c);
    const double v_tas_est_mps = std::max(22.0, (std::max(45.0, ias_filt_kt_) * chart::KT_TO_MPS) / std::sqrt(sigma));

    if (!sensors.weight_on_wheels) {
        if (st.vacuum_inhg < VACUUM_LOW_INHG) {
            vac_low_s_ += dt;
        } else {
            vac_low_s_ = std::max(0.0, vac_low_s_ - 2.0 * dt);
        }

        if (sensors.turn_coord_powered && airborne_s_ >= 2.0 && ias_filt_kt_ > 45.0 && std::abs(meas_slip) < 0.14) {
            const double ai_roll_clamped = std::clamp(meas_roll_deg, -65.0, 65.0);
            const double ai_omega_dps =
                (chart::G_MPS2 * std::tan(ai_roll_clamped * chart::DEG_TO_RAD) / v_tas_est_mps) * chart::RAD_TO_DEG;
            const bool rate_disagree =
                std::abs(meas_roll_deg) > 18.0 && std::abs(ai_omega_dps - yaw_rate_filt_dps_) > 7.5;
            const bool dg_disagree =
                std::abs(yaw_rate_filt_dps_) < 4.0 && std::abs(dg_rate_dps_ - yaw_rate_filt_dps_) > 12.0;
            if (rate_disagree || dg_disagree) {
                gyro_disagree_s_ += dt;
            } else {
                gyro_disagree_s_ = std::max(0.0, gyro_disagree_s_ - 2.0 * dt);
            }

            const bool gps_turn_corroborated =
                (!sensors.gps_valid) ||
                (std::abs(gps_trk_rate_dps_) > 1.6 && (gps_trk_rate_dps_ * yaw_rate_filt_dps_ > 0.0));
            const bool frozen_ai =
                st.wheel_agl_ft > 120.0 &&
                std::abs(meas_slip) < 0.08 &&
                std::abs(yaw_rate_filt_dps_) > 2.0 &&
                std::abs(ai_omega_dps - yaw_rate_filt_dps_) > 2.0 &&
                gps_turn_corroborated;
            if (frozen_ai) {
                frozen_ai_s_ += dt;
            } else {
                frozen_ai_s_ = std::max(0.0, frozen_ai_s_ - 2.0 * dt);
            }
        } else {
            gyro_disagree_s_ = std::max(0.0, gyro_disagree_s_ - dt);
            frozen_ai_s_ = std::max(0.0, frozen_ai_s_ - dt);
        }

        if ((!vacuum_gyro_failed_) &&
            (vac_low_s_ >= VACUUM_FAIL_DETECT_S || gyro_disagree_s_ >= 1.10 || frozen_ai_s_ >= 1.80)) {
            vacuum_gyro_failed_ = true;
            vac_recover_s_ = 0.0;
            const double tc_src = sensors.turn_coord_powered ? yaw_rate_filt_dps_ : gps_trk_rate_dps_;
            pp_roll_deg_ = std::clamp(
                std::atan2((tc_src * chart::DEG_TO_RAD) * v_tas_est_mps, chart::G_MPS2) * chart::RAD_TO_DEG,
                -45.0,
                45.0);
            const double gamma_seed = std::atan2(st.vs_mps, v_tas_est_mps) * chart::RAD_TO_DEG;
            const double alpha_seed = c172p_trim_alpha_deg(std::max(44.0, ias_filt_kt_), st.flaps_deg, pp_roll_deg_);
            pp_pitch_deg_ = std::clamp(gamma_seed + alpha_seed, -18.0, 18.0);
            pp_hdg_true_deg_ = (sensors.gps_valid && st.groundspeed_kt > 15.0) ? st.track_true_deg : st.heading_true_deg;
            pp_initialized_ = true;
        } else if (vacuum_gyro_failed_) {
            if (st.vacuum_inhg >= VACUUM_RECOVER_INHG && gyro_disagree_s_ < 0.1 && frozen_ai_s_ < 0.1) {
                vac_recover_s_ += dt;
                if (vac_recover_s_ >= VACUUM_RECOVER_S) {
                    vacuum_gyro_failed_ = false;
                    vac_low_s_ = 0.0;
                    hdg_mag_filt_deg_ = raw_hdg_mag;
                }
            } else {
                vac_recover_s_ = 0.0;
            }
        }
    } else {
        vac_low_s_ = 0.0;
        gyro_disagree_s_ = 0.0;
        frozen_ai_s_ = 0.0;
        if (vacuum_gyro_failed_ && st.vacuum_inhg >= VACUUM_RECOVER_INHG) {
            vac_recover_s_ += dt;
            if (vac_recover_s_ >= VACUUM_RECOVER_S) {
                vacuum_gyro_failed_ = false;
            }
        }
    }

    st.vacuum_gyro_failed = vacuum_gyro_failed_;
    st.partial_panel_active = vacuum_gyro_failed_;

    // 4. Attitude & Heading Estimation
    double hdg_mag = 0.0;
    double hdg_true = 0.0;
    if (!vacuum_gyro_failed_) {
        const double a_att = dt / (0.04 + dt);
        st.pitch_deg += a_att * (meas_pitch_deg - st.pitch_deg);
        st.roll_deg += a_att * (meas_roll_deg - st.roll_deg);

        const double hdg_err = chart::heading_diff_deg(raw_hdg_mag, hdg_mag_filt_deg_);
        if (std::abs(hdg_err) > 15.0) {
            hdg_mag_filt_deg_ = raw_hdg_mag;
        } else {
            hdg_mag_filt_deg_ = chart::wrap_360(hdg_mag_filt_deg_ + (dt / (0.045 + dt)) * hdg_err);
        }
        hdg_mag = hdg_mag_filt_deg_;
        hdg_true = chart::wrap_360(hdg_mag + airport_.mag_variation_deg);
        pp_pitch_deg_ = st.pitch_deg;
        pp_roll_deg_ = st.roll_deg;
        pp_hdg_true_deg_ = hdg_true;
    } else {
        double raw_pp_roll = 0.0;
        double turn_rate_src = sensors.turn_coord_powered ? yaw_rate_filt_dps_ : gps_trk_rate_dps_;
        if (!sensors.weight_on_wheels) {
            raw_pp_roll = std::clamp(
                std::atan2((turn_rate_src * chart::DEG_TO_RAD) * v_tas_est_mps, chart::G_MPS2) * chart::RAD_TO_DEG,
                -45.0,
                45.0);
        }
        const double a_pp_roll = dt / (0.35 + dt);
        pp_roll_deg_ += a_pp_roll * (raw_pp_roll - pp_roll_deg_);
        st.roll_deg = pp_roll_deg_;

        pp_hdg_true_deg_ = chart::wrap_360(pp_hdg_true_deg_ + turn_rate_src * dt);
        if (sensors.gps_valid && st.groundspeed_kt > 15.0) {
            double gps_hdg_true = st.track_true_deg;
            if (!sensors.weight_on_wheels) {
                const double air_e = st.vel_east_mps - wind_east_mps_;
                const double air_n = st.vel_north_mps - wind_north_mps_;
                if (std::hypot(air_e, air_n) > 12.0) {
                    gps_hdg_true = chart::wrap_360(std::atan2(air_e, air_n) * chart::RAD_TO_DEG);
                }
            }
            const double hdg_corr = chart::heading_diff_deg(gps_hdg_true, pp_hdg_true_deg_);
            const double tau_hdg = sensors.weight_on_wheels ? 0.8 : 1.25;
            pp_hdg_true_deg_ = chart::wrap_360(pp_hdg_true_deg_ + (dt / (tau_hdg + dt)) * hdg_corr);
        } else if (std::abs(pp_roll_deg_) < 4.0 && std::abs(turn_rate_src) < 1.5) {
            const double comp_true = chart::wrap_360(st.mag_compass_avg_deg + airport_.mag_variation_deg);
            const double hdg_corr = chart::heading_diff_deg(comp_true, pp_hdg_true_deg_);
            pp_hdg_true_deg_ = chart::wrap_360(pp_hdg_true_deg_ + (dt / (2.5 + dt)) * hdg_corr);
        }

        hdg_true = pp_hdg_true_deg_;
        hdg_mag = chart::wrap_360(hdg_true - airport_.mag_variation_deg);
        hdg_mag_filt_deg_ = hdg_mag;

        double raw_pp_pitch = 2.6;
        if (!sensors.weight_on_wheels) {
            const double vs_for_pitch_mps =
                (st.radar_alt_valid && st.wheel_agl_ft < 60.0)
                    ? (st.flare_vs_fpm / 60.0) * chart::M_PER_FT
                    : st.vs_mps;
            const double gamma_deg = std::atan2(vs_for_pitch_mps, v_tas_est_mps) * chart::RAD_TO_DEG;
            const double alpha_est = c172p_trim_alpha_deg(std::max(44.0, ias_filt_kt_), st.flaps_deg, pp_roll_deg_);
            raw_pp_pitch = std::clamp(gamma_deg + alpha_est, -18.0, 18.0);
        }
        const double tau_pp_pitch = (st.radar_alt_valid && st.wheel_agl_ft < 50.0) ? 0.08 : 0.14;
        pp_pitch_deg_ += (dt / (tau_pp_pitch + dt)) * (raw_pp_pitch - pp_pitch_deg_);
        st.pitch_deg = pp_pitch_deg_;
    }

    const double raw_p_rate = (st.pitch_deg - prev_pitch_deg_) / dt;
    const double raw_r_rate = (st.roll_deg - prev_roll_deg_) / dt;
    prev_pitch_deg_ = st.pitch_deg;
    prev_roll_deg_ = st.roll_deg;
    const double a_rate = dt / (0.07 + dt);
    pitch_rate_dps_ += a_rate * (std::clamp(raw_p_rate, -60.0, 60.0) - pitch_rate_dps_);
    roll_rate_dps_ += a_rate * (std::clamp(raw_r_rate, -90.0, 90.0) - roll_rate_dps_);

    st.heading_mag_deg = hdg_mag;
    st.heading_true_deg = hdg_true;
    st.pitch_rate_dps = pitch_rate_dps_;
    st.roll_rate_dps = roll_rate_dps_;

    const double comp_deg = chart::wrap_360(finite_or(sensors.mag_compass_deg, hdg_mag));
    const double comp_rad = comp_deg * chart::DEG_TO_RAD;
    const bool level_unaccel =
        (sensors.weight_on_wheels && st.groundspeed_kt < 1.5) ||
        (std::abs(st.roll_deg) < 2.5 &&
         std::abs(st.ias_dot_mps2) < 0.25 &&
         std::abs(st.yaw_rate_dps) < 1.5 &&
         std::abs(st.vsi_fpm) < 750.0);
    const double cur_avg_deg = chart::wrap_360(std::atan2(compass_sin_ema_, compass_cos_ema_) * chart::RAD_TO_DEG);
    if ((!compass_initialized_) || (!level_unaccel) || std::abs(chart::heading_diff_deg(comp_deg, cur_avg_deg)) > 12.0) {
        compass_initialized_ = true;
        compass_sin_ema_ = std::sin(comp_rad);
        compass_cos_ema_ = std::cos(comp_rad);
    } else {
        const double tau_comp = (sensors.weight_on_wheels && st.groundspeed_kt < 1.5) ? 0.65 : 2.5;
        const double a_comp = dt / (tau_comp + dt);
        compass_sin_ema_ += a_comp * (std::sin(comp_rad) - compass_sin_ema_);
        compass_cos_ema_ += a_comp * (std::cos(comp_rad) - compass_cos_ema_);
    }
    st.mag_compass_avg_deg = chart::wrap_360(std::atan2(compass_sin_ema_, compass_cos_ema_) * chart::RAD_TO_DEG);

    // 5. Synthetic Airspeed Channels & Pitot-Blockage Fault Voter
    const double aero_raw_kt = c172p_aero_model_ias_kt(AeroModelInput{
        st.rpm,
        st.pitch_deg,
        st.roll_deg,
        st.flaps_deg,
        st.vs_mps,
        sigma,
        ((!vacuum_gyro_failed_) && (!sensors.weight_on_wheels))
            ? AttitudeValidity::VALID
            : AttitudeValidity::INVALID,
        std::max(22.0, ias_filt_kt_ * chart::KT_TO_MPS),
        st.weight_scale_factor});
    if (sensors.weight_on_wheels) {
        aero_ias_ema_kt_ = meas_ias_kt;
    } else {
        const double tau_aero = vacuum_gyro_failed_ ? 2.2 : 0.35;
        aero_ias_ema_kt_ += (dt / (tau_aero + dt)) * (aero_raw_kt - aero_ias_ema_kt_);
    }
    st.aero_ias_kt = aero_ias_ema_kt_;

    double gps_wind_ias_kt = aero_ias_ema_kt_;
    const bool has_gps_wind = sensors.gps_valid && (!sensors.weight_on_wheels) && st.groundspeed_kt > 20.0;
    if (has_gps_wind) {
        const double air_e = st.vel_east_mps - wind_east_mps_;
        const double air_n = st.vel_north_mps - wind_north_mps_;
        const double gps_tas_mps = std::sqrt(air_e * air_e + air_n * air_n + st.vs_mps * st.vs_mps);
        gps_wind_ias_kt = std::max(0.0, gps_tas_mps * std::sqrt(sigma) * chart::MPS_TO_KT);
    }
    st.gps_wind_ias_kt = gps_wind_ias_kt;

    double synth_ias_kt = aero_ias_ema_kt_;
    if (has_gps_wind) {
        const double w_gps = vacuum_gyro_failed_
                                 ? (wind_initialized_ ? 0.92 : 0.85)
                                 : (wind_initialized_ ? 0.78 : 0.65);
        synth_ias_kt = w_gps * gps_wind_ias_kt + (1.0 - w_gps) * aero_ias_ema_kt_;
    }

    const double raw_pitot_mps = meas_ias_kt * chart::KT_TO_MPS;
    const double synth_ias_mps = synth_ias_kt * chart::KT_TO_MPS;
    const double a_pdot = dt / (0.45 + dt);
    raw_pitot_dot_mps2_ += a_pdot * (std::clamp((raw_pitot_mps - prev_raw_pitot_mps_) / dt, -5.0, 5.0) - raw_pitot_dot_mps2_);
    synth_ias_dot_mps2_ += a_pdot * (std::clamp((synth_ias_mps - prev_synth_ias_mps_) / dt, -5.0, 5.0) - synth_ias_dot_mps2_);
    prev_raw_pitot_mps_ = raw_pitot_mps;
    prev_synth_ias_mps_ = synth_ias_mps;

    const double pitot_err_kt = std::abs(meas_ias_kt - synth_ias_kt);
    const double aero_err_kt = std::abs(meas_ias_kt - aero_ias_ema_kt_);
    if ((!sensors.weight_on_wheels) && airborne_s_ >= 2.5) {
        const bool extreme_bad =
            (meas_ias_kt < 25.0 && synth_ias_kt > 45.0) ||
            (meas_ias_kt > 138.0 && synth_ias_kt < 115.0);
        if (!pitot_blocked_) {
            const bool static_suspect =
                static_port_blocked_ ||
                (sensors.gps_valid &&
                 (!baro_tracking_gps) &&
                 std::abs((meas_alt_ft - baro_gps_bias_ft_) - gps_alt_ft_) > 35.0 &&
                 std::abs((meas_alt_ft - baro_gps_bias_ft_) - sensors.gps_alt_msl_ft) > 35.0);
            if (extreme_bad && (!static_suspect)) {
                pitot_extreme_s_ += dt;
            } else {
                pitot_extreme_s_ = std::max(0.0, pitot_extreme_s_ - 2.0 * dt);
            }

            if ((!static_suspect) &&
                ((has_gps_wind && pitot_err_kt > PITOT_DISAGREE_KT && aero_err_kt > 7.5) ||
                 ((!has_gps_wind) && std::abs(ias_dot_mps2_) < 0.35 && aero_err_kt > 14.0))) {
                pitot_disagree_s_ += dt;
            } else {
                pitot_disagree_s_ = std::max(0.0, pitot_disagree_s_ - 2.0 * dt);
            }

            if (pitot_disagree_s_ >= PITOT_DETECT_S || pitot_extreme_s_ >= 0.30) {
                pitot_blocked_ = true;
                pitot_recover_s_ = 0.0;
                pitot_blocked_alt_ft_ = st.alt_msl_ft;
            }
        } else {
            const double trapped_ias_dot_mps2 = (sigma * chart::G_MPS2 * st.vs_mps) / std::max(18.0, raw_pitot_mps);
            const bool altimeter_like_drift =
                std::abs(st.vsi_fpm) > 120.0 &&
                std::abs(trapped_ias_dot_mps2) > 0.14 &&
                std::abs(raw_pitot_dot_mps2_ - trapped_ias_dot_mps2) < 0.55 * std::abs(trapped_ias_dot_mps2) &&
                std::abs(raw_pitot_dot_mps2_ - synth_ias_dot_mps2_) > 0.35 * std::abs(trapped_ias_dot_mps2);
            if (pitot_err_kt <= PITOT_RECOVER_KT && meas_ias_kt >= 35.0 && (!altimeter_like_drift)) {
                if (pitot_recover_s_ == 0.0) {
                    pitot_rec_start_kt_ = meas_ias_kt;
                    pitot_rec_start_synth_kt_ = synth_ias_kt;
                }
                const double rel_drift_kt = std::abs(
                    (meas_ias_kt - pitot_rec_start_kt_) - (synth_ias_kt - pitot_rec_start_synth_kt_));
                if (rel_drift_kt > 2.8) {
                    pitot_recover_s_ = 0.0;
                } else {
                    pitot_recover_s_ += dt;
                    if (pitot_recover_s_ >= PITOT_RECOVER_S) {
                        pitot_blocked_ = false;
                        pitot_disagree_s_ = 0.0;
                        pitot_extreme_s_ = 0.0;
                        pitot_recover_s_ = 0.0;
                    }
                }
            } else {
                pitot_recover_s_ = 0.0;
            }
        }
    } else if (sensors.weight_on_wheels && st.groundspeed_kt < 15.0) {
        pitot_blocked_ = false;
        pitot_disagree_s_ = 0.0;
        pitot_extreme_s_ = 0.0;
        pitot_recover_s_ = 0.0;
    }

    st.pitot_blocked = pitot_blocked_ || (voted_adahrs && voted_adahrs->pitot_blocked != 0u);
    st.pitot_heat_recommended = st.pitot_blocked;

    const bool use_synth_ias = st.pitot_blocked || st.static_port_blocked;
    const double ias_source_kt = use_synth_ias ? synth_ias_kt : meas_ias_kt;
    const double tau_ias = use_synth_ias ? 0.18 : 0.12;
    const double a_ias = dt / (tau_ias + dt);
    ias_filt_kt_ += a_ias * (ias_source_kt - ias_filt_kt_);
    const double ias_mps = ias_filt_kt_ * chart::KT_TO_MPS;
    const double raw_ias_dot = (ias_mps - prev_ias_mps_) / dt;
    prev_ias_mps_ = ias_mps;
    const double a_dot = dt / (0.30 + dt);
    ias_dot_mps2_ += a_dot * (std::clamp(raw_ias_dot, -5.0, 5.0) - ias_dot_mps2_);
    st.ias_kt = ias_filt_kt_;
    st.ias_mps = ias_mps;
    st.ias_dot_mps2 = ias_dot_mps2_;

    // 6. Wind estimation
    if (sensors.fisb_metar.has_value() && (!wind_initialized_)) {
        const auto [vn_fps, ve_fps] = chart::wind_from_to_ne_fps(
            sensors.fisb_metar->wind_dir_deg, sensors.fisb_metar->wind_speed_kt);
        wind_north_mps_ = vn_fps * chart::M_PER_FT;
        wind_east_mps_ = ve_fps * chart::M_PER_FT;
        wind_initialized_ = true;
    } else if (
        sensors.fisb_metar.has_value() &&
        (sensors.weight_on_wheels ||
         ((vacuum_gyro_failed_ || st.pitot_blocked || st.static_port_blocked) &&
          st.wheel_agl_ft < 2500.0))) {
        const auto [vn_fps, ve_fps] = chart::wind_from_to_ne_fps(
            sensors.fisb_metar->wind_dir_deg, sensors.fisb_metar->wind_speed_kt);
        const double tau_w = sensors.weight_on_wheels ? 1.0 : 8.0;
        const double a_w = dt / (tau_w + dt);
        wind_north_mps_ += a_w * (vn_fps * chart::M_PER_FT - wind_north_mps_);
        wind_east_mps_ += a_w * (ve_fps * chart::M_PER_FT - wind_east_mps_);
    } else if (
        (!sensors.weight_on_wheels) &&
        sensors.gps_valid &&
        (!st.pitot_blocked) &&
        (!st.static_port_blocked) &&
        (!vacuum_gyro_failed_) &&
        pitot_disagree_s_ < 0.10 &&
        static_disagree_s_ < 0.10 &&
        ((!wind_initialized_) || aero_err_kt < 7.5) &&
        st.vacuum_inhg >= 4.0 &&
        st.ias_kt > 45.0 &&
        std::abs(st.roll_deg) < 8.0 &&
        std::abs(meas_slip) < 0.12 &&
        st.wheel_agl_ft > 60.0) {
        const double tas_mps = st.ias_mps / std::sqrt(sigma);
        const auto u_h = chart::heading_to_unit_en(st.heading_true_deg);
        const double w_e_meas = st.vel_east_mps - tas_mps * u_h.east_m;
        const double w_n_meas = st.vel_north_mps - tas_mps * u_h.north_m;
        const double a_w = dt / (6.0 + dt);
        wind_east_mps_ += a_w * (w_e_meas - wind_east_mps_);
        wind_north_mps_ += a_w * (w_n_meas - wind_north_mps_);
        wind_initialized_ = true;
    }

    st.wind_east_mps = wind_east_mps_;
    st.wind_north_mps = wind_north_mps_;
    const double w_spd_mps = std::hypot(wind_east_mps_, wind_north_mps_);
    st.wind_speed_kt = w_spd_mps * chart::MPS_TO_KT;
    if (w_spd_mps > 0.2) {
        const double to_deg = std::atan2(wind_east_mps_, wind_north_mps_) * chart::RAD_TO_DEG;
        st.wind_from_true_deg = chart::wrap_360(to_deg + 180.0);
    } else {
        st.wind_from_true_deg = 0.0;
    }

    // 7. Zero-Cheat Structural Airframe Icing Performance-Deficit Voter
    if ((!sensors.weight_on_wheels) && airborne_s_ >= 4.0) {
        const double v_clean_power_kt = c172p_clean_icing_polar_ias_kt(PolarFlightState{
            st.rpm, st.flaps_deg, st.vs_mps, sigma, st.weight_scale_factor});
        const bool pitot_agrees_gps = (!has_gps_wind) || (std::abs(meas_ias_kt - gps_wind_ias_kt) < 7.0);
        const bool ias_obs_valid = ((!st.pitot_blocked) && pitot_agrees_gps) || (st.pitot_blocked && has_gps_wind);
        const double ias_meas_kt = (st.pitot_blocked && has_gps_wind) ? gps_wind_ias_kt : ias_filt_kt_;
        const bool healthy_power = sensors.engine_audible_firing && (st.rpm >= 1900.0) && (st.flaps_deg < 2.0);
        const bool above_pattern_agl = (!sensors.radar_alt_valid) || (st.wheel_agl_ft > 900.0);
        const bool steady_wings = std::abs(st.roll_deg) < 25.0;
        const bool in_valid_vs_band = (!mountain_downdraft_active_) && (st.vsi_fpm >= -650.0 && st.vsi_fpm <= 1150.0);
        const bool clear_dry_vmc =
            sensors.fisb_metar.has_value() &&
            sensors.fisb_metar->visibility_sm >= 8.0 &&
            sensors.fisb_metar->ceiling_agl_ft >= 10000.0 &&
            (!st.pitot_blocked);

        if (ias_obs_valid && healthy_power && above_pattern_agl && steady_wings && in_valid_vs_band) {
            const double raw_residual_kt = std::clamp(
                v_clean_power_kt - ias_meas_kt - 14.0 * st.ias_dot_mps2, -14.0, 32.0);
            drag_deficit_ema_kt_ = std::max(
                -3.5,
                drag_deficit_ema_kt_ + (dt / (5.0 + dt)) * (raw_residual_kt - drag_deficit_ema_kt_));
        } else {
            drag_deficit_ema_kt_ *= std::exp(-dt / 3.0);
        }

        if (!airframe_icing_suspected_) {
            if (ias_obs_valid &&
                healthy_power &&
                above_pattern_agl &&
                steady_wings &&
                in_valid_vs_band &&
                (!clear_dry_vmc) &&
                (st.oat_c <= 2.5) &&
                (drag_deficit_ema_kt_ >= 6.5)) {
                airframe_ice_detect_s_ += dt;
                if (airframe_ice_detect_s_ >= 4.0) {
                    airframe_icing_suspected_ = true;
                    airframe_ice_clear_s_ = 0.0;
                }
            } else {
                airframe_ice_detect_s_ = std::max(0.0, airframe_ice_detect_s_ - 1.5 * dt);
            }
        } else {
            if (st.oat_c >= 2.5 && drag_deficit_ema_kt_ < 3.0) {
                airframe_ice_clear_s_ += dt;
                if (airframe_ice_clear_s_ >= 4.5) {
                    airframe_icing_suspected_ = false;
                    airframe_ice_detect_s_ = 0.0;
                    airframe_ice_clear_s_ = 0.0;
                }
            } else {
                airframe_ice_clear_s_ = std::max(0.0, airframe_ice_clear_s_ - dt);
            }
        }
    } else {
        drag_deficit_ema_kt_ *= std::exp(-dt / 1.5);
        airframe_ice_detect_s_ = 0.0;
        if (st.oat_c >= 2.5) {
            airframe_ice_clear_s_ += dt;
            if (airframe_ice_clear_s_ >= 3.0) {
                airframe_icing_suspected_ = false;
            }
        }
    }

    const bool adahrs_ice_disc =
        (st.oat_c <= 2.5) && (!sensors.weight_on_wheels) &&
        ((voted_adahrs != nullptr && (voted_adahrs->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u) ||
         (sensors.has_adahrs && (sensors.adahrs.discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u));
    if (adahrs_ice_disc) {
        airframe_icing_suspected_ = true;
        airframe_ice_clear_s_ = 0.0;
    }
    st.airframe_icing_suspected = airframe_icing_suspected_;
    st.estimated_drag_penalty_kt = std::max(0.0, drag_deficit_ema_kt_);

    // 9. Zero-Cheat Severe Turbulence High-Pass Accelerometer & ADAHRS Discrete Voter
    double meas_normal_g = 1.0;
    if (voted_adahrs != nullptr) {
        meas_normal_g = finite_or(static_cast<double>(voted_adahrs->normal_g), 1.0);
    } else if (sensors.has_adahrs) {
        meas_normal_g = finite_or(static_cast<double>(sensors.adahrs.ch[0].normal_g.value), 1.0);
    }
    st.normal_g = meas_normal_g;
    if (!sensors.weight_on_wheels) {
        turb_g_mean_ += (dt / (1.8 + dt)) * (meas_normal_g - turb_g_mean_);
        const double g_hp = meas_normal_g - turb_g_mean_;
        turb_g_var_ += (dt / (2.2 + dt)) * ((g_hp * g_hp) - turb_g_var_);
        st.turbulence_g_rms = std::sqrt(std::max(0.0, turb_g_var_));
        const bool adahrs_turb_disc =
            (voted_adahrs != nullptr && (voted_adahrs->discrete_flags & ADAHRS_DISC_SEVERE_TURB) != 0u) ||
            (sensors.has_adahrs && (sensors.adahrs.discrete_flags & ADAHRS_DISC_SEVERE_TURB) != 0u);
        if (adahrs_turb_disc || st.turbulence_g_rms >= 0.34) {
            severe_turb_detected_ = true;
            severe_turb_hold_s_ = 6.0;
        } else if (severe_turb_detected_) {
            if (st.turbulence_g_rms < 0.20) {
                severe_turb_hold_s_ = std::max(0.0, severe_turb_hold_s_ - dt);
                if (severe_turb_hold_s_ <= 0.0) {
                    severe_turb_detected_ = false;
                }
            } else {
                severe_turb_hold_s_ = std::max(severe_turb_hold_s_, 2.0);
            }
        }
    } else {
        turb_g_mean_ = 1.0;
        turb_g_var_ = 0.0;
        severe_turb_detected_ = false;
        severe_turb_hold_s_ = 0.0;
        st.turbulence_g_rms = 0.0;
    }
    st.severe_turbulence_detected = severe_turb_detected_;

    // 8. Zero-Cheat Severe Mountain Lee-Wave Downdraft Voter
    if ((!sensors.weight_on_wheels) && airborne_s_ >= 4.0) {
        const bool high_power = sensors.engine_audible_firing && st.rpm >= 2200.0;
        const bool severe_sink =
            (!airframe_icing_suspected_) &&
            ((high_power && st.vsi_fpm < -380.0 && st.pitch_deg >= 0.5 && st.wind_speed_kt >= 14.0) ||
             (high_power && st.rpm >= 2320.0 && st.vsi_fpm < -480.0 && st.pitch_deg >= 0.5));
        if (!mountain_downdraft_active_) {
            if (severe_sink) {
                downdraft_detect_s_ += dt;
                if (downdraft_detect_s_ >= 1.8) {
                    mountain_downdraft_active_ = true;
                    downdraft_clear_s_ = 0.0;
                }
            } else {
                downdraft_detect_s_ = std::max(0.0, downdraft_detect_s_ - 2.0 * dt);
            }
        } else {
            if (st.vsi_fpm >= -120.0) {
                downdraft_clear_s_ += dt;
                if (downdraft_clear_s_ >= 3.5) {
                    mountain_downdraft_active_ = false;
                    downdraft_detect_s_ = 0.0;
                    downdraft_clear_s_ = 0.0;
                }
            } else {
                downdraft_clear_s_ = 0.0;
            }
        }
    } else {
        mountain_downdraft_active_ = false;
        downdraft_detect_s_ = 0.0;
        downdraft_clear_s_ = 0.0;
    }
    st.mountain_downdraft_active = mountain_downdraft_active_;

    return st;
}

}  // namespace leftseat::pilot
