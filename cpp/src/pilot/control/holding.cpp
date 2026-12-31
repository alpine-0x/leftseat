#include "leftseat/pilot/control/holding.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace leftseat::pilot::control {

namespace {

std::string upper_trim(std::string s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
        s.erase(s.begin());
    }
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) {
        s.pop_back();
    }
    for (auto& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

}  // namespace

std::string select_hold_entry(
    double track_true_deg,
    double inbound_course_true_deg,
    const std::string& turn_direction) {
    const double outbound_deg = chart::wrap_360(inbound_course_true_deg + 180.0);
    const double rel = chart::heading_diff_deg(track_true_deg, outbound_deg);
    const double signed_rel = (upper_trim(turn_direction) != "LEFT") ? rel : -rel;

    if (signed_rel >= -70.0 && signed_rel <= 0.0) {
        return "TEARDROP";
    }
    if (signed_rel > 0.0 && signed_rel <= 110.0) {
        return "PARALLEL";
    }
    return "DIRECT";
}

HoldingPatternController::HoldingPatternController(
    const chart::HoldingPattern& hold_in,
    const chart::Airport& airport_in,
    TECSController& tecs,
    L1LateralController& lateral,
    std::optional<double> target_alt_msl_ft_in,
    double hold_ias_kt_in,
    double approach_mixture_in)
    : hold(hold_in),
      airport(airport_in),
      target_alt_msl_ft(target_alt_msl_ft_in.has_value()
                            ? std::max(hold_in.min_alt_msl_ft, *target_alt_msl_ft_in)
                            : hold_in.min_alt_msl_ft),
      hold_ias_kt(hold_ias_kt_in),
      approach_mixture(std::max(0.55, std::min(1.0, approach_mixture_in))),
      turn_sign((upper_trim(hold_in.turn_direction) == "LEFT") ? -1.0 : 1.0),
      inbound_true(chart::wrap_360(hold_in.inbound_course_true_deg)),
      outbound_true(chart::wrap_360(inbound_true + 180.0)),
      tecs_(tecs),
      lateral_(lateral) {
    auto [ue, un] = chart::heading_to_unit_en(inbound_true);
    auto [in_lat, in_lon] = chart::enu_to_latlon(
        -4.0 * chart::M_PER_NM * ue,
        -4.0 * chart::M_PER_NM * un,
        hold.fix_lat_deg,
        hold.fix_lon_deg);
    in_start_lat_ = in_lat;
    in_start_lon_ = in_lon;
}

void HoldingPatternController::reset() noexcept {
    subphase_ = "ENROUTE_TO_FIX";
    entry_type_.clear();
    circuits_completed_ = 0;
    established_ = false;
    leg_timer_s_ = 0.0;
    abeam_passed_ = false;
    prev_vor_tf_ = "OFF";
    vor_cdi_int_ = 0.0;
    prev_vor_cdi_ = 0.0;
    vor_cdi_rate_ = 0.0;
}

std::pair<double, double> HoldingPatternController::compute_wind_corrections(
    const EstimatedState& est) const noexcept {
    const double v_tas_mps = std::max(32.0, hold_ias_kt * chart::KT_TO_MPS);
    auto [ue, un] = chart::heading_to_unit_en(inbound_true);
    const double re = un;
    const double rn = -ue;
    const double w_cross_in = est.wind_east_mps * re + est.wind_north_mps * rn;
    const double w_along_in = est.wind_east_mps * ue + est.wind_north_mps * un;
    const double sin_wca = std::max(-0.45, std::min(0.45, -w_cross_in / v_tas_mps));
    const double inbound_wca_deg = std::asin(sin_wca) * chart::RAD_TO_DEG;
    const double outbound_wca_deg = std::max(-30.0, std::min(30.0, -3.0 * inbound_wca_deg));
    const double headwind_in_kt = -w_along_in * chart::MPS_TO_KT;
    const double target_out_s = std::max(35.0, std::min(85.0, hold.leg_time_s - 0.85 * headwind_in_kt));
    return {outbound_wca_deg, target_out_s};
}

double HoldingPatternController::turn_toward_heading(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    double target_hdg_deg,
    std::optional<double> forced_turn_sign,
    double max_bank_deg) {
    const double ref = est.heading_true_deg;
    const double err = chart::heading_diff_deg(target_hdg_deg, ref);
    if (forced_turn_sign.has_value() && std::abs(err) > 45.0) {
        const double bank_cmd = (*forced_turn_sign) * max_bank_deg;
        (void)lateral_.apply_bank_and_yaw(est, ctrl, dt, bank_cmd, max_bank_deg);
    } else {
        (void)lateral_.track_heading(est, ctrl, dt, target_hdg_deg, false, max_bank_deg);
    }
    return std::abs(err);
}

HoldingStatus HoldingPatternController::step(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    bool exit_requested) {
    dt = std::max(1e-4, dt);
    const bool use_vor_nav =
        (hold.nav_source == "VOR" || !est.gps_valid) && hold.vor_freq_mhz.has_value();
    if (hold.vor_freq_mhz.has_value()) {
        ctrl.bus.nav_freq_mhz = static_cast<float>(*hold.vor_freq_mhz);
        ctrl.bus.obs_deg = static_cast<float>(hold.inbound_course_mag_deg);
    }

    ctrl.bus.parking_brake = 0;
    ctrl.bus.carb_heat = (est.alt_msl_ft > target_alt_msl_ft + 250.0) ? 1 : 0;
    ctrl.bus.mixture = static_cast<float>(approach_mixture);
    if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered)) {
        ctrl.bus.flaps_detent_deg = 0;
    }

    const double ac_lat = est.lat_deg;
    const double ac_lon = est.lon_deg;
    auto [e_fix, n_fix] = chart::latlon_to_enu_m(ac_lat, ac_lon, hold.fix_lat_deg, hold.fix_lon_deg);
    auto [ue, un] = chart::heading_to_unit_en(inbound_true);
    const double re = un;
    const double rn = -ue;
    const double along_fix_m = e_fix * ue + n_fix * un;
    const double cross_fix_m = e_fix * re + n_fix * rn;
    const double dist_fix_m = std::hypot(e_fix, n_fix);
    const double dist_fix_nm =
        (use_vor_nav && est.vor_valid && !est.gps_valid && est.dme_nm > 0.0)
            ? est.dme_nm
            : (dist_fix_m / chart::M_PER_NM);

    if (est.vor_valid) {
        const double raw_r = (est.vor_cdi_dots - prev_vor_cdi_) / dt;
        prev_vor_cdi_ = est.vor_cdi_dots;
        vor_cdi_rate_ += (dt / (0.45 + dt)) * (std::max(-3.0, std::min(3.0, raw_r)) - vor_cdi_rate_);
    }

    const bool vor_flipped_to_from =
        use_vor_nav && est.vor_valid && prev_vor_tf_ == "TO" && est.vor_to_from == "FROM" &&
        dist_fix_nm < 1.2;
    if (est.vor_valid) {
        prev_vor_tf_ = est.vor_to_from;
    }

    const double max_bank = est.partial_panel_active ? 15.0 : 21.0;
    auto [outbound_wca_deg, target_out_s] = compute_wind_corrections(est);
    const double outbound_hdg_deg = chart::wrap_360(outbound_true + outbound_wca_deg);
    bool exit_ready = false;

    if (subphase_ == "ENROUTE_TO_FIX") {
        const double brg_fix = chart::bearing_deg(ac_lat, ac_lon, hold.fix_lat_deg, hold.fix_lon_deg);
        (void)lateral_.track_heading(est, ctrl, dt, brg_fix, est.gps_valid, max_bank);
        const bool at_fix = (dist_fix_m <= 480.0) || vor_flipped_to_from;
        if (at_fix) {
            const double arr_trk = (est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
            entry_type_ = select_hold_entry(arr_trk, inbound_true, hold.turn_direction);
            leg_timer_s_ = 0.0;
            abeam_passed_ = false;
            if (entry_type_ == "TEARDROP") {
                subphase_ = "ENTRY_TEARDROP";
            } else if (entry_type_ == "PARALLEL") {
                subphase_ = "ENTRY_PARALLEL";
            } else {
                subphase_ = "TURN_OUTBOUND";
            }
        }
    } else if (subphase_ == "ENTRY_TEARDROP") {
        const double td_hdg = chart::wrap_360(outbound_true - turn_sign * 30.0 + 0.5 * outbound_wca_deg);
        (void)lateral_.track_heading(est, ctrl, dt, td_hdg, false, max_bank);
        leg_timer_s_ += dt;
        const bool leg_done =
            (hold.leg_length_nm.has_value() && dist_fix_nm >= *hold.leg_length_nm) ||
            (!hold.leg_length_nm.has_value() && leg_timer_s_ >= target_out_s) ||
            (leg_timer_s_ >= 90.0);
        if (leg_done) {
            subphase_ = "TURN_INBOUND";
            leg_timer_s_ = 0.0;
        }
    } else if (subphase_ == "ENTRY_PARALLEL") {
        (void)lateral_.track_heading(est, ctrl, dt, outbound_hdg_deg, false, max_bank);
        leg_timer_s_ += dt;
        const bool leg_done =
            (hold.leg_length_nm.has_value() && dist_fix_nm >= *hold.leg_length_nm) ||
            (!hold.leg_length_nm.has_value() && leg_timer_s_ >= target_out_s) ||
            (leg_timer_s_ >= 90.0);
        if (leg_done) {
            subphase_ = "PARALLEL_TURN_INBOUND";
            leg_timer_s_ = 0.0;
        }
    } else if (subphase_ == "PARALLEL_TURN_INBOUND") {
        const double intercept_hdg = chart::wrap_360(inbound_true - turn_sign * 35.0);
        const double err = turn_toward_heading(est, ctrl, dt, intercept_hdg, -turn_sign, max_bank);
        if (err <= 28.0) {
            subphase_ = "INBOUND";
            leg_timer_s_ = 0.0;
        }
    } else if (subphase_ == "TURN_OUTBOUND") {
        const double err = turn_toward_heading(est, ctrl, dt, outbound_hdg_deg, turn_sign, max_bank);
        if (err <= 22.0) {
            subphase_ = "OUTBOUND";
            leg_timer_s_ = 0.0;
            abeam_passed_ = (along_fix_m <= 150.0);
        }
    } else if (subphase_ == "OUTBOUND") {
        (void)lateral_.track_heading(est, ctrl, dt, outbound_hdg_deg, false, max_bank);
        if (!abeam_passed_ && along_fix_m <= 100.0) {
            abeam_passed_ = true;
            leg_timer_s_ = 0.0;
        }
        if (abeam_passed_) {
            leg_timer_s_ += dt;
        } else {
            leg_timer_s_ += dt * 0.5;
        }
        bool leg_done = false;
        if (hold.leg_length_nm.has_value()) {
            leg_done = (dist_fix_nm >= *hold.leg_length_nm) || (leg_timer_s_ >= 110.0);
        } else {
            leg_done = (abeam_passed_ && leg_timer_s_ >= target_out_s) || (leg_timer_s_ >= 95.0);
        }
        if (leg_done) {
            subphase_ = "TURN_INBOUND";
            leg_timer_s_ = 0.0;
        }
    } else if (subphase_ == "TURN_INBOUND") {
        const double err = turn_toward_heading(est, ctrl, dt, inbound_true, turn_sign, max_bank);
        if (err <= 35.0) {
            subphase_ = "INBOUND";
            leg_timer_s_ = 0.0;
            vor_cdi_int_ = 0.0;
        }
    } else {
        leg_timer_s_ += dt;
        if (use_vor_nav && est.vor_valid && !est.gps_valid) {
            double tgt_hdg = inbound_true;
            if (dist_fix_nm > 0.60 && std::abs(est.vor_cdi_dots) < 4.9) {
                if (std::abs(est.vor_cdi_dots) < 2.0) {
                    vor_cdi_int_ =
                        std::max(-10.0, std::min(10.0, vor_cdi_int_ + 0.45 * est.vor_cdi_dots * dt));
                }
                const double delta = std::max(
                    -35.0,
                    std::min(35.0, 9.5 * est.vor_cdi_dots + 12.0 * vor_cdi_rate_ + vor_cdi_int_));
                tgt_hdg = chart::wrap_360(inbound_true + delta);
            }
            (void)lateral_.track_heading(est, ctrl, dt, tgt_hdg, false, max_bank);
        } else {
            const auto c1 = airport.latlon_to_enu(in_start_lat_, in_start_lon_);
            const auto c2 = airport.latlon_to_enu(hold.fix_lat_deg, hold.fix_lon_deg);
            (void)lateral_.track_line(
                est, ctrl, dt, c1.east_m, c1.north_m, c2.east_m, c2.north_m, 20.0, 0.90, 160.0, max_bank);
        }

        const bool passed_fix =
            (dist_fix_m <= 480.0) ||
            (along_fix_m >= -120.0 && std::abs(cross_fix_m) < 1600.0 && leg_timer_s_ > 12.0) ||
            (vor_flipped_to_from && leg_timer_s_ > 10.0);
        if (passed_fix) {
            established_ = true;
            circuits_completed_ += 1;
            if (exit_requested) {
                exit_ready = true;
            } else {
                subphase_ = "TURN_OUTBOUND";
                leg_timer_s_ = 0.0;
                abeam_passed_ = false;
            }
        }
    }

    double cmd_ias = hold_ias_kt;
    if (est.flaps_deg > 12.0) {
        cmd_ias = std::min(cmd_ias, 75.0);
    } else if (est.flaps_deg > 2.0) {
        cmd_ias = std::min(cmd_ias, 98.0);
    }
    (void)tecs_.step(
        est, ctrl, dt, cmd_ias, target_alt_msl_ft, std::nullopt, -500.0, 650.0, -6.0, 10.0);

    return HoldingStatus{
        subphase_,
        entry_type_.empty() ? "PENDING" : entry_type_,
        circuits_completed_,
        established_,
        dist_fix_nm,
        leg_timer_s_,
        exit_ready,
    };
}

}  // namespace leftseat::pilot::control
