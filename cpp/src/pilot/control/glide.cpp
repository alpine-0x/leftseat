#include "leftseat/pilot/control/glide.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

DeadStickGlideController::DeadStickGlideController(
    TECSController& tecs,
    L1LateralController& lateral,
    double initial_agl_ft_in,
    chart::SurfaceContamination surface_contamination_in) noexcept
    : initial_agl_ft(initial_agl_ft_in),
      is_efato(initial_agl_ft_in < spec::EFATO_LOW_AGL_FT),
      surface_contamination(surface_contamination_in),
      tecs_(tecs),
      lateral_(lateral) {}

void DeadStickGlideController::reset(double initial_agl_ft_in) noexcept {
    initial_agl_ft = initial_agl_ft_in;
    is_efato = initial_agl_ft_in < spec::EFATO_LOW_AGL_FT;
    subphase_ = DeadStickSubphase::GLIDE_ENROUTE;
    orbiting_ = false;
    sturn_side_ = -1.0;
    slip_active_ = false;
    wow_s_ = 0.0;
    flare_wow_latched_ = false;
    rollout_s_ = 0.0;
    flare_ele_int_ = 0.0;
    flare_entry_h_ft_ = FLARE_START_AGL_FT;
    flare_entry_vs_fpm_ = -850.0;
    flare_prev_vs_fpm_ = -850.0;
    flare_vs_dot_fpm_s_ = 0.0;
    flare_ele_prev_ = 0.0;
    rad_baro_bias_ft_ = 0.0;
    tecs_seeded_ = false;
    forward_slip_used = false;
    flaps_energy_mgmt_used = false;
    high_key_orbit_used = false;
    touchdown_detected = false;
}

DeadStickGlideController::LocalFrameResult DeadStickGlideController::site_local_frame(
    double ac_lat,
    double ac_lon,
    const chart::GlideCandidate& target) noexcept {
    auto [e_ac, n_ac] = chart::latlon_to_enu_m(
        chart::LatLon{ac_lat, ac_lon}, chart::LatLonRef{chart::LatLon{target.lat_deg, target.lon_deg}});
    auto [ue, un] = chart::heading_to_unit_en(target.heading_true_deg);
    const double re = un;
    const double rn = -ue;
    const double along_m = e_ac * ue + n_ac * un;
    const double cross_m = e_ac * re + n_ac * rn;
    return {along_m, cross_m, e_ac, n_ac};
}

DeadStickStatus DeadStickGlideController::step(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const chart::GlideCandidate& target,
    FlapAvailability flap_availability) {
    const bool allow_flaps = (flap_availability == FlapAvailability::AVAILABLE);
    dt = std::max(1e-4, dt);
    if (!tecs_seeded_) {
        tecs_seeded_ = true;
        tecs_.reset(0.0, std::min(1.5, est.pitch_deg), ctrl.bus.elevator_trim);
    }

    const double ac_lat = est.lat_deg;
    const double ac_lon = est.lon_deg;
    const auto lf = site_local_frame(ac_lat, ac_lon, target);
    const double along_m = lf.along_m;
    const double cross_m = lf.cross_m;
    const double aim_along_m = std::min(100.0, 0.25 * target.length_ft * chart::M_PER_FT);
    const double dist_aim_m = std::hypot(aim_along_m - along_m, cross_m);

    const double baro_h_ft = std::max(0.0, est.alt_msl_ft - target.elevation_ft - 4.4);
    double h_agl_ft = 0.0;
    if (est.radar_alt_valid && (est.wheel_agl_ft < 120.0 || dist_aim_m < 1800.0)) {
        h_agl_ft = est.wheel_agl_ft;
        rad_baro_bias_ft_ += (dt / (0.25 + dt)) * ((baro_h_ft - est.wheel_agl_ft) - rad_baro_bias_ft_);
    } else {
        h_agl_ft = std::max(0.0, baro_h_ft - rad_baro_bias_ft_);
    }

    const double brg_aim =
        (dist_aim_m > 10.0)
            ? chart::bearing_deg(chart::GeoSegment2D{
                  chart::LatLon{ac_lat, ac_lon}, chart::LatLon{target.lat_deg, target.lon_deg}})
            : target.heading_true_deg;
    double base_ld = est.prop_windmilling ? spec::WINDMILL_LD : spec::SEIZED_PROP_LD;
    if (est.airframe_icing_suspected) {
        base_ld *= spec::ICING_LD_SCALE;
    }
    const double w_scale = std::max(1.0, std::min(1.15, est.weight_scale_factor));
    const double eff_best_glide_kt =
        BEST_GLIDE_KIAS * w_scale + (est.airframe_icing_suspected ? spec::ICING_GLIDE_IAS_PENALTY_KT : 0.0);
    const double eff_ld = chart::compute_effective_glide_ratio(
        brg_aim,
        chart::WindVectorMps{est.wind_east_mps, est.wind_north_mps},
        est.alt_msl_ft,
        est.oat_c,
        chart::GlidePolarParams{base_ld, eff_best_glide_kt, 0.0});
    const double h_req_ft = (dist_aim_m * chart::FT_PER_M) / eff_ld;
    const double h_excess_ft = h_agl_ft - h_req_ft;

    if (subphase_ == DeadStickSubphase::ROLLOUT || subphase_ == DeadStickSubphase::STOPPED) {
        return step_rollout(est, ctrl, dt, target, dist_aim_m, h_agl_ft, h_excess_ft);
    }

    if (est.weight_on_wheels &&
        (h_agl_ft < 12.0 || (!est.radar_alt_valid) || subphase_ == DeadStickSubphase::FLARE)) {
        wow_s_ += dt;
        if (wow_s_ >= 0.08) {
            subphase_ = DeadStickSubphase::ROLLOUT;
            touchdown_detected = true;
            rollout_s_ = 0.0;
            return step_rollout(est, ctrl, dt, target, dist_aim_m, h_agl_ft, h_excess_ft);
        }
    } else {
        wow_s_ = 0.0;
    }

    const double t_k = std::max(220.0, est.oat_c + 273.15);
    const double p_ratio = std::pow(std::max(0.1, 1.0 - 6.8756e-6 * std::max(0.0, est.alt_msl_ft)), 5.2559);
    const double sigma = std::max(0.45, std::min(1.20, p_ratio * (288.15 / t_k)));
    const double da_scale = std::max(1.0, 1.0 / std::sqrt(sigma));
    const double eff_flare_start_agl =
        (da_scale > 1.08 && est.vsi_fpm < -480.0) ? 34.0 : 27.5;

    if (subphase_ != DeadStickSubphase::FLARE && h_agl_ft <= eff_flare_start_agl) {
        subphase_ = DeadStickSubphase::FLARE;
        slip_active_ = false;
        flare_entry_h_ft_ = std::max(12.0, h_agl_ft);
        const double vs_entry = est.radar_alt_valid ? est.flare_vs_fpm : est.vsi_fpm;
        flare_entry_vs_fpm_ = std::max(-1150.0, std::min(-420.0, vs_entry));
        flare_prev_vs_fpm_ = vs_entry;
        flare_vs_dot_fpm_s_ = 0.0;
        flare_ele_int_ = std::max(0.0, std::min(0.14, static_cast<double>(ctrl.bus.elevator)));
        flare_ele_prev_ = std::max(0.0, static_cast<double>(ctrl.bus.elevator));
    }

    if (subphase_ == DeadStickSubphase::FLARE) {
        return step_flare(est, ctrl, dt, target, dist_aim_m, h_agl_ft, h_excess_ft);
    }

    const double max_bank = (is_efato || h_agl_ft < 400.0)
                                ? 14.0
                                : (est.partial_panel_active ? 15.0 : 20.0);
    const double hdg_align_err =
        std::abs(chart::heading_diff_deg(target.heading_true_deg, est.track_true_deg));

    if (is_efato ||
        target.site_type == chart::EmergencySiteType::FORWARD_CORRIDOR ||
        target.site_type == chart::EmergencySiteType::WATER_DITCHING) {
        subphase_ = DeadStickSubphase::FINAL_GLIDE;
        orbiting_ = false;
    } else {
        if (orbiting_) {
            if (h_excess_ft <= 220.0 || h_agl_ft <= 700.0 || along_m >= -2100.0) {
                orbiting_ = false;
                subphase_ = DeadStickSubphase::FINAL_GLIDE;
            }
        } else {
            if (dist_aim_m <= 4200.0 && along_m <= -2300.0 && h_excess_ft >= 420.0 && h_agl_ft >= 900.0) {
                orbiting_ = true;
                high_key_orbit_used = true;
                subphase_ = DeadStickSubphase::HIGH_KEY_ORBIT;
            } else if (dist_aim_m <= 4200.0 && along_m < target.length_ft * chart::M_PER_FT * 0.85 &&
                       std::abs(cross_m) < 1200.0) {
                subphase_ = DeadStickSubphase::FINAL_GLIDE;
            } else {
                subphase_ = DeadStickSubphase::GLIDE_ENROUTE;
            }
        }
    }

    int desired_flaps = static_cast<int>(ctrl.bus.flaps_detent_deg);
    if (allow_flaps && (!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
        if (subphase_ == DeadStickSubphase::FINAL_GLIDE) {
            // NOLINTBEGIN(bugprone-branch-clone)
            if (target.site_type != chart::EmergencySiteType::RUNWAY && h_agl_ft <= 165.0 && est.ias_kt < 80.0) {
                desired_flaps = 30;
                flaps_energy_mgmt_used = true;
            } else if (h_excess_ft >= 190.0 && dist_aim_m < 2200.0 && est.ias_kt < 79.0) {
                desired_flaps = std::max(desired_flaps, 30);
                flaps_energy_mgmt_used = true;
            } else if (h_excess_ft >= 120.0 && dist_aim_m < 2400.0 && est.ias_kt < 80.0) {
                desired_flaps = std::max(desired_flaps, 20);
                flaps_energy_mgmt_used = true;
            } else if (h_excess_ft >= 65.0 && dist_aim_m < 2600.0 && est.ias_kt < 98.0) {
                desired_flaps = std::max(desired_flaps, 10);
                flaps_energy_mgmt_used = true;
            } else if (h_agl_ft <= 180.0 && h_excess_ft >= 20.0 && est.ias_kt < 79.0) {
                desired_flaps = std::max(desired_flaps, 30);
                flaps_energy_mgmt_used = true;
            }
            // NOLINTEND(bugprone-branch-clone)
        } else {
            desired_flaps = 0;
        }
        if (est.airframe_icing_suspected && desired_flaps > 10) {
            desired_flaps = 10;
        }
        if (est.ias_kt > 82.0 && desired_flaps > 10) {
            desired_flaps = 10;
        }
        ctrl.bus.flaps_detent_deg = static_cast<std::uint8_t>(desired_flaps);
    }

    const bool slip_ok =
        (subphase_ == DeadStickSubphase::FINAL_GLIDE) &&
        (ctrl.bus.flaps_detent_deg >= 20) &&
        (h_excess_ft >= 85.0) &&
        (h_agl_ft >= 200.0) &&
        (dist_aim_m <= 2400.0) &&
        (std::abs(cross_m) <= 130.0) &&
        (hdg_align_err <= 22.0);
    if (slip_active_) {
        if (h_agl_ft <= 180.0 || h_excess_ft <= 35.0 || std::abs(cross_m) > 150.0) {
            slip_active_ = false;
        }
    } else if (slip_ok) {
        slip_active_ = true;
        forward_slip_used = true;
    }

    double base_ias = BEST_GLIDE_KIAS;
    if (ctrl.bus.flaps_detent_deg >= 20) {
        base_ias = FINAL_FLAP_GLIDE_KIAS;
    }
    double target_ias = base_ias * w_scale + (est.airframe_icing_suspected ? spec::ICING_GLIDE_IAS_PENALTY_KT : 0.0);
    if (slip_active_) {
        target_ias = 63.0 * w_scale;
    }
    if (est.flaps_deg > 12.0) {
        target_ias = std::min(target_ias, 74.0);
    }
    (void)tecs_.step(
        est,
        ctrl,
        dt,
        TecsTargets{
            target_ias,
            std::nullopt,
            std::nullopt,
            TecsLimits{-2500.0, 1500.0, -9.5, 6.0, 0.0, 1.0},
            EngineCondition::ENGINE_OUT,
            TecsPriority::SPEED_PRIORITY,
            GFC_VERT_NONE});

    if (subphase_ == DeadStickSubphase::HIGH_KEY_ORBIT) {
        if (cross_m <= -280.0) {
            sturn_side_ = 1.0;
        } else if (cross_m >= 280.0) {
            sturn_side_ = -1.0;
        }
        const double sturn_hdg = chart::wrap_360(target.heading_true_deg + sturn_side_ * 52.0);
        (void)lateral_.track_heading(
            est, ctrl, dt, sturn_hdg, HeadingReference::GROUND_TRACK, max_bank);
    } else if (slip_active_) {
        const double cross_corr = std::max(-14.0, std::min(14.0, -0.09 * cross_m));
        const double trk_err = chart::heading_diff_deg(
            chart::wrap_360(target.heading_true_deg + cross_corr), est.track_true_deg);
        const double rud_cmd = std::max(0.16, std::min(0.42, 0.30 + 0.008 * trk_err));
        const double ail_cmd =
            std::max(-0.14, std::min(0.14, -0.04 + 0.012 * trk_err - 0.020 * est.yaw_rate_dps));
        ctrl.bus.aileron = static_cast<float>(ail_cmd);
        ctrl.bus.rudder = static_cast<float>(rud_cmd);
        ctrl.guidance.direct_surface_override = 1;
    } else if (subphase_ == DeadStickSubphase::FINAL_GLIDE &&
               (is_efato || h_agl_ft <= 220.0 || along_m < target.length_ft * chart::M_PER_FT * 0.85)) {
        auto [ue, un] = chart::heading_to_unit_en(target.heading_true_deg);
        auto [e_ac, n_ac] = chart::latlon_to_enu_m(
            chart::LatLon{ac_lat, ac_lon}, chart::LatLonRef{chart::LatLon{target.lat_deg, target.lon_deg}});
        const double rwy_len_m = std::max(600.0, target.length_ft * chart::M_PER_FT);
        const double e1 = -3000.0 * ue;
        const double n1 = -3000.0 * un;
        const double e2 = rwy_len_m * ue;
        const double n2 = rwy_len_m * un;
        if (is_efato && (along_m >= aim_along_m - 40.0 || h_agl_ft <= 120.0)) {
            (void)lateral_.track_heading(
                est, ctrl, dt, target.heading_true_deg, HeadingReference::GROUND_TRACK, 10.0);
        } else if (is_efato && std::abs(cross_m) < 90.0) {
            auto [aim_lat, aim_lon] = chart::enu_to_latlon(
                chart::EnuCoord{aim_along_m * ue, aim_along_m * un},
                chart::LatLonRef{chart::LatLon{target.lat_deg, target.lon_deg}});
            const double brg =
                (dist_aim_m > 30.0)
                    ? chart::bearing_deg(chart::GeoSegment2D{
                          chart::LatLon{ac_lat, ac_lon}, chart::LatLon{aim_lat, aim_lon}})
                    : target.heading_true_deg;
            (void)lateral_.track_heading(
                est, ctrl, dt, brg, HeadingReference::GROUND_TRACK, max_bank);
        } else {
            auto proj = chart::project_onto_segment_m(
                chart::EnuCoord{e_ac, n_ac}, chart::EnuSegment{{e1, n1}, {e2, n2}});
            const double la_m = std::max(140.0, std::min(320.0, 1.45 * std::abs(proj.cross_m) + 140.0));
            const double la_e = e1 + (proj.along_m + la_m) * ue;
            const double la_n = n1 + (proj.along_m + la_m) * un;
            const double brg_la = chart::wrap_360(std::atan2(la_e - e_ac, la_n - n_ac) * chart::RAD_TO_DEG);
            (void)lateral_.track_heading(
                est, ctrl, dt, brg_la, HeadingReference::GROUND_TRACK, max_bank);
        }
    } else {
        auto [ue, un] = chart::heading_to_unit_en(target.heading_true_deg);
        double brg_tgt = 0.0;
        if (h_excess_ft > 280.0 && dist_aim_m > 1600.0) {
            auto [ip_lat, ip_lon] = chart::enu_to_latlon(
                chart::EnuCoord{-1350.0 * ue, -1350.0 * un},
                chart::LatLonRef{chart::LatLon{target.lat_deg, target.lon_deg}});
            brg_tgt = chart::bearing_deg(chart::GeoSegment2D{
                chart::LatLon{ac_lat, ac_lon}, chart::LatLon{ip_lat, ip_lon}});
        } else {
            brg_tgt = chart::bearing_deg(chart::GeoSegment2D{
                chart::LatLon{ac_lat, ac_lon}, chart::LatLon{target.lat_deg, target.lon_deg}});
        }
        (void)lateral_.track_heading(
            est, ctrl, dt, brg_tgt, HeadingReference::GROUND_TRACK, max_bank);
    }

    return DeadStickStatus{
        subphase_,
        target.site_id,
        dist_aim_m,
        h_agl_ft,
        h_excess_ft,
        static_cast<int>(ctrl.bus.flaps_detent_deg),
        slip_active_,
        false,
        false,
    };
}

DeadStickStatus DeadStickGlideController::step_flare(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const chart::GlideCandidate& target,
    double dist_aim_m,
    double h_agl_ft,
    double h_excess_ft) {
    ctrl.bus.throttle = 0.0f;
    ctrl.bus.left_brake = 0.0f;
    ctrl.bus.right_brake = 0.0f;
    ctrl.bus.parking_brake = 0;

    const double t_k = std::max(220.0, est.oat_c + 273.15);
    const double p_ratio = std::pow(std::max(0.1, 1.0 - 6.8756e-6 * std::max(0.0, est.alt_msl_ft)), 5.2559);
    const double sigma = std::max(0.45, std::min(1.20, p_ratio * (288.15 / t_k)));
    const double da_scale = std::max(1.0, 1.0 / std::sqrt(sigma));

    const double progress = std::max(0.0, std::min(1.0, 1.0 - h_agl_ft / flare_entry_h_ft_));
    const double vs_meas_fpm = est.radar_alt_valid ? est.flare_vs_fpm : est.vsi_fpm;
    const double raw_vs_dot = std::max(-3000.0, std::min(3000.0, (vs_meas_fpm - flare_prev_vs_fpm_) / dt));
    flare_prev_vs_fpm_ = vs_meas_fpm;
    flare_vs_dot_fpm_s_ += std::min(1.0, dt / 0.14) * (raw_vs_dot - flare_vs_dot_fpm_s_);
    const double vs_pred_fpm = vs_meas_fpm + 0.52 * flare_vs_dot_fpm_s_;

    const double base_vs = (da_scale > 1.08) ? -45.0 : -75.0;
    const double vs_target_fpm =
        base_vs + (flare_entry_vs_fpm_ - base_vs) * std::pow(1.0 - progress, 1.30);
    const double vs_err_fpm = vs_target_fpm - vs_pred_fpm;

    double ele_p = 0.0;
    if (vs_err_fpm > 0.0) {
        const double max_int = (da_scale > 1.08) ? 0.36 : 0.28;
        flare_ele_int_ = std::max(0.0, std::min(max_int, flare_ele_int_ + 0.00024 * vs_err_fpm * dt));
        ele_p = 0.00040 * vs_err_fpm;
    } else {
        flare_ele_int_ = std::max(0.0, flare_ele_int_ + 0.00028 * vs_err_fpm * dt);
        ele_p = 0.00038 * vs_err_fpm;
    }
    const double ele_ff = 0.05 + (0.22 + (da_scale > 1.08 ? 0.07 : 0.0)) * std::pow(progress, 1.15);
    const double ele_cmd = ele_ff + ele_p + flare_ele_int_;

    const double da_ele_boost = (da_scale > 1.08) ? 0.28 : 0.03;
    double ele_cap = (0.16 + da_ele_boost) + (0.14 + 0.5 * da_ele_boost) * progress;
    if (vs_pred_fpm > 35.0 && h_agl_ft > 6.5) {
        ele_cap = std::min(ele_cap, (da_scale > 1.08) ? -0.04 : 0.08);
    } else if (vs_pred_fpm > -150.0) {
        ele_cap = std::min(ele_cap, (da_scale > 1.08) ? 0.26 : 0.22);
    }
    if (est.stall_warning) {
        ele_cap = std::min(ele_cap, 0.24);
    }
    if (wow_s_ > 0.0) {
        ele_cap = std::min(ele_cap, 0.0);
    }
    const double ele_floor = (da_scale > 1.08 && vs_pred_fpm > 140.0 && h_agl_ft > 7.5) ? -0.10 : 0.0;
    const double ele_target = std::max(ele_floor, std::min(ele_cap, ele_cmd));
    const double ele_up_rate = (da_scale > 1.08) ? 0.75 : 0.48;
    const double ele_down_rate = (wow_s_ > 0.0) ? 0.90 : 0.50;
    const double ele_limited = std::max(
        flare_ele_prev_ - ele_down_rate * dt,
        std::min(flare_ele_prev_ + ele_up_rate * dt, ele_target));
    flare_ele_prev_ = ele_limited;
    ctrl.bus.elevator = static_cast<float>(ele_limited);
    ctrl.bus.elevator_trim = std::clamp(ctrl.bus.elevator_trim, -0.35f, 0.45f);

    double flare_hdg_target = target.heading_true_deg;
    if (target.site_type == chart::EmergencySiteType::RUNWAY && est.valid_position && !est.partial_panel_active) {
        const auto lf = site_local_frame(est.lat_deg, est.lon_deg, target);
        if (std::abs(lf.cross_m) < 40.0) {
            flare_hdg_target = chart::wrap_360(
                target.heading_true_deg + std::max(-5.0, std::min(5.0, -0.14 * lf.cross_m)));
        }
    }
    const double hdg_err = chart::heading_diff_deg(flare_hdg_target, est.heading_true_deg);
    const double rud_cmd = std::max(-0.30, std::min(0.30, 0.04 * hdg_err - 0.055 * est.yaw_rate_dps));
    if (est.turn_coord_powered || !est.partial_panel_active) {
        (void)lateral_.apply_bank_and_yaw(est, ctrl, dt, 0.0, 4.0, rud_cmd);
    } else {
        ctrl.bus.aileron = 0.0f;
        ctrl.bus.rudder = static_cast<float>(rud_cmd);
    }
    ctrl.guidance.direct_surface_override = 1;

    return DeadStickStatus{
        DeadStickSubphase::FLARE,
        target.site_id,
        dist_aim_m,
        h_agl_ft,
        h_excess_ft,
        static_cast<int>(ctrl.bus.flaps_detent_deg),
        false,
        false,
        false,
    };
}

DeadStickStatus DeadStickGlideController::step_rollout(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const chart::GlideCandidate& target,
    double dist_aim_m,
    double h_agl_ft,
    double h_excess_ft) {
    (void)h_agl_ft;
    (void)h_excess_ft;
    rollout_s_ += dt;
    ctrl.bus.throttle = 0.0f;
    if (!est.weight_on_wheels) {
        const double vs_chk = est.radar_alt_valid ? est.flare_vs_fpm : est.vsi_fpm;
        if (vs_chk > -60.0 || est.pitch_deg > 11.5) {
            ctrl.bus.elevator = (est.pitch_deg > 4.0) ? -0.06f : 0.0f;
        } else if (vs_chk < -200.0) {
            ctrl.bus.elevator = static_cast<float>(std::max(0.0, std::min(0.55, -0.00085 * vs_chk)));
        } else {
            ctrl.bus.elevator = 0.12f;
        }
    } else if (rollout_s_ < 3.5 && est.pitch_deg < 6.0) {
        ctrl.bus.elevator = 0.08f;
    } else {
        ctrl.bus.elevator = 0.0f;
    }
    if (est.weight_on_wheels) {
        ctrl.bus.elevator_trim = 0.0f;
    } else {
        ctrl.bus.elevator_trim = std::clamp(ctrl.bus.elevator_trim, -0.35f, 0.45f);
    }
    ctrl.bus.aileron = 0.0f;

    double ct_corr_deg = 0.0;
    if (target.site_type == chart::EmergencySiteType::RUNWAY && est.valid_position) {
        const auto lf = site_local_frame(est.lat_deg, est.lon_deg, target);
        const double v_mps = std::max(4.0, est.groundspeed_mps);
        ct_corr_deg = std::max(-14.0, std::min(14.0, std::atan2(0.55 * lf.cross_m, v_mps + 4.0) * chart::RAD_TO_DEG));
    }
    const double hdg_err =
        chart::heading_diff_deg(target.heading_true_deg, est.heading_true_deg) - ct_corr_deg;
    ctrl.bus.rudder = static_cast<float>(
        std::max(-0.65, std::min(0.65, 0.065 * hdg_err - 0.035 * est.yaw_rate_dps)));

    const bool spd_low =
        (est.valid_position && est.groundspeed_kt <= 1.2) ||
        ((!est.valid_position) && est.raw_pitot_ias_kt <= 8.0 && rollout_s_ >= 7.0) ||
        (rollout_s_ >= 14.0);
    if (spd_low && rollout_s_ >= 1.5) {
        ctrl.bus.left_brake = 0.0f;
        ctrl.bus.right_brake = 0.0f;
        ctrl.bus.parking_brake = 1;
        subphase_ = DeadStickSubphase::STOPPED;
    } else {
        ctrl.bus.parking_brake = 0;
        double brk = 0.75;
        if (surface_contamination != chart::SurfaceContamination::DRY) {
            if (est.weight_on_wheels && est.groundspeed_kt > 12.0) {
                ctrl.bus.elevator = std::max(ctrl.bus.elevator, 0.42f);
            }
            const auto fp = chart::resolve_surface_friction(
                chart::SurfaceType::ASPHALT, surface_contamination, est.groundspeed_kt);
            const double mu_scale = std::clamp(fp.static_friction / 0.80, 0.12, 1.0);
            brk = ((est.groundspeed_kt > 28.0) ? 0.45 : 0.62) * std::max(0.32, mu_scale);
        }
        ctrl.bus.left_brake = static_cast<float>(brk);
        ctrl.bus.right_brake = static_cast<float>(brk);
    }
    ctrl.guidance.direct_surface_override = 1;

    return DeadStickStatus{
        subphase_,
        target.site_id,
        dist_aim_m,
        0.0,
        0.0,
        static_cast<int>(ctrl.bus.flaps_detent_deg),
        false,
        true,
        subphase_ == DeadStickSubphase::STOPPED,
    };
}

}  // namespace leftseat::pilot::control
