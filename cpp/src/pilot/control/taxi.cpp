#include "leftseat/pilot/control/taxi.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace leftseat::pilot::control {

std::pair<double, double> compute_poh_crosswind_taxi_controls(
    double heading_true_deg,
    double wind_from_true_deg,
    double wind_speed_kt) noexcept {
    if (wind_speed_kt < 1.5) {
        return {0.0, 0.0};
    }
    const double scale = std::clamp(wind_speed_kt / 15.0, 0.0, 1.0);
    const double rel_deg = chart::heading_diff_deg(wind_from_true_deg, heading_true_deg);
    const double rel_rad = rel_deg * chart::DEG_TO_RAD;

    double aileron = 0.0;
    double elevator = 0.0;
    if (std::abs(rel_deg) <= 95.0) {
        aileron = scale * std::sin(rel_rad);
        elevator = 0.0;
    } else {
        aileron = -scale * std::sin(rel_rad);
        const double tailwind_frac = std::max(0.0, -std::cos(rel_rad));
        elevator = -0.35 * scale * tailwind_frac;
    }
    return {std::clamp(aileron, -1.0, 1.0), std::clamp(elevator, -1.0, 1.0)};
}

StanleyTaxiController::StanleyTaxiController(
    const chart::Airport& airport,
    std::vector<chart::AirportNode> route,
    std::optional<double> stop_before_m,
    double straight_speed_kt,
    double turn_speed_kt,
    TaxiStopPolicy stop_policy,
    TaxiSurfaceClass surface_class,
    chart::SurfaceContamination surface_contamination)
    : airport_(&airport),
      route_(std::move(route)),
      straight_speed_kt_(std::min(10.0, straight_speed_kt)),
      turn_speed_kt_(std::min(4.0, turn_speed_kt)),
      stop_at_end_(stop_policy == TaxiStopPolicy::STOP_AT_END),
      soft_surface_(surface_class == TaxiSurfaceClass::SOFT_UNPAVED),
      surface_contamination_(surface_contamination) {
    if (route_.size() < 2) {
        throw std::invalid_argument("Taxi route must contain at least 2 nodes");
    }
    if (stop_before_m.has_value()) {
        stop_before_m_ = std::max(0.0, *stop_before_m);
    } else if (route_.back().node_type == chart::NodeType::HOLD_SHORT) {
        stop_before_m_ = HOLD_SHORT_STANDOFF_M;
    } else {
        stop_before_m_ = 0.0;
    }

    pts_.reserve(route_.size());
    for (const auto& n : route_) {
        if (airport_->nodes.count(n.id) > 0) {
            pts_.push_back(airport_->node_enu(n.id));
        } else {
            pts_.push_back(airport_->latlon_to_enu(chart::LatLon{n.lat_deg, n.lon_deg}));
        }
    }
    seg_lens_.reserve(pts_.size() - 1);
    seg_hdgs_.reserve(pts_.size() - 1);
    for (std::size_t i = 0; i + 1 < pts_.size(); ++i) {
        const auto proj = chart::project_onto_segment_m(
            pts_[i], chart::EnuSegment{pts_[i], pts_[i + 1]});
        seg_lens_.push_back(proj.seg_len_m);
        seg_hdgs_.push_back(proj.seg_heading_deg);
    }
    corner_deg_.assign(pts_.size(), 0.0);
    for (std::size_t i = 1; i + 1 < pts_.size(); ++i) {
        corner_deg_[i] = std::abs(chart::heading_diff_deg(seg_hdgs_[i], seg_hdgs_[i - 1]));
    }
}

void StanleyTaxiController::reset() noexcept {
    seg_idx_ = 0;
    speed_int_ = 0.0;
    stopped_since_.reset();
    started_ = false;
    prev_rudder_ = 0.0;
    prev_lbrk_ = 0.0;
    prev_rbrk_ = 0.0;
}

double StanleyTaxiController::slew(double prev, double target, double max_rate, double dt) noexcept {
    const double max_delta = max_rate * dt;
    if (target > prev + max_delta) return prev + max_delta;
    if (target < prev - max_delta) return prev - max_delta;
    return target;
}

double StanleyTaxiController::remaining_path_distance_m(int seg_idx, double along_m) const noexcept {
    double rem = std::max(0.0, seg_lens_[static_cast<std::size_t>(seg_idx)] - along_m);
    for (std::size_t j = static_cast<std::size_t>(seg_idx) + 1; j < seg_lens_.size(); ++j) {
        rem += seg_lens_[j];
    }
    return std::max(0.0, rem - stop_before_m_);
}

std::pair<double, double> StanleyTaxiController::distance_to_next_turn_m(
    int seg_idx, double along_m) const noexcept {
    double dist = std::max(0.0, seg_lens_[static_cast<std::size_t>(seg_idx)] - along_m);
    double best_dist = 999.0;
    double max_angle = 0.0;
    for (std::size_t wp_idx = static_cast<std::size_t>(seg_idx) + 1; wp_idx + 1 < pts_.size(); ++wp_idx) {
        const double ang = corner_deg_[wp_idx];
        if (ang >= 12.0 && dist < 55.0) {
            if (ang > max_angle) {
                max_angle = ang;
                best_dist = dist;
            }
        }
        dist += seg_lens_[wp_idx];
        if (dist >= 55.0) {
            break;
        }
    }
    return {best_dist, max_angle};
}

TaxiStatus StanleyTaxiController::step(
    const EstimatedState& est,
    PilotControlState& actuators,
    double dt,
    std::optional<double> traffic_speed_cap_kt) {
    dt = std::max(1e-4, dt);
    actuators.guidance.direct_surface_override = 1u;
    actuators.guidance.ap_engaged = 0u;
    actuators.guidance.lat_mode = static_cast<uint8_t>(GFC_LAT_NONE);
    actuators.guidance.vert_mode = static_cast<uint8_t>(GFC_VERT_NONE);

    if (!started_) {
        started_ = true;
        prev_rudder_ = actuators.bus.rudder;
        prev_lbrk_ = actuators.bus.parking_brake ? 0.0 : actuators.bus.left_brake;
        prev_rbrk_ = actuators.bus.parking_brake ? 0.0 : actuators.bus.right_brake;
    }

    while (seg_idx_ < static_cast<int>(seg_lens_.size()) - 1) {
        const auto& p1 = pts_[static_cast<std::size_t>(seg_idx_)];
        const auto& p2 = pts_[static_cast<std::size_t>(seg_idx_) + 1];
        const auto proj = chart::project_onto_segment_m(
            chart::EnuCoord{est.east_m, est.north_m}, chart::EnuSegment{p1, p2});
        const double lead = (corner_deg_[static_cast<std::size_t>(seg_idx_) + 1] >= 12.0) ? 2.0 : 0.5;
        if (proj.along_m >= std::max(0.0, proj.seg_len_m - lead)) {
            ++seg_idx_;
        } else {
            break;
        }
    }

    const auto& p1 = pts_[static_cast<std::size_t>(seg_idx_)];
    const auto& p2 = pts_[static_cast<std::size_t>(seg_idx_) + 1];
    const auto proj = chart::project_onto_segment_m(
        chart::EnuCoord{est.east_m, est.north_m}, chart::EnuSegment{p1, p2});

    const double rem_m = remaining_path_distance_m(seg_idx_, proj.along_m);
    const double hdg_err_deg = chart::heading_diff_deg(proj.seg_heading_deg, est.heading_true_deg);

    const chart::SurfaceType cur_surf =
        est.valid_position
            ? airport_->surface_at(chart::LatLon{est.lat_deg, est.lon_deg})
            : chart::SurfaceType::ASPHALT;
    const auto surf_prof =
        chart::resolve_surface_friction(cur_surf, surface_contamination_, est.groundspeed_kt);
    const double mu_eff = std::clamp(surf_prof.static_friction, 0.08, 0.85);
    const bool is_contaminated = (surface_contamination_ != chart::SurfaceContamination::DRY);
    const bool slush_or_snow_drag =
        (surface_contamination_ == chart::SurfaceContamination::SLUSH ||
         surface_contamination_ == chart::SurfaceContamination::DRY_SNOW ||
         surface_contamination_ == chart::SurfaceContamination::COMPACTED_SNOW);
    const bool on_soft_surface =
        soft_surface_ ||
        (cur_surf == chart::SurfaceType::TURF || cur_surf == chart::SurfaceType::GRASS ||
         cur_surf == chart::SurfaceType::GRAVEL || cur_surf == chart::SurfaceType::DIRT);
    const bool high_drag_surface = on_soft_surface || slush_or_snow_drag;
    const auto [ail_xw, ele_xw] = compute_poh_crosswind_taxi_controls(
        est.heading_true_deg, est.wind_from_true_deg, est.wind_speed_kt);
    actuators.bus.aileron = static_cast<float>(ail_xw);
    actuators.bus.elevator = static_cast<float>(on_soft_surface ? std::max(0.65, ele_xw) : ele_xw);
    actuators.bus.elevator_trim = 0.0f;
    actuators.bus.parking_brake = 0u;

    const double max_contam_brk =
        is_contaminated ? std::clamp(0.24 + 0.55 * (mu_eff / 0.80), 0.28, 0.72) : 1.0;

    if (stop_at_end_ && rem_m <= STOP_TOLERANCE_M) {
        actuators.bus.throttle = 0.0f;
        const double stop_brk =
            std::min(max_contam_brk, (est.groundspeed_kt > 1.2) ? 0.55 : 0.70);
        actuators.bus.left_brake = static_cast<float>(stop_brk);
        actuators.bus.right_brake = static_cast<float>(stop_brk);
        actuators.bus.elevator = static_cast<float>(std::max(0.08, static_cast<double>(actuators.bus.elevator)));
        actuators.bus.rudder = 0.0f;
        if (est.groundspeed_kt <= STOP_SPEED_KT) {
            if (!stopped_since_.has_value()) {
                stopped_since_ = est.sim_time_s;
            }
            if ((est.sim_time_s - *stopped_since_) >= 0.4) {
                actuators.bus.parking_brake = 1u;
                actuators.bus.left_brake = 0.0f;
                actuators.bus.right_brake = 0.0f;
                return TaxiStatus{true, rem_m, proj.cross_m, hdg_err_deg, 0.0, seg_idx_};
            }
        } else {
            stopped_since_.reset();
        }
        return TaxiStatus{false, rem_m, proj.cross_m, hdg_err_deg, 0.0, seg_idx_};
    }

    if ((!stop_at_end_) && rem_m <= 2.5) {
        return TaxiStatus{true, rem_m, proj.cross_m, hdg_err_deg, turn_speed_kt_, seg_idx_};
    }

    stopped_since_.reset();

    if (traffic_speed_cap_kt.has_value() && *traffic_speed_cap_kt <= 0.05) {
        actuators.bus.throttle = 0.0f;
        prev_rudder_ = slew(prev_rudder_, 0.0, 2.2, dt);
        actuators.bus.rudder = static_cast<float>(prev_rudder_);
        actuators.bus.elevator = static_cast<float>(std::max(0.10, static_cast<double>(actuators.bus.elevator)));
        if (est.groundspeed_kt <= STOP_SPEED_KT) {
            actuators.bus.parking_brake = 1u;
            actuators.bus.left_brake = 0.0f;
            actuators.bus.right_brake = 0.0f;
            prev_lbrk_ = 0.0;
            prev_rbrk_ = 0.0;
        } else {
            actuators.bus.parking_brake = 0u;
            const double brk = (est.groundspeed_kt > 1.5) ? 0.58 : 0.72;
            prev_lbrk_ = slew(prev_lbrk_, brk, 3.0, dt);
            prev_rbrk_ = slew(prev_rbrk_, brk, 3.0, dt);
            actuators.bus.left_brake = static_cast<float>(prev_lbrk_);
            actuators.bus.right_brake = static_cast<float>(prev_rbrk_);
        }
        return TaxiStatus{false, rem_m, proj.cross_m, hdg_err_deg, 0.0, seg_idx_};
    }

    double target_kt = straight_speed_kt_;
    double eff_turn_kt = turn_speed_kt_;
    if (is_contaminated) {
        if (mu_eff <= 0.20) {
            target_kt = std::min(target_kt, 4.4);
            eff_turn_kt = std::min(eff_turn_kt, 1.9);
        } else if (mu_eff <= 0.36) {
            target_kt = std::min(target_kt, 5.5);
            eff_turn_kt = std::min(eff_turn_kt, 2.2);
        } else if (mu_eff <= 0.50) {
            target_kt = std::min(target_kt, 6.3);
            eff_turn_kt = std::min(eff_turn_kt, 2.4);
        }
    }
    if (traffic_speed_cap_kt.has_value()) {
        target_kt = std::min(target_kt, std::max(0.0, *traffic_speed_cap_kt));
    }
    if (est.wind_speed_kt > 8.0) {
        target_kt = std::min(target_kt, 6.4);
    }

    const auto [turn_dist_m, turn_ang_deg] = distance_to_next_turn_m(seg_idx_, proj.along_m);
    if (turn_ang_deg >= 12.0) {
        if (turn_dist_m <= 28.0) {
            target_kt = std::min(target_kt, eff_turn_kt);
        } else if (turn_dist_m <= 48.0) {
            const double frac = (turn_dist_m - 28.0) / 20.0;
            target_kt = std::min(target_kt, eff_turn_kt + frac * (target_kt - eff_turn_kt));
        }
    }

    if (std::abs(hdg_err_deg) > 10.0 || std::abs(est.yaw_rate_dps) > 4.2 || std::abs(proj.cross_m) > 2.0) {
        target_kt = std::min(target_kt, eff_turn_kt);
    }

    const double stop_lookahead_m = is_contaminated ? 46.0 : 32.0;
    if (stop_at_end_ && rem_m < stop_lookahead_m) {
        const double decel_mps2 =
            is_contaminated ? std::max(0.18, 0.55 * (mu_eff / 0.80)) : 0.55;
        const double v_stop_kt =
            std::sqrt(2.0 * decel_mps2 * std::max(0.0, rem_m - 0.5)) / chart::KT_TO_MPS;
        target_kt = std::min(target_kt, std::max(is_contaminated ? 1.65 : 1.8, v_stop_kt));
    }

    const double v_mps = std::max(0.5, est.groundspeed_mps);
    const double ct_corr_deg = std::clamp(
        std::atan2(0.85 * proj.cross_m, v_mps + 2.4) * chart::RAD_TO_DEG, -35.0, 35.0);
    const double steer_deg = hdg_err_deg - ct_corr_deg;

    double rudder_target = (steer_deg / 24.0) - 0.026 * est.yaw_rate_dps;
    double max_rud = 0.85;
    if (est.groundspeed_kt < 0.8) {
        max_rud = 0.35 + 0.50 * (est.groundspeed_kt / 0.8);
    } else if (est.groundspeed_kt > 4.5) {
        const double hi_frac = std::min(1.0, (est.groundspeed_kt - 4.5) / 1.0);
        max_rud = 0.85 - 0.61 * hi_frac;
    }
    rudder_target = std::clamp(rudder_target, -max_rud, max_rud);
    prev_rudder_ = slew(prev_rudder_, rudder_target, 2.2, dt);
    actuators.bus.rudder = static_cast<float>(prev_rudder_);

    const double spd_err_kt = target_kt - est.groundspeed_kt;
    if (spd_err_kt > 0.0) {
        speed_int_ = std::clamp(speed_int_ + 0.045 * spd_err_kt * dt, -0.08, 0.40);
    } else {
        speed_int_ = std::max(-0.05, speed_int_ + std::max(-0.35, 0.16 * spd_err_kt) * dt);
    }

    const bool in_turn_or_curve =
        std::abs(est.yaw_rate_dps) > 4.2 ||
        std::abs(hdg_err_deg) > 10.5 ||
        (turn_ang_deg >= 12.0 && turn_dist_m <= 30.0);
    double sym_brake = 0.0;
    if (in_turn_or_curve && est.groundspeed_kt > 3.2) {
        actuators.bus.throttle = 0.0f;
        sym_brake = std::clamp((est.groundspeed_kt - 2.6) * 0.36, 0.30, 0.65);
    } else if (spd_err_kt >= -0.25) {
        const double soft_ff = high_drag_surface ? 0.18 : 0.0;
        double thr = 0.16 + soft_ff + 0.065 * spd_err_kt + speed_int_;
        if (est.groundspeed_kt < 0.8 && target_kt > 1.0) {
            const double breakaway_min = high_drag_surface ? 0.52 : 0.36;
            thr = std::max(thr, breakaway_min + std::max(0.0, speed_int_ * 0.7));
            actuators.bus.throttle = static_cast<float>(std::clamp(thr, 0.0, high_drag_surface ? 0.72 : 0.58));
        } else {
            actuators.bus.throttle = static_cast<float>(std::clamp(thr, 0.0, high_drag_surface ? 0.66 : 0.52));
        }
        sym_brake = 0.0;
    } else {
        actuators.bus.throttle = 0.0f;
        sym_brake = std::clamp((-spd_err_kt - 0.15) * 0.28, 0.0, 0.58);
    }

    if (sym_brake > 0.12) {
        actuators.bus.elevator = static_cast<float>(std::max(0.10, static_cast<double>(actuators.bus.elevator)));
    }

    double left_brk = std::min(max_contam_brk, sym_brake);
    double right_brk = std::min(max_contam_brk, sym_brake);
    if (std::abs(steer_deg) > 26.0 && est.groundspeed_kt > 1.8 && est.groundspeed_kt < 3.8 && sym_brake < 0.20) {
        const double diff_mag = std::min(0.32, (std::abs(steer_deg) - 26.0) / 70.0);
        if (steer_deg > 0.0) {
            right_brk = std::max(right_brk, diff_mag);
        } else {
            left_brk = std::max(left_brk, diff_mag);
        }
        if (est.groundspeed_kt < 2.8) {
            actuators.bus.throttle = static_cast<float>(
                std::min(0.40, std::max(static_cast<double>(actuators.bus.throttle), 0.24)));
        }
    }

    prev_lbrk_ = slew(prev_lbrk_, std::clamp(left_brk, 0.0, 1.0), 3.0, dt);
    prev_rbrk_ = slew(prev_rbrk_, std::clamp(right_brk, 0.0, 1.0), 3.0, dt);
    actuators.bus.left_brake = static_cast<float>(prev_lbrk_);
    actuators.bus.right_brake = static_cast<float>(prev_rbrk_);

    return TaxiStatus{false, rem_m, proj.cross_m, hdg_err_deg, target_kt, seg_idx_};
}

}  // namespace leftseat::pilot::control
