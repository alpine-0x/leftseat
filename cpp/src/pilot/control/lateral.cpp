#include "leftseat/pilot/control/lateral.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

void L1LateralController::reset() noexcept {
    roll_int_ = 0.0;
    yaw_int_ = 0.0;
}

std::pair<double, double> L1LateralController::apply_bank_and_yaw(
    const EstimatedState& est,
    PilotControlState& actuators,
    double dt,
    double bank_cmd_deg,
    double max_bank_deg,
    std::optional<double> rudder_override,
    GfcLateralMode_t lat_mode_hint) {
    dt = std::max(1e-4, dt);
    double omega_cmd_dps = 0.0;
    double ail_cmd = 0.0;

    if (est.partial_panel_active && !est.weight_on_wheels) {
        const double eff_max_bank = std::min(max_bank_deg, 15.0);
        const double phi_cmd = std::clamp(bank_cmd_deg, -eff_max_bank, eff_max_bank);
        const double v_mps = std::max({24.0, est.ias_mps, est.groundspeed_mps});
        omega_cmd_dps = std::clamp(
            (chart::G_MPS2 * std::tan(phi_cmd * chart::DEG_TO_RAD) / v_mps) * chart::RAD_TO_DEG,
            -3.2,
            3.2);
        const double omega_meas_dps =
            (chart::G_MPS2 * std::tan(est.roll_deg * chart::DEG_TO_RAD) / v_mps) * chart::RAD_TO_DEG;
        const double omega_err = omega_cmd_dps - omega_meas_dps;
        if (std::abs(omega_err) < 3.5) {
            roll_int_ = std::clamp(roll_int_ + 0.010 * omega_err * dt, -0.12, 0.12);
        }
        ail_cmd = std::clamp(0.022 * omega_err + roll_int_, -0.22, 0.22);
    } else {
        const double phi_cmd = std::clamp(bank_cmd_deg, -max_bank_deg, max_bank_deg);
        const double roll_err = phi_cmd - est.roll_deg;
        if (std::abs(roll_err) < 12.0) {
            roll_int_ = std::clamp(roll_int_ + 0.004 * roll_err * dt, -0.18, 0.18);
        }
        ail_cmd = std::clamp(0.036 * roll_err - 0.011 * est.roll_rate_dps + roll_int_, -0.80, 0.80);
    }
    actuators.bus.aileron = static_cast<float>(ail_cmd);

    double rud_cmd = 0.0;
    if (rudder_override.has_value()) {
        rud_cmd = std::clamp(*rudder_override, -1.0, 1.0);
    } else if (est.partial_panel_active && !est.weight_on_wheels) {
        yaw_int_ = std::clamp(yaw_int_ + 0.12 * est.slip_ball_norm * dt, -0.22, 0.22);
        const double yd_term = 0.055 * (omega_cmd_dps - est.yaw_rate_dps);
        rud_cmd = std::clamp(0.25 * est.slip_ball_norm + yaw_int_ + yd_term + 0.18 * ail_cmd, -0.65, 0.65);
    } else {
        yaw_int_ = std::clamp(yaw_int_ + 0.25 * est.slip_ball_norm * dt, -0.22, 0.22);
        rud_cmd = std::clamp(0.55 * est.slip_ball_norm + yaw_int_ + 0.12 * ail_cmd, -0.75, 0.75);
    }
    actuators.bus.rudder = static_cast<float>(rud_cmd);

    // Populate GFC-500 outer-loop lateral guidance
    auto& g = actuators.guidance;
    g.ap_engaged = 1u;
    g.max_bank_deg = static_cast<float>(max_bank_deg);
    g.partial_panel = est.partial_panel_active ? 1u : 0u;
    if (lat_mode_hint == GFC_LAT_ROL) {
        g.lat_mode = static_cast<uint8_t>(GFC_LAT_ROL);
        g.target_bank_deg = static_cast<float>(bank_cmd_deg);
        g.has_track_line = 0u;
    }
    if (rudder_override.has_value()) {
        g.has_rudder_override = 1u;
        g.direct_rudder_override = static_cast<float>(*rudder_override);
    } else {
        g.has_rudder_override = 0u;
        g.direct_rudder_override = 0.0f;
    }
    g.direct_surface_override =
        (est.pitot_blocked || est.static_port_blocked || est.partial_panel_active) ? 1u : 0u;

    return {ail_cmd, rud_cmd};
}

LateralOutput L1LateralController::track_heading(
    const EstimatedState& est,
    PilotControlState& actuators,
    double dt,
    double target_heading_true_deg,
    HeadingReference ref_mode,
    double max_bank_deg,
    GfcLateralMode_t lat_mode_hint) {
    const bool use_track = (ref_mode == HeadingReference::GROUND_TRACK);
    const double ref = (use_track && est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
    const double err_deg = chart::heading_diff_deg(target_heading_true_deg, ref);
    const double bank_cmd = std::clamp(1.35 * err_deg, -max_bank_deg, max_bank_deg);

    auto& g = actuators.guidance;
    g.lat_mode = static_cast<uint8_t>(lat_mode_hint);
    g.target_hdg_deg = static_cast<float>(target_heading_true_deg);
    g.target_bank_deg = static_cast<float>(bank_cmd);
    g.use_track = use_track ? 1u : 0u;
    g.has_track_line = 0u;
    g.max_bank_deg = static_cast<float>(max_bank_deg);

    const auto [ail, rud] = apply_bank_and_yaw(
        est, actuators, dt, bank_cmd, max_bank_deg, std::nullopt, lat_mode_hint);
    return LateralOutput{bank_cmd, ail, rud, 0.0, 0.0, err_deg};
}

LateralOutput L1LateralController::track_line(
    const EstimatedState& est,
    PilotControlState& actuators,
    double dt,
    const chart::EnuSegment& seg,
    const L1TrackParams& params) {
    const double e1 = seg.start.east_m;
    const double n1 = seg.start.north_m;
    const double l1_period_s = params.l1_period_s;
    const double l1_damping = params.l1_damping;
    const double min_l1_m = params.min_l1_m;
    const double max_bank_deg = params.max_bank_deg;
    const GfcLateralMode_t lat_mode_hint = params.lat_mode_hint;
    const auto proj = chart::project_onto_segment_m(chart::EnuCoord{est.east_m, est.north_m}, seg);
    const double along_m = proj.along_m;
    const double cross_m = proj.cross_m;
    const double seg_hdg = proj.seg_heading_deg;

    const double vg = std::max(18.0, est.groundspeed_mps);
    const double l1_dist = std::max(min_l1_m, (1.0 / chart::PI) * l1_damping * l1_period_s * vg);

    double la_ahead = 0.0;
    if (std::abs(cross_m) < 0.72 * l1_dist) {
        la_ahead = std::sqrt(std::max(0.0, l1_dist * l1_dist - cross_m * cross_m));
    } else {
        la_ahead = std::max(0.85 * std::abs(cross_m), 0.70 * l1_dist);
    }

    const auto u = chart::heading_to_unit_en(seg_hdg);
    const double la_e = e1 + (along_m + la_ahead) * u.east_m;
    const double la_n = n1 + (along_m + la_ahead) * u.north_m;

    const double de = la_e - est.east_m;
    const double dn = la_n - est.north_m;
    const double dist_la = std::max(1.0, std::hypot(de, dn));
    const double bearing_la = chart::wrap_360(std::atan2(de, dn) * chart::RAD_TO_DEG);

    const double ref_trk = (est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
    const double eta_deg = chart::heading_diff_deg(bearing_la, ref_trk);
    const double eta_rad = std::clamp(eta_deg * chart::DEG_TO_RAD, -chart::PI * 0.45, chart::PI * 0.45);

    const double eff_l1 = std::max(l1_dist, dist_la);
    const double a_lat = 2.0 * (vg * vg / eff_l1) * std::sin(eta_rad);
    const double bank_cmd = std::clamp(std::atan2(a_lat, chart::G_MPS2) * chart::RAD_TO_DEG, -max_bank_deg, max_bank_deg);

    auto& g = actuators.guidance;
    g.lat_mode = static_cast<uint8_t>(lat_mode_hint);
    g.target_hdg_deg = static_cast<float>(bearing_la);
    g.target_bank_deg = static_cast<float>(bank_cmd);
    g.has_track_line = 1u;
    g.track_line_cross_m = static_cast<float>(cross_m);
    g.track_line_eta_deg = static_cast<float>(eta_deg);
    g.max_bank_deg = static_cast<float>(max_bank_deg);

    const auto [ail, rud] = apply_bank_and_yaw(
        est, actuators, dt, bank_cmd, max_bank_deg, std::nullopt, lat_mode_hint);
    return LateralOutput{bank_cmd, ail, rud, cross_m, along_m, eta_deg};
}

}  // namespace leftseat::pilot::control
