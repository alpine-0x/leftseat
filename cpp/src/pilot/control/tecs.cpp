#include "leftseat/pilot/control/tecs.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

double stall_speed_kias(double flaps_deg) noexcept {
    const double f = std::clamp(flaps_deg, 0.0, 30.0);
    return 47.0 - 7.0 * (f / 30.0);
}

void TECSController::reset(
    double initial_throttle,
    double initial_pitch_deg,
    double initial_trim) noexcept {
    thr_int_ = std::clamp(initial_throttle, 0.0, 1.0);
    pitch_int_deg_ = std::clamp(initial_pitch_deg, -8.0, 12.0);
    ele_trim_ = std::clamp(initial_trim, -0.5, 0.5);
    ele_int_ = 0.0;
    initialized_ = true;
}

TECSOutput TECSController::step(
    const EstimatedState& est,
    PilotControlState& actuators,
    double dt,
    const TecsTargets& targets) {
    const double target_ias_kt = targets.target_ias_kt;
    const std::optional<double>& target_alt_ft = targets.target_alt_ft;
    const std::optional<double>& target_vs_fpm = targets.target_vs_fpm;
    const double min_vs_fpm = targets.limits.min_vs_fpm;
    const double max_vs_fpm = targets.limits.max_vs_fpm;
    const double min_pitch_deg = targets.limits.min_pitch_deg;
    const double max_pitch_deg = targets.limits.max_pitch_deg;
    const double min_throttle = targets.limits.min_throttle;
    const double max_throttle = targets.limits.max_throttle;
    const bool engine_out = (targets.engine_condition == EngineCondition::ENGINE_OUT);
    const bool speed_priority = (targets.priority == TecsPriority::SPEED_PRIORITY);
    const GfcVerticalMode_t vert_mode_hint = targets.vert_mode_hint;

    dt = std::max(1e-4, dt);
    if (!initialized_) {
        reset(std::max(0.25, static_cast<double>(actuators.bus.throttle)),
              est.pitch_deg,
              static_cast<double>(actuators.bus.elevator_trim));
    }

    auto& g = actuators.guidance;
    const bool direct_ovr =
        est.pitot_blocked || est.static_port_blocked || est.partial_panel_active;
    g.direct_surface_override = direct_ovr ? 1u : 0u;
    if (!direct_ovr) {
        thr_int_ = std::clamp(static_cast<double>(actuators.bus.throttle), min_throttle, max_throttle);
        pitch_int_deg_ = std::clamp(est.pitch_deg, min_pitch_deg, max_pitch_deg);
        ele_trim_ = std::clamp(static_cast<double>(actuators.bus.elevator_trim), -0.55, 0.55);
        ele_int_ = 0.0;
    }

    // 1. Hard low-speed / stall envelope protection
    const double w_scale = std::max(1.0, est.weight_scale_factor);
    const double ice_margin_kt = est.airframe_icing_suspected ? 8.0 : 0.0;
    const double v_min_kt = 1.25 * stall_speed_kias(est.flaps_deg) * w_scale + ice_margin_kt;
    double v_cmd_kt = std::max(v_min_kt, target_ias_kt);

    if (est.flaps_deg > 12.0) {
        v_cmd_kt = std::min(v_cmd_kt, 80.0);
    } else if (est.flaps_deg > 2.0) {
        v_cmd_kt = std::min(v_cmd_kt, 104.0);
    } else {
        v_cmd_kt = std::min(v_cmd_kt, 145.0);
    }

    const double v_meas_mps = std::max(18.0, est.ias_mps);
    const double v_cmd_mps = v_cmd_kt * chart::KT_TO_MPS;

    // 2. Desired vertical speed & airspeed acceleration
    double vs_cmd_fpm = 0.0;
    if (target_vs_fpm.has_value()) {
        vs_cmd_fpm = std::clamp(*target_vs_fpm, min_vs_fpm, max_vs_fpm);
    } else if (target_alt_ft.has_value()) {
        const double alt_err_ft = *target_alt_ft - est.alt_msl_ft;
        vs_cmd_fpm = std::clamp(alt_err_ft * 8.0, min_vs_fpm, max_vs_fpm);
    }

    const double vs_cmd_mps = (vs_cmd_fpm / 60.0) * chart::M_PER_FT;
    const double vs_meas_mps = est.vs_mps;

    const double v_err_mps = v_cmd_mps - est.ias_mps;
    const double v_gain = (engine_out || !target_alt_ft.has_value()) ? 0.30 : 0.42;
    const double vdot_lim = engine_out ? 1.6 : 2.0;
    const double vdot_cmd = std::clamp(v_gain * v_err_mps, -vdot_lim, vdot_lim);
    const double vdot_meas = est.ias_dot_mps2;

    // 3. Specific energy rates
    const double gamma_cmd = vs_cmd_mps / v_meas_mps;
    const double gamma_meas = vs_meas_mps / v_meas_mps;
    const double ske_cmd = vdot_cmd / chart::G_MPS2;
    const double ske_meas = vdot_meas / chart::G_MPS2;

    const double edot_cmd = gamma_cmd + ske_cmd;
    const double edot_meas = gamma_meas + ske_meas;
    const double edot_err = edot_cmd - edot_meas;

    // 4. Underspeed / engine-out priority
    const bool underspeed = est.stall_warning || (est.ias_kt < v_min_kt + 1.5) || engine_out;

    double thr_cmd = 0.0;
    if (!engine_out) {
        double ff_thr = 0.50 + 2.6 * gamma_cmd + 0.004 * (v_cmd_kt - 80.0);
        if (est.flaps_deg > 5.0) {
            ff_thr += 0.08 * (est.flaps_deg / 30.0);
        }
        double thr_raw = 0.0;
        if (underspeed) {
            thr_raw = max_throttle;
        } else {
            const double v_gust_term =
                (target_alt_ft.has_value() && !est.partial_panel_active)
                    ? (0.025 * (v_cmd_kt - est.ias_kt))
                    : 0.0;
            const double edot_k = (target_alt_ft.has_value() && !est.partial_panel_active) ? 2.15 : 1.85;
            thr_raw = thr_int_ + edot_k * edot_err + 0.35 * (ff_thr - thr_int_) + v_gust_term;
        }
        thr_cmd = std::clamp(thr_raw, min_throttle, max_throttle);

        const bool at_high = (thr_cmd >= max_throttle - 1e-3) && (edot_err > 0.0);
        const bool at_low = (thr_cmd <= min_throttle + 1e-3) && (edot_err < 0.0);
        if (direct_ovr && !at_high && !at_low) {
            thr_int_ = std::clamp(thr_int_ + 0.55 * edot_err * dt, min_throttle, max_throttle);
        }
    }

    // 5. Energy balance weights
    double w_h = 1.0;
    double w_v = 1.0;
    if (engine_out || underspeed || speed_priority) {
        w_h = 0.0;
        w_v = 2.0;
    } else if (thr_cmd >= max_throttle - 0.02 && est.ias_kt < v_cmd_kt - 1.5) {
        w_h = 0.15;
        w_v = 1.85;
    } else if (thr_cmd <= min_throttle + 0.02 && est.ias_kt > v_cmd_kt + 2.5) {
        w_h = 0.25;
        w_v = 1.75;
    } else {
        w_h = 1.0;
        w_v = (target_alt_ft.has_value() && !est.partial_panel_active) ? 1.25 : 1.0;
    }

    const double bdot_cmd = w_h * gamma_cmd - w_v * ske_cmd;
    const double bdot_meas = w_h * gamma_meas - w_v * ske_meas;
    const double bdot_err = bdot_cmd - bdot_meas;

    constexpr double rad_to_deg = 57.2957795;
    double pitch_cmd_deg = 0.0;
    double ele_cmd = 0.0;

    if (est.partial_panel_active) {
        const double pitch_p_deg = 0.45 * bdot_err * rad_to_deg;
        double pitch_raw = pitch_int_deg_ + pitch_p_deg;
        if (est.stall_warning) {
            pitch_raw = std::min(pitch_raw, 0.0);
        }
        pitch_cmd_deg = std::clamp(pitch_raw, min_pitch_deg, max_pitch_deg);

        const bool at_p_hi = (pitch_cmd_deg >= max_pitch_deg - 0.05) && (bdot_err > 0.0);
        const bool at_p_lo = (pitch_cmd_deg <= min_pitch_deg + 0.05) && (bdot_err < 0.0);
        if (direct_ovr && !at_p_hi && !at_p_lo) {
            const double k_i_pitch = (engine_out || underspeed) ? 0.42 : 0.28;
            pitch_int_deg_ = std::clamp(
                pitch_int_deg_ + k_i_pitch * bdot_err * rad_to_deg * dt,
                min_pitch_deg,
                max_pitch_deg);
        }

        const double pitch_err_deg = pitch_cmd_deg - est.pitch_deg;
        if (engine_out) {
            ele_int_ = 0.0;
        } else if (direct_ovr && std::abs(ele_trim_) >= 0.48 && std::abs(pitch_err_deg) < 12.0) {
            ele_int_ = std::clamp(ele_int_ + 0.020 * pitch_err_deg * dt, -0.45, 0.45);
        }
        ele_cmd = 0.022 * pitch_err_deg - 0.010 * est.pitch_rate_dps + 0.020 * est.ias_dot_mps2 + ele_int_;
        ele_cmd = std::clamp(ele_cmd, -0.55, 0.55);
        if (direct_ovr) {
            ele_trim_ = std::clamp(ele_trim_ + 0.30 * ele_cmd * dt, -0.55, 0.55);
        }
    } else {
        const double pitch_p_deg = 0.85 * bdot_err * rad_to_deg;
        double pitch_raw = pitch_int_deg_ + pitch_p_deg;
        if (est.stall_warning) {
            pitch_raw = std::min(pitch_raw, 1.0);
        }
        pitch_cmd_deg = std::clamp(pitch_raw, min_pitch_deg, max_pitch_deg);

        const bool at_p_hi = (pitch_cmd_deg >= max_pitch_deg - 0.05) && (bdot_err > 0.0);
        const bool at_p_lo = (pitch_cmd_deg <= min_pitch_deg + 0.05) && (bdot_err < 0.0);
        if (direct_ovr && !at_p_hi && !at_p_lo) {
            const double k_i_pitch = (engine_out || underspeed) ? 0.72 : 0.42;
            pitch_int_deg_ = std::clamp(
                pitch_int_deg_ + k_i_pitch * bdot_err * rad_to_deg * dt,
                min_pitch_deg,
                max_pitch_deg);
        }

        const double pitch_err_deg = pitch_cmd_deg - est.pitch_deg;
        if (engine_out) {
            ele_int_ = 0.0;
        } else if (direct_ovr && std::abs(ele_trim_) >= 0.48 && std::abs(pitch_err_deg) < 12.0) {
            ele_int_ = std::clamp(ele_int_ + 0.028 * pitch_err_deg * dt, -0.48, 0.48);
        }
        ele_cmd = 0.056 * pitch_err_deg - 0.017 * est.pitch_rate_dps + ele_int_;
        ele_cmd = std::clamp(ele_cmd, -0.80, 0.80);
        if (direct_ovr) {
            ele_trim_ = std::clamp(ele_trim_ + 0.22 * ele_cmd * dt, -0.55, 0.55);
        }
    }

    // Write direct fallback surfaces
    actuators.bus.throttle = static_cast<float>(thr_cmd);
    actuators.bus.elevator = static_cast<float>(ele_cmd);
    actuators.bus.elevator_trim = static_cast<float>(ele_trim_);

    // Populate GFC-500 outer-loop guidance targets for DAL-A Triplex FCC
    g.ap_engaged = 1u;
    g.engine_out = engine_out ? 1u : 0u;
    g.speed_priority = speed_priority ? 1u : 0u;
    g.partial_panel = est.partial_panel_active ? 1u : 0u;
    g.has_target_alt = target_alt_ft.has_value() ? 1u : 0u;
    g.has_target_vs = target_vs_fpm.has_value() ? 1u : 0u;
    g.target_ias_kt = static_cast<float>(target_ias_kt);
    g.target_alt_ft = static_cast<float>(target_alt_ft.value_or(est.alt_msl_ft));
    g.target_vs_fpm = static_cast<float>(target_vs_fpm.value_or(0.0));
    g.min_vs_fpm = static_cast<float>(min_vs_fpm);
    g.max_vs_fpm = static_cast<float>(max_vs_fpm);
    g.min_pitch_deg = static_cast<float>(min_pitch_deg);
    g.max_pitch_deg = static_cast<float>(max_pitch_deg);
    g.min_throttle = static_cast<float>(min_throttle);
    g.max_throttle = static_cast<float>(max_throttle);

    if (vert_mode_hint != GFC_VERT_NONE) {
        g.vert_mode = static_cast<uint8_t>(vert_mode_hint);
    } else if (speed_priority || engine_out) {
        g.vert_mode = static_cast<uint8_t>(GFC_VERT_IAS);
        g.vert_armed = target_alt_ft.has_value() ? static_cast<uint8_t>(GFC_VERT_ALTS) : 0u;
    } else if (target_vs_fpm.has_value()) {
        g.vert_mode = static_cast<uint8_t>(GFC_VERT_VS);
        g.vert_armed = target_alt_ft.has_value() ? static_cast<uint8_t>(GFC_VERT_ALTS) : 0u;
    } else if (target_alt_ft.has_value()) {
        if (std::abs(*target_alt_ft - est.alt_msl_ft) <= 80.0) {
            g.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
            g.vert_armed = static_cast<uint8_t>(GFC_VERT_NONE);
        } else {
            g.vert_mode = static_cast<uint8_t>(GFC_VERT_IAS);
            g.vert_armed = static_cast<uint8_t>(GFC_VERT_ALTS);
        }
    } else {
        g.vert_mode = static_cast<uint8_t>(GFC_VERT_PIT);
    }

    return TECSOutput{
        thr_cmd,
        ele_cmd,
        ele_trim_,
        pitch_cmd_deg,
        vs_cmd_fpm,
        v_cmd_kt,
        underspeed};
}

}  // namespace leftseat::pilot::control
