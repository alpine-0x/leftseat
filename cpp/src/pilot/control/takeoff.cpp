#include "leftseat/pilot/control/takeoff.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/control/taxi.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {
namespace {

chart::FieldOpsMode normalize_field_mode(chart::FieldOpsMode m) noexcept {
    if (m == chart::FieldOpsMode::AUTO) {
        return chart::FieldOpsMode::NORMAL;
    }
    return m;
}

}  // namespace

TakeoffController::TakeoffController(
    const chart::Airport& airport,
    const std::string& runway_end_id,
    TECSController& tecs,
    L1LateralController& lateral,
    double handoff_agl_ft,
    double takeoff_mixture,
    double obstacle_clearance_agl_ft,
    chart::FieldOpsMode field_ops_mode,
    double weight_scale_factor,
    chart::SurfaceContamination surface_contamination)
    : airport_(airport),
      runway_end_id_(runway_end_id),
      tecs_(&tecs),
      lateral_(&lateral),
      handoff_agl_ft_(handoff_agl_ft),
      takeoff_mixture_(std::clamp(takeoff_mixture, 0.45, 1.0)),
      obstacle_clearance_agl_ft_(
          std::clamp(obstacle_clearance_agl_ft, OBSTACLE_CLEAR_FT, std::max(OBSTACLE_CLEAR_FT, handoff_agl_ft - 50.0))),
      field_ops_mode_(normalize_field_mode(field_ops_mode)),
      weight_scale_factor_(std::clamp(weight_scale_factor, 0.95, 1.15)),
      surface_contamination_(surface_contamination) {
    const auto ref = airport_.get_runway_by_end(runway_end_id_);
    runway_ = ref.runway;
    thr_ = ref.thr;
    opp_ = ref.opp;
    const auto en1 = airport_.latlon_to_enu(chart::LatLon{thr_.lat_deg, thr_.lon_deg});
    const auto en2 = airport_.latlon_to_enu(chart::LatLon{opp_.lat_deg, opp_.lon_deg});
    e1_ = en1.east_m;
    n1_ = en1.north_m;
    e2_ = en2.east_m;
    n2_ = en2.north_m;
    subphase_ = (field_ops_mode_ == chart::FieldOpsMode::SHORT_FIELD)
                    ? TakeoffSubphase::STATIC_POWER
                    : TakeoffSubphase::ROLL;
}

void TakeoffController::reset() {
    subphase_ = (field_ops_mode_ == chart::FieldOpsMode::SHORT_FIELD)
                    ? TakeoffSubphase::STATIC_POWER
                    : TakeoffSubphase::ROLL;
    t_start_.reset();
    roll_start_t_.reset();
    airborne_since_.reset();
    rud_int_ = 0.0;
    anomaly_s_ = 0.0;
    abort_reason_.reset();
    abort_stopped_s_ = 0.0;
    ground_effect_accel_used_ = false;
    static_power_hold_used_ = false;
}

std::optional<TakeoffAbortReason> TakeoffController::detect_roll_anomaly(
    const EstimatedState& est, double elapsed, double along_m) const {
    if (elapsed < 2.2) {
        return std::nullopt;
    }
    if (!est.engine_audible_firing || est.rpm < 1750.0) {
        return TakeoffAbortReason::ENGINE_POWER_LOSS;
    }
    if (est.oil_pressure_psi < 20.0) {
        return TakeoffAbortReason::LOW_OIL_PRESSURE;
    }
    if (est.engine_roughness_g > 0.35) {
        return TakeoffAbortReason::ENGINE_ROUGHNESS;
    }
    const bool high_drag_contam =
        (surface_contamination_ == chart::SurfaceContamination::SLUSH ||
         surface_contamination_ == chart::SurfaceContamination::STANDING_WATER);
    if (high_drag_contam && along_m > runway_.length_m() * 0.52 &&
        (runway_.length_m() - along_m) >= 280.0 && est.ias_kt < 33.0) {
        return TakeoffAbortReason::CONTAMINATED_DRAG;
    }
    const double max_accel_frac = (field_ops_mode_ == chart::FieldOpsMode::SOFT_FIELD) ? 0.80 : 0.68;
    const double min_accel_ias = (field_ops_mode_ == chart::FieldOpsMode::SOFT_FIELD) ? 40.0 : 45.0;
    if (along_m > runway_.length_m() * max_accel_frac && est.ias_kt < min_accel_ias) {
        return TakeoffAbortReason::INSUFFICIENT_ACCEL;
    }
    return std::nullopt;
}

TakeoffStatus TakeoffController::step(
    const EstimatedState& est, PilotControlState& actuators, double dt) {
    dt = std::max(1e-4, dt);
    const double now = est.sim_time_s;
    if (!t_start_.has_value()) {
        t_start_ = now;
        subphase_ = (field_ops_mode_ == chart::FieldOpsMode::SHORT_FIELD)
                        ? TakeoffSubphase::STATIC_POWER
                        : TakeoffSubphase::ROLL;
        roll_start_t_ = (subphase_ == TakeoffSubphase::STATIC_POWER)
                            ? std::nullopt
                            : std::optional<double>(now);
        airborne_since_.reset();
        rud_int_ = 0.0;
        anomaly_s_ = 0.0;
        abort_reason_.reset();
        abort_stopped_s_ = 0.0;
    }

    const auto proj = chart::project_onto_segment_m(
        chart::EnuCoord{est.east_m, est.north_m},
        chart::EnuSegment{{e1_, n1_}, {e2_, n2_}});
    const double along_m = proj.along_m;
    const double cross_m = proj.cross_m;
    const double rwy_hdg = proj.seg_heading_deg;
    const double hdg_err_deg = chart::heading_diff_deg(rwy_hdg, est.heading_true_deg);

    const double s_w = std::max(weight_scale_factor_, est.weight_scale_factor);
    const bool is_short = (field_ops_mode_ == chart::FieldOpsMode::SHORT_FIELD);
    const bool is_soft = (field_ops_mode_ == chart::FieldOpsMode::SOFT_FIELD);

    const double vr_kias = (is_short ? 51.0 : (is_soft ? 45.0 : VR_KIAS)) * s_w;
    const double vx_kias = (is_short ? 56.0 : (is_soft ? 58.0 : VX_KIAS)) * s_w;
    const double vy_kias = VY_KIAS * s_w;

    if (is_short || is_soft) {
        const bool in_flap_phase =
            (subphase_ == TakeoffSubphase::STATIC_POWER ||
             subphase_ == TakeoffSubphase::ROLL ||
             subphase_ == TakeoffSubphase::ROTATE ||
             subphase_ == TakeoffSubphase::GROUND_EFFECT_ACCEL ||
             subphase_ == TakeoffSubphase::CLIMB_VX);
        if (!in_flap_phase && est.ias_kt >= 62.0 * s_w &&
            est.wheel_agl_ft >= std::max(80.0, obstacle_clearance_agl_ft_)) {
            actuators.bus.flaps_detent_deg = 0u;
        } else {
            actuators.bus.flaps_detent_deg = 10u;
        }
    } else {
        actuators.bus.flaps_detent_deg = 0u;
    }

    actuators.bus.carb_heat = 0u;
    actuators.bus.mixture = static_cast<float>(takeoff_mixture_);
    actuators.bus.landing_light = 1u;
    actuators.bus.strobe_lights = 1u;

    const double elapsed = now - *t_start_;
    const double roll_elapsed = roll_start_t_.has_value() ? (now - *roll_start_t_) : 0.0;

    if (subphase_ == TakeoffSubphase::STATIC_POWER) {
        static_power_hold_used_ = true;
        if (est.rpm >= 2180.0 || elapsed >= 2.8) {
            subphase_ = TakeoffSubphase::ROLL;
            roll_start_t_ = now;
        }
    } else if (subphase_ == TakeoffSubphase::ROLL) {
        const auto anomaly = detect_roll_anomaly(est, roll_elapsed, along_m);
        if (anomaly.has_value()) {
            anomaly_s_ += dt;
            if (anomaly_s_ >= 0.35) {
                subphase_ = TakeoffSubphase::ABORT_ROLL;
                abort_reason_ = anomaly;
                abort_stopped_s_ = 0.0;
            }
        } else {
            anomaly_s_ = 0.0;
            if (est.ias_kt >= vr_kias || (is_soft && !est.weight_on_wheels && est.wheel_agl_ft >= 2.5)) {
                subphase_ = TakeoffSubphase::ROTATE;
            }
        }
    } else if (subphase_ == TakeoffSubphase::ROTATE) {
        if (is_soft && (!est.weight_on_wheels) && est.wheel_agl_ft >= 2.2) {
            if (!airborne_since_.has_value()) {
                airborne_since_ = now;
            }
            if ((now - *airborne_since_) >= 0.25) {
                subphase_ = TakeoffSubphase::GROUND_EFFECT_ACCEL;
                ground_effect_accel_used_ = true;
                tecs_->reset(1.0, std::clamp(est.pitch_deg, 3.0, 6.5), actuators.bus.elevator_trim);
                lateral_->reset();
            }
        } else if ((!is_soft) && (!est.weight_on_wheels) && est.wheel_agl_ft >= 6.0) {
            if (!airborne_since_.has_value()) {
                airborne_since_ = now;
            }
            if ((now - *airborne_since_) >= 0.35) {
                subphase_ = TakeoffSubphase::CLIMB_VX;
                tecs_->reset(1.0, std::max(6.0, est.pitch_deg), actuators.bus.elevator_trim);
                lateral_->reset();
            }
        }
    } else if (subphase_ == TakeoffSubphase::GROUND_EFFECT_ACCEL) {
        if (est.ias_kt >= vx_kias || est.wheel_agl_ft >= 35.0) {
            subphase_ = TakeoffSubphase::CLIMB_VX;
        }
    } else if (subphase_ == TakeoffSubphase::CLIMB_VX) {
        if (est.wheel_agl_ft >= obstacle_clearance_agl_ft_) {
            subphase_ = TakeoffSubphase::CLIMB_VY;
        }
    } else if (subphase_ == TakeoffSubphase::CLIMB_VY) {
        if (est.wheel_agl_ft >= handoff_agl_ft_ &&
            est.ias_kt >= 68.0 * s_w &&
            actuators.bus.flaps_detent_deg == 0u) {
            subphase_ = TakeoffSubphase::COMPLETE;
        }
    }

    if (subphase_ == TakeoffSubphase::ABORT_ROLL || subphase_ == TakeoffSubphase::ABORTED) {
        actuators.guidance.direct_surface_override = 1u;
        actuators.guidance.ap_engaged = 0u;
        actuators.bus.throttle = 0.0f;
        actuators.bus.elevator = (est.groundspeed_kt > 15.0) ? 0.12f : 0.0f;
        actuators.bus.elevator_trim = 0.0f;
        actuators.bus.aileron = 0.0f;
        const double v_mps = std::max(3.0, est.groundspeed_mps);
        const double ct_corr = std::clamp(std::atan2(0.95 * cross_m, v_mps + 4.0) * chart::RAD_TO_DEG, -18.0, 18.0);
        const double steer_err = hdg_err_deg - ct_corr;
        const double rud_scale = 1.0 / (1.0 + 0.015 * std::max(0.0, est.groundspeed_kt));
        actuators.bus.rudder = static_cast<float>(
            std::clamp((0.090 * steer_err - 0.025 * est.yaw_rate_dps) * rud_scale, -1.0, 1.0));
        if (est.groundspeed_kt <= 0.5) {
            abort_stopped_s_ += dt;
            actuators.bus.left_brake = 0.70f;
            actuators.bus.right_brake = 0.70f;
            if (abort_stopped_s_ >= 0.5) {
                actuators.bus.parking_brake = 1u;
                actuators.bus.left_brake = 0.0f;
                actuators.bus.right_brake = 0.0f;
                subphase_ = TakeoffSubphase::ABORTED;
            }
        } else {
            abort_stopped_s_ = 0.0;
            actuators.bus.parking_brake = 0u;
            const auto fp = chart::resolve_surface_friction(
                runway_.surface, surface_contamination_, est.groundspeed_kt);
            const float abort_brk =
                (surface_contamination_ == chart::SurfaceContamination::DRY)
                    ? 0.65f
                    : static_cast<float>(std::clamp(0.20 + 0.58 * (fp.static_friction / 0.80), 0.22, 0.65));
            actuators.bus.left_brake = abort_brk;
            actuators.bus.right_brake = abort_brk;
        }
        return TakeoffStatus{
            subphase_,
            cross_m,
            along_m,
            est.wheel_agl_ft,
            est.ias_kt,
            false,
            (subphase_ == TakeoffSubphase::ABORTED),
            abort_reason_};
    }

    if (subphase_ == TakeoffSubphase::STATIC_POWER) {
        actuators.guidance.direct_surface_override = 1u;
        actuators.guidance.ap_engaged = 0u;
        actuators.bus.parking_brake = 0u;
        actuators.bus.left_brake = 1.0f;
        actuators.bus.right_brake = 1.0f;
        actuators.bus.throttle = static_cast<float>(std::clamp(0.35 + 0.65 * (elapsed / 1.1), 0.35, 1.0));
        actuators.bus.elevator = 0.05f;
        actuators.bus.elevator_trim = 0.05f;
        actuators.bus.aileron = 0.0f;
        actuators.bus.rudder = 0.0f;
        return TakeoffStatus{subphase_, cross_m, along_m, est.wheel_agl_ft, est.ias_kt, false, false, std::nullopt};
    }

    actuators.bus.parking_brake = 0u;
    actuators.bus.left_brake = 0.0f;
    actuators.bus.right_brake = 0.0f;

    if (subphase_ == TakeoffSubphase::ROLL || subphase_ == TakeoffSubphase::ROTATE) {
        actuators.guidance.direct_surface_override = 1u;
        actuators.guidance.ap_engaged = 0u;
        actuators.guidance.lat_mode = static_cast<uint8_t>(GFC_LAT_TOGA);
        actuators.guidance.vert_mode = static_cast<uint8_t>(GFC_VERT_TOGA);
        if (is_short) {
            actuators.bus.throttle = 1.0f;
        } else {
            actuators.bus.throttle = static_cast<float>(std::clamp(0.25 + 0.75 * (roll_elapsed / 1.8), 0.25, 1.0));
        }

        const double v_mps = std::max(3.0, est.groundspeed_mps);
        const double ct_corr = std::clamp(std::atan2(0.85 * cross_m, v_mps + 4.0) * chart::RAD_TO_DEG, -18.0, 18.0);
        const double steer_err = hdg_err_deg - ct_corr;
        rud_int_ = std::clamp(rud_int_ + 0.015 * steer_err * dt, -0.35, 0.35);
        const double rud_scale = 1.0 / (1.0 + 0.015 * std::max(0.0, est.ias_kt));
        const double rud_cmd = (0.085 * steer_err - 0.025 * est.yaw_rate_dps) * rud_scale + rud_int_;
        actuators.bus.rudder = static_cast<float>(std::clamp(rud_cmd, -1.0, 1.0));

        const auto [ail_xw, ele_xw_unused] = compute_poh_crosswind_taxi_controls(
            est.heading_true_deg, est.wind_from_true_deg, est.wind_speed_kt);
        (void)ele_xw_unused;
        if (subphase_ == TakeoffSubphase::ROLL) {
            const double xw_weight = std::max(0.25, 1.0 - std::max(0.0, est.ias_kt - 20.0) / 55.0);
            const double ail_cmd = 0.65 * xw_weight * ail_xw - 0.03 * est.roll_deg - 0.008 * est.roll_rate_dps;
            actuators.bus.aileron = static_cast<float>(std::clamp(ail_cmd, -0.65, 0.65));
            const bool slush_or_snow =
                (surface_contamination_ == chart::SurfaceContamination::SLUSH ||
                 surface_contamination_ == chart::SurfaceContamination::DRY_SNOW);
            if (is_soft) {
                if (est.pitch_deg > 7.2) {
                    actuators.bus.elevator = static_cast<float>(std::max(0.05, 0.42 - 0.14 * (est.pitch_deg - 7.2)));
                } else {
                    actuators.bus.elevator = 0.42f;
                }
                actuators.bus.elevator_trim = 0.08f;
            } else if (slush_or_snow) {
                actuators.bus.elevator = (est.pitch_deg > 5.5) ? 0.06f : 0.22f;
                actuators.bus.elevator_trim = 0.06f;
            } else {
                actuators.bus.elevator = 0.02f;
                actuators.bus.elevator_trim = 0.05f;
            }
        } else {
            const double target_pitch = is_soft ? 7.2 : 8.5;
            const double ele_cmd = 0.048 * (target_pitch - est.pitch_deg) - 0.016 * est.pitch_rate_dps;
            actuators.bus.elevator = static_cast<float>(std::clamp(ele_cmd, -0.25, 0.55));
            actuators.bus.elevator_trim = 0.05f;
            const double ail_cmd = -0.042 * est.roll_deg - 0.012 * est.roll_rate_dps;
            actuators.bus.aileron = static_cast<float>(std::clamp(ail_cmd, -0.60, 0.60));
        }
    } else if (subphase_ == TakeoffSubphase::GROUND_EFFECT_ACCEL) {
        actuators.guidance.direct_surface_override = 1u;
        actuators.guidance.ap_engaged = 1u;
        actuators.guidance.lat_mode = static_cast<uint8_t>(GFC_LAT_TOGA);
        actuators.guidance.vert_mode = static_cast<uint8_t>(GFC_VERT_TOGA);
        actuators.bus.throttle = 1.0f;
        const double h_err_ft = 8.5 - est.wheel_agl_ft;
        const double vs_cmd_fpm = std::clamp(h_err_ft * 18.0, -120.0, 180.0);
        double target_pitch = std::clamp(3.2 + 0.012 * (vs_cmd_fpm - est.vsi_fpm), 1.0, 6.5);
        if (est.stall_warning) {
            target_pitch = std::min(target_pitch, 1.5);
        }
        const double ele_cmd = 0.055 * (target_pitch - est.pitch_deg) - 0.018 * est.pitch_rate_dps;
        actuators.bus.elevator = static_cast<float>(std::clamp(ele_cmd, -0.35, 0.45));
        actuators.bus.elevator_trim = 0.04f;
        lateral_->track_line(
            est,
            actuators,
            dt,
            chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
            L1TrackParams{12.0, 0.88, 75.0, 10.0, GFC_LAT_TOGA});
        actuators.guidance.direct_surface_override = 1u;
    } else {
        const double target_ias = (subphase_ == TakeoffSubphase::CLIMB_VX) ? vx_kias : vy_kias;
        tecs_->step(
            est,
            actuators,
            dt,
            TecsTargets{
                target_ias,
                airport_.elevation_ft + airport_.pattern_altitude_agl_ft,
                std::nullopt,
                TecsLimits{150.0, 850.0, 1.0, 12.5, 0.95, 1.0},
                EngineCondition::OPERATING,
                TecsPriority::SPEED_PRIORITY,
                GFC_VERT_TOGA});
        lateral_->track_line(
            est,
            actuators,
            dt,
            chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
            L1TrackParams{12.0, 0.88, 75.0, 15.0, GFC_LAT_TOGA});
    }

    return TakeoffStatus{
        subphase_,
        cross_m,
        along_m,
        est.wheel_agl_ft,
        est.ias_kt,
        (subphase_ == TakeoffSubphase::COMPLETE),
        false,
        std::nullopt};
}

}  // namespace leftseat::pilot::control
