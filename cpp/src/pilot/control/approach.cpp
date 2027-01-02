#include "leftseat/pilot/control/approach.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

namespace {

chart::FieldOpsMode normalize_field_ops(chart::FieldOpsMode mode) noexcept {
    if (mode == chart::FieldOpsMode::AUTO) {
        return chart::FieldOpsMode::NORMAL;
    }
    return mode;
}

}  // namespace

ApproachAndLandingController::ApproachAndLandingController(
    const chart::Airport& airport_in,
    const std::string& runway_end_id_in,
    TECSController& tecs,
    L1LateralController& lateral,
    double approach_mixture_in,
    chart::FieldOpsMode field_ops_mode_in,
    chart::SurfaceContamination surface_contamination_in)
    : airport(airport_in),
      runway_end_id(runway_end_id_in),
      runway(airport_in.get_runway_by_end(runway_end_id_in).runway),
      thr(airport_in.get_runway_by_end(runway_end_id_in).thr),
      opp(airport_in.get_runway_by_end(runway_end_id_in).opp),
      approach_mixture(std::max(0.50, std::min(1.0, approach_mixture_in))),
      field_ops_mode(normalize_field_ops(field_ops_mode_in)),
      surface_contamination(surface_contamination_in),
      tecs_(tecs),
      lateral_(lateral) {
    const auto c1 = airport.latlon_to_enu(chart::LatLon{thr.lat_deg, thr.lon_deg});
    const auto c2 = airport.latlon_to_enu(chart::LatLon{opp.lat_deg, opp.lon_deg});
    e1_ = c1.east_m;
    n1_ = c1.north_m;
    e2_ = c2.east_m;
    n2_ = c2.north_m;
    auto [ue, un] = chart::heading_to_unit_en(thr.heading_true_deg);
    ue_ = ue;
    un_ = un;
    re_ = un;
    rn_ = -ue;
}

void ApproachAndLandingController::reset() noexcept {
    subphase_ = ApproachSubphase::FINAL;
    pp_cross_int_ = 0.0;
    gate_checked_ = false;
    gate_passed_.reset();
    go_around_reason_.reset();
    flare_pitch_cmd_ = 1.5;
    flare_vs_int_ = 0.0;
    flare_ele_int_ = 0.0;
    decrab_rud_int_ = 0.0;
    decrab_bank_int_ = 0.0;
    decrab_ail_int_ = 0.0;
    flare_thr_start_ = 0.25;
    rollout_rud_int_ = 0.0;
    wow_confirmed_s_ = 0.0;
    go_around_init_ = false;
    windshear_s_ = 0.0;
    xwind_limit_s_ = 0.0;
    flare_balloon_s_ = 0.0;
    no_flap_landing_ = false;
    antiskid_active_ = false;
}

bool ApproachAndLandingController::runway_occupied(
    const std::vector<LsfbAdsbEntry_t>& adsb_targets) const {
    for (const auto& tgt : adsb_targets) {
        if (static_cast<double>(tgt.alt_msl_ft) > thr.elevation_ft + 200.0) {
            continue;
        }
        auto [along_m, cross_m] = runway.local_frame(chart::LocalFrameQuery{
            runway_end_id,
            chart::LatLon{tgt.lat_deg, tgt.lon_deg},
            chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}}});
        if (along_m >= -120.0 && along_m <= (runway.length_m() + 60.0) && std::abs(cross_m) <= 30.0) {
            return true;
        }
    }
    return false;
}

std::pair<bool, std::optional<GoAroundReason>> ApproachAndLandingController::check_stabilized_gate(
    const EstimatedState& est,
    double cross_m,
    double gs_err_ft,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets) const {
    if (runway_occupied(adsb_targets)) {
        return {false, GoAroundReason::RUNWAY_OCCUPIED_ADSB};
    }
    const double w_cross_kt =
        std::abs(est.wind_east_mps * re_ + est.wind_north_mps * rn_) * chart::MPS_TO_KT;
    if (w_cross_kt > 17.5) {
        return {false, GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT};
    }
    if (std::abs(cross_m) > 22.0) {
        return {false, GoAroundReason::OFF_CENTERLINE};
    }
    if (std::abs(gs_err_ft) > 65.0) {
        return {false, GoAroundReason::OFF_GLIDESLOPE};
    }
    const bool no_flap_mode =
        (est.flaps_inoperable || (est.bus_voltage_v < 16.0 && !est.avionics_powered)) &&
        est.flaps_deg < 5.0;
    const double s_w = std::max(1.0, est.weight_scale_factor);
    const double ice_pad = est.airframe_icing_suspected ? 10.0 : 0.0;
    const double max_gate_ias = (no_flap_mode ? 86.0 : 82.0) * s_w + ice_pad;
    if (est.ias_kt < 54.0 * s_w || est.ias_kt > max_gate_ias) {
        return {false, GoAroundReason::UNSTABLE_AIRSPEED};
    }
    if (est.vsi_fpm < -950.0) {
        return {false, GoAroundReason::EXCESSIVE_SINK};
    }
    if (std::abs(est.roll_deg) > 18.0) {
        return {false, GoAroundReason::EXCESSIVE_BANK};
    }
    return {true, std::nullopt};
}

void ApproachAndLandingController::trigger_go_around(GoAroundReason reason) {
    subphase_ = ApproachSubphase::GO_AROUND;
    go_around_reason_ = reason;
    go_around_init_ = false;
}

ApproachStatus ApproachAndLandingController::step(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    ApproachAtcDirectives atc) {
    const bool allow_go_around = (atc.allow_go_around == GoAroundPolicy::ALLOWED);
    const bool atc_go_around = (atc.atc_go_around == AtcGoAroundDirective::GO_AROUND);
    dt = std::max(1e-4, dt);
    const auto proj = chart::project_onto_segment_m(
        chart::EnuCoord{est.east_m, est.north_m},
        chart::EnuSegment{{e1_, n1_}, {e2_, n2_}});
    const double along_m = proj.along_m;
    const double cross_m = proj.cross_m;
    const double rwy_hdg = proj.seg_heading_deg;
    const double crab_deg = chart::heading_diff_deg(rwy_hdg, est.heading_true_deg);

    const double w_along_kt = (est.wind_east_mps * ue_ + est.wind_north_mps * un_) * chart::MPS_TO_KT;
    const bool no_flap_wet =
        (surface_contamination != chart::SurfaceContamination::DRY) &&
        (est.flaps_inoperable || est.flaps_deg < 5.0);
    const double base_aim_m = no_flap_wet ? 56.0 : 74.0;
    const double aimpoint_m = std::max(22.0, std::min(78.0, base_aim_m - 3.6 * std::max(0.0, w_along_kt)));
    const double dist_to_aim_m = std::max(0.0, aimpoint_m - along_m);
    const double gs_wheel_agl_ft =
        dist_to_aim_m * std::tan(GLIDESLOPE_DEG * chart::DEG_TO_RAD) * chart::FT_PER_M;
    const double gs_alt_msl_ft = thr.elevation_ft + 4.4 + gs_wheel_agl_ft;
    const double gs_err_ft = est.alt_msl_ft - gs_alt_msl_ft;

    ctrl.bus.parking_brake = 0;
    ctrl.bus.mixture = static_cast<float>(approach_mixture);
    ctrl.bus.landing_light = 1;
    ctrl.bus.strobe_lights = 1;

    if (subphase_ == ApproachSubphase::GO_AROUND) {
        return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
    }

    if (subphase_ == ApproachSubphase::ROLLOUT || subphase_ == ApproachSubphase::EXIT_READY) {
        return step_rollout(est, ctrl, dt, along_m, cross_m, rwy_hdg, gs_err_ft, crab_deg);
    }

    if (est.weight_on_wheels && est.wheel_agl_ft < 6.0 && along_m > -30.0) {
        wow_confirmed_s_ += dt;
        if (wow_confirmed_s_ >= 0.05) {
            subphase_ = ApproachSubphase::ROLLOUT;
            rollout_rud_int_ = 0.0;
            return step_rollout(est, ctrl, dt, along_m, cross_m, rwy_hdg, gs_err_ft, crab_deg);
        }
    } else {
        wow_confirmed_s_ = 0.0;
    }

    if ((subphase_ == ApproachSubphase::FINAL || subphase_ == ApproachSubphase::FLARE) &&
        !est.weight_on_wheels &&
        (atc_go_around || (est.wheel_agl_ft <= STABILIZED_GATE_AGL_FT && runway_occupied(adsb_targets)))) {
        GoAroundReason reason = GoAroundReason::NONE;
        if (atc_go_around) {
            reason = GoAroundReason::ATC_DIRECTED_GO_AROUND;
        } else {
            reason = (!gate_checked_)
                         ? GoAroundReason::RUNWAY_OCCUPIED_ADSB
                         : GoAroundReason::RUNWAY_INCURSION_ADSB;
        }
        gate_checked_ = true;
        gate_passed_ = false;
        trigger_go_around(reason);
        return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
    }

    if ((subphase_ == ApproachSubphase::FINAL || subphase_ == ApproachSubphase::FLARE) &&
        !est.weight_on_wheels &&
        est.wheel_agl_ft > 25.0 && est.engine_audible_firing && est.rpm > 900.0) {
        if (est.stall_warning || est.ias_kt < 53.0 || est.vsi_fpm < -1150.0) {
            windshear_s_ += dt;
            if (windshear_s_ >= 0.55) {
                gate_checked_ = true;
                gate_passed_ = false;
                trigger_go_around(GoAroundReason::WIND_SHEAR_ESCAPE);
                return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
            }
        } else {
            windshear_s_ = std::max(0.0, windshear_s_ - 2.0 * dt);
        }
    } else {
        windshear_s_ = 0.0;
    }

    const double hat_ft = est.alt_msl_ft - thr.elevation_ft;
    const double w_cross_kt =
        std::abs(est.wind_east_mps * re_ + est.wind_north_mps * rn_) * chart::MPS_TO_KT;
    if (allow_go_around &&
        (subphase_ == ApproachSubphase::FINAL || subphase_ == ApproachSubphase::FLARE) &&
        !est.weight_on_wheels) {
        if (est.wheel_agl_ft < 35.0 && along_m > 0.36 * runway.length_m()) {
            gate_checked_ = true;
            gate_passed_ = false;
            trigger_go_around(GoAroundReason::LONG_FLOAT_BALKED_LANDING);
            return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
        }

        if (est.wheel_agl_ft >= 25.0 && est.wheel_agl_ft <= 200.0 && hat_ft <= 260.0) {
            if (w_cross_kt > 17.5) {
                xwind_limit_s_ += dt;
                if (xwind_limit_s_ >= 0.40) {
                    gate_checked_ = true;
                    gate_passed_ = false;
                    trigger_go_around(GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT);
                    return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
                }
            } else {
                xwind_limit_s_ = std::max(0.0, xwind_limit_s_ - 2.0 * dt);
            }

            if ((est.wheel_agl_ft < 150.0 && std::abs(cross_m) > 18.0) || std::abs(est.roll_deg) > 18.0) {
                gate_checked_ = true;
                gate_passed_ = false;
                trigger_go_around(GoAroundReason::BALKED_LANDING_GUST);
                return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
            }

            if (subphase_ == ApproachSubphase::FLARE && est.wheel_agl_ft < 40.0 && est.vsi_fpm > 320.0) {
                flare_balloon_s_ += dt;
                if (flare_balloon_s_ >= 0.35) {
                    gate_checked_ = true;
                    gate_passed_ = false;
                    trigger_go_around(GoAroundReason::BALKED_LANDING_GUST);
                    return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
                }
            } else {
                flare_balloon_s_ = std::max(0.0, flare_balloon_s_ - 2.0 * dt);
            }
        }
    }

    if (allow_go_around && subphase_ == ApproachSubphase::FINAL) {
        if ((!gate_checked_) && est.wheel_agl_ft <= STABILIZED_GATE_AGL_FT && hat_ft <= 260.0) {
            gate_checked_ = true;
            auto [ok, reason] = check_stabilized_gate(est, cross_m, gs_err_ft, adsb_targets);
            if (!ok && reason == GoAroundReason::OFF_GLIDESLOPE &&
                gs_err_ft < -40.0 &&
                (std::min(est.vsi_fpm, est.flare_vs_fpm) < -780.0 || est.ias_kt < 58.0 ||
                 est.stall_warning || windshear_s_ >= 0.15)) {
                reason = GoAroundReason::WIND_SHEAR_ESCAPE;
            }
            gate_passed_ = ok;
            if (!ok && reason.has_value()) {
                trigger_go_around(*reason);
                return step_go_around(est, ctrl, dt, along_m, cross_m, gs_err_ft, crab_deg);
            }
        }
    }

    const bool can_command_flaps =
        (!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered);
    const bool no_flap_mode = (!can_command_flaps) && est.flaps_deg < 5.0;
    if (no_flap_mode) {
        no_flap_landing_ = true;
    }

    const bool wet_or_precip_flare =
        (surface_contamination != chart::SurfaceContamination::DRY);
    const double eff_flare_start_agl_ft =
        (est.partial_panel_active && (est.airframe_icing_suspected || (wet_or_precip_flare && est.flaps_deg < 15.0)))
            ? 30.5
            : ((no_flap_mode && wet_or_precip_flare)
                   ? 26.5
                   : (est.airframe_icing_suspected
                          ? 25.5
                          : (wet_or_precip_flare ? 27.5 : FLARE_START_AGL_FT)));
    if (subphase_ == ApproachSubphase::FINAL && est.wheel_agl_ft <= eff_flare_start_agl_ft && along_m > -180.0) {
        subphase_ = ApproachSubphase::FLARE;
        flare_pitch_cmd_ = std::max(-1.0, std::min(2.5, est.pitch_deg));
        flare_vs_int_ = 0.0;
        flare_ele_int_ = std::max(-0.48, std::min(0.58, static_cast<double>(ctrl.bus.elevator)));
        flare_thr_start_ = static_cast<double>(ctrl.bus.throttle);
    }
    if (subphase_ == ApproachSubphase::FINAL && can_command_flaps) {
        int max_landing_flaps = 30;
        if (est.airframe_icing_suspected || w_cross_kt > 10.0) {
            max_landing_flaps = 10;
        } else if (w_cross_kt > 7.0) {
            max_landing_flaps = 20;
        }
        int desired_flaps = est.airframe_icing_suspected
                                ? std::min(10, static_cast<int>(ctrl.bus.flaps_detent_deg))
                                : static_cast<int>(ctrl.bus.flaps_detent_deg);
        if (est.ias_kt < 78.0) {
            desired_flaps = std::max(desired_flaps, max_landing_flaps);
        } else if (est.ias_kt < 80.0) {
            desired_flaps = std::max(desired_flaps, std::min(20, max_landing_flaps));
        } else if (est.ias_kt < 98.0) {
            desired_flaps = std::max(desired_flaps, std::min(10, max_landing_flaps));
        }
        if (est.ias_kt > 82.5 && desired_flaps > 10) {
            desired_flaps = 10;
        }
        ctrl.bus.flaps_detent_deg = static_cast<std::uint8_t>(desired_flaps);
    }

    ctrl.bus.carb_heat = (est.wheel_agl_ft > 150.0) ? 1 : 0;
    ctrl.bus.left_brake = 0.0f;
    ctrl.bus.right_brake = 0.0f;

    const bool pp_xwind_mode = est.partial_panel_active && w_cross_kt > 5.5;
    const double eff_decrab_ft =
        pp_xwind_mode ? 9.2
                      : ((est.partial_panel_active && wet_or_precip_flare) ? 10.5 : DECRAB_START_AGL_FT);
    const bool decrab_active = (est.wheel_agl_ft <= eff_decrab_ft && along_m > -350.0);
    if (decrab_active) {
        step_decrab_lateral(est, ctrl, dt, cross_m, rwy_hdg);
    } else if (pp_xwind_mode) {
        const double cross_vel_mps = est.vel_east_mps * re_ + est.vel_north_mps * rn_;
        pp_cross_int_ = std::max(-6.0, std::min(6.0, pp_cross_int_ - 0.085 * cross_m * dt));
        const double delta_trk =
            std::max(-18.0, std::min(18.0, -0.17 * cross_m - 0.80 * cross_vel_mps + pp_cross_int_));
        const double target_trk = chart::wrap_360(rwy_hdg + delta_trk);
        (void)lateral_.track_heading(
            est, ctrl, dt, target_trk, HeadingReference::GROUND_TRACK, 13.5);
    } else {
        (void)lateral_.track_line(
            est,
            ctrl,
            dt,
            chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
            L1TrackParams{
                est.partial_panel_active ? 24.0 : 17.0,
                est.partial_panel_active ? 1.10 : 0.90,
                est.partial_panel_active ? 170.0 : 115.0,
                est.partial_panel_active ? 10.0 : 18.0,
                GFC_LAT_NAV});
    }

    if (subphase_ == ApproachSubphase::FINAL) {
        const double s_w = std::max(1.0, est.weight_scale_factor);
        const double base_app_ias =
            ((field_ops_mode == chart::FieldOpsMode::SHORT_FIELD ||
              field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                 ? 61.0
                 : APPROACH_IAS_KT) *
            s_w;
        double target_ias = base_app_ias + (est.airframe_icing_suspected ? 8.0 : 0.0) +
                            (no_flap_mode ? 7.0 : 0.0) + std::min(13.5, 0.92 * std::max(0.0, w_cross_kt - 4.0));
        if (est.flaps_deg > 12.0) {
            target_ias = std::min(target_ias, 75.0);
        }

        const double vg_fpm = std::max(2500.0, est.groundspeed_mps * chart::FT_PER_M * 60.0);
        const double nominal_gs_vs = -vg_fpm * std::tan(GLIDESLOPE_DEG * chart::DEG_TO_RAD);
        const double vs_cmd = std::max(-760.0, std::min(150.0, nominal_gs_vs - 4.4 * gs_err_ft));

        (void)tecs_.step(
            est,
            ctrl,
            dt,
            TecsTargets{
                target_ias,
                std::nullopt,
                vs_cmd,
                TecsLimits{-760.0, 200.0, -7.2, 8.0, 0.0, 0.95},
                EngineCondition::OPERATING,
                TecsPriority::BALANCED,
                GFC_VERT_NONE});
        if (decrab_active) {
            ctrl.guidance.direct_surface_override = 1;
        }
    } else {
        step_radar_alt_flare(est, ctrl, dt);
        ctrl.guidance.direct_surface_override = 1;
    }

    return ApproachStatus{
        subphase_,
        along_m,
        cross_m,
        gs_err_ft,
        est.wheel_agl_ft,
        est.ias_kt,
        crab_deg,
        gate_passed_,
        go_around_reason_,
        false,
        false,
        false,
    };
}

void ApproachAndLandingController::step_decrab_lateral(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    double cross_m,
    double rwy_hdg) {
    const double w_cross_mps = est.wind_east_mps * re_ + est.wind_north_mps * rn_;
    const double w_cross_kt = std::abs(w_cross_mps) * chart::MPS_TO_KT;
    const bool pp_xwind_mode = est.partial_panel_active && w_cross_kt > 5.5;
    const bool contam = (surface_contamination != chart::SurfaceContamination::DRY);
    const double decrab_start_ft =
        pp_xwind_mode ? 9.2 : ((est.partial_panel_active && contam) ? 10.5 : DECRAB_START_AGL_FT);
    const double decrab_end_ft = (pp_xwind_mode || (est.partial_panel_active && contam)) ? 5.0 : 20.0;
    const double blend = std::max(
        0.0,
        std::min(1.0, (decrab_start_ft - est.wheel_agl_ft) / std::max(1.0, decrab_start_ft - decrab_end_ft)));

    const double cross_vel_mps = est.vel_east_mps * re_ + est.vel_north_mps * rn_;
    const double max_ss_bank = std::min(6.6, std::max(5.6, 4.0 + 0.16 * w_cross_kt));
    const double ff_bank_deg = std::max(-max_ss_bank, std::min(max_ss_bank, -0.68 * w_cross_mps));

    const double v_cross_cmd = std::max(-3.5, std::min(3.5, -0.44 * cross_m));
    const double v_cross_err = v_cross_cmd - cross_vel_mps;
    double bank_cmd_deg = ff_bank_deg;
    if (est.gps_valid) {
        decrab_bank_int_ = std::max(
            -4.2, std::min(4.2, decrab_bank_int_ + 0.42 * v_cross_err * dt * std::max(0.35, blend)));
        bank_cmd_deg = ff_bank_deg + 2.0 * v_cross_err + decrab_bank_int_;
    }
    bank_cmd_deg = std::max(-max_ss_bank, std::min(max_ss_bank, bank_cmd_deg));

    const double crab_err_deg = chart::heading_diff_deg(rwy_hdg, est.heading_true_deg);
    const double ff_rud = std::max(-0.78, std::min(0.78, 0.088 * w_cross_mps));
    const double k_crab =
        (est.wheel_agl_ft < 12.0)
            ? (0.48 + 0.14 * (1.0 - std::max(0.0, est.wheel_agl_ft) / 12.0))
            : 0.48;
    const double rud_unsat = ff_rud + k_crab * crab_err_deg - 0.12 * est.yaw_rate_dps + decrab_rud_int_;
    const double rud_decrab = std::max(-1.0, std::min(1.0, rud_unsat));
    const bool saturated_same_dir =
        (rud_unsat >= 1.0 && crab_err_deg > 0.0) || (rud_unsat <= -1.0 && crab_err_deg < 0.0);
    const double ki_rud = (est.oat_c >= 34.0) ? 0.44 : 0.28;
    if (blend >= 0.35 && !saturated_same_dir) {
        decrab_rud_int_ =
            std::max(-0.65, std::min(0.65, decrab_rud_int_ + ki_rud * crab_err_deg * dt * blend));
    }

    double target_bank = bank_cmd_deg;
    double target_rud = rud_decrab;
    if (blend < 0.99) {
        const auto l1_out = lateral_.track_line(
            est,
            ctrl,
            dt,
            chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
            L1TrackParams{17.0, 0.90, 115.0, 14.0, GFC_LAT_NAV});
        target_bank = (1.0 - blend) * l1_out.bank_cmd_deg + blend * bank_cmd_deg;
        target_rud = (1.0 - blend) * l1_out.rudder + blend * rud_decrab;
    }

    if (pp_xwind_mode) {
        const double pp_ail = std::max(
            -0.22,
            std::min(
                0.22,
                0.032 * ff_bank_deg - 0.020 * est.roll_rate_dps - 0.024 * cross_m -
                    0.055 * cross_vel_mps));
        const double pp_rud = std::max(-0.42, std::min(0.42, 0.30 * crab_err_deg - 0.045 * est.yaw_rate_dps));
        ctrl.bus.aileron = static_cast<float>(pp_ail);
        ctrl.bus.rudder = static_cast<float>(pp_rud);
        ctrl.guidance.direct_surface_override = 1;
        return;
    }
    if (est.partial_panel_active) {
        const double pp_bank =
            std::max(-3.5, std::min(3.5, ff_bank_deg - 0.28 * cross_m - 0.75 * cross_vel_mps));
        const double pp_rud_gain = contam ? 0.18 : 0.06;
        const double pp_rud =
            std::max(-0.45, std::min(0.45, pp_rud_gain * crab_err_deg - 0.055 * est.yaw_rate_dps));
        (void)lateral_.apply_bank_and_yaw(est, ctrl, dt, pp_bank, 4.0, pp_rud);
        return;
    }

    const double roll_err = target_bank - est.roll_deg;
    decrab_ail_int_ =
        std::max(-0.45, std::min(0.45, decrab_ail_int_ + 0.045 * roll_err * dt * std::max(0.35, blend)));
    const double ail_cmd =
        0.075 * roll_err - 0.016 * est.roll_rate_dps + decrab_ail_int_ - 0.16 * target_rud * blend;
    ctrl.bus.aileron = static_cast<float>(std::max(-0.90, std::min(0.90, ail_cmd)));
    ctrl.bus.rudder = static_cast<float>(std::max(-1.0, std::min(1.0, target_rud)));
    ctrl.guidance.direct_surface_override = 1;
}

void ApproachAndLandingController::step_radar_alt_flare(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt) {
    const double h_ft = std::max(0.0, est.wheel_agl_ft);
    const double w_cross_kt =
        std::abs(est.wind_east_mps * re_ + est.wind_north_mps * rn_) * chart::MPS_TO_KT;
    const double w_along_kt = (est.wind_east_mps * ue_ + est.wind_north_mps * un_) * chart::MPS_TO_KT;

    const bool wet_or_precip_flare =
        (surface_contamination != chart::SurfaceContamination::DRY);
    if (w_cross_kt > 8.0) {
        const double thr_frac = std::max(0.0, std::min(1.0, (h_ft - 2.0) / 14.0));
        double min_propwash_thr = 0.0;
        if (w_along_kt > 4.0) {
            min_propwash_thr = 0.05;
        } else if (w_cross_kt > 10.0) {
            const double base_propwash = (w_cross_kt > 12.5) ? 0.32 : 0.25;
            min_propwash_thr = (h_ft > 0.2) ? base_propwash : 0.10;
        } else {
            min_propwash_thr = (h_ft > 0.8) ? 0.10 : 0.05;
        }
        ctrl.bus.throttle = static_cast<float>(
            std::max(min_propwash_thr, std::min(flare_thr_start_, std::max(0.26, min_propwash_thr)) * thr_frac));
    } else if (field_ops_mode == chart::FieldOpsMode::SOFT_FIELD ||
               (wet_or_precip_flare && field_ops_mode == chart::FieldOpsMode::SHORT_FIELD) ||
               (est.partial_panel_active && (est.airframe_icing_suspected || wet_or_precip_flare))) {
        const double thr_frac = std::max(0.0, std::min(1.0, (h_ft - 1.5) / 14.0));
        ctrl.bus.throttle = static_cast<float>(
            std::max((h_ft > 1.5) ? 0.11 : 0.06, std::min(flare_thr_start_, 0.22) * thr_frac));
    } else if (w_along_kt > 4.0) {
        const double thr_frac = std::max(0.0, std::min(1.0, (h_ft - 14.0) / 6.0));
        ctrl.bus.throttle = static_cast<float>(std::min(flare_thr_start_, 0.14) * thr_frac);
    } else {
        const double thr_frac = std::max(0.0, std::min(1.0, (h_ft - 5.0) / 15.0));
        const double hot_da_propwash =
            (est.oat_c >= 34.0 && w_cross_kt > 3.0 && h_ft > 0.6) ? 0.08 : 0.0;
        ctrl.bus.throttle = static_cast<float>(
            std::max(hot_da_propwash, std::min(flare_thr_start_, 0.22) * thr_frac));
    }

    const bool no_flap_mode =
        (est.flaps_inoperable || (est.bus_voltage_v < 16.0 && !est.avionics_powered)) &&
        est.flaps_deg < 5.0;
    if (no_flap_mode) {
        no_flap_landing_ = true;
    }

    const double xw_excess_kt = std::max(0.0, w_cross_kt - 8.0);
    double td_vs_fpm = 110.0;
    if (w_cross_kt > 9.0) {
        if (est.partial_panel_active) {
            td_vs_fpm = 125.0;
        } else if (no_flap_mode) {
            td_vs_fpm = 190.0 + std::min(25.0, 4.0 * xw_excess_kt);
        } else {
            td_vs_fpm = 139.0 + std::min(15.0, 2.0 * xw_excess_kt);
        }
    } else if (field_ops_mode == chart::FieldOpsMode::SOFT_FIELD) {
        td_vs_fpm = 85.0;
    }
    if (wet_or_precip_flare) {
        td_vs_fpm = std::min(td_vs_fpm, no_flap_mode ? 95.0 : 90.0);
    }
    const double flare_ref_agl_ft =
        (est.partial_panel_active && (est.airframe_icing_suspected || (wet_or_precip_flare && est.flaps_deg < 15.0)))
            ? 30.5
            : ((no_flap_mode && wet_or_precip_flare)
                   ? 26.5
                   : (est.airframe_icing_suspected
                          ? 25.5
                          : (wet_or_precip_flare ? 27.5 : FLARE_START_AGL_FT)));
    const double vs_target_fpm = -(td_vs_fpm + (350.0 - td_vs_fpm) * (h_ft / flare_ref_agl_ft));
    const double vs_meas_fpm = est.radar_alt_valid ? est.flare_vs_fpm : est.vsi_fpm;
    const double vs_err_fpm = vs_target_fpm - vs_meas_fpm;

    const double progress = std::max(0.0, std::min(1.0, 1.0 - h_ft / flare_ref_agl_ft));
    const double alpha_ff = std::pow(progress, 1.25);
    const double td_pitch_ff =
        no_flap_mode
            ? (wet_or_precip_flare ? 4.45 : 2.8)
            : (((w_cross_kt > 9.5) ? (wet_or_precip_flare ? 3.75 : 2.45)
                                   : ((est.flaps_deg > 22.0) ? (wet_or_precip_flare ? 4.10 : 3.8) : 4.2)) -
               std::min(0.35, 0.05 * xw_excess_kt));
    const double pitch_ff = (1.0 - alpha_ff) * flare_pitch_cmd_ + alpha_ff * td_pitch_ff;

    const double ki_vs = wet_or_precip_flare ? 0.0175 : (no_flap_mode ? 0.0085 : 0.0095);
    const double vs_err_int =
        (h_ft < 6.0 && vs_err_fpm < 0.0 && vs_meas_fpm < -50.0 && w_cross_kt > 9.0 && !no_flap_mode)
            ? 0.72 * vs_err_fpm
            : vs_err_fpm;
    flare_vs_int_ = std::max(
        -0.5,
        std::min(no_flap_mode ? (wet_or_precip_flare ? 4.6 : 3.5) : (wet_or_precip_flare ? 4.4 : 3.8),
                 flare_vs_int_ + (ki_vs * vs_err_int) * dt));
    const double kp_gain =
        (vs_err_fpm > 0.0 && (wet_or_precip_flare || (w_cross_kt > 9.0 && !no_flap_mode)))
            ? (no_flap_mode && wet_or_precip_flare ? 0.038 : 0.032)
            : 0.010;
    const double kp_term = std::max(-1.6, std::min(no_flap_mode ? 3.2 : 4.2, kp_gain * vs_err_fpm));

    const double min_flare_pitch = std::max(
        -1.0,
        (2.2 - std::min(no_flap_mode ? 0.8 : 0.5, (no_flap_mode ? 0.14 : 0.08) * xw_excess_kt)) -
            0.16 * h_ft);
    double max_flare_pitch = no_flap_mode ? 6.8 : ((w_cross_kt > 9.5) ? 6.2 : 8.4);
    if (est.stall_warning) {
        max_flare_pitch = 4.5;
    }
    const double pitch_cmd =
        std::max(min_flare_pitch, std::min(max_flare_pitch, pitch_ff + flare_vs_int_ + kp_term));

    const double pitch_err = pitch_cmd - est.pitch_deg;
    if (est.partial_panel_active) {
        double ele_cmd = 0.0;
        double ele_max = 0.38;
        double stall_cap = 0.12;
        if (est.airframe_icing_suspected || est.flaps_deg < 15.0) {
            flare_ele_int_ = std::max(
                0.0,
                std::min(
                    wet_or_precip_flare ? 0.50 : 0.45,
                    flare_ele_int_ + (wet_or_precip_flare ? 0.00042 : 0.00035) * vs_err_fpm * dt));
            const double ele_ff =
                (wet_or_precip_flare ? 0.175 : 0.145) + (wet_or_precip_flare ? 0.39 : 0.35) * alpha_ff;
            ele_cmd = ele_ff + (wet_or_precip_flare ? 0.00052 : 0.00044) * vs_err_fpm + flare_ele_int_;
            ele_max = wet_or_precip_flare ? 0.62 : 0.56;
            stall_cap = 0.25;
        } else if (w_cross_kt > 9.0) {
            flare_ele_int_ = std::max(0.0, std::min(0.36, flare_ele_int_ + 0.00024 * vs_err_fpm * dt));
            const double ele_ff = 0.04 + 0.25 * alpha_ff;
            ele_cmd = ele_ff + 0.00032 * vs_err_fpm + flare_ele_int_;
            ele_max = 0.44;
            stall_cap = 0.14;
        } else {
            flare_ele_int_ = std::max(0.0, std::min(0.30, flare_ele_int_ + 0.00018 * vs_err_fpm * dt));
            const double ele_ff = 0.03 + 0.21 * alpha_ff;
            ele_cmd = ele_ff + 0.00024 * vs_err_fpm + flare_ele_int_;
        }
        if (est.stall_warning) {
            ele_cmd = std::min(ele_cmd, stall_cap);
        }
        ctrl.bus.elevator = static_cast<float>(std::max(-0.02, std::min(ele_max, ele_cmd)));
        return;
    }

    flare_ele_int_ = std::max(-0.50, std::min(0.65, flare_ele_int_ + 0.075 * pitch_err * dt));
    const double ele_kp = (pitch_err > 0.0 && w_cross_kt > 9.0 && !no_flap_mode) ? 0.125 : 0.085;
    const double ele_cmd = ele_kp * pitch_err - 0.022 * est.pitch_rate_dps + flare_ele_int_;
    ctrl.bus.elevator = static_cast<float>(std::max(-0.45, std::min(0.85, ele_cmd)));
}

ApproachStatus ApproachAndLandingController::step_go_around(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    double along_m,
    double cross_m,
    double gs_err_ft,
    double crab_deg) {
    if (!go_around_init_) {
        go_around_init_ = true;
        tecs_.reset(1.0, std::max(5.0, est.pitch_deg), ctrl.bus.elevator_trim);
        lateral_.reset();
    }

    ctrl.bus.carb_heat = 0;
    ctrl.bus.throttle = 1.0f;
    ctrl.bus.left_brake = 0.0f;
    ctrl.bus.right_brake = 0.0f;

    if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered)) {
        if (ctrl.bus.flaps_detent_deg >= 30) {
            ctrl.bus.flaps_detent_deg = 20;
        } else if (ctrl.bus.flaps_detent_deg >= 20 && est.ias_kt >= 58.0 &&
                   (go_around_reason_ == GoAroundReason::WIND_SHEAR_ESCAPE || est.vsi_fpm > 50.0)) {
            ctrl.bus.flaps_detent_deg = 10;
        } else if (ctrl.bus.flaps_detent_deg >= 10 && est.ias_kt >= 66.0 && est.wheel_agl_ft >= 120.0) {
            ctrl.bus.flaps_detent_deg = 0;
        }
    }

    double target_ias = (est.wheel_agl_ft < 100.0) ? 62.0 : 76.0;
    if (est.flaps_deg > 12.0) {
        target_ias = std::min(target_ias, 74.0);
    }
    const bool is_ws = (go_around_reason_ == GoAroundReason::WIND_SHEAR_ESCAPE);
    const bool ws_low = is_ws && (est.stall_warning || est.ias_kt < 58.0);
    (void)tecs_.step(
        est,
        ctrl,
        dt,
        TecsTargets{
            target_ias,
            airport.elevation_ft + airport.pattern_altitude_agl_ft,
            std::nullopt,
            TecsLimits{ws_low ? 100.0 : 200.0, 850.0, ws_low ? 0.0 : 2.0, is_ws ? 11.0 : 12.0, 1.0, 1.0},
            EngineCondition::OPERATING,
            TecsPriority::SPEED_PRIORITY,
            GFC_VERT_NONE});

    const double ga_max_bank = (is_ws && est.wheel_agl_ft < 250.0) ? 8.0 : 15.0;
    (void)lateral_.track_line(
        est,
        ctrl,
        dt,
        chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
        L1TrackParams{12.0, 0.90, 75.0, ga_max_bank, GFC_LAT_NAV});

    const bool done = est.wheel_agl_ft >= 450.0 && est.vsi_fpm > 100.0 &&
                      ((ctrl.bus.flaps_detent_deg == 0 && est.flaps_deg < 2.0) || est.flaps_inoperable);
    return ApproachStatus{
        ApproachSubphase::GO_AROUND,
        along_m,
        cross_m,
        gs_err_ft,
        est.wheel_agl_ft,
        est.ias_kt,
        crab_deg,
        false,
        go_around_reason_,
        false,
        done,
        false,
    };
}

ApproachStatus ApproachAndLandingController::step_rollout(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    double along_m,
    double cross_m,
    double rwy_hdg,
    double gs_err_ft,
    double crab_deg) {
    ctrl.bus.throttle = 0.0f;
    ctrl.bus.carb_heat = 0;
    if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered)) {
        ctrl.bus.flaps_detent_deg = 0;
    }
    ctrl.bus.elevator_trim = 0.0f;

    const bool is_wet = (surface_contamination == chart::SurfaceContamination::WET);
    const bool is_heavy_contam =
        (surface_contamination != chart::SurfaceContamination::DRY &&
         surface_contamination != chart::SurfaceContamination::WET);

    if (field_ops_mode == chart::FieldOpsMode::SOFT_FIELD) {
        if (est.groundspeed_kt > 42.0) {
            ctrl.bus.elevator = 0.16f;
        } else if (est.groundspeed_kt > 8.0) {
            ctrl.bus.elevator = 0.65f;
        } else {
            ctrl.bus.elevator = 0.50f;
        }
    } else if (is_heavy_contam) {
        if (est.weight_on_wheels && est.groundspeed_kt > 38.0) {
            ctrl.bus.elevator = 0.34f;
        } else if (est.weight_on_wheels && est.groundspeed_kt > 14.0) {
            ctrl.bus.elevator = 0.48f;
        } else {
            ctrl.bus.elevator = 0.08f;
        }
    } else if (field_ops_mode == chart::FieldOpsMode::SHORT_FIELD) {
        if (est.groundspeed_kt > 42.0) {
            ctrl.bus.elevator = 0.08f;
        } else if (est.groundspeed_kt > 12.0) {
            ctrl.bus.elevator = 0.36f;
        } else {
            ctrl.bus.elevator = 0.15f;
        }
    } else if (is_wet) {
        ctrl.bus.elevator = (est.weight_on_wheels && est.groundspeed_kt > 14.0) ? 0.42f : 0.08f;
    } else if (flare_ele_int_ < -0.15) {
        ctrl.bus.elevator = static_cast<float>(std::max(-0.35, std::min(-0.04, flare_ele_int_)));
    } else if (no_flap_landing_) {
        ctrl.bus.elevator = (!est.weight_on_wheels && est.pitch_deg > 1.5) ? -0.04f : -0.02f;
    } else {
        ctrl.bus.elevator = (est.groundspeed_kt > 25.0) ? 0.08f : 0.0f;
    }

    const double w_cross_mps = est.wind_east_mps * re_ + est.wind_north_mps * rn_;
    ctrl.bus.aileron = static_cast<float>(
        std::max(-0.55, std::min(0.55, -0.06 * w_cross_mps - 0.03 * est.roll_deg)));

    const double v_mps = std::max(3.0, est.groundspeed_mps);
    const double ct_corr =
        std::max(-22.0, std::min(22.0, std::atan2(1.30 * cross_m, v_mps + 3.5) * chart::RAD_TO_DEG));
    const double steer_err = chart::heading_diff_deg(rwy_hdg, est.heading_true_deg) - ct_corr;
    rollout_rud_int_ = std::max(-0.50, std::min(0.50, rollout_rud_int_ + 0.025 * steer_err * dt));
    const double rud_scale = 1.0 / (1.0 + 0.012 * std::max(0.0, est.groundspeed_kt));
    const double rud_cmd = (0.120 * steer_err - 0.024 * est.yaw_rate_dps) * rud_scale + rollout_rud_int_;
    ctrl.bus.rudder = static_cast<float>(std::max(-1.0, std::min(1.0, rud_cmd)));

    const bool is_ice_contam =
        (surface_contamination == chart::SurfaceContamination::ICE ||
         surface_contamination == chart::SurfaceContamination::WET_ICE);
    const double eff_exit_speed_kt =
        is_ice_contam ? 4.8 : (is_heavy_contam ? 6.8 : ROLLOUT_EXIT_SPEED_KT);
    const bool stopped_for_exit =
        est.groundspeed_kt <= eff_exit_speed_kt &&
        (est.valid_position || est.pitot_blocked || est.raw_pitot_ias_kt <= 12.0);
    double brk = 0.0;
    antiskid_active_ = false;
    if (!stopped_for_exit) {
        if (is_heavy_contam) {
            antiskid_active_ = true;
            const auto fp = chart::resolve_surface_friction(
                runway.surface, surface_contamination, est.groundspeed_kt);
            const double mu_ratio = std::clamp(fp.static_friction / 0.80, 0.06, 1.0);
            double brk_cap = std::clamp(0.08 + 0.76 * mu_ratio, 0.12, 0.72);
            if ((surface_contamination == chart::SurfaceContamination::STANDING_WATER ||
                 surface_contamination == chart::SurfaceContamination::SLUSH) &&
                est.groundspeed_kt > 38.0) {
                const double hydro_f = std::clamp((est.groundspeed_kt - 38.0) / 14.0, 0.0, 1.0);
                brk_cap = std::min(brk_cap, 0.12 + (1.0 - hydro_f) * 0.30);
            }
            const double skid_relief =
                1.0 - std::clamp((std::abs(est.yaw_rate_dps) - 2.5) * 0.15, 0.0, 0.65);
            const double raw_brk =
                (0.18 + 0.011 * std::max(0.0, est.groundspeed_kt - eff_exit_speed_kt));
            brk = std::clamp(std::min(brk_cap, raw_brk) * skid_relief, 0.06, brk_cap);
        } else if (field_ops_mode == chart::FieldOpsMode::SOFT_FIELD) {
            brk = std::min(0.22, std::max(0.05, 0.008 * (est.groundspeed_kt - ROLLOUT_EXIT_SPEED_KT)));
        } else if (is_wet) {
            brk = std::min(0.58, 0.30 + 0.014 * (est.groundspeed_kt - ROLLOUT_EXIT_SPEED_KT));
        } else if (field_ops_mode == chart::FieldOpsMode::SHORT_FIELD) {
            brk = std::min(0.90, 0.62 + 0.018 * (est.groundspeed_kt - ROLLOUT_EXIT_SPEED_KT));
        } else if (no_flap_landing_) {
            brk = std::min(
                0.88,
                std::max(0.68, 0.78 * (0.72 + 0.015 * (est.groundspeed_kt - ROLLOUT_EXIT_SPEED_KT))));
        } else {
            brk = std::min(0.85, 0.38 + 0.024 * (est.groundspeed_kt - ROLLOUT_EXIT_SPEED_KT));
        }
    } else {
        brk = 0.0;
        subphase_ = ApproachSubphase::EXIT_READY;
    }

    ctrl.bus.left_brake = static_cast<float>(brk);
    ctrl.bus.right_brake = static_cast<float>(brk);
    ctrl.guidance.direct_surface_override = 1;

    return ApproachStatus{
        subphase_,
        along_m,
        cross_m,
        gs_err_ft,
        est.wheel_agl_ft,
        est.ias_kt,
        crab_deg,
        gate_passed_,
        go_around_reason_,
        subphase_ == ApproachSubphase::EXIT_READY,
        false,
        antiskid_active_,
    };
}

}  // namespace leftseat::pilot::control
