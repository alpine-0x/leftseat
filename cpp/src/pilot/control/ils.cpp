#include "leftseat/pilot/control/ils.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/planner.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

IlsApproachController::IlsApproachController(
    const chart::Airport& airport_in,
    const std::string& runway_end_id_in,
    const std::optional<chart::IlsApproach>& ils_in,
    TECSController& tecs,
    L1LateralController& lateral,
    const chart::GeoPosition& iaf_pos,
    double approach_mixture_in,
    chart::SurfaceContamination surface_contamination_in)
    : airport(airport_in),
      runway_end_id(runway_end_id_in),
      ils(ils_in),
      runway(airport_in.get_runway_by_end(runway_end_id_in).runway),
      thr(airport_in.get_runway_by_end(runway_end_id_in).thr),
      opp(airport_in.get_runway_by_end(runway_end_id_in).opp),
      course_true_deg(ils_in.has_value() ? ils_in->course_true_deg : thr.heading_true_deg),
      glideslope_deg(ils_in.has_value() ? ils_in->glideslope_deg : 3.0),
      iaf_lat_deg(iaf_pos.lat_deg),
      iaf_lon_deg(iaf_pos.lon_deg),
      iaf_alt_msl_ft(iaf_pos.alt_msl_ft),
      approach_mixture(std::max(0.55, std::min(1.0, approach_mixture_in))),
      surface_contamination(surface_contamination_in),
      tecs_(tecs),
      lateral_(lateral) {
    const auto c1 = airport.latlon_to_enu(chart::LatLon{thr.lat_deg, thr.lon_deg});
    const auto c2 = airport.latlon_to_enu(chart::LatLon{opp.lat_deg, opp.lon_deg});
    const auto c_iaf = airport.latlon_to_enu(chart::LatLon{iaf_lat_deg, iaf_lon_deg});
    e1_ = c1.east_m;
    n1_ = c1.north_m;
    e2_ = c2.east_m;
    n2_ = c2.north_m;
    iaf_e_ = c_iaf.east_m;
    iaf_n_ = c_iaf.north_m;
    auto [iaf_a, iaf_c] = runway.local_frame(chart::LocalFrameQuery{
        runway_end_id,
        chart::LatLon{iaf_lat_deg, iaf_lon_deg},
        chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}}});
    iaf_along_m_ = iaf_a;
    iaf_cross_m_ = iaf_c;
}

void IlsApproachController::resequence_after_go_around(double cross_m) noexcept {
    subphase_ = IlsSubphase::IAF_ENROUTE;
    missed_approach_outbound_ = true;
    missed_approach_side_ = (cross_m < -50.0) ? -1.0 : 1.0;
    loc_captured_ = false;
    gs_captured_ = false;
    prev_loc_dots_ = 0.0;
    loc_dot_rate_ = 0.0;
    loc_int_ = 0.0;
    pp_roll_int_ = 0.0;
    final_ctrl_.reset();
    lateral_.reset();
}

void IlsApproachController::reset() noexcept {
    subphase_ = IlsSubphase::IAF_ENROUTE;
    missed_approach_outbound_ = false;
    missed_approach_side_ = 1.0;
    loc_captured_ = false;
    gs_captured_ = false;
    prev_loc_dots_ = 0.0;
    loc_dot_rate_ = 0.0;
    loc_int_ = 0.0;
    pp_roll_int_ = 0.0;
    final_ctrl_.reset();
    max_abs_loc_dots_on_beam_ = 0.0;
    max_abs_gs_dots_on_beam_ = 0.0;
}

IlsApproachStatus IlsApproachController::step(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    ApproachAtcDirectives atc) {
    dt = std::max(1e-4, dt);

    if (ils.has_value()) {
        ctrl.bus.nav_freq_mhz = static_cast<float>(ils->freq_mhz);
        ctrl.bus.obs_deg = static_cast<float>(ils->course_mag_deg);
    }
    ctrl.bus.parking_brake = 0;
    ctrl.bus.mixture = static_cast<float>(approach_mixture);

    const auto ac_ll = airport.enu_to_latlon(chart::EnuCoord{est.east_m, est.north_m});
    auto [along_m, cross_m] = runway.local_frame(chart::LocalFrameQuery{
        runway_end_id,
        ac_ll,
        chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}}});

    const double est_airport_oat_c =
        est.oat_c + 0.0019812 * std::max(0.0, est.alt_msl_ft - thr.elevation_ft);
    const double cold_corr_ft = compute_cold_temp_altitude_correction_ft(
        est_airport_oat_c, std::max(0.0, iaf_alt_msl_ft - thr.elevation_ft), thr.elevation_ft);
    const bool cold_corr_active = (est_airport_oat_c <= 0.0) && (cold_corr_ft >= 10.0);
    const double eff_iaf_alt_ft =
        iaf_alt_msl_ft + (cold_corr_active ? cold_corr_ft : 0.0);

    const ApproachAtcDirectives final_atc{
        atc.allow_go_around, atc.atc_go_around, AtcHoldDirective::NONE};
    if (subphase_ == IlsSubphase::FINAL_LANDING) {
        final_ctrl_->surface_contamination = surface_contamination;
        const auto app_st =
            final_ctrl_->step(est, ctrl, dt, adsb_targets, final_atc);
        if (app_st.exit_ready) {
            subphase_ = IlsSubphase::EXIT_READY;
        } else if (app_st.subphase == ApproachSubphase::GO_AROUND) {
            if (app_st.go_around_complete) {
                resequence_after_go_around(cross_m);
            } else {
                subphase_ = IlsSubphase::GO_AROUND;
            }
        }
        return IlsApproachStatus{
            subphase_,
            along_m,
            cross_m,
            est.ils_loc_dots,
            est.ils_gs_dots,
            loc_captured_,
            gs_captured_,
            est.wheel_agl_ft,
            app_st.exit_ready,
            subphase_ == IlsSubphase::GO_AROUND,
            cold_corr_active,
            app_st,
        };
    }

    if (subphase_ == IlsSubphase::EXIT_READY) {
        final_ctrl_->surface_contamination = surface_contamination;
        const auto app_st =
            final_ctrl_->step(est, ctrl, dt, adsb_targets, final_atc);
        return IlsApproachStatus{
            subphase_,
            along_m,
            cross_m,
            est.ils_loc_dots,
            est.ils_gs_dots,
            loc_captured_,
            gs_captured_,
            est.wheel_agl_ft,
            app_st.exit_ready,
            false,
            cold_corr_active,
            app_st,
        };
    }

    if (subphase_ == IlsSubphase::GO_AROUND) {
        final_ctrl_->surface_contamination = surface_contamination;
        const auto app_st =
            final_ctrl_->step(est, ctrl, dt, adsb_targets, final_atc);
        if (app_st.go_around_complete) {
            resequence_after_go_around(cross_m);
        }
        return IlsApproachStatus{
            subphase_,
            along_m,
            cross_m,
            est.ils_loc_dots,
            est.ils_gs_dots,
            loc_captured_,
            gs_captured_,
            est.wheel_agl_ft,
            false,
            subphase_ == IlsSubphase::GO_AROUND,
            cold_corr_active,
            app_st,
        };
    }

    const double max_bank = est.partial_panel_active ? 15.0 : 20.0;
    const double crs_true = course_true_deg;
    const double hdg_diff_to_crs = std::abs(chart::heading_diff_deg(crs_true, est.track_true_deg));

    const double dist_iaf_m = chart::distance_m(
        ac_ll, chart::LatLon{iaf_lat_deg, iaf_lon_deg});
    const bool in_approach_sector =
        (along_m >= -26000.0 && along_m <= -2200.0) && (std::abs(cross_m) <= 2800.0);

    const double iaf_agl_ft = std::max(600.0, iaf_alt_msl_ft - (thr.elevation_ft + 4.4));
    const double gs_intercept_dist_m =
        iaf_agl_ft / (std::tan(glideslope_deg * chart::DEG_TO_RAD) * chart::FT_PER_M);
    const double outbound_dist_m =
        std::min(16000.0, std::max(std::abs(iaf_along_m_), gs_intercept_dist_m) + 1200.0);
    const double turn_along_m = -outbound_dist_m;
    const double turn_offset_m =
        (est.partial_panel_active ? 1350.0 : 1050.0) * missed_approach_side_;

    if (subphase_ == IlsSubphase::IAF_ENROUTE) {
        bool reached_reintercept = false;
        if (missed_approach_outbound_) {
            reached_reintercept = (along_m <= turn_along_m + 250.0) ||
                                  (dist_iaf_m <= 1400.0 && hdg_diff_to_crs <= 75.0);
        } else {
            const bool early_loc_intercept = est.ils_valid && std::abs(est.ils_loc_dots) < 3.2 &&
                                             in_approach_sector && hdg_diff_to_crs < 75.0;
            reached_reintercept = early_loc_intercept || (dist_iaf_m <= 1400.0);
        }
        if (reached_reintercept) {
            subphase_ = IlsSubphase::LOC_CAPTURE;
            missed_approach_outbound_ = false;
            prev_loc_dots_ = est.ils_loc_dots;
            loc_dot_rate_ = 0.0;
            loc_int_ = 0.0;
        }
    }

    if (subphase_ == IlsSubphase::LOC_CAPTURE) {
        if ((est.ils_valid && std::abs(est.ils_loc_dots) <= 1.2 && hdg_diff_to_crs <= 28.0) ||
            (along_m > -4500.0 && std::abs(cross_m) < 400.0 && hdg_diff_to_crs <= 45.0)) {
            loc_captured_ = true;
            subphase_ = IlsSubphase::ILS_TRACK;
        }
    }

    if (est.ils_valid) {
        const double raw_ldot = (est.ils_loc_dots - prev_loc_dots_) / dt;
        prev_loc_dots_ = est.ils_loc_dots;
        loc_dot_rate_ += (dt / (0.45 + dt)) * (std::max(-3.0, std::min(3.0, raw_ldot)) - loc_dot_rate_);
    }

    if (subphase_ == IlsSubphase::LOC_CAPTURE || subphase_ == IlsSubphase::ILS_TRACK) {
        if (ils.has_value() && est.ils_gs_valid) {
            const bool loc_aligned =
                (!est.ils_valid) || (std::abs(est.ils_loc_dots) <= 2.5 && hdg_diff_to_crs <= 45.0);
            if (!gs_captured_ && loc_aligned && est.ils_gs_dots <= 0.35 && along_m >= -15000.0) {
                gs_captured_ = true;
                subphase_ = IlsSubphase::ILS_TRACK;
                loc_captured_ = true;
            }
        } else if (!ils.has_value() && !gs_captured_ && along_m >= -8500.0 &&
                   std::abs(cross_m) <= 600.0 && hdg_diff_to_crs <= 45.0) {
            const double dist_aim_v = std::max(0.0, 80.0 - along_m);
            const double gs_alt_v =
                thr.elevation_ft + 4.4 +
                dist_aim_v * std::tan(glideslope_deg * chart::DEG_TO_RAD) * chart::FT_PER_M;
            if (est.alt_msl_ft >= gs_alt_v - 120.0) {
                gs_captured_ = true;
                subphase_ = IlsSubphase::ILS_TRACK;
                loc_captured_ = true;
            }
        }
    }

    if (subphase_ == IlsSubphase::ILS_TRACK && est.ils_valid && along_m >= -9000.0 && along_m <= -1800.0) {
        max_abs_loc_dots_on_beam_ = std::max(max_abs_loc_dots_on_beam_, std::abs(est.ils_loc_dots));
        if (gs_captured_ && est.ils_gs_valid) {
            max_abs_gs_dots_on_beam_ = std::max(max_abs_gs_dots_on_beam_, std::abs(est.ils_gs_dots));
        }
    }

    if (subphase_ == IlsSubphase::IAF_ENROUTE) {
        double brg_to_iaf = 0.0;
        if (missed_approach_outbound_) {
            const auto pt_e = runway.enu_from_local(
                runway_end_id,
                chart::RunwayLocalCoord{turn_along_m, turn_offset_m},
                chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}});
            const auto pt_ll = airport.enu_to_latlon(pt_e);
            brg_to_iaf = chart::bearing_deg(chart::GeoSegment2D{ac_ll, pt_ll});
        } else {
            brg_to_iaf = chart::bearing_deg(chart::GeoSegment2D{
                ac_ll, chart::LatLon{iaf_lat_deg, iaf_lon_deg}});
        }
        (void)lateral_.track_heading(
            est, ctrl, dt, brg_to_iaf, HeadingReference::GROUND_TRACK, max_bank);
        const double target_alt = eff_iaf_alt_ft;
        double enroute_ias =
            (missed_approach_outbound_ && est.alt_msl_ft < target_alt - 150.0) ? 80.0 : 90.0;
        if (est.flaps_deg > 12.0) {
            enroute_ias = std::min(enroute_ias, 75.0);
        } else if (est.flaps_deg > 2.0) {
            enroute_ias = std::min(enroute_ias, 98.0);
        }
        if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered)) {
            ctrl.bus.flaps_detent_deg = 0;
        }
        ctrl.bus.carb_heat = (est.alt_msl_ft > target_alt + 250.0) ? 1 : 0;
        ctrl.bus.landing_light = 0;
        (void)tecs_.step(
            est,
            ctrl,
            dt,
            TecsTargets{
                enroute_ias,
                target_alt,
                std::nullopt,
                TecsLimits{-550.0, 550.0, -6.0, 9.0, 0.0, 1.0},
                EngineCondition::OPERATING,
                TecsPriority::BALANCED,
                GFC_VERT_NONE});
    } else {
        if (est.ils_valid && std::abs(est.ils_loc_dots) < 4.9 && along_m < -400.0) {
            const double dist_scale = std::max(0.62, std::min(1.0, std::abs(along_m) / 5000.0));
            if (std::abs(est.ils_loc_dots) < 1.8) {
                loc_int_ = std::max(-7.5, std::min(7.5, loc_int_ + 0.65 * est.ils_loc_dots * dt));
            }
            double delta_trk =
                (14.5 * dist_scale) * est.ils_loc_dots + (16.0 * dist_scale) * loc_dot_rate_ + loc_int_;
            const double max_intercept = loc_captured_ ? 18.0 : 30.0;
            delta_trk = std::max(-max_intercept, std::min(max_intercept, delta_trk));
            const double target_trk = chart::wrap_360(crs_true + delta_trk);
            const auto lat_out = lateral_.track_heading(
                est, ctrl, dt, target_trk, HeadingReference::GROUND_TRACK, max_bank, GFC_LAT_LOC);
            if (est.partial_panel_active && !est.weight_on_wheels) {
                const double v_mps = std::max({24.0, est.ias_mps, est.groundspeed_mps});
                const double phi_cmd = std::max(-15.0, std::min(15.0, lat_out.bank_cmd_deg));
                const double omega_cmd = std::max(
                    -4.0,
                    std::min(4.0, std::tan(phi_cmd * chart::DEG_TO_RAD) * chart::G_MPS2 / v_mps * chart::RAD_TO_DEG));
                const double omega_meas =
                    std::tan(est.roll_deg * chart::DEG_TO_RAD) * chart::G_MPS2 / v_mps * chart::RAD_TO_DEG;
                const double omega_err = omega_cmd - omega_meas;
                ctrl.bus.aileron =
                    static_cast<float>(std::max(-0.28, std::min(0.28, ctrl.bus.aileron + 0.008 * omega_err)));
            }
        } else {
            (void)lateral_.track_line(
                est,
                ctrl,
                dt,
                chart::EnuSegment{{e1_, n1_}, {e2_, n2_}},
                L1TrackParams{
                    est.partial_panel_active ? 22.0 : 18.0,
                    0.92,
                    150.0,
                    max_bank,
                    GFC_LAT_LOC});
        }

        auto [ue, un] = chart::heading_to_unit_en(crs_true);
        const double re = un;
        const double rn = -ue;
        const double w_cross_kt =
            std::abs(est.wind_east_mps * re + est.wind_north_mps * rn) * chart::MPS_TO_KT;
        const int max_flaps =
            (est.airframe_icing_suspected || w_cross_kt > 10.0) ? 10 : ((w_cross_kt > 7.0) ? 20 : 30);

        ctrl.bus.landing_light = 1;
        ctrl.bus.carb_heat = (est.wheel_agl_ft > 180.0) ? 1 : 0;

        if (gs_captured_) {
            const bool can_command_flaps =
                (!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered);
            if (can_command_flaps) {
                if (est.airframe_icing_suspected && ctrl.bus.flaps_detent_deg > 10) {
                    ctrl.bus.flaps_detent_deg = 10;
                }
                int target_flaps = static_cast<int>(ctrl.bus.flaps_detent_deg);
                if (along_m > -5500.0 && est.ias_kt < 78.0) {
                    target_flaps = max_flaps;
                } else if (along_m > -8500.0 && est.ias_kt < 80.0) {
                    target_flaps = std::min(20, max_flaps);
                } else if (est.ias_kt < 98.0) {
                    target_flaps = std::min(10, max_flaps);
                }
                ctrl.bus.flaps_detent_deg =
                    static_cast<std::uint8_t>(std::max<int>(ctrl.bus.flaps_detent_deg, target_flaps));
                if (est.ias_kt > 82.5 && ctrl.bus.flaps_detent_deg > 10) {
                    ctrl.bus.flaps_detent_deg = 10;
                }
            }

            const bool no_flap_mode = (!can_command_flaps) && est.flaps_deg < 5.0;
            double target_ias = (along_m > -5500.0) ? (no_flap_mode ? 72.0 : 66.0)
                                                    : (no_flap_mode ? 78.0 : 74.0);
            target_ias += (est.airframe_icing_suspected ? 8.0 : 0.0) +
                          std::min(6.0, 0.5 * std::max(0.0, w_cross_kt - 5.0));
            if (est.flaps_deg > 12.0) {
                target_ias = std::min(target_ias, 75.0);
            }

            const double vg_fpm = std::max(2600.0, est.groundspeed_mps * chart::FT_PER_M * 60.0);
            const double nominal_gs_vs = -vg_fpm * std::tan(glideslope_deg * chart::DEG_TO_RAD);
            double vs_cmd = 0.0;
            if (ils.has_value() && est.ils_gs_valid) {
                const double gs_corr_fpm = std::max(-280.0, std::min(280.0, 135.0 * est.ils_gs_dots));
                vs_cmd = std::max(-720.0, std::min(150.0, nominal_gs_vs + gs_corr_fpm));
            } else {
                const double dist_aim = std::max(0.0, 80.0 - along_m);
                const double gs_alt =
                    thr.elevation_ft + 4.4 +
                    dist_aim * std::tan(glideslope_deg * chart::DEG_TO_RAD) * chart::FT_PER_M;
                vs_cmd = std::max(-720.0, std::min(150.0, nominal_gs_vs - 4.0 * (est.alt_msl_ft - gs_alt)));
            }

            (void)tecs_.step(
                est,
                ctrl,
                dt,
                TecsTargets{
                    target_ias,
                    std::nullopt,
                    vs_cmd,
                    TecsLimits{-720.0, 200.0, -6.5, 8.0, 0.0, 0.95},
                    EngineCondition::OPERATING,
                    TecsPriority::BALANCED,
                    GFC_VERT_GS});
        } else {
            if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered) &&
                est.ias_kt < 98.0) {
                ctrl.bus.flaps_detent_deg =
                    static_cast<std::uint8_t>(std::max<int>(ctrl.bus.flaps_detent_deg, 10));
            }
            const double hold_ias =
                ((est.flaps_deg > 12.0) ? 75.0 : 80.0) + (est.airframe_icing_suspected ? 8.0 : 0.0);
            (void)tecs_.step(
                est,
                ctrl,
                dt,
                TecsTargets{
                    hold_ias,
                    eff_iaf_alt_ft,
                    std::nullopt,
                    TecsLimits{-500.0, 450.0, -5.5, 8.5, 0.0, 1.0},
                    EngineCondition::OPERATING,
                    TecsPriority::BALANCED,
                    GFC_VERT_NONE});
        }

        if (along_m >= HANDOFF_ALONG_M ||
            (est.radar_alt_valid && est.wheel_agl_ft <= 340.0 && along_m > -3500.0)) {
            subphase_ = IlsSubphase::FINAL_LANDING;
            final_ctrl_ = std::make_unique<ApproachAndLandingController>(
                airport,
                runway_end_id,
                tecs_,
                lateral_,
                approach_mixture,
                chart::FieldOpsMode::NORMAL,
                surface_contamination);
        }
    }

    return IlsApproachStatus{
        subphase_,
        along_m,
        cross_m,
        est.ils_loc_dots,
        est.ils_gs_dots,
        loc_captured_,
        gs_captured_,
        est.wheel_agl_ft,
        false,
        false,
        cold_corr_active,
        std::nullopt,
    };
}

}  // namespace leftseat::pilot::control
