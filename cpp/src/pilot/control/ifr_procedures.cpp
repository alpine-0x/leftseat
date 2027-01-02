#include "leftseat/pilot/control/ifr_procedures.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/planner.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>

namespace leftseat::pilot::control {

namespace {

chart::ApproachFix resolve_fix(
    const chart::InstrumentApproachProcedure& proc,
    chart::ApproachFixRole role,
    std::size_t fallback_idx) {
    if (const auto* f = proc.fix_by_role(role)) {
        return *f;
    }
    if (!proc.final_legs.empty()) {
        return proc.final_legs[std::min(fallback_idx, proc.final_legs.size() - 1)];
    }
    return chart::ApproachFix{};
}

IfrActiveMode mode_from_approach_type(chart::ApproachType t) noexcept {
    switch (t) {
    case chart::ApproachType::RNAV_LPV:
        return IfrActiveMode::RNAV_LPV;
    case chart::ApproachType::RNAV_LNAV:
        return IfrActiveMode::RNAV_LNAV;
    case chart::ApproachType::VOR_DME:
        return IfrActiveMode::VOR_DME;
    case chart::ApproachType::ILS:
        return IfrActiveMode::RNAV_LPV;
    }
    return IfrActiveMode::RNAV_LPV;
}

chart::NavCdiSource cdi_source_from_rnav_mode(chart::RnavGuidanceMode m) noexcept {
    switch (m) {
    case chart::RnavGuidanceMode::LPV:
        return chart::NavCdiSource::LPV;
    case chart::RnavGuidanceMode::LNAV:
        return chart::NavCdiSource::LNAV;
    case chart::RnavGuidanceMode::TERM:
        return chart::NavCdiSource::GPS;
    }
    return chart::NavCdiSource::GPS;
}

}  // namespace

InstrumentProcedureController::InstrumentProcedureController(
    const chart::Airport& airport_in,
    const chart::InstrumentApproachProcedure& procedure_in,
    TECSController& tecs,
    L1LateralController& lateral,
    double approach_mixture_in,
    int hold_at_iaf_circuits_in,
    int missed_hold_circuits_in,
    chart::SurfaceContamination surface_contamination_in)
    : airport(airport_in),
      procedure(procedure_in),
      runway_end_id(procedure_in.runway_end_id),
      runway(airport_in.get_runway_by_end(procedure_in.runway_end_id).runway),
      thr(airport_in.get_runway_by_end(procedure_in.runway_end_id).thr),
      opp(airport_in.get_runway_by_end(procedure_in.runway_end_id).opp),
      approach_mixture(std::max(0.55, std::min(1.0, approach_mixture_in))),
      hold_at_iaf_circuits(std::max(0, hold_at_iaf_circuits_in)),
      missed_hold_circuits(std::max(1, missed_hold_circuits_in)),
      surface_contamination(surface_contamination_in),
      active_mode(mode_from_approach_type(procedure_in.approach_type)),
      tecs_(tecs),
      lateral_(lateral),
      if_fix_(resolve_fix(procedure_in, chart::ApproachFixRole::IF, 0)),
      faf_fix_(resolve_fix(procedure_in, chart::ApproachFixRole::FAF, 1)),
      stepdowns_(procedure_in.stepdown_fixes()),
      map_fix_(resolve_fix(procedure_in, chart::ApproachFixRole::MAP,
                           procedure_in.final_legs.empty() ? 0 : procedure_in.final_legs.size() - 1)) {}

void InstrumentProcedureController::begin_missed_approach() noexcept {
    missed_approach_triggered = true;
    subphase_ = IfrProcedureSubphase::MISSED_APPROACH;
    missed_climb_s_ = 0.0;
    final_ctrl_.reset();
    hold_ctrl_.reset();
    lateral_.reset();
}

void InstrumentProcedureController::enter_final_landing() {
    subphase_ = IfrProcedureSubphase::FINAL_LANDING;
    final_ctrl_ = std::make_unique<ApproachAndLandingController>(
        airport,
        runway_end_id,
        tecs_,
        lateral_,
        approach_mixture,
        chart::FieldOpsMode::NORMAL,
        surface_contamination);
}

std::tuple<bool, bool, bool> InstrumentProcedureController::compute_vor_stepdown_progress(
    const EstimatedState& est) const noexcept {
    const double dme = est.dme_nm;
    const chart::VorToFrom tf = est.vor_to_from;
    if (procedure.vor_to_from_final == chart::VorToFrom::FROM) {
        const double faf_dme = faf_fix_.dme_nm.value_or(0.0);
        bool faf_ok = false;
        if (faf_dme < 0.25) {
            faf_ok = (tf == chart::VorToFrom::FROM) ||
                     (prev_vor_tf_ == chart::VorToFrom::TO && tf == chart::VorToFrom::FROM);
        } else {
            faf_ok = (tf == chart::VorToFrom::FROM) && (dme >= faf_dme - 0.15);
        }
        bool step_ok = true;
        if (!stepdowns_.empty()) {
            const double sd_dme = stepdowns_[0].dme_nm.value_or(faf_dme + 1.2);
            step_ok = (tf == chart::VorToFrom::FROM) && (dme >= sd_dme - 0.10);
        }
        const double map_dme = map_fix_.dme_nm.value_or(faf_dme + 2.5);
        const bool at_map = (tf == chart::VorToFrom::FROM) && (dme >= map_dme - 0.12);
        return {faf_ok, step_ok, at_map};
    }

    const double faf_dme = faf_fix_.dme_nm.value_or(5.0);
    const bool faf_ok = (tf == chart::VorToFrom::FROM) || (dme <= faf_dme + 0.15);
    bool step_ok = true;
    if (!stepdowns_.empty()) {
        const double sd_dme = stepdowns_[0].dme_nm.value_or(2.5);
        step_ok = (tf == chart::VorToFrom::FROM) || (dme <= sd_dme + 0.10);
    }
    const double map_dme = map_fix_.dme_nm.value_or(0.8);
    const bool at_map = (tf == chart::VorToFrom::FROM) || (dme <= map_dme + 0.15);
    return {faf_ok, step_ok, at_map};
}

IfrProcedureStatus InstrumentProcedureController::step(
    const EstimatedState& est,
    PilotControlState& ctrl,
    double dt,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    ApproachAtcDirectives atc) {
    const bool atc_hold_active = (atc.atc_hold_active == AtcHoldDirective::HOLD_ACTIVE);
    const bool atc_go_around = (atc.atc_go_around == AtcGoAroundDirective::GO_AROUND);
    dt = std::max(1e-4, dt);
    const auto& proc = procedure;
    const bool is_vor = (proc.approach_type == chart::ApproachType::VOR_DME);

    if (is_vor && proc.vor_freq_mhz.has_value()) {
        ctrl.bus.nav_freq_mhz = static_cast<float>(*proc.vor_freq_mhz);
        ctrl.bus.obs_deg = static_cast<float>(proc.final_course_mag_deg);
    }

    ctrl.bus.parking_brake = 0;
    ctrl.bus.mixture = static_cast<float>(approach_mixture);

    const chart::LatLon ac_ll{est.lat_deg, est.lon_deg};
    auto [along_m, cross_m] = runway.local_frame(chart::LocalFrameQuery{
        runway_end_id,
        ac_ll,
        chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}}});

    if (active_mode == IfrActiveMode::RNAV_LPV && (!est.gps_waas_lpv_valid)) {
        active_mode = IfrActiveMode::RNAV_LNAV;
        downgraded_to_lnav = true;
        lpv_gp_captured = false;
    }

    if ((!is_vor) && (!est.gps_valid) &&
        (subphase_ == IfrProcedureSubphase::TRANSITION_TO_IAF ||
         subphase_ == IfrProcedureSubphase::COURSE_REVERSAL_HOLD ||
         subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF ||
         subphase_ == IfrProcedureSubphase::FINAL_APPROACH)) {
        rnav_gps_lost_missed = true;
        begin_missed_approach();
    }

    if (!initialized_) {
        initialized_ = true;
        if ((hold_at_iaf_circuits > 0 || atc_hold_active) && proc.iaf_hold.has_value()) {
            selected_iaf_ = chart::ApproachFix{
                proc.iaf_hold->fix_name,
                proc.iaf_hold->fix_lat_deg,
                proc.iaf_hold->fix_lon_deg,
                chart::ApproachFixRole::IAF,
                proc.iaf_hold->min_alt_msl_ft,
                std::nullopt,
            };
        } else {
            selected_iaf_ = proc.select_best_iaf(ac_ll);
        }
        const double hdg_diff =
            std::abs(chart::heading_diff_deg(proc.final_course_true_deg, est.track_true_deg));
        const double d_faf_m = chart::distance_m(
            ac_ll, chart::LatLon{faf_fix_.lat_deg, faf_fix_.lon_deg});
        const double d_if_m = chart::distance_m(
            ac_ll, chart::LatLon{if_fix_.lat_deg, if_fix_.lon_deg});
        if (hold_at_iaf_circuits == 0 && !atc_hold_active) {
            if (is_vor) {
                if (hdg_diff <= 50.0 && d_faf_m <= 16000.0) {
                    subphase_ = IfrProcedureSubphase::INTERMEDIATE_IF_FAF;
                }
            } else if (hdg_diff <= 45.0 && std::abs(cross_m) <= 2200.0 &&
                       along_m >= -20000.0 && along_m <= -3500.0) {
                if (d_faf_m < d_if_m && along_m >= -10500.0) {
                    subphase_ = IfrProcedureSubphase::FINAL_APPROACH;
                    faf_passed_ = true;
                } else {
                    subphase_ = IfrProcedureSubphase::INTERMEDIATE_IF_FAF;
                }
            }
        }
    }

    chart::NavCdiSource nav_cdi_source =
        is_vor ? chart::NavCdiSource::VOR
               : ((active_mode == IfrActiveMode::RNAV_LPV)
                      ? chart::NavCdiSource::LPV
                      : chart::NavCdiSource::LNAV);
    double cdi_dots = 0.0;
    double gp_dots = 0.0;
    bool gp_valid = false;
    if (is_vor) {
        cdi_dots = est.vor_valid ? est.vor_cdi_dots : 0.0;
    } else if (est.gps_valid) {
        const chart::ApproachFixRole leg_role =
            (subphase_ == IfrProcedureSubphase::FINAL_APPROACH)
                ? chart::ApproachFixRole::FINAL
                : chart::ApproachFixRole::IF;
        const double rnav_geom_alt_ft = est.gps_alt_valid ? est.gps_alt_msl_ft : est.alt_msl_ft;
        const chart::LpvCapability lpv_cap =
            (active_mode == IfrActiveMode::RNAV_LPV && est.gps_waas_lpv_valid)
                ? chart::LpvCapability::LPV_ACTIVE
                : chart::LpvCapability::LNAV_ONLY;
        const auto rnav = chart::compute_rnav_guidance(
            proc,
            chart::GeoPosition{ac_ll.lat_deg, ac_ll.lon_deg, rnav_geom_alt_ft},
            leg_role,
            lpv_cap);
        cdi_dots = rnav.cdi_dots;
        gp_dots = rnav.gp_dots;
        gp_valid = rnav.gp_valid;
        nav_cdi_source = cdi_source_from_rnav_mode(rnav.mode);
    }

    const double raw_rate = (cdi_dots - prev_cdi_dots_) / dt;
    prev_cdi_dots_ = cdi_dots;
    cdi_dot_rate_ += (dt / (0.45 + dt)) * (std::max(-3.0, std::min(3.0, raw_rate)) - cdi_dot_rate_);

    const double max_bank = est.partial_panel_active ? 15.0 : 20.0;
    const double est_airport_oat_c =
        est.oat_c + 0.0019812 * std::max(0.0, est.alt_msl_ft - thr.elevation_ft);
    const bool cold_corr_active =
        (est_airport_oat_c <= 0.0) &&
        (compute_cold_temp_altitude_correction_ft(est_airport_oat_c, 1500.0, thr.elevation_ft) >= 10.0);
    auto cold_compensated_alt = [&](double pub_alt_msl_ft) noexcept -> double {
        if (!cold_corr_active) {
            return pub_alt_msl_ft;
        }
        const double corr_ft = compute_cold_temp_altitude_correction_ft(
            est_airport_oat_c,
            std::max(0.0, pub_alt_msl_ft - thr.elevation_ft),
            thr.elevation_ft);
        return pub_alt_msl_ft + corr_ft;
    };

    if (subphase_ == IfrProcedureSubphase::FINAL_LANDING ||
        subphase_ == IfrProcedureSubphase::EXIT_READY) {
        final_ctrl_->surface_contamination = surface_contamination;
        const auto app_st = final_ctrl_->step(
            est,
            ctrl,
            dt,
            adsb_targets,
            ApproachAtcDirectives{
                GoAroundPolicy::ALLOWED,
                atc.atc_go_around,
                AtcHoldDirective::NONE});
        if (app_st.exit_ready) {
            subphase_ = IfrProcedureSubphase::EXIT_READY;
        } else if (app_st.subphase == ApproachSubphase::GO_AROUND) {
            begin_missed_approach();
        }
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            map_fix_.name,
            nav_cdi_source,
            cdi_dots,
            gp_dots,
            gp_valid,
            downgraded_to_lnav,
            missed_approach_triggered,
            missed_hold_complete,
            false,
            "",
            chart::HoldingEntryType::NONE,
            app_st.exit_ready,
            false,
            cold_corr_active,
            app_st,
            std::nullopt,
        };
    }

    if (subphase_ == IfrProcedureSubphase::MISSED_APPROACH) {
        missed_climb_s_ += dt;
        ctrl.bus.carb_heat = 0;
        ctrl.bus.landing_light = 1;
        if ((!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered)) {
            if (est.flaps_deg > 12.0 && missed_climb_s_ >= 1.5) {
                ctrl.bus.flaps_detent_deg = 10;
            } else if (est.ias_kt >= 65.0 && est.wheel_agl_ft >= 250.0) {
                ctrl.bus.flaps_detent_deg = 0;
            }
        }
        const auto& mahp = proc.missed_hold;
        const double mahp_alt = cold_compensated_alt(mahp.min_alt_msl_ft);
        const double climb_ias = (est.flaps_deg > 12.0) ? 74.0 : 76.0;
        (void)tecs_.step(
            est,
            ctrl,
            dt,
            TecsTargets{
                climb_ias,
                mahp_alt,
                std::nullopt,
                TecsLimits{150.0, 750.0, 0.0, 11.5, 0.95, 1.0},
                EngineCondition::OPERATING,
                TecsPriority::SPEED_PRIORITY,
                GFC_VERT_NONE});
        if (est.alt_msl_ft < thr.elevation_ft + 500.0) {
            (void)lateral_.track_heading(
                est, ctrl, dt, proc.final_course_true_deg, HeadingReference::HEADING, 15.0);
        } else {
            subphase_ = IfrProcedureSubphase::MISSED_HOLD;
            hold_ctrl_ = std::make_unique<HoldingPatternController>(
                mahp, airport, tecs_, lateral_, mahp_alt, 82.0, approach_mixture);
        }
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            mahp.fix_name,
            nav_cdi_source,
            cdi_dots,
            0.0,
            false,
            downgraded_to_lnav,
            true,
            false,
            false,
            mahp.fix_name,
            chart::HoldingEntryType::NONE,
            false,
            rnav_gps_lost_missed,
            cold_corr_active,
            std::nullopt,
            std::nullopt,
        };
    }

    if (subphase_ == IfrProcedureSubphase::MISSED_HOLD) {
        const auto h_st = hold_ctrl_->step(est, ctrl, dt, HoldDirective::CONTINUE);
        if (h_st.established && h_st.circuits_completed >= missed_hold_circuits) {
            missed_hold_complete = true;
        }
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            proc.missed_hold.fix_name,
            is_vor ? chart::NavCdiSource::VOR : chart::NavCdiSource::GPS,
            cdi_dots,
            0.0,
            false,
            downgraded_to_lnav,
            true,
            missed_hold_complete,
            true,
            proc.missed_hold.fix_name,
            h_st.entry_type,
            false,
            rnav_gps_lost_missed,
            cold_corr_active,
            std::nullopt,
            h_st,
        };
    }

    if (subphase_ == IfrProcedureSubphase::TRANSITION_TO_IAF) {
        chart::ApproachFix iaf = if_fix_;
        if ((hold_at_iaf_circuits > 0 || atc_hold_active) && proc.iaf_hold.has_value()) {
            iaf = chart::ApproachFix{
                proc.iaf_hold->fix_name,
                proc.iaf_hold->fix_lat_deg,
                proc.iaf_hold->fix_lon_deg,
                chart::ApproachFixRole::IAF,
                proc.iaf_hold->min_alt_msl_ft,
                std::nullopt,
            };
        } else if (selected_iaf_.has_value()) {
            iaf = *selected_iaf_;
        }
        const double iaf_target_alt = cold_compensated_alt(iaf.min_alt_msl_ft);
        const chart::LatLon iaf_ll{iaf.lat_deg, iaf.lon_deg};
        const double d_iaf_m = chart::distance_m(ac_ll, iaf_ll);
        const double brg_iaf = chart::bearing_deg(chart::GeoSegment2D{ac_ll, iaf_ll});
        (void)lateral_.track_heading(
            est,
            ctrl,
            dt,
            brg_iaf,
            est.gps_valid ? HeadingReference::GROUND_TRACK : HeadingReference::HEADING,
            max_bank);
        ctrl.bus.carb_heat = (est.alt_msl_ft > iaf_target_alt + 250.0) ? 1 : 0;
        if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
            ctrl.bus.flaps_detent_deg = 0;
        }
        (void)tecs_.step(
            est,
            ctrl,
            dt,
            TecsTargets{
                88.0,
                iaf_target_alt,
                std::nullopt,
                TecsLimits{-550.0, 600.0, -6.0, 9.5, 0.0, 1.0},
                EngineCondition::OPERATING,
                TecsPriority::BALANCED,
                GFC_VERT_NONE});
        if (d_iaf_m <= 850.0) {
            const bool need_hold =
                (hold_at_iaf_circuits > 0 || atc_hold_active) && proc.iaf_hold.has_value();
            if (need_hold) {
                subphase_ = IfrProcedureSubphase::COURSE_REVERSAL_HOLD;
                hold_ctrl_ = std::make_unique<HoldingPatternController>(
                    *proc.iaf_hold,
                    airport,
                    tecs_,
                    lateral_,
                    cold_compensated_alt(proc.iaf_hold->min_alt_msl_ft),
                    84.0,
                    approach_mixture);
            } else {
                subphase_ = IfrProcedureSubphase::INTERMEDIATE_IF_FAF;
            }
        }
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            iaf.name,
            nav_cdi_source,
            cdi_dots,
            gp_dots,
            gp_valid,
            downgraded_to_lnav,
            false,
            false,
            false,
            "",
            chart::HoldingEntryType::NONE,
            false,
            false,
            cold_corr_active,
            std::nullopt,
            std::nullopt,
        };
    }

    if (subphase_ == IfrProcedureSubphase::COURSE_REVERSAL_HOLD) {
        const bool want_exit =
            (hold_ctrl_->circuits_completed() + 1) >= std::max(1, hold_at_iaf_circuits) &&
            (!atc_hold_active);
        const auto h_st = hold_ctrl_->step(
            est,
            ctrl,
            dt,
            want_exit ? HoldDirective::EXIT_AT_FIX : HoldDirective::CONTINUE);
        if (h_st.exit_ready) {
            subphase_ = IfrProcedureSubphase::INTERMEDIATE_IF_FAF;
            hold_ctrl_.reset();
        }
        const std::string hold_fix_name =
            proc.iaf_hold.has_value() ? proc.iaf_hold->fix_name : proc.missed_hold.fix_name;
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            hold_fix_name,
            is_vor ? chart::NavCdiSource::VOR : chart::NavCdiSource::GPS,
            cdi_dots,
            0.0,
            false,
            downgraded_to_lnav,
            false,
            false,
            true,
            hold_fix_name,
            h_st.entry_type,
            false,
            false,
            cold_corr_active,
            std::nullopt,
            h_st,
        };
    }

    if (atc_go_around) {
        begin_missed_approach();
        return IfrProcedureStatus{
            subphase_,
            active_mode,
            proc.missed_hold.fix_name,
            nav_cdi_source,
            cdi_dots,
            gp_dots,
            gp_valid,
            downgraded_to_lnav,
            true,
            false,
            false,
            proc.missed_hold.fix_name,
            chart::HoldingEntryType::NONE,
            false,
            false,
            cold_corr_active,
            std::nullopt,
            std::nullopt,
        };
    }

    const double crs_true = proc.final_course_true_deg;
    auto [ue_f, un_f] = chart::heading_to_unit_en(crs_true);
    const double re_f = un_f;
    const double rn_f = -ue_f;
    auto [e_map, n_map] = chart::latlon_to_enu_m(
        ac_ll, chart::LatLonRef{chart::LatLon{map_fix_.lat_deg, map_fix_.lon_deg}});
    const double along_map_m = e_map * ue_f + n_map * un_f;
    auto [e_faf, n_faf] = chart::latlon_to_enu_m(
        ac_ll, chart::LatLonRef{chart::LatLon{faf_fix_.lat_deg, faf_fix_.lon_deg}});
    const double along_faf_m = e_faf * ue_f + n_faf * un_f;

    bool at_map = false;
    bool step_passed = true;
    if (is_vor && est.vor_valid) {
        auto [vor_faf_ok, vor_step_ok, vor_at_map] = compute_vor_stepdown_progress(est);
        prev_vor_tf_ = est.vor_to_from;
        if (subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF && vor_faf_ok) {
            subphase_ = IfrProcedureSubphase::FINAL_APPROACH;
            faf_passed_ = true;
            cdi_int_ = 0.0;
        }
        at_map = faf_passed_ && vor_at_map;
        step_passed = vor_step_ok;
    } else {
        if (subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF && along_faf_m >= -350.0) {
            subphase_ = IfrProcedureSubphase::FINAL_APPROACH;
            faf_passed_ = true;
            cdi_int_ = 0.0;
        }
        at_map = faf_passed_ && (along_map_m >= -260.0);
        if (!stepdowns_.empty()) {
            const auto& sd = stepdowns_[0];
            auto [e_sd, n_sd] = chart::latlon_to_enu_m(
                ac_ll, chart::LatLonRef{chart::LatLon{sd.lat_deg, sd.lon_deg}});
            step_passed = (e_sd * ue_f + n_sd * un_f) >= -150.0;
        }
    }

    if (is_vor && est.vor_valid) {
        const bool in_cone = est.dme_nm < 0.60;
        double tgt_hdg = crs_true;
        if ((!in_cone) && std::abs(est.vor_cdi_dots) < 4.9) {
            if (std::abs(est.vor_cdi_dots) < 2.0) {
                cdi_int_ = std::max(-9.0, std::min(9.0, cdi_int_ + 0.55 * est.vor_cdi_dots * dt));
            }
            double delta = 10.5 * est.vor_cdi_dots + 13.0 * cdi_dot_rate_ + cdi_int_;
            const double max_icpt = (subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF) ? 32.0 : 22.0;
            delta = std::max(-max_icpt, std::min(max_icpt, delta));
            tgt_hdg = chart::wrap_360(crs_true + delta);
        }
        (void)lateral_.track_heading(
            est, ctrl, dt, tgt_hdg, HeadingReference::HEADING, max_bank, GFC_LAT_NAV);
    } else {
        if (est.gps_valid && std::abs(cdi_dots) < 4.85 && along_map_m < -300.0) {
            const double dist_scale = std::max(0.65, std::min(1.0, std::abs(along_map_m) / 5000.0));
            if (std::abs(cdi_dots) < 1.8) {
                cdi_int_ = std::max(-7.5, std::min(7.5, cdi_int_ + 0.60 * cdi_dots * dt));
            }
            double delta =
                (14.0 * dist_scale) * cdi_dots + (15.5 * dist_scale) * cdi_dot_rate_ + cdi_int_;
            const double max_icpt = (subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF) ? 32.0 : 18.0;
            delta = std::max(-max_icpt, std::min(max_icpt, delta));
            const double tgt_trk = chart::wrap_360(crs_true + delta);
            (void)lateral_.track_heading(
                est, ctrl, dt, tgt_trk, HeadingReference::GROUND_TRACK, max_bank, GFC_LAT_NAV);
        } else {
            const auto c1 = airport.latlon_to_enu(chart::LatLon{if_fix_.lat_deg, if_fix_.lon_deg});
            const auto c2 = airport.latlon_to_enu(chart::LatLon{map_fix_.lat_deg, map_fix_.lon_deg});
            (void)lateral_.track_line(
                est,
                ctrl,
                dt,
                chart::EnuSegment{c1, c2},
                L1TrackParams{20.0, 0.90, 150.0, max_bank, GFC_LAT_NAV});
        }
    }

    const double w_cross_kt =
        std::abs(est.wind_east_mps * re_f + est.wind_north_mps * rn_f) * chart::MPS_TO_KT;
    const int max_flaps =
        (est.airframe_icing_suspected || w_cross_kt > 10.0) ? 10 : ((w_cross_kt > 7.0) ? 20 : 30);
    const bool can_flaps =
        (!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0 || est.avionics_powered);

    ctrl.bus.landing_light = 1;
    ctrl.bus.carb_heat = (est.wheel_agl_ft > 180.0) ? 1 : 0;

    std::string active_fix_name = faf_fix_.name;
    if (subphase_ == IfrProcedureSubphase::INTERMEDIATE_IF_FAF) {
        if (can_flaps && est.ias_kt < 98.0 && std::abs(along_faf_m) < 4000.0) {
            ctrl.bus.flaps_detent_deg =
                static_cast<std::uint8_t>(std::max<int>(ctrl.bus.flaps_detent_deg, 10));
        }
        const double target_alt = cold_compensated_alt(faf_fix_.min_alt_msl_ft);
        const double cmd_ias =
            ((est.flaps_deg > 12.0) ? 75.0 : 80.0) + (est.airframe_icing_suspected ? 8.0 : 0.0);
        (void)tecs_.step(
            est,
            ctrl,
            dt,
            TecsTargets{
                cmd_ias,
                target_alt,
                std::nullopt,
                TecsLimits{-550.0, 450.0, -6.0, 8.5, 0.0, 1.0},
                EngineCondition::OPERATING,
                TecsPriority::BALANCED,
                GFC_VERT_NONE});
        if (active_mode == IfrActiveMode::RNAV_LPV && gp_valid && std::abs(cdi_dots) <= 2.2 &&
            gp_dots <= 0.35 && along_map_m >= -13500.0) {
            lpv_gp_captured = true;
            subphase_ = IfrProcedureSubphase::FINAL_APPROACH;
            faf_passed_ = true;
        }
    } else {
        active_fix_name =
            (!stepdowns_.empty() && !step_passed) ? stepdowns_[0].name : map_fix_.name;
        if (can_flaps) {
            if (est.airframe_icing_suspected && ctrl.bus.flaps_detent_deg > 10) {
                ctrl.bus.flaps_detent_deg = 10;
            }
            if (std::abs(along_map_m) < 5500.0 && est.ias_kt < 78.0) {
                ctrl.bus.flaps_detent_deg =
                    static_cast<std::uint8_t>(std::max<int>(ctrl.bus.flaps_detent_deg, std::min(20, max_flaps)));
            } else if (est.ias_kt < 98.0) {
                ctrl.bus.flaps_detent_deg =
                    static_cast<std::uint8_t>(std::max<int>(ctrl.bus.flaps_detent_deg, std::min(10, max_flaps)));
            }
            if (est.ias_kt > 82.5 && ctrl.bus.flaps_detent_deg > 10) {
                ctrl.bus.flaps_detent_deg = 10;
            }
        }

        const bool no_flap = (!can_flaps) && est.flaps_deg < 5.0;
        double cmd_ias = (std::abs(along_map_m) < 5500.0) ? (no_flap ? 72.0 : 68.0)
                                                          : (no_flap ? 78.0 : 74.0);
        cmd_ias += (est.airframe_icing_suspected ? 8.0 : 0.0) +
                   std::min(6.0, 0.5 * std::max(0.0, w_cross_kt - 5.0));
        if (est.flaps_deg > 12.0) {
            cmd_ias = std::min(cmd_ias, 75.0);
        }

        const bool use_lpv_gp =
            (active_mode == IfrActiveMode::RNAV_LPV) &&
            est.gps_waas_lpv_valid &&
            proc.da_msl_ft.has_value() &&
            gp_valid;
        if (use_lpv_gp && !lpv_gp_captured && gp_dots <= 0.45) {
            lpv_gp_captured = true;
        }

        if (use_lpv_gp && lpv_gp_captured) {
            const double da_ft = cold_compensated_alt(proc.da_msl_ft.value_or(thr.elevation_ft + 250.0));
            const double vg_fpm = std::max(2600.0, est.groundspeed_mps * chart::FT_PER_M * 60.0);
            const double nom_vs = -vg_fpm * std::tan(proc.glidepath_deg * chart::DEG_TO_RAD);
            const double gp_corr = std::max(-280.0, std::min(280.0, 135.0 * gp_dots));
            const double vs_cmd = std::max(-720.0, std::min(180.0, nom_vs + gp_corr));
            (void)tecs_.step(
                est,
                ctrl,
                dt,
                TecsTargets{
                    cmd_ias,
                    std::nullopt,
                    vs_cmd,
                    TecsLimits{-720.0, 200.0, -6.5, 8.5, 0.0, 1.0},
                    EngineCondition::OPERATING,
                    TecsPriority::BALANCED,
                    GFC_VERT_GP});
            if (est.runway_in_sight && along_m >= -1850.0 && est.alt_msl_ft <= da_ft + 260.0) {
                enter_final_landing();
            } else if ((est.alt_msl_ft <= da_ft + 30.0 || at_map) && (!est.runway_in_sight)) {
                begin_missed_approach();
            }
        } else {
            const double pub_mda_ft = proc.mda_msl_ft.value_or(thr.elevation_ft + 450.0);
            const double mda_ft = cold_compensated_alt(pub_mda_ft);
            const double target_alt =
                (!stepdowns_.empty() && !step_passed) ? cold_compensated_alt(stepdowns_[0].min_alt_msl_ft)
                                                      : mda_ft;
            (void)tecs_.step(
                est,
                ctrl,
                dt,
                TecsTargets{
                    cmd_ias,
                    target_alt,
                    std::nullopt,
                    TecsLimits{-620.0, 350.0, -6.5, 8.5, 0.0, 1.0},
                    EngineCondition::OPERATING,
                    TecsPriority::BALANCED,
                    GFC_VERT_NONE});
            const double vdp_m = std::max(
                1350.0,
                ((pub_mda_ft - thr.elevation_ft) * chart::M_PER_FT) /
                    std::tan(proc.glidepath_deg * chart::DEG_TO_RAD));
            const double dist_thr_m = chart::distance_m(
                ac_ll, chart::LatLon{thr.lat_deg, thr.lon_deg});
            const bool near_vdp = (along_m >= -(vdp_m + 850.0) && along_m <= -250.0) ||
                                  (is_vor && step_passed && dist_thr_m <= vdp_m + 900.0);
            if (est.runway_in_sight && step_passed && near_vdp && est.alt_msl_ft <= mda_ft + 280.0) {
                enter_final_landing();
            } else if (at_map && (!est.runway_in_sight)) {
                begin_missed_approach();
            }
        }
    }

    return IfrProcedureStatus{
        subphase_,
        active_mode,
        active_fix_name,
        nav_cdi_source,
        cdi_dots,
        gp_dots,
        gp_valid,
        downgraded_to_lnav,
        missed_approach_triggered,
        missed_hold_complete,
        false,
        "",
        chart::HoldingEntryType::NONE,
        false,
        false,
        cold_corr_active,
        std::nullopt,
        std::nullopt,
    };
}

}  // namespace leftseat::pilot::control
