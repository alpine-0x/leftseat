#include "leftseat/pilot/executive/emergencies.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/radio.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace leftseat::pilot::executive {

namespace {

std::string upper_copy(std::string s) {
    for (auto& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string fmt_fmt(const char* fmt, double val) {
    char buf[64];
    if (std::strcmp(fmt, "%+.0f") == 0) {
        (void)std::snprintf(buf, sizeof(buf), "%+.0f", val);
    } else if (std::strcmp(fmt, "%.2f") == 0) {
        (void)std::snprintf(buf, sizeof(buf), "%.2f", val);
    } else {
        (void)std::snprintf(buf, sizeof(buf), "%.0f", val);
    }
    return std::string(buf);
}

}  // namespace

EngineRestartChecklistNode::EngineRestartChecklistNode(std::string name_in)
    : BTNode(std::move(name_in)) {}

Status EngineRestartChecklistNode::tick(PilotBlackboard& bb) {
    const double now = bb.sensors.sim_time_s;
    auto& act = bb.actuators;
    const auto& sen = bb.sensors;

    if (stage_ == EngineRestartStage::INIT) {
        t0_ = now;
        ok_s_ = 0.0;
        bb.engine_restart_attempted = true;
        act.bus.fuel_selector = FUEL_SEL_BOTH;
        act.bus.mixture = 1.0f;
        act.bus.carb_heat = 1;
        act.bus.primer_locked = 1;
        act.bus.magneto_switch = MAG_BOTH;
        act.bus.throttle = 0.30f;
        bb.log_event("ENGINE_RESTART_CHECKLIST_STARTED");
        stage_ = EngineRestartStage::WINDMILL_WAIT;
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    const double elapsed = now - t0_.value_or(now);

    if (sen.engine_audible_firing && sen.tach_rpm >= 950.0) {
        ok_s_ += bb.dt;
        if (ok_s_ >= 1.2) {
            act.bus.magneto_switch = MAG_BOTH;
            act.bus.avionics_master = 1;
            bb.engine_restarted = true;
            bb.log_event("ENGINE_RESTART_SUCCESS");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
    } else {
        ok_s_ = 0.0;
    }

    if (stage_ == EngineRestartStage::WINDMILL_WAIT) {
        act.bus.fuel_selector = FUEL_SEL_BOTH;
        act.bus.mixture = 1.0f;
        act.bus.carb_heat = 1;
        act.bus.primer_locked = 1;
        act.bus.magneto_switch = MAG_BOTH;
        act.bus.throttle = 0.30f;
        if (elapsed >= 2.2) {
            if (sen.tach_rpm < 480.0 && act.bus.master_bat) {
                act.bus.avionics_master = 0;
                act.bus.magneto_switch = MAG_START;
                act.bus.throttle = 0.25f;
                t0_ = now;
                stage_ = EngineRestartStage::CRANK;
                bb.log_event("ENGINE_RESTART_STARTER_ENGAGED");
            } else {
                t0_ = now;
                stage_ = EngineRestartStage::VERIFY;
            }
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == EngineRestartStage::CRANK) {
        act.bus.avionics_master = 0;
        act.bus.fuel_selector = FUEL_SEL_BOTH;
        act.bus.mixture = 1.0f;
        act.bus.carb_heat = 1;
        act.bus.primer_locked = 1;
        act.bus.throttle = 0.25f;
        act.bus.magneto_switch = MAG_START;
        if (sen.tach_rpm >= 520.0 || elapsed >= 3.0) {
            act.bus.magneto_switch = MAG_BOTH;
            act.bus.avionics_master = 1;
            t0_ = now;
            stage_ = EngineRestartStage::VERIFY;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    act.bus.magneto_switch = MAG_BOTH;
    act.bus.avionics_master = 1;
    act.bus.throttle = 0.35f;
    if (elapsed >= 2.0) {
        if (sen.engine_audible_firing && sen.tach_rpm >= 950.0) {
            bb.engine_restarted = true;
            bb.log_event("ENGINE_RESTART_SUCCESS");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        act.bus.throttle = 0.0f;
        bb.log_event("ENGINE_RESTART_FAILED_COMMITTING_DEAD_STICK");
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void EngineRestartChecklistNode::reset() {
    BTNode::reset();
    stage_ = EngineRestartStage::INIT;
    t0_.reset();
    ok_s_ = 0.0;
}

EngineOutEmergencyNode::EngineOutEmergencyNode(
    std::string name_in,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    GlideFootprintSolver& glide_solver,
    const std::map<std::string, chart::Airport>& airports,
    RadioClient* radio,
    bool use_atc,
    const chart::TerrainGrid* terrain)
    : BTNode(std::move(name_in)),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      glide_solver_(glide_solver),
      airports_(airports),
      radio_(radio),
      use_atc_(use_atc),
      terrain_(terrain) {}

Status EngineOutEmergencyNode::tick(PilotBlackboard& bb) {
    const auto& est = estimator_.state();
    auto& act = bb.actuators;

    if (!initialized_) {
        initialized_ = true;
        recovered_via_restart_ = false;
        restart_node_.reset();
        restart_done_ = false;
        securing_flaps_done_ = false;
        securing_fuel_mags_done_ = false;
        securing_master_done_ = false;
        mayday_sent_ = false;

        const double init_agl =
            est.radar_alt_valid
                ? est.wheel_agl_ft
                : std::max(0.0, est.alt_msl_ft - estimator_.airport().elevation_ft);
        efato_mode_ = (init_agl < GlideFootprintSolver::EFATO_LOW_AGL_FT);
        glide_ctrl_ = std::make_unique<control::DeadStickGlideController>(
            tecs_, lateral_, init_agl, bb.surface_contamination);
        bb.engine_failure_detected = true;
        bb.efato_triggered = efato_mode_;
        (void)chart::transition_phase(
            bb.phase,
            efato_mode_ ? chart::FlightPhase::EFATOForcedLanding : chart::FlightPhase::EngineOutGlide);
        bb.active_checklist = {
            efato_mode_ ? chart::ChecklistId::EFATO_EMERGENCY
                        : chart::ChecklistId::ENGINE_OUT_EMERGENCY,
            {}};
        bb.log_event(efato_mode_ ? "EFATO_ENGINE_FAILURE_DETECTED" : "ENGINE_OUT_GLIDE_INITIATED");

        chart::GlideQuery init_query;
        init_query.airports = &airports_;
        init_query.terrain = terrain_;
        init_query.sim_time_s = est.sim_time_s;
        init_query.pos = {est.lat_deg, est.lon_deg, est.alt_msl_ft};
        init_query.heading_true_deg = est.heading_true_deg;
        init_query.wind = {est.wind_east_mps, est.wind_north_mps};
        init_query.oat_c = est.oat_c;
        init_query.flaps_deg = est.flaps_deg;
        init_query.prop_state =
            est.prop_windmilling ? chart::PropState::WINDMILLING : chart::PropState::SEIZED;
        init_query.weight_scale_factor = est.weight_scale_factor;
        init_query.icing_state =
            est.airframe_icing_suspected ? chart::IcingState::AIRFRAME_ICING_SUSPECTED
                                         : chart::IcingState::CLEAN;
        const auto& sol = glide_solver_.maybe_update(init_query, chart::SolvePolicy::FORCE_RECOMPUTE);
        committed_target_ = sol.best_candidate;
        bb.emergency_landing_site_id = sol.best_candidate.site_id;
        bb.glide_footprint_ring.assign(
            sol.footprint_ring_latlon.begin(), sol.footprint_ring_latlon.end());
        if (sol.best_candidate.site_type == chart::EmergencySiteType::WATER_DITCHING) {
            bb.water_ditching_active = true;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::WaterDitching);
            bb.active_checklist = {chart::ChecklistId::WATER_DITCHING_EMERGENCY, {}};
        }
        if (efato_mode_ && !sol.turnback_viable) {
            bb.efato_turnback_rejected = true;
            bb.log_event("EFATO_TURNBACK_REJECTED_MARGIN_" + fmt_fmt("%+.0f", sol.turnback_margin_ft) + "FT");
        }
        bb.log_event("GLIDE_TARGET_SELECTED_" + sol.best_candidate.site_id);

        if (sol.best_candidate.airport_icao.has_value()) {
            if (const auto it = airports_.find(*sol.best_candidate.airport_icao); it != airports_.end()) {
                estimator_.set_reference_airport(it->second);
            }
        }

        if (use_atc_ && radio_ != nullptr && !mayday_sent_ && act.bus.avionics_master) {
            mayday_sent_ = true;
            const auto& ref_ap = estimator_.airport();
            const chart::RadioFacility fac = ref_ap.frequencies.towered
                                                 ? chart::RadioFacility::TOWER
                                                 : chart::RadioFacility::CTAF;
            const std::string water_body =
                (sol.best_candidate.elevation_ft > 100.0) ? "lake" : "ocean";
            const std::string mayday_msg =
                (sol.best_candidate.site_type == chart::EmergencySiteType::WATER_DITCHING)
                    ? ("Mayday, Mayday, Mayday, " + radio_->callsign() + " engine failure over " +
                       water_body + ", executing emergency water ditching into wind.")
                    : ("Mayday, Mayday, Mayday, " + radio_->callsign() + " engine failure, gliding to " +
                       sol.best_candidate.name + ".");
            radio_->transmit(
                act,
                RadioTransmitRequest{
                    est.sim_time_s,
                    &ref_ap,
                    fac,
                    chart::RadioIntent::CTAF_ADVISORY,
                    sol.best_candidate.runway_end_id.value_or(""),
                    mayday_msg,
                    30.0,
                    {},
                    {},
                });
        }
    }

    if (!committed_target_.has_value()) {
        return Status::FAILURE;
    }
    chart::GlideCandidate cur_target = *committed_target_;
    double h_above_tgt_ft = std::max(0.0, est.alt_msl_ft - cur_target.elevation_ft);
    if (est.radar_alt_valid && est.wheel_agl_ft < 250.0) {
        h_above_tgt_ft = est.wheel_agl_ft;
    }

    if (h_above_tgt_ft > 300.0 && (!efato_mode_) && (!glide_ctrl_->orbiting()) &&
        est.valid_position && (!securing_fuel_mags_done_)) {
        chart::GlideQuery upd_query;
        upd_query.airports = &airports_;
        upd_query.terrain = terrain_;
        upd_query.sim_time_s = est.sim_time_s;
        upd_query.pos = {est.lat_deg, est.lon_deg, est.alt_msl_ft};
        upd_query.heading_true_deg = est.heading_true_deg;
        upd_query.wind = {est.wind_east_mps, est.wind_north_mps};
        upd_query.oat_c = est.oat_c;
        upd_query.flaps_deg = est.flaps_deg;
        upd_query.prop_state =
            est.prop_windmilling ? chart::PropState::WINDMILLING : chart::PropState::SEIZED;
        upd_query.weight_scale_factor = est.weight_scale_factor;
        upd_query.icing_state =
            est.airframe_icing_suspected ? chart::IcingState::AIRFRAME_ICING_SUSPECTED
                                         : chart::IcingState::CLEAN;
        const auto& sol = glide_solver_.maybe_update(upd_query, chart::SolvePolicy::CACHED);
        bb.glide_footprint_ring.assign(
            sol.footprint_ring_latlon.begin(), sol.footprint_ring_latlon.end());

        bool cur_still_ok = false;
        for (const auto& cand : sol.candidates) {
            if (cand.site_id == cur_target.site_id) {
                cur_target = cand;
                committed_target_ = cand;
                cur_still_ok = cand.reachable && cand.height_margin_ft >= 20.0;
                break;
            }
        }
        if ((!cur_still_ok) &&
            (cur_target.site_type == chart::EmergencySiteType::RUNWAY ||
             cur_target.site_type == chart::EmergencySiteType::EMERGENCY_FIELD)) {
            const double d_cur_m = chart::distance_m(
                chart::LatLon{est.lat_deg, est.lon_deg},
                chart::LatLon{cur_target.lat_deg, cur_target.lon_deg});
            const double rwy_len_m = cur_target.length_ft * 0.3048;
            if (d_cur_m < std::max(4000.0, rwy_len_m + 1200.0) && h_above_tgt_ft > 150.0) {
                cur_still_ok = true;
            }
        }
        bool should_switch = !cur_still_ok;
        if (cur_still_ok && cur_target.site_type == chart::EmergencySiteType::EMERGENCY_FIELD) {
            should_switch = (sol.best_candidate.site_type == chart::EmergencySiteType::RUNWAY) &&
                            sol.best_candidate.reachable &&
                            (sol.best_candidate.score > cur_target.score + 120.0);
        } else if (cur_still_ok && cur_target.site_type != chart::EmergencySiteType::RUNWAY) {
            should_switch = (sol.best_candidate.score > cur_target.score + 260.0);
        }
        if (should_switch) {
            cur_target = sol.best_candidate;
            committed_target_ = cur_target;
            bb.emergency_landing_site_id = sol.best_candidate.site_id;
            if (sol.best_candidate.site_type == chart::EmergencySiteType::WATER_DITCHING) {
                bb.water_ditching_active = true;
                (void)chart::transition_phase(bb.phase, chart::FlightPhase::WaterDitching);
                bb.active_checklist = {chart::ChecklistId::WATER_DITCHING_EMERGENCY, {}};
            } else {
                bb.water_ditching_active = false;
                const auto next_phase =
                    efato_mode_ ? chart::FlightPhase::EFATOForcedLanding
                                : chart::FlightPhase::EngineOutGlide;
                (void)chart::transition_phase(bb.phase, next_phase);
            }
            if (sol.best_candidate.airport_icao.has_value()) {
                if (const auto it = airports_.find(*sol.best_candidate.airport_icao);
                    it != airports_.end()) {
                    estimator_.set_reference_airport(it->second);
                }
            }
            bb.log_event("GLIDE_TARGET_UPDATED_" + sol.best_candidate.site_id);
        }
    }

    const auto& target = cur_target;

    const auto flap_avail =
        ((!securing_master_done_) && (!est.flaps_inoperable) && (est.bus_voltage_v >= 16.0))
            ? control::FlapAvailability::AVAILABLE
            : control::FlapAvailability::INOPERABLE;
    const auto g_st = glide_ctrl_->step(est, act, bb.dt, target, flap_avail);
    bb.forward_slip_used = bb.forward_slip_used || glide_ctrl_->forward_slip_used;

    if ((!restart_done_) && (!g_st.touchdown_detected) && h_above_tgt_ft > 160.0) {
        const Status rst = restart_node_.tick(bb);
        if (rst == Status::SUCCESS) {
            restart_done_ = true;
            bb.log_event("ENGINE_RESTART_RECOVERY_COMPLETE");
            reset();
            recovered_via_restart_ = true;
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        if (rst == Status::FAILURE) {
            restart_done_ = true;
        }
    } else if ((!restart_done_) && h_above_tgt_ft <= 160.0) {
        restart_done_ = true;
        act.bus.magneto_switch = MAG_BOTH;
        act.bus.avionics_master = 1;
        restart_node_.reset();
    }

    const bool is_off_field = (target.site_type != chart::EmergencySiteType::RUNWAY);
    if (is_off_field) {
        if ((!securing_flaps_done_) && h_above_tgt_ft <= 165.0 && est.ias_kt < 82.0 &&
            (!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
            securing_flaps_done_ = true;
            act.bus.flaps_detent_deg = 30;
            bb.log_event("FORCED_LANDING_FLAPS_30");
        }

        if ((!securing_fuel_mags_done_) && h_above_tgt_ft <= 95.0) {
            securing_fuel_mags_done_ = true;
            act.bus.throttle = 0.0f;
            act.bus.mixture = 0.0f;
            act.bus.fuel_selector = FUEL_SEL_OFF;
            act.bus.magneto_switch = MAG_OFF;
            bb.log_event("FORCED_LANDING_FUEL_MAGS_SECURED");
        }

        const bool flaps_ready_or_inop =
            (est.flaps_deg >= 25.0) || est.flaps_inoperable || (est.bus_voltage_v < 16.0);
        const double master_off_agl_ft =
            (target.site_type == chart::EmergencySiteType::WATER_DITCHING) ? 4.0 : 3.5;
        if ((!securing_master_done_) &&
            ((h_above_tgt_ft <= master_off_agl_ft && flaps_ready_or_inop) || g_st.touchdown_detected)) {
            securing_master_done_ = true;
            act.bus.mixture = 0.0f;
            act.bus.fuel_selector = FUEL_SEL_OFF;
            act.bus.magneto_switch = MAG_OFF;
            act.bus.master_bat = 0;
            act.bus.master_alt = 0;
            act.bus.avionics_master = 0;
            act.bus.landing_light = 0;
            act.bus.strobe_lights = 0;
            act.bus.nav_lights = 0;
            act.bus.beacon_light = 0;
            act.bus.pitot_heat = 0;
            bb.log_event("FORCED_LANDING_MASTER_OFF");
        }
    } else if (g_st.stopped) {
        act.bus.throttle = 0.0f;
        act.bus.mixture = 0.0f;
        act.bus.fuel_selector = FUEL_SEL_OFF;
        act.bus.magneto_switch = MAG_OFF;
        act.bus.master_bat = 0;
        act.bus.master_alt = 0;
        act.bus.avionics_master = 0;
        act.bus.landing_light = 0;
        act.bus.strobe_lights = 0;
        act.bus.nav_lights = 0;
        act.bus.beacon_light = 0;
        act.bus.pitot_heat = 0;
        bb.log_event("DEAD_STICK_RUNWAY_SECURED");
    }

    if (g_st.stopped) {
        if (target.site_type == chart::EmergencySiteType::WATER_DITCHING) {
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::WATER_DITCHING_SAFE);
            bb.flight_completed = true;
            bb.log_event("WATER_DITCHING_TOUCHDOWN_SAFE");
        } else {
            (void)chart::transition_outcome(
                bb.outcome,
                efato_mode_ ? chart::MissionOutcome::EFATO_LANDING_SAFE
                            : chart::MissionOutcome::DEAD_STICK_LANDING_SAFE);
            bb.flight_completed = true;
            bb.log_event("EMERGENCY_STOPPED_SAFE_" + target.site_id);
        }
        reset();
        recovered_via_restart_ = false;
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void EngineOutEmergencyNode::reset() {
    BTNode::reset();
    initialized_ = false;
    efato_mode_ = false;
    glide_ctrl_.reset();
    restart_node_.reset();
    restart_done_ = false;
    committed_target_.reset();
    securing_flaps_done_ = false;
    securing_fuel_mags_done_ = false;
    securing_master_done_ = false;
    mayday_sent_ = false;
    recovered_via_restart_ = false;
}

WeatherDiversionAndIlsNode::WeatherDiversionAndIlsNode(
    std::string name_in,
    DiversionPlan diversion_in,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const chart::TerrainGrid* terrain,
    RadioClient* radio,
    AtcUsagePolicy atc_policy,
    PostLandingPolicy post_landing)
    : BTNode(std::move(name_in)),
      diversion(std::move(diversion_in)),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      terrain_(terrain),
      radio_(radio),
      use_atc_(atc_policy == AtcUsagePolicy::USE_ATC),
      stop_after_landing_(post_landing == PostLandingPolicy::STOP_ON_RUNWAY) {}

Status WeatherDiversionAndIlsNode::tick(PilotBlackboard& bb) {
    const auto& ap = diversion.alternate_airport;
    const std::string& rwy_id = diversion.runway_end_id;
    const auto& ils = diversion.ils;

    if (!initialized_) {
        initialized_ = true;
        approach_called_ = false;
        final_called_ = false;
        altimeter_synced_ = false;
        stop_s_ = 0.0;

        estimator_.set_reference_airport(ap);
        const bool is_imc_ils = (diversion.reason == chart::DiversionReason::IMC_ILS_APPROACH);
        (void)chart::transition_phase(
            bb.phase,
            is_imc_ils ? chart::FlightPhase::InstrumentApproach : chart::FlightPhase::WeatherDiversion);
        bb.active_checklist = {chart::ChecklistId::WEATHER_DIVERSION_ILS, {}};
        bb.weather_diversion_active = !is_imc_ils;
        bb.diversion_airport_icao = ap.icao;
        bb.diversion_runway_id = rwy_id;
        bb.ils_approach_active = ils.has_value();
        bb.log_event(
            (is_imc_ils ? "IMC_ILS_APPROACH_" : "DIVERTING_TO_") +
            ap.icao + "_RWY_" + rwy_id + (ils.has_value() ? "_ILS" : ""));

        if (ils.has_value()) {
            bb.actuators.bus.nav_freq_mhz = static_cast<float>(ils->freq_mhz);
            bb.actuators.bus.obs_deg = static_cast<float>(ils->course_mag_deg);
        }
        ils_ctrl_ = std::make_unique<control::IlsApproachController>(
            ap,
            rwy_id,
            ils,
            tecs_,
            lateral_,
            chart::GeoPosition{diversion.iaf_lat_deg, diversion.iaf_lon_deg, diversion.iaf_alt_msl_ft},
            (ap.elevation_ft < 3000.0) ? 1.0 : bb.takeoff_mixture,
            bb.surface_contamination);
    }

    const auto& est = estimator_.state();
    auto& act = bb.actuators;

    if ((!altimeter_synced_) && bb.sensors.fisb_metar.has_value() &&
        upper_copy(bb.sensors.fisb_metar->station_icao) == upper_copy(ap.icao)) {
        altimeter_synced_ = true;
        act.bus.kollsman_inhg = static_cast<float>(bb.sensors.fisb_metar->altimeter_inhg);
        bb.log_event("DIVERSION_ALTIMETER_SET_" + fmt_fmt("%.2f", act.bus.kollsman_inhg));
    }

    const double dist_ap_m = chart::distance_m(
        chart::LatLon{est.lat_deg, est.lon_deg}, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
    if (!approach_called_ && use_atc_ && radio_ != nullptr && dist_ap_m <= 46000.0) {
        approach_called_ = true;
        const chart::RadioFacility fac =
            ap.frequencies.approach_mhz.has_value()
                ? chart::RadioFacility::APPROACH
                : (ap.frequencies.towered ? chart::RadioFacility::TOWER : chart::RadioFacility::CTAF);
        radio_->transmit(
            act,
            RadioTransmitRequest{
                est.sim_time_s,
                &ap,
                fac,
                chart::RadioIntent::REPORT_INBOUND,
                rwy_id,
                {},
                8.0,
                {},
                {},
            });
        bb.log_event("ATC_DIVERSION_INBOUND_" + ap.icao);
    }

    if (ils_ctrl_->subphase() == control::IlsSubphase::IAF_ENROUTE && terrain_ != nullptr) {
        const double max_terr_ahead = terrain_->max_elevation_along_segment_ft(
            chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, {diversion.iaf_lat_deg, diversion.iaf_lon_deg}},
            20);
        ils_ctrl_->iaf_alt_msl_ft = std::max(diversion.iaf_alt_msl_ft, max_terr_ahead + 1000.0);
    } else if (ils_ctrl_->subphase() != control::IlsSubphase::IAF_ENROUTE) {
        ils_ctrl_->iaf_alt_msl_ft = diversion.iaf_alt_msl_ft;
    }

    ils_ctrl_->surface_contamination = bb.surface_contamination;
    const control::IlsSubphase prev_sub = ils_ctrl_->subphase();
    const control::AtcGoAroundDirective atc_go_around =
        (use_atc_ && radio_ != nullptr && radio_->consume_go_around_directive())
            ? control::AtcGoAroundDirective::GO_AROUND
            : control::AtcGoAroundDirective::NONE;
    const auto st = ils_ctrl_->step(
        est,
        act,
        bb.dt,
        bb.sensors.adsb_targets,
        control::ApproachAtcDirectives{
            control::GoAroundPolicy::DISALLOWED,
            atc_go_around,
            control::AtcHoldDirective::NONE});
    bb.ils_loc_captured = bb.ils_loc_captured || st.loc_captured;
    bb.ils_gs_captured = bb.ils_gs_captured || st.gs_captured;
    bb.cold_alt_correction_active = st.cold_alt_correction_active;
    if (st.approach_status.has_value()) {
        bb.antiskid_active = st.approach_status->antiskid_active;
    }

    if (st.subphase != prev_sub) {
        bb.log_event("ILS_STAGE_" + std::string(control::to_string(st.subphase)));
        if (st.subphase == control::IlsSubphase::GO_AROUND) {
            bb.go_around_count += 1;
            if (st.approach_status.has_value() && st.approach_status->go_around_reason.has_value()) {
                bb.last_go_around_reason = st.approach_status->go_around_reason;
                if (*st.approach_status->go_around_reason == control::GoAroundReason::WIND_SHEAR_ESCAPE) {
                    bb.wind_shear_escape_triggered = true;
                }
            }
        }
        if (st.subphase == control::IlsSubphase::ILS_TRACK && !final_called_ && use_atc_ &&
            radio_ != nullptr) {
            final_called_ = true;
            if (ap.frequencies.towered) {
                radio_->transmit(
                    act,
                    RadioTransmitRequest{
                        est.sim_time_s,
                        &ap,
                        chart::RadioFacility::TOWER,
                        chart::RadioIntent::REPORT_FINAL,
                        rwy_id,
                        {},
                        8.0,
                        {},
                        {},
                    });
            }
        }
    }

    if (st.exit_ready) {
        if (stop_after_landing_) {
            act.guidance.direct_surface_override = 1;
            act.bus.throttle = 0.0f;
            act.bus.aileron = 0.0f;
            act.bus.elevator = 0.05f;
            const auto rwy_ref = ap.get_runway_by_end(rwy_id);
            const double hdg_err =
                chart::heading_diff_deg(rwy_ref.thr.heading_true_deg, est.heading_true_deg);
            act.bus.rudder = static_cast<float>(
                std::max(-0.65, std::min(0.65, 0.08 * hdg_err - 0.025 * est.yaw_rate_dps)));
            act.bus.left_brake = 0.70f;
            act.bus.right_brake = 0.70f;
            if (est.groundspeed_kt <= 1.0) {
                stop_s_ += bb.dt;
                if (stop_s_ >= 1.0) {
                    act.bus.parking_brake = 1;
                    act.bus.left_brake = 0.0f;
                    act.bus.right_brake = 0.0f;
                    act.bus.rudder = 0.0f;
                    const bool is_imc_ils = (diversion.reason == chart::DiversionReason::IMC_ILS_APPROACH);
                    (void)chart::transition_outcome(
                        bb.outcome,
                        is_imc_ils ? chart::MissionOutcome::FLIGHT_COMPLETE
                                   : chart::MissionOutcome::DIVERSION_LANDING_SAFE);
                    bb.flight_completed = true;
                    bb.log_event(
                        (is_imc_ils ? "IMC_ILS_COMPLETE_" : "DIVERSION_COMPLETE_") +
                        ap.icao + "_RWY_" + rwy_id);
                    reset();
                    last_status = Status::SUCCESS;
                    return Status::SUCCESS;
                }
            }
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        bb.log_event("DIVERSION_TOUCHDOWN_EXIT_READY_" + ap.icao);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    if ((!est.partial_panel_active) && (!est.weight_on_wheels) &&
        (ils_ctrl_->subphase() == control::IlsSubphase::IAF_ENROUTE ||
         ils_ctrl_->subphase() == control::IlsSubphase::LOC_CAPTURE ||
         ils_ctrl_->subphase() == control::IlsSubphase::ILS_TRACK)) {
        const bool steady = std::abs(est.roll_deg) < 2.0 && std::abs(est.yaw_rate_dps) < 1.0 &&
                            std::abs(est.ias_dot_mps2) < 0.20 && std::abs(est.vsi_fpm) < 200.0;
        if (steady) {
            level_unaccel_s_ += bb.dt;
        } else {
            level_unaccel_s_ = std::max(0.0, level_unaccel_s_ - 2.0 * bb.dt);
        }
        if (level_unaccel_s_ >= 2.5 && (est.sim_time_s - dg_sync_t_) >= 120.0) {
            if (std::abs(chart::heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg)) <= 7.0) {
                act.dg_sync_heading_deg = est.mag_compass_avg_deg;
                dg_sync_t_ = est.sim_time_s;
                bb.log_event("DIVERSION_DG_SYNCED");
            } else {
                act.dg_sync_heading_deg.reset();
            }
        } else {
            act.dg_sync_heading_deg.reset();
        }
    } else {
        act.dg_sync_heading_deg.reset();
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void WeatherDiversionAndIlsNode::reset() {
    BTNode::reset();
    initialized_ = false;
    ils_ctrl_.reset();
    approach_called_ = false;
    final_called_ = false;
    altimeter_synced_ = false;
    stop_s_ = 0.0;
    dg_sync_t_ = -1000.0;
    level_unaccel_s_ = 0.0;
}

void AlternatorFailureSupervisor::reset() noexcept {
    stage_ = AlternatorStage::NORMAL;
    fault_s_ = 0.0;
    stage_t0_ = 0.0;
    reset_attempted_ = false;
}

void AlternatorFailureSupervisor::apply_load_shed_mask(
    const EstimatedState& est, PilotControlState& act) noexcept {
    act.bus.master_alt = 0;
    act.bus.landing_light = 0;
    act.bus.taxi_light = 0;
    act.bus.nav_lights = 0;
    act.bus.strobe_lights = 0;
    act.bus.beacon_light = 0;
    if (!est.pitot_blocked) {
        act.bus.pitot_heat = 0;
    }
}

bool AlternatorFailureSupervisor::update(const EstimatedState& est, PilotBlackboard& bb) {
    auto& act = bb.actuators;
    const double now = est.sim_time_s;

    if ((!act.bus.master_bat) || est.weight_on_wheels || (!est.engine_audible_firing) || est.rpm < 1000.0) {
        if (stage_ == AlternatorStage::LOAD_SHED) {
            apply_load_shed_mask(est, act);
            return true;
        }
        fault_s_ = 0.0;
        return false;
    }

    const bool discharging =
        est.low_volts_annunciator || (est.bus_voltage_v < LOW_VOLTS_V && est.ammeter_a < -1.0);

    if (stage_ == AlternatorStage::NORMAL) {
        if (discharging) {
            fault_s_ += bb.dt;
            if (fault_s_ >= DETECT_S) {
                bb.alternator_failed_detected = true;
                if (!reset_attempted_) {
                    reset_attempted_ = true;
                    stage_ = AlternatorStage::RESET_OFF;
                    stage_t0_ = now;
                    act.bus.master_alt = 0;
                    bb.log_event("ALTERNATOR_LOW_VOLTS_RESET_ATTEMPT");
                } else {
                    stage_ = AlternatorStage::LOAD_SHED;
                    bb.electrical_load_shed_active = true;
                    bb.log_event("ALTERNATOR_FAILED_LOAD_SHED_ACTIVE");
                }
            }
        } else {
            fault_s_ = std::max(0.0, fault_s_ - 2.0 * bb.dt);
        }
        return false;
    }

    if (stage_ == AlternatorStage::RESET_OFF) {
        act.bus.master_alt = 0;
        if (now - stage_t0_ >= 1.0) {
            act.bus.master_alt = 1;
            stage_ = AlternatorStage::RESET_ON;
            stage_t0_ = now;
        }
        return false;
    }

    if (stage_ == AlternatorStage::RESET_ON) {
        act.bus.master_alt = 1;
        if (now - stage_t0_ >= 2.0) {
            if ((!discharging) && est.bus_voltage_v >= 26.5 && est.ammeter_a >= -0.5) {
                stage_ = AlternatorStage::NORMAL;
                fault_s_ = 0.0;
                bb.log_event("ALTERNATOR_RESET_RECOVERED");
                return false;
            }
            stage_ = AlternatorStage::LOAD_SHED;
            bb.electrical_load_shed_active = true;
            bb.log_event("ALTERNATOR_FAILED_LOAD_SHED_ACTIVE");
            apply_load_shed_mask(est, act);
            return true;
        }
        return false;
    }

    apply_load_shed_mask(est, act);
    return true;
}

void AirborneCarbIceSupervisor::reset() noexcept {
    suspect_s_ = 0.0;
    heat_timer_s_ = 0.0;
    cooldown_s_ = 0.0;
    active_ = false;
}

bool AirborneCarbIceSupervisor::update(const EstimatedState& est, PilotBlackboard& bb) {
    auto& act = bb.actuators;
    const double dt = bb.dt;

    if (est.weight_on_wheels || (!est.engine_audible_firing) || est.wheel_agl_ft < 220.0 ||
        bb.engine_failure_detected) {
        suspect_s_ = 0.0;
        active_ = false;
        return false;
    }

    if (active_) {
        act.bus.carb_heat = 1;
        heat_timer_s_ = std::max(0.0, heat_timer_s_ - dt);
        if (est.engine_roughness_g > 0.10 && heat_timer_s_ < 4.0) {
            heat_timer_s_ = 4.0;
        }
        if (heat_timer_s_ <= 0.0) {
            active_ = false;
            cooldown_s_ = 12.0;
            act.bus.carb_heat = 0;
            bb.log_event("INFLIGHT_CARB_ICE_CLEARED_HEAT_OFF");
        }
        return active_;
    }

    if (cooldown_s_ > 0.0) {
        cooldown_s_ = std::max(0.0, cooldown_s_ - dt);
        return false;
    }

    if (est.oat_c < 25.0 && est.ias_kt > 62.0 && !act.bus.carb_heat) {
        const bool rpm_sag =
            (act.bus.throttle >= 0.80f && est.rpm < 2110.0) ||
            (act.bus.throttle >= 0.90f && est.rpm < 2190.0) ||
            (act.bus.throttle >= 0.60f && est.rpm < 1850.0 && est.engine_roughness_g >= 0.08) ||
            (est.engine_roughness_g >= 0.15 && est.rpm < 2250.0);
        if (rpm_sag) {
            suspect_s_ += dt;
            if (suspect_s_ >= 1.8) {
                active_ = true;
                suspect_s_ = 0.0;
                heat_timer_s_ = 24.0;
                act.bus.carb_heat = 1;
                bb.inflight_carb_ice_detected = true;
                bb.log_event("INFLIGHT_CARB_ICE_DETECTED_HEAT_ON");
                return true;
            }
        } else {
            suspect_s_ = std::max(0.0, suspect_s_ - 2.0 * dt);
        }
    } else {
        suspect_s_ = 0.0;
    }

    return false;
}

void FuelBalanceSupervisor::reset() noexcept {
    active_side_ = FUEL_SEL_BOTH;
    isolated_leak_ = false;
}

bool FuelBalanceSupervisor::update(const EstimatedState& est, PilotBlackboard& bb) {
    auto& act = bb.actuators;
    if (est.weight_on_wheels || (!est.engine_audible_firing) || (!est.avionics_powered) ||
        bb.engine_failure_detected || act.bus.fuel_selector == FUEL_SEL_OFF) {
        bb.fuel_balance_active = false;
        return false;
    }

    const double fl = est.fuel_left_gal;
    const double fr = est.fuel_right_gal;
    const double diff = fl - fr;

    if (act.bus.fuel_selector != active_side_ || bb.engine_restarted) {
        bb.fuel_balance_active = false;
        return false;
    }

    if (fl < CRITICAL_LOW_GAL && fr >= START_IMBALANCE_GAL) {
        if (active_side_ != FUEL_SEL_RIGHT || !isolated_leak_) {
            active_side_ = FUEL_SEL_RIGHT;
            isolated_leak_ = true;
            bb.log_event("FUEL_LEAK_ISOLATED_RIGHT");
        }
        act.bus.fuel_selector = FUEL_SEL_RIGHT;
        bb.fuel_balance_active = true;
        return true;
    }
    if (fr < CRITICAL_LOW_GAL && fl >= START_IMBALANCE_GAL) {
        if (active_side_ != FUEL_SEL_LEFT || !isolated_leak_) {
            active_side_ = FUEL_SEL_LEFT;
            isolated_leak_ = true;
            bb.log_event("FUEL_LEAK_ISOLATED_LEFT");
        }
        act.bus.fuel_selector = FUEL_SEL_LEFT;
        bb.fuel_balance_active = true;
        return true;
    }
    if (std::min(fl, fr) < CRITICAL_LOW_GAL) {
        if (active_side_ != FUEL_SEL_BOTH) {
            active_side_ = FUEL_SEL_BOTH;
            bb.log_event("FUEL_BALANCE_RESTORED_BOTH_LOW_FUEL");
        }
        isolated_leak_ = false;
        act.bus.fuel_selector = FUEL_SEL_BOTH;
        bb.fuel_balance_active = false;
        return false;
    }

    isolated_leak_ = false;

    const bool critical_phase =
        (bb.phase == chart::FlightPhase::TakeoffRoll ||
         bb.phase == chart::FlightPhase::ApproachAndLanding ||
         bb.phase == chart::FlightPhase::GoAround ||
         bb.phase == chart::FlightPhase::InstrumentApproach) ||
        (est.radar_alt_valid && est.wheel_agl_ft < 600.0);
    if (critical_phase) {
        if (active_side_ != FUEL_SEL_BOTH) {
            active_side_ = FUEL_SEL_BOTH;
            bb.log_event("FUEL_BALANCE_RESTORED_BOTH_FOR_APPROACH");
        }
        act.bus.fuel_selector = FUEL_SEL_BOTH;
        bb.fuel_balance_active = false;
        return false;
    }

    if (active_side_ == FUEL_SEL_BOTH) {
        if (diff >= START_IMBALANCE_GAL) {
            active_side_ = FUEL_SEL_LEFT;
            bb.log_event("FUEL_BALANCE_SELECTED_LEFT");
        } else if (diff <= -START_IMBALANCE_GAL) {
            active_side_ = FUEL_SEL_RIGHT;
            bb.log_event("FUEL_BALANCE_SELECTED_RIGHT");
        }
    } else {
        if (std::abs(diff) <= STOP_IMBALANCE_GAL) {
            active_side_ = FUEL_SEL_BOTH;
            bb.log_event("FUEL_BALANCE_RESTORED_BOTH");
        } else if (active_side_ == FUEL_SEL_LEFT && diff <= -START_IMBALANCE_GAL) {
            active_side_ = FUEL_SEL_RIGHT;
            bb.log_event("FUEL_BALANCE_SELECTED_RIGHT");
        } else if (active_side_ == FUEL_SEL_RIGHT && diff >= START_IMBALANCE_GAL) {
            active_side_ = FUEL_SEL_LEFT;
            bb.log_event("FUEL_BALANCE_SELECTED_LEFT");
        }
    }

    act.bus.fuel_selector = active_side_;
    bb.fuel_balance_active = (active_side_ != FUEL_SEL_BOTH);
    return bb.fuel_balance_active;
}

AirframeIcingSupervisor::AirframeIcingSupervisor(
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const std::map<std::string, chart::Airport>& airports,
    const chart::TerrainGrid* terrain)
    : tecs_(tecs), lateral_(lateral), airports_(airports), terrain_(terrain) {}

void AirframeIcingSupervisor::reset() noexcept {
    active_ = false;
    warm_target_airport_.reset();
    escape_hdg_true_deg_.reset();
    pending_warm_diversion_.reset();
}

std::optional<chart::Airport> AirframeIcingSupervisor::consume_warm_diversion_airport() {
    auto ap = pending_warm_diversion_;
    pending_warm_diversion_.reset();
    return ap;
}

chart::Airport AirframeIcingSupervisor::select_warm_valley_airport(
    const EstimatedState& est, const chart::Airport& destination) const {
    if (destination.elevation_ft <= 1200.0) {
        return destination;
    }
    chart::Airport best_ap = destination;
    double best_score = -1e12;
    for (const auto& [icao, ap] : airports_) {
        (void)icao;
        const double d_m = chart::distance_m(
            chart::LatLon{est.lat_deg, est.lon_deg}, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
        if (d_m > 140000.0) {
            continue;
        }
        const double score = -ap.elevation_ft * 12.0 - d_m * 0.15;
        if (score > best_score) {
            best_score = score;
            best_ap = ap;
        }
    }
    return best_ap;
}

bool AirframeIcingSupervisor::update(
    const EstimatedState& est, PilotBlackboard& bb, const chart::Airport& destination) {
    auto& act = bb.actuators;
    if (est.weight_on_wheels || bb.engine_failure_detected) {
        active_ = false;
        bb.icing_escape_active = false;
        return false;
    }

    if (est.airframe_icing_suspected) {
        bb.airframe_icing_detected = true;
        act.bus.pitot_heat = 1;
        if (act.bus.flaps_detent_deg > 10 && (!est.flaps_inoperable)) {
            act.bus.flaps_detent_deg = 10;
        }
    }

    if (!active_) {
        const bool blocked_phase =
            (bb.phase == chart::FlightPhase::TakeoffRoll ||
             bb.phase == chart::FlightPhase::InstrumentApproach ||
             bb.phase == chart::FlightPhase::HoldingPattern ||
             bb.phase == chart::FlightPhase::MissedApproach ||
             bb.phase == chart::FlightPhase::ApproachAndLanding ||
             bb.phase == chart::FlightPhase::RolloutAndExit ||
             bb.phase == chart::FlightPhase::TaxiToParking ||
             bb.phase == chart::FlightPhase::ShutdownAndSecure);
        if (est.airframe_icing_suspected && !blocked_phase) {
            active_ = true;
            bb.icing_escape_active = true;
            warm_target_airport_ = select_warm_valley_airport(est, destination);
            bb.log_event("STRUCTURAL_AIRFRAME_ICING_DETECTED");
            bb.log_event("AIRFRAME_ICING_WARM_ESCAPE_" + warm_target_airport_->icao);
        } else {
            bb.icing_escape_active = false;
            return false;
        }
    }

    if ((!est.airframe_icing_suspected) && est.oat_c >= 2.5) {
        active_ = false;
        bb.icing_escape_active = false;
        const chart::Airport& tgt_ap_done =
            warm_target_airport_.has_value() ? *warm_target_airport_ : destination;
        const double safe_warm_cap = std::max(tgt_ap_done.elevation_ft + 1500.0, est.alt_msl_ft + 150.0);
        bb.icing_ceiling_msl_ft =
            bb.icing_ceiling_msl_ft.has_value()
                ? std::min(*bb.icing_ceiling_msl_ft, safe_warm_cap)
                : safe_warm_cap;
        if (upper_copy(tgt_ap_done.icao) != upper_copy(destination.icao)) {
            pending_warm_diversion_ = tgt_ap_done;
        }
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::CruiseNavigation);
        bb.log_event("AIRFRAME_ICING_ESCAPED_WARM_AIR");
        return false;
    }

    const chart::Airport& tgt_ap =
        warm_target_airport_.has_value() ? *warm_target_airport_ : destination;
    const double d_ap_m = chart::distance_m(
        chart::LatLon{est.lat_deg, est.lon_deg},
        chart::LatLon{tgt_ap.ref_lat_deg, tgt_ap.ref_lon_deg});
    if (d_ap_m <= 8500.0 && est.oat_c >= 2.0) {
        active_ = false;
        bb.icing_escape_active = false;
        const double safe_cap = std::max(tgt_ap.elevation_ft + 1200.0, est.alt_msl_ft + 150.0);
        bb.icing_ceiling_msl_ft =
            std::min(bb.icing_ceiling_msl_ft.value_or(1e9), safe_cap);
        if (upper_copy(tgt_ap.icao) != upper_copy(destination.icao)) {
            pending_warm_diversion_ = tgt_ap;
        }
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::CruiseNavigation);
        return false;
    }

    const double freezing_alt_ft = est.alt_msl_ft + (est.oat_c / 0.0019812);
    const double warm_target_alt_ft = freezing_alt_ft - 2100.0;
    const double warm_ceiling_ft = std::max(tgt_ap.elevation_ft + 1200.0, freezing_alt_ft - 1200.0);
    bb.icing_ceiling_msl_ft =
        bb.icing_ceiling_msl_ft.has_value()
            ? std::min(*bb.icing_ceiling_msl_ft, warm_ceiling_ft)
            : warm_ceiling_ft;
    const double local_terr_ft =
        (terrain_ != nullptr) ? terrain_->elevation_ft(chart::LatLon{est.lat_deg, est.lon_deg})
                              : tgt_ap.elevation_ft;
    double brg_warm = chart::bearing_deg(
        chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, {tgt_ap.ref_lat_deg, tgt_ap.ref_lon_deg}});
    double ahead_terr_ft = local_terr_ft;
    if (terrain_ != nullptr) {
        ahead_terr_ft = std::max(
            local_terr_ft,
            terrain_->max_elevation_along_segment_ft(
                chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, {tgt_ap.ref_lat_deg, tgt_ap.ref_lon_deg}},
                16,
                0.015));
        if (local_terr_ft + 1100.0 > freezing_alt_ft) {
            auto [dz_de, dz_dn] = terrain_->gradient_en(chart::LatLon{est.lat_deg, est.lon_deg}, 1500.0);
            if (std::hypot(dz_de, dz_dn) > 0.02) {
                brg_warm = chart::wrap_360(std::atan2(-dz_de, -dz_dn) * chart::RAD_TO_DEG);
            }
        }
    }

    double safe_floor_ft = std::max(tgt_ap.elevation_ft + 1000.0, local_terr_ft + 1000.0);
    if (d_ap_m > 12000.0) {
        safe_floor_ft = std::max(safe_floor_ft, std::min(ahead_terr_ft + 900.0, est.alt_msl_ft));
    }
    const double cmd_alt_ft = std::max(safe_floor_ft, std::min(est.alt_msl_ft - 150.0, warm_target_alt_ft));

    act.bus.pitot_heat = 1;
    if (act.bus.flaps_detent_deg > 10 && (!est.flaps_inoperable)) {
        act.bus.flaps_detent_deg = 10;
    }
    act.bus.mixture = std::max(0.85f, act.bus.mixture);
    const double target_ias = std::max(86.0, 78.0 * std::max(1.0, est.weight_scale_factor) + 10.0);
    (void)tecs_.step(
        est,
        act,
        bb.dt,
        control::TecsTargets{
            target_ias,
            cmd_alt_ft,
            std::nullopt,
            control::TecsLimits{-1200.0, 500.0, -9.5, 8.0, 0.08, 1.0},
            control::EngineCondition::OPERATING,
            (est.ias_kt < 75.0 || est.stall_warning) ? control::TecsPriority::SPEED_PRIORITY
                                                     : control::TecsPriority::BALANCED,
        });
    (void)lateral_.track_heading(
        est, act, bb.dt, brg_warm, control::HeadingReference::GROUND_TRACK, 18.0);
    (void)chart::transition_phase(bb.phase, chart::FlightPhase::AirframeIcingEscape);
    bb.active_checklist = {chart::ChecklistId::AIRFRAME_ICING_ESCAPE, {}};
    bb.icing_escape_active = true;
    return true;
}

MountainDowndraftSupervisor::MountainDowndraftSupervisor(
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const chart::TerrainGrid* terrain) noexcept
    : tecs_(tecs), lateral_(lateral), terrain_(terrain) {}

void MountainDowndraftSupervisor::reset() noexcept {
    active_ = false;
    escape_hdg_deg_.reset();
}

bool MountainDowndraftSupervisor::update(const EstimatedState& est, PilotBlackboard& bb) {
    auto& act = bb.actuators;
    const bool blocked_phase =
        (bb.phase == chart::FlightPhase::TakeoffRoll ||
         bb.phase == chart::FlightPhase::InstrumentApproach ||
         bb.phase == chart::FlightPhase::HoldingPattern ||
         bb.phase == chart::FlightPhase::MissedApproach ||
         bb.phase == chart::FlightPhase::ApproachAndLanding ||
         bb.phase == chart::FlightPhase::RolloutAndExit ||
         bb.phase == chart::FlightPhase::TaxiToParking ||
         bb.phase == chart::FlightPhase::ShutdownAndSecure);
    if (est.weight_on_wheels || bb.engine_failure_detected || blocked_phase) {
        active_ = false;
        bb.mountain_wave_escape_active = false;
        return false;
    }

    if (!active_) {
        if (est.mountain_downdraft_active) {
            active_ = true;
            bb.mountain_wave_escape_active = true;
            if (terrain_ != nullptr) {
                auto [dz_de, dz_dn] =
                    terrain_->gradient_en(chart::LatLon{est.lat_deg, est.lon_deg}, 1500.0);
                if (std::hypot(dz_de, dz_dn) > 0.02) {
                    const double valley_hdg =
                        chart::wrap_360(std::atan2(-dz_de, -dz_dn) * chart::RAD_TO_DEG);
                    const double diff = chart::heading_diff_deg(valley_hdg, est.heading_true_deg);
                    escape_hdg_deg_ =
                        chart::wrap_360(est.heading_true_deg + std::max(-75.0, std::min(75.0, diff)));
                } else {
                    escape_hdg_deg_ = chart::wrap_360(est.heading_true_deg + 45.0);
                }
            } else {
                escape_hdg_deg_ = chart::wrap_360(est.heading_true_deg + 45.0);
            }
            bb.log_event("MOUNTAIN_LEE_DOWNDRAFT_ESCAPE");
        } else {
            bb.mountain_wave_escape_active = false;
            return false;
        }
    }

    if (!est.mountain_downdraft_active) {
        active_ = false;
        escape_hdg_deg_.reset();
        bb.mountain_wave_escape_active = false;
        bb.log_event("MOUNTAIN_LEE_DOWNDRAFT_CLEARED");
        return false;
    }

    act.bus.carb_heat = 0;
    if (act.bus.flaps_detent_deg > 0 && (!est.flaps_inoperable)) {
        act.bus.flaps_detent_deg = 0;
    }
    const double pen_ias = std::max(72.0, 72.0 * std::max(1.0, est.weight_scale_factor));
    (void)tecs_.step(
        est,
        act,
        bb.dt,
        control::TecsTargets{
            pen_ias,
            est.alt_msl_ft + 1200.0,
            std::nullopt,
            control::TecsLimits{50.0, 800.0, -3.5, 9.5, 1.0, 1.0},
            control::EngineCondition::OPERATING,
            control::TecsPriority::SPEED_PRIORITY,
        });
    (void)lateral_.track_heading(
        est,
        act,
        bb.dt,
        escape_hdg_deg_.value_or(est.heading_true_deg),
        control::HeadingReference::GROUND_TRACK,
        18.0);
    bb.mountain_wave_escape_active = true;
    return true;
}

void ThermalManagementSupervisor::reset() noexcept {
    active_ = false;
}

bool ThermalManagementSupervisor::update(const EstimatedState& est, PilotBlackboard& bb) {
    if (est.weight_on_wheels || (!est.engine_audible_firing) || bb.engine_failure_detected) {
        active_ = false;
        bb.thermal_climb_active = false;
        return false;
    }

    const bool in_cruise = (bb.phase == chart::FlightPhase::CruiseNavigation);
    if (!active_) {
        if ((!in_cruise || est.cht_f >= 460.0) &&
            (est.cht_f >= ACTIVATE_CHT_F || est.oil_temp_f >= ACTIVATE_OIL_F)) {
            active_ = true;
            bb.log_event("THERMAL_COOLING_CLIMB_ACTIVE");
        }
    } else {
        if ((est.cht_f <= CLEAR_CHT_F && est.oil_temp_f <= CLEAR_OIL_F) ||
            (in_cruise && est.cht_f <= 445.0 && est.oil_temp_f <= 232.0)) {
            active_ = false;
            bb.log_event("THERMAL_COOLING_CLIMB_CLEARED");
        }
    }

    bb.thermal_climb_active = active_;
    if (active_) {
        bb.actuators.bus.carb_heat = 0;
        const float rich_cool_mix =
            (est.alt_msl_ft >= 2800.0 || est.oat_c >= 30.0) ? 0.86f : 0.94f;
        bb.actuators.bus.mixture = std::max(bb.actuators.bus.mixture, rich_cool_mix);
    }
    return active_;
}

ConvectiveWeatherSupervisor::ConvectiveWeatherSupervisor(
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const chart::TerrainGrid* terrain) noexcept
    : tecs_(tecs), lateral_(lateral), terrain_(terrain) {}

void ConvectiveWeatherSupervisor::reset() noexcept {
    va_mode_active_ = false;
    va_hold_s_ = 0.0;
    core_escape_active_ = false;
    escape_hdg_true_deg_.reset();
    dest_diversion_latched_ = false;
    pending_dest_diversion_ = false;
}

bool ConvectiveWeatherSupervisor::consume_destination_storm_diversion() noexcept {
    const bool out = pending_dest_diversion_;
    pending_dest_diversion_ = false;
    return out;
}

bool ConvectiveWeatherSupervisor::update(
    const EstimatedState& est,
    PilotBlackboard& bb,
    const chart::Airport& destination) {
    if (est.weight_on_wheels || bb.engine_failure_detected) {
        va_mode_active_ = false;
        va_hold_s_ = 0.0;
        core_escape_active_ = false;
        escape_hdg_true_deg_.reset();
        bb.turbulence_va_mode_active = false;
        return false;
    }

    double min_conv_edge_nm = 1e9;
    const chart::FisbNexradCell* nearest_core = nullptr;
    double nearest_core_edge_m = 1e12;
    if (est.valid_position && !bb.sensors.fisb_nexrad_cells.empty()) {
        const double dist_dest_m = chart::distance_m(
            chart::LatLon{est.lat_deg, est.lon_deg},
            chart::LatLon{destination.ref_lat_deg, destination.ref_lon_deg});
        const double gs_mps = std::max(28.0, est.groundspeed_mps);
        const double t_dest_eta_s = dist_dest_m / gs_mps;

        for (const auto& cell : bb.sensors.fisb_nexrad_cells) {
            if (cell.max_dbz < 40.0 && !cell.convective) {
                continue;
            }
            const double r_core_m =
                std::max(1500.0, cell.radius_nm * chart::M_PER_NM);
            const double d_now_m = chart::distance_m(
                chart::LatLon{est.lat_deg, est.lon_deg},
                chart::LatLon{cell.center_lat_deg, cell.center_lon_deg});
            const double edge_nm = (d_now_m - r_core_m) / chart::M_PER_NM;
            min_conv_edge_nm = std::min(min_conv_edge_nm, edge_nm);

            if (cell.convective && cell.max_dbz >= 46.0 && (d_now_m - r_core_m) < nearest_core_edge_m) {
                nearest_core_edge_m = d_now_m - r_core_m;
                nearest_core = &cell;
            }

            if ((!dest_diversion_latched_) && (!bb.weather_diversion_active) &&
                (cell.convective && cell.max_dbz >= 48.0) &&
                dist_dest_m > 5500.0 && dist_dest_m <= 36000.0) {
                const auto u_drift = chart::heading_to_unit_en(cell.drift_heading_true_deg);
                const double drift_m =
                    std::max(0.0, cell.drift_speed_kt * chart::KT_TO_MPS * t_dest_eta_s);
                const auto adv_ll = chart::enu_to_latlon(
                    chart::EnuCoord{drift_m * u_drift.east_m, drift_m * u_drift.north_m},
                    chart::LatLonRef{chart::LatLon{cell.center_lat_deg, cell.center_lon_deg}});
                const double d_dest_cell_m = chart::distance_m(
                    chart::LatLon{destination.ref_lat_deg, destination.ref_lon_deg}, adv_ll);
                if (d_dest_cell_m <= r_core_m + 1.2 * chart::M_PER_NM) {
                    dest_diversion_latched_ = true;
                    pending_dest_diversion_ = true;
                    bb.storm_avoidance_active = true;
                    bb.log_event("DESTINATION_THUNDERSTORM_CELL_COVERED_" + destination.icao);
                }
            }
        }
    }

    const bool want_va_mode = est.severe_turbulence_detected || (min_conv_edge_nm <= 4.5);
    if (want_va_mode) {
        if (!va_mode_active_) {
            va_mode_active_ = true;
            bb.log_event("SEVERE_TURBULENCE_VA_PENETRATION_ACTIVE");
        }
        va_hold_s_ = 8.0;
    } else if (va_mode_active_) {
        va_hold_s_ = std::max(0.0, va_hold_s_ - bb.dt);
        if (va_hold_s_ <= 0.0) {
            va_mode_active_ = false;
            bb.log_event("SEVERE_TURBULENCE_VA_CLEARED");
        }
    }
    bb.turbulence_va_mode_active = va_mode_active_;

    const bool blocked_phase =
        (bb.phase == chart::FlightPhase::TakeoffRoll ||
         bb.phase == chart::FlightPhase::InstrumentApproach ||
         bb.phase == chart::FlightPhase::HoldingPattern ||
         bb.phase == chart::FlightPhase::MissedApproach ||
         bb.phase == chart::FlightPhase::ApproachAndLanding ||
         bb.phase == chart::FlightPhase::RolloutAndExit ||
         bb.phase == chart::FlightPhase::TaxiToParking ||
         bb.phase == chart::FlightPhase::ShutdownAndSecure) ||
        (est.radar_alt_valid && est.wheel_agl_ft < 450.0);

    if (blocked_phase || nearest_core == nullptr || !est.valid_position) {
        core_escape_active_ = false;
        escape_hdg_true_deg_.reset();
        return false;
    }

    const double brg_to_cell = chart::bearing_deg(chart::GeoSegment2D{
        {est.lat_deg, est.lon_deg},
        {nearest_core->center_lat_deg, nearest_core->center_lon_deg},
    });
    const double cur_trk = (est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
    const double diff_to_cell = std::abs(chart::heading_diff_deg(brg_to_cell, cur_trk));

    if (!core_escape_active_) {
        if (nearest_core_edge_m <= 1.6 * chart::M_PER_NM && diff_to_cell < 85.0) {
            core_escape_active_ = true;
            bb.storm_avoidance_active = true;
            const double cand_left = chart::wrap_360(brg_to_cell - 120.0);
            const double cand_right = chart::wrap_360(brg_to_cell + 120.0);
            double chosen =
                (std::abs(chart::heading_diff_deg(cand_left, cur_trk)) <=
                 std::abs(chart::heading_diff_deg(cand_right, cur_trk)))
                    ? cand_left
                    : cand_right;
            if (terrain_ != nullptr) {
                const auto u_l = chart::heading_to_unit_en(cand_left);
                const auto u_r = chart::heading_to_unit_en(cand_right);
                const chart::LatLonRef own_ref{chart::LatLon{est.lat_deg, est.lon_deg}};
                const auto ll_l = chart::enu_to_latlon(
                    chart::EnuCoord{7000.0 * u_l.east_m, 7000.0 * u_l.north_m}, own_ref);
                const auto ll_r = chart::enu_to_latlon(
                    chart::EnuCoord{7000.0 * u_r.east_m, 7000.0 * u_r.north_m}, own_ref);
                const double terr_l = terrain_->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, ll_l}, 10, 0.01);
                const double terr_r = terrain_->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, ll_r}, 10, 0.01);
                if (terr_l + 600.0 < terr_r) {
                    chosen = cand_left;
                } else if (terr_r + 600.0 < terr_l) {
                    chosen = cand_right;
                }
            }
            escape_hdg_true_deg_ = chosen;
            bb.log_event("CONVECTIVE_CORE_PROXIMITY_ESCAPE");
        } else {
            return false;
        }
    } else {
        if (nearest_core_edge_m >= 2.4 * chart::M_PER_NM) {
            core_escape_active_ = false;
            escape_hdg_true_deg_.reset();
            bb.log_event("CONVECTIVE_CORE_CLEAR_RESUMING_ROUTE");
            return false;
        }
        if (escape_hdg_true_deg_.has_value()) {
            const double side_sign =
                (chart::heading_diff_deg(*escape_hdg_true_deg_, brg_to_cell) >= 0.0) ? 1.0 : -1.0;
            escape_hdg_true_deg_ = chart::wrap_360(brg_to_cell + side_sign * 120.0);
        }
    }

    auto& act = bb.actuators;
    act.bus.carb_heat = 0;
    if (act.bus.flaps_detent_deg > 0 && (!est.flaps_inoperable)) {
        act.bus.flaps_detent_deg = 0;
    }
    const double va_ias = std::min(95.0, 86.5 * std::max(1.0, est.weight_scale_factor));
    double hold_alt = est.alt_msl_ft;
    if (terrain_ != nullptr) {
        hold_alt = std::max(hold_alt, terrain_->elevation_ft(chart::LatLon{est.lat_deg, est.lon_deg}) + 1000.0);
    }
    (void)tecs_.step(
        est,
        act,
        bb.dt,
        control::TecsTargets{
            va_ias,
            hold_alt,
            std::nullopt,
            control::TecsLimits{-600.0, 600.0, -5.0, 8.5, 0.0, 1.0},
        });
    (void)lateral_.track_heading(
        est,
        act,
        bb.dt,
        escape_hdg_true_deg_.value_or(cur_trk),
        control::HeadingReference::GROUND_TRACK,
        20.0);
    (void)chart::transition_phase(bb.phase, chart::FlightPhase::ConvectiveStormEscape);
    bb.active_checklist = {chart::ChecklistId::CONVECTIVE_STORM_ESCAPE, {}};
    bb.storm_avoidance_active = true;
    return true;
}

}  // namespace leftseat::pilot::executive
