#include "test_harness.hpp"

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/control/glide.hpp"
#include "leftseat/pilot/control/holding.hpp"
#include "leftseat/pilot/control/ifr_procedures.hpp"
#include "leftseat/pilot/control/ils.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/mixture.hpp"
#include "leftseat/pilot/control/takeoff.hpp"
#include "leftseat/pilot/control/taxi.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace {

using namespace leftseat;

pilot::EstimatedState make_est_base(double lat, double lon, double alt_msl_ft, double hdg_deg, double ias_kt) {
    pilot::EstimatedState est{};
    est.valid_position = true;
    est.lat_deg = lat;
    est.lon_deg = lon;
    est.alt_msl_ft = alt_msl_ft;
    est.wheel_agl_ft = std::max(0.0, alt_msl_ft - 4.0);
    est.radar_alt_valid = true;
    est.heading_true_deg = hdg_deg;
    est.heading_mag_deg = chart::wrap_360(hdg_deg - 13.0);
    est.track_true_deg = hdg_deg;
    est.ias_kt = ias_kt;
    est.ias_mps = ias_kt * chart::KT_TO_MPS;
    est.groundspeed_kt = ias_kt;
    est.groundspeed_mps = ias_kt * chart::KT_TO_MPS;
    est.pitch_deg = 1.5;
    est.roll_deg = 0.0;
    est.vsi_fpm = 0.0;
    est.flare_vs_fpm = 0.0;
    est.weight_on_wheels = false;
    est.bus_voltage_v = 28.0;
    est.avionics_powered = true;
    est.turn_coord_powered = true;
    est.gps_valid = true;
    est.gps_waas_lpv_valid = true;
    est.runway_in_sight = true;
    est.weight_scale_factor = 1.0;
    est.vacuum_inhg = 5.0;
    est.oat_c = 15.0;
    return est;
}

LS_TEST(dead_stick_glide_effective_ld_headwind_and_flare) {
    // 1. Direct regression check on compute_effective_glide_ratio with GlidePolarParams (glide.cpp fix)
    const double ld_zero_wind = chart::compute_effective_glide_ratio(
        0.0, chart::WindVectorMps{0.0, 0.0}, 2000.0, 15.0, chart::GlidePolarParams{8.8, 65.0, 0.0});
    const double ld_headwind = chart::compute_effective_glide_ratio(
        0.0, chart::WindVectorMps{0.0, -10.0}, 2000.0, 15.0, chart::GlidePolarParams{8.8, 65.0, 0.0});
    const double ld_tailwind = chart::compute_effective_glide_ratio(
        0.0, chart::WindVectorMps{0.0, 10.0}, 2000.0, 15.0, chart::GlidePolarParams{8.8, 65.0, 0.0});
    LS_CHECK(ld_headwind < ld_zero_wind);
    LS_CHECK(ld_tailwind > ld_zero_wind);
    LS_CHECK(ld_zero_wind > 5.0 && ld_zero_wind < 12.0);

    // 2. DeadStickGlideController headwind vs tailwind excess altitude sensitivity
    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    pilot::control::DeadStickGlideController glide_hw(tecs, lat, 2500.0, chart::SurfaceContamination::DRY);
    pilot::control::DeadStickGlideController glide_tw(tecs, lat, 2500.0, chart::SurfaceContamination::DRY);

    chart::GlideCandidate site{};
    site.site_id = "KPAO_31";
    site.site_type = chart::EmergencySiteType::RUNWAY;
    site.lat_deg = 37.4611;
    site.lon_deg = -122.1150;
    site.elevation_ft = 4.0;
    site.heading_true_deg = 323.0;
    site.length_ft = 2443.0;
    site.width_ft = 70.0;

    auto [ue, un] = chart::heading_to_unit_en(site.heading_true_deg);
    auto [ac_lat, ac_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-2800.0 * ue, -2800.0 * un},
        chart::LatLonRef{chart::LatLon{site.lat_deg, site.lon_deg}});

    auto est_hw = make_est_base(ac_lat, ac_lon, 2500.0, 323.0, 65.0);
    est_hw.prop_windmilling = true;
    est_hw.wind_east_mps = -10.0 * ue;
    est_hw.wind_north_mps = -10.0 * un;  // 20 kt headwind

    auto est_tw = est_hw;
    est_tw.wind_east_mps = 10.0 * ue;
    est_tw.wind_north_mps = 10.0 * un;   // 20 kt tailwind

    auto ctrl_hw = pilot::PilotControlState::cold_and_dark();
    auto ctrl_tw = pilot::PilotControlState::cold_and_dark();
    const auto st_hw = glide_hw.step(est_hw, ctrl_hw, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    const auto st_tw = glide_tw.step(est_tw, ctrl_tw, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    LS_CHECK(st_tw.height_excess_ft > st_hw.height_excess_ft);

    // 3. High-key orbit, final glide + forward slip + flap mgmt (icing cap <= 10 deg), flare, and rollout
    pilot::control::DeadStickGlideController glide(tecs, lat, 3200.0, chart::SurfaceContamination::WET);
    auto [orbit_lat, orbit_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-2600.0 * ue, -2600.0 * un},
        chart::LatLonRef{chart::LatLon{site.lat_deg, site.lon_deg}});
    auto est = make_est_base(orbit_lat, orbit_lon, 3200.0, 323.0, 68.0);
    auto ctrl = pilot::PilotControlState::cold_and_dark();
    auto gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    LS_CHECK(gs.subphase == pilot::control::DeadStickSubphase::HIGH_KEY_ORBIT);
    LS_CHECK(glide.orbiting());

    // Descend closer -> FINAL_GLIDE + flaps + forward slip
    auto [fin_lat, fin_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-1400.0 * ue, -1400.0 * un},
        chart::LatLonRef{chart::LatLon{site.lat_deg, site.lon_deg}});
    est.lat_deg = fin_lat;
    est.lon_deg = fin_lon;
    est.alt_msl_ft = 950.0;
    est.wheel_agl_ft = 946.0;
    est.flaps_deg = 20.0;
    gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    LS_CHECK(gs.subphase == pilot::control::DeadStickSubphase::FINAL_GLIDE);
    LS_CHECK(gs.flaps_cmd_deg >= 20);
    LS_CHECK(gs.forward_slip_active);

    // Icing caps flaps <= 10 deg
    est.airframe_icing_suspected = true;
    ctrl.bus.flaps_detent_deg = 0u;
    gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    LS_CHECK(gs.flaps_cmd_deg <= 10);
    est.airframe_icing_suspected = false;

    // High-DA flare
    est.alt_msl_ft = 6520.0;
    est.wheel_agl_ft = 20.0;
    est.vsi_fpm = -700.0;
    est.flare_vs_fpm = -700.0;
    site.elevation_ft = 6500.0;
    gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    LS_CHECK(gs.subphase == pilot::control::DeadStickSubphase::FLARE);
    LS_CHECK(ctrl.bus.elevator >= 0.0f);

    // Touchdown & rollout -> STOPPED
    est.weight_on_wheels = true;
    est.wheel_agl_ft = 0.0;
    est.groundspeed_kt = 45.0;
    for (int i = 0; i < 6; ++i) {
        gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    }
    LS_CHECK(gs.subphase == pilot::control::DeadStickSubphase::ROLLOUT);
    LS_CHECK(gs.touchdown_detected);

    est.groundspeed_kt = 1.0;
    for (int i = 0; i < 30; ++i) {
        gs = glide.step(est, ctrl, 0.05, site, pilot::control::FlapAvailability::AVAILABLE);
    }
    LS_CHECK(gs.subphase == pilot::control::DeadStickSubphase::STOPPED);
    LS_CHECK(gs.stopped);

    glide.reset(500.0);
    LS_CHECK(glide.is_efato);
}

LS_TEST(tecs_and_l1_lateral_modes) {
    pilot::control::TECSController tecs;
    tecs.reset(0.60, 2.0, 0.0);
    auto est = make_est_base(37.46, -122.11, 3500.0, 270.0, 95.0);
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. Nominal ALT hold
    auto to1 = tecs.step(est, ctrl, 0.02, pilot::control::TecsTargets{95.0, 3500.0, std::nullopt});
    LS_CHECK(std::isfinite(to1.throttle) && std::isfinite(to1.elevator));

    // 2. VS hold
    auto to2 = tecs.step(est, ctrl, 0.02, pilot::control::TecsTargets{85.0, std::nullopt, 500.0});
    LS_CHECK_NEAR(to2.vs_cmd_fpm, 500.0, 1e-3);

    // 3. Underspeed protection & engine_out dominance
    est.ias_kt = 50.0;
    est.stall_warning = true;
    auto to3 = tecs.step(est, ctrl, 0.02, pilot::control::TecsTargets{95.0, 3500.0, std::nullopt});
    LS_CHECK(to3.underspeed_active);
    LS_CHECK_NEAR(to3.throttle, 1.0, 1e-4);

    auto to4 = tecs.step(
        est,
        ctrl,
        0.02,
        pilot::control::TecsTargets{
            65.0,
            std::nullopt,
            std::nullopt,
            pilot::control::TecsLimits{-2000.0, 1000.0, -9.0, 6.0, 0.0, 1.0},
            pilot::control::EngineCondition::ENGINE_OUT,
            pilot::control::TecsPriority::SPEED_PRIORITY});
    LS_CHECK_NEAR(to4.throttle, 0.0, 1e-6);

    // 4. L1LateralController: apply_bank_and_yaw, track_heading, track_line, partial panel
    pilot::control::L1LateralController lat;
    lat.reset();
    auto [ail1, rud1] = lat.apply_bank_and_yaw(est, ctrl, 0.02, 15.0, 25.0, 0.10);
    LS_CHECK(std::isfinite(ail1));
    LS_CHECK_NEAR(rud1, 0.10, 1e-5);

    auto lo_hdg = lat.track_heading(est, ctrl, 0.02, 310.0, pilot::control::HeadingReference::GROUND_TRACK, 25.0);
    LS_CHECK(lo_hdg.bank_cmd_deg > 0.0);

    est.east_m = 50.0;
    est.north_m = 100.0;
    est.groundspeed_kt = 90.0;
    est.groundspeed_mps = 90.0 * chart::KT_TO_MPS;
    auto lo_line = lat.track_line(
        est,
        ctrl,
        0.02,
        chart::EnuSegment{chart::EnuCoord{0.0, 0.0}, chart::EnuCoord{0.0, 5000.0}},
        pilot::control::L1TrackParams{});
    LS_CHECK(std::isfinite(lo_line.bank_cmd_deg));
    LS_CHECK_NEAR(lo_line.cross_track_m, 50.0, 1e-2);

    est.partial_panel_active = true;
    (void)lat.track_heading(est, ctrl, 0.02, 20.0, pilot::control::HeadingReference::HEADING, 30.0);
    LS_CHECK(std::abs(ctrl.bus.aileron) <= 0.22f + 1e-4f);
}

LS_TEST(ils_and_ifr_procedures_lpv_downgrade) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* ksfo = world.get_airport("KSFO");
    LS_CHECK(ksfo != nullptr);
    const auto rwy_ref = ksfo->get_runway_by_end("28R");
    LS_CHECK(rwy_ref.thr.ils.has_value());

    // 1. IlsApproachController: IAF_ENROUTE -> LOC_CAPTURE -> ILS_TRACK -> FINAL_LANDING -> GO_AROUND
    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    const auto [ue, un] = chart::heading_to_unit_en(rwy_ref.thr.heading_true_deg);
    const auto [iaf_lat, iaf_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-14000.0 * ue, -14000.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});

    pilot::control::IlsApproachController ils_ctrl(
        *ksfo, "28R", rwy_ref.thr.ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 3000.0}, 1.0);

    auto ctrl = pilot::PilotControlState::cold_and_dark();
    auto est = make_est_base(iaf_lat, iaf_lon, 3000.0, rwy_ref.thr.heading_true_deg, 90.0);
    {
        const auto en = ksfo->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.ils_valid = true;
    est.ils_gs_valid = true;
    est.ils_loc_dots = 0.2;
    est.ils_gs_dots = 0.1;

    auto is1 = ils_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(is1.subphase == pilot::control::IlsSubphase::LOC_CAPTURE ||
             is1.subphase == pilot::control::IlsSubphase::ILS_TRACK ||
             is1.subphase == pilot::control::IlsSubphase::IAF_ENROUTE);

    // On glideslope closer to runway -> ILS_TRACK
    const auto [mid_lat, mid_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-4000.0 * ue, -4000.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
    est.lat_deg = mid_lat;
    est.lon_deg = mid_lon;
    {
        const auto en = ksfo->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.alt_msl_ft = 750.0;
    est.wheel_agl_ft = 737.0;
    auto is2 = ils_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    is2 = ils_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(is2.loc_captured);

    // ATC go-around: advance inside HANDOFF_ALONG_M (-1650 m) -> FINAL_LANDING, then atc_go_around=true
    const auto [final_lat, final_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-1200.0 * ue, -1200.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
    est.lat_deg = final_lat;
    est.lon_deg = final_lon;
    {
        const auto en = ksfo->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.alt_msl_ft = 240.0;
    est.wheel_agl_ft = 227.0;
    (void)ils_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    auto is_ga = ils_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(is_ga.subphase == pilot::control::IlsSubphase::GO_AROUND);
    LS_CHECK(is_ga.go_around_triggered);

    // 2. InstrumentProcedureController: RNAV_LPV -> WAAS lost -> downgrade to RNAV_LNAV + hold/missed
    const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(rnav_proc != nullptr && kpao != nullptr);

    pilot::control::InstrumentProcedureController ifr_ctrl(*kpao, *rnav_proc, tecs, lat, 1.0, 1, 1);
    const auto& iaf = rnav_proc->iaf_fixes.front();
    est = make_est_base(iaf.lat_deg, iaf.lon_deg, iaf.min_alt_msl_ft, rnav_proc->final_course_true_deg, 85.0);
    {
        const auto en = kpao->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.gps_waas_lpv_valid = false;  // force LPV -> LNAV downgrade!
    auto ir1 = ifr_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(ir1.downgraded_to_lnav);
    LS_CHECK(ir1.active_mode == pilot::control::IfrActiveMode::RNAV_LNAV);

    // Trigger missed approach via GPS loss during RNAV final, then verify missed_approach_triggered
    auto ir_hold = ifr_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::HOLD_ACTIVE});
    LS_CHECK(ir_hold.holding_active ||
             ir_hold.subphase == pilot::control::IfrProcedureSubphase::TRANSITION_TO_IAF ||
             ir_hold.subphase == pilot::control::IfrProcedureSubphase::COURSE_REVERSAL_HOLD);
    est.gps_valid = false;
    auto ir_ga = ifr_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(ir_ga.missed_approach_triggered);
    LS_CHECK(ir_ga.rnav_gps_lost);

    // 3. HoldingPatternController: direct / parallel / teardrop entry + full circuit
    LS_CHECK(pilot::control::select_hold_entry(10.0, 360.0, chart::LateralDirection::RIGHT) == chart::HoldingEntryType::DIRECT);
    LS_CHECK(pilot::control::select_hold_entry(170.0, 360.0, chart::LateralDirection::RIGHT) == chart::HoldingEntryType::TEARDROP);
    LS_CHECK(pilot::control::select_hold_entry(250.0, 360.0, chart::LateralDirection::RIGHT) == chart::HoldingEntryType::PARALLEL);
    LS_CHECK(pilot::control::select_hold_entry(190.0, 360.0, chart::LateralDirection::LEFT) == chart::HoldingEntryType::TEARDROP);

    pilot::control::HoldingPatternController hold_ctrl(rnav_proc->missed_hold, *kpao, tecs, lat, 3000.0, 85.0, 1.0);
    est = make_est_base(rnav_proc->missed_hold.fix_lat_deg, rnav_proc->missed_hold.fix_lon_deg, 3000.0, rnav_proc->missed_hold.inbound_course_true_deg, 85.0);
    {
        const auto en = kpao->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    auto hs = hold_ctrl.step(est, ctrl, 0.05, pilot::control::HoldDirective::CONTINUE);
    LS_CHECK(hs.subphase != pilot::control::HoldingSubphase::INBOUND);
    for (int step_i = 0; step_i < 60; ++step_i) {
        est.sim_time_s += 0.5;
        hs = hold_ctrl.step(
            est,
            ctrl,
            0.5,
            step_i > 40 ? pilot::control::HoldDirective::EXIT_AT_FIX : pilot::control::HoldDirective::CONTINUE);
    }
    LS_CHECK(hs.entry_type != chart::HoldingEntryType::NONE);
}

LS_TEST(takeoff_landing_taxi_and_mixture_controllers) {
    const auto kpao = chart::build_kpao_airport();
    const auto rwy_ref = kpao.get_runway_by_end("31");
    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;

    // 1. TakeoffController: STATIC_POWER -> ROLL -> ROTATE -> CLIMB_VX -> CLIMB_VY -> COMPLETE
    pilot::control::TakeoffController to_ctrl(
        kpao, "31", tecs, lat, 400.0, 1.0, 50.0, chart::FieldOpsMode::SHORT_FIELD, 1.0);
    auto ctrl = pilot::PilotControlState::cold_and_dark();
    auto est = make_est_base(rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg, 4.0, rwy_ref.thr.heading_true_deg, 5.0);
    {
        const auto en = kpao.latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.weight_on_wheels = true;
    est.wheel_agl_ft = 0.0;
    est.rpm = 2350.0;
    est.oil_pressure_psi = 75.0;
    est.engine_audible_firing = true;
    est.sim_time_s = 1.0;

    est.rpm = 1800.0;
    auto ts = to_ctrl.step(est, ctrl, 0.05);
    LS_CHECK(ts.subphase == pilot::control::TakeoffSubphase::STATIC_POWER);

    // Step at rpm=2350 transitions STATIC_POWER -> ROLL; then ias=57 transitions ROLL -> ROTATE
    est.rpm = 2350.0;
    est.sim_time_s = 2.0;
    ts = to_ctrl.step(est, ctrl, 0.05);
    LS_CHECK(ts.subphase == pilot::control::TakeoffSubphase::ROLL);

    est.sim_time_s = 5.0;
    est.ias_kt = 57.0;
    est.groundspeed_kt = 57.0;
    ts = to_ctrl.step(est, ctrl, 0.05);
    LS_CHECK(ts.subphase == pilot::control::TakeoffSubphase::ROTATE);

    est.weight_on_wheels = false;
    est.wheel_agl_ft = 35.0;
    est.alt_msl_ft = 39.0;
    est.ias_kt = 63.0;
    est.sim_time_s = 7.0;
    (void)to_ctrl.step(est, ctrl, 0.05);
    est.sim_time_s = 7.5;
    ts = to_ctrl.step(est, ctrl, 0.05);
    LS_CHECK(ts.subphase == pilot::control::TakeoffSubphase::CLIMB_VX ||
             ts.subphase == pilot::control::TakeoffSubphase::GROUND_EFFECT_ACCEL);

    est.wheel_agl_ft = 450.0;
    est.alt_msl_ft = 454.0;
    est.ias_kt = 78.0;
    for (int i = 0; i < 12; ++i) {
        est.sim_time_s += 0.05;
        ts = to_ctrl.step(est, ctrl, 0.05);
    }
    LS_CHECK(ts.complete);

    // 2. ApproachAndLandingController: FINAL -> stabilized gate -> FLARE -> ROLLOUT -> EXIT_READY
    pilot::control::ApproachAndLandingController app_ctrl(
        kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
    const auto [ue, un] = chart::heading_to_unit_en(rwy_ref.thr.heading_true_deg);
    const auto [f_lat, f_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-1200.0 * ue, -1200.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
    est = make_est_base(f_lat, f_lon, 250.0, rwy_ref.thr.heading_true_deg, 65.0);
    {
        const auto en = kpao.latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.wheel_agl_ft = 246.0;
    auto as1 = app_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(as1.subphase == pilot::control::ApproachSubphase::FINAL);

    const auto [fl_lat, fl_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-20.0 * ue, -20.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
    est.lat_deg = fl_lat;
    est.lon_deg = fl_lon;
    {
        const auto en = kpao.latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.wheel_agl_ft = 18.0;
    est.alt_msl_ft = rwy_ref.thr.elevation_ft + 20.0;
    est.vsi_fpm = -450.0;
    est.flare_vs_fpm = -450.0;
    auto as2 = app_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(as2.subphase == pilot::control::ApproachSubphase::FLARE);

    const auto [ro_lat, ro_lon] = chart::enu_to_latlon(
        chart::EnuCoord{80.0 * ue, 80.0 * un},
        chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
    est.lat_deg = ro_lat;
    est.lon_deg = ro_lon;
    {
        const auto en = kpao.latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
        est.east_m = en.east_m;
        est.north_m = en.north_m;
    }
    est.weight_on_wheels = true;
    est.wheel_agl_ft = 0.0;
    est.groundspeed_kt = 40.0;
    for (int i = 0; i < 6; ++i) {
        as2 = app_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    }
    LS_CHECK(as2.subphase == pilot::control::ApproachSubphase::ROLLOUT);
    est.groundspeed_kt = 8.0;
    as2 = app_ctrl.step(est, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(as2.subphase == pilot::control::ApproachSubphase::EXIT_READY);
    LS_CHECK(as2.exit_ready);

    // 3. StanleyTaxiController + POH crosswind taxi controls (full taxiway traversal)
    const auto [ail_tw, ele_tw] = pilot::control::compute_poh_crosswind_taxi_controls(360.0, 45.0, 15.0);
    LS_CHECK(ail_tw > 0.0 && ele_tw <= 0.0);

    const auto route = kpao.route_a_star(chart::RouteAStarOptions{"PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
    LS_CHECK(route.size() >= 2u);
    pilot::control::StanleyTaxiController taxi_ctrl(kpao, route);
    for (std::size_t idx = 0; idx < route.size(); ++idx) {
        auto est_taxi = make_est_base(route[idx].lat_deg, route[idx].lon_deg, kpao.elevation_ft, 310.0, 5.0);
        const auto en_t = kpao.latlon_to_enu(chart::LatLon{route[idx].lat_deg, route[idx].lon_deg});
        est_taxi.east_m = en_t.east_m;
        est_taxi.north_m = en_t.north_m;
        est_taxi.weight_on_wheels = true;
        est_taxi.wheel_agl_ft = 0.0;
        est_taxi.groundspeed_kt = (idx + 1u == route.size()) ? 0.1 : 5.0;
        est_taxi.sim_time_s = static_cast<double>(idx) * 2.0 + 1.0;
        (void)taxi_ctrl.step(est_taxi, ctrl, 0.5, std::nullopt);
    }
    LS_CHECK(taxi_ctrl.active_segment_idx() >= 0);

    // 4. MixtureLeaningController: takeoff lean at high DA + cruise lean sweep
    const double da = pilot::control::estimate_density_altitude_ft(6500.0, 29.92, 25.0);
    LS_CHECK(da > 7000.0);

    pilot::control::MixtureLeaningController mix;
    pilot::AvionicsSensorInput s_mix{};
    s_mix.altimeter_ft = 6500.0;
    s_mix.oat_c = 25.0;
    s_mix.tach_rpm = 2200.0;
    s_mix.egt_f = 1250.0;
    s_mix.bus_voltage_v = 28.0;
    for (int i = 0; i < 180; ++i) {
        s_mix.sim_time_s += 0.1;
        const double m = mix.commanded_mixture();
        s_mix.egt_f = 1480.0 - 1500.0 * (m - 0.72) * (m - 0.72);
        s_mix.tach_rpm = 2320.0 - 1200.0 * (m - 0.75) * (m - 0.75);
        (void)mix.step_takeoff_lean(s_mix, ctrl, 0.1);
    }
    LS_CHECK(mix.is_leaned());

    mix.reset(1.0);
    for (int i = 0; i < 200; ++i) {
        const double m = mix.commanded_mixture();
        s_mix.egt_f = 1460.0 - 1600.0 * (m - 0.74) * (m - 0.74);
        s_mix.tach_rpm = 2400.0 - 1250.0 * (m - 0.76) * (m - 0.76);
        (void)mix.step_cruise_lean(s_mix, ctrl, 0.1, 6500.0);
    }
    LS_CHECK(mix.commanded_mixture() < 0.95);
}

LS_TEST(gnc_controllers_deep_edge_and_failure_coverage) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    LS_CHECK(kpao != nullptr && ksfo != nullptr);
    const auto rwy_ref = kpao->get_runway_by_end("31");
    const auto [ue, un] = chart::heading_to_unit_en(rwy_ref.thr.heading_true_deg);

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. DeadStickGlideController: high-key orbit, forward-slip, icing flap limit, allow_flaps=false, high-DA flare, wet & dry rollout
    {
        pilot::control::DeadStickGlideController glide(tecs, lat, 3500.0, chart::SurfaceContamination::WET);
        glide.is_efato = true;
        chart::GlideCandidate tgt{};
        tgt.site_id = "KPAO_31";
        tgt.lat_deg = rwy_ref.thr.lat_deg;
        tgt.lon_deg = rwy_ref.thr.lon_deg;
        tgt.elevation_ft = 4.0;
        tgt.heading_true_deg = rwy_ref.thr.heading_true_deg;
        tgt.length_ft = 2443.0;
        tgt.width_ft = 70.0;

        // EFATO sets subphase to FINAL_GLIDE
        auto est = make_est_base(rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg, 2600.0, 90.0, 65.0);
        est.wheel_agl_ft = 2596.0;
        auto st_orbit = glide.step(est, ctrl, 0.05, tgt, pilot::control::FlapAvailability::AVAILABLE);
        LS_CHECK(st_orbit.subphase == pilot::control::DeadStickSubphase::FINAL_GLIDE);

        // Final approach excess energy with icing & partial panel -> slip & 10-deg flap cap
        const auto [f_lat, f_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1200.0 * ue, -1200.0 * un},
            chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
        est = make_est_base(f_lat, f_lon, 1100.0, rwy_ref.thr.heading_true_deg, 65.0);
        est.wheel_agl_ft = 1096.0;
        est.airframe_icing_suspected = true;
        est.partial_panel_active = true;
        (void)glide.step(est, ctrl, 0.05, tgt, pilot::control::FlapAvailability::AVAILABLE);
        (void)glide.step(est, ctrl, 0.05, tgt, pilot::control::FlapAvailability::INOPERABLE);

        // High-DA flare + wet rollout -> stopped
        glide.reset(2000.0);
        tgt.elevation_ft = 6200.0;
        const auto [fl_lat, fl_lon] = chart::enu_to_latlon(
            chart::EnuCoord{50.0 * ue, 50.0 * un},
            chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
        est = make_est_base(fl_lat, fl_lon, 6218.0, rwy_ref.thr.heading_true_deg, 60.0);
        est.wheel_agl_ft = 18.0;
        est.oat_c = 28.0;
        est.vsi_fpm = -500.0;
        (void)glide.step(est, ctrl, 0.05, tgt, pilot::control::FlapAvailability::AVAILABLE);

        est.weight_on_wheels = true;
        est.wheel_agl_ft = 0.0;
        est.groundspeed_kt = 35.0;
        (void)glide.step(est, ctrl, 0.05, tgt, pilot::control::FlapAvailability::AVAILABLE);
        est.groundspeed_kt = 0.2;
        for (int k = 0; k < 25; ++k) {
            (void)glide.step(est, ctrl, 0.1, tgt, pilot::control::FlapAvailability::AVAILABLE);
        }
    }

    // 2. TakeoffController: SOFT_FIELD + GROUND_EFFECT_ACCEL, AND rejected takeoff ABORT_ROLL -> ABORTED
    {
        pilot::control::TakeoffController to_soft(
            *kpao, "31", tecs, lat, 400.0, 1.0, 50.0, chart::FieldOpsMode::SOFT_FIELD, 1.0);
        auto est = make_est_base(rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg, 4.0, rwy_ref.thr.heading_true_deg, 5.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
            est.east_m = en.east_m;
            est.north_m = en.north_m;
        }
        est.weight_on_wheels = true;
        est.wheel_agl_ft = 0.0;
        est.rpm = 2350.0;
        est.oil_pressure_psi = 75.0;
        est.engine_audible_firing = true;
        est.sim_time_s = 1.0;
        (void)to_soft.step(est, ctrl, 0.05);
        est.sim_time_s = 2.0;
        (void)to_soft.step(est, ctrl, 0.05);
        est.ias_kt = 52.0;
        est.weight_on_wheels = false;
        est.wheel_agl_ft = 4.0;
        est.sim_time_s = 4.0;
        (void)to_soft.step(est, ctrl, 0.05);  // ROLL -> ROTATE or airborne start
        est.sim_time_s = 4.5;
        (void)to_soft.step(est, ctrl, 0.05);
        est.sim_time_s = 5.0;
        (void)to_soft.step(est, ctrl, 0.05);  // GROUND_EFFECT_ACCEL
        est.ias_kt = 65.0;
        est.wheel_agl_ft = 40.0;
        est.sim_time_s = 6.0;
        (void)to_soft.step(est, ctrl, 0.05);  // CLIMB_VX

        // Abort takeoff via oil pressure loss during ROLL
        pilot::control::TakeoffController to_abort(
            *kpao, "31", tecs, lat, 400.0, 1.0, 50.0, chart::FieldOpsMode::NORMAL, 1.0);
        est = make_est_base(rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg, 4.0, rwy_ref.thr.heading_true_deg, 25.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
            est.east_m = en.east_m;
            est.north_m = en.north_m;
        }
        est.weight_on_wheels = true;
        est.wheel_agl_ft = 0.0;
        est.rpm = 2350.0;
        est.oil_pressure_psi = 75.0;
        est.engine_audible_firing = true;
        est.sim_time_s = 1.0;
        (void)to_abort.step(est, ctrl, 0.05);
        est.sim_time_s = 3.5;
        (void)to_abort.step(est, ctrl, 0.05);  // ROLL with roll_elapsed >= 2.2 s
        est.rpm = 900.0;
        est.oil_pressure_psi = 8.0;
        for (int k = 0; k < 10; ++k) {
            est.sim_time_s += 0.1;
            (void)to_abort.step(est, ctrl, 0.1);
        }
        LS_CHECK(to_abort.subphase() == pilot::control::TakeoffSubphase::ABORT_ROLL);
        est.groundspeed_kt = 0.1;
        for (int k = 0; k < 12; ++k) {
            est.sim_time_s += 0.1;
            (void)to_abort.step(est, ctrl, 0.1);
        }
        LS_CHECK(to_abort.subphase() == pilot::control::TakeoffSubphase::ABORTED);
    }

    // 3. ApproachAndLandingController: go-arounds (windshear, xwind limit, runway occupied, long float, balked) + no-flap + short-field wet
    {
        auto make_app_est = [&](double along_m, double cross_m, double agl_ft) {
            const auto [re, rn] = std::pair<double, double>{un, -ue};
            const auto [plat, plon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * ue + cross_m * re, along_m * un + cross_m * rn},
                chart::LatLonRef{chart::LatLon{rwy_ref.thr.lat_deg, rwy_ref.thr.lon_deg}});
            auto e = make_est_base(plat, plon, rwy_ref.thr.elevation_ft + agl_ft, rwy_ref.thr.heading_true_deg, 65.0);
            const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
            e.wheel_agl_ft = agl_ft;
            e.rpm = 2000.0;
            e.engine_audible_firing = true;
            return e;
        };

        // Windshear escape
        pilot::control::ApproachAndLandingController a_ws(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::SHORT_FIELD, chart::SurfaceContamination::WET);
        auto e_ws = make_app_est(-600.0, 0.0, 120.0);
        e_ws.stall_warning = true;
        e_ws.vsi_fpm = -1300.0;
        for (int k = 0; k < 8; ++k) {
            (void)a_ws.step(e_ws, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        LS_CHECK(a_ws.subphase() == pilot::control::ApproachSubphase::GO_AROUND);

        // Long float balked landing
        pilot::control::ApproachAndLandingController a_lf(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        auto e_lf = make_app_est(500.0, 0.0, 20.0);
        auto st_lf = a_lf.step(e_lf, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        LS_CHECK(st_lf.subphase == pilot::control::ApproachSubphase::GO_AROUND);

        // Excessive crosswind limit go-around
        pilot::control::ApproachAndLandingController a_xw(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        auto e_xw = make_app_est(-400.0, 0.0, 100.0);
        e_xw.wind_east_mps = 12.0 * un;
        e_xw.wind_north_mps = -12.0 * ue;
        for (int k = 0; k < 10; ++k) {
            (void)a_xw.step(e_xw, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        LS_CHECK(a_xw.subphase() == pilot::control::ApproachSubphase::GO_AROUND);

        // Runway occupied ADS-B go-around
        pilot::control::ApproachAndLandingController a_occ(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        LsfbAdsbEntry_t rwy_tgt{};
        std::memcpy(rwy_tgt.callsign, "TRAFFIC", 7u);
        rwy_tgt.lat_deg = rwy_ref.thr.lat_deg;
        rwy_tgt.lon_deg = rwy_ref.thr.lon_deg;
        rwy_tgt.alt_msl_ft = static_cast<float>(rwy_ref.thr.elevation_ft);
        rwy_tgt.on_ground = 1u;
        auto e_occ = make_app_est(-500.0, 0.0, 150.0);
        auto st_occ = a_occ.step(e_occ, ctrl, 0.05, {rwy_tgt}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        LS_CHECK(st_occ.subphase == pilot::control::ApproachSubphase::GO_AROUND);

        // No-flap + icing final step
        pilot::control::ApproachAndLandingController a_nf(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::SHORT_FIELD, chart::SurfaceContamination::WET);
        auto e_nf = make_app_est(-900.0, 0.0, 190.0);
        e_nf.flaps_inoperable = true;
        e_nf.flaps_deg = 0.0;
        e_nf.airframe_icing_suspected = true;
        (void)a_nf.step(e_nf, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        e_nf.flaps_inoperable = false;
        e_nf.ias_kt = 85.0;
        (void)a_nf.step(e_nf, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    }

    // 4. StanleyTaxiController (soft surface + speed caps + full arrival) & MixtureLeaningController (low DA & roughness)
    {
        (void)pilot::control::compute_poh_crosswind_taxi_controls(360.0, 135.0, 15.0);
        (void)pilot::control::compute_poh_crosswind_taxi_controls(360.0, 315.0, 15.0);
        (void)pilot::control::compute_poh_crosswind_taxi_controls(360.0, 0.0, 1.0);
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{"PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        pilot::control::StanleyTaxiController soft_taxi(
            *kpao,
            route,
            5.0,
            7.2,
            2.8,
            pilot::control::TaxiStopPolicy::STOP_AT_END,
            pilot::control::TaxiSurfaceClass::SOFT_UNPAVED);
        auto e_tx = make_est_base(route.back().lat_deg, route.back().lon_deg, kpao->elevation_ft, 310.0, 0.1);
        const auto en_end = kpao->latlon_to_enu(chart::LatLon{route.back().lat_deg, route.back().lon_deg});
        e_tx.east_m = en_end.east_m;
        e_tx.north_m = en_end.north_m;
        e_tx.weight_on_wheels = true;
        e_tx.groundspeed_kt = 0.1;
        for (int k = 0; k < 25; ++k) {
            e_tx.sim_time_s += 0.1;
            (void)soft_taxi.step(e_tx, ctrl, 0.1, (k < 5) ? std::optional<double>(0.0) : std::optional<double>(2.0));
        }

        pilot::control::MixtureLeaningController mix;
        pilot::AvionicsSensorInput s_low{};
        s_low.altimeter_ft = 500.0;
        s_low.oat_c = 15.0;
        s_low.tach_rpm = 2300.0;
        auto [m_sl, done_sl] = mix.step_takeoff_lean(s_low, ctrl, 0.1);
        LS_CHECK(done_sl);
        LS_CHECK(m_sl.mode == pilot::control::MixtureMode::FULL_RICH);

        mix.reset(1.0);
        s_low.altimeter_ft = 7500.0;
        s_low.oat_c = 25.0;
        s_low.egt_f = 1350.0;
        for (int k = 0; k < 70; ++k) {
            s_low.engine_roughness_g = (k >= 55) ? 0.25 : 0.01;
            (void)mix.step_takeoff_lean(s_low, ctrl, 0.1);
        }
        LS_CHECK(mix.is_leaned());
    }

    // 5. HoldingPatternController full circuit + InstrumentProcedureController VOR_DME full phases
    {
        const auto* vor_proc = world.procedures.find("KLVK", std::nullopt, chart::ApproachType::VOR_DME);
        const auto* klvk = world.get_airport("KLVK");
        if (vor_proc != nullptr && klvk != nullptr) {
            pilot::control::InstrumentProcedureController vor_ctrl(*klvk, *vor_proc, tecs, lat, 1.0, 1, 1);
            const auto& fix0 = vor_proc->iaf_fixes.front();
            auto e_v = make_est_base(fix0.lat_deg, fix0.lon_deg, fix0.min_alt_msl_ft + 400.0, vor_proc->final_course_true_deg, 85.0);
            const auto en0 = klvk->latlon_to_enu(chart::LatLon{e_v.lat_deg, e_v.lon_deg});
            e_v.east_m = en0.east_m;
            e_v.north_m = en0.north_m;
            e_v.vor_valid = true;
            (void)vor_ctrl.step(e_v, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            if (vor_proc->iaf_hold.has_value()) {
                e_v.lat_deg = vor_proc->iaf_hold->fix_lat_deg;
                e_v.lon_deg = vor_proc->iaf_hold->fix_lon_deg;
                for (int k = 0; k < 30; ++k) {
                    e_v.sim_time_s += 1.0;
                    (void)vor_ctrl.step(e_v, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
                }
            }
        }

        const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(rnav_proc != nullptr);
        pilot::control::HoldingPatternController hold(rnav_proc->missed_hold, *kpao, tecs, lat, 3000.0, 85.0, 1.0);
        auto e_h = make_est_base(rnav_proc->missed_hold.fix_lat_deg, rnav_proc->missed_hold.fix_lon_deg, 3000.0, rnav_proc->missed_hold.inbound_course_true_deg, 85.0);
        e_h.wind_east_mps = 4.0;
        e_h.wind_north_mps = -3.0;
        for (int k = 0; k < 260; ++k) {
            e_h.sim_time_s += 1.0;
            const auto [he, hn] = chart::heading_to_unit_en(e_h.heading_true_deg);
            const auto [nlat, nlon] = chart::enu_to_latlon(
                chart::EnuCoord{he * 42.0, hn * 42.0},
                chart::LatLonRef{chart::LatLon{e_h.lat_deg, e_h.lon_deg}});
            e_h.lat_deg = nlat;
            e_h.lon_deg = nlon;
            e_h.heading_true_deg = chart::wrap_360(static_cast<double>(ctrl.guidance.direct_aileron) * 10.0 + e_h.heading_true_deg);
            e_h.track_true_deg = e_h.heading_true_deg;
            (void)hold.step(
                e_h,
                ctrl,
                1.0,
                k > 220 ? pilot::control::HoldDirective::EXIT_AT_FIX : pilot::control::HoldDirective::CONTINUE);
        }
    }
}

LS_TEST(ifr_procedures_holding_ils_and_approach_full_cycles) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    const auto* klvk = world.get_airport("KLVK");
    LS_CHECK(kpao != nullptr && ksfo != nullptr && klvk != nullptr);
    if (kpao == nullptr || ksfo == nullptr || klvk == nullptr) {
        return;
    }

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. HoldingPatternController: TEARDROP, PARALLEL, DME-length, VOR-only nav, reset
    {
        const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(rnav_proc != nullptr);
        chart::HoldingPattern hp = rnav_proc->missed_hold;
        hp.leg_length_nm = 2.5;
        hp.nav_source = chart::HoldingNavSource::VOR;

        pilot::control::HoldingPatternController hold(hp, *kpao, tecs, lat, 3000.0, 85.0, 1.0);
        // Helper to simulate kinematic bank-turn & forward motion along commanded bank/roll
        auto fly_hold = [&](double start_hdg_deg, bool vor_only, int n_steps, bool exit_req_late) {
            hold.reset();
            auto e = make_est_base(hp.fix_lat_deg, hp.fix_lon_deg, 3000.0, start_hdg_deg, 85.0);
            e.gps_valid = !vor_only;
            e.vor_valid = true;
            e.vor_cdi_dots = 1.2;
            e.wind_east_mps = 3.0;
            e.wind_north_mps = -2.0;
            for (int k = 0; k < n_steps; ++k) {
                e.sim_time_s += 1.0;
                const double bank = std::clamp(static_cast<double>(ctrl.guidance.target_bank_deg), -25.0, 25.0);
                const double rate_dps = 9.80665 * std::tan(bank * chart::DEG_TO_RAD) / (85.0 * chart::KT_TO_MPS) * chart::RAD_TO_DEG;
                e.heading_true_deg = chart::wrap_360(e.heading_true_deg + rate_dps * 1.0);
                e.track_true_deg = e.heading_true_deg;
                const auto [he, hn] = chart::heading_to_unit_en(e.heading_true_deg);
                const auto [nlat, nlon] = chart::enu_to_latlon(
                    chart::EnuCoord{he * 43.0, hn * 43.0},
                    chart::LatLonRef{chart::LatLon{e.lat_deg, e.lon_deg}});
                e.lat_deg = nlat;
                e.lon_deg = nlon;
                if (vor_only) {
                    e.vor_cdi_dots = (k % 15 < 8) ? 1.0 : -1.0;
                }
                (void)hold.step(
                    e,
                    ctrl,
                    1.0,
                    (exit_req_late && k > (n_steps - 20)) ? pilot::control::HoldDirective::EXIT_AT_FIX
                                                          : pilot::control::HoldDirective::CONTINUE);
            }
        };
        // Teardrop (inbound + 170 deg)
        fly_hold(chart::wrap_360(hp.inbound_course_true_deg + 170.0), false, 240, true);
        // Parallel (inbound + 250 deg)
        fly_hold(chart::wrap_360(hp.inbound_course_true_deg + 250.0), false, 240, false);
        // Direct with VOR-only nav & DME leg
        fly_hold(hp.inbound_course_true_deg, true, 240, true);
        LS_CHECK(!std::string(pilot::control::to_string(hold.subphase())).empty());
    }

    // 2. InstrumentProcedureController: RNAV_LPV straight-in -> INTERMEDIATE_IF_FAF -> FINAL_APPROACH -> FINAL_LANDING -> EXIT_READY,
    //    AND RNAV_LNAV non-precision VDP & MISSED_APPROACH -> climb -> MISSED_HOLD
    {
        const auto* lpv_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(lpv_proc != nullptr);
        const auto rwy31 = kpao->get_runway_by_end(lpv_proc->runway_end_id);
        const auto [ue31, un31] = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);

        pilot::control::InstrumentProcedureController ifr_lpv(*kpao, *lpv_proc, tecs, lat, 1.0, 0, 1);
        // Place aircraft cleanly aligned along local frame at -12 km -> INTERMEDIATE_IF_FAF -> walk to runway -> FINAL_LANDING -> EXIT_READY
        for (int k = 0; k < 45; ++k) {
            const double along_m = -12500.0 + static_cast<double>(k) * 300.0;
            const auto [plat, plon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * ue31, along_m * un31},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            const double target_agl = std::max(0.0, (-along_m * std::tan(lpv_proc->glidepath_deg * chart::DEG_TO_RAD)) * chart::FT_PER_M);
            auto e = make_est_base(plat, plon, rwy31.thr.elevation_ft + target_agl + 10.0, lpv_proc->final_course_true_deg, 75.0);
            const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
            e.wheel_agl_ft = target_agl;
            e.gps_valid = true;
            e.gps_waas_lpv_valid = true;
            e.runway_in_sight = (along_m > -2500.0);
            e.weight_on_wheels = (along_m > 50.0);
            if (e.weight_on_wheels) {
                e.groundspeed_kt = 5.0;
                e.wheel_agl_ft = 0.0;
            }
            e.sim_time_s = static_cast<double>(k) * 0.5;
            (void)ifr_lpv.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // RNAV_LNAV non-precision at MAP with !runway_in_sight -> MISSED_APPROACH -> climb above +500 ft -> MISSED_HOLD!
        pilot::control::InstrumentProcedureController ifr_lnav(*kpao, *lpv_proc, tecs, lat, 1.0, 0, 1);
        const auto* map_fix = lpv_proc->fix_by_role(chart::ApproachFixRole::MAP);
        const auto* faf_fix = lpv_proc->fix_by_role(chart::ApproachFixRole::FAF);
        if (map_fix != nullptr && faf_fix != nullptr) {
            auto e = make_est_base(faf_fix->lat_deg, faf_fix->lon_deg, faf_fix->min_alt_msl_ft, lpv_proc->final_course_true_deg, 75.0);
            e.gps_valid = true;
            e.gps_waas_lpv_valid = false;
            e.runway_in_sight = false;
            e.wind_east_mps = 6.0;
            e.ias_kt = 75.0;
            ctrl.bus.flaps_detent_deg = 20u;
            e.flaps_deg = 20.0;
            (void)ifr_lnav.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            e.lat_deg = map_fix->lat_deg;
            e.lon_deg = map_fix->lon_deg;
            (void)ifr_lnav.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // MAP missed
            for (int k = 0; k < 10; ++k) {
                e.sim_time_s += 1.0;
                e.alt_msl_ft += 120.0;
                e.wheel_agl_ft += 120.0;
                (void)ifr_lnav.step(e, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // climbs through MISSED_APPROACH -> MISSED_HOLD
            }
            LS_CHECK(ifr_lnav.subphase() == pilot::control::IfrProcedureSubphase::MISSED_APPROACH ||
                     ifr_lnav.subphase() == pilot::control::IfrProcedureSubphase::MISSED_HOLD);
        }

        // VOR_DME intermediate & final checks (check_vor_fixes FROM/TO)
        const auto* vor_proc = world.procedures.find("KLVK", std::nullopt, chart::ApproachType::VOR_DME);
        if (vor_proc != nullptr) {
            pilot::control::InstrumentProcedureController ifr_vor(*klvk, *vor_proc, tecs, lat, 1.0, 0, 1);
            const auto* if_f = vor_proc->fix_by_role(chart::ApproachFixRole::IF);
            const auto* faf_v = vor_proc->fix_by_role(chart::ApproachFixRole::FAF);
            if (if_f != nullptr && faf_v != nullptr) {
                auto ev = make_est_base(if_f->lat_deg, if_f->lon_deg, if_f->min_alt_msl_ft, vor_proc->final_course_true_deg, 82.0);
                ev.vor_valid = true;
                ev.gps_valid = false;
                ev.vor_cdi_dots = 1.2;
                ev.vor_to_from = vor_proc->vor_to_from_final;
                ev.dme_nm = faf_v->dme_nm.value_or(5.0);
                (void)ifr_vor.step(ev, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
                ev.lat_deg = faf_v->lat_deg;
                ev.lon_deg = faf_v->lon_deg;
                ev.alt_msl_ft = faf_v->min_alt_msl_ft;
                (void)ifr_vor.step(ev, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
                ev.runway_in_sight = true;
                (void)ifr_vor.step(ev, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
        }
    }

    // 3. IlsApproachController: full go-around climb -> resequence_after_go_around + reset()
    {
        const auto ksfo_rwy = ksfo->get_runway_by_end("28R");
        const auto [u_e, u_n] = chart::heading_to_unit_en(ksfo_rwy.thr.heading_true_deg);
        const auto [iaf_l_lat, iaf_l_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-8000.0 * u_e, -8000.0 * u_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        LS_CHECK(ksfo_rwy.thr.ils.has_value());
        pilot::control::IlsApproachController ils_ctrl(
            *ksfo, "28R", ksfo_rwy.thr.ils, tecs, lat, chart::GeoPosition{iaf_l_lat, iaf_l_lon, 2000.0}, 1.0);
        const auto [f_lat, f_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1200.0 * u_e, -1200.0 * u_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        auto e = make_est_base(f_lat, f_lon, 250.0, ksfo_rwy.thr.heading_true_deg, 65.0);
        const auto en = ksfo->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
        e.east_m = en.east_m;
        e.north_m = en.north_m;
        e.wheel_agl_ft = 237.0;
        e.ils_valid = true;
        e.ils_gs_valid = true;
        (void)ils_ctrl.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // enters FINAL_LANDING
        (void)ils_ctrl.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});   // triggers GO_AROUND
        for (int k = 0; k < 25; ++k) {
            e.sim_time_s += 0.5;
            e.alt_msl_ft += 40.0;
            e.wheel_agl_ft += 40.0;
            (void)ils_ctrl.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // climbs -> go_around_complete -> resequence_after_go_around
        }
        ils_ctrl.reset();
        LS_CHECK(ils_ctrl.subphase() == pilot::control::IlsSubphase::IAF_ENROUTE);
    }

    // 4. ApproachAndLandingController: OFF_GLIDESLOPE gate, BALKED_LANDING_GUST, SOFT_FIELD + partial-panel crosswind flare & rollout
    {
        const auto rwy31 = kpao->get_runway_by_end("31");
        const auto [ue31, un31] = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
        const double re31 = un31;
    const double rn31 = -ue31;

        // OFF_GLIDESLOPE go-around
        pilot::control::ApproachAndLandingController app_gs(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        const auto [g_lat, g_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-200.0 * ue31, -200.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e_gs = make_est_base(g_lat, g_lon, rwy31.thr.elevation_ft + 240.0, rwy31.thr.heading_true_deg, 65.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{e_gs.lat_deg, e_gs.lon_deg});
            e_gs.east_m = en.east_m;
            e_gs.north_m = en.north_m;
        }
        e_gs.wheel_agl_ft = 175.0;
        auto s_gs = app_gs.step(e_gs, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        LS_CHECK(s_gs.subphase == pilot::control::ApproachSubphase::GO_AROUND);

        // BALKED_LANDING_GUST (roll_deg > 18 at low AGL)
        pilot::control::ApproachAndLandingController app_bk(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        e_gs.wheel_agl_ft = 100.0;
        e_gs.roll_deg = 22.0;
        auto s_bk = app_bk.step(e_gs, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        LS_CHECK(s_bk.subphase == pilot::control::ApproachSubphase::GO_AROUND);

        // SOFT_FIELD + partial-panel + strong crosswind + stall warning in FLARE & full ROLLOUT
        pilot::control::ApproachAndLandingController app_sf(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::SOFT_FIELD, chart::SurfaceContamination::DRY);
        const auto [fl_lat, fl_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-20.0 * ue31 + 2.0 * re31, -20.0 * un31 + 2.0 * rn31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e_sf = make_est_base(fl_lat, fl_lon, rwy31.thr.elevation_ft + 18.0, rwy31.thr.heading_true_deg, 62.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{e_sf.lat_deg, e_sf.lon_deg});
            e_sf.east_m = en.east_m;
            e_sf.north_m = en.north_m;
        }
        e_sf.wheel_agl_ft = 18.0;
        e_sf.partial_panel_active = true;
        e_sf.stall_warning = true;
        e_sf.wind_east_mps = 6.0 * re31;  // ~11.6 kt crosswind (> 10 kt)
        e_sf.wind_north_mps = 6.0 * rn31;
        for (int k = 0; k < 6; ++k) {
            e_sf.wheel_agl_ft = 18.0 - static_cast<double>(k) * 2.5;
            (void)app_sf.step(e_sf, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        // Rollout in SOFT_FIELD across fast -> medium -> slow speeds
        e_sf.weight_on_wheels = true;
        e_sf.wheel_agl_ft = 0.0;
        for (double spd : {48.0, 25.0, 6.0}) {
            e_sf.groundspeed_kt = spd;
            for (int k = 0; k < 5; ++k) {
                (void)app_sf.step(e_sf, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
        }
        app_sf.reset();
        LS_CHECK(app_sf.subphase() == pilot::control::ApproachSubphase::FINAL);
    }
}

LS_TEST(approach_ifr_ils_glide_branch_matrix) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    const auto* klvk = world.get_airport("KLVK");
    LS_CHECK(kpao != nullptr && ksfo != nullptr && klvk != nullptr);
    if (kpao == nullptr || ksfo == nullptr || klvk == nullptr) {
        return;
    }
    const auto rwy31 = kpao->get_runway_by_end("31");
    const auto [ue31, un31] = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
    const double re31 = un31;
    const double rn31 = -ue31;

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. ApproachAndLandingController: gate checks (cross > 22, slow < 54, fast > max_ias, roll > 18, no-flap rollout, short-field wet rollout,
    //    tailwind flare, air-ground traffic ignore, WIND_SHEAR_ESCAPE climb to done)
    {
        auto mk_est = [&](double along_m, double cross_m, double agl_ft, double ias_kt) {
            const auto [plat, plon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * ue31 + cross_m * re31, along_m * un31 + cross_m * rn31},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            auto e = make_est_base(plat, plon, rwy31.thr.elevation_ft + 4.4 + agl_ft, rwy31.thr.heading_true_deg, ias_kt);
            const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
            e.wheel_agl_ft = agl_ft;
            e.rpm = 2000.0;
            e.engine_audible_firing = true;
            return e;
        };

        // Whitespace trim & invalid mode parsing + strongly typed controller init
        LS_CHECK(chart::field_ops_mode_from_string("  normal ") == chart::FieldOpsMode::NORMAL);
        LS_CHECK(!chart::field_ops_mode_from_string("GRAVEL_UNKNOWN").has_value());
        pilot::control::ApproachAndLandingController a_trim(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
        LS_CHECK(a_trim.subphase() == pilot::control::ApproachSubphase::FINAL);

        // Airborne & off-runway ADS-B targets ignored in runway_occupied(), then gate failures individually
        LsfbAdsbEntry_t high_air{};
        high_air.lat_deg = rwy31.thr.lat_deg;
        high_air.lon_deg = rwy31.thr.lon_deg;
        high_air.alt_msl_ft = static_cast<float>(rwy31.thr.elevation_ft + 500.0);
        LsfbAdsbEntry_t far_gnd{};
        far_gnd.lat_deg = kpao->ref_lat_deg + 0.05;
        far_gnd.lon_deg = kpao->ref_lon_deg + 0.05;
        far_gnd.alt_msl_ft = static_cast<float>(rwy31.thr.elevation_ft);
        {
            pilot::control::ApproachAndLandingController ac(
                *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
            auto ec = mk_est(-600.0, 28.0, 110.0, 65.0);
            LS_CHECK(ac.step(ec, ctrl, 0.05, {high_air, far_gnd}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE}).subphase ==
                     pilot::control::ApproachSubphase::GO_AROUND);  // cross > 22
        }
        {
            pilot::control::ApproachAndLandingController ac(
                *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
            auto ec = mk_est(-500.0, 0.0, 95.0, 48.0);
            LS_CHECK(ac.step(ec, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE}).subphase ==
                     pilot::control::ApproachSubphase::GO_AROUND);  // slow < 54
        }
        {
            pilot::control::ApproachAndLandingController ac(
                *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
            auto ec = mk_est(-500.0, 0.0, 95.0, 102.0);
            ec.flaps_inoperable = true;
            ec.flaps_deg = 0.0;
            ec.airframe_icing_suspected = true;
            LS_CHECK(ac.step(ec, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE}).subphase ==
                     pilot::control::ApproachSubphase::GO_AROUND);  // no-flap + icing fast > max_gate_ias
        }
        {
            pilot::control::ApproachAndLandingController ac(
                *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
            auto ec = mk_est(-500.0, 0.0, 210.0, 65.0);
            ec.roll_deg = 22.0;  // hit stabilized gate roll > 18 check (wheel_agl > 200 skips line 254, wait <= 220 gate checks 150)
            ec.wheel_agl_ft = 205.0;
            ec.alt_msl_ft = rwy31.thr.elevation_ft + 4.4 + (574.0) * std::tan(3.0 * chart::DEG_TO_RAD) * chart::FT_PER_M;
            (void)ac.step(ec, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // WIND_SHEAR_ESCAPE full go-around climb until done == true
        {
            pilot::control::ApproachAndLandingController aws(
                *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
            auto ew = mk_est(-600.0, 0.0, 120.0, 50.0);
            ew.stall_warning = true;
            ew.flaps_deg = 20.0;
            for (int k = 0; k < 10; ++k) {
                (void)aws.step(ew, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
            LS_CHECK(aws.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
            ew.vsi_fpm = 400.0;
            ew.ias_kt = 74.0;
            ew.stall_warning = false;
            for (int k = 0; k < 15; ++k) {
                ew.wheel_agl_ft = 120.0 + static_cast<double>(k) * 35.0;
                ew.alt_msl_ft = rwy31.thr.elevation_ft + ew.wheel_agl_ft;
                if (k > 3) {
                    ew.flaps_deg = 0.0;
                }
                (void)aws.step(ew, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
        }

        // SHORT_FIELD wet rollout & NORMAL no-flap tailwind flare -> wet/dry rollout -> EXIT_READY
        for (const auto mode : {chart::FieldOpsMode::SHORT_FIELD, chart::FieldOpsMode::NORMAL}) {
            const bool is_short = (mode == chart::FieldOpsMode::SHORT_FIELD);
            pilot::control::ApproachAndLandingController app(
                *kpao,
                "31",
                tecs,
                lat,
                1.0,
                mode,
                is_short ? chart::SurfaceContamination::WET : chart::SurfaceContamination::DRY);
            auto ef = mk_est(-20.0, 0.0, 15.0, 62.0);
            if (!is_short) {
                ef.flaps_inoperable = true;
                ef.flaps_deg = 0.0;
                ef.wind_east_mps = 5.0 * ue31;  // tailwind > 4 kt
                ef.wind_north_mps = 5.0 * un31;
            }
            (void)app.step(ef, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // FLARE
            ef = mk_est(80.0, 0.0, 0.0, 35.0);
            ef.weight_on_wheels = true;
            ef.groundspeed_kt = 35.0;
            (void)app.step(ef, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // ROLLOUT > 25 kt
            ef.groundspeed_kt = 5.0;
            (void)app.step(ef, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // EXIT_READY
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::EXIT_READY);
        }
    }

    // 2. InstrumentProcedureController: IAF hold (hold_at_iaf_circuits=1) -> INTERMEDIATE -> FINAL_LANDING -> GO_AROUND -> MISSED_HOLD complete + VOR_DME "TO"
    {
        const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(rnav_proc != nullptr);
        chart::InstrumentApproachProcedure proc_with_hold = *rnav_proc;
        if (!proc_with_hold.iaf_hold.has_value()) {
            proc_with_hold.iaf_hold = proc_with_hold.missed_hold;
        }
        pilot::control::InstrumentProcedureController ifr_h(*kpao, proc_with_hold, tecs, lat, 1.0, 1, 1);
        auto e = make_est_base(proc_with_hold.iaf_hold->fix_lat_deg, proc_with_hold.iaf_hold->fix_lon_deg, proc_with_hold.iaf_hold->min_alt_msl_ft, proc_with_hold.iaf_hold->inbound_course_true_deg, 85.0);
        e.partial_panel_active = true;
        for (int k = 0; k < 40; ++k) {
            e.sim_time_s += 1.0;
            const auto [he, hn] = chart::heading_to_unit_en(e.heading_true_deg);
            const auto [nlat, nlon] = chart::enu_to_latlon(
                chart::EnuCoord{he * 42.0, hn * 42.0},
                chart::LatLonRef{chart::LatLon{e.lat_deg, e.lon_deg}});
            e.lat_deg = nlat;
            e.lon_deg = nlon;
            (void)ifr_h.step(e, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // Direct into FINAL_LANDING -> trigger GO_AROUND via atc_go_around=true -> MISSED_APPROACH -> MISSED_HOLD
        const auto [fl_lat, fl_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1200.0 * ue31, -1200.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        pilot::control::InstrumentProcedureController ifr_ga(*kpao, *rnav_proc, tecs, lat, 1.0, 0, 1);
        auto eg = make_est_base(fl_lat, fl_lon, rwy31.thr.elevation_ft + 210.0, rwy31.thr.heading_true_deg, 70.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{eg.lat_deg, eg.lon_deg});
            eg.east_m = en.east_m;
            eg.north_m = en.north_m;
        }
        eg.wheel_agl_ft = 205.0;
        eg.runway_in_sight = true;
        (void)ifr_ga.step(eg, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        eg.lat_deg = rwy31.thr.lat_deg;
        eg.lon_deg = rwy31.thr.lon_deg;
        (void)ifr_ga.step(eg, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        (void)ifr_ga.step(eg, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});  // triggers GO_AROUND inside FINAL_LANDING!
        eg.flaps_deg = 20.0;
        for (int k = 0; k < 8; ++k) {
            eg.sim_time_s += 1.0;
            eg.alt_msl_ft += 100.0;
            eg.wheel_agl_ft += 100.0;
            (void)ifr_ga.step(eg, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // VOR_DME with vor_to_from_final = TO
        const auto* vor_proc = world.procedures.find("KLVK", std::nullopt, chart::ApproachType::VOR_DME);
        if (vor_proc != nullptr) {
            chart::InstrumentApproachProcedure vp_to = *vor_proc;
            vp_to.vor_to_from_final = chart::VorToFrom::TO;
            pilot::control::InstrumentProcedureController ifr_to(*klvk, vp_to, tecs, lat, 1.0, 0, 1);
            auto ev = make_est_base(vp_to.final_legs.front().lat_deg, vp_to.final_legs.front().lon_deg, 2500.0, vp_to.final_course_true_deg, 82.0);
            ev.vor_valid = true;
            ev.gps_valid = false;
            ev.vor_to_from = chart::VorToFrom::TO;
            ev.dme_nm = 5.0;
            (void)ifr_to.step(ev, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            ev.vor_to_from = chart::VorToFrom::OFF;
            (void)ifr_to.step(ev, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
    }

    // 3. IlsApproachController: full progression from IAF_ENROUTE -> LOC_CAPTURE -> ILS_TRACK -> FINAL_LANDING -> EXIT_READY,
    //    AND no-ILS fallback + partial_panel
    {
        const auto ksfo_rwy = ksfo->get_runway_by_end("28R");
        const auto [u_e, u_n] = chart::heading_to_unit_en(ksfo_rwy.thr.heading_true_deg);
        const auto [r_e, r_n] = std::pair<double, double>{u_n, -u_e};
        const auto [iaf_lat, iaf_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-18000.0 * u_e + 1200.0 * r_e, -18000.0 * u_n + 1200.0 * r_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        pilot::control::IlsApproachController ils_full(
            *ksfo, "28R", ksfo_rwy.thr.ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 2500.0}, 1.0);
        for (int k = 0; k < 20; ++k) {
            const double along_m = -18000.0 + static_cast<double>(k) * 950.0;
            const auto [plat, plon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * u_e, along_m * u_n},
                chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
            auto e = make_est_base(plat, plon, 2000.0 - static_cast<double>(k) * 95.0, ksfo_rwy.thr.heading_true_deg, 80.0);
            const auto en = ksfo->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
            e.ils_valid = true;
            e.ils_gs_valid = true;
            e.ils_loc_dots = 0.05;
            e.ils_gs_dots = 0.05;
            e.wheel_agl_ft = std::max(0.0, e.alt_msl_ft - ksfo_rwy.thr.elevation_ft);
            e.weight_on_wheels = (along_m >= 50.0);
            if (e.weight_on_wheels) {
                e.groundspeed_kt = 5.0;
                e.wheel_agl_ft = 0.0;
            }
            (void)ils_full.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // Nullopt ILS + partial_panel
        pilot::control::IlsApproachController ils_none(
            *ksfo, "28R", std::nullopt, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 2500.0}, 1.0);
        auto e_pp = make_est_base(iaf_lat, iaf_lon, 2500.0, ksfo_rwy.thr.heading_true_deg, 85.0);
        e_pp.partial_panel_active = true;
        (void)ils_none.step(e_pp, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
    }

    // 4. DeadStickGlideController: WATER_DITCHING / FORWARD_CORRIDOR / radar_alt_valid=false / EFATO / high-key orbit exit
    {
        pilot::control::DeadStickGlideController gd(tecs, lat, 3000.0, chart::SurfaceContamination::DRY);
        chart::GlideCandidate ditch{};
        ditch.site_id = "BAY_DITCH";
        ditch.site_type = chart::EmergencySiteType::WATER_DITCHING;
        ditch.lat_deg = 37.65;
        ditch.lon_deg = -122.22;
        ditch.elevation_ft = 0.0;
        ditch.heading_true_deg = 310.0;
        ditch.length_ft = 5000.0;
        auto e_d = make_est_base(37.64, -122.21, 1400.0, 310.0, 65.0);
        e_d.radar_alt_valid = false;
        e_d.partial_panel_active = true;
        (void)gd.step(e_d, ctrl, 0.1, ditch, pilot::control::FlapAvailability::AVAILABLE);

        chart::GlideCandidate fwd{};
        fwd.site_id = "FWD_CORR";
        fwd.site_type = chart::EmergencySiteType::FORWARD_CORRIDOR;
        fwd.lat_deg = rwy31.thr.lat_deg;
        fwd.lon_deg = rwy31.thr.lon_deg;
        fwd.elevation_ft = 4.0;
        fwd.heading_true_deg = rwy31.thr.heading_true_deg;
        fwd.length_ft = 2000.0;
        gd.reset(800.0);
        gd.is_efato = true;
        (void)gd.step(e_d, ctrl, 0.1, fwd, pilot::control::FlapAvailability::AVAILABLE);
    }
}

LS_TEST(taxi_holding_ils_ifr_final_branch_matrix) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    const auto* klvk = world.get_airport("KLVK");
    LS_CHECK(kpao != nullptr && ksfo != nullptr && klvk != nullptr);
    if (kpao == nullptr || ksfo == nullptr || klvk == nullptr) {
        return;
    }

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. StanleyTaxiController: parking_brake=1 init, stop_at_end=false, fast stop, strong wind, aligned cruise segment, turn lookahead, traffic caps
    {
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{"PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        ctrl.bus.parking_brake = 1u;
        pilot::control::StanleyTaxiController tx_nostop(
            *kpao,
            route,
            std::nullopt,
            7.2,
            2.8,
            pilot::control::TaxiStopPolicy::PASS_THROUGH,
            pilot::control::TaxiSurfaceClass::PAVED);
        auto e0 = make_est_base(route.front().lat_deg, route.front().lon_deg, kpao->elevation_ft, 310.0, 4.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{route.front().lat_deg, route.front().lon_deg});
            e0.east_m = en.east_m;
            e0.north_m = en.north_m;
        }
        e0.weight_on_wheels = true;
        e0.wind_speed_kt = 12.0;
        e0.wind_east_mps = -6.0;
        e0.yaw_rate_dps = 0.0;
        (void)tx_nostop.step(e0, ctrl, 0.1, std::nullopt);
        (void)tx_nostop.step(e0, ctrl, 0.1, 0.0);
        (void)tx_nostop.step(e0, ctrl, 0.1, 3.0);

        // Near end with stop_at_end=false AND aligned heading
        const auto& plast = route.back();
        auto ee = make_est_base(plast.lat_deg, plast.lon_deg, kpao->elevation_ft, 310.0, 2.0);
        {
            const auto en = kpao->latlon_to_enu(chart::LatLon{plast.lat_deg, plast.lon_deg});
            ee.east_m = en.east_m;
            ee.north_m = en.north_m;
        }
        ee.weight_on_wheels = true;
        (void)tx_nostop.step(ee, ctrl, 0.1, std::nullopt);

        // Fast groundspeed (> 1.2 kt) at hold-short stop_at_end=true
        ctrl.bus.parking_brake = 0u;
        pilot::control::StanleyTaxiController tx_stop(
            *kpao,
            route,
            0.0,
            7.2,
            2.8,
            pilot::control::TaxiStopPolicy::STOP_AT_END,
            pilot::control::TaxiSurfaceClass::PAVED);
        ee.groundspeed_kt = 2.5;
        (void)tx_stop.step(ee, ctrl, 0.1, std::nullopt);
    }

    // 2. HoldingPatternController: LEFT turn + target_alt=nullopt + timed leg + VOR TO->FROM flip + DME + full circuit!
    {
        LS_CHECK(pilot::control::select_hold_entry(10.0, 360.0, chart::LateralDirection::LEFT) ==
                 chart::HoldingEntryType::DIRECT);
        const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(rnav_proc != nullptr);
        chart::HoldingPattern hp = rnav_proc->missed_hold;
        hp.turn_direction = chart::LateralDirection::LEFT;
        hp.leg_length_nm = std::nullopt;
        hp.leg_time_s = 30.0;
        hp.nav_source = chart::HoldingNavSource::VOR;
        hp.vor_freq_mhz = 114.1;

        pilot::control::HoldingPatternController h_vor(hp, *kpao, tecs, lat, std::nullopt, 85.0, 1.0);
        auto e = make_est_base(hp.fix_lat_deg, hp.fix_lon_deg, hp.min_alt_msl_ft, hp.inbound_course_true_deg, 85.0);
        e.gps_valid = false;
        e.vor_valid = true;
        e.dme_nm = 1.5;
        e.vor_to_from = chart::VorToFrom::TO;
        e.vor_cdi_dots = 1.0;
        (void)h_vor.step(e, ctrl, 0.5, pilot::control::HoldDirective::CONTINUE);
        e.vor_to_from = chart::VorToFrom::FROM;  // TO -> FROM station passage trigger!
        for (int k = 0; k < 200; ++k) {
            e.sim_time_s += 1.0;
            const double bank = std::clamp(static_cast<double>(ctrl.guidance.target_bank_deg), -25.0, 25.0);
            const double rate_dps = 9.80665 * std::tan(bank * chart::DEG_TO_RAD) / (85.0 * chart::KT_TO_MPS) * chart::RAD_TO_DEG;
            e.heading_true_deg = chart::wrap_360(e.heading_true_deg + rate_dps);
            e.track_true_deg = e.heading_true_deg;
            const auto [he, hn] = chart::heading_to_unit_en(e.heading_true_deg);
            const auto [nlat, nlon] = chart::enu_to_latlon(
                chart::EnuCoord{he * 42.0, hn * 42.0},
                chart::LatLonRef{chart::LatLon{e.lat_deg, e.lon_deg}});
            e.lat_deg = nlat;
            e.lon_deg = nlon;
            (void)h_vor.step(
                e,
                ctrl,
                1.0,
                k > 180 ? pilot::control::HoldDirective::EXIT_AT_FIX : pilot::control::HoldDirective::CONTINUE);
        }
    }

    // 3. IlsApproachController: full GO_AROUND climb -> go_around_complete -> missed_approach_outbound_ -> resequence + EXIT_READY step
    {
        const auto ksfo_rwy = ksfo->get_runway_by_end("28R");
        const auto [u_e, u_n] = chart::heading_to_unit_en(ksfo_rwy.thr.heading_true_deg);
        const auto [iaf_lat, iaf_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-16000.0 * u_e, -16000.0 * u_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        LS_CHECK(ksfo_rwy.thr.ils.has_value());
        pilot::control::IlsApproachController ils_ga(
            *ksfo, "28R", ksfo_rwy.thr.ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 2500.0}, 1.0);
        const auto [fl_lat, fl_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1200.0 * u_e, -1200.0 * u_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        auto e = make_est_base(fl_lat, fl_lon, 240.0, ksfo_rwy.thr.heading_true_deg, 70.0);
        {
            const auto en = ksfo->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
        }
        e.ils_valid = true;
        e.ils_gs_valid = true;
        e.wheel_agl_ft = 227.0;
        (void)ils_ga.step(e, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // FINAL_LANDING
        (void)ils_ga.step(e, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});   // GO_AROUND
        e.vsi_fpm = 650.0;
        e.ias_kt = 78.0;
        for (int k = 0; k < 20; ++k) {
            const double along_m = 400.0 + static_cast<double>(k) * 35.0;
            const auto [glat, glon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * u_e, along_m * u_n},
                chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
            e.lat_deg = glat;
            e.lon_deg = glon;
            const auto en = ksfo->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg});
            e.east_m = en.east_m;
            e.north_m = en.north_m;
            e.wheel_agl_ft = 100.0 + static_cast<double>(k) * 45.0;
            e.alt_msl_ft = ksfo_rwy.thr.elevation_ft + e.wheel_agl_ft;
            (void)ils_ga.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        // Step through outbound / reintercept in IAF_ENROUTE
        for (int k = 0; k < 10; ++k) {
            (void)ils_ga.step(e, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        // Also step ILS with ils_gs_valid = false and fallback localizer capture (along > -4500, cross < 400)
        pilot::control::IlsApproachController ils_loconly(
            *ksfo, "28R", ksfo_rwy.thr.ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 2500.0}, 1.0);
        const auto [c_lat, c_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-3200.0 * u_e, -3200.0 * u_n},
            chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
        auto e_loc = make_est_base(c_lat, c_lon, 700.0, ksfo_rwy.thr.heading_true_deg, 80.0);
        {
            const auto en = ksfo->latlon_to_enu(chart::LatLon{e_loc.lat_deg, e_loc.lon_deg});
            e_loc.east_m = en.east_m;
            e_loc.north_m = en.north_m;
        }
        e_loc.ils_valid = false;
        e_loc.ils_gs_valid = false;
        e_loc.wheel_agl_ft = 687.0;
        (void)ils_loconly.step(e_loc, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        // EXIT_READY step
        e_loc.lat_deg = ksfo_rwy.thr.lat_deg;
        e_loc.lon_deg = ksfo_rwy.thr.lon_deg;
        {
            const auto en = ksfo->latlon_to_enu(chart::LatLon{e_loc.lat_deg, e_loc.lon_deg});
            e_loc.east_m = en.east_m;
            e_loc.north_m = en.north_m;
        }
        e_loc.weight_on_wheels = true;
        e_loc.wheel_agl_ft = 0.0;
        e_loc.groundspeed_kt = 5.0;
        for (int k = 0; k < 5; ++k) {
            (void)ils_loconly.step(e_loc, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
    }

    // 4. InstrumentProcedureController: atc_hold_active=true at IAF + low-alt MISSED_APPROACH climb + MISSED_HOLD full circuit + EXIT_READY
    {
        const auto* rnav_proc = world.procedures.find("KPAO", std::nullopt, chart::ApproachType::RNAV_LPV);
        LS_CHECK(rnav_proc != nullptr);
        chart::InstrumentApproachProcedure proc = *rnav_proc;
        if (!proc.iaf_hold.has_value()) {
            proc.iaf_hold = proc.missed_hold;
        }
        pilot::control::InstrumentProcedureController ifr_atc(*kpao, proc, tecs, lat, 1.0, 0, 1);
        auto ea = make_est_base(proc.iaf_hold->fix_lat_deg, proc.iaf_hold->fix_lon_deg, proc.iaf_hold->min_alt_msl_ft, proc.iaf_hold->inbound_course_true_deg, 85.0);
        (void)ifr_atc.step(ea, ctrl, 0.5, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::HOLD_ACTIVE});  // atc_hold_active=true!
        // Low-alt MISSED_APPROACH (< thr.elev + 500 -> line 262) then climb into MISSED_HOLD
        ea.alt_msl_ft = 200.0;
        ea.wheel_agl_ft = 196.0;
        ea.gps_valid = false;
        for (int k = 0; k < 10; ++k) {
            ea.sim_time_s += 1.0;
            ea.alt_msl_ft += 75.0;
            ea.wheel_agl_ft += 75.0;
            (void)ifr_atc.step(ea, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        // Keep circling inside MISSED_HOLD
        for (int k = 0; k < 220; ++k) {
            ea.sim_time_s += 1.0;
            const double bank = std::clamp(static_cast<double>(ctrl.guidance.target_bank_deg), -25.0, 25.0);
            const double rate_dps = 9.80665 * std::tan(bank * chart::DEG_TO_RAD) / (82.0 * chart::KT_TO_MPS) * chart::RAD_TO_DEG;
            ea.heading_true_deg = chart::wrap_360(ea.heading_true_deg + rate_dps);
            ea.track_true_deg = ea.heading_true_deg;
            const auto [he, hn] = chart::heading_to_unit_en(ea.heading_true_deg);
            const auto [nlat, nlon] = chart::enu_to_latlon(
                chart::EnuCoord{he * 42.0, hn * 42.0},
                chart::LatLonRef{chart::LatLon{ea.lat_deg, ea.lon_deg}});
            ea.lat_deg = nlat;
            ea.lon_deg = nlon;
            (void)ifr_atc.step(ea, ctrl, 1.0, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
    }
}

LS_TEST(tecs_mixture_glide_highkey_branch_sweep) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);
    const auto rwy31 = kpao->get_runway_by_end("31");
    const auto [ue31, un31] = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. tecs.cpp: pitot_blocked + static_port_blocked + flaps > 2 + stall_warning + partial_panel + engine_out + target_alt=nullopt
    {
        auto e = make_est_base(rwy31.thr.lat_deg, rwy31.thr.lon_deg, 3000.0, 310.0, 80.0);
        e.pitot_blocked = true;
        e.static_port_blocked = true;
        e.partial_panel_active = true;
        e.flaps_deg = 20.0;
        e.stall_warning = true;
        (void)tecs.step(
            e,
            ctrl,
            0.1,
            pilot::control::TecsTargets{
                80.0,
                std::nullopt,
                std::nullopt,
                pilot::control::TecsLimits{-700.0, 700.0, -8.0, 12.0, 0.0, 1.0},
                pilot::control::EngineCondition::OPERATING,
                pilot::control::TecsPriority::BALANCED});
        e.stall_warning = false;
        (void)tecs.step(
            e,
            ctrl,
            0.1,
            pilot::control::TecsTargets{
                80.0,
                4000.0,
                std::nullopt,
                pilot::control::TecsLimits{-700.0, 700.0, -8.0, 12.0, 0.0, 1.0},
                pilot::control::EngineCondition::ENGINE_OUT,
                pilot::control::TecsPriority::SPEED_PRIORITY});
        e.partial_panel_active = false;
        e.pitot_blocked = false;
        e.static_port_blocked = false;
        (void)tecs.step(
            e,
            ctrl,
            0.1,
            pilot::control::TecsTargets{
                80.0,
                std::nullopt,
                std::nullopt,
                pilot::control::TecsLimits{-700.0, 700.0, -8.0, 12.0, 0.0, 1.0},
                pilot::control::EngineCondition::OPERATING,
                pilot::control::TecsPriority::BALANCED});
    }

    // 2. mixture.cpp: takeoff via EGT peak & MIN_SAFE_MIXTURE; cruise saw_real_peak, roughness, and LOCKED_ROP->ENRICHING descent
    {
        pilot::control::MixtureLeaningController m_egt;
        pilot::AvionicsSensorInput sm{};
        sm.altimeter_ft = 6500.0;
        sm.oat_c = 25.0;
        sm.tach_rpm = 2300.0;  // flat RPM so egt_past_peak triggers!
        for (int k = 0; k < 200; ++k) {
            const double m = m_egt.commanded_mixture();
            sm.egt_f = 1500.0 - 3000.0 * (m - 0.72) * (m - 0.72);
            (void)m_egt.step_takeoff_lean(sm, ctrl, 0.1);
        }
        LS_CHECK(m_egt.is_leaned());

        // MIN_SAFE_MIXTURE floor trigger
        pilot::control::MixtureLeaningController m_floor;
        sm.egt_f = 1300.0;
        sm.tach_rpm = 2300.0;
        for (int k = 0; k < 220; ++k) {
            (void)m_floor.step_takeoff_lean(sm, ctrl, 0.1);
        }

        // Cruise: lock ROP cleanly, then descend >= 600 ft to enter ENRICHING!
        pilot::control::MixtureLeaningController m_cr;
        for (int k = 0; k < 200; ++k) {
            const double m = m_cr.commanded_mixture();
            sm.egt_f = 1480.0 - 2500.0 * (m - 0.72) * (m - 0.72);
            sm.tach_rpm = 2400.0 - 1500.0 * (m - 0.74) * (m - 0.74);
            (void)m_cr.step_cruise_lean(sm, ctrl, 0.1, 7500.0);
        }
        for (int k = 0; k < 30; ++k) {
            (void)m_cr.step_cruise_lean(sm, ctrl, 0.1, 6000.0);  // delta alt > 600 -> ENRICHING!
        }

        // Cruise rough stop
        pilot::control::MixtureLeaningController m_rough;
        for (int k = 0; k < 150; ++k) {
            sm.egt_f = 1300.0;
            sm.engine_roughness_g = (k > 80) ? 0.25 : 0.01;
            (void)m_rough.step_cruise_lean(sm, ctrl, 0.1, 6500.0);
        }
    }

    // 3. glide.cpp: HIGH_KEY_ORBIT sustained entry & exit + close aim (<10m) + radar_alt_valid=true flare + WOW at high AGL
    {
        pilot::control::DeadStickGlideController g_hi(tecs, lat, 3200.0, chart::SurfaceContamination::DRY);
        chart::GlideCandidate site{};
        site.site_id = "KPAO_31";
        site.site_type = chart::EmergencySiteType::RUNWAY;
        site.lat_deg = rwy31.thr.lat_deg;
        site.lon_deg = rwy31.thr.lon_deg;
        site.elevation_ft = 4.0;
        site.heading_true_deg = rwy31.thr.heading_true_deg;
        site.length_ft = 2443.0;
        site.width_ft = 70.0;

        // Place at dist_aim_m ~ 3000m, along = -2800m, h_agl = 1800ft -> HIGH_KEY_ORBIT!
        const auto [olat, olon] = chart::enu_to_latlon(
            chart::EnuCoord{-2800.0 * ue31, -2800.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto eg = make_est_base(olat, olon, 1804.0, rwy31.thr.heading_true_deg, 65.0);
        eg.wheel_agl_ft = 1800.0;
        (void)g_hi.step(eg, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
        LS_CHECK(g_hi.orbiting());
        // Exit orbit cleanly as height drops <= threshold
        eg.alt_msl_ft = 604.0;
        eg.wheel_agl_ft = 600.0;
        (void)g_hi.step(eg, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
        LS_CHECK(!g_hi.orbiting());

        // Aimpoint <= 10m & low-DA flare with radar_alt_valid=true & vsi < -480
        const auto [alat, alon] = chart::enu_to_latlon(
            chart::EnuCoord{50.0 * ue31, 50.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto ef = make_est_base(alat, alon, 24.0, rwy31.thr.heading_true_deg, 62.0);
        ef.wheel_agl_ft = 20.0;
        ef.vsi_fpm = -600.0;
        ef.flare_vs_fpm = -600.0;
        ef.radar_alt_valid = true;
        (void)g_hi.step(ef, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
        ef.weight_on_wheels = true;
        ef.wheel_agl_ft = 0.0;
        (void)g_hi.step(ef, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
    }
}

LS_TEST(gnc_ils_ifr_glide_approach_exhaustive) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);
    const auto& rwy31 = kpao->get_runway_by_end("31");
    const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
    const double ue31 = u31.east_m;
    const double un31 = u31.north_m;

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    pilot::PilotControlState ctrl{};

    // 1. ils.cpp: LNAV+V (ils=nullopt), partial panel, high flaps, go-around resequence, ROLLOUT -> EXIT_READY
    {
        const auto [iaf_lat, iaf_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-16000.0 * ue31, -16000.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        pilot::control::IlsApproachController ils_nov(
            *kpao, "31", std::nullopt, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 3000.0}, 1.0);

        // IAF_ENROUTE with partial_panel + flaps>12 + flaps>2 + high alt carb_heat
        auto e = make_est_base(iaf_lat, iaf_lon, 3400.0, rwy31.thr.heading_true_deg, 90.0);
        e.partial_panel_active = true;
        e.flaps_deg = 18.0;
        e.flaps_inoperable = true;
        e.bus_voltage_v = 14.0;
        (void)ils_nov.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        e.flaps_deg = 5.0;
        e.alt_msl_ft = 2800.0;
        (void)ils_nov.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});

        // LOC_CAPTURE -> synthetic GS capture (-5000m along) -> ILS_TRACK -> GO_AROUND -> resequence IAF_ENROUTE
        const auto [p5_lat, p5_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-4200.0 * ue31, -4200.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e_gs = make_est_base(p5_lat, p5_lon, 1500.0, rwy31.thr.heading_true_deg, 80.0);
        ils_nov.set_subphase(pilot::control::IlsSubphase::LOC_CAPTURE);
        (void)ils_nov.step(e_gs, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        (void)ils_nov.step(e_gs, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});  // ATC go-around!

        // Complete GO_AROUND to trigger resequence_after_go_around -> IAF_ENROUTE outbound
        const auto [pga_lat, pga_lon] = chart::enu_to_latlon(
            chart::EnuCoord{500.0 * ue31 + 200.0 * un31, 500.0 * un31 - 200.0 * ue31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e_ga = make_est_base(pga_lat, pga_lon, 1200.0, rwy31.thr.heading_true_deg, 75.0);
        e_ga.vsi_fpm = 600.0;
        for (int i = 0; i < 60; ++i) {
            e_ga.sim_time_s += 0.2;
            e_ga.alt_msl_ft += 2.0;
            e_ga.wheel_agl_ft += 2.0;
            if (ils_nov.subphase() == pilot::control::IlsSubphase::IAF_ENROUTE) break;
            (void)ils_nov.step(e_ga, ctrl, 0.2, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
        if (ils_nov.subphase() == pilot::control::IlsSubphase::IAF_ENROUTE) {
            const auto [pout_lat, pout_lon] = chart::enu_to_latlon(
                chart::EnuCoord{-17500.0 * ue31, -17500.0 * un31},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            auto e_out = make_est_base(pout_lat, pout_lon, 3000.0, rwy31.thr.heading_true_deg, 85.0);
            (void)ils_nov.step(e_out, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }

        // ILS with real IlsApproach + FINAL_LANDING -> ROLLOUT -> EXIT_READY
        chart::IlsApproach real_ils{};
        real_ils.ident = "IPAO";
        real_ils.freq_mhz = 110.3;
        real_ils.course_true_deg = rwy31.thr.heading_true_deg;
        real_ils.course_mag_deg = rwy31.thr.heading_mag_deg;
        real_ils.glideslope_deg = 3.0;
        real_ils.loc_lat_deg = rwy31.opp.lat_deg;
        real_ils.loc_lon_deg = rwy31.opp.lon_deg;
        real_ils.gs_lat_deg = rwy31.thr.lat_deg;
        real_ils.gs_lon_deg = rwy31.thr.lon_deg;
        real_ils.gs_elev_ft = rwy31.thr.elevation_ft;
        pilot::control::IlsApproachController ils_real(
            *kpao, "31", real_ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 3000.0}, 1.0);
        const auto [pfin_lat, pfin_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1400.0 * ue31, -1400.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e_fin = make_est_base(pfin_lat, pfin_lon, rwy31.thr.elevation_ft + 240.0, rwy31.thr.heading_true_deg, 72.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{pfin_lat, pfin_lon}); e_fin.east_m = en.east_m; e_fin.north_m = en.north_m; }
        e_fin.ils_valid = true;
        e_fin.ils_gs_valid = true;
        e_fin.ils_loc_dots = 0.05;
        e_fin.ils_gs_dots = 0.05;
        ils_real.set_subphase(pilot::control::IlsSubphase::LOC_CAPTURE);
        (void)ils_real.step(e_fin, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        const auto [ptd_lat, ptd_lon] = chart::enu_to_latlon(
            chart::EnuCoord{150.0 * ue31, 150.0 * un31},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        e_fin.lat_deg = ptd_lat;
        e_fin.lon_deg = ptd_lon;
        { const auto en = kpao->latlon_to_enu(chart::LatLon{ptd_lat, ptd_lon}); e_fin.east_m = en.east_m; e_fin.north_m = en.north_m; }
        e_fin.alt_msl_ft = rwy31.thr.elevation_ft + 4.4;
        e_fin.wheel_agl_ft = 0.0;
        e_fin.weight_on_wheels = true;
        e_fin.groundspeed_kt = 45.0;
        e_fin.ias_kt = 45.0;
        for (int i = 0; i < 40; ++i) {
            e_fin.groundspeed_kt = std::max(6.0, e_fin.groundspeed_kt - 1.5);
            e_fin.ias_kt = e_fin.groundspeed_kt;
            (void)ils_real.step(e_fin, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
        }
    }

    // 2. ifr_procedures.cpp: VOR/DME ("FROM" & "TO") stepdown progress + RNAV GPS loss missed approach
    {
        for (const auto& [icao, ap] : world.airports) {
            (void)icao;
            const auto procs = world.procedures.for_airport(ap.icao);
            for (const auto* proc_ptr : procs) {
                if (proc_ptr->approach_type == chart::ApproachType::VOR_DME) {
                    // FROM procedure
                    pilot::control::InstrumentProcedureController vor_from(ap, *proc_ptr, tecs, lat, 1.0, 0, 1);
                    auto e_v = make_est_base(proc_ptr->iaf_fixes.empty() ? ap.ref_lat_deg : proc_ptr->iaf_fixes[0].lat_deg,
                                             proc_ptr->iaf_fixes.empty() ? ap.ref_lon_deg : proc_ptr->iaf_fixes[0].lon_deg,
                                             3500.0, proc_ptr->final_course_true_deg, 85.0);
                    e_v.vor_valid = true;
                    e_v.vor_to_from = chart::VorToFrom::TO;
                    e_v.vor_cdi_dots = 0.2;
                    e_v.dme_nm = 1.0;
                    (void)vor_from.step(e_v, ctrl, 0.1);
                    e_v.vor_to_from = chart::VorToFrom::FROM;
                    e_v.dme_nm = 4.5;
                    for (int i = 0; i < 12; ++i) {
                        e_v.sim_time_s += 0.2;
                        e_v.dme_nm += 0.4;
                        (void)vor_from.step(e_v, ctrl, 0.2);
                    }

                    // TO procedure copy
                    chart::InstrumentApproachProcedure p_to = *proc_ptr;
                    p_to.vor_to_from_final = chart::VorToFrom::TO;
                    pilot::control::InstrumentProcedureController vor_to(ap, p_to, tecs, lat, 1.0, 0, 1);
                    e_v.vor_to_from = chart::VorToFrom::TO;
                    e_v.dme_nm = 6.0;
                    (void)vor_to.step(e_v, ctrl, 0.1);
                    e_v.dme_nm = 0.5;
                    (void)vor_to.step(e_v, ctrl, 0.1);
                    break;
                }
            }
        }
        // RNAV GPS loss -> rnav_gps_lost_missed & MISSED_APPROACH
        const auto* rnav_kpao = world.procedures.find("KPAO", std::string("31"), chart::ApproachType::RNAV_LPV);
        if (rnav_kpao != nullptr) {
            pilot::control::InstrumentProcedureController rnav_lost(*kpao, *rnav_kpao, tecs, lat, 1.0, 0, 1);
            auto e_r = make_est_base(kpao->ref_lat_deg, kpao->ref_lon_deg, 3000.0, 310.0, 90.0);
            (void)rnav_lost.step(e_r, ctrl, 0.1);
            e_r.gps_valid = false;
            const auto st_lost = rnav_lost.step(e_r, ctrl, 0.1);
            LS_CHECK(st_lost.rnav_gps_lost || st_lost.missed_approach_triggered);
        }
    }

    // 3. approach.cpp: EVERY stabilized gate failure + LONG_FLOAT + WIND_SHEAR + BALKED_LANDING_GUST + ADS-B incursion
    {
        auto make_final_est = [&](double along_m, double cross_m, double agl_ft, double gs_err_bias_ft) {
            const double re31 = un31;
            const double rn31 = -ue31;
            const auto [pt_lat, pt_lon] = chart::enu_to_latlon(
                chart::EnuCoord{along_m * ue31 + cross_m * re31, along_m * un31 + cross_m * rn31},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            const double aim_m = 74.0 - along_m;
            const double gs_msl = rwy31.thr.elevation_ft + 4.4 + aim_m * std::tan(3.0 * chart::DEG_TO_RAD) * chart::FT_PER_M;
            auto est = make_est_base(pt_lat, pt_lon, gs_msl + gs_err_bias_ft, rwy31.thr.heading_true_deg, 65.0);
            const auto en = kpao->latlon_to_enu(chart::LatLon{pt_lat, pt_lon});
            est.east_m = en.east_m;
            est.north_m = en.north_m;
            est.wheel_agl_ft = agl_ft;
            est.vsi_fpm = -400.0;
            est.flare_vs_fpm = -400.0;
            est.engine_audible_firing = true;
            est.rpm = 1800.0;
            return est;
        };

        // Crosswind > 17.5 kt xwind_limit_s_
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(-600.0, 0.0, 120.0, 0.0);
            e.wind_east_mps = un31 * 12.0;
            e.wind_north_mps = -ue31 * 12.0;
            for (int i = 0; i < 6; ++i) {
                (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
        // Off glideslope negative + low vsi -> WIND_SHEAR_ESCAPE override
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(-600.0, 0.0, 160.0, -90.0);
            e.vsi_fpm = -850.0;
            e.flare_vs_fpm = -850.0;
            const auto st = app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
            LS_CHECK(st.go_around_reason == pilot::control::GoAroundReason::WIND_SHEAR_ESCAPE);
        }
        // Unstable airspeed (high + low), excessive sink, excessive bank, off centerline
        for (int kind = 0; kind < 5; ++kind) {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(-600.0, 0.0, 160.0, 0.0);
            if (kind == 0) e.ias_kt = 48.0;
            if (kind == 1) { e.ias_kt = 99.0; e.flaps_inoperable = true; e.airframe_icing_suspected = true; }
            if (kind == 2) e.vsi_fpm = -1050.0;
            if (kind == 3) e.roll_deg = 22.0;
            if (kind == 4) e = make_final_est(-600.0, 26.0, 160.0, 0.0);
            (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
        // LONG_FLOAT_BALKED_LANDING & FLARE balloon
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(0.45 * rwy31.runway.length_m(), 0.0, 20.0, 0.0);
            (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(20.0, 0.0, 15.0, 0.0);
            (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // enter FLARE
            e.wheel_agl_ft = 32.0;  // balloon >= 25 && < 40 ft
            e.vsi_fpm = 420.0;
            for (int i = 0; i < 6; ++i) {
                (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
        // Wind shear direct escape + runway occupied post-gate incursion
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e = make_final_est(-600.0, 0.0, 160.0, 0.0);
            e.stall_warning = true;
            for (int i = 0; i < 7; ++i) {
                (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});
            }
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
        {
            pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat);
            auto e_ok = make_final_est(-600.0, 0.0, 160.0, 0.0);
            (void)app.step(e_ok, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // gate passes!
            LsfbAdsbEntry_t occ{};
            occ.lat_deg = rwy31.thr.lat_deg;
            occ.lon_deg = rwy31.thr.lon_deg;
            occ.alt_msl_ft = static_cast<float>(rwy31.thr.elevation_ft);
            (void)app.step(e_ok, ctrl, 0.1, {occ}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // RUNWAY_INCURSION_ADSB!
            LS_CHECK(app.subphase() == pilot::control::ApproachSubphase::GO_AROUND);
        }
    }

    // 4. glide.cpp: EMERGENCY_FIELD site, flap energy bands, forward slip entry & all exits, icing/overspeed cap, high DA
    {
        chart::GlideCandidate field{};
        field.site_id = "FLD_1";
        field.site_type = chart::EmergencySiteType::EMERGENCY_FIELD;
        field.lat_deg = rwy31.thr.lat_deg;
        field.lon_deg = rwy31.thr.lon_deg;
        field.elevation_ft = rwy31.thr.elevation_ft;
        field.heading_true_deg = rwy31.thr.heading_true_deg;
        field.length_ft = 2400.0;

        pilot::control::DeadStickGlideController g(tecs, lat, 3000.0, chart::SurfaceContamination::WET);
        const auto [f1_lat, f1_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-1500.0 * ue31, -1500.0 * un31},
            chart::LatLonRef{chart::LatLon{field.lat_deg, field.lon_deg}});
        auto e = make_est_base(f1_lat, f1_lon, 1100.0, field.heading_true_deg, 72.0);
        e.wheel_agl_ft = 1096.0;
        e.oat_c = 42.0;
        e.vsi_fpm = -600.0;
        ctrl.bus.flaps_detent_deg = 0;
        (void)g.step(e, ctrl, 0.1, field, pilot::control::FlapAvailability::AVAILABLE);  // FINAL_GLIDE + flaps 30 + forward slip active!
        e.airframe_icing_suspected = true;
        e.ias_kt = 88.0;
        (void)g.step(e, ctrl, 0.1, field, pilot::control::FlapAvailability::AVAILABLE);  // icing & >82kt flap cap!
        // Exit slip via h_agl_ft <= 180 on EMERGENCY_FIELD (<165 -> flaps 30)
        e.wheel_agl_ft = 140.0;
        e.alt_msl_ft = field.elevation_ft + 140.0;
        e.ias_kt = 70.0;
        e.airframe_icing_suspected = false;
        (void)g.step(e, ctrl, 0.1, field, pilot::control::FlapAvailability::AVAILABLE);
    }
}

LS_TEST(taxi_soft_surface_and_ifr_missed_hold_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* c19 = world.get_airport("1C9");
    LS_CHECK(kpao != nullptr && c19 != nullptr);
    pilot::PilotControlState ctrl{};

    // 1. taxi.cpp: soft surface (TURF / flag), crosswind POH controls (headwind & tailwind),
    //    high-speed brake, in-turn brake, differential steer braking, stop_at_end=false, speed_cap=0
    {
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{"PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        LS_CHECK(route.size() >= 3u);
        const auto& n0 = route[0];
        const auto& n1 = route[1];
        const double hdg = chart::bearing_deg(
            chart::GeoSegment2D{chart::LatLon{n0.lat_deg, n0.lon_deg}, chart::LatLon{n1.lat_deg, n1.lon_deg}});

        // soft_surface=true, stop_at_end=true
        pilot::control::StanleyTaxiController taxi(
            *kpao,
            route,
            std::nullopt,
            9.0,
            5.0,
            pilot::control::TaxiStopPolicy::STOP_AT_END,
            pilot::control::TaxiSurfaceClass::SOFT_UNPAVED);
        auto e = make_est_base(n0.lat_deg, n0.lon_deg, kpao->elevation_ft, chart::wrap_360(hdg + 35.0), 8.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{n0.lat_deg, n0.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.weight_on_wheels = true;
        e.wheel_agl_ft = 0.0;
        e.groundspeed_kt = 8.0;
        e.groundspeed_mps = 8.0 * chart::KT_TO_MPS;
        e.wind_speed_kt = 14.0;
        e.wind_from_true_deg = chart::wrap_360(hdg + 135.0);  // quartering tailwind!
        e.yaw_rate_dps = 6.0;
        (void)taxi.step(e, ctrl, 0.1, 6.0);  // in_turn_or_curve + wind > 8 + traffic_cap

        e.wind_from_true_deg = chart::wrap_360(hdg + 35.0);  // quartering headwind!
        e.groundspeed_kt = 2.8;
        e.groundspeed_mps = 2.8 * chart::KT_TO_MPS;
        e.yaw_rate_dps = 0.5;
        (void)taxi.step(e, ctrl, 0.1, std::nullopt);  // differential steer braking (+35 deg!)
        e.heading_true_deg = chart::wrap_360(hdg - 35.0);
        (void)taxi.step(e, ctrl, 0.1, std::nullopt);  // opposite differential steer braking!

        // Hold short zero speed cap while moving then stopped
        (void)taxi.step(e, ctrl, 0.1, 0.0);
        e.groundspeed_kt = 0.2;
        e.groundspeed_mps = 0.2 * chart::KT_TO_MPS;
        (void)taxi.step(e, ctrl, 0.1, 0.0);

        // Near end with stop_at_end=true & speed=0.1 -> parking brake lock
        const auto& last = route.back();
        e.lat_deg = last.lat_deg;
        e.lon_deg = last.lon_deg;
        { const auto en = kpao->latlon_to_enu(chart::LatLon{last.lat_deg, last.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
        for (int i = 0; i < 6; ++i) {
            e.sim_time_s += 0.15;
            (void)taxi.step(e, ctrl, 0.15, std::nullopt);
        }

        // stop_at_end=false branch
        pilot::control::StanleyTaxiController taxi_nostop(
            *kpao,
            route,
            std::nullopt,
            9.0,
            5.0,
            pilot::control::TaxiStopPolicy::PASS_THROUGH,
            pilot::control::TaxiSurfaceClass::PAVED);
        const auto st_ns = taxi_nostop.step(e, ctrl, 0.1, std::nullopt);
        LS_CHECK(st_ns.arrived);
    }

    // 2. ifr_procedures.cpp: IAF hold -> INTERMEDIATE -> FINAL -> FINAL_LANDING -> EXIT_READY,
    //    plus MISSED_APPROACH climbing above thr+500 -> MISSED_HOLD
    {
        const auto* proc = world.procedures.find("KPAO", std::string("31"), chart::ApproachType::RNAV_LPV);
        LS_CHECK(proc != nullptr && proc->iaf_hold.has_value());
        if (proc == nullptr || !proc->iaf_hold.has_value()) {
            return;
        }
        const auto& iaf_h = *proc->iaf_hold;
        pilot::control::TECSController tecs;
        pilot::control::L1LateralController lat;
        pilot::control::InstrumentProcedureController ipc(*kpao, *proc, tecs, lat, 1.0, 1, 1);

        // Arrive at iaf_hold fix -> COURSE_REVERSAL_HOLD
        auto e = make_est_base(iaf_h.fix_lat_deg, iaf_h.fix_lon_deg,
                               iaf_h.min_alt_msl_ft, proc->final_course_true_deg, 85.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
        auto st = ipc.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::HOLD_ACTIVE});
        LS_CHECK(st.subphase == pilot::control::IfrProcedureSubphase::COURSE_REVERSAL_HOLD ||
                 st.subphase == pilot::control::IfrProcedureSubphase::TRANSITION_TO_IAF);

        // Trigger missed climb & climb past thr+500 into MISSED_HOLD
        pilot::control::InstrumentProcedureController ipc_m(*kpao, *proc, tecs, lat, 1.0, 0, 1);
        const auto& rwy31 = kpao->get_runway_by_end("31");
        auto em = make_est_base(rwy31.thr.lat_deg, rwy31.thr.lon_deg,
                                rwy31.thr.elevation_ft + 250.0, rwy31.thr.heading_true_deg, 72.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{em.lat_deg, em.lon_deg}); em.east_m = en.east_m; em.north_m = en.north_m; }
        em.flaps_deg = 20.0;
        em.gps_valid = false;  // triggers MISSED_APPROACH immediately
        for (int i = 0; i < 20; ++i) {
            em.sim_time_s += 0.2;
            (void)ipc_m.step(em, ctrl, 0.2);
        }
        em.alt_msl_ft = rwy31.thr.elevation_ft + 700.0;
        em.gps_valid = true;
        em.flaps_deg = 0.0;
        em.wheel_agl_ft = 700.0;
        const auto stm = ipc_m.step(em, ctrl, 0.2);  // transitions to MISSED_HOLD!
        LS_CHECK(stm.subphase == pilot::control::IfrProcedureSubphase::MISSED_HOLD);
        (void)ipc_m.step(em, ctrl, 0.2);  // steps MISSED_HOLD controller!
    }
}

LS_TEST(glide_rollout_wet_and_ifr_lpv_lnav_vdp_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ktvl = world.get_airport("KTVL");
    LS_CHECK(kpao != nullptr && ktvl != nullptr);
    const auto& rwy31 = kpao->get_runway_by_end("31");
    const auto& rwy18 = ktvl->get_runway_by_end("18");
    pilot::PilotControlState ctrl{};

    // 1. glide.cpp: high-DA flare branches (vs_pred>35, >-150, stall_warning, no-TC partial panel),
    //    un-WOW bounce in rollout, wet_runway braking >28 & <=28, and STOPPED
    {
        pilot::control::TECSController tecs;
        pilot::control::L1LateralController lat;
        pilot::control::DeadStickGlideController g(
            tecs, lat, rwy18.thr.elevation_ft + 500.0, chart::SurfaceContamination::WET);
        chart::GlideCandidate site{};
        site.site_id = "KTVL_18";
        site.site_type = chart::EmergencySiteType::RUNWAY;
        site.lat_deg = rwy18.thr.lat_deg;
        site.lon_deg = rwy18.thr.lon_deg;
        site.elevation_ft = rwy18.thr.elevation_ft;
        site.heading_true_deg = rwy18.thr.heading_true_deg;
        site.length_ft = rwy18.runway.length_ft;

        auto e = make_est_base(rwy18.thr.lat_deg, rwy18.thr.lon_deg, rwy18.thr.elevation_ft + 25.0, rwy18.thr.heading_true_deg, 62.0);
        e.wheel_agl_ft = 25.0;
        e.oat_c = 38.0;  // KTVL ~6264 ft + hot -> da_scale > 1.08!
        e.vsi_fpm = -600.0;
        e.flare_vs_fpm = -600.0;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);  // enter FLARE at high DA!

        // Ballooning in flare (vs_pred > 35 & vs_pred > 140) + stall_warning + partial_panel without TC
        e.wheel_agl_ft = 12.0;
        e.vsi_fpm = 180.0;
        e.flare_vs_fpm = 180.0;
        e.stall_warning = true;
        e.partial_panel_active = true;
        e.turn_coord_powered = false;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);

        // Mild sink (-100 fpm) + WOW trigger into ROLLOUT
        e.vsi_fpm = -100.0;
        e.flare_vs_fpm = -100.0;
        e.stall_warning = false;
        e.wheel_agl_ft = 4.0;
        e.weight_on_wheels = true;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);  // transitions to ROLLOUT

        // Bounce (!weight_on_wheels in ROLLOUT across vs_chk > -60, < -200, neutral)
        e.weight_on_wheels = false;
        e.vsi_fpm = 20.0; e.flare_vs_fpm = 20.0; e.pitch_deg = 12.0;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
        e.vsi_fpm = -300.0; e.flare_vs_fpm = -300.0;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);
        e.vsi_fpm = -120.0; e.flare_vs_fpm = -120.0;
        (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::AVAILABLE);

        // Wet runway rollout >28 kt -> <=28 kt -> <=1.2 kt STOPPED
        e.weight_on_wheels = true;
        e.wheel_agl_ft = 0.0;
        e.groundspeed_kt = 35.0;
        e.groundspeed_mps = 35.0 * chart::KT_TO_MPS;
        (void)g.step(e, ctrl, 0.4, site, pilot::control::FlapAvailability::AVAILABLE);
        e.groundspeed_kt = 20.0;
        e.groundspeed_mps = 20.0 * chart::KT_TO_MPS;
        (void)g.step(e, ctrl, 0.6, site, pilot::control::FlapAvailability::AVAILABLE);
        e.groundspeed_kt = 0.8;
        e.groundspeed_mps = 0.8 * chart::KT_TO_MPS;
        const auto gst = g.step(e, ctrl, 0.8, site, pilot::control::FlapAvailability::AVAILABLE);
        LS_CHECK(gst.stopped);
    }

    // 2. ifr_procedures.cpp: INTERMEDIATE -> FINAL_APPROACH -> LPV missed (!runway_in_sight),
    //    LPV runway_in_sight -> FINAL_LANDING -> EXIT_READY & GO_AROUND, LNAV VDP & missed, crosswind flaps
    {
        const auto* proc = world.procedures.find("KPAO", std::string("31"), chart::ApproachType::RNAV_LPV);
        LS_CHECK(proc != nullptr);
        const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);

        // LPV captured -> FINAL_APPROACH -> runway_in_sight=false at DA -> missed
        {
            pilot::control::TECSController tecs;
            pilot::control::L1LateralController lat;
            pilot::control::InstrumentProcedureController ipc(*kpao, *proc, tecs, lat, 1.0, 0, 1);
            const auto& ifx = proc->final_legs.front();
            auto e = make_est_base(ifx.lat_deg, ifx.lon_deg, ifx.min_alt_msl_ft, proc->final_course_true_deg, 84.0);
            { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
            (void)ipc.step(e, ctrl, 0.1);  // arrive IAF -> INTERMEDIATE_IF_FAF
            // On final approach at FAF
            const auto* faf = proc->fix_by_role(chart::ApproachFixRole::FAF);
            if (faf != nullptr) {
                e.lat_deg = faf->lat_deg;
                e.lon_deg = faf->lon_deg;
                e.alt_msl_ft = faf->min_alt_msl_ft;
                { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
                e.ias_kt = 85.0;  // > 82.5 flap cap!
                (void)ipc.step(e, ctrl, 0.1);
                // Move inside -1200m at GP altitude with runway_in_sight=false -> capture GP & MISSED_APPROACH
                const auto [pm_lat, pm_lon] = chart::enu_to_latlon(
                    chart::EnuCoord{-1200.0 * u31.east_m, -1200.0 * u31.north_m},
                    chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
                e.lat_deg = pm_lat;
                e.lon_deg = pm_lon;
                e.alt_msl_ft = proc->da_msl_ft.value_or(260.0) - 20.0;
                e.wheel_agl_ft = std::max(50.0, e.alt_msl_ft - rwy31.thr.elevation_ft);
                e.runway_in_sight = false;
                { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
                (void)ipc.step(e, ctrl, 0.1);
                const auto [pm2_lat, pm2_lon] = chart::enu_to_latlon(
                    chart::EnuCoord{-100.0 * u31.east_m, -100.0 * u31.north_m},
                    chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
                e.lat_deg = pm2_lat;
                e.lon_deg = pm2_lon;
                { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
                (void)ipc.step(e, ctrl, 0.1);
                LS_CHECK(ipc.missed_approach_triggered);
            }
        }

        // LNAV downgraded -> FINAL_APPROACH -> VDP enter_final_landing -> rollout EXIT_READY
        {
            pilot::control::TECSController tecs;
            pilot::control::L1LateralController lat;
            pilot::control::InstrumentProcedureController ipc(*kpao, *proc, tecs, lat, 1.0, 0, 1);
            const auto [pfin_lat, pfin_lon] = chart::enu_to_latlon(
                chart::EnuCoord{-1600.0 * u31.east_m, -1600.0 * u31.north_m},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            auto e = make_est_base(proc->final_legs.front().lat_deg, proc->final_legs.front().lon_deg, 2500.0, proc->final_course_true_deg, 75.0);
            e.gps_waas_lpv_valid = false;  // downgrade LPV -> LNAV
            e.wind_east_mps = u31.north_m * 11.0;  // crosswind > 10 kt (max_flaps=10)
            e.wind_north_mps = -u31.east_m * 11.0;
            { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
            (void)ipc.step(e, ctrl, 0.1);
            e.lat_deg = pfin_lat;
            e.lon_deg = pfin_lon;
            e.alt_msl_ft = proc->mda_msl_ft.value_or(450.0) + 100.0;
            e.wheel_agl_ft = e.alt_msl_ft - rwy31.thr.elevation_ft;
            { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
            (void)ipc.step(e, ctrl, 0.1);  // FINAL_APPROACH -> enter_final_landing!
            // Complete landing rollout to EXIT_READY
            const auto [ptd_lat, ptd_lon] = chart::enu_to_latlon(
                chart::EnuCoord{150.0 * u31.east_m, 150.0 * u31.north_m},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            e.lat_deg = ptd_lat;
            e.lon_deg = ptd_lon;
            e.alt_msl_ft = rwy31.thr.elevation_ft + 4.4;
            e.wheel_agl_ft = 0.0;
            e.weight_on_wheels = true;
            e.groundspeed_kt = 8.0;
            e.ias_kt = 8.0;
            { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
            for (int i = 0; i < 6; ++i) (void)ipc.step(e, ctrl, 0.1);
        }
    }
}

LS_TEST(approach_flare_decrab_crosswind_and_softfield_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);
    const auto& rwy31 = kpao->get_runway_by_end("31");
    const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
    pilot::PilotControlState ctrl{};

    auto make_app_est = [&](double along_m, double agl_ft, double hdg_off_deg) {
        const auto [lat, lon] = chart::enu_to_latlon(
            chart::EnuCoord{along_m * u31.east_m, along_m * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e = make_est_base(lat, lon, rwy31.thr.elevation_ft + agl_ft, chart::wrap_360(rwy31.thr.heading_true_deg + hdg_off_deg), 66.0);
        const auto en = kpao->latlon_to_enu(chart::LatLon{lat, lon});
        e.east_m = en.east_m;
        e.north_m = en.north_m;
        e.wheel_agl_ft = agl_ft;
        e.vsi_fpm = -380.0;
        e.flare_vs_fpm = -380.0;
        e.vel_east_mps = u31.east_m * e.groundspeed_mps;
        e.vel_north_mps = u31.north_m * e.groundspeed_mps;
        return e;
    };

    // 1. SOFT_FIELD approach -> FLARE -> tailwind -> stall_warning -> no_flap + partial_panel
    {
        pilot::control::TECSController tecs;
        pilot::control::L1LateralController lat;
        pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::SOFT_FIELD);
        auto e = make_app_est(-150.0, 30.0, 12.0);
        e.ias_kt = 79.0;  // 78..80 flap branch!
        (void)app.step(e, ctrl, 0.1);  // decrab blend < 0.99!
        e.wheel_agl_ft = 15.0;
        e.alt_msl_ft = rwy31.thr.elevation_ft + 15.0;
        (void)app.step(e, ctrl, 0.1);  // SOFT_FIELD FLARE!

        // Tailwind > 4 kt + partial_panel_active + crosswind > 9 + stall_warning
        e.wind_east_mps = u31.east_m * 4.0 + u31.north_m * 5.2;  // >4kt head + ~10kt cross
        e.wind_north_mps = u31.north_m * 4.0 - u31.east_m * 5.2;
        e.partial_panel_active = true;
        e.stall_warning = true;
        e.radar_alt_valid = false;
        e.wheel_agl_ft = 7.0;
        (void)app.step(e, ctrl, 0.1);

        // High crosswind > 13 kt, no tailwind, no_flap_mode, pp_xwind_mode decrab
        e.wind_east_mps = u31.north_m * 7.2;
        e.wind_north_mps = -u31.east_m * 7.2;
        e.flaps_inoperable = true;
        e.flaps_deg = 0.0;
        e.wheel_agl_ft = 6.5;
        (void)app.step(e, ctrl, 0.1);

        // Partial panel without strong crosswind (pp_xwind_mode=false) + WOW=false vs normal flare
        e.wind_east_mps = 0.0;
        e.wind_north_mps = 0.0;
        e.stall_warning = false;
        (void)app.step(e, ctrl, 0.1);

        // Normal GPS off + crosswind 9.8kt full-flap flare
        e.partial_panel_active = false;
        e.gps_valid = false;
        e.flaps_inoperable = false;
        e.flaps_deg = 30.0;
        e.wind_east_mps = u31.north_m * 5.5;
        e.wind_north_mps = -u31.east_m * 5.5;
        e.wheel_agl_ft = 5.0;
        e.vsi_fpm = -200.0;
        (void)app.step(e, ctrl, 0.1);
    }

    // 2. FINAL crosswind 8 kt (max_landing_flaps=20) & >10 kt (max_landing_flaps=10) + >82.5 flap cap + go-around flap steps
    {
        pilot::control::TECSController tecs;
        pilot::control::L1LateralController lat;
        pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL);
        auto e = make_app_est(-800.0, 180.0, 0.0);
        e.wind_east_mps = u31.north_m * 4.5;  // ~8.7 kt crosswind -> max_flaps = 20
        e.wind_north_mps = -u31.east_m * 4.5;
        (void)app.step(e, ctrl, 0.1);
        e.ias_kt = 85.0;  // > 82.5 flap cap!
        (void)app.step(e, ctrl, 0.1);
        // Trigger go-around with flaps 30 -> steps down 20 -> 10 -> 0!
        ctrl.bus.flaps_detent_deg = 30;
        e.vsi_fpm = 120.0;
        e.ias_kt = 70.0;
        (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
        ctrl.bus.flaps_detent_deg = 20;
        (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
        ctrl.bus.flaps_detent_deg = 10;
        (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
    }
}

LS_TEST(approach_rollout_variants_and_ils_flap_holding_vor_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);
    const auto& rwy31 = kpao->get_runway_by_end("31");
    const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
    pilot::PilotControlState ctrl{};
    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;

    // 1. approach.cpp rollout modes: SHORT_FIELD, SOFT_FIELD, wet_runway, no_flap_landing
    for (int mode = 0; mode < 4; ++mode) {
        const auto fmode = (mode == 0) ? chart::FieldOpsMode::SHORT_FIELD
                                       : ((mode == 1) ? chart::FieldOpsMode::SOFT_FIELD : chart::FieldOpsMode::NORMAL);
        const auto contam =
            (mode == 2) ? chart::SurfaceContamination::WET : chart::SurfaceContamination::DRY;
        pilot::control::ApproachAndLandingController app(*kpao, "31", tecs, lat, 1.0, fmode, contam);
        const auto [ptd_lat, ptd_lon] = chart::enu_to_latlon(
            chart::EnuCoord{150.0 * u31.east_m, 150.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e = make_est_base(ptd_lat, ptd_lon, rwy31.thr.elevation_ft + 4.4, rwy31.thr.heading_true_deg, 50.0);
        const auto en = kpao->latlon_to_enu(chart::LatLon{ptd_lat, ptd_lon});
        e.east_m = en.east_m;
        e.north_m = en.north_m;
        if (mode == 3) {
            e.flaps_inoperable = true;
            e.flaps_deg = 0.0;
            e.wheel_agl_ft = 60.0;
            e.alt_msl_ft = rwy31.thr.elevation_ft + 60.0;
            (void)app.step(e, ctrl, 0.1, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::NONE});  // latch no_flap_landing_!
        }
        e.alt_msl_ft = rwy31.thr.elevation_ft + 4.4;
        e.wheel_agl_ft = 0.0;
        e.weight_on_wheels = true;
        e.groundspeed_kt = 46.0;
        e.ias_kt = 46.0;
        (void)app.step(e, ctrl, 0.1);  // enter ROLLOUT at >42 kt
        e.groundspeed_kt = 20.0;
        e.ias_kt = 20.0;
        (void)app.step(e, ctrl, 0.1);  // mid speed 12..42 kt
        e.groundspeed_kt = 6.0;
        e.ias_kt = 6.0;
        const auto st = app.step(e, ctrl, 0.1);  // EXIT_READY
        LS_CHECK(st.exit_ready);
    }

    // 2. ils.cpp: partial panel aileron roll-rate damping, >82.5 flap cap on GS, -9500m GS, no_flap_mode, crosswind flaps
    {
        chart::IlsApproach real_ils{};
        real_ils.ident = "IPAO";
        real_ils.freq_mhz = 110.3;
        real_ils.course_true_deg = rwy31.thr.heading_true_deg;
        real_ils.course_mag_deg = rwy31.thr.heading_mag_deg;
        real_ils.glideslope_deg = 3.0;
        real_ils.loc_lat_deg = rwy31.opp.lat_deg;
        real_ils.loc_lon_deg = rwy31.opp.lon_deg;
        real_ils.gs_lat_deg = rwy31.thr.lat_deg;
        real_ils.gs_lon_deg = rwy31.thr.lon_deg;
        real_ils.gs_elev_ft = rwy31.thr.elevation_ft;

        const auto [iaf_lat, iaf_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-16000.0 * u31.east_m, -16000.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        pilot::control::IlsApproachController ils_pp(
            *kpao, "31", real_ils, tecs, lat, chart::GeoPosition{iaf_lat, iaf_lon, 3000.0}, 1.0);
        ils_pp.set_subphase(pilot::control::IlsSubphase::ILS_TRACK);

        const auto [p9_lat, p9_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-9200.0 * u31.east_m, -9200.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e = make_est_base(p9_lat, p9_lon, 1900.0, rwy31.thr.heading_true_deg, 86.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{p9_lat, p9_lon}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.ils_valid = true;
        e.ils_gs_valid = true;
        e.ils_loc_dots = 0.8;
        e.ils_gs_dots = 0.1;
        e.partial_panel_active = true;
        e.wind_east_mps = u31.north_m * 4.5;  // crosswind ~8.7 kt -> max_flaps=20
        e.wind_north_mps = -u31.east_m * 4.5;
        ctrl.bus.flaps_detent_deg = 20;
        (void)ils_pp.step(e, ctrl, 0.1);  // !gs_captured_ + partial_panel + LOC + flaps 10
        e.flaps_deg = 15.0;
        (void)ils_pp.step(e, ctrl, 0.1);  // hold_ias flaps > 12!

        // Capture GS at -7000m, test >82.5 flap cap, then -3000m no_flap_mode, then handoff via radar_alt
        const auto [p7_lat, p7_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-7000.0 * u31.east_m, -7000.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        e.lat_deg = p7_lat; e.lon_deg = p7_lon;
        { const auto en = kpao->latlon_to_enu(chart::LatLon{p7_lat, p7_lon}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.ias_kt = 79.0;
        (void)ils_pp.step(e, ctrl, 0.1);  // GS capture + 8500m..5500m <80kt!
        e.ias_kt = 85.0;
        ctrl.bus.flaps_detent_deg = 20;
        (void)ils_pp.step(e, ctrl, 0.1);  // >82.5 cap!
        e.wind_east_mps = u31.north_m * 6.0;  // crosswind >10 kt -> max_flaps=10
        e.wind_north_mps = -u31.east_m * 6.0;
        e.flaps_inoperable = true;
        e.flaps_deg = 0.0;
        const auto [p3_lat, p3_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-2600.0 * u31.east_m, -2600.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        e.lat_deg = p3_lat; e.lon_deg = p3_lon;
        { const auto en = kpao->latlon_to_enu(chart::LatLon{p3_lat, p3_lon}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.wheel_agl_ft = 300.0;
        (void)ils_pp.step(e, ctrl, 0.1);  // no_flap_mode + radar_alt handoff -> FINAL_LANDING!
        LS_CHECK(ils_pp.subphase() == pilot::control::IlsSubphase::FINAL_LANDING);
    }

    // 3. holding.cpp: VOR inbound with !gps_valid, flaps > 12 & > 2, and exit_requested
    {
        const auto* proc = world.procedures.find("KSAC", std::string("02"), chart::ApproachType::VOR_DME);
        if (proc != nullptr) {
            chart::HoldingPattern hp = proc->missed_hold;
            hp.nav_source = chart::HoldingNavSource::VOR;
            pilot::control::HoldingPatternController hpc(hp, *kpao, tecs, lat, hp.min_alt_msl_ft, 85.0, 1.0);
            auto e = make_est_base(hp.fix_lat_deg, hp.fix_lon_deg, hp.min_alt_msl_ft, hp.inbound_course_true_deg, 85.0);
            e.gps_valid = false;
            e.vor_valid = true;
            e.vor_cdi_dots = 0.5;
            e.dme_nm = 2.0;
            e.flaps_deg = 15.0;
            for (int i = 0; i < 6; ++i) {
                e.sim_time_s += 0.2;
                (void)hpc.step(e, ctrl, 0.2, pilot::control::HoldDirective::CONTINUE);
            }
            e.flaps_deg = 5.0;
            (void)hpc.step(e, ctrl, 0.2, pilot::control::HoldDirective::EXIT_AT_FIX);
        }
    }

    // 4. glide.cpp: FORWARD_CORRIDOR, WATER_DITCHING, and EFATO <400ft branches
    {
        for (const auto stype : {chart::EmergencySiteType::FORWARD_CORRIDOR, chart::EmergencySiteType::WATER_DITCHING}) {
            pilot::control::DeadStickGlideController g(tecs, lat, 300.0, chart::SurfaceContamination::DRY);
            chart::GlideCandidate site{};
            site.site_id = std::string(chart::to_string(stype));
            site.site_type = stype;
            site.lat_deg = rwy31.thr.lat_deg;
            site.lon_deg = rwy31.thr.lon_deg;
            site.elevation_ft = rwy31.thr.elevation_ft;
            site.heading_true_deg = rwy31.thr.heading_true_deg;
            site.length_ft = 2000.0;
            const auto [glat, glon] = chart::enu_to_latlon(
                chart::EnuCoord{-2500.0 * u31.east_m, -2500.0 * u31.north_m},
                chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
            auto e = make_est_base(glat, glon, rwy31.thr.elevation_ft + 280.0, rwy31.thr.heading_true_deg, 65.0);
            e.wheel_agl_ft = 280.0;
            (void)g.step(e, ctrl, 0.1, site, pilot::control::FlapAvailability::INOPERABLE);
        }
    }
}

LS_TEST(phase13_contaminated_runway_antiskid_slush_takeoff_and_cold_temp_ifr) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ktvl = world.get_airport("KTVL");
    LS_CHECK(kpao != nullptr && ktvl != nullptr);
    const auto rwy31 = kpao->get_runway_by_end("31");
    const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);

    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    auto ctrl = pilot::PilotControlState::cold_and_dark();

    // 1. STANDING_WATER rollout above Horne Vp (56 kt > 50.1 kt): aerodynamic braking + hydroplaning anti-skid
    {
        pilot::control::ApproachAndLandingController app_sw(
            *kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::SHORT_FIELD, chart::SurfaceContamination::STANDING_WATER);
        const auto [lat_ro, lon_ro] = chart::enu_to_latlon(
            chart::EnuCoord{110.0 * u31.east_m, 110.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        auto e = make_est_base(lat_ro, lon_ro, rwy31.thr.elevation_ft, rwy31.thr.heading_true_deg, 56.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{lat_ro, lon_ro}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.weight_on_wheels = true;
        e.wheel_agl_ft = 0.0;
        e.groundspeed_kt = 56.0;
        const auto st_hp = app_sw.step(e, ctrl, 0.05);
        LS_CHECK(st_hp.subphase == pilot::control::ApproachSubphase::ROLLOUT);
        LS_CHECK(st_hp.antiskid_active);
        LS_CHECK(ctrl.bus.left_brake <= 0.15f);  // capped during hydroplaning above Vp
        LS_CHECK(ctrl.bus.elevator >= 0.30f);    // aerodynamic aft-stick braking

        // ICE rollout at 32 kt engages TALPA anti-skid brake modulation
        app_sw.surface_contamination = chart::SurfaceContamination::ICE;
        e.groundspeed_kt = 32.0;
        e.ias_kt = 32.0;
        const auto st_ice = app_sw.step(e, ctrl, 0.05);
        LS_CHECK(st_ice.antiskid_active);
        LS_CHECK(ctrl.bus.left_brake <= 0.25f);
    }

    // 2. StanleyTaxiController scales straight & turn speed targets down on ICE vs DRY
    {
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{"PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        pilot::control::StanleyTaxiController tx_dry(
            *kpao, route, std::nullopt, 7.2, 2.8,
            pilot::control::TaxiStopPolicy::STOP_AT_END,
            pilot::control::TaxiSurfaceClass::PAVED,
            chart::SurfaceContamination::DRY);
        pilot::control::StanleyTaxiController tx_ice(
            *kpao, route, std::nullopt, 7.2, 2.8,
            pilot::control::TaxiStopPolicy::STOP_AT_END,
            pilot::control::TaxiSurfaceClass::PAVED,
            chart::SurfaceContamination::ICE);
        const double hdg = chart::bearing_deg(
            chart::GeoSegment2D{chart::LatLon{route[0].lat_deg, route[0].lon_deg}, chart::LatLon{route[1].lat_deg, route[1].lon_deg}});
        auto e = make_est_base(route[0].lat_deg, route[0].lon_deg, kpao->elevation_ft, hdg, 3.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{route[0].lat_deg, route[0].lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.weight_on_wheels = true;
        e.wheel_agl_ft = 0.0;
        e.groundspeed_kt = 3.0;
        const auto s_dry = tx_dry.step(e, ctrl, 0.1);
        const auto s_ice = tx_ice.step(e, ctrl, 0.1);
        LS_CHECK(s_ice.target_speed_kt < s_dry.target_speed_kt);
    }

    // 3. TakeoffController on SLUSH auto-selects SOFT_FIELD nosewheel relief & aborts on deep-slush deceleration
    {
        pilot::control::TakeoffController to_slush(
            *kpao, "31", tecs, lat, 400.0, 1.0, 50.0, chart::FieldOpsMode::AUTO, 1.0, chart::SurfaceContamination::SLUSH);
        auto e = make_est_base(rwy31.thr.lat_deg, rwy31.thr.lon_deg, rwy31.thr.elevation_ft, rwy31.thr.heading_true_deg, 18.0);
        { const auto en = kpao->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
        e.weight_on_wheels = true;
        e.wheel_agl_ft = 0.0;
        e.groundspeed_kt = 18.0;
        e.rpm = 2350.0;
        e.oil_pressure_psi = 75.0;
        e.engine_audible_firing = true;
        e.sim_time_s = 1.0;
        (void)to_slush.step(e, ctrl, 0.1);
        LS_CHECK(ctrl.bus.elevator > 0.20f);  // soft-field nosewheel relief
    }

        // 4. InstrumentProcedureController applies full 100% AIM 7-3-1 cold-temp correction at -18 C even when GPS is valid
    {
        const auto* ktvl_proc = world.procedures.get("KTVL_RNAV_18");
        LS_CHECK(ktvl_proc != nullptr);
        if (ktvl_proc != nullptr) {
            pilot::control::InstrumentProcedureController ipc(
                *ktvl, *ktvl_proc, tecs, lat, 1.0, 0, 1, chart::SurfaceContamination::COMPACTED_SNOW);
            const auto& iaf = ktvl_proc->iaf_fixes.front();
            auto e = make_est_base(iaf.lat_deg, iaf.lon_deg, iaf.min_alt_msl_ft, ktvl_proc->final_course_true_deg, 85.0);
            { const auto en = ktvl->latlon_to_enu(chart::LatLon{e.lat_deg, e.lon_deg}); e.east_m = en.east_m; e.north_m = en.north_m; }
            e.oat_c = -18.0;
            e.gps_valid = true;
            e.gps_alt_valid = true;
            e.gps_alt_msl_ft = iaf.min_alt_msl_ft - 165.0;
            const auto st = ipc.step(e, ctrl, 0.1);
            LS_CHECK(st.cold_alt_correction_active);
            // Verify full 100% AIM 7-3-1 barometric altitude target (> iaf.min_alt_msl_ft + 100 ft, NOT gutted by 0.15x!)
            LS_CHECK_MSG(
                ctrl.guidance.target_alt_ft > static_cast<float>(iaf.min_alt_msl_ft + 100.0),
                "Cold-weather IFR must apply 100% AIM 7-3-1 barometric altitude correction when GPS is valid");
            e.gps_valid = false;
            e.gps_alt_valid = false;
            const auto st_ng = ipc.step(e, ctrl, 0.1);
            LS_CHECK(st_ng.cold_alt_correction_active);
        }
    }

    // 5. Partial-panel contaminated/icing flare & decrab + SLUSH/STANDING_WATER takeoff roll anomaly checks
    {
        const auto* ksjc = world.get_airport("KSJC");
        LS_CHECK(ksjc != nullptr);
        const auto rwy30l = ksjc->get_runway_by_end("30L");
        const auto u30 = chart::heading_to_unit_en(rwy30l.thr.heading_true_deg);
        const double r30e = u30.north_m;
        const double r30n = -u30.east_m;

        for (const auto contam : {
                 chart::SurfaceContamination::COMPACTED_SNOW,
                 chart::SurfaceContamination::SLUSH,
                 chart::SurfaceContamination::DRY_SNOW,
                 chart::SurfaceContamination::WET_ICE}) {
            const auto route_sjc = ksjc->route_a_star(
                chart::RouteAStarOptions{"PARK_1", "HOLD_30L", chart::RunwayAccess::EXCLUDE});
            pilot::control::StanleyTaxiController tx_c(
                *ksjc, route_sjc, std::nullopt, 7.2, 2.8,
                pilot::control::TaxiStopPolicy::STOP_AT_END,
                pilot::control::TaxiSurfaceClass::PAVED,
                contam);
            const double h_tx = chart::bearing_deg(
                chart::GeoSegment2D{
                    chart::LatLon{route_sjc[0].lat_deg, route_sjc[0].lon_deg},
                    chart::LatLon{route_sjc[1].lat_deg, route_sjc[1].lon_deg}});
            auto et = make_est_base(route_sjc[0].lat_deg, route_sjc[0].lon_deg, ksjc->elevation_ft, h_tx, 0.2);
            { const auto en = ksjc->latlon_to_enu(chart::LatLon{et.lat_deg, et.lon_deg}); et.east_m = en.east_m; et.north_m = en.north_m; }
            et.weight_on_wheels = true;
            et.wheel_agl_ft = 0.0;
            et.groundspeed_kt = 0.2;
            (void)tx_c.step(et, ctrl, 0.1);
            et.valid_position = false;
            et.groundspeed_kt = 6.5;
            (void)tx_c.step(et, ctrl, 0.1);
        }

        // Partial-panel + COMPACTED_SNOW + icing flare & decrab (both calm and 9 kt crosswind)
        for (double xw_mps : {1.0, 5.5}) {
            pilot::control::ApproachAndLandingController app_pp(
                *ksjc, "30L", tecs, lat, 1.0, chart::FieldOpsMode::SHORT_FIELD, chart::SurfaceContamination::COMPACTED_SNOW);
            const auto [lat_f, lon_f] = chart::enu_to_latlon(
                chart::EnuCoord{-45.0 * u30.east_m + 1.5 * r30e, -45.0 * u30.north_m + 1.5 * r30n},
                chart::LatLonRef{chart::LatLon{rwy30l.thr.lat_deg, rwy30l.thr.lon_deg}});
            auto ep = make_est_base(lat_f, lon_f, rwy30l.thr.elevation_ft + 29.0, rwy30l.thr.heading_true_deg + 4.0, 68.0);
            { const auto en = ksjc->latlon_to_enu(chart::LatLon{lat_f, lon_f}); ep.east_m = en.east_m; ep.north_m = en.north_m; }
            ep.partial_panel_active = true;
            ep.airframe_icing_suspected = true;
            ep.flaps_deg = 10.0;
            ep.wheel_agl_ft = 29.0;
            ep.flare_vs_fpm = -380.0;
            ep.vsi_fpm = -380.0;
            ep.wind_east_mps = xw_mps * r30e;
            ep.wind_north_mps = xw_mps * r30n;
            (void)app_pp.step(ep, ctrl, 0.1);
            LS_CHECK(app_pp.subphase() == pilot::control::ApproachSubphase::FLARE);
            for (double h_agl : {22.0, 9.0, 4.0, 1.0}) {
                ep.wheel_agl_ft = h_agl;
                ep.alt_msl_ft = rwy30l.thr.elevation_ft + h_agl;
                const auto st_f = app_pp.step(ep, ctrl, 0.1);
                LS_CHECK(st_f.subphase == pilot::control::ApproachSubphase::FLARE);
            }
        }

        // Contaminated slush takeoff roll anomaly abort on KSJC 30L (3,353 m runway)
        pilot::control::TakeoffController to_abort(
            *ksjc, "30L", tecs, lat, 400.0, 1.0, 50.0, chart::FieldOpsMode::SHORT_FIELD, 1.0, chart::SurfaceContamination::SLUSH);
        to_abort.reset();
        auto ea = make_est_base(rwy30l.thr.lat_deg, rwy30l.thr.lon_deg, rwy30l.thr.elevation_ft, rwy30l.thr.heading_true_deg, 0.0);
        { const auto en = ksjc->latlon_to_enu(chart::LatLon{ea.lat_deg, ea.lon_deg}); ea.east_m = en.east_m; ea.north_m = en.north_m; }
        ea.weight_on_wheels = true;
        ea.wheel_agl_ft = 0.0;
        ea.rpm = 2380.0;
        ea.oil_pressure_psi = 75.0;
        ea.engine_audible_firing = true;
        ea.sim_time_s = 0.0;
        for (int k = 0; k < 12; ++k) {
            ea.sim_time_s += 0.25;
            (void)to_abort.step(ea, ctrl, 0.25);
        }
        // Move past 52% of 3,353 m runway (~1,900 m) with IAS stuck at 26 kt (< 33 kt)
        const auto [lat_mid, lon_mid] = chart::enu_to_latlon(
            chart::EnuCoord{1950.0 * u30.east_m, 1950.0 * u30.north_m},
            chart::LatLonRef{chart::LatLon{rwy30l.thr.lat_deg, rwy30l.thr.lon_deg}});
        ea.lat_deg = lat_mid;
        ea.lon_deg = lon_mid;
        { const auto en = ksjc->latlon_to_enu(chart::LatLon{lat_mid, lon_mid}); ea.east_m = en.east_m; ea.north_m = en.north_m; }
        ea.ias_kt = 26.0;
        ea.groundspeed_kt = 26.0;
        for (int k = 0; k < 8; ++k) {
            ea.sim_time_s += 0.25;
            (void)to_abort.step(ea, ctrl, 0.25);
        }
        LS_CHECK(to_abort.subphase() == pilot::control::TakeoffSubphase::ABORT_ROLL);
    }
}

LS_TEST(pilot_m2_enums_directives_and_reasons) {
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::TakeoffSubphase::GROUND_EFFECT_ACCEL)), "GROUND_EFFECT_ACCEL");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::TakeoffAbortReason::CONTAMINATED_DRAG)), "CONTAMINATED_DRAG");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::ApproachSubphase::EXIT_READY)), "EXIT_READY");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::GoAroundReason::ATC_DIRECTED_GO_AROUND)), "ATC_DIRECTED_GO_AROUND");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::IlsSubphase::ILS_TRACK)), "ILS_TRACK");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::DeadStickSubphase::HIGH_KEY_ORBIT)), "HIGH_KEY_ORBIT");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::HoldingSubphase::ENTRY_TEARDROP)), "ENTRY_TEARDROP");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::IfrProcedureSubphase::COURSE_REVERSAL_HOLD)), "COURSE_REVERSAL_HOLD");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::MixtureMode::LOCKED_BEST_POWER)), "LOCKED_BEST_POWER");

    const auto kpao = chart::build_kpao_airport();
    const auto rwy31 = kpao.get_runway_by_end("31");
    pilot::control::TECSController tecs;
    pilot::control::L1LateralController lat;
    pilot::control::ApproachAndLandingController app(
        kpao, "31", tecs, lat, 1.0, chart::FieldOpsMode::NORMAL, chart::SurfaceContamination::DRY);
    auto ctrl = pilot::PilotControlState::cold_and_dark();
    auto e = make_est_base(rwy31.thr.lat_deg, rwy31.thr.lon_deg, rwy31.thr.elevation_ft + 180.0, rwy31.thr.heading_true_deg, 65.0);
    const auto st = app.step(e, ctrl, 0.05, {}, pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::ALLOWED,
            pilot::control::AtcGoAroundDirective::GO_AROUND,
            pilot::control::AtcHoldDirective::NONE});
    LS_CHECK(st.subphase == pilot::control::ApproachSubphase::GO_AROUND);
    LS_CHECK(st.go_around_reason == pilot::control::GoAroundReason::ATC_DIRECTED_GO_AROUND);
    LS_CHECK(pilot::control::go_around_reason_from_string("ATC_DIRECTED_GO_AROUND") ==
             pilot::control::GoAroundReason::ATC_DIRECTED_GO_AROUND);
    LS_CHECK(!pilot::control::go_around_reason_from_string("INVALID_REASON").has_value());

    app.reset();
    const auto st_disallowed = app.step(
        e,
        ctrl,
        0.05,
        {},
        pilot::control::ApproachAtcDirectives{
            pilot::control::GoAroundPolicy::DISALLOWED,
            pilot::control::AtcGoAroundDirective::NONE,
            pilot::control::AtcHoldDirective::HOLD_ACTIVE});
    LS_CHECK(st_disallowed.subphase == pilot::control::ApproachSubphase::FINAL);
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_pilot_gnc_controllers");
}
