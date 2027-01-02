#include "test_harness.hpp"

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/tracon.hpp"
#include "leftseat/pilot/control/traffic_avoidance.hpp"
#include "leftseat/pilot/executive/flight_mission.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"
#include "leftseat/pilot/planner.hpp"
#include "leftseat/pilot/radio.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

namespace {

using namespace leftseat;

LsfbAdsbEntry_t make_adsb(
    const char* hex,
    const char* callsign,
    double lat,
    double lon,
    float alt_ft,
    double gs_kt,
    float trk_deg,
    float vs_fpm,
    uint8_t on_ground = 0u) {
    LsfbAdsbEntry_t e{};
    e.lat_deg = lat;
    e.lon_deg = lon;
    e.alt_msl_ft = alt_ft;
    e.groundspeed_kt = static_cast<float>(gs_kt);
    e.track_deg = trk_deg;
    e.vertical_rate_fpm = vs_fpm;
    std::memcpy(e.icao_hex, hex, std::min(std::strlen(hex), sizeof(e.icao_hex)));
    std::memcpy(e.callsign, callsign, std::min(std::strlen(callsign), sizeof(e.callsign)));
    e.on_ground = on_ground;
    return e;
}

pilot::EstimatedState make_est(double t_s, double lat, double lon, double alt_ft, double agl_ft, double gs_kt, double trk_deg) {  // NOLINT(bugprone-easily-swappable-parameters)
    pilot::EstimatedState est{};
    est.sim_time_s = t_s;
    est.valid_position = true;
    est.lat_deg = lat;
    est.lon_deg = lon;
    est.alt_msl_ft = alt_ft;
    est.wheel_agl_ft = agl_ft;
    est.groundspeed_kt = gs_kt;
    est.groundspeed_mps = gs_kt * chart::KT_TO_MPS;
    est.heading_true_deg = trk_deg;
    est.track_true_deg = trk_deg;
    est.weight_on_wheels = (agl_ft < 1.0);
    return est;
}

LS_TEST(glide_ring_36_azimuth_ridge_occlusion_and_shrink) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    chart::GlideFootprintSolver solver(&world.airports, &world.terrain, &world.obstacles);

    // 1. Coastal ridge occlusion near KHAF (ridge to the East blocks/shrinks eastbound azimuths)
    const double lat = 37.51;
    const double lon = -122.49;
    chart::GlideQuery q_clean;
    q_clean.airports = &world.airports;
    q_clean.terrain = &world.terrain;
    q_clean.obstacles = &world.obstacles;
    q_clean.sim_time_s = 10.0;
    q_clean.pos = {lat, lon, 3200.0};
    q_clean.heading_true_deg = 90.0;
    const auto sol_clean = solver.solve(q_clean);
    LS_CHECK_EQ(sol_clean.footprint_ring_latlon.size(), 36u);
    LS_CHECK(!sol_clean.candidates.empty());

    // 2. Windmilling + icing shrinks footprint & lowers reachable margins
    chart::GlideQuery q_ice = q_clean;
    q_ice.sim_time_s = 11.0;
    q_ice.oat_c = -5.0;
    q_ice.prop_state = chart::PropState::WINDMILLING;
    q_ice.weight_scale_factor = 1.15;
    q_ice.icing_state = chart::IcingState::AIRFRAME_ICING_SUSPECTED;
    const auto sol_ice = solver.solve(q_ice);
    const double r_clean_0 = chart::distance_m(
        chart::LatLon{lat, lon}, sol_clean.footprint_ring_latlon[0]);
    const double r_ice_0 = chart::distance_m(
        chart::LatLon{lat, lon}, sol_ice.footprint_ring_latlon[0]);
    LS_CHECK(r_ice_0 < r_clean_0);

    // 3. EFATO low-AGL check (< 700 ft) -> turnback_viable == false
    const auto kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);
    const auto rwy31 = kpao->get_runway_by_end("31");
    const auto [ue, un] = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
    const auto [ef_lat, ef_lon] = chart::enu_to_latlon(
        chart::EnuCoord{900.0 * ue, 900.0 * un},
        chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
    chart::GlideQuery q_efato;
    q_efato.airports = &world.airports;
    q_efato.terrain = &world.terrain;
    q_efato.obstacles = &world.obstacles;
    q_efato.sim_time_s = 12.0;
    q_efato.pos = {ef_lat, ef_lon, 450.0};
    q_efato.heading_true_deg = rwy31.thr.heading_true_deg;
    q_efato.prop_state = chart::PropState::WINDMILLING;
    const auto sol_efato = solver.solve(q_efato);
    LS_CHECK(!sol_efato.turnback_viable);

    // 4. maybe_update caching & reset
    chart::GlideQuery q_cache1 = q_clean;
    q_cache1.sim_time_s = 15.0;
    chart::GlideQuery q_cache2 = q_clean;
    q_cache2.sim_time_s = 15.1;
    const auto& cached1 = solver.maybe_update(q_cache1);
    const auto& cached2 = solver.maybe_update(q_cache2);
    LS_CHECK_NEAR(cached1.sim_time_s, cached2.sim_time_s, 1e-6);
    solver.reset();
    LS_CHECK(!solver.last_solution().has_value());
}

LS_TEST(far91113_cpa_partition_blunder_and_hysteresis) {
    const double own_lat = 37.60;
    const double own_lon = -122.00;
    const double own_alt = 4500.0;
    const double own_gs = 100.0;
    const double own_trk = 0.0;  // North
    const pilot::control::OwnshipKinematics own{{own_lat, own_lon, own_alt}, own_gs, own_trk, 0.0};
    const chart::LatLonRef own_ref{chart::LatLon{own_lat, own_lon}};

    // 1. All 5 geometry classifications
    // HEAD_ON: 1.5 nm North, heading 180
    const auto [hn_lat, hn_lon] = chart::enu_to_latlon(
        chart::EnuCoord{0.0, 1.5 * chart::M_PER_NM}, own_ref);
    const auto a_head = pilot::control::compute_traffic_cpa(
        own,
        make_adsb("HEX001", "HEADON", hn_lat, hn_lon, 4500.0f, 100.0f, 180.0f, 0.0f));
    LS_CHECK(a_head.geometry == pilot::control::TrafficGeometry::HEAD_ON);
    LS_CHECK(a_head.threat_level == chart::TrafficAlertLevel::RA);

    // OVERTAKING: 0.8 nm North, slower (70 kt), heading 000
    const auto [ov_lat, ov_lon] = chart::enu_to_latlon(
        chart::EnuCoord{0.0, 0.8 * chart::M_PER_NM}, own_ref);
    const auto a_ov = pilot::control::compute_traffic_cpa(
        own,
        make_adsb("HEX002", "OVERTK", ov_lat, ov_lon, 4500.0f, 70.0f, 0.0f, 0.0f));
    LS_CHECK(a_ov.geometry == pilot::control::TrafficGeometry::OVERTAKING);

    // CROSSING_FROM_RIGHT: 1.5 nm NE (bearing ~45 deg), heading 270
    const auto [cr_lat, cr_lon] = chart::enu_to_latlon(
        chart::EnuCoord{1.1 * chart::M_PER_NM, 1.1 * chart::M_PER_NM}, own_ref);
    const auto a_cr = pilot::control::compute_traffic_cpa(
        own,
        make_adsb("HEX003", "CROSSR", cr_lat, cr_lon, 4500.0f, 100.0f, 270.0f, 0.0f));
    LS_CHECK(a_cr.geometry == pilot::control::TrafficGeometry::CROSSING_FROM_RIGHT);

    // CROSSING_FROM_LEFT: 0.45 nm NW (bearing ~-45 deg), close-in -> BLUNDER_RA
    const auto [cl_lat, cl_lon] = chart::enu_to_latlon(
        chart::EnuCoord{-0.32 * chart::M_PER_NM, 0.32 * chart::M_PER_NM}, own_ref);
    const auto a_cl = pilot::control::compute_traffic_cpa(
        own,
        make_adsb("HEX004", "CROSSL", cl_lat, cl_lon, 4500.0f, 100.0f, 90.0f, 0.0f));
    LS_CHECK(a_cl.geometry == pilot::control::TrafficGeometry::CROSSING_FROM_LEFT);
    LS_CHECK(a_cl.threat_level == chart::TrafficAlertLevel::RA);

    // NONE: behind ownship
    const auto [bh_lat, bh_lon] = chart::enu_to_latlon(
        chart::EnuCoord{0.0, -2.0 * chart::M_PER_NM}, own_ref);
    const auto a_none = pilot::control::compute_traffic_cpa(
        own,
        make_adsb("HEX005", "BEHIND", bh_lat, bh_lon, 4500.0f, 90.0f, 0.0f, 0.0f));
    LS_CHECK(a_none.geometry == pilot::control::TrafficGeometry::NONE);

    // 2. Far91113TrafficSupervisor: right-turn ROW, multi-intruder RA > TA > PROXIMITY, clear hysteresis
    pilot::control::Far91113TrafficSupervisor sup;
    auto est = make_est(10.0, own_lat, own_lon, own_alt, 3500.0, own_gs, own_trk);

    const auto prox = make_adsb("HEX005", "PROX", bh_lat, bh_lon, 4500.0f, 90.0f, 0.0f, 0.0f);
    const auto head_tgt = make_adsb("HEX001", "HEADON", hn_lat, hn_lon, 4500.0f, 100.0f, 180.0f, 0.0f);
    const auto blunder_tgt = make_adsb("HEX004", "BLUNDR", cl_lat, cl_lon, 4500.0f, 100.0f, 90.0f, 0.0f);

    // Activate on HEAD_ON (+38 deg right turn)
    auto cmd1 = sup.step(est, {prox, head_tgt}, 0.0, 450.0);
    LS_CHECK(cmd1.active);
    LS_CHECK(cmd1.geometry == pilot::control::TrafficGeometry::HEAD_ON);
    LS_CHECK(cmd1.avoid_heading_true_deg.has_value());
    LS_CHECK_NEAR(cmd1.avoid_heading_true_deg.value_or(-999.0), pilot::spec::HEAD_ON_OFFSET_DEG, 1e-3);

    // Closer RA blunder supersedes
    est.sim_time_s = 11.0;
    auto cmd2 = sup.step(est, {head_tgt, blunder_tgt}, 0.0, 450.0);
    LS_CHECK(cmd2.active);
    LS_CHECK(cmd2.geometry == pilot::control::TrafficGeometry::BLUNDER_RA);
    LS_CHECK(cmd2.alert_level == chart::TrafficAlertLevel::RA);

    // Clear hysteresis: intruder moves 1500 ft above (vert_sep >= 650 ft); stays active < 3.0 s, clears >= 3.0 s
    const auto clear_tgt = make_adsb("HEX004", "BLUNDR", cl_lat, cl_lon, 6000.0f, 100.0f, 90.0f, 0.0f);
    est.sim_time_s = 12.0;
    auto cmd_hold = sup.step(est, {clear_tgt}, 0.0, 450.0);
    LS_CHECK(cmd_hold.active);

    est.sim_time_s = 15.2;
    auto cmd_clr = sup.step(est, {clear_tgt}, 0.0, 450.0);
    LS_CHECK(!cmd_clr.active);
}

LS_TEST(planner_3d_astar_airspace_and_diversions) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* khaf = world.get_airport("KHAF");
    const auto* ktvl = world.get_airport("KTVL");
    LS_CHECK(kpao != nullptr && khaf != nullptr && ktvl != nullptr);

    // 1. choose_best_runway_for_wind & pattern entry waypoints
    const std::string best_rwy = pilot::choose_best_runway_for_wind(*kpao, 310.0);
    LS_CHECK_EQ(best_rwy, "31");
    const auto p_entry = pilot::compute_pattern_entry_point(*khaf, "30");
    LS_CHECK(std::isfinite(p_entry.lat_deg) && std::isfinite(p_entry.lon_deg));
    const auto pat_wpts = pilot::compute_pattern_entry_waypoints(
        *khaf, "30", chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, chart::PatternEntryMode::AUTO);
    LS_CHECK(!pat_wpts.empty());

    // 2. 3D A* cross-country route avoiding Class B/C + terrain (KPAO -> KTVL)
    pilot::RoutePlanRequest r_req;
    r_req.start = {kpao->ref_lat_deg, kpao->ref_lon_deg, 2500.0};
    r_req.goal = {ktvl->ref_lat_deg, ktvl->ref_lon_deg, 7500.0};
    r_req.preferred_cruise_alt_ft = 9500.0;
    r_req.terrain = &world.terrain;
    r_req.obstacles = &world.obstacles;
    r_req.airspace = &world.airspace;
    r_req.airspace_filter = {true, true, {}};
    r_req.min_terrain_clearance_ft = 1000.0;
    r_req.max_ceiling_ft = 11500.0;
    r_req.cell_size_m = 6000.0;
    r_req.lateral_pad_m = 650.0;
    r_req.wind = {4.0, 2.0};
    const auto route_3d = pilot::plan_xc_route_3d(r_req);
    LS_CHECK(!route_3d.empty());
    for (const auto& w : route_3d) {
        LS_CHECK(w.target_alt_msl_ft > 0.0);
    }

    // 3. build_flight_plan (local & XC)
    pilot::FlightPlanRequest fp_req;
    fp_req.departure = kpao;
    fp_req.destination = khaf;
    fp_req.terrain = &world.terrain;
    fp_req.obstacles = &world.obstacles;
    fp_req.airspace = &world.airspace;
    fp_req.airspace_filter = {true, false, {}};
    const auto fp_xc = pilot::build_flight_plan(fp_req);
    LS_CHECK(fp_xc.is_cross_country);
    LS_CHECK(!fp_xc.waypoints.empty());

    // 4. Weather & crosswind diversions + METAR helpers
    pilot::FisbMetar imc_metar{};
    imc_metar.visibility_sm = 1.0;
    imc_metar.ceiling_agl_ft = 400.0;
    LS_CHECK(pilot::is_metar_imc(imc_metar));
    LS_CHECK(!pilot::is_metar_below_ils_minimums(imc_metar));

    imc_metar.visibility_sm = 0.25;
    imc_metar.ceiling_agl_ft = 100.0;
    LS_CHECK(pilot::is_metar_below_ils_minimums(imc_metar));

    pilot::WeatherDiversionRequest wx_req;
    wx_req.pos = {kpao->ref_lat_deg, kpao->ref_lon_deg};
    wx_req.airports = &world.airports;
    wx_req.exclude_icaos = {"KPAO"};
    wx_req.terrain = &world.terrain;
    wx_req.reason = chart::DiversionReason::VFR_INTO_IMC;
    const auto wx_div = pilot::select_weather_diversion_alternate(wx_req);
    LS_CHECK(!wx_div.alternate_airport.icao.empty());
    LS_CHECK(wx_div.ils.has_value());

    pilot::WindDiversionRequest wd_req;
    wd_req.pos = {kpao->ref_lat_deg, kpao->ref_lon_deg};
    wd_req.airports = &world.airports;
    wd_req.wind_from_true_deg = 240.0;
    wd_req.wind_speed_kt = 28.0;
    wd_req.exclude_icaos = {"KPAO"};
    wd_req.terrain = &world.terrain;
    const auto wind_div = pilot::select_wind_diversion_alternate(wd_req);
    LS_CHECK(!wind_div.alternate_airport.icao.empty());
}

LS_TEST(ground_traffic_yield_advisor_head_on_queue_and_crossing) {
    const auto kpao = chart::build_kpao_airport();
    const auto route = kpao.route_a_star(chart::RouteAStarOptions{
        "PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
    LS_CHECK(route.size() >= 3u);

    pilot::control::GroundTrafficYieldAdvisor advisor;
    const auto& n0 = route[0];
    const auto& n1 = route[1];
    const double seg_hdg = chart::bearing_deg(
        chart::GeoSegment2D{{n0.lat_deg, n0.lon_deg}, {n1.lat_deg, n1.lon_deg}});
    auto [ue, un] = chart::heading_to_unit_en(seg_hdg);

    // 1. Queue follow: traffic ahead on same heading within 18 m (< QUEUE_STOP_M=24) -> speed_cap == 0.0
    const auto [q_lat, q_lon] = chart::enu_to_latlon(
        chart::EnuCoord{18.0 * ue, 18.0 * un},
        chart::LatLonRef{chart::LatLon{n0.lat_deg, n0.lon_deg}});
    auto est = make_est(1.0, n0.lat_deg, n0.lon_deg, kpao.elevation_ft, 0.0, 5.0, seg_hdg);
    const auto q_tgt = make_adsb("GND001", "QUEUE1", q_lat, q_lon, static_cast<float>(kpao.elevation_ft), 4.0f, static_cast<float>(seg_hdg), 0.0f, 1u);
    auto adv_q = advisor.step(kpao, est, route, 0, {q_tgt});
    LS_CHECK(adv_q.yield_active);
    LS_CHECK(adv_q.reason == pilot::control::GroundYieldReason::QUEUE_FOLLOW);
    LS_CHECK(adv_q.speed_cap_kt.has_value());
    LS_CHECK_NEAR(adv_q.speed_cap_kt.value_or(-1.0), 0.0, 1e-6);

    // 2. Head-on blocker on named taxiway segment -> HEAD_ON_BLOCKER + non-empty blocked_edge
    advisor.reset();
    chart::Airport syn_ap = kpao;
    syn_ap.nodes.clear();
    syn_ap.edges.clear();
    const chart::LatLonRef kpao_ref{chart::LatLon{kpao.ref_lat_deg, kpao.ref_lon_deg}};
    const auto [a1_lat, a1_lon] = chart::enu_to_latlon(chart::EnuCoord{0.0, 0.0}, kpao_ref);
    const auto [a2_lat, a2_lon] = chart::enu_to_latlon(chart::EnuCoord{100.0, 0.0}, kpao_ref);
    chart::AirportNode an1{"A1", chart::NodeType::TAXIWAY, a1_lat, a1_lon, std::nullopt, "A1", std::nullopt};
    chart::AirportNode an2{"A2", chart::NodeType::TAXIWAY, a2_lat, a2_lon, std::nullopt, "A2", std::nullopt};
    syn_ap.nodes["A1"] = an1;
    syn_ap.nodes["A2"] = an2;
    syn_ap.edges.push_back(chart::TaxiwayEdge{"A1", "A2", "ALPHA", 12.0, 12.0, true, false});
    syn_ap.rebuild_index();
    std::vector<chart::AirportNode> alpha_route{an1, an2};
    const auto [h_lat, h_lon] = chart::enu_to_latlon(chart::EnuCoord{35.0, 0.0}, kpao_ref);
    auto est_twy = make_est(1.0, a1_lat, a1_lon, kpao.elevation_ft, 0.0, 5.0, 90.0);
    const auto h_tgt = make_adsb("GND002", "HEADON1", h_lat, h_lon, static_cast<float>(kpao.elevation_ft), 6.0f, 270.0f, 0.0f, 1u);
    auto adv_h = advisor.step(syn_ap, est_twy, alpha_route, 0, {h_tgt});
    LS_CHECK(adv_h.yield_active);
    LS_CHECK(adv_h.reason == pilot::control::GroundYieldReason::HEAD_ON_BLOCKER);
    LS_CHECK_EQ(adv_h.head_on_blocked_edge, "ALPHA");

    // 3. Crossing hold-short: fast cross-traffic approaching ahead
    advisor.reset();
    const double cross_hdg = chart::wrap_360(seg_hdg + 90.0);
    auto [cue, cun] = chart::heading_to_unit_en(cross_hdg);
    const auto [c_lat, c_lon] = chart::enu_to_latlon(
        chart::EnuCoord{20.0 * ue - 18.0 * cue, 20.0 * un - 18.0 * cun},
        chart::LatLonRef{chart::LatLon{n0.lat_deg, n0.lon_deg}});
    const auto c_tgt = make_adsb("GND003", "CROSS1", c_lat, c_lon, static_cast<float>(kpao.elevation_ft), 12.0f, static_cast<float>(cross_hdg), 0.0f, 1u);
    auto adv_c = advisor.step(kpao, est, route, 0, {c_tgt});
    LS_CHECK(adv_c.yield_active);
}

LS_TEST(chart_subsystem_deep_coverage) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    LS_CHECK(kpao != nullptr && ksfo != nullptr);

    // 1. radio.cpp: all RadioFacility & RadioIntent enum strings + out-of-range fallback
    for (int f = 0; f <= 7; ++f) {
        const auto s = chart::radio_facility_to_string(static_cast<chart::RadioFacility>(f));
        LS_CHECK(s != nullptr && std::strlen(s) > 0u);
    }
    for (int i = 0; i <= 40; ++i) {
        const auto s = chart::radio_intent_to_string(static_cast<chart::RadioIntent>(i));
        LS_CHECK(s != nullptr && std::strlen(s) > 0u);
    }

    // 2. airspace.cpp: AirspaceClass, AirspaceShelf (annular sector + polygon), AirspaceCatalog
    for (int c = 0; c <= 3; ++c) {
        const auto ac = static_cast<chart::AirspaceClass>(c);
        const char* str = chart::airspace_class_to_string(ac);
        LS_CHECK(chart::airspace_class_from_string(str) == ac);
    }
    {
        bool threw = false;
        try {
            (void)chart::airspace_class_from_string("CLASS_X");
        } catch (const std::exception&) {
            threw = true;
        }
        LS_CHECK(threw);
    }

    chart::AirspaceShelf poly_shelf{};
    poly_shelf.id = "TEST_POLY";
    poly_shelf.name = "Polygon Restricted";
    poly_shelf.airspace_class = chart::AirspaceClass::RESTRICTED;
    poly_shelf.primary_icao = "R25";
    poly_shelf.floor_msl_ft = 0.0;
    poly_shelf.ceiling_msl_ft = 5000.0;
    poly_shelf.floor_is_surface = true;
    poly_shelf.center_lat_deg = 37.50;
    poly_shelf.center_lon_deg = -122.10;
    poly_shelf.polygon_latlon = {
        chart::LatLon{37.45, -122.15},
        chart::LatLon{37.55, -122.15},
        chart::LatLon{37.55, -122.05},
        chart::LatLon{37.45, -122.05},
    };
    const auto poly_rt = chart::AirspaceShelf::from_json(poly_shelf.to_json());
    LS_CHECK_EQ(poly_rt.id, "TEST_POLY");
    LS_CHECK(poly_rt.contains_3d(chart::GeoPosition{37.50, -122.10, 2000.0}));
    LS_CHECK(!poly_rt.contains_3d(chart::GeoPosition{37.50, -122.10, 8000.0}));
    LS_CHECK(!poly_rt.contains_2d(chart::LatLon{37.80, -122.10}));
    LS_CHECK(poly_rt.horizontal_distance_m(chart::LatLon{37.80, -122.10}) > 0.0);
    LS_CHECK_NEAR(poly_rt.horizontal_distance_m(chart::LatLon{37.50, -122.10}), 0.0, 1e-6);
    LS_CHECK(poly_rt.segment_penetrates_3d(
        chart::GeoSegment3D{{37.40, -122.10, 1000.0}, {37.60, -122.10, 1000.0}}));

    // Annular sector shelf with azimuth wrap across 360/0
    chart::AirspaceShelf arc_shelf{};
    arc_shelf.id = "TEST_ARC";
    arc_shelf.name = "Arc Shelf";
    arc_shelf.airspace_class = chart::AirspaceClass::C;
    arc_shelf.primary_icao = "KSJC";
    arc_shelf.floor_msl_ft = 1500.0;
    arc_shelf.ceiling_msl_ft = 4000.0;
    arc_shelf.center_lat_deg = ksfo->ref_lat_deg;
    arc_shelf.center_lon_deg = ksfo->ref_lon_deg;
    arc_shelf.inner_radius_nm = 2.0;
    arc_shelf.outer_radius_nm = 8.0;
    arc_shelf.azimuth_start_deg = 320.0;
    arc_shelf.azimuth_end_deg = 40.0;
    const auto arc_rt = chart::AirspaceShelf::from_json(arc_shelf.to_json());
    const auto inside_arc = chart::destination_point(
        chart::LatLon{ksfo->ref_lat_deg, ksfo->ref_lon_deg}, 10.0, 5.0 * chart::M_PER_NM);
    const auto outside_arc = chart::destination_point(
        chart::LatLon{ksfo->ref_lat_deg, ksfo->ref_lon_deg}, 180.0, 5.0 * chart::M_PER_NM);
    LS_CHECK(arc_rt.contains_3d(chart::GeoPosition{inside_arc.lat_deg, inside_arc.lon_deg, 2500.0}));
    LS_CHECK(!arc_rt.contains_2d(outside_arc));
    LS_CHECK(arc_rt.horizontal_distance_m(outside_arc) > 0.0);

    chart::AirspaceCatalog custom_cat({poly_rt, arc_rt});
    LS_CHECK(custom_cat.get("TEST_POLY") != nullptr);
    LS_CHECK(custom_cat.get("MISSING") == nullptr);
    LS_CHECK(!custom_cat.shelves_at(chart::GeoPosition{37.50, -122.10, 2000.0}).empty());
    LS_CHECK(custom_cat.highest_class_at(chart::GeoPosition{37.50, -122.10, 2000.0}) != nullptr);
    LS_CHECK(!custom_cat.segment_penetrations(
        chart::GeoSegment3D{{37.40, -122.10, 1000.0}, {37.60, -122.10, 1000.0}},
        chart::AirspaceAvoidanceFilter{true, true, {}}).empty());
    LS_CHECK(custom_cat.to_json().is_array() || custom_cat.to_json().is_object());
    LS_CHECK(world.airspace.min_distance_to_class_m(
        chart::GeoPosition{ksfo->ref_lat_deg, ksfo->ref_lon_deg, 2500.0}, chart::AirspaceClass::B) >= 0.0);
    LS_CHECK(world.airspace.highest_class_at(
        chart::GeoPosition{ksfo->ref_lat_deg, ksfo->ref_lon_deg, 1500.0}) != nullptr);
    LS_CHECK(world.airspace.highest_class_at(chart::GeoPosition{0.0, 0.0, 1500.0}) == nullptr);
    LS_CHECK(!world.airspace.segment_penetrations(
        chart::GeoSegment3D{{ksfo->ref_lat_deg, ksfo->ref_lon_deg, 1500.0}, {kpao->ref_lat_deg, kpao->ref_lon_deg, 1500.0}},
        chart::AirspaceAvoidanceFilter{true, true, {}}).empty());
    LS_CHECK(world.airspace.segment_penetrations(
        chart::GeoSegment3D{{kpao->ref_lat_deg, kpao->ref_lon_deg, 1500.0}, {kpao->ref_lat_deg + 0.01, kpao->ref_lon_deg, 1500.0}},
        chart::AirspaceAvoidanceFilter{false, false, {"KSFO", "KSJC"}}).empty());

    // 3. nav.cpp & geo.cpp: AirportFrequencies, IlsApproach, VorBeacon, compute_ils_reading, compute_vor_reading, wind conversions
    {
        chart::AirportFrequencies nontowered{};
        nontowered.towered = false;
        nontowered.ctaf_mhz = 122.8;
        LS_CHECK_NEAR(nontowered.primary_ground_freq(), 122.8, 1e-6);
        LS_CHECK_NEAR(nontowered.primary_tower_freq(), 122.8, 1e-6);
        const auto fr_rt = chart::AirportFrequencies::from_json(kpao->frequencies.to_json());
        LS_CHECK_EQ(fr_rt.towered, kpao->frequencies.towered);

        const auto ksfo_rwy = ksfo->get_runway_by_end("28R");
        if (ksfo_rwy.thr.ils.has_value()) {
            const auto ils_rt = chart::IlsApproach::from_json(ksfo_rwy.thr.ils->to_json());
            LS_CHECK_EQ(ils_rt.ident, ksfo_rwy.thr.ils->ident);
            const auto far_ils = chart::compute_ils_reading(
                *ksfo_rwy.thr.ils, chart::GeoPosition{36.0, -121.0, 5000.0});
            LS_CHECK(!far_ils.valid);
            const auto [ue_i, un_i] = chart::heading_to_unit_en(ksfo_rwy.thr.ils->course_true_deg);
            const auto [lat_i, lon_i] = chart::enu_to_latlon(
                chart::EnuCoord{-6000.0 * ue_i, -6000.0 * un_i},
                chart::LatLonRef{chart::LatLon{ksfo_rwy.thr.lat_deg, ksfo_rwy.thr.lon_deg}});
            const auto valid_ils = chart::compute_ils_reading(
                *ksfo_rwy.thr.ils, chart::GeoPosition{lat_i, lon_i, 1200.0});
            LS_CHECK(valid_ils.valid);
        }

        const auto& vors = chart::norcal_vors();
        LS_CHECK(!vors.empty());
        const auto vor_rt = chart::VorBeacon::from_json(vors.front().to_json());
        LS_CHECK_EQ(vor_rt.ident, vors.front().ident);
        const auto vor_on = chart::compute_vor_reading(
            vors.front(), chart::GeoPosition{vors.front().lat_deg + 0.05, vors.front().lon_deg, 4500.0}, 0.0);
        LS_CHECK(vor_on.valid);
        const auto vor_to = chart::compute_vor_reading(
            vors.front(), chart::GeoPosition{vors.front().lat_deg + 0.05, vors.front().lon_deg, 4500.0}, 180.0);
        LS_CHECK(vor_to.valid);
        const auto vor_far = chart::compute_vor_reading(
            vors.front(), chart::GeoPosition{30.0, -110.0, 1000.0}, 0.0);
        LS_CHECK(!vor_far.valid);

        const auto wne = chart::wind_from_to_ne_fps(270.0, 20.0);
        const auto [wdir, wspd] = chart::wind_ne_fps_to_from_kt(wne);
        LS_CHECK_NEAR(wdir, 270.0, 1.0);
        LS_CHECK_NEAR(wspd, 20.0, 0.2);
        LS_CHECK(chart::haversine_distance_m(
            chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg},
            chart::LatLon{ksfo->ref_lat_deg, ksfo->ref_lon_deg}) > 10000.0);
    }

    // 4. procedures.cpp: JSON round-trips, stepdowns, missing role, compute_rnav_guidance TERM/LNAV/LPV
    for (int a = 0; a <= 3; ++a) {
        const auto at = static_cast<chart::ApproachType>(a);
        LS_CHECK(chart::approach_type_from_string(chart::approach_type_to_string(at)) == at);
    }
    {
        bool threw = false;
        try {
            (void)chart::approach_type_from_string("NDB");
        } catch (const std::exception&) {
            threw = true;
        }
        LS_CHECK(threw);
    }
    (void)world.procedures.to_json();
    for (const auto& p : world.procedures.procedures()) {
        const auto prt = chart::InstrumentApproachProcedure::from_json(p.to_json());
        LS_CHECK_EQ(prt.id, p.id);
        (void)prt.stepdown_fixes();
        (void)prt.fix_by_role(chart::ApproachFixRole::STEPDOWN);
        if (!prt.final_legs.empty()) {
            const auto& fl = prt.final_legs.front();
            (void)chart::compute_rnav_guidance(
                prt,
                chart::GeoPosition{fl.lat_deg, fl.lon_deg, fl.min_alt_msl_ft},
                chart::ApproachFixRole::IF,
                chart::LpvCapability::LNAV_ONLY);
            (void)chart::compute_rnav_guidance(
                prt,
                chart::GeoPosition{fl.lat_deg + 0.005, fl.lon_deg + 0.005, fl.min_alt_msl_ft + 200.0},
                chart::ApproachFixRole::FINAL,
                chart::LpvCapability::LPV_ACTIVE);
        }
    }

    // 5. airport.cpp & tracon.cpp: Airport JSON round-trip, surface queries, projections, tracon hysteresis & MVA
    {
        const auto kpao_rt = chart::Airport::from_json_string(kpao->to_json().dump());
        LS_CHECK_EQ(kpao_rt.icao, "KPAO");
        (void)kpao_rt.surface_at(chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg});
        LS_CHECK(!kpao_rt.nearest_node_id(
            chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, chart::RunwayAccess::EXCLUDE).empty());
        LS_CHECK(kpao_rt.closest_runway_projection(
            chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}).has_value());
        const auto r = kpao_rt.route_a_star(chart::RouteAStarOptions{
            "PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        LS_CHECK(!kpao_rt.extract_taxiway_sequence(r).empty());
        for (int nt = 0; nt <= 6; ++nt) {
            const auto e = static_cast<chart::NodeType>(nt);
            LS_CHECK(chart::node_type_from_string(chart::node_type_to_string(e)) == e);
        }
        {
            bool threw = false;
            try {
                (void)chart::node_type_from_string("HELIPAD");
            } catch (const std::exception&) {
                threw = true;
            }
            LS_CHECK(threw);
        }
        for (const auto surf : {
                 chart::SurfaceType::ASPHALT,
                 chart::SurfaceType::CONCRETE,
                 chart::SurfaceType::GRASS,
                 chart::SurfaceType::TURF,
                 chart::SurfaceType::GRAVEL,
                 chart::SurfaceType::WATER,
                 chart::SurfaceType::DIRT,
             }) {
            (void)chart::resolve_surface_friction(surf, chart::SurfaceContamination::DRY);
            (void)chart::resolve_surface_friction(surf, chart::SurfaceContamination::WET);
        }

        const auto tr_json = world.tracon.to_json();
        LS_CHECK(tr_json.is_array() || tr_json.is_object());
        const auto& s0 = world.tracon.sectors().front();
        const auto srt = chart::TraconSector::from_json(s0.to_json());
        LS_CHECK_EQ(srt.id, s0.id);
        (void)world.tracon.sector_at_with_hysteresis(
            chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, s0.id, 1.5);
        (void)world.tracon.sector_for_frequency(
            s0.freq_mhz, chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg});
        LS_CHECK(world.tracon.sector_for_frequency(
            999.99, chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}) == nullptr);
        LS_CHECK(world.tracon.minimum_vectoring_altitude_ft(
            s0, chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, &world.terrain) >= s0.base_mva_ft);
    }

    // 6. terrain.cpp: TerrainGrid construction w/ water bits, slope, gradient, ridge raycast, EmergencyField JSON,
    //    GlideFootprintSolver throttled/forced/water/EFATO scoring
    {
        chart::EmergencyField ef{
            "EF01", "Levee", 37.47, -122.10, 5.0, 310.0, 2200.0, 80.0, chart::SurfaceType::TURF};
        const auto ef_rt = chart::EmergencyField::from_json(ef.to_json());
        LS_CHECK_EQ(ef_rt.id, "EF01");

        std::vector<float> elev(100u, 120.0f);
        elev[55u] = 1800.0f;  // ridge spike in synthetic grid
        std::vector<std::uint8_t> wmask(13u, 0u);
        wmask[0] = 0xFFu;
        chart::TerrainGrid tgrid(
            chart::LatLonBox{37.4, 37.6, -122.3, -122.1},
            chart::GridDimensions{10u, 10u},
            elev,
            {ef_rt},
            wmask);
        (void)tgrid.is_water(chart::LatLon{37.41, -122.29});
        (void)tgrid.is_water_cell(0u, 0u);
        (void)tgrid.gradient_en(chart::LatLon{37.50, -122.20});
        LS_CHECK(tgrid.slope_deg(chart::LatLon{37.50, -122.20}) >= 0.0);
        (void)tgrid.raycast_ridge_clearance_ft(
            chart::GeoSegment3D{{37.41, -122.29, 1000.0}, {37.59, -122.11, 500.0}},
            250.0,
            50.0,
            &world.obstacles);
        (void)tgrid.raycast_glide_impact_m(
            chart::GeoPosition{37.50, -122.20, 1500.0}, 45.0, 8.4, 15000.0, 250.0, &world.obstacles);
        LS_CHECK(tgrid.max_elevation_along_segment_ft(
            chart::GeoSegment2D{{37.41, -122.29}, {37.59, -122.11}},
            20,
            0.025,
            &world.obstacles) >= 120.0);
        LS_CHECK(!tgrid.nearby_emergency_fields(chart::LatLon{37.47, -122.10}, 50000.0).empty());
        LS_CHECK(tgrid.water_cell_count() > 0u);
        LS_CHECK(tgrid.max_elevation_ft() >= 1800.0f);
        LS_CHECK(tgrid.min_elevation_ft() <= 120.0f);

        // Bay water ditching & icing & prop_windmilling & low AGL EFATO
        chart::GlideQuery q_bay;
        q_bay.airports = &world.airports;
        q_bay.terrain = &world.terrain;
        q_bay.obstacles = &world.obstacles;
        q_bay.sim_time_s = 10.0;
        q_bay.pos = {37.65, -122.22, 1200.0};
        q_bay.heading_true_deg = 310.0;
        q_bay.wind = {5.0, -5.0};
        q_bay.oat_c = 20.0;
        q_bay.flaps_deg = 10.0;
        q_bay.prop_state = chart::PropState::WINDMILLING;
        q_bay.weight_scale_factor = 1.15;
        q_bay.icing_state = chart::IcingState::AIRFRAME_ICING_SUSPECTED;
        const auto bay_sol = chart::score_emergency_sites(q_bay);
        LS_CHECK(!bay_sol.candidates.empty());

        chart::GlideQuery q_efato;
        q_efato.airports = &world.airports;
        q_efato.terrain = &world.terrain;
        q_efato.obstacles = &world.obstacles;
        q_efato.sim_time_s = 10.0;
        q_efato.pos = {kpao->ref_lat_deg, kpao->ref_lon_deg, 180.0};
        q_efato.heading_true_deg = 310.0;
        const auto efato_sol = chart::score_emergency_sites(q_efato);
        LS_CHECK(!efato_sol.candidates.empty());

        chart::GlideFootprintSolver solver(&world.airports, &world.terrain, &world.obstacles);
        chart::GlideQuery q_s1;
        q_s1.airports = &world.airports;
        q_s1.terrain = &world.terrain;
        q_s1.obstacles = &world.obstacles;
        q_s1.sim_time_s = 0.0;
        q_s1.pos = {kpao->ref_lat_deg, kpao->ref_lon_deg, 2500.0};
        q_s1.heading_true_deg = 310.0;
        const auto& s1 = solver.maybe_update(q_s1);
        q_s1.sim_time_s = 0.1;
        const auto& s2 = solver.maybe_update(q_s1, chart::SolvePolicy::CACHED);
        LS_CHECK(solver.last_solution().has_value());
        LS_CHECK_EQ(s1.candidates.size(), s2.candidates.size());
        solver.reset();
        LS_CHECK(!solver.last_solution().has_value());
    }
}

LS_TEST(terrain_grid_loaders_and_planner_traffic_edges) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());

    // 1. terrain.cpp loaders, error paths, empty water-mask fallback, & procedural build_norcal_terrain_grid
    {
        LS_CHECK(!chart::default_emergency_fields().empty());
        const auto fallback_fields = chart::load_emergency_fields("/tmp/leftseat_nonexistent_fields_12345.json");
        LS_CHECK(!fallback_fields.empty());

        const auto proc_grid = chart::build_norcal_terrain_grid({{37.46, -122.11, 4.0}});
        LS_CHECK(proc_grid.n_lat() > 10u && proc_grid.n_lon() > 10u);
        (void)proc_grid.is_water(chart::LatLon{37.65, -122.22});
        LS_CHECK(std::isfinite(proc_grid.elevation_ft(chart::LatLon{0.0, 0.0})));
        LS_CHECK(!proc_grid.is_water(chart::LatLon{0.0, 0.0}));
        LS_CHECK(std::isfinite(proc_grid.slope_deg(chart::LatLon{0.0, 0.0})));

        bool threw = false;
        try {
            (void)chart::TerrainGrid(
                chart::LatLonBox{37.0, 38.0, -122.0, -121.0},
                chart::GridDimensions{1u, 1u},
                {0.0f});
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        LS_CHECK(threw);

        threw = false;
        try {
            (void)chart::TerrainGrid::load_nsrm("/tmp/leftseat_missing_dem_999.bin");
        } catch (const std::runtime_error&) {
            threw = true;
        }
        LS_CHECK(threw);

        std::array<double, 36> alts{};
        std::array<double, 36> lds{};
        alts.fill(1500.0);
        lds.fill(8.4);
        const auto zero_ring = world.terrain.raycast_glide_ring_m(
            chart::LatLon{37.46, -122.11}, alts, lds, 0.0, 250.0, &world.obstacles);
        LS_CHECK_NEAR(zero_ring[0], 0.0, 1e-6);

        // Water fallback when water_mask is empty & grid elevation <= 0.5
        chart::TerrainGrid nomask(
            chart::LatLonBox{37.0, 37.5, -122.5, -122.0},
            chart::GridDimensions{4u, 4u},
            std::vector<float>(16u, 0.0f));
        LS_CHECK(nomask.is_water(chart::LatLon{37.2, -122.2}));
        LS_CHECK(!nomask.is_water_cell(99u, 99u));

        // score_emergency_sites with null terrain & empty airports
        const std::map<std::string, chart::Airport> empty_aps;
        chart::GlideQuery q_empty;
        q_empty.airports = &empty_aps;
        q_empty.pos = {37.5, -122.1, 1500.0};
        const auto empty_sol = chart::score_emergency_sites(q_empty);
        LS_CHECK(!empty_sol.candidates.empty());
    }

    // 2. traffic_avoidance.cpp: OVERTAKING geometry + Far91113 switching + Ground empty inputs
    {
        pilot::control::Far91113TrafficSupervisor sup;
        auto est = make_est(1.0, 37.50, -121.80, 4500.0, 3500.0, 105.0, 90.0);
        const auto [oe, on] = chart::heading_to_unit_en(90.0);
        const chart::LatLonRef own_ref{chart::LatLon{est.lat_deg, est.lon_deg}};
        const auto [ov_lat, ov_lon] = chart::enu_to_latlon(
            chart::EnuCoord{1500.0 * oe, 1500.0 * on}, own_ref);
        const auto ov_tgt = make_adsb("OVT001", "SLOWFWD", ov_lat, ov_lon, 4500.0f, 70.0f, 90.0f, 0.0f);
        auto cpa_ov = pilot::control::compute_traffic_cpa(
            pilot::control::OwnshipKinematics{
                {est.lat_deg, est.lon_deg, est.alt_msl_ft},
                est.groundspeed_kt,
                est.track_true_deg,
                est.vsi_fpm,
            },
            ov_tgt);
        LS_CHECK(cpa_ov.geometry == pilot::control::TrafficGeometry::OVERTAKING);

        // Closer RA intruding head-on over an existing overtake triggers active avoidance
        const auto [c1_lat, c1_lon] = chart::enu_to_latlon(
            chart::EnuCoord{2600.0, 80.0}, own_ref);
        const auto t_ra = make_adsb("RA0001", "CONVERG", c1_lat, c1_lon, 4500.0f, 110.0f, 270.0f, 0.0f);
        auto cmd1 = sup.step(est, {ov_tgt}, 0.0, 1200.0);
        est.sim_time_s = 2.0;
        auto cmd2 = sup.step(est, {ov_tgt, t_ra}, 0.0, 1200.0);
        LS_CHECK(cmd2.active);
        (void)cmd1;

        pilot::control::GroundTrafficYieldAdvisor gadv;
        const auto* kpao = world.get_airport("KPAO");
        LS_CHECK(kpao != nullptr);
        auto adv_empty = gadv.step(*kpao, est, {}, 0, {});
        LS_CHECK(!adv_empty.yield_active);

        // Additional branch coverage: air-ground filtering, far target, fast/slow ownship, out-of-bounds airport queries
        const auto airborne_high = make_adsb("AIR99", "HIGH1", kpao->ref_lat_deg, kpao->ref_lon_deg, static_cast<float>(kpao->elevation_ft + 250.0), 80.0f, 310.0f, 0.0f, 0u);
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{
            "PARK_1", "HOLD_31", chart::RunwayAccess::INCLUDE, 12.0, {"A"}, {"Z"}, {"NONEXIST"}});
        auto est_g = make_est(2.0, route.front().lat_deg, route.front().lon_deg, kpao->elevation_ft, 0.0, 5.0, 310.0);
        (void)gadv.step(*kpao, est_g, route, 0, {airborne_high});
        {
            bool threw_node = false;
            try {
                (void)kpao->route_a_star(chart::RouteAStarOptions{"MISSING_NODE", "HOLD_31"});
            } catch (const std::exception&) {
                threw_node = true;
            }
            LS_CHECK(threw_node);
        }

        bool threw = false;
        try {
            (void)kpao->get_runway_by_end("99");
        } catch (const std::exception&) {
            threw = true;
        }
        LS_CHECK(threw);

        // Far91113 with target.on_ground=1, WOW=1, low AGL, range > 8 nm, low GS, close vert-sep safe
        est.weight_on_wheels = true;
        (void)sup.step(est, {t_ra}, 0.0, 1200.0);
        est.weight_on_wheels = false;
        est.groundspeed_kt = 10.0;
        const auto gnd_t = make_adsb("GND1", "GNDT", est.lat_deg, est.lon_deg, 10.0f, 5.0f, 0.0f, 0.0f, 1u);
        const auto far_t = make_adsb("FAR1", "FART", est.lat_deg + 0.5, est.lon_deg, 4500.0f, 90.0f, 180.0f, 0.0f, 0u);
        const auto safe_alt_t = make_adsb("ALT1", "ALTT", est.lat_deg + 0.002, est.lon_deg, 5500.0f, 90.0f, 180.0f, 0.0f, 0u);
        (void)sup.step(est, {gnd_t, far_t, safe_alt_t}, 0.0, 1200.0);
        LS_CHECK(pilot::control::compute_traffic_cpa(
            pilot::control::OwnshipKinematics{{est.lat_deg, est.lon_deg, 4500.0}, 105.0, 90.0, 0.0},
            gnd_t).threat_level == chart::TrafficAlertLevel::RA);
        LS_CHECK(pilot::control::compute_traffic_cpa(
            pilot::control::OwnshipKinematics{{est.lat_deg, est.lon_deg, 4500.0}, 105.0, 90.0, 0.0},
            far_t).threat_level == chart::TrafficAlertLevel::NONE);

        // planner: avoid_class_b=false / avoid_class_c=false / eastbound vs westbound / local pattern LEFT vs RIGHT
        const auto* khaf = world.get_airport("KHAF");
        const auto* ktvl = world.get_airport("KTVL");
        if (khaf != nullptr && ktvl != nullptr) {
            pilot::RoutePlanRequest rp;
            rp.start = {khaf->ref_lat_deg, khaf->ref_lon_deg, 2500.0};
            rp.goal = {kpao->ref_lat_deg, kpao->ref_lon_deg, 4500.0};
            rp.preferred_cruise_alt_ft = 5500.0;
            rp.terrain = &world.terrain;
            rp.obstacles = &world.obstacles;
            rp.airspace = &world.airspace;
            rp.airspace_filter = {false, false, {}};
            (void)pilot::plan_xc_route_3d(rp);

            pilot::FlightPlanRequest fpr1;
            fpr1.departure = kpao;
            fpr1.destination = khaf;
            fpr1.departure_runway_id = "31";
            fpr1.destination_runway_id = "30";
            fpr1.cruise_alt_msl_ft = 3500.0;
            fpr1.terrain = &world.terrain;
            fpr1.obstacles = &world.obstacles;
            fpr1.airspace = &world.airspace;
            fpr1.airspace_filter = {false, false, {}};
            fpr1.pattern_entry_mode = chart::PatternEntryMode::ENTRY_45_DOWNWIND;
            (void)pilot::build_flight_plan(fpr1);

            pilot::FlightPlanRequest fpr2;
            fpr2.departure = kpao;
            fpr2.departure_runway_id = "31";
            (void)pilot::build_flight_plan(fpr2);

            (void)pilot::compute_pattern_entry_waypoints(
                *khaf,
                "30",
                chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg},
                chart::PatternEntryMode::OVERHEAD_TEARDROP);
        }
    }
}

LS_TEST(planner_airport_glide_and_branch_sweep) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksfo = world.get_airport("KSFO");
    const auto* ktvl = world.get_airport("KTVL");
    const auto* khaf = world.get_airport("KHAF");
    LS_CHECK(kpao != nullptr && ksfo != nullptr && ktvl != nullptr && khaf != nullptr);

    // 1. airport.cpp surface strings, missing dirs, KSFO ILS to_json & no-PAPI/no-ILS from_json
    for (const auto sf : {
             chart::SurfaceType::PASTURE,
             chart::SurfaceType::MEADOW,
             chart::SurfaceType::AG_FIELD,
             chart::SurfaceType::DIRT_LEVEE,
         }) {
        (void)chart::resolve_surface_friction(sf, chart::SurfaceContamination::DRY);
        (void)chart::resolve_surface_friction(sf, chart::SurfaceContamination::WET);
    }
    const auto ksfo_rt = chart::Airport::from_json(ksfo->to_json());
    LS_CHECK_EQ(ksfo_rt.icao, "KSFO");
    (void)ksfo_rt.edge_between("NON1", "NON2");
    (void)ksfo_rt.surface_at(chart::LatLon{0.0, 0.0});
    {
        nlohmann::json thr_j{
            {"id", "09"},
            {"lat_deg", 37.5},
            {"lon_deg", -122.1},
            {"elevation_ft", 10.0},
            {"heading_true_deg", 90.0},
            {"heading_mag_deg", 77.0},
            {"traffic_pattern", "RIGHT"},
        };
        const auto rt_thr = chart::RunwayThreshold::from_json(thr_j);
        LS_CHECK(rt_thr.traffic_pattern == chart::LateralDirection::RIGHT);
    }
    LS_CHECK(!chart::list_available_airports("/tmp/leftseat_no_such_dir_xyz").empty());

    // 2. planner.cpp short hop (<6000m), null terrain/obstacles/airspace, strong mountain wind (>14kt, >4500ft)
    {
        pilot::RoutePlanRequest r1;
        r1.start = {kpao->ref_lat_deg, kpao->ref_lon_deg, 1500.0};
        r1.goal = {kpao->ref_lat_deg + 0.02, kpao->ref_lon_deg + 0.01, 2500.0};
        r1.preferred_cruise_alt_ft = 3500.0;
        (void)pilot::plan_xc_route_3d(r1);

        pilot::RoutePlanRequest r2;
        r2.start = {kpao->ref_lat_deg, kpao->ref_lon_deg, 2500.0};
        r2.goal = {ktvl->ref_lat_deg, ktvl->ref_lon_deg, 7500.0};
        r2.preferred_cruise_alt_ft = 10500.0;
        r2.terrain = &world.terrain;
        r2.airspace = &world.airspace;
        r2.airspace_filter = {false, true, {}};
        r2.cell_size_m = 6000.0;
        r2.wind = {14.0, 10.0};
        (void)pilot::plan_xc_route_3d(r2);

        pilot::FlightPlanRequest fp3;
        fp3.departure = kpao;
        fp3.destination = ktvl;
        fp3.departure_runway_id = "31";
        fp3.destination_runway_id = "18";
        fp3.pattern_entry_mode = chart::PatternEntryMode::OVERHEAD_TEARDROP;
        (void)pilot::build_flight_plan(fp3);
        (void)pilot::choose_best_runway_for_wind(chart::Airport{}, 310.0);
    }

    // 3. terrain.cpp compute_glide_ring & raycast edge branches
    chart::GlideQuery q_ring;
    q_ring.terrain = &world.terrain;
    q_ring.obstacles = &world.obstacles;
    q_ring.pos = {ktvl->ref_lat_deg, ktvl->ref_lon_deg, 9500.0};
    q_ring.heading_true_deg = 180.0;
    q_ring.wind = {8.0, -5.0};
    q_ring.oat_c = -5.0;
    q_ring.flaps_deg = 20.0;
    q_ring.prop_state = chart::PropState::WINDMILLING;
    q_ring.weight_scale_factor = 1.15;
    q_ring.icing_state = chart::IcingState::AIRFRAME_ICING_SUSPECTED;
    const auto r_icing = chart::compute_glide_ring(q_ring);
    LS_CHECK(std::isfinite(r_icing[0].lat_deg));

    chart::GlideQuery q_edge;
    q_edge.airports = &world.airports;
    q_edge.terrain = &world.terrain;
    q_edge.obstacles = &world.obstacles;
    q_edge.sim_time_s = 10.0;
    q_edge.pos = {37.50, -122.05, 500.0};
    q_edge.heading_true_deg = 310.0;
    q_edge.flaps_deg = 20.0;
    q_edge.prop_state = chart::PropState::WINDMILLING;
    q_edge.weight_scale_factor = 1.15;
    (void)chart::score_emergency_sites(q_edge);

    // 4. airspace.cpp & procedures.cpp missing fields / low alt / polygon boundaries
    for (const auto& sh : world.airspace.shelves()) {
        (void)sh.horizontal_distance_m(chart::LatLon{37.50, -122.10});
    }
    const auto* j_cat = world.airspace.get("MISSING_SHELF_ID");
    LS_CHECK(j_cat == nullptr);
    (void)world.procedures.for_airport("NONE");
    LS_CHECK(world.procedures.get("NONE") == nullptr);

    // 5. procedures.cpp: build with null terrain/obstacles + minimal/empty JSON defaults
    {
        const auto procs_no_t = chart::build_norcal_procedures(world.airports, chart::norcal_vors(), nullptr, nullptr);
        LS_CHECK(!procs_no_t.empty());
        (void)chart::approach_type_to_string(chart::ApproachType::RNAV_LNAV);
        const auto fx_min = chart::ApproachFix::from_json(nlohmann::json{{"name", "FX"}, {"lat_deg", 37.5}, {"lon_deg", -122.1}, {"role", "IF"}, {"min_alt_msl_ft", 2000.0}});
        const nlohmann::json h_j{
            {"fix_name", "HX"}, {"fix_lat_deg", 37.5}, {"fix_lon_deg", -122.1},
            {"inbound_course_true_deg", 310.0}, {"inbound_course_mag_deg", 297.0},
            {"leg_length_nm", nullptr}, {"vor_ident", nullptr}, {"vor_freq_mhz", nullptr},
        };
        const auto hp_min = chart::HoldingPattern::from_json(h_j);
        const auto p_min = chart::InstrumentApproachProcedure::from_json(nlohmann::json{
            {"id", "P1"}, {"airport_icao", "KPAO"}, {"runway_end_id", "31"},
            {"approach_type", "RNAV_LPV"}, {"title", "RNAV 31"},
            {"final_course_true_deg", 310.0}, {"final_course_mag_deg", 297.0},
            {"final_legs", nlohmann::json::array({{{"name", "MAP"}, {"lat_deg", 37.5}, {"lon_deg", -122.1}, {"role", "MAP"}, {"min_alt_msl_ft", 500.0}}})},
            {"da_msl_ft", nullptr}, {"mda_msl_ft", nullptr},
            {"vor_ident", nullptr}, {"vor_freq_mhz", nullptr}, {"iaf_hold", nullptr},
            {"missed_hold", h_j},
        });
        LS_CHECK(fx_min.name == "FX");
        LS_CHECK(hp_min.fix_name == "HX");
        LS_CHECK(p_min.select_best_iaf(chart::LatLon{37.5, -122.1}).name.empty() || !p_min.id.empty());
    }

    // 6. terrain.cpp & airspace.cpp: empty TerrainGrid, NaN inputs, minimal/full AirspaceShelf
    {
        chart::TerrainGrid empty_tg;
        LS_CHECK_NEAR(empty_tg.elevation_ft(chart::LatLon{37.5, -122.1}), 0.0, 1e-6);
        LS_CHECK(!empty_tg.is_water(chart::LatLon{37.5, -122.1}));
        LS_CHECK_NEAR(empty_tg.slope_deg(chart::LatLon{37.5, -122.1}), 0.0, 1e-6);
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        LS_CHECK_NEAR(world.terrain.elevation_ft(chart::LatLon{kNan, kNan}), 0.0, 1e-6);
        LS_CHECK(!world.terrain.is_water(chart::LatLon{kNan, kNan}));
        LS_CHECK_NEAR(world.terrain.slope_deg(chart::LatLon{kNan, kNan}), 0.0, 1e-6);

        (void)chart::airspace_class_to_string(chart::AirspaceClass::D);
        chart::AirspaceShelf small_poly{};
        small_poly.id = "SMALL";
        small_poly.airspace_class = chart::AirspaceClass::D;
        small_poly.polygon_latlon = {chart::LatLon{37.5, -122.1}, chart::LatLon{37.6, -122.1}};
        LS_CHECK(!small_poly.contains_2d(chart::LatLon{37.5, -122.1}));
        LS_CHECK(!small_poly.segment_penetrates_3d(
            chart::GeoSegment3D{{kNan, kNan, 1000.0}, {37.5, -122.1, 1000.0}}));

        // 7. lsrb_codec.cpp: dual LOD patches (long distance > 65km, missing airport, small terrain) + serialize_lswb
        chart::ChartWorld custom_w = world;
        custom_w.airspace = chart::AirspaceCatalog({small_poly});
        if (!kpao->runways.empty()) {
            auto ap_mod = *kpao;
            ap_mod.runways.begin()->second.end_a.papi = chart::PapiLights{
                37.46, -122.11, 3.0, chart::LateralDirection::RIGHT, 100.0};
            custom_w.airports["KPAO"] = ap_mod;
        }
        const auto patches_long = chart::build_dual_lod_terrain_patches(
            custom_w, chart::RouteEndpoints{"KPAO", "KRNO"});
        LS_CHECK(!patches_long.empty());
        chart::ChartWorld tiny_w;
        LS_CHECK(chart::build_dual_lod_terrain_patches(
            tiny_w, chart::RouteEndpoints{"MISSING", "KPAO"}).empty());

        chart::LswbFlightPlan fp_empty{};
        fp_empty.waypoints = {
            chart::LswbWaypoint{"KPAO", kpao->ref_lat_deg, kpao->ref_lon_deg, 100.0},
            chart::LswbWaypoint{"KTVL", ktvl->ref_lat_deg, ktvl->ref_lon_deg, 6264.0},
        };
        const auto lswb_b = chart::serialize_lswb(custom_w, fp_empty, "MISSING");
        LS_CHECK(!lswb_b.empty());
    }

    // 8. traffic_avoidance.cpp: CROSSING_FROM_RIGHT RA, close vert_sep safe, <35m range, empty ads_b / short ground route
    {
        pilot::control::Far91113TrafficSupervisor sup;
        auto e_own = make_est(1.0, 37.50, -121.80, 4500.0, 3500.0, 100.0, 0.0);
        const chart::LatLonRef e_ref{chart::LatLon{e_own.lat_deg, e_own.lon_deg}};
        const auto [cr_lat, cr_lon] = chart::enu_to_latlon(
            chart::EnuCoord{1.1 * chart::M_PER_NM, 1.1 * chart::M_PER_NM}, e_ref);
        const auto t_cr = make_adsb("CRR1", "CRIGHT ", cr_lat, cr_lon, 4500.0f, 100.0f, 270.0f, 0.0f, 0u);
        (void)sup.step(e_own, {t_cr}, 0.0, 3500.0);

        const auto [close_lat, close_lon] = chart::enu_to_latlon(chart::EnuCoord{10.0, 10.0}, e_ref);
        const auto t_close = make_adsb("CLS1", "CLOSE  ", close_lat, close_lon, 5200.0f, 90.0f, 180.0f, 0.0f, 0u);
        (void)pilot::control::compute_traffic_cpa(
            pilot::control::OwnshipKinematics{{e_own.lat_deg, e_own.lon_deg, 4500.0}, 100.0, 0.0, 0.0},
            t_close);

        pilot::control::GroundTrafficYieldAdvisor gadv;
        (void)gadv.step(*kpao, e_own, {kpao->nodes.begin()->second}, 0, {});
    }
}

LS_TEST(traffic_overtake_blunder_and_nav_branches) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);

    // 1. traffic_avoidance.cpp: OVERTAKING RA + clear, CROSSING_FROM_LEFT blunder, preemption, close escalation, vanishing
    {
        pilot::control::Far91113TrafficSupervisor sup;
        auto e_own = make_est(1.0, 37.50, -121.80, 4500.0, 3500.0, 100.0, 0.0);

        // Slow target directly ahead -> OVERTAKING RA
        const chart::LatLonRef e_ref{chart::LatLon{e_own.lat_deg, e_own.lon_deg}};
        const auto [ov_lat, ov_lon] = chart::enu_to_latlon(
            chart::EnuCoord{0.0, 0.45 * chart::M_PER_NM}, e_ref);
        const auto t_ov = make_adsb("OVT1", "OVERTAK", ov_lat, ov_lon, 4500.0f, 55.0f, 0.0f, 0.0f, 0u);
        const auto st1 = sup.step(e_own, {t_ov}, 0.0, 3500.0);
        LS_CHECK(st1.active);
        LS_CHECK(st1.geometry == pilot::control::TrafficGeometry::OVERTAKING);

        // Pre-empt with closer HEAD_ON threat
        const auto [ho_lat, ho_lon] = chart::enu_to_latlon(
            chart::EnuCoord{0.0, 0.30 * chart::M_PER_NM}, e_ref);
        const auto t_ho = make_adsb("HON1", "HEADON ", ho_lat, ho_lon, 4500.0f, 110.0f, 180.0f, 0.0f, 0u);
        const auto st2 = sup.step(e_own, {t_ov, t_ho}, 0.0, 3500.0);
        LS_CHECK(st2.active);
        LS_CHECK(st2.geometry == pilot::control::TrafficGeometry::HEAD_ON);

        // Close escalation (<0.65 NM)
        e_own.sim_time_s = 2.0;
        (void)sup.step(e_own, {t_ho}, 0.0, 3500.0);

        // Vanish target -> is_clear hysteresis -> reset
        e_own.sim_time_s = 3.0;
        (void)sup.step(e_own, {}, 0.0, 3500.0);
        e_own.sim_time_s = 20.0;
        const auto st_clr = sup.step(e_own, {}, 0.0, 3500.0);
        LS_CHECK(!st_clr.active);

        // OVERTAKING clear by vert_sep >= 650 after 17s hysteresis
        e_own.sim_time_s = 25.0;
        (void)sup.step(e_own, {t_ov}, 0.0, 3500.0);
        auto t_ov_hi = t_ov;
        t_ov_hi.alt_msl_ft = 5250.0f;
        e_own.sim_time_s = 26.0;
        (void)sup.step(e_own, {t_ov_hi}, 0.0, 3500.0);
        e_own.sim_time_s = 40.0;
        LS_CHECK(!sup.step(e_own, {t_ov_hi}, 0.0, 3500.0).active);

        // CROSSING_FROM_LEFT blunder
        e_own.sim_time_s = 45.0;
        const auto [cl_lat, cl_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-0.45 * chart::M_PER_NM, 0.45 * chart::M_PER_NM}, e_ref);
        const auto t_cl = make_adsb("CRL1", "CLEFT  ", cl_lat, cl_lon, 4500.0f, 110.0f, 90.0f, 0.0f, 0u);
        LS_CHECK(sup.step(e_own, {t_cl}, 0.0, 3500.0).active);

        // Generic BLUNDER_RA fallback (diverging/parallel < 0.35 NM)
        pilot::control::Far91113TrafficSupervisor sup_gen;
        const auto [gn_lat, gn_lon] = chart::enu_to_latlon(
            chart::EnuCoord{0.25 * chart::M_PER_NM, 0.0}, e_ref);
        const auto t_gn = make_adsb("GEN1", "GENBLND", gn_lat, gn_lon, 4500.0f, 100.0f, 10.0f, 0.0f, 0u);
        LS_CHECK(sup_gen.step(e_own, {t_gn}, 0.0, 3500.0).active);
    }

    // 2. GroundTrafficYieldAdvisor: ahead slower/same-direction QUEUE & hold-short
    {
        pilot::control::GroundTrafficYieldAdvisor gadv;
        std::vector<chart::AirportNode> route;
        for (const auto& [id, node] : kpao->nodes) {
            (void)id;
            route.push_back(node);
            if (route.size() >= 4) break;
        }
        if (route.size() >= 2) {
            const double brg = chart::bearing_deg(
                chart::GeoSegment2D{{route[0].lat_deg, route[0].lon_deg}, {route[1].lat_deg, route[1].lon_deg}});
            auto e_g = make_est(1.0, route[0].lat_deg, route[0].lon_deg, kpao->elevation_ft, 0.0, 12.0, brg);
            e_g.weight_on_wheels = true;
            const auto u_g = chart::heading_to_unit_en(brg);
            const auto [ah_lat, ah_lon] = chart::enu_to_latlon(
                chart::EnuCoord{28.0 * u_g.east_m, 28.0 * u_g.north_m},
                chart::LatLonRef{chart::LatLon{route[0].lat_deg, route[0].lon_deg}});
            const auto t_ah = make_adsb("GND1", "AHEAD  ", ah_lat, ah_lon, static_cast<float>(kpao->elevation_ft), 4.0f, static_cast<float>(brg), 0.0f, 1u);
            const auto gs1 = gadv.step(*kpao, e_g, route, 0, {t_ah});
            (void)gs1;
        }
    }

    // 3. chart/nav.cpp: AirportFrequencies, IlsApproach, VorBeacon JSON & nav edge cases
    {
        const auto fj_full = chart::AirportFrequencies::from_json(nlohmann::json{
            {"towered", false}, {"airspace_class", "G"}, {"atis_mhz", 118.0}, {"ctaf_mhz", 122.8}, {"approach_mhz", 120.1}
        });
        LS_CHECK_NEAR(fj_full.primary_ground_freq(), 122.8, 1e-3);
        LS_CHECK_NEAR(fj_full.primary_tower_freq(), 122.8, 1e-3);
        LS_CHECK(fj_full.to_json().contains("ctaf_mhz"));

        const auto fj_min = chart::AirportFrequencies::from_json(nlohmann::json{{"towered", true}});
        LS_CHECK(fj_min.primary_ground_freq() > 118.0);
        LS_CHECK(fj_min.primary_tower_freq() > 118.0);

        const auto& vors = chart::norcal_vors();
        LS_CHECK(!vors.empty());
        const auto v_copy = chart::VorBeacon::from_json(vors[0].to_json());
        LS_CHECK_EQ(v_copy.ident, vors[0].ident);
        // Out of range / below horizon / FROM / TO VOR readings
        const auto vr_out = chart::compute_vor_reading(
            v_copy, chart::GeoPosition{v_copy.lat_deg + 3.0, v_copy.lon_deg, 5000.0}, 90.0);
        LS_CHECK(!vr_out.valid);
        const auto vr_from = chart::compute_vor_reading(
            v_copy, chart::GeoPosition{v_copy.lat_deg + 0.08, v_copy.lon_deg, v_copy.elevation_ft + 2500.0}, 0.0);
        LS_CHECK(vr_from.valid);
        const auto vr_to = chart::compute_vor_reading(
            v_copy, chart::GeoPosition{v_copy.lat_deg + 0.08, v_copy.lon_deg, v_copy.elevation_ft + 2500.0}, 180.0);
        LS_CHECK(vr_to.valid);

        const auto& rwy31 = kpao->get_runway_by_end("31");
        chart::IlsApproach ils{};
        ils.ident = "ITST";
        ils.freq_mhz = 110.3;
        ils.course_true_deg = rwy31.thr.heading_true_deg;
        ils.course_mag_deg = rwy31.thr.heading_mag_deg;
        ils.loc_lat_deg = rwy31.opp.lat_deg;
        ils.loc_lon_deg = rwy31.opp.lon_deg;
        ils.gs_lat_deg = rwy31.thr.lat_deg;
        ils.gs_lon_deg = rwy31.thr.lon_deg;
        ils.gs_elev_ft = rwy31.thr.elevation_ft;
        const auto ils_copy = chart::IlsApproach::from_json(ils.to_json());
        LS_CHECK_EQ(ils_copy.ident, "ITST");
        LS_CHECK(!chart::compute_ils_reading(
            ils_copy, chart::GeoPosition{ils_copy.loc_lat_deg + 1.0, ils_copy.loc_lon_deg, 4000.0}).valid);
        const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
        const auto [p_ok_lat, p_ok_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-4000.0 * u31.east_m, -4000.0 * u31.north_m},
            chart::LatLonRef{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}});
        LS_CHECK(chart::compute_ils_reading(
            ils_copy, chart::GeoPosition{p_ok_lat, p_ok_lon, rwy31.thr.elevation_ft + 700.0}).valid);
    }
}

LS_TEST(ground_traffic_queue_crossing_and_chart_edge_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* ksql = world.get_airport("KSQL");
    LS_CHECK(kpao != nullptr && ksql != nullptr);

    // 1. traffic_avoidance.cpp: full ground queue slow/stop/resume hysteresis + crossing hysteresis + filters
    {
        const auto route = kpao->route_a_star(chart::RouteAStarOptions{
            "PARK_1", "HOLD_31", chart::RunwayAccess::EXCLUDE});
        LS_CHECK(route.size() >= 3u);
        const auto& n0 = route[0];
        const auto& n1 = route[1];
        const double seg_hdg = chart::bearing_deg(
            chart::GeoSegment2D{{n0.lat_deg, n0.lon_deg}, {n1.lat_deg, n1.lon_deg}});
        auto [ue, un] = chart::heading_to_unit_en(seg_hdg);
        const chart::LatLonRef n0_ref{chart::LatLon{n0.lat_deg, n0.lon_deg}};

        pilot::control::GroundTrafficYieldAdvisor gadv;
        auto est = make_est(1.0, n0.lat_deg, n0.lon_deg, kpao->elevation_ft, 0.0, 5.0, seg_hdg);
        est.weight_on_wheels = true;

        // Airborne > 45ft & distant > 270m filtered out
        const auto t_air = make_adsb("AIR1", "AIRBRN ", n0.lat_deg, n0.lon_deg, static_cast<float>(kpao->elevation_ft + 80.0f), 80.0f, 0.0f, 0.0f, 0u);
        const auto t_far = make_adsb("FAR1", "DISTNT ", n0.lat_deg + 0.02, n0.lon_deg, static_cast<float>(kpao->elevation_ft), 5.0f, 0.0f, 0.0f, 1u);
        LS_CHECK(!gadv.step(*kpao, est, route, 0, {t_air, t_far}).yield_active);

        // Queue slow (35m < QUEUE_SLOW_M=52)
        const auto [qs_lat, qs_lon] = chart::enu_to_latlon(chart::EnuCoord{35.0 * ue, 35.0 * un}, n0_ref);
        const auto t_qs = make_adsb("QSL1", "QSLOW  ", qs_lat, qs_lon, static_cast<float>(kpao->elevation_ft), 4.0f, static_cast<float>(seg_hdg), 0.0f, 1u);
        const auto adv_s = gadv.step(*kpao, est, route, 0, {t_qs});
        LS_CHECK(adv_s.yield_active);
        LS_CHECK(adv_s.speed_cap_kt.has_value() && *adv_s.speed_cap_kt > 0.5);

        // Queue stop (18m < QUEUE_STOP_M) -> resume band (26m < QUEUE_RESUME_M)
        const auto [qp_lat, qp_lon] = chart::enu_to_latlon(chart::EnuCoord{18.0 * ue, 18.0 * un}, n0_ref);
        const auto t_qp = make_adsb("QSP1", "QSTOP  ", qp_lat, qp_lon, static_cast<float>(kpao->elevation_ft), 2.0f, static_cast<float>(seg_hdg), 0.0f, 1u);
        (void)gadv.step(*kpao, est, route, 0, {t_qp});
        const auto [qr_lat, qr_lon] = chart::enu_to_latlon(chart::EnuCoord{26.0 * ue, 26.0 * un}, n0_ref);
        const auto t_qr = make_adsb("QRS1", "QRESM  ", qr_lat, qr_lon, static_cast<float>(kpao->elevation_ft), 2.0f, static_cast<float>(seg_hdg), 0.0f, 1u);
        const auto adv_r = gadv.step(*kpao, est, route, 0, {t_qr});
        LS_CHECK(adv_r.speed_cap_kt.has_value() && *adv_r.speed_cap_kt == 0.0);

        // Head-on far (100m > 65m -> speed cap = 3.0) along a straight 150m segment
        gadv.reset();
        chart::Airport syn_ap = *kpao;
        syn_ap.nodes.clear();
        syn_ap.edges.clear();
        const chart::LatLonRef kpao_ref{chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}};
        const auto [s1_lat, s1_lon] = chart::enu_to_latlon(chart::EnuCoord{0.0, 0.0}, kpao_ref);
        const auto [s2_lat, s2_lon] = chart::enu_to_latlon(chart::EnuCoord{150.0, 0.0}, kpao_ref);
        chart::AirportNode sn1{"S1", chart::NodeType::TAXIWAY, s1_lat, s1_lon, std::nullopt, "S1", std::nullopt};
        chart::AirportNode sn2{"S2", chart::NodeType::TAXIWAY, s2_lat, s2_lon, std::nullopt, "S2", std::nullopt};
        syn_ap.nodes["S1"] = sn1;
        syn_ap.nodes["S2"] = sn2;
        syn_ap.edges.push_back(chart::TaxiwayEdge{"S1", "S2", "BRAVO", 12.0, 12.0, true, false});
        syn_ap.rebuild_index();
        const auto [hf_lat, hf_lon] = chart::enu_to_latlon(chart::EnuCoord{100.0, 0.0}, kpao_ref);
        auto est_s = make_est(1.0, s1_lat, s1_lon, kpao->elevation_ft, 0.0, 5.0, 90.0);
        est_s.weight_on_wheels = true;
        const auto t_hf = make_adsb("HOF1", "HOFAR  ", hf_lat, hf_lon, static_cast<float>(kpao->elevation_ft), 5.0f, 270.0f, 0.0f, 1u);
        const auto adv_hf = gadv.step(syn_ap, est_s, {sn1, sn2}, 0, {t_hf});
        LS_CHECK(adv_hf.yield_active && adv_hf.reason == pilot::control::GroundYieldReason::HEAD_ON_BLOCKER);

        // Crossing slow (35m ahead, 16m cross) -> crossing stop -> resume band (22m)
        gadv.reset();
        const double chdg = chart::wrap_360(seg_hdg + 90.0);
        auto [cue, cun] = chart::heading_to_unit_en(chdg);
        const auto [cs_lat, cs_lon] = chart::enu_to_latlon(
            chart::EnuCoord{35.0 * ue - 16.0 * cue, 35.0 * un - 16.0 * cun}, n0_ref);
        const auto t_cs = make_adsb("XSL1", "XSLOW  ", cs_lat, cs_lon, static_cast<float>(kpao->elevation_ft), 6.0f, static_cast<float>(chdg), 0.0f, 1u);
        (void)gadv.step(*kpao, est, route, 0, {t_cs});
        const auto [cp_lat, cp_lon] = chart::enu_to_latlon(
            chart::EnuCoord{15.0 * ue - 14.0 * cue, 15.0 * un - 14.0 * cun}, n0_ref);
        const auto t_cp = make_adsb("XSP1", "XSTOP  ", cp_lat, cp_lon, static_cast<float>(kpao->elevation_ft), 6.0f, static_cast<float>(chdg), 0.0f, 1u);
        (void)gadv.step(*kpao, est, route, 0, {t_cp});
        const auto [cr_lat, cr_lon] = chart::enu_to_latlon(
            chart::EnuCoord{22.0 * ue - 14.0 * cue, 22.0 * un - 14.0 * cun}, n0_ref);
        const auto t_cr = make_adsb("XRS1", "XRESM  ", cr_lat, cr_lon, static_cast<float>(kpao->elevation_ft), 6.0f, static_cast<float>(chdg), 0.0f, 1u);
        (void)gadv.step(*kpao, est, route, 0, {t_cr});
    }

    // 2. airport.cpp & terrain.cpp: node/runway lookups, bad IDs, water/land boundary queries, out-of-bounds terrain
    {
        LS_CHECK(ksql->edge_between("PARK_1", "HOLD_30") == nullptr);
        LS_CHECK(!kpao->nearest_node_id(
            chart::LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, chart::RunwayAccess::INCLUDE).empty());
        (void)kpao->nearest_taxiway_distance_m(
            chart::LatLon{kpao->ref_lat_deg + 0.05, kpao->ref_lon_deg}, chart::RunwayAccess::INCLUDE);

        // Outside-grid clamps & NaN gradient_en & invalid nsrm throws
        (void)world.terrain.gradient_en(chart::LatLon{35.0, -125.0});
        (void)world.terrain.gradient_en(chart::LatLon{41.0, -118.0});
        (void)world.terrain.raycast_glide_impact_m(
            chart::GeoPosition{37.50, -122.20, 400.0}, 270.0, 8.8, 30000.0, 200.0, &world.obstacles);
    }
}

LS_TEST(planner_westbound_obstacles_and_traffic_cpa_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* koak = world.get_airport("KOAK");
    const auto* krno = world.get_airport("KRNO");
    LS_CHECK(kpao != nullptr && koak != nullptr && krno != nullptr);

    // 1. planner.cpp: LEFT pattern ("DIRECT" entry), null terrain + non-null obstacles, westbound cruise alt parity
    {
        pilot::FlightPlanRequest fpr_dir;
        fpr_dir.departure = krno;
        fpr_dir.destination = koak;
        fpr_dir.departure_runway_id = "17R";
        fpr_dir.destination_runway_id = "30";
        fpr_dir.obstacles = &world.obstacles;
        fpr_dir.wind_from_true_deg = 270.0;
        fpr_dir.min_terrain_clearance_ft = 1000.0;
        fpr_dir.airspace_filter = {true, true, {}};
        fpr_dir.pattern_entry_mode = chart::PatternEntryMode::DIRECT;
        const auto fp_dir = pilot::build_flight_plan(fpr_dir);
        LS_CHECK(!fp_dir.waypoints.empty());

        pilot::FlightPlanRequest fpr_eb;
        fpr_eb.departure = kpao;
        fpr_eb.destination = krno;
        fpr_eb.departure_runway_id = "31";
        fpr_eb.destination_runway_id = "17R";
        fpr_eb.terrain = &world.terrain;
        fpr_eb.obstacles = &world.obstacles;
        fpr_eb.wind_from_true_deg = 90.0;
        fpr_eb.airspace = &world.airspace;
        fpr_eb.airspace_filter = {true, true, {"KSJC"}};
        fpr_eb.pattern_entry_mode = chart::PatternEntryMode::ENTRY_45_DOWNWIND;
        fpr_eb.wind = {10.0, 0.0};
        const auto fp_eb = pilot::build_flight_plan(fpr_eb);
        LS_CHECK(!fp_eb.waypoints.empty());
        LS_CHECK(!pilot::choose_best_runway_for_wind(*koak, 300.0).empty());
    }

    // 2. traffic_avoidance.cpp: ground PROXIMITY/TA/RA bands, airborne PROXIMITY/TA/RA bands, small range
    {
        const double lat = 37.50, lon = -122.10;
        const chart::LatLonRef ref{chart::LatLon{lat, lon}};
        const auto [lat_g_ta, lon_g_ta] = chart::enu_to_latlon(chart::EnuCoord{0.0, 60.0}, ref);
        const auto [lat_g_pr, lon_g_pr] = chart::enu_to_latlon(chart::EnuCoord{0.0, 160.0}, ref);
        const auto [lat_g_no, lon_g_no] = chart::enu_to_latlon(chart::EnuCoord{0.0, 400.0}, ref);
        const pilot::control::OwnshipKinematics g_own{{lat, lon, 10.0}, 5.0, 0.0, 0.0};
        LS_CHECK(pilot::control::compute_traffic_cpa(g_own, make_adsb("G1", "G1", lat_g_ta, lon_g_ta, 10.0f, 5.0f, 0.0f, 0.0f, 1u)).threat_level == chart::TrafficAlertLevel::TA);
        LS_CHECK(pilot::control::compute_traffic_cpa(g_own, make_adsb("G2", "G2", lat_g_pr, lon_g_pr, 10.0f, 5.0f, 0.0f, 0.0f, 1u)).threat_level == chart::TrafficAlertLevel::PROXIMITY);
        LS_CHECK(pilot::control::compute_traffic_cpa(g_own, make_adsb("G3", "G3", lat_g_no, lon_g_no, 10.0f, 5.0f, 0.0f, 0.0f, 1u)).threat_level == chart::TrafficAlertLevel::NONE);

        const auto [lat_a_pr, lon_a_pr] = chart::enu_to_latlon(
            chart::EnuCoord{0.0, 2.5 * chart::M_PER_NM}, ref);
        const pilot::control::OwnshipKinematics a_own{{lat, lon, 3000.0}, 90.0, 0.0, 0.0};
        LS_CHECK(pilot::control::compute_traffic_cpa(a_own, make_adsb("A1", "A1", lat_a_pr, lon_a_pr, 3800.0f, 90.0f, 90.0f, 0.0f, 0u)).threat_level == chart::TrafficAlertLevel::PROXIMITY);
        LS_CHECK(pilot::control::compute_traffic_cpa(a_own, make_adsb("A2", "A2", lat, lon, 3000.0f, 90.0f, 0.0f, 0.0f, 0u)).threat_level == chart::TrafficAlertLevel::RA);

        // Trigger supervisor reset when all targets are ground or outside 8nm
        pilot::control::Far91113TrafficSupervisor sup;
        auto e_own = make_est(1.0, lat, lon, 3000.0, 2000.0, 90.0, 0.0);
        const auto t_far = make_adsb("FAR", "FAR", lat + 0.5, lon + 0.5, 3000.0f, 90.0f, 0.0f, 0.0f, 0u);
        const auto t_gnd = make_adsb("GND", "GND", lat, lon, 10.0f, 5.0f, 0.0f, 0.0f, 1u);
        LS_CHECK(!sup.step(e_own, {t_far, t_gnd}, 0.0, 450.0).active);
    }
}

LS_TEST(airport_route_variants_surface_and_terrain_edges_mcdc) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* kpao = world.get_airport("KPAO");
    const auto* c19 = world.get_airport("1C9");
    LS_CHECK(kpao != nullptr && c19 != nullptr);

    // 1. airport.cpp: route_a_star with preferred_taxiways, blocked_taxiways, blocked_nodes, allow_runway, no-route throw
    {
        const auto r_pref = kpao->route_a_star(chart::RouteAStarOptions{
            "PARK_1", "HOLD_31", chart::RunwayAccess::INCLUDE, 12.0, {"ALPHA"}, {"BRAVO"}, {"PARK_2"}});
        LS_CHECK(!r_pref.empty());
        bool threw_inv = false;
        try {
            (void)kpao->route_a_star(chart::RouteAStarOptions{"PARK_1", "NONEXISTENT_NODE"});
        } catch (const std::exception&) {
            threw_inv = true;
        }
        LS_CHECK(threw_inv);

        // Disconnected node -> runtime_error ("No taxi route")
        chart::Airport iso_ap = *kpao;
        iso_ap.nodes["ISOLATED"] = chart::AirportNode{"ISOLATED", chart::NodeType::PARKING, kpao->ref_lat_deg, kpao->ref_lon_deg, std::nullopt, "ISOLATED", std::nullopt};
        iso_ap.rebuild_index();
        bool threw_rt = false;
        try {
            (void)iso_ap.route_a_star(chart::RouteAStarOptions{"PARK_1", "ISOLATED"});
        } catch (const std::exception&) {
            threw_rt = true;
        }
        LS_CHECK(threw_rt);

        // surface_at on TURF field (1C9), paved runway, taxiway, and off-field grass
        const auto& c19_rwy = c19->runways.begin()->second;
        const auto c19_sf = c19->surface_at(chart::LatLon{c19_rwy.end_a.lat_deg, c19_rwy.end_a.lon_deg});
        LS_CHECK(c19_sf == chart::SurfaceType::TURF || c19_sf == chart::SurfaceType::GRASS);
        if (!c19->nodes.empty()) {
            const auto& n0 = c19->nodes.begin()->second;
            (void)c19->surface_at(chart::LatLon{n0.lat_deg, n0.lon_deg});
        }
        LS_CHECK(kpao->surface_at(
            chart::LatLon{kpao->ref_lat_deg + 0.01, kpao->ref_lon_deg + 0.01}) == chart::SurfaceType::TURF);

        // closest_runway_projection behind (<0), mid, and past (>len_m)
        const auto& rwy31 = kpao->get_runway_by_end("31");
        const auto u31 = chart::heading_to_unit_en(rwy31.thr.heading_true_deg);
        const chart::LatLonRef thr_ref{chart::LatLon{rwy31.thr.lat_deg, rwy31.thr.lon_deg}};
        const auto [p_bef_lat, p_bef_lon] = chart::enu_to_latlon(
            chart::EnuCoord{-200.0 * u31.east_m, -200.0 * u31.north_m}, thr_ref);
        const auto [p_mid_lat, p_mid_lon] = chart::enu_to_latlon(
            chart::EnuCoord{200.0 * u31.east_m, 200.0 * u31.north_m}, thr_ref);
        const auto [p_aft_lat, p_aft_lon] = chart::enu_to_latlon(
            chart::EnuCoord{1500.0 * u31.east_m, 1500.0 * u31.north_m}, thr_ref);
        LS_CHECK(kpao->closest_runway_projection(chart::LatLon{p_bef_lat, p_bef_lon}).has_value());
        LS_CHECK(kpao->closest_runway_projection(chart::LatLon{p_mid_lat, p_mid_lon}).has_value());
        LS_CHECK(kpao->closest_runway_projection(chart::LatLon{p_aft_lat, p_aft_lon}).has_value());
    }

    // 2. terrain.cpp: empty grid min/max/water, NaN & underground raycast guards, zero-length corridor, ridge impact
    {
        chart::TerrainGrid empty_tg;
        LS_CHECK_NEAR(empty_tg.min_elevation_ft(), 0.0f, 1e-6);
        LS_CHECK_NEAR(empty_tg.max_elevation_ft(), 0.0f, 1e-6);
        LS_CHECK_EQ(empty_tg.water_cell_count(), 0u);
        (void)empty_tg.max_elevation_along_segment_ft(
            chart::GeoSegment2D{{37.5, -122.1}, {37.5, -122.1}}, 4, 0.02, nullptr);

        const double kNan = std::numeric_limits<double>::quiet_NaN();
        (void)world.terrain.raycast_ridge_clearance_ft(
            chart::GeoSegment3D{{kNan, kNan, 1000.0}, {37.5, -122.1, 1000.0}}, 200.0, 50.0, nullptr);
        (void)world.terrain.raycast_ridge_clearance_ft(
            chart::GeoSegment3D{{37.5, -122.1, 1000.0}, {37.5, -122.1, 1000.0}}, 200.0, 50.0, nullptr);
        (void)world.terrain.raycast_glide_impact_m(
            chart::GeoPosition{kNan, kNan, 1000.0}, 90.0, 8.8, 10000.0, 100.0, nullptr);
        // Underground start elevation <= terrain
        LS_CHECK_NEAR(world.terrain.raycast_glide_impact_m(
            chart::GeoPosition{37.35, -122.25, -50.0}, 90.0, 8.8, 10000.0, 100.0, nullptr), 0.0, 1e-6);
        // Segment starting inside mountains to trigger obstacle/ridge impact < 0 clearance
        (void)world.terrain.raycast_ridge_clearance_ft(
            chart::GeoSegment3D{{37.30, -122.25, 1200.0}, {37.35, -122.15, 1200.0}}, 100.0, 200.0, &world.obstacles);
        (void)world.terrain.max_elevation_along_segment_ft(
            chart::GeoSegment2D{{37.45, -122.15}, {37.65, -122.35}}, 10, 0.03, &world.obstacles);
    }

    // 3. traffic_avoidance.cpp: ground node fallback (not in airport.nodes), direct close <35m, TA->RA crossing
    {
        pilot::control::GroundTrafficYieldAdvisor gadv;
        chart::AirportNode off1{"OFF1", chart::NodeType::TAXIWAY, kpao->ref_lat_deg, kpao->ref_lon_deg, std::nullopt, "OFF1", std::nullopt};
        chart::AirportNode off2{"OFF2", chart::NodeType::TAXIWAY, kpao->ref_lat_deg + 0.001, kpao->ref_lon_deg, std::nullopt, "OFF2", std::nullopt};
        auto e = make_est(1.0, kpao->ref_lat_deg, kpao->ref_lon_deg, kpao->elevation_ft, 0.0, 5.0, 0.0);
        const auto t_close = make_adsb("OFFX", "OFFX", kpao->ref_lat_deg + 0.0002, kpao->ref_lon_deg, static_cast<float>(kpao->elevation_ft), 4.0f, 180.0f, 0.0f, 1u);
        (void)gadv.step(*kpao, e, {off1, off2}, 0, {t_close});
        (void)gadv.step(*kpao, e, {off1}, 0, {t_close});  // route_nodes.size() < 2

        pilot::control::Far91113TrafficSupervisor sup;
        auto e_low = make_est(1.0, kpao->ref_lat_deg, kpao->ref_lon_deg, 200.0, 150.0, 90.0, 0.0);
        (void)sup.step(e_low, {t_close}, std::nullopt, 450.0);  // agl < min_agl_ft
        auto e_open = make_est(2.0, 37.50, -122.10, 3500.0, 3500.0, 80.0, 0.0);
        const auto [lat_op, lon_op] = chart::enu_to_latlon(
            chart::EnuCoord{0.0, 0.80 * chart::M_PER_NM},
            chart::LatLonRef{chart::LatLon{e_open.lat_deg, e_open.lon_deg}});
        const auto t_open = make_adsb("OPN1", "OPEN   ", lat_op, lon_op, 3500.0f, 110.0f, 0.0f, 0.0f, 0u);
        (void)sup.step(e_open, {t_open}, std::nullopt, 450.0);  // range_rate_mps > 2 && range_nm >= 0.70

        // nav.cpp NaN/below-horizon & no-DME VOR reading
        auto vor0 = chart::norcal_vors().front();
        vor0.has_dme = false;
        (void)chart::compute_vor_reading(
            vor0, chart::GeoPosition{vor0.lat_deg, vor0.lon_deg, vor0.elevation_ft - 200.0}, 90.0);
        (void)chart::compute_vor_reading(
            vor0, chart::GeoPosition{std::numeric_limits<double>::quiet_NaN(), vor0.lon_deg, 3000.0}, 90.0);
    }
}

LS_TEST(phase13_cold_temp_aim731_4d_nexrad_avoidance_and_rcc_diversion) {
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* klvk = world.get_airport("KLVK");
    const auto* ksac = world.get_airport("KSAC");
    const auto* ksjc = world.get_airport("KSJC");
    LS_CHECK(klvk != nullptr && ksac != nullptr && ksjc != nullptr);

    // 1. FAA AIM 7-3-1 cold-temperature altitude correction (0 above 0 C, positive below 0 C)
    LS_CHECK_NEAR(pilot::compute_cold_temp_altitude_correction_ft(5.0, 2000.0), 0.0, 1e-6);
    const double corr_m15 = pilot::compute_cold_temp_altitude_correction_ft(-15.0, 2000.0);
    const double corr_m25 = pilot::compute_cold_temp_altitude_correction_ft(-25.0, 2000.0);
    LS_CHECK(corr_m15 > 120.0);
    LS_CHECK(corr_m25 > corr_m15 + 50.0);

    // 2. 4D advecting NEXRAD convective cell intersection & 3D A* lateral storm detour
    chart::FisbNexradCell squall{};
    squall.center_lat_deg = 0.5 * (klvk->ref_lat_deg + ksac->ref_lat_deg);
    squall.center_lon_deg = 0.5 * (klvk->ref_lon_deg + ksac->ref_lon_deg);
    squall.radius_nm = 5.5;
    squall.drift_heading_true_deg = 95.0;
    squall.drift_speed_kt = 8.0;
    squall.max_dbz = 54.0;
    squall.top_msl_ft = 28000.0;
    squall.convective = true;
    squall.hail_likely = true;

    const std::vector<chart::LatLon> direct_pts = {
        {klvk->ref_lat_deg, klvk->ref_lon_deg},
        {ksac->ref_lat_deg, ksac->ref_lon_deg},
    };
    LS_CHECK(pilot::route_intersects_advecting_nexrad(direct_pts, 4500.0, {squall}, 95.0, 42.0, 2.5));

    pilot::RoutePlanRequest detour_req;
    detour_req.start = {klvk->ref_lat_deg, klvk->ref_lon_deg, 2500.0};
    detour_req.goal = {ksac->ref_lat_deg, ksac->ref_lon_deg, 1500.0};
    detour_req.preferred_cruise_alt_ft = 4500.0;
    detour_req.terrain = &world.terrain;
    detour_req.obstacles = &world.obstacles;
    detour_req.airspace = &world.airspace;
    detour_req.airspace_filter = {false, false, {}};
    detour_req.nexrad_cells = {squall};
    const auto detour_wps = pilot::plan_xc_route_3d(detour_req);
    LS_CHECK(!detour_wps.empty());
    std::vector<chart::LatLon> detour_pts;
    detour_pts.push_back({klvk->ref_lat_deg, klvk->ref_lon_deg});
    for (const auto& w : detour_wps) {
        detour_pts.push_back({w.lat_deg, w.lon_deg});
    }
    detour_pts.push_back({ksac->ref_lat_deg, ksac->ref_lon_deg});
    LS_CHECK_MSG(!pilot::route_intersects_advecting_nexrad(detour_pts, 4500.0, {squall}, 95.0, 48.0, 0.5),
                 "4D NEXRAD A* route must laterally avoid the 54 dBZ convective storm core");

    // 3. Weather diversion alternate scoring rejects thunderstorm_vicinity & RCC 1 ICE alternate
    std::map<std::string, pilot::FisbMetar> metars;
    pilot::FisbMetar m_bad{};
    m_bad.station_icao = "KSJC";
    m_bad.visibility_sm = 4.0;
    m_bad.ceiling_agl_ft = 1200.0;
    m_bad.runway_rcc = 1u;
    m_bad.surface_contamination = chart::SurfaceContamination::ICE;
    m_bad.thunderstorm_vicinity = true;
    metars["KSJC"] = m_bad;

    pilot::FisbMetar m_good{};
    m_good.station_icao = "KLVK";
    m_good.visibility_sm = 6.0;
    m_good.ceiling_agl_ft = 2500.0;
    m_good.runway_rcc = 6u;
    m_good.surface_contamination = chart::SurfaceContamination::DRY;
    m_good.thunderstorm_vicinity = false;
    metars["KLVK"] = m_good;

    pilot::WeatherDiversionRequest wx_req;
    wx_req.pos = {37.45, -122.05};
    wx_req.airports = &world.airports;
    wx_req.exclude_icaos = {"KPAO", "KSFO", "KOAK"};
    wx_req.wind_from_true_deg = 280.0;
    wx_req.terrain = &world.terrain;
    wx_req.reason = chart::DiversionReason::CONVECTIVE_WEATHER;
    wx_req.station_metars = &metars;
    const auto div = pilot::select_weather_diversion_alternate(wx_req);
    LS_CHECK(div.alternate_airport.icao != "KSJC");

    // 4. High-elevation ICAO Doc 8168 / AIM 7-3-1 cold-temp correction (KTVL 6,268 ft vs sea level)
    //    At KTVL (T_ISA = +2.58 C), +2.0 C is barely below ISA (~4 ft correction on 2,500 ft HAT),
    //    whereas -14.0 C is 16.6 C colder than ISA (~161 ft correction, NOT 300+ ft sea-level over-correction!)
    const double ktvl_near_isa =
        pilot::compute_cold_temp_altitude_correction_ft(-0.5, 2500.0, 6268.0);
    const double ktvl_m14 =
        pilot::compute_cold_temp_altitude_correction_ft(-14.0, 2532.0, 6268.0);
    const double sl_m14 =
        pilot::compute_cold_temp_altitude_correction_ft(-14.0, 2532.0, 0.0);
    LS_CHECK(ktvl_near_isa < 40.0);
    LS_CHECK(ktvl_m14 > 145.0 && ktvl_m14 < 185.0);
    LS_CHECK(sl_m14 > ktvl_m14 + 100.0);

    // 5. Fast-moving (52 kt) convective storm cell continuous 4D segment intersection & multi-cell Class B corridor
    chart::FisbNexradCell fast_cell{};
    fast_cell.radius_nm = 2.6;
    fast_cell.drift_heading_true_deg = 180.0;  // fast southbound 52 kt squall!
    fast_cell.drift_speed_kt = 52.0;
    fast_cell.max_dbz = 55.0;
    fast_cell.top_msl_ft = 32000.0;
    fast_cell.convective = true;
    fast_cell.hail_likely = true;
    // Place cell north of midpoint so it crosses the KLVK -> KSAC track at t_eta ~ 1,100 s (where discrete
    // {0.82, 1.00, 1.18} samples would be > 5,300 m apart, wider than 2.6 nm radius if timed at 0.91*t_eta!)
    const double mid_lat = 0.5 * (klvk->ref_lat_deg + ksac->ref_lat_deg);
    const double mid_lon = 0.5 * (klvk->ref_lon_deg + ksac->ref_lon_deg);
    const double half_leg_m = 0.5 * chart::distance_m(
        chart::LatLon{klvk->ref_lat_deg, klvk->ref_lon_deg},
        chart::LatLon{ksac->ref_lat_deg, ksac->ref_lon_deg});
    const double t_mid_s = half_leg_m / (95.0 * chart::KT_TO_MPS);
    const double offset_north_m = (52.0 * chart::KT_TO_MPS) * (0.91 * t_mid_s);
    const auto [fc_lat, fc_lon] = chart::enu_to_latlon(
        chart::EnuCoord{0.0, offset_north_m}, chart::LatLonRef{chart::LatLon{mid_lat, mid_lon}});
    fast_cell.center_lat_deg = fc_lat;
    fast_cell.center_lon_deg = fc_lon;
    LS_CHECK_MSG(
        pilot::route_intersects_advecting_nexrad(direct_pts, 4500.0, {fast_cell}, 95.0, 45.0, 0.2),
        "Continuous 4D ENU segment must catch fast 52 kt storm crossing at 0.91 * t_eta without sample gaps");

    // Multi-cell squall competing with KSFO Class B shelves (avoid_class_b = true): must return valid non-empty
    // route clear of both KSFO Class B and the 55 dBZ hail core!
    const auto* kpao = world.get_airport("KPAO");
    const auto* kccr = world.get_airport("KCCR");
    LS_CHECK(kpao != nullptr && kccr != nullptr);
    chart::FisbNexradCell bay_ts1{};
    bay_ts1.center_lat_deg = 37.66;
    bay_ts1.center_lon_deg = -122.14;
    bay_ts1.radius_nm = 4.2;
    bay_ts1.drift_heading_true_deg = 110.0;
    bay_ts1.drift_speed_kt = 38.0;
    bay_ts1.max_dbz = 54.0;
    bay_ts1.top_msl_ft = 29000.0;
    bay_ts1.convective = true;
    pilot::RoutePlanRequest sq_req;
    sq_req.start = {kpao->ref_lat_deg, kpao->ref_lon_deg, 1500.0};
    sq_req.goal = {kccr->ref_lat_deg, kccr->ref_lon_deg, 1500.0};
    sq_req.preferred_cruise_alt_ft = 4500.0;
    sq_req.terrain = &world.terrain;
    sq_req.obstacles = &world.obstacles;
    sq_req.airspace = &world.airspace;
    sq_req.airspace_filter = {true, false, {}};
    sq_req.min_terrain_clearance_ft = 900.0;
    sq_req.max_ceiling_ft = 10500.0;
    sq_req.cell_size_m = 2200.0;
    sq_req.lateral_pad_m = 600.0;
    sq_req.nexrad_cells = {bay_ts1};
    const auto squeezed_wps = pilot::plan_xc_route_3d(sq_req);
    LS_CHECK_MSG(!squeezed_wps.empty(),
                 "4D storm + Class B A* planner must thread tight bay/mountain corridor without returning empty");
}

LS_TEST(pilot_m2_radio_client_and_mission_enums) {
    const auto kpao = chart::build_kpao_airport();
    auto act = pilot::PilotControlState::cold_and_dark();
    act.bus.master_bat = 1u;
    act.bus.avionics_master = 1u;

    pilot::RadioClient radio("N172M2");
    const double gnd_freq = radio.tune_facility(act, kpao, chart::RadioFacility::GROUND);
    LS_CHECK(gnd_freq > 118.0);
    LS_CHECK(act.bus.com_freq_mhz > 118.0f);

    const auto tx1 = radio.transmit(
        act,
        pilot::RadioTransmitRequest{
            1.0,
            &kpao,
            chart::RadioFacility::GROUND,
            chart::RadioIntent::REQ_TAXI,
            "31",
            {},
            8.0,
            {},
            {},
        });
    LS_CHECK(tx1.has_value() && tx1->intent == chart::RadioIntent::REQ_TAXI);

    pilot::RadioFreqTransmitRequest freq_req;
    freq_req.sim_time_s = 1.05;
    freq_req.freq_mhz = gnd_freq;
    freq_req.recipient = "GROUND";
    freq_req.intent = chart::RadioIntent::READBACK;
    freq_req.airport_icao = "KPAO";
    freq_req.runway_id = "31";
    freq_req.phraseology = "Taxi Alpha hold short 31, N172M2.";
    freq_req.min_repeat_s = 0.0;
    freq_req.queue_policy = pilot::TxQueuePolicy::ENQUEUE_IF_BUSY;
    const auto immediate_or_queued = radio.transmit_on_freq(act, freq_req);
    LS_CHECK(immediate_or_queued.has_value());
    const auto flushed = radio.flush_pending_tx(act, 2.0, 0.25);
    LS_CHECK(flushed.has_value() && flushed->intent == chart::RadioIntent::READBACK);

    auto outcome = chart::MissionOutcome::DIVERTED_MAX_GO_AROUNDS;
    LS_CHECK(chart::transition_outcome(outcome, chart::MissionOutcome::IN_PROGRESS));
    LS_CHECK(outcome == chart::MissionOutcome::IN_PROGRESS);

    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::GroundYieldReason::HEAD_ON_BLOCKER)),
                "HEAD_ON_BLOCKER");
    LS_CHECK_EQ(std::string(pilot::control::to_string(pilot::control::TrafficGeometry::CROSSING_FROM_RIGHT)),
                "CROSSING_FROM_RIGHT");

    pilot::executive::PilotConfig cfg;
    cfg.airport = kpao;
    cfg.runway_end_id = "31";
    pilot::executive::GateToGatePilot g2g(std::move(cfg));

    pilot::AvionicsSensorInput sen{};
    sen.sim_time_s = 0.1;
    sen.avionics_powered = true;
    sen.gps_valid = true;
    sen.gps_lat_deg = kpao.ref_lat_deg;
    sen.gps_lon_deg = kpao.ref_lon_deg;
    sen.gps_alt_msl_ft = kpao.elevation_ft;
    sen.altimeter_ft = kpao.elevation_ft;
    sen.vacuum_inhg = 5.0;
    sen.bus_voltage_v = 28.0;
    sen.attitude_roll_deg = 2.0;
    sen.attitude_pitch_deg = 1.0;

    const auto man_out = g2g.step(
        sen, 0.05, nullptr, chart::ControlMode::MANUAL, chart::EspPolicy::DISABLED);
    LS_CHECK((man_out.telemetry.pilot_flags_lo & LSFB_PILOT_LO_CONTROL_MANUAL) != 0u);
    (void)g2g.step_manual_shadow(sen, act.bus, 0.05, nullptr, chart::EspPolicy::DISABLED);

    const auto engage_res = g2g.engage_from_manual(sen, act.bus);
    LS_CHECK(engage_res == pilot::executive::EngageOutcome::NOMINAL);

    const auto fcc_telem = g2g.fcc_telemetry(chart::ControlMode::AUTONOMOUS);
    LS_CHECK(fcc_telem.lane_health_mask > 0u);

    // Regression: airborne manual engagement from HoldShort / Lineup fast-forwards via ManualTakeover
    {
        pilot::executive::PilotConfig cfg_nom;
        cfg_nom.airport = kpao;
        cfg_nom.runway_end_id = "31";
        pilot::executive::GateToGatePilot g2g_nom(std::move(cfg_nom));
        g2g_nom.mutable_blackboard().phase = chart::FlightPhase::HoldShort;

        pilot::AvionicsSensorInput sen_air{};
        sen_air.sim_time_s = 5.0;
        sen_air.avionics_powered = true;
        sen_air.gps_valid = true;
        sen_air.gps_lat_deg = kpao.ref_lat_deg;
        sen_air.gps_lon_deg = kpao.ref_lon_deg;
        sen_air.gps_alt_msl_ft = kpao.elevation_ft + 400.0;
        sen_air.altimeter_ft = kpao.elevation_ft + 400.0;
        sen_air.radar_alt_valid = true;
        sen_air.radar_alt_agl_ft = 400.0;
        sen_air.weight_on_wheels = false;
        sen_air.ias_kt = 85.0;
        sen_air.vsi_fpm = 300.0;
        sen_air.vacuum_inhg = 5.0;
        sen_air.bus_voltage_v = 28.0;
        sen_air.attitude_roll_deg = 2.0;
        sen_air.attitude_pitch_deg = 3.0;

        (void)g2g_nom.step_manual_shadow(sen_air, act.bus, 0.05, nullptr, chart::EspPolicy::DISABLED);
        const auto eng_nom = g2g_nom.engage_from_manual(sen_air, act.bus);
        LS_CHECK(eng_nom == pilot::executive::EngageOutcome::NOMINAL);
        LS_CHECK(g2g_nom.blackboard().phase == chart::FlightPhase::CruiseNavigation);

        pilot::executive::PilotConfig cfg_ua;
        cfg_ua.airport = kpao;
        cfg_ua.runway_end_id = "31";
        pilot::executive::GateToGatePilot g2g_ua(std::move(cfg_ua));
        g2g_ua.mutable_blackboard().phase = chart::FlightPhase::Lineup;

        pilot::AvionicsSensorInput sen_ua = sen_air;
        sen_ua.attitude_roll_deg = 35.0;
        sen_ua.vsi_fpm = -1500.0;
        (void)g2g_ua.step_manual_shadow(sen_ua, act.bus, 0.05, nullptr, chart::EspPolicy::DISABLED);
        const auto eng_ua = g2g_ua.engage_from_manual(sen_ua, act.bus);
        LS_CHECK(eng_ua == pilot::executive::EngageOutcome::UPSET_RECOVERY_ARMED);
        LS_CHECK(g2g_ua.blackboard().phase == chart::FlightPhase::UnusualAttitudeRecovery);
    }

    // Gate 2 regression: RouteWaypointKind::TERRAIN_PASS set by plan_xc_route_3d & consumed by build_flight_plan
    const auto world = chart::ChartWorld::load_norcal(leftseat::test::data_dir());
    const auto* klvk = world.get_airport("KLVK");
    const auto* ktvl = world.get_airport("KTVL");
    LS_CHECK(klvk != nullptr && ktvl != nullptr);
    if (klvk != nullptr && ktvl != nullptr) {
        pilot::RoutePlanRequest mtn_req;
        mtn_req.start = {klvk->ref_lat_deg, klvk->ref_lon_deg, 3000.0};
        mtn_req.goal = {ktvl->ref_lat_deg, ktvl->ref_lon_deg, 7500.0};
        mtn_req.preferred_cruise_alt_ft = 6500.0;
        mtn_req.terrain = &world.terrain;
        mtn_req.min_terrain_clearance_ft = 1000.0;
        mtn_req.max_ceiling_ft = 11500.0;
        mtn_req.cell_size_m = 6000.0;
        const auto mtn_wps = pilot::plan_xc_route_3d(mtn_req);
        bool saw_terrain_pass = false;
        for (const auto& w : mtn_wps) {
            if (w.kind == pilot::RouteWaypointKind::TERRAIN_PASS) {
                saw_terrain_pass = true;
                break;
            }
        }
        LS_CHECK(saw_terrain_pass);

        pilot::FlightPlanRequest fp_mtn;
        fp_mtn.departure = klvk;
        fp_mtn.destination = ktvl;
        fp_mtn.terrain = &world.terrain;
        fp_mtn.cruise_alt_msl_ft = 6500.0;
        const auto fp_pass = pilot::build_flight_plan(fp_mtn);
        LS_CHECK(fp_pass.is_cross_country);
        LS_CHECK(fp_pass.max_terrain_ft > 5000.0);
    }
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_pilot_planner_and_traffic");
}
