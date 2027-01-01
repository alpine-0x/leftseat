#include "test_harness.hpp"

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/tracon.hpp"
#include "leftseat/chart/weight_balance.hpp"

#include <array>
#include <cmath>
#include <filesystem>
#include <limits>
#include <numeric>
#include <set>
#include <string>
#include <vector>

using namespace leftseat::chart;

namespace {

const ChartWorld& shared_world() {
    static const ChartWorld world = ChartWorld::load_norcal(leftseat::test::data_dir());
    return world;
}

}  // namespace

LS_TEST(wgs84_geo_wind_and_segment_projection) {
    const double ref_lat = 37.4611;
    const double ref_lon = -122.1150;
    const std::array<std::pair<double, double>, 3> offsets = {{
        {0.0, 0.0},
        {1500.0, -2400.0},
        {-8000.0, 6500.0},
    }};
    for (const auto& [e_in, n_in] : offsets) {
        const auto ll = enu_to_latlon(e_in, n_in, ref_lat, ref_lon);
        const auto en = latlon_to_enu_m(ll.lat_deg, ll.lon_deg, ref_lat, ref_lon);
        LS_CHECK_NEAR(en.east_m, e_in, 1e-4);
        LS_CHECK_NEAR(en.north_m, n_in, 1e-4);
        LS_CHECK_NEAR(distance_m(ref_lat, ref_lon, ll.lat_deg, ll.lon_deg),
                      std::hypot(e_in, n_in), 1e-2);
    }

    const auto ll_e = enu_to_latlon(1000.0, 0.0, ref_lat, ref_lon);
    LS_CHECK_NEAR(bearing_deg(ref_lat, ref_lon, ll_e.lat_deg, ll_e.lon_deg), 90.0, 1e-3);
    const auto ll_nw = enu_to_latlon(-1000.0, 1000.0, ref_lat, ref_lon);
    LS_CHECK_NEAR(bearing_deg(ref_lat, ref_lon, ll_nw.lat_deg, ll_nw.lon_deg), 315.0, 1e-3);

    const auto [vn90, ve90] = wind_from_to_ne_fps(90.0, 10.0);
    LS_CHECK_NEAR(vn90, 0.0, 1e-6);
    LS_CHECK_NEAR(ve90, -10.0 * KT_TO_FPS, 1e-6);

    for (double d : {0.0, 45.0, 135.0, 225.0, 324.0}) {
        const auto [vn, ve] = wind_from_to_ne_fps(d, 14.5);
        const auto [d_out, spd_out] = wind_ne_fps_to_from_kt(vn, ve);
        LS_CHECK_NEAR(heading_diff_deg(d, d_out), 0.0, 1e-6);
        LS_CHECK_NEAR(spd_out, 14.5, 1e-6);
    }

    const auto seg_r = project_onto_segment_m(10.0, 40.0, 0.0, 0.0, 0.0, 100.0);
    LS_CHECK_NEAR(seg_r.along_m, 40.0, 1e-6);
    LS_CHECK_NEAR(seg_r.cross_m, 10.0, 1e-6);
    LS_CHECK_NEAR(seg_r.seg_len_m, 100.0, 1e-6);
    LS_CHECK_NEAR(seg_r.seg_heading_deg, 0.0, 1e-6);
}

LS_TEST(all_25_airports_and_surface_friction_profiles) {
    const auto& w = shared_world();
    LS_CHECK_EQ(NORCAL_AIRPORT_ICAOS.size(), 25u);
    LS_CHECK_EQ(w.airports.size(), 25u);

    std::set<std::string> expected_icaos;
    for (const char* code : NORCAL_AIRPORT_ICAOS) {
        expected_icaos.insert(code);
        LS_CHECK_MSG(w.get_airport(code) != nullptr, code);
    }
    LS_CHECK_EQ(expected_icaos.size(), 25u);

    for (const auto& [code, ap] : w.airports) {
        LS_CHECK(ap.nodes.count("PARK_1") == 1u);
        LS_CHECK(ap.nodes.count("PARK_2") == 1u);
        LS_CHECK(ap.nodes.count("A_2") == 1u);
        LS_CHECK(ap.nodes.count("D_2") == 1u);
        const double sep_m = distance_m(
            ap.nodes.at("A_2").lat_deg, ap.nodes.at("A_2").lon_deg,
            ap.nodes.at("D_2").lat_deg, ap.nodes.at("D_2").lon_deg);
        LS_CHECK_MSG(sep_m >= 38.0 && sep_m <= 42.0, code);

        const double z_ref = w.terrain.elevation_ft(ap.ref_lat_deg, ap.ref_lon_deg);
        LS_CHECK_NEAR(z_ref, ap.elevation_ft, 1.5);
        LS_CHECK_MSG(!w.terrain.is_water(ap.ref_lat_deg, ap.ref_lon_deg), code);

        const auto& first_rwy = ap.runways.begin()->second;
        std::string end_a = first_rwy.end_a.id;
        if (code == "KLVK") end_a = "25R";
        else if (code == "KOAK") end_a = "30";
        else if (code == "KRHV") end_a = "31R";
        else if (code == "KRNO") end_a = "17R";
        const auto route_def = ap.route_a_star("PARK_1", "RUNUP_" + end_a);
        const auto seq_def = ap.extract_taxiway_sequence(route_def);
        LS_CHECK(!seq_def.empty() && seq_def[0] == "A");

        const auto route_delta = ap.route_a_star("PARK_1", "RUNUP_" + end_a, false, 12.0, {"D", "A1"});
        const auto seq_delta = ap.extract_taxiway_sequence(route_delta);
        bool has_d = false;
        bool has_a = false;
        for (const auto& twy : seq_delta) {
            if (twy == "D") has_d = true;
            if (twy == "A") has_a = true;
        }
        LS_CHECK_MSG(has_d && !has_a, code);
        LS_CHECK_EQ(ap.nearest_node_id(ap.nodes.at("D_2").lat_deg, ap.nodes.at("D_2").lon_deg, true), "D_2");
    }

    // O22 dual runways (ASPHALT + TURF) & 1C9 TURF
    const auto* o22 = w.get_airport("O22");
    LS_CHECK(o22 != nullptr);
    LS_CHECK_EQ(o22->runways.at("17/35").surface, "ASPHALT");
    LS_CHECK_EQ(o22->runways.at("17G/35G").surface, "TURF");
    const auto o22_p = o22->get_runway_by_end("17");
    const auto o22_g = o22->get_runway_by_end("17G");
    LS_CHECK_EQ(o22->surface_at(o22_p.thr.lat_deg, o22_p.thr.lon_deg), "ASPHALT");
    LS_CHECK_EQ(o22->surface_at(o22_g.thr.lat_deg, o22_g.thr.lon_deg), "TURF");

    const auto* frazier = w.get_airport("1C9");
    LS_CHECK(frazier != nullptr);
    LS_CHECK_EQ(frazier->runways.at("23/05").surface, "TURF");

    // Surface friction exact parity: 0.020/0.80/0.50, 0.048/0.55/0.38, 0.058/0.52/0.36
    const auto asph_dry = resolve_surface_friction("ASPHALT", SurfaceContamination::DRY);
    LS_CHECK_NEAR(asph_dry.rolling_friction, 0.020, 1e-6);
    LS_CHECK_NEAR(asph_dry.static_friction, 0.80, 1e-6);
    LS_CHECK_NEAR(asph_dry.dynamic_friction, 0.50, 1e-6);
    LS_CHECK_NEAR(asph_dry.bumpiness, 0.00, 1e-6);
    LS_CHECK_EQ(asph_dry.rcc_code, 6u);

    const auto asph_wet = resolve_surface_friction("CONCRETE", SurfaceContamination::WET);
    LS_CHECK_NEAR(asph_wet.rolling_friction, 0.024, 1e-6);
    LS_CHECK_NEAR(asph_wet.static_friction, 0.42, 1e-6);
    LS_CHECK_NEAR(asph_wet.dynamic_friction, 0.28, 1e-6);
    LS_CHECK_EQ(asph_wet.rcc_code, 5u);

    const auto grav_dry = resolve_surface_friction("GRAVEL", SurfaceContamination::DRY);
    LS_CHECK_NEAR(grav_dry.rolling_friction, 0.048, 1e-6);
    LS_CHECK_NEAR(grav_dry.static_friction, 0.55, 1e-6);
    LS_CHECK_NEAR(grav_dry.dynamic_friction, 0.38, 1e-6);
    LS_CHECK_NEAR(grav_dry.bumpiness, 0.04, 1e-6);

    const auto turf_dry = resolve_surface_friction("TURF", SurfaceContamination::DRY);
    LS_CHECK_NEAR(turf_dry.rolling_friction, 0.058, 1e-6);
    LS_CHECK_NEAR(turf_dry.static_friction, 0.52, 1e-6);
    LS_CHECK_NEAR(turf_dry.dynamic_friction, 0.36, 1e-6);
    LS_CHECK_NEAR(turf_dry.bumpiness, 0.03, 1e-6);

    const auto kpao_rt = Airport::from_json(w.get_airport("KPAO")->to_json());
    LS_CHECK_EQ(kpao_rt.icao, "KPAO");
    LS_CHECK_EQ(kpao_rt.nodes.size(), w.get_airport("KPAO")->nodes.size());
}

LS_TEST(norcal_srtm_bin_elevation_water_mask_and_emergency_fields) {
    const auto bin_path = leftseat::test::data_dir() / "terrain" / "norcal_srtm.bin";
    LS_CHECK(std::filesystem::exists(bin_path));
    LS_CHECK_EQ(std::filesystem::file_size(bin_path), 1820873u);

    const auto& t = shared_world().terrain;
    LS_CHECK_EQ(t.n_lat(), 901u);
    LS_CHECK_EQ(t.n_lon(), 951u);
    LS_CHECK(t.has_water_mask());
    LS_CHECK_NEAR(t.min_elevation_ft(), -25.0, 0.5);
    LS_CHECK_NEAR(t.max_elevation_ft(), 11326.0, 0.5);
    LS_CHECK_EQ(t.water_cell_count(), 145151u);

    // Pacific Ocean & SF Bay water
    LS_CHECK(std::abs(t.elevation_ft(37.50, -122.80)) < 2.0);
    LS_CHECK(t.is_water(37.50, -122.80));
    LS_CHECK(std::abs(t.elevation_ft(37.68, -122.28)) < 2.0);
    LS_CHECK(t.is_water(37.68, -122.28));

    // Sub-sea-level Delta stays DRY
    LS_CHECK(!t.is_water(38.05, -121.55));

    // Landmarks: Santa Cruz Mtns, Mt Diablo, Sierra Crest, Lake Tahoe
    LS_CHECK(t.elevation_ft(37.1108, -121.8442) > 2500.0);
    LS_CHECK(t.max_elevation_along_segment_ft(37.86, -121.93, 37.90, -121.90) > 3500.0);
    LS_CHECK(t.max_elevation_along_segment_ft(38.80, -120.20, 39.20, -120.10) > 8500.0);

    const double tahoe_z = t.elevation_ft(39.09, -120.04);
    LS_CHECK(tahoe_z >= 6210.0 && tahoe_z <= 6240.0);
    LS_CHECK(t.is_water(39.09, -120.04));

    // All 16 emergency fields dry & synced
    LS_CHECK_EQ(t.emergency_fields().size(), 16u);
    for (const auto& ef : t.emergency_fields()) {
        LS_CHECK_NEAR(t.elevation_ft(ef.lat_deg, ef.lon_deg), ef.elevation_ft, 1.0);
        LS_CHECK(!t.is_water(ef.lat_deg, ef.lon_deg));
    }

    // NaN coordinate guards return finite safe defaults
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double z_nan_lat = t.elevation_ft(nan_val, -122.0);
    const double z_nan_lon = t.elevation_ft(37.5, nan_val);
    LS_CHECK(std::isfinite(z_nan_lat));
    LS_CHECK(std::isfinite(z_nan_lon));
    LS_CHECK_NEAR(z_nan_lat, 0.0, 1e-9);
    LS_CHECK_NEAR(z_nan_lon, 0.0, 1e-9);
    LS_CHECK(!t.is_water(nan_val, nan_val));
    const auto [grad_e, grad_n] = t.gradient_en(nan_val, nan_val);
    LS_CHECK(std::isfinite(grad_e));
    LS_CHECK(std::isfinite(grad_n));
    LS_CHECK_NEAR(grad_e, 0.0, 1e-9);
    LS_CHECK_NEAR(grad_n, 0.0, 1e-9);
}

LS_TEST(glide_ring_36_azimuth_ridge_occlusion_and_shrink) {
    const auto& w = shared_world();
    const auto* kpao = w.get_airport("KPAO");
    LS_CHECK(kpao != nullptr);

    GlideFootprintSolver solver(&w.airports, &w.terrain, &w.obstacles);
    const auto sol_seized = solver.solve(
        0.0, kpao->ref_lat_deg, kpao->ref_lon_deg, 3000.0, 310.0,
        0.0, 0.0, 15.0, 0.0, false, 1.0, false);
    const auto sol_wm = solver.solve(
        0.0, kpao->ref_lat_deg, kpao->ref_lon_deg, 3000.0, 310.0,
        0.0, 0.0, 15.0, 0.0, true, 1.0, false);
    const auto sol_iced = solver.solve(
        0.0, kpao->ref_lat_deg, kpao->ref_lon_deg, 3000.0, 310.0,
        0.0, 0.0, 15.0, 0.0, false, 1.0, true);

    LS_CHECK_EQ(sol_seized.footprint_ring_latlon.size(), 36u);
    auto mean_r = [&](const GlideSolution& sol) {
        double sum = 0.0;
        for (const auto& pt : sol.footprint_ring_latlon) {
            sum += distance_m(kpao->ref_lat_deg, kpao->ref_lon_deg, pt.lat_deg, pt.lon_deg);
        }
        return sum / 36.0;
    };
    const double r_seized = mean_r(sol_seized);
    const double r_wm = mean_r(sol_wm);
    const double r_iced = mean_r(sol_iced);
    LS_CHECK(r_wm < r_seized * 0.92);
    LS_CHECK(r_iced < r_seized * 0.85);

    // Lake Tahoe alpine water ditching uses ~6225 ft water mask
    const auto sol_tahoe = solver.solve(0.0, 39.09, -120.04, 7400.0, 10.0);
    LS_CHECK_EQ(sol_tahoe.best_candidate.site_type, "WATER_DITCHING");
    LS_CHECK(sol_tahoe.best_candidate.elevation_ft >= 6210.0 &&
             sol_tahoe.best_candidate.elevation_ft <= 6240.0);

    // Synthetic ridge occlusion blocks east ray & behind-ridge runway
    const std::size_t n_lat = 101;
    const std::size_t n_lon = 101;
    std::vector<float> grid_elev(n_lat * n_lon, 100.0f);
    for (std::size_t i = 0; i < n_lat; ++i) {
        for (std::size_t j = 0; j < n_lon; ++j) {
            const double lon = -122.5 + static_cast<double>(j) * 0.01;
            const double z = (lon + 122.00) / 0.015;
            grid_elev[i * n_lon + j] = static_cast<float>(100.0 + 2700.0 * std::exp(-0.5 * z * z));
        }
    }
    TerrainGrid ridge_grid(37.0, 38.0, -122.5, -121.5, n_lat, n_lon, std::move(grid_elev));
    std::map<std::string, Airport> empty_aps;
    const auto ring_occ = compute_glide_ring(
        &ridge_grid, nullptr, 37.50, -122.035, 2200.0, 90.0);
    const double d_east = distance_m(37.50, -122.035, ring_occ[9].lat_deg, ring_occ[9].lon_deg);
    const double d_west = distance_m(37.50, -122.035, ring_occ[27].lat_deg, ring_occ[27].lon_deg);
    LS_CHECK(d_east < 3500.0);
    LS_CHECK(d_west > d_east + 1000.0);
    (void)empty_aps;
}

LS_TEST(obstacles_194_obb_airspace_18_procedures_33_tracon_8_and_wb) {
    const auto& w = shared_world();

    // 1. 194 OBB obstacles & multi-cell bridge OBB intersection
    LS_CHECK_EQ(w.obstacles.size(), 194u);
    LS_CHECK(w.obstacles.tower_for_airport("KSFO") != nullptr);
    LS_CHECK(w.obstacles.tower_for_airport("KTVL") == nullptr);

    const VerticalObstacle* gg = nullptr;
    const VerticalObstacle* sf = nullptr;
    for (const auto& o : w.obstacles.obstacles()) {
        if (o.id == "BRG_GG_DECK") gg = &o;
        if (o.id == "SF_SALESFORCE") sf = &o;
    }
    LS_CHECK(gg != nullptr && sf != nullptr);
    const auto clr_above = w.obstacles.check_clearance(
        sf->lat_deg, sf->lon_deg, sf->top_msl_ft() + 200.0);
    LS_CHECK(clr_above.clear);
    const auto clr_hit = w.obstacles.check_clearance(
        sf->lat_deg, sf->lon_deg, sf->base_elev_ft + 500.0);
    LS_CHECK(!clr_hit.clear);

    const auto [ue, un] = heading_to_unit_en(gg->heading_true_deg);
    const double re = un;
    const double rn = -ue;
    const auto p1 = enu_to_latlon(-1500.0 * ue - 600.0 * re, -1500.0 * un - 600.0 * rn, gg->lat_deg, gg->lon_deg);
    const auto p2 = enu_to_latlon(+1500.0 * ue - 600.0 * re, +1500.0 * un - 600.0 * rn, gg->lat_deg, gg->lon_deg);
    const auto miss_gg = w.obstacles.obstacles_along_segment(p1.lat_deg, p1.lon_deg, p2.lat_deg, p2.lon_deg, 45.0);
    for (const auto& [obs, _] : miss_gg) {
        LS_CHECK(obs->id != "BRG_GG_DECK");
    }
    const auto p3 = enu_to_latlon(-600.0 * re, -600.0 * rn, gg->lat_deg, gg->lon_deg);
    const auto p4 = enu_to_latlon(+600.0 * re, +600.0 * rn, gg->lat_deg, gg->lon_deg);
    const auto hit_gg = w.obstacles.obstacles_along_segment(p3.lat_deg, p3.lon_deg, p4.lat_deg, p4.lon_deg, 45.0);
    bool found_gg = false;
    for (const auto& [obs, al] : hit_gg) {
        if (obs->id == "BRG_GG_DECK" && al >= 500.0 && al <= 600.0) {
            found_gg = true;
        }
    }
    LS_CHECK(found_gg);

    // 2. 18 airspace shelves
    LS_CHECK_EQ(w.airspace.size(), 18u);
    int ksfo_b = 0;
    for (const auto& s : w.airspace.shelves()) {
        if (s.airspace_class == AirspaceClass::B && s.primary_icao == "KSFO") {
            ++ksfo_b;
        }
    }
    LS_CHECK_EQ(ksfo_b, 7);
    LS_CHECK(w.airspace.get("R-2531") != nullptr);
    LS_CHECK(w.airspace.get("R-2513") != nullptr);
    LS_CHECK(w.airspace.get("R-4803N") != nullptr);
    LS_CHECK(!w.airspace.shelves_at(37.6380, -121.5030, 3500.0).empty());
    LS_CHECK(!w.airspace.shelves_at(w.get_airport("KSQL")->ref_lat_deg, w.get_airport("KSQL")->ref_lon_deg, 5000.0).empty());

    // 3. 33 IFR procedures (25 RNAV + 8 VOR/DME) & 10 VORs
    LS_CHECK_EQ(w.vors.size(), 10u);
    LS_CHECK_EQ(w.procedures.size(), 33u);
    int rnav_cnt = 0;
    int vor_cnt = 0;
    for (const auto& p : w.procedures.procedures()) {
        if (p.approach_type == ApproachType::RNAV_LPV) ++rnav_cnt;
        if (p.approach_type == ApproachType::VOR_DME) ++vor_cnt;
    }
    LS_CHECK_EQ(rnav_cnt, 25);
    LS_CHECK_EQ(vor_cnt, 8);
    const auto* ktvl_proc = w.procedures.get("KTVL_RNAV_18");
    LS_CHECK(ktvl_proc != nullptr);
    const auto* faf = ktvl_proc->fix_by_role("FAF");
    LS_CHECK(faf != nullptr);
    const auto lpv = compute_rnav_guidance(*ktvl_proc, faf->lat_deg, faf->lon_deg, faf->min_alt_msl_ft, "FINAL", true);
    LS_CHECK(lpv.valid && lpv.mode == "LPV" && lpv.gp_valid);
    const auto lnav = compute_rnav_guidance(*ktvl_proc, faf->lat_deg, faf->lon_deg, faf->min_alt_msl_ft, "FINAL", false);
    LS_CHECK(lnav.valid && lnav.mode == "LNAV" && !lnav.gp_valid);
    LS_CHECK_NEAR(lnav.full_scale_nm, 0.30, 0.01);

    // 4. 8 TRACON sectors + 1.5 nm hysteresis + MVA
    LS_CHECK_EQ(w.tracon.size(), 8u);
    for (const auto& [icao, ap] : w.airports) {
        const auto& s_geo = w.tracon.sector_at(ap.ref_lat_deg, ap.ref_lon_deg);
        const auto& s_ap = w.tracon.sector_for_airport(icao);
        LS_CHECK_EQ(s_geo.id, s_ap.id);
    }
    LS_CHECK_EQ(w.tracon.sector_at_with_hysteresis(37.531, -121.90, "NCT_EAST_BAY", 1.5).id, "NCT_EAST_BAY");
    LS_CHECK_EQ(w.tracon.sector_at_with_hysteresis(37.498, -121.90, "NCT_EAST_BAY", 1.5).id, "NCT_SOUTH_BAY");
    const auto* s_zoa = w.tracon.get("ZOA_SIERRA_RENO");
    LS_CHECK(s_zoa != nullptr && s_zoa->is_mountainous);
    const double mva_sierra = w.tracon.minimum_vectoring_altitude_ft(*s_zoa, 39.3201, -120.1396, &w.terrain);
    LS_CHECK(mva_sierra >= w.terrain.elevation_ft(39.3201, -120.1396) + 2000.0);

    // 5. Weight & Balance envelope
    LS_CHECK_NEAR(forward_cg_limit_in(1950.0), 35.0, 1e-4);
    LS_CHECK_NEAR(forward_cg_limit_in(2400.0), 38.5, 1e-4);
    LS_CHECK_NEAR(forward_cg_limit_in(2175.0), 36.75, 1e-4);

    WeightAndBalanceConfig util_cfg;
    util_cfg.pilot_lbs = 200.0;
    util_cfg.copilot_lbs = 200.0;
    const auto rep_util = util_cfg.evaluate(5.0, 5.0);
    LS_CHECK(rep_util.within_normal_envelope && rep_util.within_utility_envelope);

    WeightAndBalanceConfig over_cfg;
    over_cfg.pilot_lbs = 170.0;
    over_cfg.copilot_lbs = 170.0;
    over_cfg.rear_left_pax_lbs = 220.0;
    over_cfg.rear_right_pax_lbs = 220.0;
    over_cfg.baggage_lbs = 110.0;
    LS_CHECK(!over_cfg.evaluate(20.0, 20.0).within_normal_envelope);

    WeightAndBalanceConfig bag_cfg;
    bag_cfg.pilot_lbs = 200.0;
    bag_cfg.copilot_lbs = 200.0;
    bag_cfg.baggage_lbs = 145.0;
    const auto rep_bag = bag_cfg.evaluate(15.0, 15.0);
    LS_CHECK(!rep_bag.within_normal_envelope);
    LS_CHECK(rep_bag.violation_reason.has_value());
}

LS_TEST(talpa_rcam_surface_contamination_and_horne_hydroplaning) {
    // 1. FAA TALPA Runway Condition Codes (RCC 6..0) & enum string round-trips
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::DRY), 6u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::WET), 5u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::COMPACTED_SNOW), 3u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::DRY_SNOW), 3u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::STANDING_WATER), 2u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::SLUSH), 2u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::ICE), 1u);
    LS_CHECK_EQ(surface_contamination_rcc(SurfaceContamination::WET_ICE), 0u);

    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::NONE)), "NONE");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::DRIZZLE)), "DRIZZLE");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::RAIN)), "RAIN");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::HEAVY_RAIN)), "HEAVY_RAIN");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::SNOW)), "SNOW");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::SLEET)), "SLEET");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::FREEZING_RAIN)), "FREEZING_RAIN");
    LS_CHECK_EQ(std::string(precip_type_to_string(PrecipType::THUNDERSTORM_HAIL)), "THUNDERSTORM_HAIL");

    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::DRY)), "DRY");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::WET)), "WET");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::STANDING_WATER)), "STANDING_WATER");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::SLUSH)), "SLUSH");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::COMPACTED_SNOW)), "COMPACTED_SNOW");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::DRY_SNOW)), "DRY_SNOW");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::ICE)), "ICE");
    LS_CHECK_EQ(std::string(surface_contamination_to_string(SurfaceContamination::WET_ICE)), "WET_ICE");

    // 2. Horne dynamic tire hydroplaning on STANDING_WATER & SLUSH (Vp = 9 * sqrt(31) ~= 50.11 kt)
    const auto sw_low = resolve_surface_friction("ASPHALT", SurfaceContamination::STANDING_WATER, 20.0, 31.0);
    const auto sw_mid = resolve_surface_friction("ASPHALT", SurfaceContamination::STANDING_WATER, 50.5, 31.0);
    const auto sw_high = resolve_surface_friction("ASPHALT", SurfaceContamination::STANDING_WATER, 62.0, 31.0);
    LS_CHECK_NEAR(sw_low.static_friction, 0.34, 1e-6);
    LS_CHECK(sw_mid.static_friction < sw_low.static_friction);
    LS_CHECK_NEAR(sw_high.static_friction, 0.05, 1e-6);
    LS_CHECK_NEAR(sw_high.dynamic_friction, 0.04, 1e-6);

    const auto slush_hp = resolve_surface_friction("CONCRETE", SurfaceContamination::SLUSH, 60.0, 31.0);
    LS_CHECK_NEAR(slush_hp.static_friction, 0.05, 1e-6);
    LS_CHECK(slush_hp.rolling_friction >= 0.065);

    // 3. Monotonic slipperiness across all surface types & all 8 contamination states
    for (const char* surf : {"ASPHALT", "CONCRETE", "GRAVEL", "DIRT", "TURF", "GRASS"}) {
        for (const auto contam : {
                 SurfaceContamination::DRY,
                 SurfaceContamination::WET,
                 SurfaceContamination::STANDING_WATER,
                 SurfaceContamination::SLUSH,
                 SurfaceContamination::COMPACTED_SNOW,
                 SurfaceContamination::DRY_SNOW,
                 SurfaceContamination::ICE,
                 SurfaceContamination::WET_ICE}) {
            const auto p_lo = resolve_surface_friction(surf, contam, 12.0, 31.0);
            const auto p_hi = resolve_surface_friction(surf, contam, 58.0, 31.0);
            LS_CHECK(p_lo.static_friction >= p_hi.static_friction);
        }
        const auto p_snow = resolve_surface_friction(surf, SurfaceContamination::COMPACTED_SNOW, 35.0);
        const auto p_ice = resolve_surface_friction(surf, SurfaceContamination::ICE, 35.0);
        const auto p_wice = resolve_surface_friction(surf, SurfaceContamination::WET_ICE, 35.0);
        LS_CHECK(p_snow.static_friction > p_ice.static_friction);
        LS_CHECK(p_ice.static_friction > p_wice.static_friction);
        LS_CHECK_EQ(p_wice.rcc_code, 0u);
    }
}

int main() {
    return leftseat::test::run_all("test_chart_world");
}
