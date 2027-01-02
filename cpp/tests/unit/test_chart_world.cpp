#include "test_harness.hpp"

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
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
#include <type_traits>
#include <vector>

using namespace leftseat::chart;

namespace {

const ChartWorld& shared_world() {
    static const ChartWorld world = ChartWorld::load_norcal(leftseat::test::data_dir());
    return world;
}

template <typename EnumT, std::size_t N>
void check_enum_roundtrip(const std::array<detail::EnumNameEntry<EnumT, N>, N>& table) {
    for (const auto& entry : table) {
        const auto s = to_string(entry.value);
        LS_CHECK_EQ(s, entry.name);
        const auto parsed = from_string<EnumT>(s);
        LS_CHECK(parsed.has_value());
        if (parsed.has_value()) {
            LS_CHECK(*parsed == entry.value);
        }
    }
    LS_CHECK(!from_string<EnumT>("__INVALID_ENUM_TOKEN__").has_value());
}

// Compile-time R2 type-safety assertions
static_assert(!std::is_convertible_v<LatLon, LatLonRef>, "LatLon must not implicitly convert to LatLonRef");
static_assert(!std::is_convertible_v<LatLon, EnuCoord>, "LatLon and EnuCoord must be distinct");
static_assert(!std::is_convertible_v<EnuCoord, LatLon>, "EnuCoord and LatLon must be distinct");
static_assert(!std::is_convertible_v<ControlMode, EspPolicy>, "ControlMode and EspPolicy must be distinct");
static_assert(!std::is_convertible_v<PropState, IcingState>, "PropState and IcingState must be distinct");
static_assert(!std::is_convertible_v<RunwayAccess, LpvCapability>, "RunwayAccess and LpvCapability must be distinct");

}  // namespace

LS_TEST(wgs84_geo_wind_and_segment_projection) {
    const LatLon ref{37.4611, -122.1150};
    const LatLonRef origin(ref);
    const std::array<EnuCoord, 3> offsets = {{
        {0.0, 0.0},
        {1500.0, -2400.0},
        {-8000.0, 6500.0},
    }};
    for (const auto& en_in : offsets) {
        const auto ll = enu_to_latlon(en_in, origin);
        const auto en = latlon_to_enu_m(ll, origin);
        LS_CHECK_NEAR(en.east_m, en_in.east_m, 1e-4);
        LS_CHECK_NEAR(en.north_m, en_in.north_m, 1e-4);
        LS_CHECK_NEAR(distance_m(ref, ll),
                      std::hypot(en_in.east_m, en_in.north_m), 1e-2);
    }

    const auto ll_e = enu_to_latlon(EnuCoord{1000.0, 0.0}, origin);
    LS_CHECK_NEAR(bearing_deg(GeoSegment2D{ref, ll_e}), 90.0, 1e-3);
    const auto ll_nw = enu_to_latlon(EnuCoord{-1000.0, 1000.0}, origin);
    LS_CHECK_NEAR(bearing_deg(GeoSegment2D{ref, ll_nw}), 315.0, 1e-3);

    const WindVectorNE w90 = wind_from_to_ne_fps(90.0, 10.0);
    LS_CHECK_NEAR(w90.north_fps, 0.0, 1e-6);
    LS_CHECK_NEAR(w90.east_fps, -10.0 * KT_TO_FPS, 1e-6);

    for (double d : {0.0, 45.0, 135.0, 225.0, 324.0}) {
        const WindVectorNE w = wind_from_to_ne_fps(d, 14.5);
        const auto [d_out, spd_out] = wind_ne_fps_to_from_kt(w);
        LS_CHECK_NEAR(heading_diff_deg(d, d_out), 0.0, 1e-6);
        LS_CHECK_NEAR(spd_out, 14.5, 1e-6);
    }

    const auto seg_r = project_onto_segment_m(
        EnuCoord{10.0, 40.0}, EnuSegment{{0.0, 0.0}, {0.0, 100.0}});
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
            LatLon{ap.nodes.at("A_2").lat_deg, ap.nodes.at("A_2").lon_deg},
            LatLon{ap.nodes.at("D_2").lat_deg, ap.nodes.at("D_2").lon_deg});
        LS_CHECK_MSG(sep_m >= 38.0 && sep_m <= 42.0, code);

        const double z_ref = w.terrain.elevation_ft(LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
        LS_CHECK_NEAR(z_ref, ap.elevation_ft, 1.5);
        LS_CHECK_MSG(!w.terrain.is_water(LatLon{ap.ref_lat_deg, ap.ref_lon_deg}), code);

        const auto& first_rwy = ap.runways.begin()->second;
        std::string end_a = first_rwy.end_a.id;
        if (code == "KLVK") end_a = "25R";
        else if (code == "KOAK") end_a = "30";
        else if (code == "KRHV") end_a = "31R";
        else if (code == "KRNO") end_a = "17R";
        const auto route_def = ap.route_a_star(RouteAStarOptions{"PARK_1", "RUNUP_" + end_a});
        const auto seq_def = ap.extract_taxiway_sequence(route_def);
        LS_CHECK(!seq_def.empty() && seq_def[0] == "A");

        RouteAStarOptions delta_opts;
        delta_opts.start_id = "PARK_1";
        delta_opts.goal_id = "RUNUP_" + end_a;
        delta_opts.runway_access = RunwayAccess::EXCLUDE;
        delta_opts.turn_penalty_m = 12.0;
        delta_opts.preferred_taxiways = {"D", "A1"};
        const auto route_delta = ap.route_a_star(delta_opts);
        const auto seq_delta = ap.extract_taxiway_sequence(route_delta);
        bool has_d = false;
        bool has_a = false;
        for (const auto& twy : seq_delta) {
            if (twy == "D") has_d = true;
            if (twy == "A") has_a = true;
        }
        LS_CHECK_MSG(has_d && !has_a, code);
        LS_CHECK_EQ(
            ap.nearest_node_id(
                LatLon{ap.nodes.at("D_2").lat_deg, ap.nodes.at("D_2").lon_deg},
                RunwayAccess::EXCLUDE),
            "D_2");
    }

    // O22 dual runways (ASPHALT + TURF) & 1C9 TURF
    const auto* o22 = w.get_airport("O22");
    LS_CHECK(o22 != nullptr);
    LS_CHECK(o22->runways.at("17/35").surface == SurfaceType::ASPHALT);
    LS_CHECK(o22->runways.at("17G/35G").surface == SurfaceType::TURF);
    const auto o22_p = o22->get_runway_by_end("17");
    const auto o22_g = o22->get_runway_by_end("17G");
    LS_CHECK(o22->surface_at(LatLon{o22_p.thr.lat_deg, o22_p.thr.lon_deg}) == SurfaceType::ASPHALT);
    LS_CHECK(o22->surface_at(LatLon{o22_g.thr.lat_deg, o22_g.thr.lon_deg}) == SurfaceType::TURF);

    const auto* frazier = w.get_airport("1C9");
    LS_CHECK(frazier != nullptr);
    LS_CHECK(frazier->runways.at("23/05").surface == SurfaceType::TURF);

    // Surface friction exact parity: 0.020/0.80/0.50, 0.048/0.55/0.38, 0.058/0.52/0.36
    const auto asph_dry = resolve_surface_friction(SurfaceType::ASPHALT, SurfaceContamination::DRY);
    LS_CHECK_NEAR(asph_dry.rolling_friction, 0.020, 1e-6);
    LS_CHECK_NEAR(asph_dry.static_friction, 0.80, 1e-6);
    LS_CHECK_NEAR(asph_dry.dynamic_friction, 0.50, 1e-6);
    LS_CHECK_NEAR(asph_dry.bumpiness, 0.00, 1e-6);
    LS_CHECK_EQ(asph_dry.rcc_code, 6u);

    const auto asph_wet = resolve_surface_friction(SurfaceType::CONCRETE, SurfaceContamination::WET);
    LS_CHECK_NEAR(asph_wet.rolling_friction, 0.024, 1e-6);
    LS_CHECK_NEAR(asph_wet.static_friction, 0.42, 1e-6);
    LS_CHECK_NEAR(asph_wet.dynamic_friction, 0.28, 1e-6);
    LS_CHECK_EQ(asph_wet.rcc_code, 5u);

    const auto grav_dry = resolve_surface_friction(SurfaceType::GRAVEL, SurfaceContamination::DRY);
    LS_CHECK_NEAR(grav_dry.rolling_friction, 0.048, 1e-6);
    LS_CHECK_NEAR(grav_dry.static_friction, 0.55, 1e-6);
    LS_CHECK_NEAR(grav_dry.dynamic_friction, 0.38, 1e-6);
    LS_CHECK_NEAR(grav_dry.bumpiness, 0.04, 1e-6);

    const auto turf_dry = resolve_surface_friction(SurfaceType::TURF, SurfaceContamination::DRY);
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
    LS_CHECK(std::abs(t.elevation_ft(LatLon{37.50, -122.80})) < 2.0);
    LS_CHECK(t.is_water(LatLon{37.50, -122.80}));
    LS_CHECK(std::abs(t.elevation_ft(LatLon{37.68, -122.28})) < 2.0);
    LS_CHECK(t.is_water(LatLon{37.68, -122.28}));

    // Sub-sea-level Delta stays DRY
    LS_CHECK(!t.is_water(LatLon{38.05, -121.55}));

    // Landmarks: Santa Cruz Mtns, Mt Diablo, Sierra Crest, Lake Tahoe
    LS_CHECK(t.elevation_ft(LatLon{37.1108, -121.8442}) > 2500.0);
    LS_CHECK(t.max_elevation_along_segment_ft(GeoSegment2D{{37.86, -121.93}, {37.90, -121.90}}) > 3500.0);
    LS_CHECK(t.max_elevation_along_segment_ft(GeoSegment2D{{38.80, -120.20}, {39.20, -120.10}}) > 8500.0);

    const double tahoe_z = t.elevation_ft(LatLon{39.09, -120.04});
    LS_CHECK(tahoe_z >= 6210.0 && tahoe_z <= 6240.0);
    LS_CHECK(t.is_water(LatLon{39.09, -120.04}));

    // All 16 emergency fields dry & synced
    LS_CHECK_EQ(t.emergency_fields().size(), 16u);
    for (const auto& ef : t.emergency_fields()) {
        LS_CHECK_NEAR(t.elevation_ft(LatLon{ef.lat_deg, ef.lon_deg}), ef.elevation_ft, 1.0);
        LS_CHECK(!t.is_water(LatLon{ef.lat_deg, ef.lon_deg}));
    }

    // NaN coordinate guards return finite safe defaults
    const double nan_val = std::numeric_limits<double>::quiet_NaN();
    const double z_nan_lat = t.elevation_ft(LatLon{nan_val, -122.0});
    const double z_nan_lon = t.elevation_ft(LatLon{37.5, nan_val});
    LS_CHECK(std::isfinite(z_nan_lat));
    LS_CHECK(std::isfinite(z_nan_lon));
    LS_CHECK_NEAR(z_nan_lat, 0.0, 1e-9);
    LS_CHECK_NEAR(z_nan_lon, 0.0, 1e-9);
    LS_CHECK(!t.is_water(LatLon{nan_val, nan_val}));
    const auto [grad_e, grad_n] = t.gradient_en(LatLon{nan_val, nan_val});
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
    GlideQuery base_q{};
    base_q.pos = GeoPosition{kpao->ref_lat_deg, kpao->ref_lon_deg, 3000.0};
    base_q.heading_true_deg = 310.0;

    const auto sol_seized = solver.solve(base_q);
    GlideQuery wm_q = base_q;
    wm_q.prop_state = PropState::WINDMILLING;
    const auto sol_wm = solver.solve(wm_q);

    GlideQuery iced_q = base_q;
    iced_q.icing_state = IcingState::AIRFRAME_ICING_SUSPECTED;
    const auto sol_iced = solver.solve(iced_q);

    LS_CHECK_EQ(sol_seized.footprint_ring_latlon.size(), 36u);
    auto mean_r = [&](const GlideSolution& sol) {
        double sum = 0.0;
        for (const auto& pt : sol.footprint_ring_latlon) {
            sum += distance_m(LatLon{kpao->ref_lat_deg, kpao->ref_lon_deg}, pt);
        }
        return sum / 36.0;
    };
    const double r_seized = mean_r(sol_seized);
    const double r_wm = mean_r(sol_wm);
    const double r_iced = mean_r(sol_iced);
    LS_CHECK(r_wm < r_seized * 0.92);
    LS_CHECK(r_iced < r_seized * 0.85);

    // Lake Tahoe alpine water ditching uses ~6225 ft water mask
    GlideQuery tahoe_q{};
    tahoe_q.pos = GeoPosition{39.09, -120.04, 7400.0};
    tahoe_q.heading_true_deg = 10.0;
    const auto sol_tahoe = solver.solve(tahoe_q);
    LS_CHECK(sol_tahoe.best_candidate.site_type == EmergencySiteType::WATER_DITCHING);
    LS_CHECK(sol_tahoe.best_candidate.elevation_ft >= 6210.0 &&
             sol_tahoe.best_candidate.elevation_ft <= 6240.0);

    // Synthetic ridge occlusion blocks east ray & behind-ridge runway
    const std::uint16_t n_lat = 101;
    const std::uint16_t n_lon = 101;
    std::vector<float> grid_elev(static_cast<std::size_t>(n_lat) * n_lon, 100.0f);
    for (std::uint16_t i = 0; i < n_lat; ++i) {
        for (std::uint16_t j = 0; j < n_lon; ++j) {
            const double lon = -122.5 + static_cast<double>(j) * 0.01;
            const double z = (lon + 122.00) / 0.015;
            grid_elev[static_cast<std::size_t>(i) * n_lon + j] =
                static_cast<float>(100.0 + 2700.0 * std::exp(-0.5 * z * z));
        }
    }
    TerrainGrid ridge_grid(
        LatLonBox{37.0, 38.0, -122.5, -121.5},
        GridDimensions{n_lat, n_lon},
        std::move(grid_elev));
    GlideQuery ring_q{};
    ring_q.terrain = &ridge_grid;
    ring_q.pos = GeoPosition{37.50, -122.035, 2200.0};
    ring_q.heading_true_deg = 90.0;
    const auto ring_occ = compute_glide_ring(ring_q);
    const double d_east = distance_m(LatLon{37.50, -122.035}, ring_occ[9]);
    const double d_west = distance_m(LatLon{37.50, -122.035}, ring_occ[27]);
    LS_CHECK(d_east < 3500.0);
    LS_CHECK(d_west > d_east + 1000.0);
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
        GeoPosition{sf->lat_deg, sf->lon_deg, sf->top_msl_ft() + 200.0});
    LS_CHECK(clr_above.clear);
    const auto clr_hit = w.obstacles.check_clearance(
        GeoPosition{sf->lat_deg, sf->lon_deg, sf->base_elev_ft + 500.0});
    LS_CHECK(!clr_hit.clear);

    const auto [ue, un] = heading_to_unit_en(gg->heading_true_deg);
    const double re = un;
    const double rn = -ue;
    const LatLonRef gg_origin(LatLon{gg->lat_deg, gg->lon_deg});
    const auto p1 = enu_to_latlon(
        EnuCoord{-1500.0 * ue - 600.0 * re, -1500.0 * un - 600.0 * rn}, gg_origin);
    const auto p2 = enu_to_latlon(
        EnuCoord{+1500.0 * ue - 600.0 * re, +1500.0 * un - 600.0 * rn}, gg_origin);
    const auto miss_gg = w.obstacles.obstacles_along_segment(GeoSegment2D{p1, p2}, 45.0);
    for (const auto& [obs, _] : miss_gg) {
        LS_CHECK(obs->id != "BRG_GG_DECK");
    }
    const auto p3 = enu_to_latlon(EnuCoord{-600.0 * re, -600.0 * rn}, gg_origin);
    const auto p4 = enu_to_latlon(EnuCoord{+600.0 * re, +600.0 * rn}, gg_origin);
    const auto hit_gg = w.obstacles.obstacles_along_segment(GeoSegment2D{p3, p4}, 45.0);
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
    LS_CHECK(!w.airspace.shelves_at(GeoPosition{37.6380, -121.5030, 3500.0}).empty());
    const auto* ksql = w.get_airport("KSQL");
    LS_CHECK(ksql != nullptr);
    LS_CHECK(!w.airspace.shelves_at(GeoPosition{ksql->ref_lat_deg, ksql->ref_lon_deg, 5000.0}).empty());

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
    const auto* faf = ktvl_proc->fix_by_role(ApproachFixRole::FAF);
    LS_CHECK(faf != nullptr);
    const GeoPosition faf_pos{faf->lat_deg, faf->lon_deg, faf->min_alt_msl_ft};
    const auto lpv = compute_rnav_guidance(
        *ktvl_proc, faf_pos, ApproachFixRole::FINAL, LpvCapability::LPV_ACTIVE);
    LS_CHECK(lpv.valid && lpv.mode == RnavGuidanceMode::LPV && lpv.gp_valid);
    const auto lnav = compute_rnav_guidance(
        *ktvl_proc, faf_pos, ApproachFixRole::FINAL, LpvCapability::LNAV_ONLY);
    LS_CHECK(lnav.valid && lnav.mode == RnavGuidanceMode::LNAV && !lnav.gp_valid);
    LS_CHECK_NEAR(lnav.full_scale_nm, 0.30, 0.01);

    // 4. 8 TRACON sectors + 1.5 nm hysteresis + MVA
    LS_CHECK_EQ(w.tracon.size(), 8u);
    for (const auto& [icao, ap] : w.airports) {
        const auto& s_geo = w.tracon.sector_at(LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
        const auto& s_ap = w.tracon.sector_for_airport(icao);
        LS_CHECK_EQ(s_geo.id, s_ap.id);
    }
    LS_CHECK_EQ(
        w.tracon.sector_at_with_hysteresis(LatLon{37.531, -121.90}, "NCT_EAST_BAY", 1.5).id,
        "NCT_EAST_BAY");
    LS_CHECK_EQ(
        w.tracon.sector_at_with_hysteresis(LatLon{37.498, -121.90}, "NCT_EAST_BAY", 1.5).id,
        "NCT_SOUTH_BAY");
    const auto* s_zoa = w.tracon.get("ZOA_SIERRA_RENO");
    LS_CHECK(s_zoa != nullptr && s_zoa->is_mountainous);
    const double mva_sierra = w.tracon.minimum_vectoring_altitude_ft(
        *s_zoa, LatLon{39.3201, -120.1396}, &w.terrain);
    LS_CHECK(mva_sierra >= w.terrain.elevation_ft(LatLon{39.3201, -120.1396}) + 2000.0);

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
    const auto sw_low = resolve_surface_friction(SurfaceType::ASPHALT, SurfaceContamination::STANDING_WATER, 20.0, 31.0);
    const auto sw_mid = resolve_surface_friction(SurfaceType::ASPHALT, SurfaceContamination::STANDING_WATER, 50.5, 31.0);
    const auto sw_high = resolve_surface_friction(SurfaceType::ASPHALT, SurfaceContamination::STANDING_WATER, 62.0, 31.0);
    LS_CHECK_NEAR(sw_low.static_friction, 0.34, 1e-6);
    LS_CHECK(sw_mid.static_friction < sw_low.static_friction);
    LS_CHECK_NEAR(sw_high.static_friction, 0.05, 1e-6);
    LS_CHECK_NEAR(sw_high.dynamic_friction, 0.04, 1e-6);

    const auto slush_hp = resolve_surface_friction(SurfaceType::CONCRETE, SurfaceContamination::SLUSH, 60.0, 31.0);
    LS_CHECK_NEAR(slush_hp.static_friction, 0.05, 1e-6);
    LS_CHECK(slush_hp.rolling_friction >= 0.065);

    // 3. Monotonic slipperiness across all surface types & all 8 contamination states
    for (const SurfaceType surf : {
             SurfaceType::ASPHALT,
             SurfaceType::CONCRETE,
             SurfaceType::GRAVEL,
             SurfaceType::DIRT,
             SurfaceType::TURF,
             SurfaceType::GRASS}) {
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

LS_TEST(domain_types_enums_and_state_machines) {
    // 1. Exhaustive round-trip checks for all shared domain enums
    check_enum_roundtrip(kFlightPhaseTable);
    check_enum_roundtrip(kMissionOutcomeTable);
    check_enum_roundtrip(kChecklistIdTable);
    check_enum_roundtrip(kAbortReasonTable);
    check_enum_roundtrip(kControlModeTable);
    check_enum_roundtrip(kEspPolicyTable);
    check_enum_roundtrip(kFieldOpsModeTable);
    check_enum_roundtrip(kNavCdiSourceTable);
    check_enum_roundtrip(kNavPositionSourceTable);
    check_enum_roundtrip(kTrafficAlertLevelTable);
    check_enum_roundtrip(kVorToFromTable);
    check_enum_roundtrip(kLateralDirectionTable);
    check_enum_roundtrip(kSurfaceTypeTable);
    check_enum_roundtrip(kObstacleKindTable);
    check_enum_roundtrip(kAirspaceClassTable);
    check_enum_roundtrip(kApproachFixRoleTable);
    check_enum_roundtrip(kHoldingNavSourceTable);
    check_enum_roundtrip(kRnavGuidanceModeTable);
    check_enum_roundtrip(kEmergencySiteTypeTable);
    check_enum_roundtrip(kTerrainLodTable);
    check_enum_roundtrip(kViolationSeverityTable);
    check_enum_roundtrip(kViolationCodeTable);
    check_enum_roundtrip(kTouchdownKindTable);
    check_enum_roundtrip(kHighlightKindTable);
    check_enum_roundtrip(kRadioDirectionTable);
    check_enum_roundtrip(kPatternEntryModeTable);
    check_enum_roundtrip(kHoldingEntryTypeTable);
    check_enum_roundtrip(kDiversionReasonTable);

    // 2. Wire encodings & surface_to_lsfb
    LS_CHECK_EQ(flight_phase_to_wire_u8(FlightPhase::ColdAndDark), 0u);
    LS_CHECK_EQ(flight_phase_to_wire_u8(FlightPhase::ColdOilWarmup), 33u);
    LS_CHECK_EQ(flight_phase_to_wire_u8(FlightPhase::PreflightRejected), 34u);
    LS_CHECK_EQ(flight_phase_to_wire_u8(FlightPhase::ManualTakeover), 35u);
    LS_CHECK(flight_phase_from_wire_u8(35u) == FlightPhase::ManualTakeover);
    LS_CHECK(surface_to_lsfb(SurfaceType::ASPHALT) == LSFB_SURF_ASPHALT);
    LS_CHECK(surface_to_lsfb(SurfaceType::AG_FIELD) == LSFB_SURF_TURF);
    LS_CHECK(surface_to_lsfb(SurfaceType::DIRT_LEVEE) == LSFB_SURF_DIRT);
    LS_CHECK(surface_to_lsfb(SurfaceType::WATER) == LSFB_SURF_WATER);

    // 3. ChecklistRef parameterized forms
    const ChecklistRef far_ref{ChecklistId::FAR91113, "HEAD_ON"};
    LS_CHECK_EQ(to_wire_string(far_ref), "FAR91113_HEAD_ON");
    const auto parsed_far = checklist_ref_from_string("FAR91113_HEAD_ON");
    LS_CHECK(parsed_far.has_value() && *parsed_far == far_ref);
    const auto parsed_ils = checklist_ref_from_string("ILS_KSJC_30L");
    LS_CHECK(parsed_ils.has_value() && parsed_ils->id == ChecklistId::ILS && parsed_ils->detail == "KSJC_30L");
    const auto parsed_ifr = checklist_ref_from_string("IFR_RNAV_LPV_Final");
    LS_CHECK(parsed_ifr.has_value() && parsed_ifr->id == ChecklistId::IFR && parsed_ifr->detail == "RNAV_LPV_Final");
    const ChecklistRef wb_ref{ChecklistId::PREFLIGHT_WEIGHT_AND_BALANCE, "OVERWEIGHT"};
    LS_CHECK_EQ(to_wire_string(wb_ref), "PreflightWeightAndBalance_OVERWEIGHT");
    const auto parsed_wb = checklist_ref_from_string("PreflightWeightAndBalance_OVERWEIGHT");
    LS_CHECK(parsed_wb.has_value() && *parsed_wb == wb_ref);
    LS_CHECK(!checklist_ref_from_string("FAR91113_   ").has_value());
    LS_CHECK(!checklist_ref_from_string("IFR_\t").has_value());
    LS_CHECK(!checklist_ref_from_string("ILS_ ").has_value());
    LS_CHECK(!checklist_ref_from_string("PreflightWeightAndBalance_  \n").has_value());
    LS_CHECK(!checklist_ref_from_string("UNKNOWN_CHECKLIST").has_value());

    // 4. FlightPhase state machine transitions
    FlightPhase phase = FlightPhase::ColdAndDark;
    LS_CHECK(!transition_phase(phase, FlightPhase::ShutdownAndSecure));
    LS_CHECK(phase == FlightPhase::ColdAndDark);
    LS_CHECK(!transition_phase(phase, FlightPhase::TakeoffRoll));
    LS_CHECK(transition_phase(phase, FlightPhase::EngineStart));
    LS_CHECK(transition_phase(phase, FlightPhase::PostStartCheck));
    LS_CHECK(transition_phase(phase, FlightPhase::TaxiToRunup));
    LS_CHECK(transition_phase(phase, FlightPhase::RunupDiagnostics));
    LS_CHECK(transition_phase(phase, FlightPhase::HoldShort));
    LS_CHECK(transition_phase(phase, FlightPhase::RunupDiagnostics));
    LS_CHECK(transition_phase(phase, FlightPhase::HoldShort));
    LS_CHECK(transition_phase(phase, FlightPhase::Lineup));
    LS_CHECK(transition_phase(phase, FlightPhase::TakeoffRoll));
    LS_CHECK(transition_phase(phase, FlightPhase::Climb));
    LS_CHECK(transition_phase(phase, FlightPhase::CruiseNavigation));
    LS_CHECK(transition_phase(phase, FlightPhase::ManualTakeover));
    LS_CHECK(transition_phase(phase, FlightPhase::CruiseNavigation));
    LS_CHECK(transition_phase(phase, FlightPhase::EngineOutGlide));
    LS_CHECK(transition_phase(phase, FlightPhase::RolloutAndExit));
    LS_CHECK(transition_phase(phase, FlightPhase::ShutdownAndSecure));
    LS_CHECK(!transition_phase(phase, FlightPhase::Climb));
    LS_CHECK(phase == FlightPhase::ShutdownAndSecure);
    LS_CHECK(transition_phase(phase, FlightPhase::ColdAndDark));

    // Additional legal runtime transitions (restart recovery, site switch, ground aborts, UA recovery)
    LS_CHECK(can_transition(FlightPhase::WaterDitching, FlightPhase::EFATOForcedLanding));
    LS_CHECK(can_transition(FlightPhase::WaterDitching, FlightPhase::EngineOutGlide));
    LS_CHECK(can_transition(FlightPhase::WaterDitching, FlightPhase::Climb));
    LS_CHECK(can_transition(FlightPhase::WaterDitching, FlightPhase::WeatherDiversion));
    LS_CHECK(can_transition(FlightPhase::EngineOutGlide, FlightPhase::Climb));
    LS_CHECK(can_transition(FlightPhase::EngineOutGlide, FlightPhase::WeatherDiversion));
    LS_CHECK(can_transition(FlightPhase::EFATOForcedLanding, FlightPhase::Climb));
    LS_CHECK(can_transition(FlightPhase::EFATOForcedLanding, FlightPhase::WeatherDiversion));
    LS_CHECK(can_transition(FlightPhase::PostStartCheck, FlightPhase::ShutdownAndSecure));
    LS_CHECK(can_transition(FlightPhase::ColdOilWarmup, FlightPhase::ShutdownAndSecure));
    LS_CHECK(can_transition(FlightPhase::RunupDiagnostics, FlightPhase::ShutdownAndSecure));
    LS_CHECK(can_transition(FlightPhase::PlugBurnoff, FlightPhase::ShutdownAndSecure));
    LS_CHECK(can_transition(FlightPhase::Lineup, FlightPhase::UnusualAttitudeRecovery));
    LS_CHECK(can_transition(FlightPhase::ColdOilWarmup, FlightPhase::UnusualAttitudeRecovery));

    // 5. MissionOutcome state machine (including DIVERTED_MAX_GO_AROUNDS -> IN_PROGRESS)
    MissionOutcome outcome = MissionOutcome::IN_PROGRESS;
    LS_CHECK(!is_terminal(outcome));
    LS_CHECK(transition_outcome(outcome, MissionOutcome::DIVERTED_MAX_GO_AROUNDS));
    LS_CHECK(!is_terminal(outcome));
    LS_CHECK(transition_outcome(outcome, MissionOutcome::IN_PROGRESS));
    LS_CHECK(outcome == MissionOutcome::IN_PROGRESS);
    LS_CHECK(transition_outcome(outcome, MissionOutcome::FLIGHT_COMPLETE));
    LS_CHECK(is_terminal(outcome));
    LS_CHECK(!transition_outcome(outcome, MissionOutcome::IN_PROGRESS));
    LS_CHECK(outcome == MissionOutcome::FLIGHT_COMPLETE);
    reset_outcome(outcome);
    LS_CHECK(outcome == MissionOutcome::IN_PROGRESS);
    LS_CHECK(transition_outcome(outcome, MissionOutcome::SHUTDOWN_COMPLETE));
    LS_CHECK(is_terminal(outcome));
    LS_CHECK(!transition_outcome(outcome, MissionOutcome::IN_PROGRESS));
    LS_CHECK(transition_outcome(outcome, MissionOutcome::FLIGHT_COMPLETE));
    LS_CHECK(outcome == MissionOutcome::FLIGHT_COMPLETE);

    // 6. Lossless LSWB Section 6 encoding for HoldingNavSource::VOR_DME & VorToFrom::OFF
    const auto& w = shared_world();
    InstrumentApproachProcedure proc = *w.procedures.get("KTVL_RNAV_18");
    proc.vor_to_from_final = VorToFrom::OFF;
    proc.missed_hold.nav_source = HoldingNavSource::VOR_DME;
    LswbFlightPlan fp{};
    fp.departure_icao = "KPAO";
    fp.destination_icao = "KTVL";
    const auto lswb = serialize_lswb(w, fp, "KPAO", 1u, &proc);
    BinaryReader wr(lswb.data(), lswb.size());
    wr.seek(32u + 6u * 8u);
    const std::uint32_t sec6_off = wr.read_u32();
    const std::uint32_t sec6_cnt = wr.read_u32();
    LS_CHECK_EQ(sec6_cnt, 1u);
    wr.seek(sec6_off);
    (void)wr.read_str16();         // id
    (void)wr.read_fixed_ascii(4u); // airport_icao
    (void)wr.read_str8();          // runway_end_id
    (void)wr.read_u8();            // approach_type
    (void)wr.read_str16();         // title
    (void)wr.read_f32();           // final_course_true_deg
    (void)wr.read_f32();           // final_course_mag_deg
    (void)wr.read_f32();           // glidepath_deg
    if (wr.read_u8() != 0u) (void)wr.read_f32();  // da
    if (wr.read_u8() != 0u) (void)wr.read_f32();  // mda
    (void)wr.read_f32();           // min_vis_sm
    (void)wr.read_str8();          // vor_ident
    if (wr.read_u8() != 0u) (void)wr.read_f32();  // vor_freq
    LS_CHECK_EQ(wr.read_u8(), static_cast<std::uint8_t>(VorToFrom::OFF));
    auto skip_fixes = [&]() {
        const std::uint16_t n = wr.read_u16();
        for (std::uint16_t i = 0; i < n; ++i) {
            (void)wr.read_str8();
            (void)wr.read_f64();
            (void)wr.read_f64();
            (void)wr.read_str8();
            (void)wr.read_f32();
            if (wr.read_u8() != 0u) (void)wr.read_f32();
        }
    };
    skip_fixes();
    skip_fixes();
    (void)wr.read_str8();  // missed_hold.fix_name
    (void)wr.read_f64();   // fix_lat
    (void)wr.read_f64();   // fix_lon
    (void)wr.read_f32();   // inbound_true
    (void)wr.read_f32();   // inbound_mag
    (void)wr.read_u8();    // turn_direction
    (void)wr.read_f32();   // leg_time_s
    if (wr.read_u8() != 0u) (void)wr.read_f32();  // leg_length_nm
    (void)wr.read_f32();   // min_alt_msl_ft
    LS_CHECK_EQ(wr.read_u8(), static_cast<std::uint8_t>(HoldingNavSource::VOR_DME));
}

int main() {
    return leftseat::test::run_all("test_chart_world");
}
