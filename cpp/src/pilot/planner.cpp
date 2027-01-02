#include "leftseat/pilot/planner.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <queue>
#include <set>

namespace leftseat::pilot {
namespace {

std::string upper_copy(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::size_t flat_2d(int i, int j, int nv) noexcept {
    return static_cast<std::size_t>(i) * static_cast<std::size_t>(nv) + static_cast<std::size_t>(j);
}

std::vector<double> dilate_3x3_max(const std::vector<double>& arr, int nu, int nv) {
    std::vector<double> out(arr.size(), 0.0);
    for (int i = 0; i < nu; ++i) {
        for (int j = 0; j < nv; ++j) {
            double mx = arr[flat_2d(i, j, nv)];
            for (int di = -1; di <= 1; ++di) {
                const int ii = std::clamp(i + di, 0, nu - 1);
                for (int dj = -1; dj <= 1; ++dj) {
                    const int jj = std::clamp(j + dj, 0, nv - 1);
                    mx = std::max(mx, arr[flat_2d(ii, jj, nv)]);
                }
            }
            out[flat_2d(i, j, nv)] = mx;
        }
    }
    return out;
}

double min_dist_to_advected_cell_m(
    double lat_deg, double lon_deg, const chart::FisbNexradCell& cell, double t_eta_s) noexcept {
    const double t_pos = std::max(0.0, t_eta_s);
    if (t_pos <= 0.0 || cell.drift_speed_kt <= 0.05) {
        return chart::distance_m(
            chart::LatLon{lat_deg, lon_deg},
            chart::LatLon{cell.center_lat_deg, cell.center_lon_deg});
    }
    // Continuous ENU point-to-segment distance across [0.78*t_eta, 1.22*t_eta] so fast-moving
    // squall lines (>40 kt) never slip between discrete sample timestamps.
    const auto q_en = chart::latlon_to_enu_m(
        chart::LatLon{lat_deg, lon_deg},
        chart::LatLonRef{chart::LatLon{cell.center_lat_deg, cell.center_lon_deg}});
    const auto u = chart::heading_to_unit_en(cell.drift_heading_true_deg);
    const double v_mps = cell.drift_speed_kt * chart::KT_TO_MPS;
    const double d0 = v_mps * (0.78 * t_pos);
    const double d1 = v_mps * (1.22 * t_pos);
    const double p0_e = d0 * u.east_m;
    const double p0_n = d0 * u.north_m;
    const double seg_e = (d1 - d0) * u.east_m;
    const double seg_n = (d1 - d0) * u.north_m;
    const double seg_len2 = seg_e * seg_e + seg_n * seg_n;
    double tau = 0.0;
    if (seg_len2 > 1e-6) {
        tau = std::clamp(((q_en.east_m - p0_e) * seg_e + (q_en.north_m - p0_n) * seg_n) / seg_len2, 0.0, 1.0);
    }
    const double near_e = p0_e + tau * seg_e;
    const double near_n = p0_n + tau * seg_n;
    return std::hypot(q_en.east_m - near_e, q_en.north_m - near_n);
}

}  // namespace

double compute_cold_temp_altitude_correction_ft(
    double airport_oat_c,
    double height_above_airport_ft,
    double airport_elevation_ft) noexcept {
    if (!std::isfinite(airport_oat_c) || !std::isfinite(height_above_airport_ft) ||
        !std::isfinite(airport_elevation_ft) || airport_oat_c > 0.0 ||
        height_above_airport_ft <= 0.0) {
        return 0.0;
    }
    const double t0_c = std::clamp(airport_oat_c, -60.0, 0.0);
    const double h_ft = std::clamp(height_above_airport_ft, 0.0, 30000.0);
    const double elev_ft = std::clamp(airport_elevation_ft, -1000.0, 20000.0);
    const double t_isa_ap_c = 15.0 - 0.0019812 * elev_ft;
    const double cold_deficit_c = t_isa_ap_c - t0_c;
    if (cold_deficit_c <= 0.0) {
        return 0.0;
    }
    const double denom = std::max(180.0, 273.15 + t0_c - 0.5 * 0.0019812 * h_ft);
    return std::max(0.0, h_ft * (cold_deficit_c / denom));
}

bool route_intersects_advecting_nexrad(
    const std::vector<chart::LatLon>& route_pts,
    double cruise_alt_ft,
    const std::vector<chart::FisbNexradCell>& nexrad_cells,
    double groundspeed_est_kt,
    double min_dbz,
    double clearance_pad_nm) noexcept {
    if (route_pts.size() < 2 || nexrad_cells.empty()) {
        return false;
    }
    const double gs_mps = std::max(28.0, groundspeed_est_kt * chart::KT_TO_MPS);
    double cum_dist_m = 0.0;
    for (std::size_t idx = 0; idx + 1 < route_pts.size(); ++idx) {
        const auto& a = route_pts[idx];
        const auto& b = route_pts[idx + 1];
        const double seg_m = chart::distance_m(a, b);
        const int n_s = std::max(6, static_cast<int>(seg_m / 2500.0) + 1);
        for (int s = 0; s < n_s; ++s) {
            const double frac = (n_s > 1) ? (static_cast<double>(s) / static_cast<double>(n_s - 1)) : 0.0;
            const double slat = a.lat_deg + frac * (b.lat_deg - a.lat_deg);
            const double slon = a.lon_deg + frac * (b.lon_deg - a.lon_deg);
            const double t_eta_s = (cum_dist_m + frac * seg_m) / gs_mps;
            for (const auto& cell : nexrad_cells) {
                if (cell.max_dbz < min_dbz && !cell.convective) {
                    continue;
                }
                if (cruise_alt_ft > cell.top_msl_ft + 1500.0) {
                    continue;
                }
                const double r_req_m =
                    (std::max(1.0, static_cast<double>(cell.radius_nm)) + clearance_pad_nm) *
                    chart::M_PER_NM;
                if (min_dist_to_advected_cell_m(slat, slon, cell, t_eta_s) < r_req_m) {
                    return true;
                }
            }
        }
        cum_dist_m += seg_m;
    }
    return false;
}

std::string choose_best_runway_for_wind(
    const chart::Airport& airport, double wind_from_true_deg) {
    if (airport.runways.empty()) {
        return "31";
    }
    std::string best_id = airport.runways.begin()->second.end_a.id;
    double best_hw = -1e9;
    for (const auto& [rwy_key, rwy] : airport.runways) {
        (void)rwy_key;
        for (const chart::RunwayThreshold* thr : {&rwy.end_a, &rwy.end_b}) {
            const double hw = std::cos(
                chart::heading_diff_deg(wind_from_true_deg, thr->heading_true_deg) * chart::DEG_TO_RAD);
            if (hw > best_hw) {
                best_hw = hw;
                best_id = thr->id;
            }
        }
    }
    return best_id;
}

chart::LatLon compute_pattern_entry_point(
    const chart::Airport& destination,
    const std::string& runway_end_id,
    std::optional<double> downwind_offset_m,
    double entry_along_m) {
    const auto ref = destination.get_runway_by_end(runway_end_id);
    double offset_m = 0.0;
    if (downwind_offset_m.has_value()) {
        offset_m = *downwind_offset_m;
    } else {
        const double s = (ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? 1.0 : -1.0;
        offset_m = s * 1150.0;
    }
    const auto en = ref.runway.enu_from_local(
        runway_end_id,
        chart::RunwayLocalCoord{entry_along_m, offset_m},
        chart::LatLonRef{chart::LatLon{destination.ref_lat_deg, destination.ref_lon_deg}});
    return destination.enu_to_latlon(en);
}

std::vector<RouteWaypoint> compute_pattern_entry_waypoints(
    const chart::Airport& destination,
    const std::string& runway_end_id,
    chart::LatLon approach_from,
    chart::PatternEntryMode pattern_entry_mode) {
    const auto ref = destination.get_runway_by_end(runway_end_id);
    const double s = (ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? 1.0 : -1.0;
    const double pat_alt = destination.elevation_ft + destination.pattern_altitude_agl_ft;
    const double mid_along_m = 0.5 * ref.runway.length_m();

    auto rwy_latlon = [&](double along_m, double cross_m) {
        const auto en = ref.runway.enu_from_local(
            runway_end_id,
            chart::RunwayLocalCoord{along_m, cross_m},
            chart::LatLonRef{chart::LatLon{destination.ref_lat_deg, destination.ref_lon_deg}});
        return destination.enu_to_latlon(en);
    };

    bool use_teardrop = false;
    switch (pattern_entry_mode) {
    case chart::PatternEntryMode::AUTO: {
        const auto [app_along_m, app_cross_m] = ref.runway.local_frame(chart::LocalFrameQuery{
            runway_end_id,
            approach_from,
            chart::LatLonRef{chart::LatLon{destination.ref_lat_deg, destination.ref_lon_deg}}});
        (void)app_along_m;
        const bool from_dead_side = (app_cross_m * s) < -600.0;
        use_teardrop = (!destination.frequencies.towered) && from_dead_side;
        break;
    }
    case chart::PatternEntryMode::OVERHEAD_TEARDROP:
        use_teardrop = true;
        break;
    case chart::PatternEntryMode::DIRECT:
    case chart::PatternEntryMode::ENTRY_45_DOWNWIND:
        use_teardrop = false;
        break;
    }

    const auto e45 = rwy_latlon(2050.0, s * 2850.0);
    const auto dw = rwy_latlon(1150.0, s * 1150.0);

    std::vector<RouteWaypoint> wps;
    if (use_teardrop) {
        const auto ovh = rwy_latlon(mid_along_m, 0.0);
        const double td_out_m = 1.75 * chart::M_PER_NM;
        const auto td = rwy_latlon(mid_along_m + 350.0, s * td_out_m);
        const auto td_turn = rwy_latlon(mid_along_m + 1850.0, s * (td_out_m + 450.0));
        wps.push_back(RouteWaypoint{
            "OVERHEAD_" + destination.icao, ovh.lat_deg, ovh.lon_deg, pat_alt + 500.0, 480.0, true, RouteWaypointKind::STANDARD});
        wps.push_back(RouteWaypoint{
            "TEARDROP_OUT_" + destination.icao, td.lat_deg, td.lon_deg, pat_alt + 200.0, 520.0, true, RouteWaypointKind::STANDARD});
        wps.push_back(RouteWaypoint{
            "TEARDROP_TURN_" + destination.icao, td_turn.lat_deg, td_turn.lon_deg, pat_alt, 550.0, true, RouteWaypointKind::STANDARD});
    }

    wps.push_back(RouteWaypoint{
        "ENTRY45_" + destination.icao, e45.lat_deg, e45.lon_deg, pat_alt, 550.0, true, RouteWaypointKind::STANDARD});
    wps.push_back(RouteWaypoint{
        "DOWNWIND_" + destination.icao + "_" + runway_end_id, dw.lat_deg, dw.lon_deg, pat_alt, 480.0, true, RouteWaypointKind::STANDARD});
    return wps;
}

std::vector<RouteWaypoint> plan_xc_route_3d(const RoutePlanRequest& req) {
    const double start_lat_deg = req.start.lat_deg;
    const double start_lon_deg = req.start.lon_deg;
    const double start_alt_msl_ft = req.start.alt_msl_ft;
    const double goal_lat_deg = req.goal.lat_deg;
    const double goal_lon_deg = req.goal.lon_deg;
    const double goal_alt_msl_ft = req.goal.alt_msl_ft;
    const chart::TerrainGrid* terrain = req.terrain;
    const chart::ObstacleCatalog* obstacles = req.obstacles;
    const chart::AirspaceCatalog* airspace = req.airspace;
    const bool avoid_class_b = req.airspace_filter.avoid_class_b;
    const bool avoid_class_c = req.airspace_filter.avoid_class_c;
    const double min_terrain_clearance_ft = req.min_terrain_clearance_ft;
    const double max_ceiling_ft = req.max_ceiling_ft;
    const double cell_size_m = req.cell_size_m;
    const double lateral_pad_m = req.lateral_pad_m;
    const double wind_east_mps = req.wind.east_mps;
    const double wind_north_mps = req.wind.north_mps;
    const auto& nexrad_cells = req.nexrad_cells;
    const double groundspeed_est_kt = req.groundspeed_est_kt;

    const chart::LatLon start_ll = req.start.latlon();
    const chart::LatLon goal_ll = req.goal.latlon();
    const double total_dist_m = chart::distance_m(start_ll, goal_ll);
    if (total_dist_m < 6000.0) {
        return {};
    }

    std::unordered_set<std::string> cleared_upper;
    for (const auto& c : req.airspace_filter.cleared_icaos) {
        cleared_upper.insert(upper_copy(c));
    }
    const chart::AirspaceAvoidanceFilter norm_filter{avoid_class_b, avoid_class_c, cleared_upper};

    const chart::ObstacleCatalog* obs_cat =
        obstacles ? obstacles : (terrain ? terrain->obstacle_catalog() : nullptr);
    const double pref_alt = std::clamp(req.preferred_cruise_alt_ft, 1500.0, max_ceiling_ft);
    const double gs_mps = std::max(28.0, groundspeed_est_kt * chart::KT_TO_MPS);

    // 1. Fast direct-corridor gate
    std::vector<const chart::AirspaceShelf*> direct_airspace_hits;
    if (airspace != nullptr) {
        direct_airspace_hits = airspace->segment_penetrations(
            chart::GeoSegment3D{
                chart::GeoPosition{start_lat_deg, start_lon_deg, pref_alt},
                chart::GeoPosition{goal_lat_deg, goal_lon_deg, pref_alt}},
            norm_filter,
            chart::AirspaceSampleOptions{
                std::max(20, static_cast<int>(total_dist_m / 2000.0)),
                chart::PaddingOptions{lateral_pad_m, 150.0}});
    }

    const double direct_max_terr_ft =
        terrain ? terrain->max_elevation_along_segment_ft(
                      chart::GeoSegment2D{start_ll, goal_ll},
                      std::max(24, static_cast<int>(total_dist_m / 2500.0)),
                      0.012,
                      obs_cat)
                : 0.0;

    const double wind_kt = std::hypot(wind_east_mps, wind_north_mps) * chart::MPS_TO_KT;
    const bool strong_mtn_wind = (terrain != nullptr) && (wind_kt >= 14.0) && (direct_max_terr_ft > 4500.0);
    double eff_min_clr_ft = min_terrain_clearance_ft;
    if (strong_mtn_wind) {
        eff_min_clr_ft = std::max(
            min_terrain_clearance_ft,
            std::min(2000.0, 1000.0 + 50.0 * (wind_kt - 12.0)));
    }
    const bool mountain_barrier =
        (direct_max_terr_ft > 6500.0) ||
        strong_mtn_wind ||
        (direct_max_terr_ft + eff_min_clr_ft > pref_alt);

    const bool storm_barrier =
        (!nexrad_cells.empty()) &&
        route_intersects_advecting_nexrad(
            {start_ll, goal_ll},
            pref_alt,
            nexrad_cells,
            groundspeed_est_kt,
            35.0,
            5.5);

    if (direct_airspace_hits.empty() && (!mountain_barrier) && (!storm_barrier)) {
        return {};
    }

    // 2. Construct corridor-aligned local ENU 2D grid + altitude shelves
    const double crs_true = chart::bearing_deg(chart::GeoSegment2D{start_ll, goal_ll});
    const auto u_dir = chart::heading_to_unit_en(crs_true);
    const double ue = u_dir.east_m;
    const double un = u_dir.north_m;
    const double re = un;
    const double rn = -ue;

    const double u_pad = std::min(14000.0, std::max(6000.0, 0.12 * total_dist_m));
    const double v_half = storm_barrier
                              ? std::max(38000.0, std::min(62000.0, 0.68 * total_dist_m))
                              : std::max(24000.0, std::min(46000.0, 0.48 * total_dist_m));
    const double u_min = -u_pad;
    const double u_max = total_dist_m + u_pad;
    const double v_min = -v_half;
    const double v_max = v_half;

    const double target_cell_m = mountain_barrier ? std::min(cell_size_m, 1800.0) : cell_size_m;
    const double eff_cell_m = std::max(
        target_cell_m, std::sqrt(((u_max - u_min) * (v_max - v_min)) / 2600.0));
    const int nu = std::max(9, static_cast<int>(std::llround((u_max - u_min) / eff_cell_m)) + 1);
    int nv = std::max(9, static_cast<int>(std::llround((v_max - v_min) / eff_cell_m)) + 1);
    if (nv % 2 == 0) {
        nv += 1;
    }

    std::vector<double> u_vals(static_cast<std::size_t>(nu));
    std::vector<double> v_vals(static_cast<std::size_t>(nv));
    for (int i = 0; i < nu; ++i) {
        u_vals[static_cast<std::size_t>(i)] = u_min + (u_max - u_min) * (static_cast<double>(i) / (nu - 1));
    }
    for (int j = 0; j < nv; ++j) {
        v_vals[static_cast<std::size_t>(j)] = v_min + (v_max - v_min) * (static_cast<double>(j) / (nv - 1));
    }
    const double du_m = u_vals[1] - u_vals[0];
    const double dv_m = v_vals[1] - v_vals[0];

    const auto [m_per_lat, m_per_lon] = chart::wgs84_deg_to_m_scales(start_lat_deg);
    const std::size_t grid_n = static_cast<std::size_t>(nu) * static_cast<std::size_t>(nv);
    std::vector<double> lat_grid(grid_n, 0.0);
    std::vector<double> lon_grid(grid_n, 0.0);
    std::vector<double> terr_grid(grid_n, 0.0);
    std::vector<double> lee_sink_grid(grid_n, 0.0);
    const bool use_lee = (terrain != nullptr) && (wind_kt >= 14.0);

    for (int i = 0; i < nu; ++i) {
        const double uu = u_vals[static_cast<std::size_t>(i)];
        for (int j = 0; j < nv; ++j) {
            const double vv = v_vals[static_cast<std::size_t>(j)];
            const double east_m = uu * ue + vv * re;
            const double north_m = uu * un + vv * rn;
            const double lat = start_lat_deg + north_m / m_per_lat;
            const double lon = start_lon_deg + east_m / m_per_lon;
            const std::size_t idx = flat_2d(i, j, nv);
            lat_grid[idx] = lat;
            lon_grid[idx] = lon;
            if (terrain != nullptr) {
                const chart::LatLon pt_ll{lat, lon};
                terr_grid[idx] = terrain->elevation_ft(pt_ll);
                if (use_lee) {
                    const auto [dz_de, dz_dn] = terrain->gradient_en(pt_ll, 1000.0);
                    const double w0_mps = wind_east_mps * dz_de + wind_north_mps * dz_dn;
                    lee_sink_grid[idx] = std::max(0.0, -w0_mps - 0.35);
                }
            }
        }
    }
    const std::vector<double> terr_dilated =
        (terrain != nullptr) ? dilate_3x3_max(terr_grid, nu, nv) : terr_grid;

    std::vector<double> storm_forb_top_ft(grid_n, -1e9);
    std::vector<double> storm_core_top_ft(grid_n, -1e9);
    std::vector<double> storm_pen_2d(grid_n, 0.0);
    if (storm_barrier) {
        for (int i = 0; i < nu; ++i) {
            const double uu = u_vals[static_cast<std::size_t>(i)];
            for (int j = 0; j < nv; ++j) {
                const double vv = v_vals[static_cast<std::size_t>(j)];
                const std::size_t gidx = flat_2d(i, j, nv);
                const double lat = lat_grid[gidx];
                const double lon = lon_grid[gidx];
                const double approx_leg_m = std::max(0.0, uu) + 0.55 * std::abs(vv);
                const double t_eta_s = approx_leg_m / gs_mps;
                const bool near_endpoints =
                    (chart::distance_m(chart::LatLon{lat, lon}, start_ll) < 5500.0) ||
                    (chart::distance_m(chart::LatLon{lat, lon}, goal_ll) < 5500.0);
                for (const auto& cell : nexrad_cells) {
                    if (cell.max_dbz < 34.0 && !cell.convective) {
                        continue;
                    }
                    const double r_core_m =
                        std::max(1500.0, cell.radius_nm * chart::M_PER_NM);
                    const double d_m = min_dist_to_advected_cell_m(lat, lon, cell, t_eta_s);
                    const double top_cap_ft = cell.top_msl_ft + 1500.0;
                    const double hard_r_m =
                        (cell.convective || cell.max_dbz >= 45.0)
                            ? (r_core_m + 3.0 * chart::M_PER_NM)
                            : ((cell.max_dbz >= 38.0) ? (r_core_m + 1.0 * chart::M_PER_NM) : 0.0);
                    const double core_r_m =
                        (cell.convective || cell.max_dbz >= 48.0) ? (r_core_m + 0.75 * chart::M_PER_NM) : 0.0;
                    if (!near_endpoints) {
                        if (hard_r_m > 0.0 && d_m < hard_r_m) {
                            storm_forb_top_ft[gidx] = std::max(storm_forb_top_ft[gidx], top_cap_ft);
                        }
                        if (core_r_m > 0.0 && d_m < core_r_m) {
                            storm_core_top_ft[gidx] = std::max(storm_core_top_ft[gidx], top_cap_ft);
                        }
                    }
                    const double soft_r_m = r_core_m + 6.5 * chart::M_PER_NM;
                    if (d_m < soft_r_m) {
                        const double f_pen = (soft_r_m - d_m) / soft_r_m;
                        const double w_pen =
                            (cell.convective || cell.max_dbz >= 45.0) ? 32000.0 : 12000.0;
                        storm_pen_2d[gidx] += (f_pen * f_pen) * w_pen;
                    }
                }
            }
        }
    }

    // Build candidate altitude shelves
    std::set<double> alt_candidates;
    alt_candidates.insert(std::round(pref_alt / 10.0) * 10.0);
    if (avoid_class_b || avoid_class_c || !direct_airspace_hits.empty()) {
        for (double shelf_alt : {1800.0, 2200.0, 2800.0, 3500.0, 4500.0, 5500.0}) {
            if (shelf_alt <= max_ceiling_ft) {
                alt_candidates.insert(shelf_alt);
            }
        }
    }
    if (mountain_barrier || std::max(start_alt_msl_ft, goal_alt_msl_ft) > 4000.0) {
        for (double mtn_alt : {7500.0, 8500.0, 9500.0, 10500.0, 11500.0}) {
            if (mtn_alt <= max_ceiling_ft) {
                alt_candidates.insert(mtn_alt);
            }
        }
    }
    alt_candidates.insert(std::min(max_ceiling_ft, std::max(1500.0, std::round(start_alt_msl_ft / 500.0) * 500.0)));
    alt_candidates.insert(std::min(max_ceiling_ft, std::max(1500.0, std::round(goal_alt_msl_ft / 500.0) * 500.0)));

    std::vector<double> alts_ft(alt_candidates.begin(), alt_candidates.end());
    if (alts_ft.size() > 7) {
        std::set<std::size_t> keep_idx;
        keep_idx.insert(0);
        keep_idx.insert(alts_ft.size() - 1);
        std::size_t closest_k = 0;
        double closest_diff = std::abs(alts_ft[0] - pref_alt);
        for (std::size_t k = 1; k < alts_ft.size(); ++k) {
            const double d = std::abs(alts_ft[k] - pref_alt);
            if (d < closest_diff) {
                closest_diff = d;
                closest_k = k;
            }
        }
        keep_idx.insert(closest_k);
        for (int i = 0; i < 7; ++i) {
            keep_idx.insert(static_cast<std::size_t>(
                std::llround(static_cast<double>(i) * static_cast<double>(alts_ft.size() - 1) / 6.0)));
        }
        std::vector<double> trimmed;
        for (std::size_t k : keep_idx) {
            trimmed.push_back(alts_ft[k]);
        }
        alts_ft = std::move(trimmed);
    }
    const int nk = static_cast<int>(alts_ft.size());

    // Forbidden mask (nk * nu * nv)
    const std::size_t total_nodes =
        static_cast<std::size_t>(nk) * static_cast<std::size_t>(nu) * static_cast<std::size_t>(nv);
    std::vector<uint8_t> forb(total_nodes, 0u);
    auto forb_idx = [&](int k, int i, int j) -> std::size_t {
        return (static_cast<std::size_t>(k) * static_cast<std::size_t>(nu) +
                static_cast<std::size_t>(i)) *
                   static_cast<std::size_t>(nv) +
               static_cast<std::size_t>(j);
    };

    std::vector<const chart::AirspaceShelf*> active_shelves;
    if (airspace != nullptr) {
        for (const auto& shelf : airspace->shelves()) {
            if (chart::AirspaceCatalog::is_shelf_forbidden(shelf, norm_filter)) {
                active_shelves.push_back(&shelf);
            }
        }
    }

    std::vector<uint8_t> base_forb(total_nodes, 0u);
    for (int k = 0; k < nk; ++k) {
        const double alt_k = alts_ft[static_cast<std::size_t>(k)];
        const double eff_clr = (alt_k <= 8000.0)
                                   ? eff_min_clr_ft
                                   : std::min(eff_min_clr_ft, std::max(800.0, eff_min_clr_ft - 350.0));
        for (int i = 0; i < nu; ++i) {
            for (int j = 0; j < nv; ++j) {
                const std::size_t gidx = flat_2d(i, j, nv);
                bool blocked = (terr_grid[gidx] + eff_clr) > alt_k;
                if (!blocked && !active_shelves.empty()) {
                    const double lat = lat_grid[gidx];
                    const double lon = lon_grid[gidx];
                    for (const auto* shelf : active_shelves) {
                        if (shelf->contains_3d(
                                chart::GeoPosition{lat, lon, alt_k},
                                chart::PaddingOptions{lateral_pad_m, 150.0})) {
                            blocked = true;
                            break;
                        }
                    }
                }
                base_forb[forb_idx(k, i, j)] = blocked ? 1u : 0u;
            }
        }
    }

    auto populate_forb_mask = [&](const std::vector<double>& wx_top_ft) {
        for (int k = 0; k < nk; ++k) {
            const double alt_k = alts_ft[static_cast<std::size_t>(k)];
            for (int i = 0; i < nu; ++i) {
                for (int j = 0; j < nv; ++j) {
                    const std::size_t gidx = flat_2d(i, j, nv);
                    const std::size_t fidx = forb_idx(k, i, j);
                    forb[fidx] = (base_forb[fidx] != 0u || alt_k <= wx_top_ft[gidx]) ? 1u : 0u;
                }
            }
        }
    };
    populate_forb_mask(storm_forb_top_ft);

    auto argmin_abs = [](const std::vector<double>& vals, double target) {
        int best = 0;
        double best_d = std::abs(vals[0] - target);
        for (int i = 1; i < static_cast<int>(vals.size()); ++i) {
            const double d = std::abs(vals[static_cast<std::size_t>(i)] - target);
            if (d < best_d) {
                best_d = d;
                best = i;
            }
        }
        return best;
    };

    const int si = argmin_abs(u_vals, 0.0);
    const int sj = argmin_abs(v_vals, 0.0);
    const int gi = argmin_abs(u_vals, total_dist_m);
    const int gj = sj;

    int sk = 0;
    double sk_cost = 1e18;
    int gk = 0;
    double gk_cost = 1e18;
    const double goal_pref = std::max(goal_alt_msl_ft, pref_alt);
    for (int k = 0; k < nk; ++k) {
        const double ak = alts_ft[static_cast<std::size_t>(k)];
        const double cs = (forb[forb_idx(k, si, sj)] ? 1e6 : 0.0) + std::abs(ak - pref_alt);
        if (cs < sk_cost) {
            sk_cost = cs;
            sk = k;
        }
        const double cg = (forb[forb_idx(k, gi, gj)] ? 1e6 : 0.0) + std::abs(ak - goal_pref);
        if (cg < gk_cost) {
            gk_cost = cg;
            gk = k;
        }
    }
    forb[forb_idx(sk, si, sj)] = 0u;
    forb[forb_idx(gk, gi, gj)] = 0u;

    // 3. 3D A* over (k, i, j)
    struct DirStep {
        int di;
        int dj;
        double dist_m;
    };
    const double diag_m = std::hypot(du_m, dv_m);
    const DirStep horiz_dirs[8] = {
        {-1, 0, du_m},
        {1, 0, du_m},
        {0, -1, dv_m},
        {0, 1, dv_m},
        {-1, -1, diag_m},
        {-1, 1, diag_m},
        {1, -1, diag_m},
        {1, 1, diag_m},
    };
    const double goal_u = u_vals[static_cast<std::size_t>(gi)];
    const double goal_v = v_vals[static_cast<std::size_t>(gj)];

    constexpr double INF = std::numeric_limits<double>::infinity();
    std::vector<double> g_score(total_nodes, INF);
    std::vector<int> came_from(total_nodes, -1);

    struct QueueEntry {
        double f;
        double g;
        int k;
        int i;
        int j;
        bool operator>(const QueueEntry& o) const noexcept { return f > o.f; }
    };
    bool used_relaxed_storm_pad = false;
    auto run_astar = [&]() -> int {
        std::fill(g_score.begin(), g_score.end(), INF);
        std::fill(came_from.begin(), came_from.end(), -1);
        std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> heap;
        const std::size_t start_flat = forb_idx(sk, si, sj);
        g_score[start_flat] = 0.0;
        heap.push(QueueEntry{
            std::hypot(goal_u - u_vals[static_cast<std::size_t>(si)], goal_v - v_vals[static_cast<std::size_t>(sj)]),
            0.0,
            sk,
            si,
            sj});

        while (!heap.empty()) {
            const QueueEntry cur = heap.top();
            heap.pop();
            const std::size_t cur_flat = forb_idx(cur.k, cur.i, cur.j);
            if (cur.g > g_score[cur_flat] + 1e-6) {
                continue;
            }
            if (cur.i == gi && cur.j == gj) {
                return static_cast<int>(cur_flat);
            }

            const double cur_alt = alts_ft[static_cast<std::size_t>(cur.k)];
            int k_choices[3] = {cur.k, -1, -1};
            int k_cnt = 1;
            if (cur.k > 0) {
                k_choices[k_cnt++] = cur.k - 1;
            }
            if (cur.k + 1 < nk) {
                k_choices[k_cnt++] = cur.k + 1;
            }

            for (const DirStep& d : horiz_dirs) {
                const int ni = cur.i + d.di;
                const int nj = cur.j + d.dj;
                if (ni < 0 || ni >= nu || nj < 0 || nj >= nv) {
                    continue;
                }
                const std::size_t gidx = flat_2d(ni, nj, nv);
                const double z_dil = terr_dilated[gidx];
                const double z_cell = terr_grid[gidx];
                for (int kc = 0; kc < k_cnt; ++kc) {
                    const int nk_idx = k_choices[kc];
                    const std::size_t nxt_flat = forb_idx(nk_idx, ni, nj);
                    if (forb[nxt_flat] != 0u) {
                        continue;
                    }
                    const double nxt_alt = alts_ft[static_cast<std::size_t>(nk_idx)];
                    const double dh_ft = std::abs(nxt_alt - cur_alt);
                    if (nxt_alt > cur_alt && dh_ft > std::max(1200.0, d.dist_m * 0.42)) {
                        continue;
                    }
                    double ridge_pen = 0.0;
                    if (mountain_barrier) {
                        ridge_pen =
                            std::max(0.0, z_cell - 7100.0) * 8.0 +
                            std::max(0.0, z_dil - 8100.0) * 1.5;
                    }
                    const double clr_margin = nxt_alt - z_cell;
                    if (clr_margin < eff_min_clr_ft + 400.0) {
                        ridge_pen += (eff_min_clr_ft + 400.0 - clr_margin) * 2.0;
                    }
                    if (use_lee) {
                        const double lee_mps = lee_sink_grid[gidx];
                        if (lee_mps > 0.0) {
                            const double agl_decay = std::exp(-std::max(0.0, clr_margin) / 2600.0);
                            ridge_pen += lee_mps * 4200.0 * agl_decay;
                        }
                    }
                    const double ceil_pen = std::max(0.0, nxt_alt - pref_alt) * (strong_mtn_wind ? 1.2 : 4.0);
                    const double alt_chg_pen = dh_ft * 1.8;
                    const double wx_pen = (nxt_alt <= storm_forb_top_ft[gidx] + 2500.0 || storm_pen_2d[gidx] > 0.0)
                                              ? storm_pen_2d[gidx]
                                              : 0.0;
                    const double step_cost =
                        d.dist_m + alt_chg_pen + ceil_pen + ridge_pen + wx_pen;

                    const double ng = cur.g + step_cost;
                    if (ng < g_score[nxt_flat]) {
                        g_score[nxt_flat] = ng;
                        came_from[nxt_flat] = static_cast<int>(cur_flat);
                        const double h_val = std::hypot(
                            goal_u - u_vals[static_cast<std::size_t>(ni)],
                            goal_v - v_vals[static_cast<std::size_t>(nj)]);
                        heap.push(QueueEntry{ng + h_val, ng, nk_idx, ni, nj});
                    }
                }
            }
        }
        return -1;
    };

    int best_goal_flat = run_astar();
    if (best_goal_flat < 0 && storm_barrier) {
        // In constrained multi-cell / Class B / terrain corridors where +3.0 nm comfort padding
        // closes every cell, retry keeping hard terrain + hard Class B/restricted airspace +
        // hard severe hail core (r_core + 0.75 nm) plus steep storm_pen_2d repulsion.
        used_relaxed_storm_pad = true;
        populate_forb_mask(storm_core_top_ft);
        forb[forb_idx(sk, si, sj)] = 0u;
        forb[forb_idx(gk, gi, gj)] = 0u;
        best_goal_flat = run_astar();
    }

    if (best_goal_flat < 0) {
        return {};
    }

    struct RawPt {
        double lat;
        double lon;
        double alt_ft;
    };
    std::vector<int> rev_nodes;
    for (int cur = best_goal_flat; cur >= 0; cur = came_from[static_cast<std::size_t>(cur)]) {
        rev_nodes.push_back(cur);
    }
    if (rev_nodes.size() <= 2) {
        return {};
    }

    std::vector<RawPt> raw_pts;
    raw_pts.reserve(rev_nodes.size());
    double raw_peak_terr_ft = 0.0;
    for (auto it = rev_nodes.rbegin(); it != rev_nodes.rend(); ++it) {
        const int flat = *it;
        const int k = flat / (nu * nv);
        const int rem = flat % (nu * nv);
        const int i = rem / nv;
        const int j = rem % nv;
        const std::size_t gidx = flat_2d(i, j, nv);
        raw_pts.push_back(RawPt{
            lat_grid[gidx],
            lon_grid[gidx],
            alts_ft[static_cast<std::size_t>(k)]});
        if (mountain_barrier) {
            raw_peak_terr_ft = std::max(raw_peak_terr_ft, terr_grid[gidx]);
        }
    }
    raw_pts.front().lat = start_lat_deg;
    raw_pts.front().lon = start_lon_deg;
    raw_pts.back().lat = goal_lat_deg;
    raw_pts.back().lon = goal_lon_deg;

    // 4. 3D Line-of-Sight String-Pulling
    auto seg_clear = [&](const RawPt& a, const RawPt& b, double cum_dist_to_a_m) -> bool {
        const chart::LatLon a_ll{a.lat, a.lon};
        const chart::LatLon b_ll{b.lat, b.lon};
        const double d_ab = chart::distance_m(a_ll, b_ll);
        const int n_samp = std::max(14, static_cast<int>(d_ab / 1000.0));
        if (airspace != nullptr) {
            const auto hits = airspace->segment_penetrations(
                chart::GeoSegment3D{
                    chart::GeoPosition{a.lat, a.lon, a.alt_ft},
                    chart::GeoPosition{b.lat, b.lon, b.alt_ft}},
                norm_filter,
                chart::AirspaceSampleOptions{
                    n_samp, chart::PaddingOptions{lateral_pad_m * 0.9, 120.0}});
            if (!hits.empty()) {
                return false;
            }
        }
        if (terrain != nullptr) {
            const double seg_corridor = mountain_barrier ? 0.004 : 0.010;
            const double seg_max_z = terrain->max_elevation_along_segment_ft(
                chart::GeoSegment2D{a_ll, b_ll}, n_samp, seg_corridor, obs_cat);
            const double min_seg_alt = std::min(a.alt_ft, b.alt_ft);
            const double eff_clr = (min_seg_alt <= 8000.0)
                                       ? eff_min_clr_ft
                                       : std::min(eff_min_clr_ft, std::max(800.0, eff_min_clr_ft - 350.0));
            if (seg_max_z + eff_clr > min_seg_alt) {
                return false;
            }
            if (use_lee) {
                const int ns = std::max(10, n_samp);
                for (int s = 0; s < ns; ++s) {
                    const double t = static_cast<double>(s) / static_cast<double>(ns - 1);
                    const double slat = a.lat + t * (b.lat - a.lat);
                    const double slon = a.lon + t * (b.lon - a.lon);
                    const double salt = a.alt_ft + t * (b.alt_ft - a.alt_ft);
                    const chart::LatLon s_ll{slat, slon};
                    const double sterr = terrain->elevation_ft(s_ll);
                    const auto [sde, sdn] = terrain->gradient_en(s_ll, 1000.0);
                    const double sw0 = wind_east_mps * sde + wind_north_mps * sdn;
                    const double sagl = std::max(0.0, salt - sterr);
                    if (sw0 < -1.8 && sagl < 2200.0) {
                        return false;
                    }
                }
            }
            if (mountain_barrier && seg_max_z > std::max(raw_peak_terr_ft + 200.0, 7700.0)) {
                return false;
            }
        }
        if (storm_barrier) {
            const int ns_wx = std::max(10, n_samp);
            for (int s = 0; s < ns_wx; ++s) {
                const double t = static_cast<double>(s) / static_cast<double>(ns_wx - 1);
                const double slat = a.lat + t * (b.lat - a.lat);
                const double slon = a.lon + t * (b.lon - a.lon);
                const double salt = a.alt_ft + t * (b.alt_ft - a.alt_ft);
                const chart::LatLon s_ll{slat, slon};
                const double d_from_start = chart::distance_m(start_ll, s_ll);
                const double d_to_goal = chart::distance_m(s_ll, goal_ll);
                if (d_from_start < 4500.0 || d_to_goal < 4500.0) {
                    continue;
                }
                const double t_eta_s = (cum_dist_to_a_m + t * d_ab) / gs_mps;
                for (const auto& cell : nexrad_cells) {
                    if (cell.max_dbz < 38.0 && !cell.convective) {
                        continue;
                    }
                    if (salt > cell.top_msl_ft + 1500.0) {
                        continue;
                    }
                    const double r_core_m =
                        std::max(1500.0, cell.radius_nm * chart::M_PER_NM);
                    const double pad_nm =
                        used_relaxed_storm_pad
                            ? ((cell.convective || cell.max_dbz >= 48.0) ? 0.75 : 0.0)
                            : ((cell.convective || cell.max_dbz >= 45.0) ? 3.0 : 1.0);
                    if (pad_nm > 0.0 &&
                        min_dist_to_advected_cell_m(slat, slon, cell, t_eta_s) <
                            (r_core_m + pad_nm * chart::M_PER_NM)) {
                        return false;
                    }
                }
            }
        }
        return true;
    };

    std::vector<RawPt> pulled;
    pulled.push_back(raw_pts.front());
    double cum_pulled_m = 0.0;
    std::size_t idx = 0;
    while (idx < raw_pts.size() - 1) {
        std::size_t far = raw_pts.size() - 1;
        while (far > idx + 1) {
            if (std::abs(raw_pts[far].alt_ft - raw_pts[idx].alt_ft) <= 1.0 &&
                seg_clear(raw_pts[idx], raw_pts[far], cum_pulled_m)) {
                break;
            }
            --far;
        }
        cum_pulled_m += chart::distance_m(
            chart::LatLon{raw_pts[idx].lat, raw_pts[idx].lon},
            chart::LatLon{raw_pts[far].lat, raw_pts[far].lon});
        pulled.push_back(raw_pts[far]);
        idx = far;
    }

    std::vector<RouteWaypoint> out_wps;
    double prev_lat = pulled.front().lat;
    double prev_lon = pulled.front().lon;
    double prev_alt = pulled.front().alt_ft;
    for (std::size_t k_wp = 1; k_wp + 1 < pulled.size(); ++k_wp) {
        const double wlat = pulled[k_wp].lat;
        const double wlon = pulled[k_wp].lon;
        const double walt = pulled[k_wp].alt_ft;
        const double d_prev = chart::distance_m(
            chart::LatLon{prev_lat, prev_lon}, chart::LatLon{wlat, wlon});
        const double d_goal = chart::distance_m(chart::LatLon{wlat, wlon}, goal_ll);
        const bool alt_changed = std::abs(walt - prev_alt) > 150.0;
        if ((d_prev < 4000.0 && !alt_changed) || d_goal < 3500.0) {
            continue;
        }
        const bool is_shelf = (walt < pref_alt - 250.0) || alt_changed;
        const RouteWaypointKind wp_kind =
            (!direct_airspace_hits.empty())
                ? RouteWaypointKind::ASTAR_HOP
                : (mountain_barrier ? RouteWaypointKind::TERRAIN_PASS
                                    : RouteWaypointKind::WEATHER_AVOID);
        const std::string label =
            (wp_kind == RouteWaypointKind::ASTAR_HOP)
                ? ("ASTAR_" + std::to_string(k_wp))
                : ((wp_kind == RouteWaypointKind::TERRAIN_PASS)
                       ? ("PASS_" + std::to_string(k_wp))
                       : ("WX_AVOID_" + std::to_string(k_wp)));
        out_wps.push_back(RouteWaypoint{label, wlat, wlon, walt, 950.0, is_shelf, wp_kind});
        prev_lat = wlat;
        prev_lon = wlon;
        prev_alt = walt;
    }

    if (out_wps.empty() && !direct_airspace_hits.empty() && pulled.front().alt_ft < pref_alt - 250.0) {
        out_wps.push_back(RouteWaypoint{
            "SHELF_MID",
            0.5 * (start_lat_deg + goal_lat_deg),
            0.5 * (start_lon_deg + goal_lon_deg),
            pulled.front().alt_ft,
            950.0,
            true,
            RouteWaypointKind::ASTAR_HOP});
    }
    return out_wps;
}

FlightPlan build_flight_plan(const FlightPlanRequest& req) {
    if (req.departure == nullptr) {
        return FlightPlan{};
    }
    const chart::Airport& departure = *req.departure;
    const chart::Airport& dest = (req.destination != nullptr) ? *req.destination : departure;
    const bool is_xc = upper_copy(dest.icao) != upper_copy(departure.icao);

    const std::string dep_rwy =
        req.departure_runway_id.has_value()
            ? *req.departure_runway_id
            : choose_best_runway_for_wind(departure, req.wind_from_true_deg);
    const std::string dst_rwy =
        req.destination_runway_id.has_value()
            ? *req.destination_runway_id
            : (is_xc ? choose_best_runway_for_wind(dest, req.wind_from_true_deg) : dep_rwy);

    if (!is_xc) {
        const double pat_alt = departure.elevation_ft + departure.pattern_altitude_agl_ft;
        const auto entry_pt = compute_pattern_entry_point(departure, dst_rwy);
        return FlightPlan{
            departure,
            departure,
            dep_rwy,
            dst_rwy,
            req.departure_parking_id,
            req.destination_parking_id,
            false,
            pat_alt,
            req.cruise_ias_kt,
            departure.elevation_ft,
            {},
            entry_pt.lat_deg,
            entry_pt.lon_deg,
            0.0};
    }

    const auto dst_ref = dest.get_runway_by_end(dst_rwy);
    const double pat_side = (dst_ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? 1.0 : -1.0;
    const double dest_pat_alt = dest.elevation_ft + dest.pattern_altitude_agl_ft;

    const bool use_advanced_entry =
        (req.pattern_entry_mode == chart::PatternEntryMode::ENTRY_45_DOWNWIND ||
         req.pattern_entry_mode == chart::PatternEntryMode::OVERHEAD_TEARDROP ||
         dst_ref.thr.traffic_pattern == chart::LateralDirection::RIGHT);

    std::vector<RouteWaypoint> entry_wps;
    double lead_lat = 0.0;
    double lead_lon = 0.0;
    double entry_lat = 0.0;
    double entry_lon = 0.0;
    if (use_advanced_entry) {
        entry_wps = compute_pattern_entry_waypoints(
            dest,
            dst_rwy,
            chart::LatLon{departure.ref_lat_deg, departure.ref_lon_deg},
            req.pattern_entry_mode);
        lead_lat = entry_wps.front().lat_deg;
        lead_lon = entry_wps.front().lon_deg;
        entry_lat = entry_wps.back().lat_deg;
        entry_lon = entry_wps.back().lon_deg;
    } else {
        const auto entry_pt = compute_pattern_entry_point(
            dest, dst_rwy, pat_side * 1150.0, 1250.0);
        entry_lat = entry_pt.lat_deg;
        entry_lon = entry_pt.lon_deg;
        const auto lead_en = dst_ref.runway.enu_from_local(
            dst_rwy,
            chart::RunwayLocalCoord{2800.0, pat_side * 1150.0},
            chart::LatLonRef{chart::LatLon{dest.ref_lat_deg, dest.ref_lon_deg}});
        const auto lead_ll = dest.enu_to_latlon(lead_en);
        lead_lat = lead_ll.lat_deg;
        lead_lon = lead_ll.lon_deg;
        entry_wps.push_back(RouteWaypoint{
            "ENTRY45_" + dest.icao, lead_lat, lead_lon, dest_pat_alt, 550.0, false, RouteWaypointKind::STANDARD});
        entry_wps.push_back(RouteWaypoint{
            "DOWNWIND_" + dest.icao + "_" + dst_rwy, entry_lat, entry_lon, dest_pat_alt, 450.0, false, RouteWaypointKind::STANDARD});
    }

    const chart::TerrainGrid* terrain = req.terrain;
    const chart::ObstacleCatalog* obs_cat =
        req.obstacles ? req.obstacles : (terrain ? terrain->obstacle_catalog() : nullptr);
    double max_terr = std::max(departure.elevation_ft, dest.elevation_ft);
    const chart::LatLon dep_ref_ll{departure.ref_lat_deg, departure.ref_lon_deg};
    const chart::LatLon lead_ll{lead_lat, lead_lon};
    if (terrain != nullptr) {
        max_terr = std::max(
            max_terr,
            terrain->max_elevation_along_segment_ft(
                chart::GeoSegment2D{dep_ref_ll, lead_ll}, 50, 0.025, obs_cat));
    } else if (obs_cat != nullptr && !obs_cat->empty()) {
        for (const auto& [obs, gap] : obs_cat->obstacles_along_segment(
                 chart::GeoSegment2D{dep_ref_ll, lead_ll}, 1800.0)) {
            (void)gap;
            if (obs->top_msl_ft() > max_terr) {
                max_terr = obs->top_msl_ft();
            }
        }
    }

    const auto dep_ref = departure.get_runway_by_end(dep_rwy);
    const auto u_dep = chart::heading_to_unit_en(dep_ref.thr.heading_true_deg);
    const auto dep_wp_ll = chart::enu_to_latlon(
        chart::EnuCoord{2000.0 * u_dep.east_m, 2000.0 * u_dep.north_m},
        chart::LatLonRef{chart::LatLon{dep_ref.thr.lat_deg, dep_ref.thr.lon_deg}});

    const double wind_spd_kt = std::hypot(req.wind.east_mps, req.wind.north_mps) * chart::MPS_TO_KT;
    const double wind_clr_bonus_ft =
        (max_terr > 3000.0) ? std::clamp((wind_spd_kt - 14.0) * 65.0, 0.0, 1000.0) : 0.0;
    const double eff_min_clearance_ft = req.min_terrain_clearance_ft + wind_clr_bonus_ft;

    double pref_alt = 3500.0;
    if (req.cruise_alt_msl_ft.has_value()) {
        pref_alt = *req.cruise_alt_msl_ft;
    } else {
        const double min_safe_alt = std::max({
            departure.elevation_ft + 1500.0,
            dest_pat_alt + 1000.0,
            max_terr + eff_min_clearance_ft,
        });
        const double crs_true = chart::bearing_deg(
            chart::GeoSegment2D{dep_ref_ll, chart::LatLon{dest.ref_lat_deg, dest.ref_lon_deg}});
        const double crs_mag = chart::wrap_360(crs_true - departure.mag_variation_deg);
        const bool eastbound = (crs_mag >= 0.0 && crs_mag < 180.0);
        int base_k = static_cast<int>(std::ceil((min_safe_alt - 500.0) / 1000.0));
        if ((eastbound && (base_k % 2 == 0)) || ((!eastbound) && (base_k % 2 == 1))) {
            ++base_k;
        }
        pref_alt = std::clamp(base_k * 1000.0 + 500.0, 3500.0, 11500.0);
    }

    std::vector<RouteWaypoint> astar_wps;
    if (req.airspace != nullptr || !req.nexrad_cells.empty() ||
        (terrain != nullptr && (max_terr > 6500.0 || (wind_spd_kt >= 14.0 && max_terr > 4500.0)))) {
        astar_wps = plan_xc_route_3d(RoutePlanRequest{
            chart::GeoPosition{dep_wp_ll.lat_deg, dep_wp_ll.lon_deg, departure.elevation_ft + 1000.0},
            chart::GeoPosition{lead_lat, lead_lon, dest_pat_alt},
            pref_alt,
            terrain,
            obs_cat,
            req.airspace,
            req.airspace_filter,
            (wind_clr_bonus_ft > 0.0) ? std::min(eff_min_clearance_ft, 2000.0)
                                      : std::min(req.min_terrain_clearance_ft, 1000.0),
            11500.0,
            2500.0,
            650.0,
            req.wind,
            req.nexrad_cells,
            req.groundspeed_est_kt});
    }

    double chosen_alt = pref_alt;
    if (!astar_wps.empty() && terrain != nullptr) {
        std::vector<chart::LatLon> leg_pts;
        leg_pts.push_back(dep_wp_ll);
        for (const auto& w : astar_wps) {
            leg_pts.push_back(chart::LatLon{w.lat_deg, w.lon_deg});
        }
        leg_pts.push_back(lead_ll);
        bool is_mtn_pass = false;
        for (const auto& w : astar_wps) {
            if (w.kind == RouteWaypointKind::TERRAIN_PASS) {
                is_mtn_pass = true;
                break;
            }
        }
        const double pass_corridor = is_mtn_pass ? 0.004 : 0.012;
        double route_max_terr = std::max(departure.elevation_ft, dest.elevation_ft);
        for (std::size_t i = 0; i + 1 < leg_pts.size(); ++i) {
            route_max_terr = std::max(
                route_max_terr,
                terrain->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{leg_pts[i], leg_pts[i + 1]},
                    28,
                    pass_corridor,
                    obs_cat));
        }
        max_terr = route_max_terr;
        chosen_alt = req.cruise_alt_msl_ft.has_value()
                         ? std::max(pref_alt, max_terr + 900.0)
                         : std::max(pref_alt, std::min(11500.0, max_terr + req.min_terrain_clearance_ft));
    } else if (req.cruise_alt_msl_ft.has_value()) {
        chosen_alt = std::max(*req.cruise_alt_msl_ft, max_terr + 900.0);
    }

    const bool dep_wp_is_shelf = !astar_wps.empty() && astar_wps.front().is_shelf_step;
    const double dep_wp_alt = dep_wp_is_shelf ? astar_wps.front().target_alt_msl_ft : chosen_alt;

    const double alt_to_lose_ft = std::max(0.0, chosen_alt - dest_pat_alt);
    const double nominal_tod_m = (alt_to_lose_ft * chart::M_PER_FT) / std::tan(2.8 * chart::DEG_TO_RAD) + 2200.0;
    const double min_phys_tod_m = (alt_to_lose_ft * chart::M_PER_FT) / std::tan(4.8 * chart::DEG_TO_RAD) + 1600.0;
    const double total_dist_m = chart::distance_m(dep_ref_ll, chart::LatLon{entry_lat, entry_lon});
    const double tod_cap_m = std::max({4500.0, total_dist_m * 0.42, std::min(total_dist_m * 0.78, min_phys_tod_m)});
    const double tod_dist_m = std::min(nominal_tod_m, tod_cap_m);

    std::vector<RouteWaypoint> waypoints;
    waypoints.reserve(1 + astar_wps.size() + entry_wps.size());
    waypoints.push_back(RouteWaypoint{
        "DEP_" + departure.icao,
        dep_wp_ll.lat_deg,
        dep_wp_ll.lon_deg,
        dep_wp_alt,
        600.0,
        dep_wp_is_shelf,
        RouteWaypointKind::STANDARD});
    waypoints.insert(waypoints.end(), astar_wps.begin(), astar_wps.end());
    waypoints.insert(waypoints.end(), entry_wps.begin(), entry_wps.end());

    return FlightPlan{
        departure,
        dest,
        dep_rwy,
        dst_rwy,
        req.departure_parking_id,
        req.destination_parking_id,
        true,
        chosen_alt,
        req.cruise_ias_kt,
        max_terr,
        std::move(waypoints),
        entry_lat,
        entry_lon,
        tod_dist_m};
}

bool is_metar_imc(const std::optional<FisbMetar>& metar) noexcept {
    if (!metar.has_value()) {
        return false;
    }
    return (metar->ceiling_agl_ft < 1000.0) || (metar->visibility_sm < 3.0);
}

bool is_metar_below_ils_minimums(
    const std::optional<FisbMetar>& metar,
    double min_ceiling_agl_ft,
    double min_visibility_sm) noexcept {
    if (!metar.has_value()) {
        return false;
    }
    return (metar->ceiling_agl_ft < min_ceiling_agl_ft) || (metar->visibility_sm < min_visibility_sm);
}

DiversionPlan select_weather_diversion_alternate(
    const WeatherDiversionRequest& req) {
    if (req.airports == nullptr || req.airports->empty()) {
        DiversionPlan empty;
        empty.reason = req.reason;
        return empty;
    }
    const auto& airports = *req.airports;
    std::unordered_set<std::string> excluded;
    for (const auto& c : req.exclude_icaos) {
        excluded.insert(upper_copy(c));
    }

    bool found = false;
    double best_score = -1e18;
    const chart::Airport* best_ap = nullptr;
    std::string best_rwy_id;
    std::optional<chart::IlsApproach> best_ils;

    for (int pass = 0; pass < 2; ++pass) {
        const bool need_ils = (pass == 0) ? req.require_ils : false;
        for (const auto& [icao, ap] : airports) {
            (void)icao;
            const std::string ap_u = upper_copy(ap.icao);
            if (excluded.count(ap_u) > 0) {
                continue;
            }
            const FisbMetar* ap_metar = nullptr;
            if (req.station_metars != nullptr) {
                if (const auto it_m = req.station_metars->find(ap_u); it_m != req.station_metars->end()) {
                    ap_metar = &it_m->second;
                } else if (const auto it_raw = req.station_metars->find(ap.icao);
                           it_raw != req.station_metars->end()) {
                    ap_metar = &it_raw->second;
                }
            }
            if (pass == 0 && ap_metar != nullptr && ap_metar->runway_rcc == 0) {
                continue;  // Reject NIL braking (WET_ICE RCC 0) when safer alternates exist
            }
            const double d_m = chart::distance_m(
                req.pos, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
            for (const auto& [rwy_key, rwy] : ap.runways) {
                (void)rwy_key;
                for (const chart::RunwayThreshold* thr : {&rwy.end_a, &rwy.end_b}) {
                    if (need_ils && !thr->ils.has_value()) {
                        continue;
                    }
                    const double hw = std::cos(
                        chart::heading_diff_deg(req.wind_from_true_deg, thr->heading_true_deg) * chart::DEG_TO_RAD);
                    const double ils_bonus = thr->ils.has_value() ? 50000.0 : 0.0;
                    const double len_bonus = std::min(4000.0, rwy.length_ft * 0.35);
                    const double hw_bonus = 1800.0 * hw;
                    const double primary_bonus = (!thr->id.empty() && thr->id.back() == 'L') ? 200.0 : 0.0;
                    const double airspace_penalty =
                        (ap.frequencies.airspace_class == chart::AirspaceClass::B)
                            ? -30000.0
                            : ((ap_u == "KOAK") ? -18000.0 : 0.0);
                    double wx_surface_penalty = 0.0;
                    if (ap_metar != nullptr) {
                        if (ap_metar->runway_rcc == 0) {
                            wx_surface_penalty -= 900000.0;
                        } else if (ap_metar->runway_rcc <= 1) {
                            wx_surface_penalty -= (rwy.length_ft < 4000.0) ? 350000.0 : 120000.0;
                        } else {
                            wx_surface_penalty -=
                                static_cast<double>(6 - std::min<int>(6, ap_metar->runway_rcc)) * 8000.0;
                        }
                        if (ap_metar->thunderstorm_vicinity) {
                            wx_surface_penalty -= 260000.0;
                        }
                        if (is_metar_below_ils_minimums(*ap_metar)) {
                            wx_surface_penalty -= 420000.0;
                        }
                    }
                    const double score = ils_bonus + len_bonus + hw_bonus + primary_bonus +
                                         airspace_penalty + wx_surface_penalty - d_m;
                    if (!found || score > best_score) {
                        found = true;
                        best_score = score;
                        best_ap = &ap;
                        best_rwy_id = thr->id;
                        best_ils = thr->ils;
                    }
                }
            }
        }
        if (found || !req.require_ils) {
            break;
        }
    }

    if (!found) {
        best_ap = &airports.begin()->second;
        best_rwy_id = choose_best_runway_for_wind(*best_ap, req.wind_from_true_deg);
        const auto ref = best_ap->get_runway_by_end(best_rwy_id);
        best_ils = ref.thr.ils;
    }

    const chart::Airport& alt_ap = *best_ap;
    const auto ref = alt_ap.get_runway_by_end(best_rwy_id);
    const double iaf_dist_m = best_ils.has_value() ? 10500.0 : 4000.0;
    const auto iaf_en = ref.runway.enu_from_local(
        best_rwy_id,
        chart::RunwayLocalCoord{-iaf_dist_m, 0.0},
        chart::LatLonRef{chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg}});
    const auto iaf_ll = alt_ap.enu_to_latlon(iaf_en);

    const double gs_deg = best_ils.has_value() ? best_ils->glideslope_deg : 3.0;
    const double gs_alt_at_iaf = ref.thr.elevation_ft + (iaf_dist_m * std::tan(gs_deg * chart::DEG_TO_RAD) * chart::FT_PER_M);
    double iaf_alt = std::clamp(gs_alt_at_iaf - 80.0, ref.thr.elevation_ft + 1600.0, ref.thr.elevation_ft + 2200.0);
    if (req.terrain != nullptr) {
        const double iaf_terr = req.terrain->elevation_ft(iaf_ll);
        iaf_alt = std::max(iaf_alt, iaf_terr + 800.0);
    }

    return DiversionPlan{
        req.reason,
        alt_ap,
        best_rwy_id,
        best_ils,
        iaf_ll.lat_deg,
        iaf_ll.lon_deg,
        iaf_alt,
        ref.thr.heading_true_deg,
        chart::distance_m(req.pos, chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg})};
}

DiversionPlan select_wind_diversion_alternate(
    const WindDiversionRequest& req) {
    if (req.airports == nullptr || req.airports->empty()) {
        DiversionPlan empty;
        empty.reason = req.reason;
        return empty;
    }
    const auto& airports = *req.airports;
    std::unordered_set<std::string> excluded;
    for (const auto& c : req.exclude_icaos) {
        excluded.insert(upper_copy(c));
    }

    bool found = false;
    double best_score = -1e18;
    const chart::Airport* best_ap = nullptr;
    std::string best_rwy_id;
    std::optional<chart::IlsApproach> best_ils;

    for (int pass = 0; pass < 2; ++pass) {
        for (const auto& [icao, ap] : airports) {
            (void)icao;
            const std::string ap_u = upper_copy(ap.icao);
            if (excluded.count(ap_u) > 0) {
                continue;
            }
            const double d_m = chart::distance_m(
                req.pos, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
            for (const auto& [rwy_key, rwy] : ap.runways) {
                (void)rwy_key;
                for (const chart::RunwayThreshold* thr : {&rwy.end_a, &rwy.end_b}) {
                    const double dpsi_rad =
                        chart::heading_diff_deg(req.wind_from_true_deg, thr->heading_true_deg) * chart::DEG_TO_RAD;
                    const double xwind_kt = std::abs(std::sin(dpsi_rad)) * req.wind_speed_kt;
                    const double hw_kt = std::cos(dpsi_rad) * req.wind_speed_kt;

                    const double limit_penalty =
                        (xwind_kt > req.max_crosswind_kt)
                            ? (-500000.0 - 10000.0 * (xwind_kt - req.max_crosswind_kt))
                            : 0.0;
                    const double xwind_score =
                        (xwind_kt <= 14.5)
                            ? (-1400.0 * xwind_kt)
                            : (-1400.0 * 14.5 - 3200.0 * (xwind_kt - 14.5));
                    const double hw_score = 600.0 * hw_kt;
                    const double len_bonus = std::min(3000.0, rwy.length_ft * 0.40);
                    const double tower_bonus = ap.frequencies.towered ? 3500.0 : 0.0;
                    const double airspace_penalty =
                        (ap.frequencies.airspace_class == chart::AirspaceClass::B)
                            ? -30000.0
                            : ((ap_u == "KOAK") ? -18000.0 : 0.0);
                    const double dist_penalty = -0.65 * d_m;
                    const double score =
                        limit_penalty + xwind_score + hw_score + len_bonus + tower_bonus + airspace_penalty + dist_penalty;
                    if (!found || score > best_score) {
                        found = true;
                        best_score = score;
                        best_ap = &ap;
                        best_rwy_id = thr->id;
                        best_ils = thr->ils;
                    }
                }
            }
        }
        if (found || excluded.empty()) {
            break;
        }
        excluded.clear();
    }

    if (!found) {
        best_ap = &airports.begin()->second;
        best_rwy_id = choose_best_runway_for_wind(*best_ap, req.wind_from_true_deg);
        const auto ref = best_ap->get_runway_by_end(best_rwy_id);
        best_ils = ref.thr.ils;
    }

    const chart::Airport& alt_ap = *best_ap;
    const auto ref = alt_ap.get_runway_by_end(best_rwy_id);
    const double iaf_dist_m = best_ils.has_value() ? 10500.0 : 4500.0;
    const auto iaf_en = ref.runway.enu_from_local(
        best_rwy_id,
        chart::RunwayLocalCoord{-iaf_dist_m, 0.0},
        chart::LatLonRef{chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg}});
    const auto iaf_ll = alt_ap.enu_to_latlon(iaf_en);

    const double gs_deg = best_ils.has_value() ? best_ils->glideslope_deg : 3.0;
    const double gs_alt_at_iaf = ref.thr.elevation_ft + (iaf_dist_m * std::tan(gs_deg * chart::DEG_TO_RAD) * chart::FT_PER_M);
    double iaf_alt = std::clamp(gs_alt_at_iaf - 80.0, ref.thr.elevation_ft + 1600.0, ref.thr.elevation_ft + 2200.0);
    if (req.terrain != nullptr) {
        const double iaf_terr = req.terrain->elevation_ft(iaf_ll);
        iaf_alt = std::max(iaf_alt, iaf_terr + 800.0);
    }

    return DiversionPlan{
        req.reason,
        alt_ap,
        best_rwy_id,
        best_ils,
        iaf_ll.lat_deg,
        iaf_ll.lon_deg,
        iaf_alt,
        ref.thr.heading_true_deg,
        chart::distance_m(req.pos, chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg})};
}

}  // namespace leftseat::pilot
