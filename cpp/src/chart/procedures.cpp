#include "leftseat/chart/procedures.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <tuple>

namespace leftseat::chart {
namespace {

std::string upper_copy(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

double round_up_100(double alt_ft) noexcept {
    return std::ceil(alt_ft / 100.0) * 100.0;
}

double sample_max_terrain_ft(
    const GeoSegment2D& seg,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double fallback_elev_ft,
    int samples = 24) {
    if (terrain != nullptr) {
        return terrain->max_elevation_along_segment_ft(seg, samples, 0.015, obstacles);
    }
    double max_z = fallback_elev_ft;
    if (obstacles != nullptr && !obstacles->empty()) {
        for (const auto& [obs, _along] : obstacles->obstacles_along_segment(seg, 900.0)) {
            max_z = std::max(max_z, obs->top_msl_ft());
        }
    }
    return max_z;
}

double sample_area_max_terrain_ft(
    LatLon center,
    double radius_m,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double fallback_elev_ft) {
    if (terrain == nullptr) {
        return fallback_elev_ft;
    }
    double max_z = terrain->elevation_ft(center);
    const LatLonRef origin(center);
    for (double ring_frac : {0.5, 1.0}) {
        const double r = radius_m * ring_frac;
        for (int k = 0; k < 8; ++k) {
            const double az = static_cast<double>(k) * 45.0;
            const auto u = heading_to_unit_en(az);
            const LatLon ll = enu_to_latlon(EnuCoord{r * u.east_m, r * u.north_m}, origin);
            max_z = std::max(max_z, terrain->elevation_ft(ll));
        }
    }
    if (obstacles != nullptr && !obstacles->empty()) {
        for (const auto* obs : obstacles->obstacles_near(center, radius_m)) {
            max_z = std::max(max_z, obs->top_msl_ft());
        }
    }
    return max_z;
}

HoldingPattern build_terrain_safe_mahp(
    const Airport& airport,
    const std::string& runway_end_id,
    double final_course_true_deg,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    HoldingNavSource nav_source = HoldingNavSource::GPS,
    const VorBeacon* vor = nullptr) {
    const auto rref = airport.get_runway_by_end(runway_end_id);
    const double base_elev = rref.thr.elevation_ft;
    const LatLon opp_ll{rref.opp.lat_deg, rref.opp.lon_deg};
    const LatLonRef opp_ref(opp_ll);

    double best_score = std::numeric_limits<double>::infinity();
    double best_lat = rref.opp.lat_deg;
    double best_lon = rref.opp.lon_deg;
    double best_hdg = final_course_true_deg;
    double best_peak_ft = base_elev;

    constexpr std::array<double, 10> kOffsets = {
        0.0, -25.0, 25.0, -55.0, 55.0, -90.0, 90.0, -135.0, 135.0, 180.0};
    for (double off_deg : kOffsets) {
        const double az = wrap_360(final_course_true_deg + off_deg);
        const auto u = heading_to_unit_en(az);
        const double dist_m = 5.5 * M_PER_NM;
        const LatLon cand = enu_to_latlon(
            EnuCoord{dist_m * u.east_m, dist_m * u.north_m}, opp_ref);
        const double seg_peak = sample_max_terrain_ft(
            GeoSegment2D{opp_ll, cand}, terrain, obstacles, base_elev, 16);
        double hold_peak = sample_area_max_terrain_ft(
            cand, 4800.0, terrain, obstacles, base_elev);

        const double in_true = wrap_360(az + 180.0);
        const auto ui = heading_to_unit_en(in_true);
        const double re_i = ui.north_m;
        const double rn_i = -ui.east_m;
        if (terrain != nullptr) {
            const LatLonRef cand_ref(cand);
            for (double along : {-4800.0, -3000.0, -1500.0, 0.0, 1200.0}) {
                for (double cross : {-1200.0, 0.0, 1800.0, 3400.0, 4600.0}) {
                    const LatLon rll = enu_to_latlon(
                        EnuCoord{along * ui.east_m + cross * re_i,
                                 along * ui.north_m + cross * rn_i},
                        cand_ref);
                    hold_peak = std::max(hold_peak, terrain->elevation_ft(rll));
                }
            }
        }
        const double peak_ft = std::max(seg_peak, hold_peak);
        const double score = peak_ft + std::abs(off_deg) * 10.0;
        if (score < best_score) {
            best_score = score;
            best_lat = cand.lat_deg;
            best_lon = cand.lon_deg;
            best_hdg = az;
            best_peak_ft = peak_ft;
        }
    }

    double min_hold_alt = round_up_100(std::max(base_elev + 1600.0, best_peak_ft + 1000.0));
    min_hold_alt = std::max(min_hold_alt, round_up_100(best_peak_ft + 1000.0));
    const double inbound_true = wrap_360(best_hdg + 180.0);
    const double inbound_mag = wrap_360(inbound_true - airport.mag_variation_deg);
    std::string fix_name = "MA" + (airport.icao.size() > 1 ? airport.icao.substr(1) : airport.icao);
    if (fix_name.size() > 5) fix_name.resize(5);
    fix_name = upper_copy(fix_name);

    HoldingPattern hp;
    hp.fix_name = fix_name;
    hp.fix_lat_deg = best_lat;
    hp.fix_lon_deg = best_lon;
    hp.inbound_course_true_deg = inbound_true;
    hp.inbound_course_mag_deg = inbound_mag;
    hp.turn_direction = LateralDirection::RIGHT;
    hp.leg_time_s = 60.0;
    hp.min_alt_msl_ft = min_hold_alt;
    hp.nav_source = nav_source;
    if (vor != nullptr) {
        hp.vor_ident = vor->ident;
        hp.vor_freq_mhz = vor->freq_mhz;
    }
    return hp;
}

InstrumentApproachProcedure build_rnav_t_approach(
    const Airport& airport,
    const std::string& runway_end_id,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles) {
    const auto rref = airport.get_runway_by_end(runway_end_id);
    const auto& thr = rref.thr;
    const double crs_true = thr.heading_true_deg;
    const double crs_mag = thr.heading_mag_deg;
    const auto u = heading_to_unit_en(crs_true);
    const double ue = u.east_m;
    const double un = u.north_m;
    const double re = un;
    const double rn = -ue;
    const LatLonRef thr_ref(LatLon{thr.lat_deg, thr.lon_deg});

    auto pt = [&](double along_nm, double cross_nm) -> LatLon {
        const double e = along_nm * M_PER_NM * ue + cross_nm * M_PER_NM * re;
        const double n = along_nm * M_PER_NM * un + cross_nm * M_PER_NM * rn;
        return enu_to_latlon(EnuCoord{e, n}, thr_ref);
    };

    const LatLon map_ll{thr.lat_deg, thr.lon_deg};
    const LatLon step_ll = pt(-2.0, 0.0);
    const LatLon faf_ll = pt(-5.0, 0.0);
    const LatLon if_ll = pt(-8.5, 0.0);
    const LatLon iaf_l_ll = pt(-8.5, -4.0);
    const LatLon iaf_c_ll = pt(-12.0, 0.0);
    const LatLon iaf_r_ll = pt(-8.5, 4.0);

    double glidepath_deg = 3.0;
    if (terrain != nullptr) {
        for (double cand_gp : {3.0, 3.3, 3.5}) {
            const double faf_gp_alt =
                thr.elevation_ft + 50.0 + (5.0 * M_PER_NM * std::tan(cand_gp * DEG_TO_RAD) * FT_PER_M);
            const GeoSegment3D ray{
                GeoPosition{faf_ll.lat_deg, faf_ll.lon_deg, faf_gp_alt},
                GeoPosition{map_ll.lat_deg, map_ll.lon_deg, thr.elevation_ft + 50.0},
            };
            const auto [min_clr_ft, _imp] = terrain->raycast_ridge_clearance_ft(
                ray, 200.0, 180.0, obstacles);
            glidepath_deg = cand_gp;
            if (min_clr_ft >= 0.0) {
                break;
            }
        }
    }

    const double tan_gp = std::tan(glidepath_deg * DEG_TO_RAD);
    const double terr_final_inner = sample_max_terrain_ft(
        GeoSegment2D{step_ll, map_ll}, terrain, obstacles, thr.elevation_ft, 16);
    const double terr_final_outer = sample_max_terrain_ft(
        GeoSegment2D{faf_ll, step_ll}, terrain, obstacles, thr.elevation_ft, 16);
    const double terr_inter = sample_max_terrain_ft(
        GeoSegment2D{if_ll, faf_ll}, terrain, obstacles, thr.elevation_ft, 20);

    const double da_msl_ft = std::round(std::max(
        thr.elevation_ft + 250.0,
        (terr_final_inner > thr.elevation_ft + 120.0) ? (terr_final_inner + 250.0)
                                                       : (thr.elevation_ft + 250.0)));
    const double mda_msl_ft = round_up_100(std::max(thr.elevation_ft + 420.0, terr_final_inner + 320.0));

    const double step_gp_alt = thr.elevation_ft + 50.0 + (2.0 * M_PER_NM * tan_gp * FT_PER_M);
    const double step_alt = round_up_100(std::max({step_gp_alt, terr_final_outer + 350.0, mda_msl_ft + 200.0}));

    const double faf_gp_alt = thr.elevation_ft + 50.0 + (5.0 * M_PER_NM * tan_gp * FT_PER_M);
    const double faf_alt = round_up_100(std::max({faf_gp_alt, terr_final_outer + 500.0, step_alt + 400.0}));

    const double if_alt = round_up_100(std::max(faf_alt + 300.0, terr_inter + 600.0));

    const std::string pfx = upper_copy(
        airport.icao.size() >= 4 ? airport.icao.substr(1, 3) : airport.icao);

    struct IafSpec {
        const char* suffix;
        LatLon ll;
    };
    const std::array<IafSpec, 3> iaf_specs = {{
        {"L", iaf_l_ll},
        {"C", iaf_c_ll},
        {"R", iaf_r_ll},
    }};

    std::vector<ApproachFix> iaf_fixes;
    iaf_fixes.reserve(3);
    for (const auto& spec : iaf_specs) {
        const double terr_t = sample_max_terrain_ft(
            GeoSegment2D{spec.ll, if_ll}, terrain, obstacles, thr.elevation_ft, 16);
        const double iaf_alt = round_up_100(std::max(if_alt + 200.0, terr_t + 800.0));
        iaf_fixes.push_back(ApproachFix{
            pfx + "I" + spec.suffix, spec.ll.lat_deg, spec.ll.lon_deg,
            ApproachFixRole::IAF, iaf_alt, std::nullopt});
    }

    const auto& center_iaf = iaf_fixes[1];
    HoldingPattern iaf_hold{
        center_iaf.name, center_iaf.lat_deg, center_iaf.lon_deg,
        crs_true, crs_mag, LateralDirection::RIGHT, 60.0, 4.0,
        center_iaf.min_alt_msl_ft, HoldingNavSource::GPS,
        std::nullopt, std::nullopt,
    };

    std::vector<ApproachFix> final_legs = {
        {pfx + "IF", if_ll.lat_deg, if_ll.lon_deg, ApproachFixRole::IF, if_alt, std::nullopt},
        {pfx + "FA", faf_ll.lat_deg, faf_ll.lon_deg, ApproachFixRole::FAF, faf_alt, std::nullopt},
        {pfx + "SD", step_ll.lat_deg, step_ll.lon_deg, ApproachFixRole::STEPDOWN, step_alt, std::nullopt},
        {"RW" + runway_end_id, map_ll.lat_deg, map_ll.lon_deg, ApproachFixRole::MAP, thr.elevation_ft + 50.0, std::nullopt},
    };

    HoldingPattern missed_hold = build_terrain_safe_mahp(
        airport, runway_end_id, crs_true, terrain, obstacles, HoldingNavSource::GPS, nullptr);

    InstrumentApproachProcedure proc;
    proc.id = airport.icao + "_RNAV_" + runway_end_id;
    proc.airport_icao = airport.icao;
    proc.runway_end_id = runway_end_id;
    proc.approach_type = ApproachType::RNAV_LPV;
    proc.title = "RNAV (GPS) RWY " + runway_end_id;
    proc.iaf_fixes = std::move(iaf_fixes);
    proc.final_legs = std::move(final_legs);
    proc.final_course_true_deg = crs_true;
    proc.final_course_mag_deg = crs_mag;
    proc.glidepath_deg = glidepath_deg;
    proc.da_msl_ft = da_msl_ft;
    proc.mda_msl_ft = mda_msl_ft;
    proc.min_vis_sm = 0.75;
    proc.missed_hold = std::move(missed_hold);
    proc.iaf_hold = std::move(iaf_hold);
    return proc;
}

InstrumentApproachProcedure build_vor_dme_approach(
    const Airport& airport,
    const std::string& runway_end_id,
    const VorBeacon& vor,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles) {
    const auto rref = airport.get_runway_by_end(runway_end_id);
    const auto& thr = rref.thr;
    const LatLon vor_ll{vor.lat_deg, vor.lon_deg};
    const LatLon thr_ll{thr.lat_deg, thr.lon_deg};
    const LatLonRef vor_ref(vor_ll);
    const double d_vor_thr_nm = distance_m(vor_ll, thr_ll) / M_PER_NM;
    const double brg_v_to_thr = bearing_deg(GeoSegment2D{vor_ll, thr_ll});
    const double brg_thr_to_v = bearing_deg(GeoSegment2D{thr_ll, vor_ll});

    double crs_true = 0.0;
    VorToFrom vor_to_from_final = VorToFrom::FROM;
    if (d_vor_thr_nm <= 0.35) {
        crs_true = thr.heading_true_deg;
        vor_to_from_final = VorToFrom::TO;
    } else if (std::abs(heading_diff_deg(brg_thr_to_v, thr.heading_true_deg)) <= 45.0) {
        crs_true = brg_thr_to_v;
        vor_to_from_final = VorToFrom::TO;
    } else {
        crs_true = brg_v_to_thr;
        vor_to_from_final = VorToFrom::FROM;
    }

    const double crs_mag = wrap_360(crs_true - vor.mag_variation_deg);
    const auto u = heading_to_unit_en(crs_true);

    auto vor_pt = [&](double s_nm) -> std::tuple<LatLon, double> {
        const LatLon ll = enu_to_latlon(
            EnuCoord{s_nm * M_PER_NM * u.east_m, s_nm * M_PER_NM * u.north_m}, vor_ref);
        return {ll, std::abs(s_nm)};
    };

    double map_s = 0.0, step_s = 0.0, faf_s = 0.0, if_s = 0.0, iaf_s = 0.0;
    if (vor_to_from_final == VorToFrom::TO) {
        map_s = -(d_vor_thr_nm + 0.25);
        step_s = map_s - 2.2;
        faf_s = map_s - 5.0;
        if_s = map_s - 8.0;
        iaf_s = map_s - 10.5;
    } else {
        map_s = std::max(0.8, d_vor_thr_nm - 0.30);
        if (d_vor_thr_nm >= 6.0) {
            step_s = std::max(1.0, map_s - 2.2);
            faf_s = std::max(1.5, map_s - 5.0);
            if_s = std::max(0.5, faf_s - 3.0);
            iaf_s = if_s - 2.5;
        } else if (d_vor_thr_nm >= 3.8) {
            step_s = 0.52 * map_s;
            faf_s = 0.0;
            if_s = -3.0;
            iaf_s = -6.0;
        } else {
            step_s = 0.52 * map_s;
            faf_s = 0.0;
            if_s = -3.5;
            iaf_s = -6.5;
        }
    }

    const auto [iaf_ll, iaf_dme] = vor_pt(iaf_s);
    const auto [if_ll, if_dme] = vor_pt(if_s);
    const auto [faf_ll, faf_dme] = vor_pt(faf_s);
    const auto [step_ll, step_dme] = vor_pt(step_s);
    const auto [map_ll, map_dme] = vor_pt(map_s);

    const double terr_inner = sample_max_terrain_ft(
        GeoSegment2D{step_ll, map_ll}, terrain, obstacles, thr.elevation_ft, 16);
    const double terr_outer = sample_max_terrain_ft(
        GeoSegment2D{faf_ll, step_ll}, terrain, obstacles, thr.elevation_ft, 16);
    const double terr_inter = sample_max_terrain_ft(
        GeoSegment2D{if_ll, faf_ll}, terrain, obstacles, thr.elevation_ft, 16);
    const double terr_iaf = sample_max_terrain_ft(
        GeoSegment2D{iaf_ll, if_ll}, terrain, obstacles, thr.elevation_ft, 16);

    const double mda_msl_ft = round_up_100(std::max(thr.elevation_ft + 460.0, terr_inner + 350.0));
    const double step_dist_nm = std::max(0.8, map_s - step_s);
    const double faf_dist_nm = std::max(2.2, map_s - faf_s);
    const double tan_31 = std::tan(3.1 * DEG_TO_RAD);
    const double step_alt = round_up_100(std::max({
        mda_msl_ft + 250.0,
        thr.elevation_ft + step_dist_nm * M_PER_NM * tan_31 * FT_PER_M,
        terr_outer + 380.0,
    }));
    const double faf_alt = round_up_100(std::max({
        step_alt + 400.0,
        thr.elevation_ft + faf_dist_nm * M_PER_NM * tan_31 * FT_PER_M,
        terr_outer + 500.0,
        terr_inter + 500.0,
    }));
    const double if_alt = round_up_100(std::max(faf_alt + 200.0, terr_inter + 650.0));
    const double iaf_alt = round_up_100(std::max(if_alt + 200.0, terr_iaf + 800.0));

    const std::string vid = upper_copy(vor.ident);
    auto round2 = [](double x) { return std::round(x * 100.0) / 100.0; };
    auto dme_name = [&](double d) {
        const int d_int = static_cast<int>(std::clamp(std::lround(d), 0L, 99L));
        char buf[32];
        (void)std::snprintf(buf, sizeof(buf), "%.8s%02d", vid.c_str(), d_int);
        return std::string(buf);
    };

    const ApproachFix iaf_fix{
        dme_name(iaf_dme), iaf_ll.lat_deg, iaf_ll.lon_deg,
        ApproachFixRole::IAF, iaf_alt, round2(iaf_dme)};
    std::vector<ApproachFix> final_legs = {
        {dme_name(if_dme), if_ll.lat_deg, if_ll.lon_deg, ApproachFixRole::IF, if_alt, round2(if_dme)},
        {(faf_dme < 0.2) ? vid : (vid + "FA"), faf_ll.lat_deg, faf_ll.lon_deg,
         ApproachFixRole::FAF, faf_alt, round2(faf_dme)},
        {vid + "SD", step_ll.lat_deg, step_ll.lon_deg,
         ApproachFixRole::STEPDOWN, step_alt, round2(step_dme)},
        {"MAP" + runway_end_id, map_ll.lat_deg, map_ll.lon_deg,
         ApproachFixRole::MAP, mda_msl_ft, round2(map_dme)},
    };

    HoldingPattern iaf_hold{
        iaf_fix.name, iaf_fix.lat_deg, iaf_fix.lon_deg,
        crs_true, crs_mag, LateralDirection::RIGHT, 60.0, 4.0,
        iaf_alt, HoldingNavSource::VOR,
        vor.ident, vor.freq_mhz,
    };

    const double vor_hold_peak = sample_area_max_terrain_ft(
        vor_ll, 3500.0, terrain, obstacles, thr.elevation_ft);
    HoldingPattern missed_hold;
    if (d_vor_thr_nm <= 6.0 && vor_hold_peak < thr.elevation_ft + 2500.0) {
        missed_hold = HoldingPattern{
            vor.ident, vor.lat_deg, vor.lon_deg,
            crs_true, crs_mag, LateralDirection::RIGHT, 60.0, std::nullopt,
            round_up_100(std::max(thr.elevation_ft + 1800.0, vor_hold_peak + 1000.0)),
            HoldingNavSource::VOR, vor.ident, vor.freq_mhz,
        };
    } else {
        missed_hold = build_terrain_safe_mahp(
            airport, runway_end_id, crs_true, terrain, obstacles, HoldingNavSource::VOR, &vor);
    }

    char title_buf[64];
    (void)std::snprintf(title_buf, sizeof(title_buf), "VOR/DME RWY %s (%s %.2f)",
                        runway_end_id.c_str(), vor.ident.c_str(), vor.freq_mhz);

    InstrumentApproachProcedure proc;
    proc.id = airport.icao + "_VOR_DME_" + runway_end_id;
    proc.airport_icao = airport.icao;
    proc.runway_end_id = runway_end_id;
    proc.approach_type = ApproachType::VOR_DME;
    proc.title = title_buf;
    proc.iaf_fixes = {iaf_fix};
    proc.final_legs = std::move(final_legs);
    proc.final_course_true_deg = crs_true;
    proc.final_course_mag_deg = crs_mag;
    proc.glidepath_deg = 3.1;
    proc.da_msl_ft = std::nullopt;
    proc.mda_msl_ft = mda_msl_ft;
    proc.min_vis_sm = 1.0;
    proc.missed_hold = std::move(missed_hold);
    proc.vor_ident = vor.ident;
    proc.vor_freq_mhz = vor.freq_mhz;
    proc.vor_to_from_final = vor_to_from_final;
    proc.iaf_hold = std::move(iaf_hold);
    return proc;
}

}  // namespace

const char* approach_type_to_string(ApproachType t) noexcept {
    switch (t) {
        case ApproachType::ILS: return "ILS";
        case ApproachType::RNAV_LPV: return "RNAV_LPV";
        case ApproachType::RNAV_LNAV: return "RNAV_LNAV";
        case ApproachType::VOR_DME: return "VOR_DME";
    }
    return "RNAV_LPV";
}

ApproachType approach_type_from_string(const std::string& s) {
    const std::string u = upper_copy(s);
    if (u == "ILS") return ApproachType::ILS;
    if (u == "RNAV_LPV") return ApproachType::RNAV_LPV;
    if (u == "RNAV_LNAV") return ApproachType::RNAV_LNAV;
    if (u == "VOR_DME") return ApproachType::VOR_DME;
    throw std::runtime_error("Unknown ApproachType: " + s);
}

nlohmann::json ApproachFix::to_json() const {
    return nlohmann::json{
        {"name", name},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"role", to_string(role)},
        {"min_alt_msl_ft", min_alt_msl_ft},
        {"dme_nm", dme_nm.has_value() ? nlohmann::json(*dme_nm) : nlohmann::json(nullptr)},
    };
}

ApproachFix ApproachFix::from_json(const nlohmann::json& j) {
    ApproachFix f;
    f.name = j.at("name").get<std::string>();
    f.lat_deg = j.at("lat_deg").get<double>();
    f.lon_deg = j.at("lon_deg").get<double>();
    const std::string role_str = j.at("role").get<std::string>();
    const auto parsed_role = from_string<ApproachFixRole>(role_str);
    if (!parsed_role.has_value()) {
        throw std::runtime_error("Unknown ApproachFixRole: " + role_str);
    }
    f.role = *parsed_role;
    f.min_alt_msl_ft = j.at("min_alt_msl_ft").get<double>();
    if (j.contains("dme_nm") && !j.at("dme_nm").is_null()) {
        f.dme_nm = j.at("dme_nm").get<double>();
    }
    return f;
}

nlohmann::json HoldingPattern::to_json() const {
    return nlohmann::json{
        {"fix_name", fix_name},
        {"fix_lat_deg", fix_lat_deg},
        {"fix_lon_deg", fix_lon_deg},
        {"inbound_course_true_deg", inbound_course_true_deg},
        {"inbound_course_mag_deg", inbound_course_mag_deg},
        {"turn_direction", to_string(turn_direction)},
        {"leg_time_s", leg_time_s},
        {"leg_length_nm", leg_length_nm.has_value() ? nlohmann::json(*leg_length_nm) : nlohmann::json(nullptr)},
        {"min_alt_msl_ft", min_alt_msl_ft},
        {"nav_source", to_string(nav_source)},
        {"vor_ident", vor_ident.has_value() ? nlohmann::json(*vor_ident) : nlohmann::json(nullptr)},
        {"vor_freq_mhz", vor_freq_mhz.has_value() ? nlohmann::json(*vor_freq_mhz) : nlohmann::json(nullptr)},
    };
}

HoldingPattern HoldingPattern::from_json(const nlohmann::json& j) {
    HoldingPattern h;
    h.fix_name = j.at("fix_name").get<std::string>();
    h.fix_lat_deg = j.at("fix_lat_deg").get<double>();
    h.fix_lon_deg = j.at("fix_lon_deg").get<double>();
    h.inbound_course_true_deg = j.at("inbound_course_true_deg").get<double>();
    h.inbound_course_mag_deg = j.at("inbound_course_mag_deg").get<double>();
    h.turn_direction = from_string<LateralDirection>(
                           j.value("turn_direction", std::string("RIGHT")))
                           .value_or(LateralDirection::RIGHT);
    h.leg_time_s = j.value("leg_time_s", 60.0);
    if (j.contains("leg_length_nm") && !j.at("leg_length_nm").is_null()) {
        h.leg_length_nm = j.at("leg_length_nm").get<double>();
    }
    h.min_alt_msl_ft = j.value("min_alt_msl_ft", 3000.0);
    h.nav_source = from_string<HoldingNavSource>(j.value("nav_source", std::string("GPS")))
                       .value_or(HoldingNavSource::GPS);
    if (j.contains("vor_ident") && !j.at("vor_ident").is_null()) {
        h.vor_ident = j.at("vor_ident").get<std::string>();
    }
    if (j.contains("vor_freq_mhz") && !j.at("vor_freq_mhz").is_null()) {
        h.vor_freq_mhz = j.at("vor_freq_mhz").get<double>();
    }
    return h;
}

const ApproachFix* InstrumentApproachProcedure::fix_by_role(ApproachFixRole role) const {
    for (const auto& fx : final_legs) {
        if (fx.role == role) return &fx;
    }
    for (const auto& fx : iaf_fixes) {
        if (fx.role == role) return &fx;
    }
    return nullptr;
}

std::vector<ApproachFix> InstrumentApproachProcedure::stepdown_fixes() const {
    std::vector<ApproachFix> out;
    for (const auto& fx : final_legs) {
        if (fx.role == ApproachFixRole::STEPDOWN) {
            out.push_back(fx);
        }
    }
    return out;
}

const ApproachFix& InstrumentApproachProcedure::select_best_iaf(LatLon pos) const {
    if (iaf_fixes.empty()) {
        return final_legs.at(0);
    }
    const ApproachFix* best = &iaf_fixes[0];
    double best_d = distance_m(pos, LatLon{best->lat_deg, best->lon_deg});
    for (std::size_t i = 1; i < iaf_fixes.size(); ++i) {
        const double d = distance_m(pos, LatLon{iaf_fixes[i].lat_deg, iaf_fixes[i].lon_deg});
        if (d < best_d) {
            best_d = d;
            best = &iaf_fixes[i];
        }
    }
    return *best;
}

nlohmann::json InstrumentApproachProcedure::to_json() const {
    nlohmann::json iaf_j = nlohmann::json::array();
    for (const auto& fx : iaf_fixes) iaf_j.push_back(fx.to_json());
    nlohmann::json legs_j = nlohmann::json::array();
    for (const auto& fx : final_legs) legs_j.push_back(fx.to_json());
    return nlohmann::json{
        {"id", id},
        {"airport_icao", airport_icao},
        {"runway_end_id", runway_end_id},
        {"approach_type", approach_type_to_string(approach_type)},
        {"title", title},
        {"iaf_fixes", std::move(iaf_j)},
        {"final_legs", std::move(legs_j)},
        {"final_course_true_deg", final_course_true_deg},
        {"final_course_mag_deg", final_course_mag_deg},
        {"glidepath_deg", glidepath_deg},
        {"da_msl_ft", da_msl_ft.has_value() ? nlohmann::json(*da_msl_ft) : nlohmann::json(nullptr)},
        {"mda_msl_ft", mda_msl_ft.has_value() ? nlohmann::json(*mda_msl_ft) : nlohmann::json(nullptr)},
        {"min_vis_sm", min_vis_sm},
        {"vor_ident", vor_ident.has_value() ? nlohmann::json(*vor_ident) : nlohmann::json(nullptr)},
        {"vor_freq_mhz", vor_freq_mhz.has_value() ? nlohmann::json(*vor_freq_mhz) : nlohmann::json(nullptr)},
        {"vor_to_from_final", to_string(vor_to_from_final)},
        {"iaf_hold", iaf_hold.has_value() ? iaf_hold->to_json() : nlohmann::json(nullptr)},
        {"missed_hold", missed_hold.to_json()},
    };
}

InstrumentApproachProcedure InstrumentApproachProcedure::from_json(const nlohmann::json& j) {
    InstrumentApproachProcedure p;
    p.id = j.at("id").get<std::string>();
    p.airport_icao = j.at("airport_icao").get<std::string>();
    p.runway_end_id = j.at("runway_end_id").get<std::string>();
    p.approach_type = approach_type_from_string(j.at("approach_type").get<std::string>());
    p.title = j.at("title").get<std::string>();
    if (j.contains("iaf_fixes")) {
        for (const auto& fx : j.at("iaf_fixes")) p.iaf_fixes.push_back(ApproachFix::from_json(fx));
    }
    if (j.contains("final_legs")) {
        for (const auto& fx : j.at("final_legs")) p.final_legs.push_back(ApproachFix::from_json(fx));
    }
    p.final_course_true_deg = j.at("final_course_true_deg").get<double>();
    p.final_course_mag_deg = j.at("final_course_mag_deg").get<double>();
    p.glidepath_deg = j.value("glidepath_deg", 3.0);
    if (j.contains("da_msl_ft") && !j.at("da_msl_ft").is_null()) {
        p.da_msl_ft = j.at("da_msl_ft").get<double>();
    }
    if (j.contains("mda_msl_ft") && !j.at("mda_msl_ft").is_null()) {
        p.mda_msl_ft = j.at("mda_msl_ft").get<double>();
    }
    p.min_vis_sm = j.value("min_vis_sm", 0.75);
    if (j.contains("vor_ident") && !j.at("vor_ident").is_null()) {
        p.vor_ident = j.at("vor_ident").get<std::string>();
    }
    if (j.contains("vor_freq_mhz") && !j.at("vor_freq_mhz").is_null()) {
        p.vor_freq_mhz = j.at("vor_freq_mhz").get<double>();
    }
    p.vor_to_from_final = from_string<VorToFrom>(
                              j.value("vor_to_from_final", std::string("FROM")))
                              .value_or(VorToFrom::FROM);
    if (j.contains("iaf_hold") && !j.at("iaf_hold").is_null()) {
        p.iaf_hold = HoldingPattern::from_json(j.at("iaf_hold"));
    }
    p.missed_hold = HoldingPattern::from_json(j.at("missed_hold"));
    return p;
}

RnavGuidanceReading compute_rnav_guidance(
    const InstrumentApproachProcedure& proc,
    const GeoPosition& gps_pos,
    ApproachFixRole active_leg_role,
    LpvCapability lpv_capability) {
    const ApproachFix* map_fix = proc.fix_by_role(ApproachFixRole::MAP);
    if (map_fix == nullptr) {
        return {};
    }

    const auto u = heading_to_unit_en(proc.final_course_true_deg);
    const double re = u.north_m;
    const double rn = -u.east_m;
    const auto en = latlon_to_enu_m(
        gps_pos.latlon(), LatLonRef(LatLon{map_fix->lat_deg, map_fix->lon_deg}));
    const double along_m = en.east_m * u.east_m + en.north_m * u.north_m;
    const double cross_m = en.east_m * re + en.north_m * rn;
    const double dist_to_map_m = std::max(0.0, -along_m);
    const double dist_to_map_nm = std::hypot(en.east_m, en.north_m) / M_PER_NM;

    const bool is_final =
        (active_leg_role == ApproachFixRole::FINAL ||
         active_leg_role == ApproachFixRole::FAF ||
         active_leg_role == ApproachFixRole::STEPDOWN ||
         active_leg_role == ApproachFixRole::MAP);
    const bool use_lpv = is_final && (lpv_capability == LpvCapability::LPV_ACTIVE) &&
        proc.da_msl_ft.has_value() &&
        (proc.approach_type == ApproachType::RNAV_LPV || proc.approach_type == ApproachType::RNAV_LNAV);

    RnavGuidanceMode mode = RnavGuidanceMode::TERM;
    double full_scale_m = 0.0;
    if (use_lpv) {
        mode = RnavGuidanceMode::LPV;
        const double ang_full_scale_m = (dist_to_map_m + 1800.0) * std::tan(2.0 * DEG_TO_RAD);
        full_scale_m = std::clamp(ang_full_scale_m, 0.12 * M_PER_NM, 1.0 * M_PER_NM);
    } else if (is_final) {
        mode = RnavGuidanceMode::LNAV;
        full_scale_m = 0.30 * M_PER_NM;
    } else {
        mode = RnavGuidanceMode::TERM;
        full_scale_m = 1.00 * M_PER_NM;
    }

    const double cdi_dots = std::clamp((-cross_m / std::max(50.0, full_scale_m)) * 5.0, -5.0, 5.0);

    bool gp_valid = false;
    double gp_dots = 0.0;
    if (use_lpv && along_m < -40.0 && dist_to_map_nm <= 11.0) {
        gp_valid = true;
        const double aim_dist_m = std::max(40.0, 80.0 - along_m);
        const double ref_elev_ft = map_fix->min_alt_msl_ft;
        const double dh_m = (gps_pos.alt_msl_ft - ref_elev_ft) * M_PER_FT;
        const double elev_ang_deg = std::atan2(dh_m, aim_dist_m) * RAD_TO_DEG;
        const double gp_err_deg = proc.glidepath_deg - elev_ang_deg;
        gp_dots = std::clamp(gp_err_deg * (5.0 / 0.7), -5.0, 5.0);
    }

    return RnavGuidanceReading{
        true, mode, cdi_dots, gp_valid, gp_dots, cross_m, dist_to_map_nm, full_scale_m / M_PER_NM};
}

ProcedureCatalog::ProcedureCatalog(std::vector<InstrumentApproachProcedure> procedures)
    : procedures_(std::move(procedures)) {
    for (std::size_t i = 0; i < procedures_.size(); ++i) {
        by_id_[upper_copy(procedures_[i].id)] = i;
        by_airport_[upper_copy(procedures_[i].airport_icao)].push_back(i);
    }
}

const InstrumentApproachProcedure* ProcedureCatalog::get(const std::string& procedure_id) const {
    auto it = by_id_.find(upper_copy(procedure_id));
    if (it == by_id_.end()) return nullptr;
    return &procedures_[it->second];
}

std::vector<const InstrumentApproachProcedure*> ProcedureCatalog::for_airport(
    const std::string& icao) const {
    std::vector<const InstrumentApproachProcedure*> out;
    auto it = by_airport_.find(upper_copy(icao));
    if (it == by_airport_.end()) return out;
    out.reserve(it->second.size());
    for (std::size_t idx : it->second) {
        out.push_back(&procedures_[idx]);
    }
    return out;
}

const InstrumentApproachProcedure* ProcedureCatalog::find(
    const std::string& icao,
    const std::optional<std::string>& runway_end_id,
    const std::optional<ApproachType>& approach_type) const {
    auto it = by_airport_.find(upper_copy(icao));
    if (it == by_airport_.end()) return nullptr;
    for (std::size_t idx : it->second) {
        const auto& p = procedures_[idx];
        if (runway_end_id.has_value() && upper_copy(p.runway_end_id) != upper_copy(*runway_end_id)) {
            continue;
        }
        if (approach_type.has_value() && p.approach_type != *approach_type) {
            continue;
        }
        return &p;
    }
    return nullptr;
}

nlohmann::json ProcedureCatalog::to_json() const {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& p : procedures_) arr.push_back(p.to_json());
    return arr;
}

ProcedureCatalog build_norcal_procedures(
    const std::map<std::string, Airport>& airports,
    const std::vector<VorBeacon>& vors,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles) {
    static const std::unordered_map<std::string, std::string> kPrimaryRnavRunways = {
        {"KPAO", "31"}, {"KSQL", "30"}, {"KHAF", "30"}, {"KSFO", "28L"}, {"KMRY", "10R"},
        {"KSJC", "30L"}, {"KRHV", "31R"}, {"KWVI", "20"}, {"1C9", "23"}, {"KOAK", "30"},
        {"KHWD", "28L"}, {"KCCR", "19R"}, {"KLVK", "25R"}, {"KDVO", "31"}, {"KAPC", "19R"},
        {"KSTS", "32"}, {"KSAC", "20"}, {"KSCK", "29R"}, {"KMOD", "28R"}, {"O22", "17"},
        {"KPVF", "23"}, {"KGOO", "25"}, {"KTVL", "18"}, {"KTRK", "29"}, {"KRNO", "17R"},
    };
    struct VorDmeSpec {
        const char* icao;
        const char* rwy_id;
        const char* vor_ident;
    };
    static constexpr VorDmeSpec kVorDmeSpecs[] = {
        {"KCCR", "19R", "CCR"}, {"KOAK", "30", "OAK"}, {"KSJC", "12R", "SJC"},
        {"KMOD", "28R", "MOD"}, {"KSAC", "02", "SAC"}, {"KSTS", "32", "PYE"},
        {"KTRK", "11", "SWR"}, {"KRNO", "17R", "FMG"},
    };

    std::unordered_map<std::string, const VorBeacon*> vor_map;
    for (const auto& v : vors) {
        vor_map[upper_copy(v.ident)] = &v;
    }

    std::vector<InstrumentApproachProcedure> procs;
    procs.reserve(airports.size() + 8);

    // 1. 25 RNAV (GPS) LPV/LNAV approaches
    for (const auto& [icao, ap] : airports) {
        if (ap.runways.empty()) continue;
        std::string rwy_id;
        auto it = kPrimaryRnavRunways.find(upper_copy(icao));
        if (it != kPrimaryRnavRunways.end()) {
            rwy_id = it->second;
            bool has_rwy = false;
            for (const auto& [_rid, rwy] : ap.runways) {
                if (rwy.end_a.id == rwy_id || rwy.end_b.id == rwy_id) {
                    has_rwy = true;
                    break;
                }
            }
            if (!has_rwy) {
                rwy_id = ap.runways.begin()->second.end_a.id;
            }
        } else {
            rwy_id = ap.runways.begin()->second.end_a.id;
        }
        procs.push_back(build_rnav_t_approach(ap, rwy_id, terrain, obstacles));
    }

    // 2. 8 VOR/DME non-precision approaches
    for (const auto& spec : kVorDmeSpecs) {
        auto ap_it = airports.find(spec.icao);
        auto vor_it = vor_map.find(spec.vor_ident);
        if (ap_it == airports.end() || vor_it == vor_map.end()) continue;
        bool has_rwy = false;
        for (const auto& [_rid, rwy] : ap_it->second.runways) {
            if (rwy.end_a.id == spec.rwy_id || rwy.end_b.id == spec.rwy_id) {
                has_rwy = true;
                break;
            }
        }
        if (has_rwy) {
            procs.push_back(build_vor_dme_approach(
                ap_it->second, spec.rwy_id, *vor_it->second, terrain, obstacles));
        }
    }

    return ProcedureCatalog(std::move(procs));
}

}  // namespace leftseat::chart
