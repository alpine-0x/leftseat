#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
using namespace leftseat::chart;

namespace {

std::string to_upper(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
        return static_cast<char>(std::toupper(ch));
    });
    return s;
}

std::string to_lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    return s;
}

std::string trim(const std::string& s) {
    std::size_t first = 0;
    while (first < s.size() && std::isspace(static_cast<unsigned char>(s[first]))) {
        ++first;
    }
    std::size_t last = s.size();
    while (last > first && std::isspace(static_cast<unsigned char>(s[last - 1]))) {
        --last;
    }
    return s.substr(first, last - first);
}

std::vector<std::string> split_ws(const std::string& s) {
    std::vector<std::string> out;
    std::istringstream iss(s);
    std::string tok;
    while (iss >> tok) {
        out.push_back(std::move(tok));
    }
    return out;
}

std::string join_tokens(const std::vector<std::string>& parts, std::size_t start_idx) {
    std::string out;
    for (std::size_t i = start_idx; i < parts.size(); ++i) {
        if (i > start_idx) {
            out += ' ';
        }
        out += parts[i];
    }
    return out;
}

double round_to(double v, int decimals) {
    const double scale = std::pow(10.0, decimals);
    return std::round(v * scale) / scale;
}

bool is_runway_ident(const std::string& s) {
    if (s.size() < 2 || s.size() > 3) {
        return false;
    }
    if (!std::isdigit(static_cast<unsigned char>(s[0])) ||
        !std::isdigit(static_cast<unsigned char>(s[1]))) {
        return false;
    }
    const int num = (s[0] - '0') * 10 + (s[1] - '0');
    if (num < 1 || num > 36) {
        return false;
    }
    if (s.size() == 3) {
        const char suf = static_cast<char>(std::toupper(static_cast<unsigned char>(s[2])));
        if (suf != 'L' && suf != 'R' && suf != 'C') {
            return false;
        }
    }
    return true;
}

SurfaceType surface_from_code(int surf_code) noexcept {
    switch (surf_code) {
        case 1: return SurfaceType::ASPHALT;
        case 2: return SurfaceType::CONCRETE;
        case 3: return SurfaceType::TURF;
        case 4: return SurfaceType::DIRT;
        case 5: return SurfaceType::GRAVEL;
        default: return SurfaceType::ASPHALT;
    }
}

struct ParsedNavIls {
    std::string icao;
    std::string runway_id;
    std::string ident;
    double freq_mhz = 0.0;
    double course_true_deg = 0.0;
    double loc_lat = 0.0;
    double loc_lon = 0.0;
    double range_nm = 18.0;
    std::optional<double> gs_lat;
    std::optional<double> gs_lon;
    double gs_elev_ft = 0.0;
    double glideslope_deg = 3.0;
};

IlsApproach make_ils_for_threshold(
    const std::string& ident,
    double freq_mhz,
    const RunwayThreshold& thr,
    double rwy_len_m,
    double glideslope_deg = 3.0,
    double gs_along_m = 280.0) {
    const EnuCoord u = heading_to_unit_en(thr.heading_true_deg);
    const double ue = u.east_m;
    const double un = u.north_m;
    const double re = un;
    const double rn = -ue;

    const LatLonRef thr_origin{LatLon{thr.lat_deg, thr.lon_deg}};
    const LatLon loc = enu_to_latlon(
        EnuCoord{(rwy_len_m + 250.0) * ue, (rwy_len_m + 250.0) * un},
        thr_origin);
    const LatLon gs = enu_to_latlon(
        EnuCoord{gs_along_m * ue - 90.0 * re, gs_along_m * un - 90.0 * rn},
        thr_origin);

    IlsApproach ils;
    ils.ident = ident;
    ils.freq_mhz = freq_mhz;
    ils.course_true_deg = thr.heading_true_deg;
    ils.course_mag_deg = thr.heading_mag_deg;
    ils.glideslope_deg = glideslope_deg;
    ils.loc_lat_deg = loc.lat_deg;
    ils.loc_lon_deg = loc.lon_deg;
    ils.gs_lat_deg = gs.lat_deg;
    ils.gs_lon_deg = gs.lon_deg;
    ils.gs_elev_ft = thr.elevation_ft;
    ils.range_nm = 18.0;
    return ils;
}

std::map<std::pair<std::string, std::string>, ParsedNavIls> parse_earth_nav_dat(
    const std::string& text, const std::string& icao_filter) {
    const std::string target = to_upper(icao_filter);
    std::map<std::pair<std::string, std::string>, ParsedNavIls> results;

    struct GsEntry {
        std::string icao;
        std::string rwy_id;
        double lat = 0.0;
        double lon = 0.0;
        double elev_ft = 0.0;
        double gs_deg = 3.0;
    };
    std::vector<GsEntry> gs_pending;

    std::istringstream iss(text);
    std::string raw_line;
    while (std::getline(iss, raw_line)) {
        const std::string line = trim(raw_line);
        if (line.empty()) {
            continue;
        }
        const auto parts = split_ws(line);
        if (parts.size() < 10) {
            continue;
        }
        const std::string& code = parts[0];
        if (code != "4" && code != "6") {
            continue;
        }
        const double lat = std::stod(parts[1]);
        const double lon = std::stod(parts[2]);
        const double elev_ft = std::stod(parts[3]);
        const double freq_raw = std::stod(parts[4]);
        const double freq_mhz = (freq_raw > 1000.0) ? (freq_raw / 100.0) : freq_raw;
        const double range_nm = std::stod(parts[5]);
        const double bearing_field = std::stod(parts[6]);
        const std::string ident = to_upper(parts[7]);
        const std::string ap_icao = to_upper(parts[8]);

        const std::string cand9 = to_upper(parts[9]);
        std::string rwy_id = cand9;
        if (parts.size() >= 11 && !is_runway_ident(cand9) && is_runway_ident(to_upper(parts[10]))) {
            rwy_id = to_upper(parts[10]);
        }

        if (!target.empty() && ap_icao != target) {
            continue;
        }

        if (code == "4") {
            ParsedNavIls item;
            item.icao = ap_icao;
            item.runway_id = rwy_id;
            item.ident = ident;
            item.freq_mhz = freq_mhz;
            item.course_true_deg = wrap_360(bearing_field);
            item.loc_lat = lat;
            item.loc_lon = lon;
            item.range_nm = std::max(10.0, range_nm);
            results[{ap_icao, rwy_id}] = std::move(item);
        } else if (code == "6") {
            double gs_deg = 3.0;
            if (bearing_field >= 100000.0) {
                gs_deg = std::floor(bearing_field / 1000.0) / 100.0;
            }
            gs_pending.push_back(GsEntry{ap_icao, rwy_id, lat, lon, elev_ft, gs_deg});
        }
    }

    for (const auto& gs : gs_pending) {
        auto it = results.find({gs.icao, gs.rwy_id});
        if (it != results.end()) {
            it->second.gs_lat = gs.lat;
            it->second.gs_lon = gs.lon;
            it->second.gs_elev_ft = gs.elev_ft;
            it->second.glideslope_deg = gs.gs_deg;
        }
    }
    return results;
}

std::pair<std::map<std::string, AirportNode>, std::vector<TaxiwayEdge>>
synthesize_parallel_taxi_graph(
    const Runway& primary_rwy,
    LateralDirection ramp_side = LateralDirection::LEFT,
    std::optional<double> ramp_offset_m = std::nullopt) {
    const RunwayThreshold& thr_a = primary_rwy.end_a;
    const RunwayThreshold& thr_b = primary_rwy.end_b;
    const double rwy_len_m = primary_rwy.length_m();
    const double rwy_half_w = primary_rwy.width_m() * 0.5;
    const double hdg_a = thr_a.heading_true_deg;
    const double hdg_b = thr_b.heading_true_deg;

    const EnuCoord u = heading_to_unit_en(hdg_a);
    const double ue = u.east_m;
    const double un = u.north_m;
    const double re = un;
    const double rn = -ue;
    const double s = (ramp_side == LateralDirection::LEFT) ? -1.0 : 1.0;

    const double twy_cross = s * (ramp_offset_m ? *ramp_offset_m : std::max(95.0, rwy_half_w + 85.0));
    const double delta_cross = s * (std::abs(twy_cross) + 40.0);
    const double delta_ramp_fillet_cross = s * (std::abs(delta_cross) + 8.0);
    const double delta_ad_mid_cross = s * (std::abs(twy_cross) + 20.0);
    const double hold_cross = s * std::max(28.0, rwy_half_w + 20.0);
    const double runup_cross = s * (std::abs(hold_cross) + 24.0);
    const double conn_cross = s * (std::abs(twy_cross) - 25.0);
    const double ramp_cross = s * (std::abs(twy_cross) + 60.0);
    const double ramp_conn_cross = s * (std::abs(twy_cross) + 25.0);
    const double fillet_twy_cross = s * (std::abs(twy_cross) - 8.0);
    const double ramp_fillet_cross = s * (std::abs(twy_cross) + 8.0);

    const double lineup_a = 36.0;
    const double exit_mid = std::min({std::max(430.0, 0.56 * rwy_len_m), 950.0, rwy_len_m - 260.0});
    const double lineup_b = rwy_len_m - 75.0;
    const double exit_end = rwy_len_m - 60.0;
    const double ramp_along = std::max(180.0, std::min(exit_mid - 85.0, 0.44 * rwy_len_m));
    const double mid_south_along = 0.5 * (25.0 + (ramp_along - 25.0));
    const double park2_along = ramp_along - 40.0;
    const double d_p2_s_along = park2_along - 25.0;
    const double d_2_s_along = std::max(60.0, mid_south_along - 45.0);

    const double hdg_toward_rwy = wrap_360(hdg_a + (s < 0.0 ? 90.0 : -90.0));
    const double hdg_toward_ramp = wrap_360(hdg_toward_rwy + 180.0);

    auto mk = [&](const std::string& nid,
                  NodeType ntype,
                  double along_m,
                  double cross_m,
                  std::optional<double> heading_deg = std::nullopt,
                  const std::string& name = "",
                  std::optional<std::string> runway_id = std::nullopt) -> AirportNode {
        const double e = along_m * ue + cross_m * re;
        const double n = along_m * un + cross_m * rn;
        const LatLon ll = enu_to_latlon(EnuCoord{e, n}, LatLonRef{LatLon{thr_a.lat_deg, thr_a.lon_deg}});
        AirportNode node;
        node.id = nid;
        node.node_type = ntype;
        node.lat_deg = ll.lat_deg;
        node.lon_deg = ll.lon_deg;
        node.heading_deg = heading_deg;
        node.name = name;
        node.runway_id = std::move(runway_id);
        return node;
    };

    const std::string& id_a = thr_a.id;
    const std::string& id_b = thr_b.id;

    const double f1_cross = s * std::max(12.0, rwy_half_w * 0.6);
    const double f2_cross = s * 3.0;
    const double exit_f1_cross = s * std::max(6.0, rwy_half_w * 0.35);
    const double exit_f2_cross = s * std::max(18.0, std::abs(hold_cross) - 12.0);

    std::vector<AirportNode> node_list = {
        mk("PARK_1", NodeType::PARKING, ramp_along, ramp_cross, hdg_toward_rwy, "GA Ramp Spot 1"),
        mk("RAMP_1", NodeType::TAXIWAY, ramp_along, ramp_conn_cross, std::nullopt, "Ramp Connector"),
        mk("RAMP_F_S", NodeType::TAXIWAY, ramp_along - 8.0, ramp_fillet_cross, std::nullopt, "Ramp South Fillet"),
        mk("RAMP_F_N", NodeType::TAXIWAY, ramp_along + 8.0, ramp_fillet_cross, std::nullopt, "Ramp North Fillet"),

        mk("A_RAMP_S", NodeType::TAXIWAY, ramp_along - 25.0, twy_cross, std::nullopt, "Taxiway A South of Ramp"),
        mk("A_RAMP_N", NodeType::TAXIWAY, ramp_along + 25.0, twy_cross, std::nullopt, "Taxiway A North of Ramp"),
        mk("A_2", NodeType::TAXIWAY, mid_south_along, twy_cross, std::nullopt, "Taxiway A Mid-South"),
        mk("A_1_N", NodeType::TAXIWAY, 25.0, twy_cross, std::nullopt, "Taxiway A Approach Turn"),
        mk("A_1_F", NodeType::TAXIWAY, 8.0, fillet_twy_cross, std::nullopt, "Taxiway A1 Fillet"),
        mk("A_1_C", NodeType::TAXIWAY, 0.0, conn_cross, std::nullopt, "Connector A1"),

        mk("RUNUP_" + id_a, NodeType::RUNUP_PAD, 0.0, runup_cross, hdg_toward_rwy, "Runway " + id_a + " Run-Up Pad", id_a),
        mk("HOLD_" + id_a, NodeType::HOLD_SHORT, 0.0, hold_cross, hdg_toward_rwy, "Hold Short RWY " + id_a, id_a),

        mk("RWY_" + id_a + "_F1", NodeType::RUNWAY_ENTRY, 5.0, f1_cross, std::nullopt, "RWY " + id_a + " Entry Fillet 1", id_a),
        mk("RWY_" + id_a + "_F2", NodeType::RUNWAY_ENTRY, 17.0, f2_cross, std::nullopt, "RWY " + id_a + " Entry Fillet 2", id_a),
        mk("RWY_" + id_a + "_LINEUP", NodeType::RUNWAY_THRESHOLD, lineup_a, 0.0, hdg_a, "RWY " + id_a + " Lineup", id_a),
        mk("RWY_EXIT_MID", NodeType::RUNWAY_EXIT, exit_mid, 0.0, hdg_a, "RWY " + id_a + " Mid Exit", id_a),
        mk("RWY_EXIT_MID_B", NodeType::RUNWAY_EXIT, exit_mid + 60.0, 0.0, hdg_b, "RWY " + id_b + " Mid Exit", id_b),
        mk("RWY_" + id_b + "_LINEUP", NodeType::RUNWAY_THRESHOLD, lineup_b, 0.0, hdg_b, "RWY " + id_b + " Lineup", id_b),
        mk("RWY_EXIT_END", NodeType::RUNWAY_EXIT, exit_end, 0.0, hdg_a, "RWY " + id_a + " End Exit", id_a),

        mk("EXIT_MID_F1", NodeType::TAXIWAY, exit_mid + 17.0, exit_f1_cross, std::nullopt, "Taxiway B Fillet 1"),
        mk("EXIT_MID_F2", NodeType::TAXIWAY, exit_mid + 27.0, exit_f2_cross, std::nullopt, "Taxiway B Fillet 2"),
        mk("EXIT_MID_B_F1", NodeType::TAXIWAY, exit_mid + 43.0, exit_f1_cross, std::nullopt, "Taxiway B Reciprocal Fillet 1"),
        mk("EXIT_MID_B_F2", NodeType::TAXIWAY, exit_mid + 33.0, exit_f2_cross, std::nullopt, "Taxiway B Reciprocal Fillet 2"),
        mk("HOLD_EXIT_MID", NodeType::HOLD_SHORT, exit_mid + 30.0, hold_cross, hdg_toward_ramp, "Hold Short B", id_a),
        mk("EXIT_MID_C", NodeType::TAXIWAY, exit_mid + 30.0, conn_cross, std::nullopt, "Taxiway B Connector"),
        mk("EXIT_MID_A_F", NodeType::TAXIWAY, exit_mid + 22.0, fillet_twy_cross, std::nullopt, "Taxiway B/A Fillet"),
        mk("A_MID_N", NodeType::TAXIWAY, exit_mid + 5.0, twy_cross, std::nullopt, "Taxiway A at B"),

        mk("EXIT_END_F1", NodeType::TAXIWAY, exit_end + 17.0, exit_f1_cross, std::nullopt, "Taxiway C Fillet 1"),
        mk("EXIT_END_F2", NodeType::TAXIWAY, exit_end + 27.0, exit_f2_cross, std::nullopt, "Taxiway C Fillet 2"),
        mk("HOLD_" + id_b, NodeType::HOLD_SHORT, exit_end + 30.0, hold_cross, hdg_toward_rwy, "Hold Short C / RWY " + id_b, id_b),
        mk("RUNUP_" + id_b, NodeType::RUNUP_PAD, exit_end + 30.0, runup_cross, hdg_toward_rwy, "Runway " + id_b + " Run-Up Pad", id_b),
        mk("EXIT_END_C", NodeType::TAXIWAY, exit_end + 30.0, conn_cross, std::nullopt, "Taxiway C Connector"),
        mk("EXIT_END_A_F", NodeType::TAXIWAY, exit_end + 22.0, fillet_twy_cross, std::nullopt, "Taxiway C/A Fillet"),
        mk("A_END", NodeType::TAXIWAY, exit_end + 5.0, twy_cross, std::nullopt, "Taxiway A at C"),

        mk("PARK_2", NodeType::PARKING, park2_along, ramp_cross, hdg_toward_rwy, "GA Ramp Spot 2"),
        mk("D_RAMP_FS", NodeType::TAXIWAY, ramp_along - 8.0, delta_ramp_fillet_cross, std::nullopt, "Ramp to Delta South Fillet"),
        mk("D_RAMP_FN", NodeType::TAXIWAY, ramp_along + 8.0, delta_ramp_fillet_cross, std::nullopt, "Ramp to Delta North Fillet"),
        mk("D_P2_FS", NodeType::TAXIWAY, park2_along - 8.0, delta_ramp_fillet_cross, std::nullopt, "Park 2 to Delta South Fillet"),
        mk("D_P2_FN", NodeType::TAXIWAY, park2_along + 8.0, delta_ramp_fillet_cross, std::nullopt, "Park 2 to Delta North Fillet"),
        mk("D_END", NodeType::TAXIWAY, exit_end + 5.0, delta_cross, std::nullopt, "Taxiway D at C"),
        mk("D_MID_N", NodeType::TAXIWAY, exit_mid + 5.0, delta_cross, std::nullopt, "Taxiway D at B"),
        mk("D_RAMP_N", NodeType::TAXIWAY, ramp_along + 25.0, delta_cross, std::nullopt, "Taxiway D North of Ramp"),
        mk("D_RAMP_S", NodeType::TAXIWAY, ramp_along - 25.0, delta_cross, std::nullopt, "Taxiway D South of Ramp"),
        mk("D_P2_S", NodeType::TAXIWAY, d_p2_s_along, delta_cross, std::nullopt, "Taxiway D South of Park 2"),
        mk("D_2", NodeType::TAXIWAY, mid_south_along, delta_cross, std::nullopt, "Taxiway D Mid-South"),
        mk("D_2_S", NodeType::TAXIWAY, d_2_s_along, delta_cross, std::nullopt, "Taxiway D Mid-South Crossover"),
        mk("D_1_N", NodeType::TAXIWAY, 25.0, delta_cross, std::nullopt, "Taxiway D Approach Turn"),
        mk("D_1_S", NodeType::TAXIWAY, -5.0, delta_cross, std::nullopt, "Taxiway D End A Loop Start"),
        mk("D_1_F1", NodeType::TAXIWAY, -20.0, s * (std::abs(delta_cross) - 8.0), std::nullopt, "Taxiway D1 Fillet 1"),
        mk("D_1_F2", NodeType::TAXIWAY, -26.0, s * (std::abs(delta_cross) - 23.0), std::nullopt, "Taxiway D1 Fillet 2"),
        mk("D_1_F3", NodeType::TAXIWAY, -22.0, s * std::abs(twy_cross), std::nullopt, "Taxiway D1 Fillet 3"),
        mk("D_1_F4", NodeType::TAXIWAY, -10.0, s * (std::abs(conn_cross) + 12.0), std::nullopt, "Taxiway D1 Fillet 4"),
        mk("AD_RAMP_F", NodeType::TAXIWAY, 0.5 * ((ramp_along - 25.0) + d_p2_s_along), delta_ad_mid_cross, std::nullopt, "Alpha-Delta Ramp Crossover"),
        mk("AD_MID_F", NodeType::TAXIWAY, 0.5 * (mid_south_along + d_2_s_along), delta_ad_mid_cross, std::nullopt, "Alpha-Delta Mid Crossover"),
        mk("B_D_1", NodeType::TAXIWAY, exit_mid + 37.0, s * (std::abs(twy_cross) - 5.0), std::nullopt, "Taxiway B to D Connector 1"),
        mk("B_D_2", NodeType::TAXIWAY, exit_mid + 41.0, s * (std::abs(twy_cross) + 15.0), std::nullopt, "Taxiway B to D Connector 2"),
        mk("B_D_F", NodeType::TAXIWAY, exit_mid + 31.0, s * (std::abs(delta_cross) - 8.0), std::nullopt, "Taxiway B to D Fillet"),
        mk("C_D_1", NodeType::TAXIWAY, exit_end + 37.0, s * (std::abs(twy_cross) - 5.0), std::nullopt, "Taxiway C to D Connector 1"),
        mk("C_D_2", NodeType::TAXIWAY, exit_end + 41.0, s * (std::abs(twy_cross) + 15.0), std::nullopt, "Taxiway C to D Connector 2"),
        mk("C_D_F", NodeType::TAXIWAY, exit_end + 31.0, s * (std::abs(delta_cross) - 8.0), std::nullopt, "Taxiway C to D Fillet"),
    };

    std::map<std::string, AirportNode> nodes;
    for (auto& n : node_list) {
        nodes.emplace(n.id, std::move(n));
    }

    auto mk_edge = [](std::string edge_u, std::string edge_v, std::string name, double max_spd,
                      double width_m = 12.0, bool bidir = true, bool is_rwy = false) {
        TaxiwayEdge e;
        e.u = std::move(edge_u);
        e.v = std::move(edge_v);
        e.name = std::move(name);
        e.width_m = width_m;
        e.max_speed_kt = max_spd;
        e.bidirectional = bidir;
        e.is_runway = is_rwy;
        return e;
    };

    const double rwy_w = primary_rwy.width_m();
    std::vector<TaxiwayEdge> edges = {
        mk_edge("PARK_1", "RAMP_1", "Ramp", 6.0),
        mk_edge("RAMP_1", "RAMP_F_S", "Ramp", 5.0),
        mk_edge("RAMP_F_S", "A_RAMP_S", "A", 5.0),
        mk_edge("RAMP_1", "RAMP_F_N", "Ramp", 5.0),
        mk_edge("RAMP_F_N", "A_RAMP_N", "A", 5.0),

        mk_edge("A_END", "A_MID_N", "A", 10.0),
        mk_edge("A_MID_N", "A_RAMP_N", "A", 10.0),
        mk_edge("A_RAMP_N", "A_RAMP_S", "A", 10.0),
        mk_edge("A_RAMP_S", "A_2", "A", 10.0),
        mk_edge("A_2", "A_1_N", "A", 10.0),

        mk_edge("A_1_N", "A_1_F", "A1", 5.0),
        mk_edge("A_1_F", "A_1_C", "A1", 5.0),
        mk_edge("A_1_C", "RUNUP_" + id_a, "A1", 6.0),
        mk_edge("RUNUP_" + id_a, "HOLD_" + id_a, "A1", 6.0),
        mk_edge("HOLD_" + id_a, "RWY_" + id_a + "_F1", "A1", 6.0),
        mk_edge("RWY_" + id_a + "_F1", "RWY_" + id_a + "_F2", "A1", 6.0),
        mk_edge("RWY_" + id_a + "_F2", "RWY_" + id_a + "_LINEUP", "RWY" + id_a, 6.0),

        mk_edge("RWY_" + id_a + "_LINEUP", "RWY_EXIT_MID", "RWY" + id_a, 65.0, rwy_w, true, true),
        mk_edge("RWY_EXIT_MID", "RWY_EXIT_MID_B", "RWY" + id_a, 65.0, rwy_w, true, true),
        mk_edge("RWY_EXIT_MID_B", "RWY_" + id_b + "_LINEUP", "RWY" + id_a, 65.0, rwy_w, true, true),
        mk_edge("RWY_" + id_b + "_LINEUP", "RWY_EXIT_END", "RWY" + id_b, 65.0, rwy_w, true, true),

        mk_edge("RWY_EXIT_MID", "EXIT_MID_F1", "B", 6.0),
        mk_edge("EXIT_MID_F1", "EXIT_MID_F2", "B", 6.0),
        mk_edge("EXIT_MID_F2", "HOLD_EXIT_MID", "B", 6.0),
        mk_edge("RWY_EXIT_MID_B", "EXIT_MID_B_F1", "B", 6.0),
        mk_edge("EXIT_MID_B_F1", "EXIT_MID_B_F2", "B", 6.0),
        mk_edge("EXIT_MID_B_F2", "HOLD_EXIT_MID", "B", 6.0),
        mk_edge("HOLD_EXIT_MID", "EXIT_MID_C", "B", 8.0),
        mk_edge("EXIT_MID_C", "EXIT_MID_A_F", "B", 5.0),
        mk_edge("EXIT_MID_A_F", "A_MID_N", "A", 5.0),

        mk_edge("RWY_EXIT_END", "EXIT_END_F1", "C", 6.0),
        mk_edge("EXIT_END_F1", "EXIT_END_F2", "C", 6.0),
        mk_edge("EXIT_END_F2", "HOLD_" + id_b, "C", 6.0),
        mk_edge("HOLD_" + id_b, "RUNUP_" + id_b, "C", 6.0),
        mk_edge("RUNUP_" + id_b, "EXIT_END_C", "C", 8.0),
        mk_edge("EXIT_END_C", "EXIT_END_A_F", "C", 5.0),
        mk_edge("EXIT_END_A_F", "A_END", "A", 5.0),

        mk_edge("PARK_1", "D_RAMP_FS", "Ramp", 5.0),
        mk_edge("D_RAMP_FS", "D_RAMP_S", "D", 5.0),
        mk_edge("PARK_1", "D_RAMP_FN", "Ramp", 5.0),
        mk_edge("D_RAMP_FN", "D_RAMP_N", "D", 5.0),
        mk_edge("PARK_2", "D_P2_FS", "Ramp", 5.0),
        mk_edge("D_P2_FS", "D_P2_S", "D", 5.0),
        mk_edge("PARK_2", "D_P2_FN", "Ramp", 5.0),
        mk_edge("D_P2_FN", "D_RAMP_S", "D", 5.0),

        mk_edge("D_END", "D_MID_N", "D", 10.0),
        mk_edge("D_MID_N", "D_RAMP_N", "D", 10.0),
        mk_edge("D_RAMP_N", "D_RAMP_S", "D", 10.0),
        mk_edge("D_RAMP_S", "D_P2_S", "D", 10.0),
        mk_edge("D_P2_S", "D_2", "D", 10.0),
        mk_edge("D_2", "D_2_S", "D", 10.0),
        mk_edge("D_2_S", "D_1_N", "D", 10.0),
        mk_edge("D_1_N", "D_1_S", "D", 8.0),

        mk_edge("D_1_S", "D_1_F1", "D", 5.0),
        mk_edge("D_1_F1", "D_1_F2", "D", 5.0),
        mk_edge("D_1_F2", "D_1_F3", "D", 5.0),
        mk_edge("D_1_F3", "D_1_F4", "A1", 5.0),
        mk_edge("D_1_F4", "A_1_C", "A1", 5.0),

        mk_edge("A_RAMP_S", "AD_RAMP_F", "D", 5.0),
        mk_edge("AD_RAMP_F", "D_P2_S", "D", 5.0),
        mk_edge("A_2", "AD_MID_F", "D", 5.0),
        mk_edge("AD_MID_F", "D_2_S", "D", 5.0),

        mk_edge("EXIT_MID_C", "B_D_1", "B", 5.0),
        mk_edge("B_D_1", "B_D_2", "B", 5.0),
        mk_edge("B_D_2", "B_D_F", "D", 5.0),
        mk_edge("B_D_F", "D_MID_N", "D", 5.0),
        mk_edge("EXIT_END_C", "C_D_1", "C", 5.0),
        mk_edge("C_D_1", "C_D_2", "C", 5.0),
        mk_edge("C_D_2", "C_D_F", "D", 5.0),
        mk_edge("C_D_F", "D_END", "D", 5.0),
    };

    return {std::move(nodes), std::move(edges)};
}

Airport parse_apt_dat(
    const std::string& text,
    const std::string& icao_filter,
    double mag_variation_deg,
    const std::string& nav_dat_text,
    LateralDirection ramp_side) {
    const std::string target_icao = to_upper(icao_filter);
    bool in_target = false;
    std::string found_icao;
    std::string ap_name;
    double ap_elev_ft = 0.0;
    std::map<std::string, Runway> runways;
    std::map<std::string, PapiLights> papi_map;
    std::optional<double> atis_mhz;
    std::optional<double> ground_mhz;
    std::optional<double> tower_mhz;
    std::optional<double> ctaf_mhz;
    std::optional<double> approach_mhz;

    struct RawParking {
        std::string name;
        double lat = 0.0;
        double lon = 0.0;
        double hdg = 0.0;
    };
    struct Raw1201 {
        double lat = 0.0;
        double lon = 0.0;
        std::string usage;
        std::string name;
    };
    struct Raw1202 {
        std::string u;
        std::string v;
        bool bidir = true;
        bool is_rwy = false;
        std::string name;
    };

    std::vector<RawParking> raw_parking;
    std::map<std::string, Raw1201> raw_1201;
    std::vector<Raw1202> raw_1202;

    std::istringstream iss(text);
    std::string raw;
    while (std::getline(iss, raw)) {
        const std::string line = trim(raw);
        if (line.empty()) {
            continue;
        }
        const auto parts = split_ws(line);
        if (parts.empty()) {
            continue;
        }
        const std::string& code = parts[0];

        if (code == "1" || code == "16" || code == "17" || code == "99") {
            if (in_target) {
                break;
            }
            if (code == "1" && parts.size() >= 6) {
                const std::string row_icao = to_upper(parts[4]);
                if (target_icao.empty() || row_icao == target_icao) {
                    in_target = true;
                    found_icao = row_icao;
                    ap_elev_ft = std::stod(parts[1]);
                    ap_name = join_tokens(parts, 5);
                }
            }
            continue;
        }

        if (!in_target) {
            continue;
        }

        if (code == "100" && parts.size() >= 26) {
            const double width_m = std::stod(parts[1]);
            const int surf_code = static_cast<int>(std::stod(parts[2]));
            const SurfaceType surface = surface_from_code(surf_code);
            const std::string end1_id = to_upper(parts[8]);
            const double lat1 = std::stod(parts[9]);
            const double lon1 = std::stod(parts[10]);
            const double disp1 = std::stod(parts[11]);
            const std::string end2_id = to_upper(parts[17]);
            const double lat2 = std::stod(parts[18]);
            const double lon2 = std::stod(parts[19]);
            const double disp2 = std::stod(parts[20]);

            const GeoSegment2D rwy_seg{LatLon{lat1, lon1}, LatLon{lat2, lon2}};
            const double len_m = distance_m(rwy_seg);
            const double hdg1_true = bearing_deg(rwy_seg);
            const double hdg2_true = wrap_360(hdg1_true + 180.0);
            const std::string rwy_id = end1_id + "/" + end2_id;

            Runway rwy;
            rwy.id = rwy_id;
            rwy.length_ft = round_to(len_m * FT_PER_M, 1);
            rwy.width_ft = round_to(width_m * FT_PER_M, 1);
            rwy.surface = surface;

            rwy.end_a.id = end1_id;
            rwy.end_a.lat_deg = lat1;
            rwy.end_a.lon_deg = lon1;
            rwy.end_a.elevation_ft = ap_elev_ft;
            rwy.end_a.heading_true_deg = round_to(hdg1_true, 2);
            rwy.end_a.heading_mag_deg = round_to(wrap_360(hdg1_true - mag_variation_deg), 2);
            rwy.end_a.displaced_m = disp1;

            rwy.end_b.id = end2_id;
            rwy.end_b.lat_deg = lat2;
            rwy.end_b.lon_deg = lon2;
            rwy.end_b.elevation_ft = ap_elev_ft;
            rwy.end_b.heading_true_deg = round_to(hdg2_true, 2);
            rwy.end_b.heading_mag_deg = round_to(wrap_360(hdg2_true - mag_variation_deg), 2);
            rwy.end_b.displaced_m = disp2;

            runways[rwy_id] = std::move(rwy);
        } else if (code == "21" && parts.size() >= 7) {
            PapiLights p;
            p.lat_deg = std::stod(parts[1]);
            p.lon_deg = std::stod(parts[2]);
            p.side = (parts[3] == "3") ? LateralDirection::RIGHT : LateralDirection::LEFT;
            p.glidepath_deg = std::stod(parts[5]);
            p.along_m = 100.0;
            papi_map[to_upper(parts[6])] = std::move(p);
        } else if ((code == "50" || code == "51" || code == "53" || code == "54" || code == "55" ||
                    code == "1050" || code == "1051" || code == "1053" || code == "1054" || code == "1055") &&
                   parts.size() >= 2) {
            const double raw_f = std::stod(parts[1]);
            const double freq_mhz = (raw_f >= 100000.0)
                ? (raw_f / 1000.0)
                : ((raw_f >= 1000.0) ? (raw_f / 100.0) : raw_f);
            if (code == "50" || code == "1050") {
                atis_mhz = freq_mhz;
            } else if (code == "51" || code == "1051") {
                ctaf_mhz = freq_mhz;
            } else if (code == "53" || code == "1053") {
                ground_mhz = freq_mhz;
            } else if (code == "54" || code == "1054") {
                tower_mhz = freq_mhz;
            } else if (code == "55" || code == "1055") {
                approach_mhz = freq_mhz;
            }
        } else if (code == "15" && parts.size() >= 5) {
            RawParking p;
            p.lat = std::stod(parts[1]);
            p.lon = std::stod(parts[2]);
            p.hdg = std::stod(parts[3]);
            p.name = join_tokens(parts, 4);
            raw_parking.push_back(std::move(p));
        } else if (code == "1300" && parts.size() >= 6) {
            RawParking p;
            p.lat = std::stod(parts[1]);
            p.lon = std::stod(parts[2]);
            p.hdg = std::stod(parts[3]);
            p.name = (parts.size() > 6) ? join_tokens(parts, 6) : ("Spot " + std::to_string(raw_parking.size() + 1));
            raw_parking.push_back(std::move(p));
        } else if (code == "1201" && parts.size() >= 5) {
            Raw1201 n;
            n.lat = std::stod(parts[1]);
            n.lon = std::stod(parts[2]);
            n.usage = to_lower(parts[3]);
            const std::string nid = parts[4];
            n.name = (parts.size() > 5) ? join_tokens(parts, 5) : nid;
            raw_1201[nid] = std::move(n);
        } else if (code == "1202" && parts.size() >= 5) {
            Raw1202 e;
            e.u = parts[1];
            e.v = parts[2];
            e.bidir = (to_lower(parts[3]) == "twoway");
            e.is_rwy = (to_lower(parts[4]) == "runway");
            e.name = (parts.size() > 5) ? join_tokens(parts, 5) : "";
            raw_1202.push_back(std::move(e));
        }
    }

    if (!in_target || runways.empty()) {
        throw std::runtime_error("Airport '" + (target_icao.empty() ? std::string("ANY") : target_icao) +
                                 "' not found or has no runways in apt.dat");
    }

    const auto nav_ils = nav_dat_text.empty()
        ? std::map<std::pair<std::string, std::string>, ParsedNavIls>{}
        : parse_earth_nav_dat(nav_dat_text, found_icao);

    for (auto& [rid, rwy] : runways) {
        RunwayThreshold* thrs[2] = {&rwy.end_a, &rwy.end_b};
        for (int i = 0; i < 2; ++i) {
            RunwayThreshold& thr = *thrs[i];
            if (auto pit = papi_map.find(thr.id); pit != papi_map.end()) {
                thr.papi = pit->second;
            }
            if (auto nit = nav_ils.find({found_icao, thr.id}); nit != nav_ils.end()) {
                const ParsedNavIls& p = nit->second;
                if (p.gs_lat && p.gs_lon) {
                    IlsApproach ils;
                    ils.ident = p.ident;
                    ils.freq_mhz = p.freq_mhz;
                    ils.course_true_deg = p.course_true_deg;
                    ils.course_mag_deg = round_to(wrap_360(p.course_true_deg - mag_variation_deg), 2);
                    ils.glideslope_deg = p.glideslope_deg;
                    ils.loc_lat_deg = p.loc_lat;
                    ils.loc_lon_deg = p.loc_lon;
                    ils.gs_lat_deg = *p.gs_lat;
                    ils.gs_lon_deg = *p.gs_lon;
                    ils.gs_elev_ft = (p.gs_elev_ft != 0.0) ? p.gs_elev_ft : thr.elevation_ft;
                    ils.range_nm = p.range_nm;
                    thr.ils = std::move(ils);
                } else {
                    thr.ils = make_ils_for_threshold(
                        p.ident, p.freq_mhz, thr, rwy.length_m(), p.glideslope_deg);
                }
            }
        }
    }

    const Runway* primary_rwy = &runways.begin()->second;
    for (const auto& [rid, rwy] : runways) {
        if (rwy.length_ft > primary_rwy->length_ft) {
            primary_rwy = &rwy;
        }
    }
    const double ref_lat = 0.5 * (primary_rwy->end_a.lat_deg + primary_rwy->end_b.lat_deg);
    const double ref_lon = 0.5 * (primary_rwy->end_a.lon_deg + primary_rwy->end_b.lon_deg);

    std::map<std::string, AirportNode> nodes;
    std::vector<TaxiwayEdge> edges;

    if (!raw_1201.empty() && !raw_1202.empty()) {
        for (const auto& [nid, n1201] : raw_1201) {
            NodeType ntype = NodeType::TAXIWAY;
            const std::string uname = to_upper(n1201.name);
            if (uname.find("PARK") != std::string::npos ||
                (uname.find("RAMP") != std::string::npos && n1201.usage == "init")) {
                ntype = NodeType::PARKING;
            } else if (uname.find("RUNUP") != std::string::npos) {
                ntype = NodeType::RUNUP_PAD;
            } else if (uname.find("HOLD") != std::string::npos) {
                ntype = NodeType::HOLD_SHORT;
            } else if (uname.find("EXIT") != std::string::npos) {
                ntype = NodeType::RUNWAY_EXIT;
            } else if (uname.find("LINEUP") != std::string::npos || uname.find("THR") != std::string::npos) {
                ntype = NodeType::RUNWAY_THRESHOLD;
            }
            AirportNode node;
            node.id = nid;
            node.node_type = ntype;
            node.lat_deg = n1201.lat;
            node.lon_deg = n1201.lon;
            node.name = n1201.name;
            nodes[nid] = std::move(node);
        }
        for (const auto& e1202 : raw_1202) {
            if (nodes.count(e1202.u) && nodes.count(e1202.v)) {
                TaxiwayEdge e;
                e.u = e1202.u;
                e.v = e1202.v;
                e.name = e1202.name;
                e.max_speed_kt = e1202.is_rwy ? 65.0 : 10.0;
                e.bidirectional = e1202.bidir;
                e.is_runway = e1202.is_rwy;
                edges.push_back(std::move(e));
            }
        }
        for (std::size_t idx = 0; idx < raw_parking.size(); ++idx) {
            const std::string pid = "PARK_" + std::to_string(idx + 1);
            if (!nodes.count(pid) && !nodes.empty()) {
                const auto& rp = raw_parking[idx];
                std::string nearest_id;
                double best_d = 1e18;
                for (const auto& [nid, n] : nodes) {
                    const double d = distance_m(LatLon{rp.lat, rp.lon}, LatLon{n.lat_deg, n.lon_deg});
                    if (d < best_d) {
                        best_d = d;
                        nearest_id = nid;
                    }
                }
                AirportNode pnode;
                pnode.id = pid;
                pnode.node_type = NodeType::PARKING;
                pnode.lat_deg = rp.lat;
                pnode.lon_deg = rp.lon;
                pnode.heading_deg = rp.hdg;
                pnode.name = rp.name;
                nodes[pid] = std::move(pnode);
                TaxiwayEdge re;
                re.u = pid;
                re.v = nearest_id;
                re.name = "Ramp";
                re.max_speed_kt = 6.0;
                edges.push_back(std::move(re));
            }
        }

        std::set<NodeType> present_types;
        for (const auto& [nid, n] : nodes) {
            present_types.insert(n.node_type);
        }
        const bool has_required =
            present_types.count(NodeType::PARKING) &&
            present_types.count(NodeType::RUNUP_PAD) &&
            present_types.count(NodeType::HOLD_SHORT) &&
            present_types.count(NodeType::RUNWAY_THRESHOLD) &&
            present_types.count(NodeType::RUNWAY_EXIT);
        if (!has_required) {
            std::tie(nodes, edges) = synthesize_parallel_taxi_graph(*primary_rwy, ramp_side);
        }
    } else {
        std::tie(nodes, edges) = synthesize_parallel_taxi_graph(*primary_rwy, ramp_side);
    }

    const bool towered = tower_mhz.has_value();
    AirportFrequencies freqs;
    freqs.towered = towered;
    freqs.airspace_class = towered ? AirspaceClass::D : AirspaceClass::G;
    freqs.atis_mhz = atis_mhz;
    freqs.ground_mhz = ground_mhz;
    freqs.tower_mhz = tower_mhz;
    freqs.ctaf_mhz = ctaf_mhz ? ctaf_mhz : (tower_mhz ? tower_mhz : std::optional<double>(122.80));
    freqs.approach_mhz = approach_mhz;

    Airport ap;
    ap.icao = found_icao;
    ap.name = ap_name;
    ap.ref_lat_deg = round_to(ref_lat, 6);
    ap.ref_lon_deg = round_to(ref_lon, 6);
    ap.elevation_ft = ap_elev_ft;
    ap.mag_variation_deg = mag_variation_deg;
    ap.pattern_altitude_agl_ft = 1000.0;
    ap.frequencies = std::move(freqs);
    ap.nodes = std::move(nodes);
    ap.edges = std::move(edges);
    ap.runways = std::move(runways);
    ap.rebuild_index();
    return ap;
}

std::vector<std::string> validate_airport_graph(const Airport& airport) {
    std::vector<std::string> errors;
    if (airport.runways.empty()) {
        errors.push_back(airport.icao + ": no runways defined");
        return errors;
    }
    if (airport.nodes.empty()) {
        errors.push_back(airport.icao + ": no ground nodes defined");
        return errors;
    }

    for (const auto& edge : airport.edges) {
        if (!airport.nodes.count(edge.u)) {
            errors.push_back(airport.icao + ": edge references missing node '" + edge.u + "'");
        }
        if (!airport.nodes.count(edge.v)) {
            errors.push_back(airport.icao + ": edge references missing node '" + edge.v + "'");
        }
    }

    std::vector<const AirportNode*> park_nodes, runup_nodes, hold_nodes, thr_nodes, exit_nodes;
    for (const auto& [nid, n] : airport.nodes) {
        switch (n.node_type) {
            case NodeType::PARKING: park_nodes.push_back(&n); break;
            case NodeType::RUNUP_PAD: runup_nodes.push_back(&n); break;
            case NodeType::HOLD_SHORT: hold_nodes.push_back(&n); break;
            case NodeType::RUNWAY_THRESHOLD: thr_nodes.push_back(&n); break;
            case NodeType::RUNWAY_EXIT: exit_nodes.push_back(&n); break;
            default: break;
        }
    }

    if (park_nodes.empty()) errors.push_back(airport.icao + ": missing PARKING node");
    if (runup_nodes.empty()) errors.push_back(airport.icao + ": missing RUNUP_PAD node");
    if (hold_nodes.empty()) errors.push_back(airport.icao + ": missing HOLD_SHORT node");
    if (thr_nodes.empty()) errors.push_back(airport.icao + ": missing RUNWAY_THRESHOLD lineup node");
    if (exit_nodes.empty()) errors.push_back(airport.icao + ": missing RUNWAY_EXIT node");

    if (!park_nodes.empty() && !runup_nodes.empty() && !hold_nodes.empty() && !thr_nodes.empty()) {
        const std::string& p0 = park_nodes[0]->id;
        const std::string& r0 = runup_nodes[0]->id;
        const std::string& h0 = hold_nodes[0]->id;
        const std::string& t0 = thr_nodes[0]->id;
        try {
            if (airport.route_a_star(RouteAStarOptions{p0, r0, RunwayAccess::EXCLUDE}).empty()) {
                errors.push_back(airport.icao + ": departure A* routing empty (" + p0 + " -> " + r0 + ")");
            }
            if (airport.route_a_star(RouteAStarOptions{r0, h0, RunwayAccess::EXCLUDE}).empty()) {
                errors.push_back(airport.icao + ": departure A* routing empty (" + r0 + " -> " + h0 + ")");
            }
            if (airport.route_a_star(RouteAStarOptions{h0, t0, RunwayAccess::INCLUDE}).empty()) {
                errors.push_back(airport.icao + ": departure A* routing empty (" + h0 + " -> " + t0 + ")");
            }
        } catch (const std::exception& exc) {
            errors.push_back(airport.icao + ": departure A* routing failed: " + exc.what());
        }
    }

    if (!park_nodes.empty() && !exit_nodes.empty()) {
        const std::string& p0 = park_nodes[0]->id;
        for (const auto* ex : exit_nodes) {
            try {
                if (airport.route_a_star(RouteAStarOptions{ex->id, p0, RunwayAccess::EXCLUDE}).empty()) {
                    errors.push_back(airport.icao + ": exit routing empty (" + ex->id + " -> " + p0 + ")");
                }
            } catch (const std::exception& exc) {
                errors.push_back(airport.icao + ": exit routing from " + ex->id + " -> " + p0 + " failed: " + exc.what());
            }
        }
    }

    for (const auto& [rid, rwy] : airport.runways) {
        const RunwayThreshold* thrs[2] = {&rwy.end_a, &rwy.end_b};
        for (const RunwayThreshold* thr : thrs) {
            if (!thr->ils) {
                continue;
            }
            const IlsApproach& ils = *thr->ils;
            const EnuCoord u = heading_to_unit_en(ils.course_true_deg);
            constexpr double kDistM = 5556.0;
            const LatLon fpos = enu_to_latlon(
                EnuCoord{-kDistM * u.east_m, -kDistM * u.north_m},
                LatLonRef{LatLon{thr->lat_deg, thr->lon_deg}});
            const EnuCoord e_gs = latlon_to_enu_m(
                fpos, LatLonRef{LatLon{ils.gs_lat_deg, ils.gs_lon_deg}});
            const double gs_dist_m = -(e_gs.east_m * u.east_m + e_gs.north_m * u.north_m);
            const double alt_f = ils.gs_elev_ft +
                gs_dist_m * std::tan(ils.glideslope_deg * DEG_TO_RAD) * FT_PER_M;
            const IlsReading rd = compute_ils_reading(ils, GeoPosition{fpos.lat_deg, fpos.lon_deg, alt_f});
            if (!rd.valid || !rd.gs_valid) {
                errors.push_back(airport.icao + " RWY " + thr->id + " ILS " + ils.ident + ": invalid on 3 nm final");
            } else if (std::abs(rd.loc_dots) > 0.25 || std::abs(rd.gs_dots) > 0.35) {
                std::ostringstream oss;
                oss << airport.icao << " RWY " << thr->id << " ILS " << ils.ident
                    << ": excessive final error (loc=" << std::fixed << std::setprecision(2)
                    << rd.loc_dots << ", gs=" << rd.gs_dots << ")";
                errors.push_back(oss.str());
            }
        }
    }

    return errors;
}

std::string read_text_file(const fs::path& p) {
    std::ifstream ifs(p);
    if (!ifs) {
        throw std::runtime_error("Cannot open file: " + p.string());
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

void print_usage(const char* argv0) {
    std::cerr << "Usage: " << argv0 << " --apt-dat <path> [options]\n"
              << "Options:\n"
              << "  --apt-dat <path>     Path to X-Plane apt.dat file (required)\n"
              << "  --nav-dat <path>     Optional path to X-Plane earth_nav.dat file\n"
              << "  --icao <ICAO>        Target airport ICAO code (default: first in file)\n"
              << "  --mag-var <deg>      Magnetic variation deg East (default: 13.0)\n"
              << "  --ramp-side <l|r>    Synthesized parallel taxiway side (default: left)\n"
              << "  --out, --output <p>  Output JSON path (default: data/airports/<ICAO>.json)\n"
              << "  --validate           Validate graph & ILS integrity (enabled by default)\n"
              << "  -h, --help           Show this help\n";
}

}  // namespace

int main(int argc, char** argv) {
    try {
        std::string apt_dat_path;
        std::string nav_dat_path;
        std::string icao;
        std::string out_path;
        double mag_var = 13.0;
        LateralDirection ramp_side = LateralDirection::LEFT;

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto need_val = [&](const char* flag) -> std::string {
                if (i + 1 >= argc) {
                    throw std::runtime_error(std::string("Missing value for ") + flag);
                }
                return argv[++i];
            };
            if (arg == "-h" || arg == "--help") {
                print_usage(argv[0]);
                return 0;
            } else if (arg == "--apt-dat") {
                apt_dat_path = need_val("--apt-dat");
            } else if (arg == "--nav-dat") {
                nav_dat_path = need_val("--nav-dat");
            } else if (arg == "--icao") {
                icao = need_val("--icao");
            } else if (arg == "--mag-var") {
                mag_var = std::stod(need_val("--mag-var"));
            } else if (arg == "--ramp-side") {
                const std::string rs = to_lower(need_val("--ramp-side"));
                ramp_side = (rs == "r" || rs == "right" || rs == "+1" || rs == "1")
                    ? LateralDirection::RIGHT
                    : LateralDirection::LEFT;
            } else if (arg == "--out" || arg == "--output" || arg == "-o") {
                out_path = need_val(arg.c_str());
            } else if (arg == "--validate") {
                // Validation always runs
            } else {
                std::cerr << "Unknown argument: " << arg << "\n";
                print_usage(argv[0]);
                return 2;
            }
        }

        if (apt_dat_path.empty()) {
            std::cerr << "Error: --apt-dat <path> is required\n";
            print_usage(argv[0]);
            return 2;
        }

        const std::string apt_text = read_text_file(apt_dat_path);
        const std::string nav_text = nav_dat_path.empty() ? std::string{} : read_text_file(nav_dat_path);

        const Airport ap = parse_apt_dat(apt_text, icao, mag_var, nav_text, ramp_side);
        const auto errors = validate_airport_graph(ap);
        if (!errors.empty()) {
            std::cerr << "Validation errors:\n";
            for (const auto& e : errors) {
                std::cerr << "  " << e << "\n";
            }
            return 1;
        }

        const fs::path final_out = out_path.empty()
            ? (fs::path("data") / "airports" / (ap.icao + ".json"))
            : fs::path(out_path);
        if (!final_out.parent_path().empty()) {
            fs::create_directories(final_out.parent_path());
        }
        std::ofstream ofs(final_out);
        if (!ofs) {
            throw std::runtime_error("Cannot open output file for writing: " + final_out.string());
        }
        ofs << ap.to_json().dump(2) << "\n";
        ofs.close();

        std::cout << "Imported and validated " << ap.icao << " (" << ap.name << ") -> "
                  << final_out.string() << " [rwys=" << ap.runways.size()
                  << ", nodes=" << ap.nodes.size()
                  << ", edges=" << ap.edges.size() << "]\n";
        return 0;
    } catch (const std::exception& exc) {
        std::cerr << "leftseat_import_apt failed: " << exc.what() << "\n";
        return 1;
    }
}
