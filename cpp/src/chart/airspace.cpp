#include "leftseat/chart/airspace.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace leftseat::chart {
namespace {

std::string upper_copy(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool azimuth_in_arc(double az_deg, double start_deg, double end_deg) noexcept {
    const double span = wrap_360(end_deg - start_deg);
    if (span < 1e-6) {
        return true;
    }
    const double rel = wrap_360(az_deg - start_deg);
    return rel <= span + 1e-6;
}

bool point_in_polygon_2d(
    double e_m,
    double n_m,
    const std::vector<EnuCoord>& poly_en,
    double lateral_pad_m) noexcept {
    const std::size_t n_pts = poly_en.size();
    if (n_pts < 3) {
        return false;
    }
    bool inside = false;
    std::size_t j = n_pts - 1;
    for (std::size_t i = 0; i < n_pts; ++i) {
        const double ei = poly_en[i].east_m;
        const double ni = poly_en[i].north_m;
        const double ej = poly_en[j].east_m;
        const double nj = poly_en[j].north_m;
        if (((ni > n_m) != (nj > n_m)) &&
            (e_m < (ej - ei) * (n_m - ni) / (nj - ni + 1e-12) + ei)) {
            inside = !inside;
        }
        j = i;
    }
    if (inside) {
        return true;
    }
    if (lateral_pad_m <= 0.0) {
        return false;
    }
    for (std::size_t i = 0; i < n_pts; ++i) {
        const auto& p1 = poly_en[i];
        const auto& p2 = poly_en[(i + 1) % n_pts];
        if (point_to_segment_distance_m(e_m, n_m, p1.east_m, p1.north_m, p2.east_m, p2.north_m) <=
            lateral_pad_m) {
            return true;
        }
    }
    return false;
}

int class_priority(AirspaceClass c) noexcept {
    switch (c) {
        case AirspaceClass::RESTRICTED: return 4;
        case AirspaceClass::B: return 3;
        case AirspaceClass::C: return 2;
        case AirspaceClass::D: return 1;
    }
    return 0;
}

}  // namespace

const char* airspace_class_to_string(AirspaceClass c) noexcept {
    switch (c) {
        case AirspaceClass::B: return "B";
        case AirspaceClass::C: return "C";
        case AirspaceClass::D: return "D";
        case AirspaceClass::RESTRICTED: return "RESTRICTED";
    }
    return "B";
}

AirspaceClass airspace_class_from_string(const std::string& s) {
    const std::string u = upper_copy(s);
    if (u == "B") return AirspaceClass::B;
    if (u == "C") return AirspaceClass::C;
    if (u == "D") return AirspaceClass::D;
    if (u == "RESTRICTED") return AirspaceClass::RESTRICTED;
    throw std::runtime_error("Unknown AirspaceClass: " + s);
}

bool AirspaceShelf::contains_2d(
    double lat_deg, double lon_deg, double lateral_pad_m) const noexcept {
    if (!polygon_latlon.empty()) {
        const double c_lat = (center_lat_deg != 0.0) ? center_lat_deg : polygon_latlon[0].lat_deg;
        const double c_lon = (center_lon_deg != 0.0) ? center_lon_deg : polygon_latlon[0].lon_deg;
        const EnuCoord pt = latlon_to_enu_m(lat_deg, lon_deg, c_lat, c_lon);
        std::vector<EnuCoord> poly_en;
        poly_en.reserve(polygon_latlon.size());
        for (const auto& p : polygon_latlon) {
            poly_en.push_back(latlon_to_enu_m(p.lat_deg, p.lon_deg, c_lat, c_lon));
        }
        return point_in_polygon_2d(pt.east_m, pt.north_m, poly_en, lateral_pad_m);
    }

    const EnuCoord en = latlon_to_enu_m(lat_deg, lon_deg, center_lat_deg, center_lon_deg);
    const double r_m = std::hypot(en.east_m, en.north_m);
    const double inner_m = std::max(0.0, inner_radius_nm * M_PER_NM - lateral_pad_m);
    const double outer_m = outer_radius_nm * M_PER_NM + lateral_pad_m;
    if (r_m < inner_m - 1e-6 || r_m > outer_m + 1e-6) {
        return false;
    }
    if (!azimuth_start_deg.has_value() || !azimuth_end_deg.has_value() || r_m < 1e-3) {
        return true;
    }
    const double az = wrap_360(std::atan2(en.east_m, en.north_m) * RAD_TO_DEG);
    if (lateral_pad_m <= 0.0) {
        return azimuth_in_arc(az, *azimuth_start_deg, *azimuth_end_deg);
    }
    const double span = wrap_360(*azimuth_end_deg - *azimuth_start_deg);
    const double ang_pad_deg = (lateral_pad_m / std::max(400.0, r_m)) * RAD_TO_DEG;
    if (span + 2.0 * ang_pad_deg >= 359.5) {
        return true;
    }
    return azimuth_in_arc(
        az, wrap_360(*azimuth_start_deg - ang_pad_deg), wrap_360(*azimuth_end_deg + ang_pad_deg));
}

bool AirspaceShelf::contains_alt(double alt_msl_ft, double vertical_pad_ft) const noexcept {
    if (alt_msl_ft > ceiling_msl_ft + vertical_pad_ft) {
        return false;
    }
    if (floor_is_surface) {
        return true;
    }
    return alt_msl_ft >= (floor_msl_ft - vertical_pad_ft);
}

bool AirspaceShelf::contains_3d(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double lateral_pad_m,
    double vertical_pad_ft) const noexcept {
    if (!contains_alt(alt_msl_ft, vertical_pad_ft)) {
        return false;
    }
    return contains_2d(lat_deg, lon_deg, lateral_pad_m);
}

double AirspaceShelf::horizontal_distance_m(double lat_deg, double lon_deg) const noexcept {
    if (contains_2d(lat_deg, lon_deg, 0.0)) {
        return 0.0;
    }
    if (!polygon_latlon.empty()) {
        const double c_lat = (center_lat_deg != 0.0) ? center_lat_deg : polygon_latlon[0].lat_deg;
        const double c_lon = (center_lon_deg != 0.0) ? center_lon_deg : polygon_latlon[0].lon_deg;
        const EnuCoord pt = latlon_to_enu_m(lat_deg, lon_deg, c_lat, c_lon);
        std::vector<EnuCoord> poly_en;
        poly_en.reserve(polygon_latlon.size());
        for (const auto& p : polygon_latlon) {
            poly_en.push_back(latlon_to_enu_m(p.lat_deg, p.lon_deg, c_lat, c_lon));
        }
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < poly_en.size(); ++i) {
            const auto& p1 = poly_en[i];
            const auto& p2 = poly_en[(i + 1) % poly_en.size()];
            const double d = point_to_segment_distance_m(
                pt.east_m, pt.north_m, p1.east_m, p1.north_m, p2.east_m, p2.north_m);
            if (d < best) {
                best = d;
            }
        }
        return best;
    }

    const EnuCoord en = latlon_to_enu_m(lat_deg, lon_deg, center_lat_deg, center_lon_deg);
    const double r_m = std::hypot(en.east_m, en.north_m);
    const double inner_m = inner_radius_nm * M_PER_NM;
    const double outer_m = outer_radius_nm * M_PER_NM;
    if (!azimuth_start_deg.has_value() || !azimuth_end_deg.has_value()) {
        if (r_m < inner_m) {
            return inner_m - r_m;
        }
        return std::max(0.0, r_m - outer_m);
    }
    const double az = wrap_360(std::atan2(en.east_m, en.north_m) * RAD_TO_DEG);
    if (azimuth_in_arc(az, *azimuth_start_deg, *azimuth_end_deg)) {
        if (r_m < inner_m) {
            return inner_m - r_m;
        }
        return std::max(0.0, r_m - outer_m);
    }
    double best = std::numeric_limits<double>::infinity();
    for (double edge_az : {*azimuth_start_deg, *azimuth_end_deg}) {
        const double rad = edge_az * DEG_TO_RAD;
        const double ue = std::sin(rad);
        const double un = std::cos(rad);
        const double d = point_to_segment_distance_m(
            en.east_m, en.north_m, inner_m * ue, inner_m * un, outer_m * ue, outer_m * un);
        if (d < best) {
            best = d;
        }
    }
    return best;
}

bool AirspaceShelf::segment_penetrates_3d(
    double lat1_deg,
    double lon1_deg,
    double alt1_msl_ft,
    double lat2_deg,
    double lon2_deg,
    double alt2_msl_ft,
    int samples,
    double lateral_pad_m,
    double vertical_pad_ft) const noexcept {
    if (!std::isfinite(lat1_deg) || !std::isfinite(lon1_deg) || !std::isfinite(alt1_msl_ft) ||
        !std::isfinite(lat2_deg) || !std::isfinite(lon2_deg) || !std::isfinite(alt2_msl_ft)) {
        return false;
    }
    const double min_alt = std::min(alt1_msl_ft, alt2_msl_ft);
    const double max_alt = std::max(alt1_msl_ft, alt2_msl_ft);
    if (min_alt > ceiling_msl_ft + vertical_pad_ft) {
        return false;
    }
    if (!floor_is_surface && max_alt < floor_msl_ft - vertical_pad_ft) {
        return false;
    }
    const double seg_len_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg);
    const int n = std::max({2, samples, std::min(250, static_cast<int>(std::ceil(seg_len_m / 1200.0)))});
    for (int k = 0; k <= n; ++k) {
        const double f = static_cast<double>(k) / static_cast<double>(n);
        const double la = lat1_deg + f * (lat2_deg - lat1_deg);
        const double lo = lon1_deg + f * (lon2_deg - lon1_deg);
        const double al = alt1_msl_ft + f * (alt2_msl_ft - alt1_msl_ft);
        if (contains_3d(la, lo, al, lateral_pad_m, vertical_pad_ft)) {
            return true;
        }
    }
    return false;
}

nlohmann::json AirspaceShelf::to_json() const {
    nlohmann::json poly_j = nlohmann::json::array();
    for (const auto& p : polygon_latlon) {
        poly_j.push_back({p.lat_deg, p.lon_deg});
    }
    return nlohmann::json{
        {"id", id},
        {"name", name},
        {"airspace_class", airspace_class_to_string(airspace_class)},
        {"primary_icao", primary_icao.has_value() ? nlohmann::json(*primary_icao) : nlohmann::json(nullptr)},
        {"floor_msl_ft", floor_msl_ft},
        {"ceiling_msl_ft", ceiling_msl_ft},
        {"floor_is_surface", floor_is_surface},
        {"center_lat_deg", center_lat_deg},
        {"center_lon_deg", center_lon_deg},
        {"inner_radius_nm", inner_radius_nm},
        {"outer_radius_nm", outer_radius_nm},
        {"azimuth_start_deg", azimuth_start_deg.has_value() ? nlohmann::json(*azimuth_start_deg) : nlohmann::json(nullptr)},
        {"azimuth_end_deg", azimuth_end_deg.has_value() ? nlohmann::json(*azimuth_end_deg) : nlohmann::json(nullptr)},
        {"polygon_latlon", std::move(poly_j)},
    };
}

AirspaceShelf AirspaceShelf::from_json(const nlohmann::json& j) {
    AirspaceShelf s;
    s.id = j.at("id").get<std::string>();
    s.name = j.at("name").get<std::string>();
    s.airspace_class = airspace_class_from_string(j.at("airspace_class").get<std::string>());
    if (j.contains("primary_icao") && !j.at("primary_icao").is_null()) {
        s.primary_icao = j.at("primary_icao").get<std::string>();
    }
    s.floor_msl_ft = j.value("floor_msl_ft", 0.0);
    s.ceiling_msl_ft = j.value("ceiling_msl_ft", 10000.0);
    s.floor_is_surface = j.value("floor_is_surface", false);
    s.center_lat_deg = j.value("center_lat_deg", 0.0);
    s.center_lon_deg = j.value("center_lon_deg", 0.0);
    s.inner_radius_nm = j.value("inner_radius_nm", 0.0);
    s.outer_radius_nm = j.value("outer_radius_nm", 0.0);
    if (j.contains("azimuth_start_deg") && !j.at("azimuth_start_deg").is_null()) {
        s.azimuth_start_deg = j.at("azimuth_start_deg").get<double>();
    }
    if (j.contains("azimuth_end_deg") && !j.at("azimuth_end_deg").is_null()) {
        s.azimuth_end_deg = j.at("azimuth_end_deg").get<double>();
    }
    if (j.contains("polygon_latlon") && j.at("polygon_latlon").is_array()) {
        for (const auto& pt : j.at("polygon_latlon")) {
            s.polygon_latlon.push_back({pt.at(0).get<double>(), pt.at(1).get<double>()});
        }
    }
    return s;
}

AirspaceCatalog::AirspaceCatalog(std::vector<AirspaceShelf> shelves)
    : shelves_(std::move(shelves)) {
    entries_.reserve(shelves_.size());
    for (std::size_t i = 0; i < shelves_.size(); ++i) {
        const auto& shelf = shelves_[i];
        by_id_[shelf.id] = i;

        IndexedEntry e;
        e.idx = i;
        e.floor_ft = shelf.floor_msl_ft;
        e.ceil_ft = shelf.ceiling_msl_ft;
        e.floor_is_surface = shelf.floor_is_surface;
        e.az_start = shelf.azimuth_start_deg;
        e.az_end = shelf.azimuth_end_deg;

        if (!shelf.polygon_latlon.empty()) {
            e.c_lat = (shelf.center_lat_deg != 0.0) ? shelf.center_lat_deg : shelf.polygon_latlon[0].lat_deg;
            e.c_lon = (shelf.center_lon_deg != 0.0) ? shelf.center_lon_deg : shelf.polygon_latlon[0].lon_deg;
            const auto [mlat, mlon] = wgs84_deg_to_m_scales(e.c_lat);
            e.m_lat = mlat;
            e.m_lon = mlon;
            e.min_lat = std::numeric_limits<double>::infinity();
            e.max_lat = -std::numeric_limits<double>::infinity();
            e.min_lon = std::numeric_limits<double>::infinity();
            e.max_lon = -std::numeric_limits<double>::infinity();
            for (const auto& p : shelf.polygon_latlon) {
                e.poly_en.push_back(latlon_to_enu_m(p.lat_deg, p.lon_deg, e.c_lat, e.c_lon));
                e.min_lat = std::min(e.min_lat, p.lat_deg);
                e.max_lat = std::max(e.max_lat, p.lat_deg);
                e.min_lon = std::min(e.min_lon, p.lon_deg);
                e.max_lon = std::max(e.max_lon, p.lon_deg);
            }
        } else {
            e.c_lat = shelf.center_lat_deg;
            e.c_lon = shelf.center_lon_deg;
            const auto [mlat, mlon] = wgs84_deg_to_m_scales(e.c_lat);
            e.m_lat = mlat;
            e.m_lon = mlon;
            e.inner_m = shelf.inner_radius_nm * M_PER_NM;
            e.outer_m = shelf.outer_radius_nm * M_PER_NM;
            const double dlat_b = (e.outer_m / e.m_lat) + 1e-5;
            const double dlon_b = (e.outer_m / std::max(1.0, e.m_lon)) + 1e-5;
            e.min_lat = e.c_lat - dlat_b;
            e.max_lat = e.c_lat + dlat_b;
            e.min_lon = e.c_lon - dlon_b;
            e.max_lon = e.c_lon + dlon_b;
        }
        entries_.push_back(std::move(e));
        by_class_[shelf.airspace_class].push_back(i);
    }
}

const AirspaceShelf* AirspaceCatalog::get(const std::string& shelf_id) const {
    auto it = by_id_.find(shelf_id);
    if (it == by_id_.end()) {
        return nullptr;
    }
    return &shelves_[it->second];
}

std::vector<const AirspaceShelf*> AirspaceCatalog::shelves_at(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double lateral_pad_m,
    double vertical_pad_ft) const {
    std::vector<const AirspaceShelf*> hits;
    double dlat_pad = 0.0;
    double dlon_pad = 0.0;
    if (lateral_pad_m > 0.0) {
        dlat_pad = (lateral_pad_m / 110500.0) + 1e-5;
        const double cos_lat = std::max(0.2, std::cos(lat_deg * DEG_TO_RAD));
        dlon_pad = (lateral_pad_m / (111320.0 * cos_lat)) + 1e-5;
    }

    for (const auto& e : entries_) {
        if (alt_msl_ft > e.ceil_ft + vertical_pad_ft) continue;
        if (!e.floor_is_surface && alt_msl_ft < e.floor_ft - vertical_pad_ft) continue;
        if (lat_deg < e.min_lat - dlat_pad || lat_deg > e.max_lat + dlat_pad ||
            lon_deg < e.min_lon - dlon_pad || lon_deg > e.max_lon + dlon_pad) {
            continue;
        }

        double dlon = lon_deg - e.c_lon;
        if (dlon >= 180.0 || dlon < -180.0) {
            dlon = wrap_180(dlon);
        }
        const double e_m = dlon * e.m_lon;
        const double n_m = (lat_deg - e.c_lat) * e.m_lat;

        if (!e.poly_en.empty()) {
            if (point_in_polygon_2d(e_m, n_m, e.poly_en, lateral_pad_m)) {
                hits.push_back(&shelves_[e.idx]);
            }
            continue;
        }

        const double r2 = e_m * e_m + n_m * n_m;
        const double outer_lim = e.outer_m + lateral_pad_m + 1e-6;
        if (r2 > outer_lim * outer_lim) continue;
        const double inner_lim = (e.inner_m - lateral_pad_m) - 1e-6;
        if (inner_lim > 0.0 && r2 < inner_lim * inner_lim) continue;

        if (!e.az_start.has_value() || !e.az_end.has_value() || r2 < 1e-6) {
            hits.push_back(&shelves_[e.idx]);
            continue;
        }
        const double az = wrap_360(std::atan2(e_m, n_m) * RAD_TO_DEG);
        if (lateral_pad_m <= 0.0) {
            if (azimuth_in_arc(az, *e.az_start, *e.az_end)) {
                hits.push_back(&shelves_[e.idx]);
            }
        } else {
            const double span = wrap_360(*e.az_end - *e.az_start);
            const double r_m = std::sqrt(r2);
            const double ang_pad_deg = (lateral_pad_m / std::max(400.0, r_m)) * RAD_TO_DEG;
            if (span + 2.0 * ang_pad_deg >= 359.5 ||
                azimuth_in_arc(az, wrap_360(*e.az_start - ang_pad_deg), wrap_360(*e.az_end + ang_pad_deg))) {
                hits.push_back(&shelves_[e.idx]);
            }
        }
    }
    return hits;
}

const AirspaceShelf* AirspaceCatalog::highest_class_at(
    double lat_deg, double lon_deg, double alt_msl_ft) const {
    const auto hits = shelves_at(lat_deg, lon_deg, alt_msl_ft);
    if (hits.empty()) {
        return nullptr;
    }
    const AirspaceShelf* best = hits[0];
    for (const auto* s : hits) {
        if (class_priority(s->airspace_class) > class_priority(best->airspace_class)) {
            best = s;
        }
    }
    return best;
}

bool AirspaceCatalog::is_shelf_forbidden(
    const AirspaceShelf& shelf,
    bool avoid_class_b,
    bool avoid_class_c,
    const std::unordered_set<std::string>& cleared_upper) {
    if (shelf.airspace_class == AirspaceClass::RESTRICTED) {
        return true;
    }
    if (shelf.airspace_class == AirspaceClass::B) {
        if (!avoid_class_b) return false;
        return cleared_upper.count(upper_copy(shelf.primary_icao.value_or(""))) == 0;
    }
    if (shelf.airspace_class == AirspaceClass::C) {
        if (!avoid_class_c) return false;
        return cleared_upper.count(upper_copy(shelf.primary_icao.value_or(""))) == 0;
    }
    return false;
}

std::vector<const AirspaceShelf*> AirspaceCatalog::segment_penetrations(
    double lat1_deg,
    double lon1_deg,
    double alt1_msl_ft,
    double lat2_deg,
    double lon2_deg,
    double alt2_msl_ft,
    bool avoid_class_b,
    bool avoid_class_c,
    const std::unordered_set<std::string>& cleared_icaos,
    int samples,
    double lateral_pad_m,
    double vertical_pad_ft) const {
    std::unordered_set<std::string> cleared_upper;
    for (const auto& c : cleared_icaos) {
        cleared_upper.insert(upper_copy(c));
    }
    std::vector<const AirspaceShelf*> hits;
    for (const auto& shelf : shelves_) {
        if (!is_shelf_forbidden(shelf, avoid_class_b, avoid_class_c, cleared_upper)) {
            continue;
        }
        if (shelf.segment_penetrates_3d(
                lat1_deg, lon1_deg, alt1_msl_ft,
                lat2_deg, lon2_deg, alt2_msl_ft,
                samples, lateral_pad_m, vertical_pad_ft)) {
            hits.push_back(&shelf);
        }
    }
    return hits;
}

double AirspaceCatalog::min_distance_to_class_m(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    AirspaceClass airspace_class) const noexcept {
    auto it = by_class_.find(airspace_class);
    if (it == by_class_.end() || it->second.empty()) {
        return std::numeric_limits<double>::infinity();
    }
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t idx : it->second) {
        const auto& e = entries_[idx];
        const auto& shelf = shelves_[idx];
        if (alt_msl_ft > e.ceil_ft) continue;
        if (!e.floor_is_surface && alt_msl_ft < e.floor_ft) continue;
        double d = 0.0;
        if (e.poly_en.empty() && (!e.az_start.has_value() || !e.az_end.has_value())) {
            double dlon = lon_deg - e.c_lon;
            if (dlon >= 180.0 || dlon < -180.0) {
                dlon = wrap_180(dlon);
            }
            const double r_m = std::hypot(dlon * e.m_lon, (lat_deg - e.c_lat) * e.m_lat);
            if (r_m < e.inner_m) {
                d = e.inner_m - r_m;
            } else if (r_m > e.outer_m) {
                d = r_m - e.outer_m;
            } else {
                return 0.0;
            }
        } else {
            d = shelf.horizontal_distance_m(lat_deg, lon_deg);
            if (d <= 0.0) {
                return 0.0;
            }
        }
        if (d < best) {
            best = d;
        }
    }
    return best;
}

nlohmann::json AirspaceCatalog::to_json() const {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& s : shelves_) {
        arr.push_back(s.to_json());
    }
    return arr;
}

AirspaceCatalog build_norcal_airspace(const std::map<std::string, Airport>& airports) {
    std::vector<AirspaceShelf> shelves;

    // 1. KSFO Class B Multi-Tier Wedding Cake (7 tiers)
    if (auto it = airports.find("KSFO"); it != airports.end()) {
        const double slat = it->second.ref_lat_deg;
        const double slon = it->second.ref_lon_deg;
        shelves.push_back(AirspaceShelf{
            "SFO_B_SFC", "San Francisco Class B Surface Core", AirspaceClass::B, "KSFO",
            0.0, 10000.0, true, slat, slon, 0.0, 7.0, std::nullopt, std::nullopt, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_1500_BAY_N", "San Francisco Class B 1500 Bay/North", AirspaceClass::B, "KSFO",
            1500.0, 10000.0, false, slat, slon, 7.0, 10.0, 270.0, 115.0, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_2500_SQL", "San Francisco Class B 2500 San Carlos Cutout", AirspaceClass::B, "KSFO",
            2500.0, 10000.0, false, slat, slon, 7.0, 10.0, 115.0, 165.0, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_4000_COAST", "San Francisco Class B 4000 Santa Cruz Mtns / Pacific Coast", AirspaceClass::B, "KSFO",
            4000.0, 10000.0, false, slat, slon, 7.0, 15.0, 165.0, 270.0, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_3000", "San Francisco Class B 3000 Bay/Inland", AirspaceClass::B, "KSFO",
            3000.0, 10000.0, false, slat, slon, 10.0, 15.0, 270.0, 165.0, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_4000_OUTER", "San Francisco Class B 4000 Outer Ring", AirspaceClass::B, "KSFO",
            4000.0, 10000.0, false, slat, slon, 15.0, 20.0, std::nullopt, std::nullopt, {},
        });
        shelves.push_back(AirspaceShelf{
            "SFO_B_6000_OUTER", "San Francisco Class B 6000 Outer Ring", AirspaceClass::B, "KSFO",
            6000.0, 10000.0, false, slat, slon, 20.0, 25.0, std::nullopt, std::nullopt, {},
        });
    }

    // 2. Four Class C Two-Tier Shelves: KOAK, KSJC, KMRY, KRNO
    struct ClassCSpec {
        const char* icao;
        const char* label;
        double ceil_ft;
        double outer_floor_ft;
    };
    static constexpr ClassCSpec kClassCSpecs[] = {
        {"KOAK", "Oakland", 4000.0, 1500.0},
        {"KSJC", "San Jose", 4000.0, 1500.0},
        {"KMRY", "Monterey", 4300.0, 1500.0},
        {"KRNO", "Reno-Tahoe", 8400.0, 5700.0},
    };
    for (const auto& spec : kClassCSpecs) {
        auto it = airports.find(spec.icao);
        if (it == airports.end()) continue;
        const auto& ap = it->second;
        shelves.push_back(AirspaceShelf{
            std::string(spec.icao) + "_C_SFC", std::string(spec.label) + " Class C Inner Core",
            AirspaceClass::C, std::string(spec.icao),
            0.0, spec.ceil_ft, true, ap.ref_lat_deg, ap.ref_lon_deg, 0.0, 5.0,
            std::nullopt, std::nullopt, {},
        });
        shelves.push_back(AirspaceShelf{
            std::string(spec.icao) + "_C_OUTER", std::string(spec.label) + " Class C Outer Shelf",
            AirspaceClass::C, std::string(spec.icao),
            spec.outer_floor_ft, spec.ceil_ft, false, ap.ref_lat_deg, ap.ref_lon_deg, 5.0, 10.0,
            std::nullopt, std::nullopt, {},
        });
    }

    // 3. Three Active Restricted Areas
    shelves.push_back(AirspaceShelf{
        "R-2531", "R-2531 Lawrence Livermore Site 300", AirspaceClass::RESTRICTED, std::nullopt,
        0.0, 6000.0, true, 37.6380, -121.5030, 0.0, 2.6, std::nullopt, std::nullopt, {},
    });
    shelves.push_back(AirspaceShelf{
        "R-2513", "R-2513 Fort Hunter Liggett North", AirspaceClass::RESTRICTED, std::nullopt,
        0.0, 14000.0, true, 36.2600, -121.2400, 0.0, 5.0, std::nullopt, std::nullopt, {},
    });
    shelves.push_back(AirspaceShelf{
        "R-4803N", "R-4803N Washoe / Nevada Range West", AirspaceClass::RESTRICTED, std::nullopt,
        0.0, 15000.0, true, 39.6800, -119.5800, 0.0, 4.0, std::nullopt, std::nullopt, {},
    });

    return AirspaceCatalog(std::move(shelves));
}

}  // namespace leftseat::chart
