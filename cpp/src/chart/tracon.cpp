#include "leftseat/chart/tracon.hpp"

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

RadioFacility parse_tracon_facility_type(const std::string& s) {
    const std::string u = upper_copy(s);
    if (u == "CENTER") return RadioFacility::CENTER;
    if (u == "APPROACH") return RadioFacility::APPROACH;
    throw std::runtime_error("Unknown TraconSector facility_type: " + s);
}

bool point_in_polygon_latlon(LatLon pos, const std::vector<LatLon>& polygon) noexcept {
    const std::size_t n = polygon.size();
    if (n < 3) return false;
    bool inside = false;
    std::size_t j = n - 1;
    for (std::size_t i = 0; i < n; ++i) {
        const double yi = polygon[i].lat_deg;
        const double xi = polygon[i].lon_deg;
        const double yj = polygon[j].lat_deg;
        const double xj = polygon[j].lon_deg;
        if (((yi > pos.lat_deg) != (yj > pos.lat_deg)) &&
            (pos.lon_deg < (xj - xi) * (pos.lat_deg - yi) / ((yj - yi) + 1e-15) + xi)) {
            inside = !inside;
        }
        j = i;
    }
    return inside;
}

double min_distance_to_polygon_edge_m(LatLon pos, const std::vector<LatLon>& polygon) noexcept {
    const auto [m_lat, m_lon] = wgs84_deg_to_m_scales(pos.lat_deg);
    double best_d2 = std::numeric_limits<double>::infinity();
    const std::size_t n = polygon.size();
    for (std::size_t i = 0; i < n; ++i) {
        const auto& p1 = polygon[i];
        const auto& p2 = polygon[(i + 1) % n];
        const double x1 = (p1.lon_deg - pos.lon_deg) * m_lon;
        const double y1 = (p1.lat_deg - pos.lat_deg) * m_lat;
        const double x2 = (p2.lon_deg - pos.lon_deg) * m_lon;
        const double y2 = (p2.lat_deg - pos.lat_deg) * m_lat;
        const double dx = x2 - x1;
        const double dy = y2 - y1;
        const double len2 = dx * dx + dy * dy;
        double d2 = 0.0;
        if (len2 <= 1e-9) {
            d2 = x1 * x1 + y1 * y1;
        } else {
            const double t = std::clamp(-(x1 * dx + y1 * dy) / len2, 0.0, 1.0);
            const double qx = x1 + t * dx;
            const double qy = y1 + t * dy;
            d2 = qx * qx + qy * qy;
        }
        if (d2 < best_d2) {
            best_d2 = d2;
        }
    }
    return std::sqrt(best_d2);
}

TraconSector make_sector(
    std::string id,
    std::string name,
    std::string facility_callsign,
    RadioFacility facility_type,
    double freq_mhz,
    std::vector<double> alt_freqs_mhz,
    std::vector<std::string> airports,
    std::vector<LatLon> polygon_latlon,
    double base_mva_ft,
    bool is_mountainous = false) {
    for (auto& a : airports) {
        a = upper_copy(std::move(a));
    }
    double sum_lat = 0.0;
    double sum_lon = 0.0;
    double min_lat = std::numeric_limits<double>::infinity();
    double max_lat = -std::numeric_limits<double>::infinity();
    double min_lon = std::numeric_limits<double>::infinity();
    double max_lon = -std::numeric_limits<double>::infinity();
    for (const auto& p : polygon_latlon) {
        sum_lat += p.lat_deg;
        sum_lon += p.lon_deg;
        min_lat = std::min(min_lat, p.lat_deg);
        max_lat = std::max(max_lat, p.lat_deg);
        min_lon = std::min(min_lon, p.lon_deg);
        max_lon = std::max(max_lon, p.lon_deg);
    }
    const double n = static_cast<double>(std::max<std::size_t>(1, polygon_latlon.size()));
    return TraconSector{
        std::move(id), std::move(name), std::move(facility_callsign), facility_type,
        freq_mhz, std::move(alt_freqs_mhz), std::move(airports), std::move(polygon_latlon),
        base_mva_ft, is_mountainous, sum_lat / n, sum_lon / n,
        min_lat, max_lat, min_lon, max_lon,
    };
}

}  // namespace

bool TraconSector::contains(LatLon pos) const noexcept {
    if (pos.lat_deg < min_lat || pos.lat_deg > max_lat ||
        pos.lon_deg < min_lon || pos.lon_deg > max_lon) {
        return false;
    }
    return point_in_polygon_latlon(pos, polygon_latlon);
}

bool TraconSector::matches_frequency(double freq_mhz_q, double tol_mhz) const noexcept {
    if (std::abs(freq_mhz_q - freq_mhz) <= tol_mhz) {
        return true;
    }
    for (double af : alt_freqs_mhz) {
        if (std::abs(freq_mhz_q - af) <= tol_mhz) {
            return true;
        }
    }
    return false;
}

double TraconSector::distance_to_boundary_nm(LatLon pos) const noexcept {
    return min_distance_to_polygon_edge_m(pos, polygon_latlon) / M_PER_NM;
}

nlohmann::json TraconSector::to_json() const {
    nlohmann::json poly_j = nlohmann::json::array();
    for (const auto& p : polygon_latlon) {
        poly_j.push_back({p.lat_deg, p.lon_deg});
    }
    return nlohmann::json{
        {"id", id},
        {"name", name},
        {"facility_callsign", facility_callsign},
        {"facility_type", radio_facility_to_string(facility_type)},
        {"freq_mhz", freq_mhz},
        {"alt_freqs_mhz", alt_freqs_mhz},
        {"airports", airports},
        {"polygon", std::move(poly_j)},
        {"base_mva_ft", base_mva_ft},
        {"is_mountainous", is_mountainous},
        {"centroid_lat_deg", centroid_lat_deg},
        {"centroid_lon_deg", centroid_lon_deg},
    };
}

TraconSector TraconSector::from_json(const nlohmann::json& j) {
    std::vector<LatLon> poly;
    if (j.contains("polygon") && j.at("polygon").is_array()) {
        for (const auto& p : j.at("polygon")) {
            poly.push_back({p.at(0).get<double>(), p.at(1).get<double>()});
        }
    }
    return make_sector(
        j.at("id").get<std::string>(),
        j.at("name").get<std::string>(),
        j.at("facility_callsign").get<std::string>(),
        parse_tracon_facility_type(j.at("facility_type").get<std::string>()),
        j.at("freq_mhz").get<double>(),
        j.value("alt_freqs_mhz", std::vector<double>{}),
        j.value("airports", std::vector<std::string>{}),
        std::move(poly),
        j.at("base_mva_ft").get<double>(),
        (j.contains("is_mountainous") && j.at("is_mountainous").is_boolean())
            ? j.at("is_mountainous").get<bool>()
            : false);
}

TraconSectorCatalog::TraconSectorCatalog(std::vector<TraconSector> sectors)
    : sectors_(std::move(sectors)) {
    for (std::size_t i = 0; i < sectors_.size(); ++i) {
        by_id_[sectors_[i].id] = i;
        for (const auto& icao : sectors_[i].airports) {
            by_airport_[upper_copy(icao)] = i;
        }
    }
}

const TraconSector* TraconSectorCatalog::get(const std::string& sector_id) const {
    auto it = by_id_.find(sector_id);
    if (it == by_id_.end()) return nullptr;
    return &sectors_[it->second];
}

std::uint8_t TraconSectorCatalog::sector_enum(const std::string& sector_id) const noexcept {
    auto it = by_id_.find(sector_id);
    if (it == by_id_.end()) return 0u;
    return static_cast<std::uint8_t>(it->second + 1u);  // 1..8 per SPEC.md §1.4
}

const TraconSector& TraconSectorCatalog::sector_at(LatLon pos) const {
    if (sectors_.empty()) {
        throw std::runtime_error("TraconSectorCatalog is empty");
    }
    for (const auto& sec : sectors_) {
        if (sec.contains(pos)) {
            return sec;
        }
    }
    const TraconSector* best = &sectors_[0];
    double best_d = distance_m(pos, LatLon{best->centroid_lat_deg, best->centroid_lon_deg});
    for (std::size_t i = 1; i < sectors_.size(); ++i) {
        const double d = distance_m(
            pos, LatLon{sectors_[i].centroid_lat_deg, sectors_[i].centroid_lon_deg});
        if (d < best_d) {
            best_d = d;
            best = &sectors_[i];
        }
    }
    return *best;
}

const TraconSector& TraconSectorCatalog::sector_at_with_hysteresis(
    LatLon pos,
    const std::string& current_sector_id,
    double hysteresis_nm) const {
    const TraconSector& raw = sector_at(pos);
    if (current_sector_id.empty() || current_sector_id == raw.id) {
        return raw;
    }
    const TraconSector* cur = get(current_sector_id);
    if (cur == nullptr) {
        return raw;
    }
    if (raw.distance_to_boundary_nm(pos) < hysteresis_nm) {
        return *cur;
    }
    return raw;
}

const TraconSector* TraconSectorCatalog::sector_for_frequency(
    double freq_mhz, LatLon pos, double tol_mhz) const {
    std::vector<const TraconSector*> matches;
    for (const auto& s : sectors_) {
        if (s.matches_frequency(freq_mhz, tol_mhz)) {
            matches.push_back(&s);
        }
    }
    if (matches.empty()) return nullptr;
    if (matches.size() == 1) return matches[0];
    for (const auto* s : matches) {
        if (s->contains(pos)) return s;
    }
    const TraconSector* best = matches[0];
    double best_d = distance_m(pos, LatLon{best->centroid_lat_deg, best->centroid_lon_deg});
    for (std::size_t i = 1; i < matches.size(); ++i) {
        const double d = distance_m(
            pos, LatLon{matches[i]->centroid_lat_deg, matches[i]->centroid_lon_deg});
        if (d < best_d) {
            best_d = d;
            best = matches[i];
        }
    }
    return best;
}

const TraconSector& TraconSectorCatalog::sector_for_airport(const std::string& icao) const {
    auto it = by_airport_.find(upper_copy(icao));
    if (it != by_airport_.end()) {
        return sectors_[it->second];
    }
    return sectors_.at(0);
}

double TraconSectorCatalog::minimum_vectoring_altitude_ft(
    const TraconSector& sector,
    LatLon pos,
    const TerrainGrid* terrain) const noexcept {
    double mva = sector.base_mva_ft;
    if (terrain != nullptr) {
        double max_terr_ft = terrain->elevation_ft(pos);
        const LatLonRef origin(pos);
        for (double radius_nm : {1.5, 3.0}) {
            const double r_m = radius_nm * M_PER_NM;
            for (int az_deg = 0; az_deg < 360; az_deg += 45) {
                const double rad = static_cast<double>(az_deg) * DEG_TO_RAD;
                const LatLon s = enu_to_latlon(
                    EnuCoord{r_m * std::sin(rad), r_m * std::cos(rad)}, origin);
                const double e_ft = terrain->elevation_ft(s);
                if (e_ft > max_terr_ft) {
                    max_terr_ft = e_ft;
                }
            }
        }
        const double buffer_ft = sector.is_mountainous ? 2000.0 : 1000.0;
        mva = std::max(mva, max_terr_ft + buffer_ft);
    }
    return std::ceil(mva / 100.0) * 100.0;
}

nlohmann::json TraconSectorCatalog::to_json() const {
    nlohmann::json arr = nlohmann::json::array();
    for (const auto& s : sectors_) arr.push_back(s.to_json());
    return arr;
}

TraconSectorCatalog build_norcal_tracon_catalog() {
    std::vector<TraconSector> sectors = {
        make_sector(
            "NCT_PENINSULA",
            "NorCal Approach (Peninsula / SF West)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            135.65,
            {135.10},
            {"KSFO", "KSQL", "KHAF"},
            {
                {38.08, -123.30}, {38.08, -122.32}, {37.65, -122.30},
                {37.54, -122.222}, {37.48, -122.18}, {37.15, -122.18}, {37.15, -123.30},
            },
            2600.0, false),
        make_sector(
            "NCT_SOUTH_BAY",
            "NorCal Approach (South Bay / San Jose)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            120.10,
            {},
            {"KPAO", "KSJC", "KRHV", "1C9"},
            {
                {37.54, -122.222}, {37.54, -121.55}, {37.15, -121.55},
                {37.15, -121.25}, {36.20, -121.25}, {36.20, -121.62},
                {37.15, -121.62}, {37.15, -122.18}, {37.48, -122.18},
            },
            2200.0, false),
        make_sector(
            "NCT_EAST_BAY",
            "NorCal Approach (East Bay / Tri-Valley)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            125.35,
            {119.90},
            {"KOAK", "KHWD", "KLVK", "KCCR"},
            {
                {38.08, -122.32}, {38.08, -121.55}, {37.54, -121.55},
                {37.54, -122.222}, {37.65, -122.30},
            },
            2500.0, false),
        make_sector(
            "NCT_NORTH_BAY",
            "NorCal Approach (Marin / Wine Country)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            127.80,
            {},
            {"KDVO", "KAPC", "KSTS"},
            {
                {39.80, -123.30}, {39.80, -122.00}, {38.08, -122.00}, {38.08, -123.30},
            },
            2800.0, false),
        make_sector(
            "NCT_MONTEREY",
            "NorCal Approach (Monterey Bay)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            127.15,
            {},
            {"KMRY", "KWVI"},
            {
                {37.15, -123.30}, {37.15, -121.62}, {36.20, -121.62}, {36.20, -123.30},
            },
            2600.0, false),
        make_sector(
            "NCT_VALLEY",
            "NorCal Approach (San Joaquin / Gold Country)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            125.10,
            {},
            {"KSCK", "KMOD", "O22"},
            {
                {38.08, -121.55}, {38.08, -120.32}, {36.20, -120.32},
                {36.20, -121.25}, {37.15, -121.25}, {37.15, -121.55},
            },
            2000.0, false),
        make_sector(
            "NCT_SACRAMENTO",
            "NorCal Approach (Sacramento / Foothills)",
            "NORCAL APPROACH",
            RadioFacility::APPROACH,
            125.40,
            {127.40},
            {"KSAC", "KPVF", "KGOO"},
            {
                {39.80, -122.00}, {39.80, -120.32}, {38.08, -120.32}, {38.08, -122.00},
            },
            2200.0, false),
        make_sector(
            "ZOA_SIERRA_RENO",
            "Oakland Center / Reno Approach (High Sierra & Tahoe)",
            "OAKLAND CENTER",
            RadioFacility::CENTER,
            127.95,
            {119.20},
            {"KTVL", "KTRK", "KRNO"},
            {
                {39.80, -120.32}, {39.80, -119.50}, {36.20, -119.50}, {36.20, -120.32},
            },
            8500.0, true),
    };
    return TraconSectorCatalog(std::move(sectors));
}

}  // namespace leftseat::chart
