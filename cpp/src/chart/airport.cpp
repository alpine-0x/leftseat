#include "leftseat/chart/airport.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <queue>
#include <stdexcept>

namespace leftseat::chart {
namespace {

std::string trim_upper(std::string s) {
    auto is_ws = [](unsigned char c) { return std::isspace(c) != 0; };
    while (!s.empty() && is_ws(static_cast<unsigned char>(s.front()))) {
        s.erase(s.begin());
    }
    while (!s.empty() && is_ws(static_cast<unsigned char>(s.back()))) {
        s.pop_back();
    }
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::filesystem::path resolve_airports_dir(const std::filesystem::path& data_dir) {
    if (std::filesystem::exists(data_dir / "KPAO.json")) {
        return data_dir;
    }
    if (std::filesystem::exists(data_dir / "airports")) {
        return data_dir / "airports";
    }
    return data_dir / "airports";
}

}  // namespace

const char* precip_type_to_string(PrecipType t) noexcept {
    switch (t) {
        case PrecipType::NONE: return "NONE";
        case PrecipType::DRIZZLE: return "DRIZZLE";
        case PrecipType::RAIN: return "RAIN";
        case PrecipType::HEAVY_RAIN: return "HEAVY_RAIN";
        case PrecipType::SNOW: return "SNOW";
        case PrecipType::SLEET: return "SLEET";
        case PrecipType::FREEZING_RAIN: return "FREEZING_RAIN";
        case PrecipType::THUNDERSTORM_HAIL: return "THUNDERSTORM_HAIL";
    }
    return "NONE";
}

const char* surface_contamination_to_string(SurfaceContamination c) noexcept {
    switch (c) {
        case SurfaceContamination::DRY: return "DRY";
        case SurfaceContamination::WET: return "WET";
        case SurfaceContamination::STANDING_WATER: return "STANDING_WATER";
        case SurfaceContamination::SLUSH: return "SLUSH";
        case SurfaceContamination::COMPACTED_SNOW: return "COMPACTED_SNOW";
        case SurfaceContamination::DRY_SNOW: return "DRY_SNOW";
        case SurfaceContamination::ICE: return "ICE";
        case SurfaceContamination::WET_ICE: return "WET_ICE";
    }
    return "DRY";
}

SurfaceFrictionProfile resolve_surface_friction(
    SurfaceType surface,
    SurfaceContamination contam,
    double groundspeed_kt,
    double tire_pressure_psi) {
    const std::string s(to_string(surface));
    const std::string c_str = surface_contamination_to_string(contam);
    const std::uint8_t rcc = surface_contamination_rcc(contam);

    if (surface == SurfaceType::TURF || surface == SurfaceType::GRASS ||
        surface == SurfaceType::PASTURE || surface == SurfaceType::MEADOW ||
        surface == SurfaceType::AG_FIELD) {
        switch (contam) {
            case SurfaceContamination::DRY:
                return {s + "_DRY", 0.058, 0.52, 0.36, 0.03, true, rcc};
            case SurfaceContamination::WET:
                return {s + "_WET", 0.078, 0.34, 0.24, 0.04, true, rcc};
            case SurfaceContamination::STANDING_WATER:
                return {s + "_STANDING_WATER", 0.105, 0.24, 0.16, 0.05, true, rcc};
            case SurfaceContamination::SLUSH:
                return {s + "_SLUSH", 0.115, 0.20, 0.14, 0.05, true, rcc};
            case SurfaceContamination::COMPACTED_SNOW:
                return {s + "_COMPACTED_SNOW", 0.072, 0.26, 0.18, 0.04, true, rcc};
            case SurfaceContamination::DRY_SNOW:
                return {s + "_DRY_SNOW", 0.092, 0.24, 0.17, 0.045, true, rcc};
            case SurfaceContamination::ICE:
                return {s + "_ICE", 0.045, 0.12, 0.08, 0.035, true, rcc};
            case SurfaceContamination::WET_ICE:
                return {s + "_WET_ICE", 0.042, 0.06, 0.04, 0.035, true, rcc};
        }
    }
    if (surface == SurfaceType::GRAVEL || surface == SurfaceType::DIRT ||
        surface == SurfaceType::DIRT_LEVEE) {
        switch (contam) {
            case SurfaceContamination::DRY:
                return {s + "_DRY", 0.048, 0.55, 0.38, 0.04, true, rcc};
            case SurfaceContamination::WET:
                return {s + "_WET", 0.064, 0.36, 0.25, 0.04, true, rcc};
            case SurfaceContamination::STANDING_WATER:
                return {s + "_STANDING_WATER", 0.088, 0.25, 0.17, 0.05, true, rcc};
            case SurfaceContamination::SLUSH:
                return {s + "_SLUSH", 0.098, 0.21, 0.15, 0.05, true, rcc};
            case SurfaceContamination::COMPACTED_SNOW:
                return {s + "_COMPACTED_SNOW", 0.060, 0.27, 0.19, 0.04, true, rcc};
            case SurfaceContamination::DRY_SNOW:
                return {s + "_DRY_SNOW", 0.078, 0.25, 0.18, 0.045, true, rcc};
            case SurfaceContamination::ICE:
                return {s + "_ICE", 0.038, 0.12, 0.08, 0.04, true, rcc};
            case SurfaceContamination::WET_ICE:
                return {s + "_WET_ICE", 0.035, 0.06, 0.04, 0.04, true, rcc};
        }
    }

    // Paved surfaces: ASPHALT, CONCRETE, HIGHWAY (with Horne dynamic tire hydroplaning)
    double roll_mu = 0.020;
    double stat_mu = 0.80;
    double dyn_mu = 0.50;
    double bump = 0.00;
    switch (contam) {
        case SurfaceContamination::DRY:
            roll_mu = 0.020;
            stat_mu = 0.80;
            dyn_mu = 0.50;
            break;
        case SurfaceContamination::WET:
            roll_mu = 0.024;
            stat_mu = 0.42;
            dyn_mu = 0.28;
            break;
        case SurfaceContamination::STANDING_WATER:
            roll_mu = 0.038;
            stat_mu = 0.34;
            dyn_mu = 0.22;
            bump = 0.005;
            break;
        case SurfaceContamination::SLUSH:
            roll_mu = 0.068;
            stat_mu = 0.22;
            dyn_mu = 0.15;
            bump = 0.010;
            break;
        case SurfaceContamination::COMPACTED_SNOW:
            roll_mu = 0.034;
            stat_mu = 0.28;
            dyn_mu = 0.20;
            bump = 0.015;
            break;
        case SurfaceContamination::DRY_SNOW:
            roll_mu = 0.052;
            stat_mu = 0.26;
            dyn_mu = 0.18;
            bump = 0.020;
            break;
        case SurfaceContamination::ICE:
            roll_mu = 0.018;
            stat_mu = 0.12;
            dyn_mu = 0.08;
            bump = 0.005;
            break;
        case SurfaceContamination::WET_ICE:
            roll_mu = 0.016;
            stat_mu = 0.06;
            dyn_mu = 0.04;
            bump = 0.005;
            break;
    }

    if (contam == SurfaceContamination::STANDING_WATER || contam == SurfaceContamination::SLUSH) {
        const double p_psi = std::max(10.0, tire_pressure_psi);
        const double vp_kt = 9.0 * std::sqrt(p_psi);
        const double vg_kt = std::max(0.0, groundspeed_kt);
        const double f_hydro = std::clamp((vg_kt - 0.72 * vp_kt) / (0.38 * vp_kt), 0.0, 1.0);
        stat_mu = (1.0 - f_hydro) * stat_mu + f_hydro * 0.05;
        dyn_mu = (1.0 - f_hydro) * dyn_mu + f_hydro * 0.04;
    }

    return {s + "_" + c_str, roll_mu, stat_mu, dyn_mu, bump, false, rcc};
}

const char* node_type_to_string(NodeType t) noexcept {
    switch (t) {
        case NodeType::PARKING: return "PARKING";
        case NodeType::TAXIWAY: return "TAXIWAY";
        case NodeType::RUNUP_PAD: return "RUNUP_PAD";
        case NodeType::HOLD_SHORT: return "HOLD_SHORT";
        case NodeType::RUNWAY_ENTRY: return "RUNWAY_ENTRY";
        case NodeType::RUNWAY_EXIT: return "RUNWAY_EXIT";
        case NodeType::RUNWAY_THRESHOLD: return "RUNWAY_THRESHOLD";
    }
    return "TAXIWAY";
}

NodeType node_type_from_string(const std::string& s) {
    const std::string u = trim_upper(s);
    if (u == "PARKING") return NodeType::PARKING;
    if (u == "TAXIWAY") return NodeType::TAXIWAY;
    if (u == "RUNUP_PAD") return NodeType::RUNUP_PAD;
    if (u == "HOLD_SHORT") return NodeType::HOLD_SHORT;
    if (u == "RUNWAY_ENTRY") return NodeType::RUNWAY_ENTRY;
    if (u == "RUNWAY_EXIT") return NodeType::RUNWAY_EXIT;
    if (u == "RUNWAY_THRESHOLD") return NodeType::RUNWAY_THRESHOLD;
    throw std::runtime_error("Unknown AirportNode NodeType: " + s);
}

nlohmann::json AirportNode::to_json() const {
    return nlohmann::json{
        {"id", id},
        {"node_type", node_type_to_string(node_type)},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"heading_deg", heading_deg.has_value() ? nlohmann::json(*heading_deg) : nlohmann::json(nullptr)},
        {"name", name},
        {"runway_id", runway_id.has_value() ? nlohmann::json(*runway_id) : nlohmann::json(nullptr)},
    };
}

AirportNode AirportNode::from_json(const nlohmann::json& j) {
    AirportNode n;
    n.id = j.at("id").get<std::string>();
    n.node_type = node_type_from_string(j.at("node_type").get<std::string>());
    n.lat_deg = j.at("lat_deg").get<double>();
    n.lon_deg = j.at("lon_deg").get<double>();
    if (j.contains("heading_deg") && !j.at("heading_deg").is_null()) {
        n.heading_deg = j.at("heading_deg").get<double>();
    }
    n.name = j.value("name", std::string(""));
    if (j.contains("runway_id") && !j.at("runway_id").is_null()) {
        n.runway_id = j.at("runway_id").get<std::string>();
    }
    return n;
}

nlohmann::json TaxiwayEdge::to_json() const {
    return nlohmann::json{
        {"u", u},
        {"v", v},
        {"name", name},
        {"width_m", width_m},
        {"max_speed_kt", max_speed_kt},
        {"bidirectional", bidirectional},
        {"is_runway", is_runway},
    };
}

TaxiwayEdge TaxiwayEdge::from_json(const nlohmann::json& j) {
    TaxiwayEdge e;
    e.u = j.at("u").get<std::string>();
    e.v = j.at("v").get<std::string>();
    e.name = j.value("name", std::string(""));
    e.width_m = j.value("width_m", 12.0);
    e.max_speed_kt = j.value("max_speed_kt", 10.0);
    e.bidirectional = j.value("bidirectional", true);
    e.is_runway = j.value("is_runway", false);
    return e;
}

nlohmann::json PapiLights::to_json() const {
    return nlohmann::json{
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"glidepath_deg", glidepath_deg},
        {"side", to_string(side)},
        {"along_m", along_m},
    };
}

PapiLights PapiLights::from_json(const nlohmann::json& j) {
    PapiLights p;
    p.lat_deg = j.at("lat_deg").get<double>();
    p.lon_deg = j.at("lon_deg").get<double>();
    p.glidepath_deg = j.value("glidepath_deg", 3.0);
    p.side = from_string<LateralDirection>(j.value("side", std::string("LEFT")))
                 .value_or(LateralDirection::LEFT);
    p.along_m = j.value("along_m", 100.0);
    return p;
}

nlohmann::json RunwayThreshold::to_json() const {
    return nlohmann::json{
        {"id", id},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"elevation_ft", elevation_ft},
        {"heading_true_deg", heading_true_deg},
        {"heading_mag_deg", heading_mag_deg},
        {"displaced_m", displaced_m},
        {"papi", papi.has_value() ? papi->to_json() : nlohmann::json(nullptr)},
        {"ils", ils.has_value() ? ils->to_json() : nlohmann::json(nullptr)},
        {"traffic_pattern", to_string(traffic_pattern)},
    };
}

RunwayThreshold RunwayThreshold::from_json(const nlohmann::json& j) {
    RunwayThreshold t;
    t.id = j.at("id").get<std::string>();
    t.lat_deg = j.at("lat_deg").get<double>();
    t.lon_deg = j.at("lon_deg").get<double>();
    t.elevation_ft = j.at("elevation_ft").get<double>();
    t.heading_true_deg = j.at("heading_true_deg").get<double>();
    t.heading_mag_deg = j.at("heading_mag_deg").get<double>();
    t.displaced_m = j.value("displaced_m", 0.0);
    if (j.contains("papi") && !j.at("papi").is_null()) {
        t.papi = PapiLights::from_json(j.at("papi"));
    }
    if (j.contains("ils") && !j.at("ils").is_null()) {
        t.ils = IlsApproach::from_json(j.at("ils"));
    }
    t.traffic_pattern = from_string<LateralDirection>(
                            j.value("traffic_pattern", std::string("LEFT")))
                            .value_or(LateralDirection::LEFT);
    return t;
}

std::pair<const RunwayThreshold&, const RunwayThreshold&> Runway::get_end(
    std::string_view ident) const {
    if (ident == end_a.id) {
        return {end_a, end_b};
    }
    if (ident == end_b.id) {
        return {end_b, end_a};
    }
    throw std::out_of_range("Runway " + id + " has no end '" + std::string(ident) + "'");
}

RunwayLocalCoord Runway::local_frame(const LocalFrameQuery& query) const {
    const auto [thr, opp] = get_end(query.runway_ident);
    const double rlat = query.ref.has_value() ? query.ref->value.lat_deg : thr.lat_deg;
    const auto [m_lat, m_lon] = wgs84_deg_to_m_scales(rlat);
    const double pe = (query.pos.lon_deg - thr.lon_deg) * m_lon;
    const double pn = (query.pos.lat_deg - thr.lat_deg) * m_lat;
    const double de = (opp.lon_deg - thr.lon_deg) * m_lon;
    const double dn = (opp.lat_deg - thr.lat_deg) * m_lat;
    const double seg_len = std::hypot(de, dn);
    if (seg_len < 1e-9) {
        return {0.0, std::hypot(pe, pn)};
    }
    const double inv_len = 1.0 / seg_len;
    const double ue = de * inv_len;
    const double un = dn * inv_len;
    return {pe * ue + pn * un, pe * un - pn * ue};
}

EnuCoord Runway::enu_from_local(
    std::string_view runway_ident,
    RunwayLocalCoord local,
    std::optional<LatLonRef> ref) const {
    const auto [thr, _opp] = get_end(runway_ident);
    const LatLonRef origin = ref.value_or(LatLonRef(LatLon{thr.lat_deg, thr.lon_deg}));
    const auto e0n0 = latlon_to_enu_m(LatLon{thr.lat_deg, thr.lon_deg}, origin);
    const auto u = heading_to_unit_en(thr.heading_true_deg);
    const double re = u.north_m;
    const double rn = -u.east_m;
    return {
        e0n0.east_m + local.along_m * u.east_m + local.cross_m * re,
        e0n0.north_m + local.along_m * u.north_m + local.cross_m * rn,
    };
}

nlohmann::json Runway::to_json() const {
    return nlohmann::json{
        {"id", id},
        {"length_ft", length_ft},
        {"width_ft", width_ft},
        {"surface", to_string(surface)},
        {"end_a", end_a.to_json()},
        {"end_b", end_b.to_json()},
    };
}

Runway Runway::from_json(const nlohmann::json& j) {
    Runway r;
    r.id = j.at("id").get<std::string>();
    r.length_ft = j.at("length_ft").get<double>();
    r.width_ft = j.at("width_ft").get<double>();
    r.surface = from_string<SurfaceType>(j.value("surface", std::string("ASPHALT")))
                    .value_or(SurfaceType::ASPHALT);
    r.end_a = RunwayThreshold::from_json(j.at("end_a"));
    r.end_b = RunwayThreshold::from_json(j.at("end_b"));
    return r;
}

void Airport::rebuild_index() {
    const auto [m_rad, n_rad] = wgs84_radii(ref_lat_deg);
    m_per_deg_lat_ = DEG_TO_RAD * m_rad;
    m_per_deg_lon_ = DEG_TO_RAD * n_rad * std::cos(ref_lat_deg * DEG_TO_RAD);

    node_enu_.clear();
    adj_.clear();
    taxi_segs_.clear();
    all_segs_.clear();

    for (const auto& [nid, n] : nodes) {
        node_enu_[nid] = latlon_to_enu(LatLon{n.lat_deg, n.lon_deg});
        adj_[nid] = {};
    }

    for (const auto& edge : edges) {
        auto it_u = node_enu_.find(edge.u);
        auto it_v = node_enu_.find(edge.v);
        if (it_u == node_enu_.end() || it_v == node_enu_.end()) {
            continue;
        }
        const double eu = it_u->second.east_m;
        const double nu = it_u->second.north_m;
        const double ev = it_v->second.east_m;
        const double nv = it_v->second.north_m;
        const double de = ev - eu;
        const double dn = nv - nu;
        const double len2 = de * de + dn * dn;
        const double dist = std::sqrt(len2);
        adj_[edge.u].push_back({edge.v, dist, edge});
        if (edge.bidirectional) {
            adj_[edge.v].push_back({edge.u, dist, edge});
        }
        const double inv_len2 = (len2 > 1e-12) ? (1.0 / len2) : 0.0;
        const SegmentEntry seg{eu, nu, de, dn, inv_len2, edge};
        all_segs_.push_back(seg);
        if (!edge.is_runway) {
            taxi_segs_.push_back(seg);
        }
    }
}

EnuCoord Airport::node_enu(const std::string& node_id) const {
    return node_enu_.at(node_id);
}

std::vector<Airport::AdjEntry> Airport::neighbors(
    const std::string& node_id, RunwayAccess runway_access) const {
    auto it = adj_.find(node_id);
    if (it == adj_.end()) {
        return {};
    }
    if (runway_access == RunwayAccess::INCLUDE) {
        return it->second;
    }
    std::vector<AdjEntry> out;
    for (const auto& entry : it->second) {
        if (!entry.edge.is_runway) {
            out.push_back(entry);
        }
    }
    return out;
}

EnuCoord Airport::latlon_to_enu(LatLon pos) const noexcept {
    return {
        (pos.lon_deg - ref_lon_deg) * m_per_deg_lon_,
        (pos.lat_deg - ref_lat_deg) * m_per_deg_lat_,
    };
}

LatLon Airport::enu_to_latlon(EnuCoord enu) const noexcept {
    return {
        ref_lat_deg + enu.north_m / m_per_deg_lat_,
        ref_lon_deg + enu.east_m / m_per_deg_lon_,
    };
}

Airport::RunwayEndRef Airport::get_runway_by_end(std::string_view ident) const {
    for (const auto& [_rid, rwy] : runways) {
        if (rwy.end_a.id == ident) {
            return {rwy, rwy.end_a, rwy.end_b};
        }
        if (rwy.end_b.id == ident) {
            return {rwy, rwy.end_b, rwy.end_a};
        }
    }
    throw std::out_of_range("Airport " + icao + " has no runway end '" + std::string(ident) + "'");
}

const TaxiwayEdge* Airport::edge_between(
    const std::string& u, const std::string& v) const noexcept {
    auto it = adj_.find(u);
    if (it == adj_.end()) {
        return nullptr;
    }
    for (const auto& entry : it->second) {
        if (entry.neighbor_id == v) {
            return &entry.edge;
        }
    }
    return nullptr;
}

std::vector<std::string> Airport::extract_taxiway_sequence(
    const std::vector<AirportNode>& route) const {
    std::vector<std::string> seq;
    for (std::size_t i = 0; i + 1 < route.size(); ++i) {
        const TaxiwayEdge* edge = edge_between(route[i].id, route[i + 1].id);
        if (edge == nullptr || edge->is_runway) {
            continue;
        }
        const std::string edge_name = trim_upper(edge->name);
        if (edge_name.empty() || edge_name == "RAMP" || edge_name.rfind("RWY", 0) == 0) {
            continue;
        }
        if (seq.empty() || seq.back() != edge_name) {
            seq.push_back(edge_name);
        }
    }
    return seq;
}

std::string Airport::nearest_node_id(LatLon pos, RunwayAccess runway_access) const {
    const auto pt = latlon_to_enu(pos);
    auto is_rwy_type = [](NodeType t) {
        return t == NodeType::RUNWAY_THRESHOLD || t == NodeType::RUNWAY_EXIT ||
               t == NodeType::RUNWAY_ENTRY;
    };
    std::string best_id;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (const auto& [nid, node] : nodes) {
        if (runway_access == RunwayAccess::EXCLUDE && is_rwy_type(node.node_type)) {
            continue;
        }
        const auto& ne = node_enu_.at(nid);
        const double de = ne.east_m - pt.east_m;
        const double dn = ne.north_m - pt.north_m;
        const double d2 = de * de + dn * dn;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_id = nid;
        }
    }
    if (!best_id.empty()) {
        return best_id;
    }
    for (const auto& [nid, _node] : nodes) {
        const auto& ne = node_enu_.at(nid);
        const double de = ne.east_m - pt.east_m;
        const double dn = ne.north_m - pt.north_m;
        const double d2 = de * de + dn * dn;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_id = nid;
        }
    }
    return best_id;
}

std::vector<AirportNode> Airport::route_a_star(const RouteAStarOptions& opts) const {
    if (nodes.find(opts.start_id) == nodes.end()) {
        throw std::out_of_range("Unknown start node '" + opts.start_id + "' in " + icao);
    }
    if (nodes.find(opts.goal_id) == nodes.end()) {
        throw std::out_of_range("Unknown goal node '" + opts.goal_id + "' in " + icao);
    }
    if (opts.start_id == opts.goal_id) {
        return {nodes.at(opts.start_id)};
    }

    std::unordered_set<std::string> pref_set;
    for (const auto& t : opts.preferred_taxiways) {
        std::string u = trim_upper(t);
        if (!u.empty()) pref_set.insert(std::move(u));
    }
    std::unordered_set<std::string> blk_twy;
    for (const auto& t : opts.blocked_taxiways) {
        std::string u = trim_upper(t);
        if (!u.empty()) blk_twy.insert(std::move(u));
    }

    const auto& goal_enu = node_enu_.at(opts.goal_id);
    auto heuristic = [&](const std::string& nid) -> double {
        const auto& p = node_enu_.at(nid);
        return std::hypot(goal_enu.east_m - p.east_m, goal_enu.north_m - p.north_m);
    };

    struct State {
        std::string cur;
        std::string prev;
        bool operator==(const State& o) const { return cur == o.cur && prev == o.prev; }
    };
    struct StateHash {
        std::size_t operator()(const State& s) const noexcept {
            const std::size_t h1 = std::hash<std::string>{}(s.cur);
            const std::size_t h2 = std::hash<std::string>{}(s.prev);
            return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6) + (h1 >> 2));
        }
    };
    struct HeapItem {
        double f;
        double g;
        std::string cur;
        std::string prev;
        bool operator>(const HeapItem& o) const noexcept { return f > o.f; }
    };

    const State start_state{opts.start_id, ""};
    std::priority_queue<HeapItem, std::vector<HeapItem>, std::greater<HeapItem>> open_heap;
    open_heap.push({heuristic(opts.start_id), 0.0, opts.start_id, ""});

    std::unordered_map<State, double, StateHash> g_score;
    g_score[start_state] = 0.0;
    std::unordered_map<State, State, StateHash> came_from;

    std::optional<State> best_goal_state;
    const double inf = std::numeric_limits<double>::infinity();
    const bool allow_runway = (opts.runway_access == RunwayAccess::INCLUDE);

    while (!open_heap.empty()) {
        const HeapItem top = open_heap.top();
        open_heap.pop();
        const State state{top.cur, top.prev};
        auto it_g = g_score.find(state);
        const double best_cur_g = (it_g != g_score.end()) ? it_g->second : inf;
        if (top.g > best_cur_g + 1e-9) {
            continue;
        }
        if (top.cur == opts.goal_id) {
            best_goal_state = state;
            break;
        }

        const auto& c_enu = node_enu_.at(top.cur);
        const bool has_prev = !top.prev.empty();
        const auto& p_enu = has_prev ? node_enu_.at(top.prev) : c_enu;
        const double in_len = has_prev
            ? std::hypot(c_enu.east_m - p_enu.east_m, c_enu.north_m - p_enu.north_m)
            : 0.0;

        auto it_adj = adj_.find(top.cur);
        if (it_adj == adj_.end()) {
            continue;
        }
        for (const auto& entry : it_adj->second) {
            const std::string& nxt = entry.neighbor_id;
            const double edge_dist = entry.distance_m;
            const TaxiwayEdge& edge = entry.edge;

            if (edge.is_runway && !allow_runway && nxt != opts.goal_id) {
                continue;
            }
            if (nxt == top.prev) {
                continue;
            }
            double turn_cost = 0.0;
            if (has_prev && in_len > 1e-6 && edge_dist > 1e-6) {
                const auto& n_enu = node_enu_.at(nxt);
                double dot = ((c_enu.east_m - p_enu.east_m) * (n_enu.east_m - c_enu.east_m) +
                              (c_enu.north_m - p_enu.north_m) * (n_enu.north_m - c_enu.north_m)) /
                             (in_len * edge_dist);
                dot = std::clamp(dot, -1.0, 1.0);
                const double turn_rad = std::acos(dot);
                if (turn_rad > 65.0 * DEG_TO_RAD) {
                    turn_cost = opts.turn_penalty_m * (turn_rad / PI) * 4.0;
                } else {
                    turn_cost = opts.turn_penalty_m * (turn_rad / PI) * 0.25;
                }
            }

            double extra_cost = 0.0;
            if (!pref_set.empty() || !blk_twy.empty() || !opts.blocked_nodes.empty()) {
                const std::string ename = trim_upper(edge.name);
                const bool is_neutral =
                    ename.empty() || ename == "RAMP" || ename.rfind("RWY", 0) == 0;
                if (!blk_twy.empty() && blk_twy.count(ename) > 0) {
                    extra_cost += 5000.0;
                }
                if (!opts.blocked_nodes.empty() &&
                    opts.blocked_nodes.count(nxt) > 0 && nxt != opts.goal_id) {
                    extra_cost += 5000.0;
                }
                if (!pref_set.empty() && !is_neutral && pref_set.count(ename) == 0) {
                    extra_cost += 250.0 + 3.0 * edge_dist;
                }
            }

            const State nxt_state{nxt, top.cur};
            const double tentative_g = top.g + edge_dist + turn_cost + extra_cost;
            auto it_ng = g_score.find(nxt_state);
            const double prev_ng = (it_ng != g_score.end()) ? it_ng->second : inf;
            if (tentative_g < prev_ng) {
                g_score[nxt_state] = tentative_g;
                came_from[nxt_state] = state;
                const double f_val = tentative_g + heuristic(nxt);
                open_heap.push({f_val, tentative_g, nxt, top.cur});
            }
        }
    }

    if (!best_goal_state.has_value()) {
        throw std::runtime_error(
            "No taxi route from '" + opts.start_id + "' to '" + opts.goal_id + "' at " + icao);
    }

    std::vector<std::string> node_ids;
    State cur = *best_goal_state;
    while (true) {
        node_ids.push_back(cur.cur);
        auto it = came_from.find(cur);
        if (it == came_from.end()) {
            break;
        }
        cur = it->second;
    }
    std::reverse(node_ids.begin(), node_ids.end());

    std::vector<AirportNode> result;
    result.reserve(node_ids.size());
    for (const auto& nid : node_ids) {
        result.push_back(nodes.at(nid));
    }
    return result;
}

std::pair<double, const TaxiwayEdge*> Airport::nearest_taxiway_distance_m(
    LatLon pos, RunwayAccess runway_access) const noexcept {
    const double e = (pos.lon_deg - ref_lon_deg) * m_per_deg_lon_;
    const double n = (pos.lat_deg - ref_lat_deg) * m_per_deg_lat_;
    double best_d2 = std::numeric_limits<double>::infinity();
    const TaxiwayEdge* best_edge = nullptr;
    const auto& segs = (runway_access == RunwayAccess::INCLUDE) ? all_segs_ : taxi_segs_;
    for (const auto& s : segs) {
        const double pe = e - s.eu;
        const double pn = n - s.nu;
        double d2 = 0.0;
        if (s.inv_len2 > 0.0) {
            const double t = (pe * s.de + pn * s.dn) * s.inv_len2;
            if (t <= 0.0) {
                d2 = pe * pe + pn * pn;
            } else if (t >= 1.0) {
                const double qe = pe - s.de;
                const double qn = pn - s.dn;
                d2 = qe * qe + qn * qn;
            } else {
                const double qe = pe - t * s.de;
                const double qn = pn - t * s.dn;
                d2 = qe * qe + qn * qn;
            }
        } else {
            d2 = pe * pe + pn * pn;
        }
        if (d2 < best_d2) {
            best_d2 = d2;
            best_edge = &s.edge;
        }
    }
    return {std::sqrt(best_d2), best_edge};
}

SurfaceType Airport::surface_at(LatLon pos) const {
    const LatLonRef ref(LatLon{ref_lat_deg, ref_lon_deg});
    for (const auto& [_rid, rwy] : runways) {
        const auto [along_m, cross_m] = rwy.local_frame({rwy.end_a.id, pos, ref});
        if (along_m >= -35.0 && along_m <= (rwy.length_m() + 35.0) &&
            std::abs(cross_m) <= (rwy.width_m() * 0.5 + 8.0)) {
            return rwy.surface;
        }
    }
    const auto [twy_dist_m, edge] = nearest_taxiway_distance_m(pos, RunwayAccess::EXCLUDE);
    if (edge != nullptr && twy_dist_m <= std::max(18.0, edge->width_m * 0.5 + 10.0)) {
        std::unordered_set<SurfaceType> rwy_surfaces;
        for (const auto& [_rid, rwy] : runways) {
            rwy_surfaces.insert(rwy.surface);
        }
        if (rwy_surfaces.size() == 1) {
            const SurfaceType only = *rwy_surfaces.begin();
            if (only == SurfaceType::TURF || only == SurfaceType::GRASS ||
                only == SurfaceType::GRAVEL || only == SurfaceType::DIRT) {
                return only;
            }
        }
        return SurfaceType::ASPHALT;
    }
    return SurfaceType::TURF;
}

std::optional<ClosestRunwayProjection> Airport::closest_runway_projection(LatLon pos) const {
    std::optional<ClosestRunwayProjection> best;
    const LatLonRef ref(LatLon{ref_lat_deg, ref_lon_deg});
    for (const auto& [_rid, rwy] : runways) {
        const double len_m = rwy.length_m();
        const double wid_m = rwy.width_m();
        for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
            const auto [along_m, cross_m] = rwy.local_frame({thr->id, pos, ref});
            double d_along = 0.0;
            if (along_m < 0.0) {
                d_along = -along_m;
            } else if (along_m > len_m) {
                d_along = along_m - len_m;
            }
            const double d = std::hypot(d_along, cross_m);
            if (!best.has_value() || d < best->dist_m) {
                best = ClosestRunwayProjection{
                    rwy.id,
                    thr->id,
                    along_m,
                    cross_m,
                    d,
                    len_m,
                    wid_m,
                    rwy.surface,
                };
            }
        }
    }
    return best;
}

nlohmann::json Airport::to_json() const {
    nlohmann::json rwys_j = nlohmann::json::array();
    for (const auto& [_rid, r] : runways) {
        rwys_j.push_back(r.to_json());
    }
    nlohmann::json nodes_j = nlohmann::json::array();
    for (const auto& [_nid, n] : nodes) {
        nodes_j.push_back(n.to_json());
    }
    nlohmann::json edges_j = nlohmann::json::array();
    for (const auto& e : edges) {
        edges_j.push_back(e.to_json());
    }
    return nlohmann::json{
        {"icao", icao},
        {"name", name},
        {"ref_lat_deg", ref_lat_deg},
        {"ref_lon_deg", ref_lon_deg},
        {"elevation_ft", elevation_ft},
        {"mag_variation_deg", mag_variation_deg},
        {"pattern_altitude_agl_ft", pattern_altitude_agl_ft},
        {"frequencies", frequencies.to_json()},
        {"runways", std::move(rwys_j)},
        {"nodes", std::move(nodes_j)},
        {"edges", std::move(edges_j)},
    };
}

Airport Airport::from_json(const nlohmann::json& j) {
    Airport ap;
    ap.icao = j.at("icao").get<std::string>();
    ap.name = j.at("name").get<std::string>();
    ap.ref_lat_deg = j.at("ref_lat_deg").get<double>();
    ap.ref_lon_deg = j.at("ref_lon_deg").get<double>();
    ap.elevation_ft = j.at("elevation_ft").get<double>();
    ap.mag_variation_deg = j.at("mag_variation_deg").get<double>();
    ap.pattern_altitude_agl_ft = j.value("pattern_altitude_agl_ft", 1000.0);
    if (j.contains("frequencies") && !j.at("frequencies").is_null()) {
        ap.frequencies = AirportFrequencies::from_json(j.at("frequencies"));
    }
    for (const auto& rj : j.at("runways")) {
        Runway r = Runway::from_json(rj);
        ap.runways.emplace(r.id, std::move(r));
    }
    for (const auto& nj : j.at("nodes")) {
        AirportNode n = AirportNode::from_json(nj);
        ap.nodes.emplace(n.id, std::move(n));
    }
    for (const auto& ej : j.at("edges")) {
        ap.edges.push_back(TaxiwayEdge::from_json(ej));
    }
    ap.rebuild_index();
    return ap;
}

Airport Airport::from_json_string(const std::string& text) {
    return from_json(nlohmann::json::parse(text));
}

Airport build_kpao_airport() {
    const double ref_lat = 37.4611;
    const double ref_lon = -122.1150;
    const double elev_ft = 4.0;
    const double mag_var = 13.0;

    const double rwy_len_ft = 2443.0;
    const double rwy_wid_ft = 70.0;
    const double rwy_len_m = rwy_len_ft * M_PER_FT;
    const double hdg_31_true = 324.0;
    const double hdg_31_mag = wrap_360(hdg_31_true - mag_var);
    const double hdg_13_true = wrap_360(hdg_31_true + 180.0);
    const double hdg_13_mag = wrap_360(hdg_13_true - mag_var);

    const auto u = heading_to_unit_en(hdg_31_true);
    const double ue = u.east_m;
    const double un = u.north_m;
    const double re = un;
    const double rn = -ue;

    const double thr31_e = -0.5 * rwy_len_m * ue;
    const double thr31_n = -0.5 * rwy_len_m * un;
    const LatLonRef ap_ref(LatLon{ref_lat, ref_lon});

    auto rwy_local_to_latlon = [&](double along_m, double cross_m) -> LatLon {
        const double e = thr31_e + along_m * ue + cross_m * re;
        const double n = thr31_n + along_m * un + cross_m * rn;
        return enu_to_latlon({e, n}, ap_ref);
    };

    const LatLon thr31 = rwy_local_to_latlon(0.0, 0.0);
    const LatLon thr13 = rwy_local_to_latlon(rwy_len_m, 0.0);
    const LatLon papi31 = rwy_local_to_latlon(100.0, -22.0);
    const LatLon papi13 = rwy_local_to_latlon(rwy_len_m - 100.0, 22.0);

    Runway rwy_31_13;
    rwy_31_13.id = "31/13";
    rwy_31_13.length_ft = rwy_len_ft;
    rwy_31_13.width_ft = rwy_wid_ft;
    rwy_31_13.surface = SurfaceType::ASPHALT;
    rwy_31_13.end_a = RunwayThreshold{
        "31", thr31.lat_deg, thr31.lon_deg, elev_ft, hdg_31_true, hdg_31_mag, 0.0,
        PapiLights{papi31.lat_deg, papi31.lon_deg, 3.0, LateralDirection::LEFT, 100.0},
        std::nullopt, LateralDirection::LEFT,
    };
    rwy_31_13.end_b = RunwayThreshold{
        "13", thr13.lat_deg, thr13.lon_deg, elev_ft, hdg_13_true, hdg_13_mag, 0.0,
        PapiLights{papi13.lat_deg, papi13.lon_deg, 3.0, LateralDirection::LEFT, 100.0},
        std::nullopt, LateralDirection::LEFT,
    };

    Airport ap;
    ap.icao = "KPAO";
    ap.name = "Palo Alto Airport";
    ap.ref_lat_deg = ref_lat;
    ap.ref_lon_deg = ref_lon;
    ap.elevation_ft = elev_ft;
    ap.mag_variation_deg = mag_var;
    ap.pattern_altitude_agl_ft = 1000.0;
    ap.frequencies = AirportFrequencies{
        true, AirspaceClass::D, 120.60, 125.00, 118.60, 118.60, 120.10,
    };
    ap.runways.emplace(rwy_31_13.id, rwy_31_13);

    auto add_node = [&](const std::string& nid,
                        NodeType ntype,
                        double along_m,
                        double cross_m,
                        std::optional<double> hdg = std::nullopt,
                        const std::string& nname = "",
                        std::optional<std::string> rwy_id = std::nullopt) {
        const LatLon ll = rwy_local_to_latlon(along_m, cross_m);
        ap.nodes.emplace(nid, AirportNode{nid, ntype, ll.lat_deg, ll.lon_deg, hdg, nname, rwy_id});
    };

    const double hdg_ne = wrap_360(hdg_31_true + 90.0);
    const double hdg_sw = wrap_360(hdg_31_true - 90.0);

    add_node("PARK_1", NodeType::PARKING, 360.0, -155.0, hdg_ne, "GA Ramp Spot 1");
    add_node("RAMP_1", NodeType::TAXIWAY, 360.0, -120.0, std::nullopt, "Ramp Connector");
    add_node("RAMP_F_S", NodeType::TAXIWAY, 352.0, -103.0, std::nullopt, "Ramp South Fillet");
    add_node("RAMP_F_N", NodeType::TAXIWAY, 368.0, -103.0, std::nullopt, "Ramp North Fillet");
    add_node("A_RAMP_S", NodeType::TAXIWAY, 335.0, -95.0, std::nullopt, "Taxiway A South of Ramp");
    add_node("A_RAMP_N", NodeType::TAXIWAY, 385.0, -95.0, std::nullopt, "Taxiway A North of Ramp");
    add_node("A_2", NodeType::TAXIWAY, 180.0, -95.0, std::nullopt, "Taxiway A Mid-South");
    add_node("A_1_N", NodeType::TAXIWAY, 25.0, -95.0, std::nullopt, "Taxiway A Approach Turn");
    add_node("A_1_F", NodeType::TAXIWAY, 8.0, -87.0, std::nullopt, "Taxiway A1 Fillet");
    add_node("A_1_C", NodeType::TAXIWAY, 0.0, -70.0, std::nullopt, "Connector A1");
    add_node("RUNUP_31", NodeType::RUNUP_PAD, 0.0, -52.0, hdg_ne, "Runway 31 Run-Up Pad", std::string("31"));
    add_node("HOLD_31", NodeType::HOLD_SHORT, 0.0, -28.0, hdg_ne, "Hold Short RWY 31", std::string("31"));
    add_node("RWY_31_F1", NodeType::RUNWAY_ENTRY, 5.0, -12.0, std::nullopt, "RWY 31 Entry Fillet 1", std::string("31"));
    add_node("RWY_31_F2", NodeType::RUNWAY_ENTRY, 17.0, -3.0, std::nullopt, "RWY 31 Entry Fillet 2", std::string("31"));
    add_node("RWY_31_LINEUP", NodeType::RUNWAY_THRESHOLD, 36.0, 0.0, hdg_31_true, "RWY 31 Lineup", std::string("31"));
    add_node("RWY_EXIT_MID", NodeType::RUNWAY_EXIT, 445.0, 0.0, hdg_31_true, "RWY 31 Mid Exit", std::string("31"));
    add_node("RWY_13_LINEUP", NodeType::RUNWAY_THRESHOLD, 665.0, 0.0, hdg_13_true, "RWY 13 Lineup", std::string("13"));
    add_node("RWY_EXIT_END", NodeType::RUNWAY_EXIT, 680.0, 0.0, hdg_31_true, "RWY 31 End Exit", std::string("31"));
    add_node("EXIT_MID_F1", NodeType::TAXIWAY, 462.0, -6.0, std::nullopt, "Taxiway B Fillet 1");
    add_node("EXIT_MID_F2", NodeType::TAXIWAY, 472.0, -18.0, std::nullopt, "Taxiway B Fillet 2");
    add_node("HOLD_EXIT_MID", NodeType::HOLD_SHORT, 475.0, -33.0, hdg_sw, "Hold Short B", std::string("31"));
    add_node("EXIT_MID_C", NodeType::TAXIWAY, 475.0, -70.0, std::nullopt, "Taxiway B Connector");
    add_node("EXIT_MID_A_F", NodeType::TAXIWAY, 467.0, -87.0, std::nullopt, "Taxiway B/A Fillet");
    add_node("A_MID_N", NodeType::TAXIWAY, 450.0, -95.0, std::nullopt, "Taxiway A at B");
    add_node("EXIT_END_F1", NodeType::TAXIWAY, 697.0, -6.0, std::nullopt, "Taxiway C Fillet 1");
    add_node("EXIT_END_F2", NodeType::TAXIWAY, 707.0, -18.0, std::nullopt, "Taxiway C Fillet 2");
    add_node("HOLD_EXIT_END", NodeType::HOLD_SHORT, 710.0, -33.0, hdg_sw, "Hold Short C / RWY 13", std::string("13"));
    add_node("RUNUP_13", NodeType::RUNUP_PAD, 710.0, -52.0, hdg_ne, "Runway 13 Run-Up Pad", std::string("13"));
    add_node("EXIT_END_C", NodeType::TAXIWAY, 710.0, -70.0, std::nullopt, "Taxiway C Connector");
    add_node("EXIT_END_A_F", NodeType::TAXIWAY, 702.0, -87.0, std::nullopt, "Taxiway C/A Fillet");
    add_node("A_END", NodeType::TAXIWAY, 685.0, -95.0, std::nullopt, "Taxiway A at C");
    add_node("PARK_2", NodeType::PARKING, 320.0, -155.0, hdg_ne, "GA Ramp Spot 2");
    add_node("D_RAMP_FS", NodeType::TAXIWAY, 352.0, -143.0, std::nullopt, "Ramp to Delta South Fillet");
    add_node("D_RAMP_FN", NodeType::TAXIWAY, 368.0, -143.0, std::nullopt, "Ramp to Delta North Fillet");
    add_node("D_P2_FS", NodeType::TAXIWAY, 312.0, -143.0, std::nullopt, "Park 2 to Delta South Fillet");
    add_node("D_P2_FN", NodeType::TAXIWAY, 328.0, -143.0, std::nullopt, "Park 2 to Delta North Fillet");
    add_node("D_END", NodeType::TAXIWAY, 685.0, -135.0, std::nullopt, "Taxiway D at C");
    add_node("D_MID_N", NodeType::TAXIWAY, 450.0, -135.0, std::nullopt, "Taxiway D at B");
    add_node("D_RAMP_N", NodeType::TAXIWAY, 385.0, -135.0, std::nullopt, "Taxiway D North of Ramp");
    add_node("D_RAMP_S", NodeType::TAXIWAY, 335.0, -135.0, std::nullopt, "Taxiway D South of Ramp");
    add_node("D_P2_S", NodeType::TAXIWAY, 295.0, -135.0, std::nullopt, "Taxiway D South of Park 2");
    add_node("D_2", NodeType::TAXIWAY, 180.0, -135.0, std::nullopt, "Taxiway D Mid-South");
    add_node("D_2_S", NodeType::TAXIWAY, 135.0, -135.0, std::nullopt, "Taxiway D Mid-South Crossover");
    add_node("D_1_N", NodeType::TAXIWAY, 25.0, -135.0, std::nullopt, "Taxiway D Approach Turn");
    add_node("D_1_S", NodeType::TAXIWAY, -5.0, -135.0, std::nullopt, "Taxiway D End A Loop Start");
    add_node("D_1_F1", NodeType::TAXIWAY, -20.0, -127.0, std::nullopt, "Taxiway D1 Fillet 1");
    add_node("D_1_F2", NodeType::TAXIWAY, -26.0, -112.0, std::nullopt, "Taxiway D1 Fillet 2");
    add_node("D_1_F3", NodeType::TAXIWAY, -22.0, -95.0, std::nullopt, "Taxiway D1 Fillet 3");
    add_node("D_1_F4", NodeType::TAXIWAY, -10.0, -82.0, std::nullopt, "Taxiway D1 Fillet 4");
    add_node("AD_RAMP_F", NodeType::TAXIWAY, 315.0, -115.0, std::nullopt, "Alpha-Delta Ramp Crossover");
    add_node("AD_MID_F", NodeType::TAXIWAY, 158.0, -115.0, std::nullopt, "Alpha-Delta Mid Crossover");
    add_node("B_D_1", NodeType::TAXIWAY, 482.0, -90.0, std::nullopt, "Taxiway B to D Connector 1");
    add_node("B_D_2", NodeType::TAXIWAY, 486.0, -110.0, std::nullopt, "Taxiway B to D Connector 2");
    add_node("B_D_F", NodeType::TAXIWAY, 476.0, -127.0, std::nullopt, "Taxiway B to D Fillet");
    add_node("C_D_1", NodeType::TAXIWAY, 717.0, -90.0, std::nullopt, "Taxiway C to D Connector 1");
    add_node("C_D_2", NodeType::TAXIWAY, 721.0, -110.0, std::nullopt, "Taxiway C to D Connector 2");
    add_node("C_D_F", NodeType::TAXIWAY, 711.0, -127.0, std::nullopt, "Taxiway C to D Fillet");

    ap.edges = {
        {"PARK_1", "RAMP_1", "Ramp", 12.0, 6.0, true, false},
        {"RAMP_1", "RAMP_F_S", "Ramp", 12.0, 5.0, true, false},
        {"RAMP_F_S", "A_RAMP_S", "A", 12.0, 5.0, true, false},
        {"RAMP_1", "RAMP_F_N", "Ramp", 12.0, 5.0, true, false},
        {"RAMP_F_N", "A_RAMP_N", "A", 12.0, 5.0, true, false},
        {"A_END", "A_MID_N", "A", 12.0, 10.0, true, false},
        {"A_MID_N", "A_RAMP_N", "A", 12.0, 10.0, true, false},
        {"A_RAMP_N", "A_RAMP_S", "A", 12.0, 10.0, true, false},
        {"A_RAMP_S", "A_2", "A", 12.0, 10.0, true, false},
        {"A_2", "A_1_N", "A", 12.0, 10.0, true, false},
        {"A_1_N", "A_1_F", "A1", 12.0, 5.0, true, false},
        {"A_1_F", "A_1_C", "A1", 12.0, 5.0, true, false},
        {"A_1_C", "RUNUP_31", "A1", 12.0, 6.0, true, false},
        {"RUNUP_31", "HOLD_31", "A1", 12.0, 6.0, true, false},
        {"HOLD_31", "RWY_31_F1", "A1", 12.0, 6.0, true, false},
        {"RWY_31_F1", "RWY_31_F2", "A1", 12.0, 6.0, true, false},
        {"RWY_31_F2", "RWY_31_LINEUP", "RWY31", 12.0, 6.0, true, false},
        {"RWY_31_LINEUP", "RWY_EXIT_MID", "RWY31", 21.3, 65.0, true, true},
        {"RWY_EXIT_MID", "RWY_13_LINEUP", "RWY31", 21.3, 65.0, true, true},
        {"RWY_13_LINEUP", "RWY_EXIT_END", "RWY13", 21.3, 65.0, true, true},
        {"RWY_EXIT_MID", "EXIT_MID_F1", "B", 12.0, 6.0, true, false},
        {"EXIT_MID_F1", "EXIT_MID_F2", "B", 12.0, 6.0, true, false},
        {"EXIT_MID_F2", "HOLD_EXIT_MID", "B", 12.0, 6.0, true, false},
        {"HOLD_EXIT_MID", "EXIT_MID_C", "B", 12.0, 8.0, true, false},
        {"EXIT_MID_C", "EXIT_MID_A_F", "B", 12.0, 5.0, true, false},
        {"EXIT_MID_A_F", "A_MID_N", "A", 12.0, 5.0, true, false},
        {"RWY_EXIT_END", "EXIT_END_F1", "C", 12.0, 6.0, true, false},
        {"EXIT_END_F1", "EXIT_END_F2", "C", 12.0, 6.0, true, false},
        {"EXIT_END_F2", "HOLD_EXIT_END", "C", 12.0, 6.0, true, false},
        {"HOLD_EXIT_END", "RUNUP_13", "C", 12.0, 6.0, true, false},
        {"RUNUP_13", "EXIT_END_C", "C", 12.0, 8.0, true, false},
        {"EXIT_END_C", "EXIT_END_A_F", "C", 12.0, 5.0, true, false},
        {"EXIT_END_A_F", "A_END", "A", 12.0, 5.0, true, false},
        {"PARK_1", "D_RAMP_FS", "Ramp", 12.0, 5.0, true, false},
        {"D_RAMP_FS", "D_RAMP_S", "D", 12.0, 5.0, true, false},
        {"PARK_1", "D_RAMP_FN", "Ramp", 12.0, 5.0, true, false},
        {"D_RAMP_FN", "D_RAMP_N", "D", 12.0, 5.0, true, false},
        {"PARK_2", "D_P2_FS", "Ramp", 12.0, 5.0, true, false},
        {"D_P2_FS", "D_P2_S", "D", 12.0, 5.0, true, false},
        {"PARK_2", "D_P2_FN", "Ramp", 12.0, 5.0, true, false},
        {"D_P2_FN", "D_RAMP_S", "D", 12.0, 5.0, true, false},
        {"D_END", "D_MID_N", "D", 12.0, 10.0, true, false},
        {"D_MID_N", "D_RAMP_N", "D", 12.0, 10.0, true, false},
        {"D_RAMP_N", "D_RAMP_S", "D", 12.0, 10.0, true, false},
        {"D_RAMP_S", "D_P2_S", "D", 12.0, 10.0, true, false},
        {"D_P2_S", "D_2", "D", 12.0, 10.0, true, false},
        {"D_2", "D_2_S", "D", 12.0, 10.0, true, false},
        {"D_2_S", "D_1_N", "D", 12.0, 10.0, true, false},
        {"D_1_N", "D_1_S", "D", 12.0, 8.0, true, false},
        {"D_1_S", "D_1_F1", "D", 12.0, 5.0, true, false},
        {"D_1_F1", "D_1_F2", "D", 12.0, 5.0, true, false},
        {"D_1_F2", "D_1_F3", "D", 12.0, 5.0, true, false},
        {"D_1_F3", "D_1_F4", "A1", 12.0, 5.0, true, false},
        {"D_1_F4", "A_1_C", "A1", 12.0, 5.0, true, false},
        {"A_RAMP_S", "AD_RAMP_F", "D", 12.0, 5.0, true, false},
        {"AD_RAMP_F", "D_P2_S", "D", 12.0, 5.0, true, false},
        {"A_2", "AD_MID_F", "D", 12.0, 5.0, true, false},
        {"AD_MID_F", "D_2_S", "D", 12.0, 5.0, true, false},
        {"EXIT_MID_C", "B_D_1", "B", 12.0, 5.0, true, false},
        {"B_D_1", "B_D_2", "B", 12.0, 5.0, true, false},
        {"B_D_2", "B_D_F", "D", 12.0, 5.0, true, false},
        {"B_D_F", "D_MID_N", "D", 12.0, 5.0, true, false},
        {"EXIT_END_C", "C_D_1", "C", 12.0, 5.0, true, false},
        {"C_D_1", "C_D_2", "C", 12.0, 5.0, true, false},
        {"C_D_2", "C_D_F", "D", 12.0, 5.0, true, false},
        {"C_D_F", "D_END", "D", 12.0, 5.0, true, false},
    };

    ap.rebuild_index();
    return ap;
}

std::vector<std::string> list_available_airports(const std::filesystem::path& data_dir) {
    const auto dir = resolve_airports_dir(data_dir);
    if (!std::filesystem::exists(dir)) {
        return {"KPAO"};
    }
    std::vector<std::string> codes;
    for (const auto& entry : std::filesystem::directory_iterator(dir)) {
        if (entry.is_regular_file() && entry.path().extension() == ".json") {
            codes.push_back(trim_upper(entry.path().stem().string()));
        }
    }
    std::sort(codes.begin(), codes.end());
    if (codes.empty()) {
        codes.push_back("KPAO");
    }
    return codes;
}

Airport load_airport(const std::string& icao, const std::filesystem::path& data_dir) {
    const std::string code = trim_upper(icao);
    const auto dir = resolve_airports_dir(data_dir);
    const auto path = dir / (code + ".json");
    if (std::filesystem::exists(path)) {
        std::ifstream ifs(path);
        if (!ifs) {
            throw std::runtime_error("Failed to open airport JSON: " + path.string());
        }
        nlohmann::json j;
        ifs >> j;
        return Airport::from_json(j);
    }
    if (code == "KPAO") {
        return build_kpao_airport();
    }
    throw std::runtime_error("Airport data not found for '" + code + "' at " + path.string());
}

std::map<std::string, Airport> load_norcal_airports(const std::filesystem::path& data_dir) {
    std::map<std::string, Airport> out;
    for (const char* code : NORCAL_AIRPORT_ICAOS) {
        out.emplace(code, load_airport(code, data_dir));
    }
    return out;
}

}  // namespace leftseat::chart
