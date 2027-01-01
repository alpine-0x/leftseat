#pragma once

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace leftseat::chart {

enum class PrecipType : std::uint8_t {
    NONE = 0,
    DRIZZLE = 1,
    RAIN = 2,
    HEAVY_RAIN = 3,
    SNOW = 4,
    SLEET = 5,
    FREEZING_RAIN = 6,
    THUNDERSTORM_HAIL = 7,
};

[[nodiscard]] const char* precip_type_to_string(PrecipType t) noexcept;

enum class SurfaceContamination : std::uint8_t {
    DRY = 0,             // RCC 6
    WET = 1,             // RCC 5
    STANDING_WATER = 2,  // RCC 2 - Hydroplaning hazard
    SLUSH = 3,           // RCC 2 - High drag + low braking
    COMPACTED_SNOW = 4,  // RCC 3
    DRY_SNOW = 5,        // RCC 3
    ICE = 6,             // RCC 1
    WET_ICE = 7,         // RCC 0 - Nil braking
};

[[nodiscard]] constexpr std::uint8_t surface_contamination_rcc(SurfaceContamination c) noexcept {
    switch (c) {
        case SurfaceContamination::DRY: return 6;
        case SurfaceContamination::WET: return 5;
        case SurfaceContamination::COMPACTED_SNOW:
        case SurfaceContamination::DRY_SNOW: return 3;
        case SurfaceContamination::STANDING_WATER:
        case SurfaceContamination::SLUSH: return 2;
        case SurfaceContamination::ICE: return 1;
        case SurfaceContamination::WET_ICE: return 0;
    }
    return 6;
}

[[nodiscard]] const char* surface_contamination_to_string(SurfaceContamination c) noexcept;

struct SurfaceFrictionProfile {
    std::string surface_key;
    double rolling_friction = 0.020;
    double static_friction = 0.80;
    double dynamic_friction = 0.50;
    double bumpiness = 0.0;
    bool is_soft_unpaved = false;
    std::uint8_t rcc_code = 6;
};

[[nodiscard]] SurfaceFrictionProfile resolve_surface_friction(
    const std::string& surface,
    SurfaceContamination contam = SurfaceContamination::DRY,
    double groundspeed_kt = 0.0,
    double tire_pressure_psi = 30.0);

enum class NodeType : std::uint8_t {
    PARKING = 0,
    TAXIWAY = 1,
    RUNUP_PAD = 2,
    HOLD_SHORT = 3,
    RUNWAY_ENTRY = 4,
    RUNWAY_EXIT = 5,
    RUNWAY_THRESHOLD = 6,
};

[[nodiscard]] const char* node_type_to_string(NodeType t) noexcept;
[[nodiscard]] NodeType node_type_from_string(const std::string& s);

struct AirportNode {
    std::string id;
    NodeType node_type = NodeType::TAXIWAY;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    std::optional<double> heading_deg;
    std::string name;
    std::optional<std::string> runway_id;

    [[nodiscard]] nlohmann::json to_json() const;
    static AirportNode from_json(const nlohmann::json& j);
};

struct TaxiwayEdge {
    std::string u;
    std::string v;
    std::string name;
    double width_m = 12.0;
    double max_speed_kt = 10.0;
    bool bidirectional = true;
    bool is_runway = false;

    [[nodiscard]] nlohmann::json to_json() const;
    static TaxiwayEdge from_json(const nlohmann::json& j);
};

struct PapiLights {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double glidepath_deg = 3.0;
    std::string side = "LEFT";
    double along_m = 100.0;

    [[nodiscard]] nlohmann::json to_json() const;
    static PapiLights from_json(const nlohmann::json& j);
};

struct RunwayThreshold {
    std::string id;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double heading_true_deg = 0.0;
    double heading_mag_deg = 0.0;
    double displaced_m = 0.0;
    std::optional<PapiLights> papi;
    std::optional<IlsApproach> ils;
    std::string traffic_pattern = "LEFT";  // "LEFT" or "RIGHT"

    [[nodiscard]] nlohmann::json to_json() const;
    static RunwayThreshold from_json(const nlohmann::json& j);
};

struct Runway {
    std::string id;
    double length_ft = 0.0;
    double width_ft = 0.0;
    std::string surface = "ASPHALT";
    RunwayThreshold end_a;
    RunwayThreshold end_b;

    [[nodiscard]] double length_m() const noexcept { return length_ft * M_PER_FT; }
    [[nodiscard]] double width_m() const noexcept { return width_ft * M_PER_FT; }

    [[nodiscard]] std::pair<const RunwayThreshold&, const RunwayThreshold&> get_end(
        const std::string& ident) const;

    [[nodiscard]] std::pair<double, double> local_frame(
        const std::string& ident,
        double lat_deg,
        double lon_deg,
        std::optional<double> ref_lat_deg = std::nullopt,
        std::optional<double> ref_lon_deg = std::nullopt) const;

    [[nodiscard]] EnuCoord enu_from_local(
        const std::string& ident,
        double along_m,
        double cross_m,
        double ref_lat_deg,
        double ref_lon_deg) const;

    [[nodiscard]] nlohmann::json to_json() const;
    static Runway from_json(const nlohmann::json& j);
};

struct ClosestRunwayProjection {
    std::string runway_id;
    std::string end_id;
    double along_m = 0.0;
    double cross_m = 0.0;
    double dist_m = 0.0;
    double length_m = 0.0;
    double width_m = 0.0;
    std::string surface;
};

struct Airport {
    struct AdjEntry {
        std::string neighbor_id;
        double distance_m = 0.0;
        TaxiwayEdge edge;
    };

    struct SegmentEntry {
        double eu = 0.0;
        double nu = 0.0;
        double de = 0.0;
        double dn = 0.0;
        double inv_len2 = 0.0;
        TaxiwayEdge edge;
    };

    std::string icao;
    std::string name;
    double ref_lat_deg = 0.0;
    double ref_lon_deg = 0.0;
    double elevation_ft = 0.0;
    double mag_variation_deg = 13.0;
    double pattern_altitude_agl_ft = 1000.0;
    AirportFrequencies frequencies;
    std::map<std::string, AirportNode> nodes;
    std::vector<TaxiwayEdge> edges;
    std::map<std::string, Runway> runways;

    void rebuild_index();

    [[nodiscard]] EnuCoord node_enu(const std::string& node_id) const;
    [[nodiscard]] std::vector<AdjEntry> neighbors(
        const std::string& node_id, bool include_runway = true) const;

    [[nodiscard]] EnuCoord latlon_to_enu(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] LatLon enu_to_latlon(double east_m, double north_m) const noexcept;

    struct RunwayEndRef {
        const Runway& runway;
        const RunwayThreshold& thr;
        const RunwayThreshold& opp;
    };
    [[nodiscard]] RunwayEndRef get_runway_by_end(const std::string& ident) const;

    [[nodiscard]] const TaxiwayEdge* edge_between(
        const std::string& u, const std::string& v) const noexcept;

    [[nodiscard]] std::vector<std::string> extract_taxiway_sequence(
        const std::vector<AirportNode>& route) const;

    [[nodiscard]] std::string nearest_node_id(
        double lat_deg, double lon_deg, bool exclude_runway = true) const;

    [[nodiscard]] std::vector<AirportNode> route_a_star(
        const std::string& start_id,
        const std::string& goal_id,
        bool allow_runway = false,
        double turn_penalty_m = 12.0,
        const std::vector<std::string>& preferred_taxiways = {},
        const std::unordered_set<std::string>& blocked_taxiways = {},
        const std::unordered_set<std::string>& blocked_nodes = {}) const;

    [[nodiscard]] std::pair<double, const TaxiwayEdge*> nearest_taxiway_distance_m(
        double lat_deg, double lon_deg, bool include_runway = false) const noexcept;

    [[nodiscard]] std::string surface_at(double lat_deg, double lon_deg) const;

    [[nodiscard]] std::optional<ClosestRunwayProjection> closest_runway_projection(
        double lat_deg, double lon_deg) const;

    [[nodiscard]] nlohmann::json to_json() const;
    static Airport from_json(const nlohmann::json& j);
    static Airport from_json_string(const std::string& text);

private:
    std::unordered_map<std::string, EnuCoord> node_enu_;
    std::unordered_map<std::string, std::vector<AdjEntry>> adj_;
    double m_per_deg_lat_ = 110992.0;
    double m_per_deg_lon_ = 88475.0;
    std::vector<SegmentEntry> taxi_segs_;
    std::vector<SegmentEntry> all_segs_;
};

inline constexpr std::array<const char*, 25> NORCAL_AIRPORT_ICAOS = {
    "KPAO", "KSQL", "KHAF", "KSFO", "KMRY",
    "KSJC", "KRHV", "KWVI", "1C9",
    "KOAK", "KHWD", "KCCR", "KLVK",
    "KDVO", "KAPC", "KSTS",
    "KSAC", "KSCK", "KMOD",
    "O22", "KPVF", "KGOO", "KTVL", "KTRK", "KRNO",
};

[[nodiscard]] Airport build_kpao_airport();
[[nodiscard]] std::vector<std::string> list_available_airports(
    const std::filesystem::path& data_dir = "data");
[[nodiscard]] Airport load_airport(
    const std::string& icao, const std::filesystem::path& data_dir = "data");
[[nodiscard]] std::map<std::string, Airport> load_norcal_airports(
    const std::filesystem::path& data_dir = "data");

}  // namespace leftseat::chart
