#pragma once

#include "leftseat/chart/airport.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace leftseat::chart {

class TerrainGrid;

struct VerticalObstacle {
    std::string id;
    std::string kind;  // "TOWER" | "HANGAR" | "TERMINAL" | "SKYSCRAPER" | "BRIDGE" | "MAST" | "TREES"
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double base_elev_ft = 0.0;
    double height_agl_ft = 0.0;
    double width_m = 0.0;
    double depth_m = 0.0;
    double heading_true_deg = 0.0;
    bool lit_beacon = false;
    std::optional<std::string> airport_icao;

    [[nodiscard]] double top_msl_ft() const noexcept { return base_elev_ft + height_agl_ft; }

    [[nodiscard]] nlohmann::json to_json() const;
    static VerticalObstacle from_json(const nlohmann::json& j);
};

class ObstacleCatalog {
public:
    explicit ObstacleCatalog(
        std::vector<VerticalObstacle> obstacles = {},
        double cell_deg = 0.05);

    [[nodiscard]] std::size_t size() const noexcept { return obstacles_.size(); }
    [[nodiscard]] bool empty() const noexcept { return obstacles_.empty(); }
    [[nodiscard]] const std::vector<VerticalObstacle>& obstacles() const noexcept {
        return obstacles_;
    }

    [[nodiscard]] std::vector<std::pair<const VerticalObstacle*, double>> obstacles_near_with_gap(
        double lat_deg,
        double lon_deg,
        double radius_m = 250.0,
        double pad_obb_m = 0.0) const;

    [[nodiscard]] std::vector<const VerticalObstacle*> obstacles_near(
        double lat_deg,
        double lon_deg,
        double radius_m = 250.0) const;

    [[nodiscard]] std::vector<std::pair<const VerticalObstacle*, double>> obstacles_along_segment(
        double lat1_deg,
        double lon1_deg,
        double lat2_deg,
        double lon2_deg,
        double corridor_half_width_m = 120.0) const;

    [[nodiscard]] double max_departure_obstacle_agl_ft(
        const Airport& airport,
        const std::string& runway_end_id,
        double corridor_len_m = 1500.0,
        double corridor_half_width_m = 180.0) const;

    [[nodiscard]] const VerticalObstacle* tower_for_airport(const std::string& icao) const;

    struct ClearanceResult {
        bool clear = true;
        double min_horiz_gap_m = 1e9;
        double min_vert_clearance_ft = 1e9;
        const VerticalObstacle* nearest_obstacle = nullptr;
    };

    [[nodiscard]] ClearanceResult check_clearance(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double horiz_pad_m = 0.0,
        double vert_pad_ft = 0.0,
        double search_radius_m = 250.0) const;

private:
    struct BucketEntry {
        std::size_t idx = 0;
        double lat_deg = 0.0;
        double lon_deg = 0.0;
        double m_lat = 0.0;
        double m_lon = 0.0;
        double ue = 0.0;
        double un = 0.0;
        double re = 0.0;
        double rn = 0.0;
        double hw = 0.0;
        double hd = 0.0;
        double top_msl_ft = 0.0;
    };

    struct CellKey {
        std::int32_t ci = 0;
        std::int32_t cj = 0;
        bool operator==(const CellKey& o) const noexcept { return ci == o.ci && cj == o.cj; }
    };

    struct CellKeyHash {
        std::size_t operator()(const CellKey& k) const noexcept {
            const std::uint64_t key =
                (static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.ci)) << 32) |
                static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.cj));
            return std::hash<std::uint64_t>{}(key);
        }
    };

    std::vector<VerticalObstacle> obstacles_;
    double cell_deg_ = 0.05;
    double inv_cell_deg_ = 20.0;
    std::unordered_map<CellKey, std::vector<BucketEntry>, CellKeyHash> buckets_;
    std::unordered_map<std::string, std::vector<std::size_t>> by_airport_;
};

[[nodiscard]] ObstacleCatalog build_norcal_obstacles(
    const std::map<std::string, Airport>& airports,
    const TerrainGrid* terrain = nullptr);

}  // namespace leftseat::chart
