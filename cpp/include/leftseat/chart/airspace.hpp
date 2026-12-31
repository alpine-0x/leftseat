#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/geo.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace leftseat::chart {

enum class AirspaceClass : std::uint8_t {
    B = 0,
    C = 1,
    D = 2,
    RESTRICTED = 3,
};

[[nodiscard]] const char* airspace_class_to_string(AirspaceClass c) noexcept;
[[nodiscard]] AirspaceClass airspace_class_from_string(const std::string& s);

struct AirspaceShelf {
    std::string id;
    std::string name;
    AirspaceClass airspace_class = AirspaceClass::B;
    std::optional<std::string> primary_icao;
    double floor_msl_ft = 0.0;
    double ceiling_msl_ft = 10000.0;
    bool floor_is_surface = false;
    double center_lat_deg = 0.0;
    double center_lon_deg = 0.0;
    double inner_radius_nm = 0.0;
    double outer_radius_nm = 0.0;
    std::optional<double> azimuth_start_deg;
    std::optional<double> azimuth_end_deg;
    std::vector<LatLon> polygon_latlon;

    [[nodiscard]] bool contains_2d(
        double lat_deg, double lon_deg, double lateral_pad_m = 0.0) const noexcept;
    [[nodiscard]] bool contains_alt(
        double alt_msl_ft, double vertical_pad_ft = 0.0) const noexcept;
    [[nodiscard]] bool contains_3d(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double lateral_pad_m = 0.0,
        double vertical_pad_ft = 0.0) const noexcept;
    [[nodiscard]] double horizontal_distance_m(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] bool segment_penetrates_3d(
        double lat1_deg,
        double lon1_deg,
        double alt1_msl_ft,
        double lat2_deg,
        double lon2_deg,
        double alt2_msl_ft,
        int samples = 24,
        double lateral_pad_m = 0.0,
        double vertical_pad_ft = 0.0) const noexcept;

    [[nodiscard]] nlohmann::json to_json() const;
    static AirspaceShelf from_json(const nlohmann::json& j);
};

class AirspaceCatalog {
public:
    explicit AirspaceCatalog(std::vector<AirspaceShelf> shelves = {});

    [[nodiscard]] std::size_t size() const noexcept { return shelves_.size(); }
    [[nodiscard]] bool empty() const noexcept { return shelves_.empty(); }
    [[nodiscard]] const std::vector<AirspaceShelf>& shelves() const noexcept { return shelves_; }
    [[nodiscard]] const AirspaceShelf* get(const std::string& shelf_id) const;

    [[nodiscard]] std::vector<const AirspaceShelf*> shelves_at(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double lateral_pad_m = 0.0,
        double vertical_pad_ft = 0.0) const;

    [[nodiscard]] const AirspaceShelf* highest_class_at(
        double lat_deg, double lon_deg, double alt_msl_ft) const;

    [[nodiscard]] std::vector<const AirspaceShelf*> segment_penetrations(
        double lat1_deg,
        double lon1_deg,
        double alt1_msl_ft,
        double lat2_deg,
        double lon2_deg,
        double alt2_msl_ft,
        bool avoid_class_b = false,
        bool avoid_class_c = false,
        const std::unordered_set<std::string>& cleared_icaos = {},
        int samples = 28,
        double lateral_pad_m = 0.0,
        double vertical_pad_ft = 0.0) const;

    [[nodiscard]] double min_distance_to_class_m(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        AirspaceClass airspace_class) const noexcept;

    [[nodiscard]] static bool is_shelf_forbidden(
        const AirspaceShelf& shelf,
        bool avoid_class_b,
        bool avoid_class_c,
        const std::unordered_set<std::string>& cleared_upper);

    [[nodiscard]] nlohmann::json to_json() const;

private:
    struct IndexedEntry {
        std::size_t idx = 0;
        double floor_ft = 0.0;
        double ceil_ft = 10000.0;
        bool floor_is_surface = false;
        double min_lat = 0.0;
        double max_lat = 0.0;
        double min_lon = 0.0;
        double max_lon = 0.0;
        double c_lat = 0.0;
        double c_lon = 0.0;
        double m_lat = 0.0;
        double m_lon = 0.0;
        double inner_m = 0.0;
        double outer_m = 0.0;
        std::optional<double> az_start;
        std::optional<double> az_end;
        std::vector<EnuCoord> poly_en;
    };

    std::vector<AirspaceShelf> shelves_;
    std::unordered_map<std::string, std::size_t> by_id_;
    std::vector<IndexedEntry> entries_;
    std::unordered_map<AirspaceClass, std::vector<std::size_t>> by_class_;
};

[[nodiscard]] AirspaceCatalog build_norcal_airspace(const std::map<std::string, Airport>& airports);

}  // namespace leftseat::chart
