#pragma once

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/terrain.hpp"

#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

namespace leftseat::chart {

struct TraconSector {
    std::string id;
    std::string name;
    std::string facility_callsign;
    std::string facility_type;  // "APPROACH" or "CENTER"
    double freq_mhz = 0.0;
    std::vector<double> alt_freqs_mhz;
    std::vector<std::string> airports;
    std::vector<LatLon> polygon_latlon;
    double base_mva_ft = 2000.0;
    bool is_mountainous = false;
    double centroid_lat_deg = 37.8;
    double centroid_lon_deg = -121.5;
    double min_lat = 36.2;
    double max_lat = 39.8;
    double min_lon = -123.3;
    double max_lon = -119.5;

    [[nodiscard]] bool contains(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] bool matches_frequency(double freq_mhz_q, double tol_mhz = 0.025) const noexcept;
    [[nodiscard]] double distance_to_boundary_nm(double lat_deg, double lon_deg) const noexcept;

    [[nodiscard]] nlohmann::json to_json() const;
    static TraconSector from_json(const nlohmann::json& j);
};

class TraconSectorCatalog {
public:
    explicit TraconSectorCatalog(std::vector<TraconSector> sectors = {});

    [[nodiscard]] std::size_t size() const noexcept { return sectors_.size(); }
    [[nodiscard]] const std::vector<TraconSector>& sectors() const noexcept { return sectors_; }
    [[nodiscard]] const TraconSector* get(const std::string& sector_id) const;
    [[nodiscard]] std::uint8_t sector_enum(const std::string& sector_id) const noexcept;

    [[nodiscard]] const TraconSector& sector_at(double lat_deg, double lon_deg) const;
    [[nodiscard]] const TraconSector& sector_at_with_hysteresis(
        double lat_deg,
        double lon_deg,
        const std::string& current_sector_id,
        double hysteresis_nm = 1.5) const;

    [[nodiscard]] const TraconSector* sector_for_frequency(
        double freq_mhz,
        double lat_deg,
        double lon_deg,
        double tol_mhz = 0.025) const;

    [[nodiscard]] const TraconSector& sector_for_airport(const std::string& icao) const;

    [[nodiscard]] double minimum_vectoring_altitude_ft(
        const TraconSector& sector,
        double lat_deg,
        double lon_deg,
        const TerrainGrid* terrain) const noexcept;

    [[nodiscard]] nlohmann::json to_json() const;

private:
    std::vector<TraconSector> sectors_;
    std::unordered_map<std::string, std::size_t> by_id_;
    std::unordered_map<std::string, std::size_t> by_airport_;
};

[[nodiscard]] TraconSectorCatalog build_norcal_tracon_catalog();

}  // namespace leftseat::chart
