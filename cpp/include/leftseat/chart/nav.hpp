#pragma once

#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::chart {

struct AirportFrequencies {
    bool towered = true;
    std::string airspace_class = "D";
    std::optional<double> atis_mhz;
    std::optional<double> ground_mhz;
    std::optional<double> tower_mhz;
    std::optional<double> ctaf_mhz;
    std::optional<double> approach_mhz;

    [[nodiscard]] double primary_ground_freq() const noexcept;
    [[nodiscard]] double primary_tower_freq() const noexcept;

    [[nodiscard]] nlohmann::json to_json() const;
    static AirportFrequencies from_json(const nlohmann::json& j);
};

struct IlsApproach {
    std::string ident;
    double freq_mhz = 0.0;
    double course_true_deg = 0.0;
    double course_mag_deg = 0.0;
    double glideslope_deg = 3.0;
    double loc_lat_deg = 0.0;
    double loc_lon_deg = 0.0;
    double gs_lat_deg = 0.0;
    double gs_lon_deg = 0.0;
    double gs_elev_ft = 0.0;
    double range_nm = 18.0;

    [[nodiscard]] nlohmann::json to_json() const;
    static IlsApproach from_json(const nlohmann::json& j);
};

struct VorBeacon {
    std::string ident;
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double freq_mhz = 0.0;
    double mag_variation_deg = 13.0;
    bool has_dme = true;
    double range_nm = 60.0;

    [[nodiscard]] nlohmann::json to_json() const;
    static VorBeacon from_json(const nlohmann::json& j);
};

struct IlsReading {
    bool valid = false;
    bool gs_valid = false;
    std::string ident;
    double loc_dots = 0.0;
    double gs_dots = 0.0;
    double distance_nm = 0.0;
};

struct VorReading {
    bool valid = false;
    std::string ident;
    double radial_mag_deg = 0.0;
    double cdi_dots = 0.0;
    std::string to_from = "OFF";  // "TO", "FROM", "OFF"
    double dme_nm = 0.0;
};

[[nodiscard]] const std::vector<VorBeacon>& norcal_vors();

[[nodiscard]] IlsReading compute_ils_reading(
    const IlsApproach& ils,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft) noexcept;

[[nodiscard]] VorReading compute_vor_reading(
    const VorBeacon& vor,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double obs_deg = 0.0) noexcept;

}  // namespace leftseat::chart
