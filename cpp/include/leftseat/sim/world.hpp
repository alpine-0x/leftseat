#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/chart_world.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/tracon.hpp"
#include "leftseat/sim/truth.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace leftseat::sim {

struct WindSample {
    double north_fps = 0.0;
    double east_fps = 0.0;
    double down_fps = 0.0;
};

struct WindModel {
    double wind_from_true_deg = 0.0;
    double speed_kt = 0.0;
    double gust_kt = 0.0;
    double dir_var_deg = 0.0;
    double vertical_gust_fps = 0.0;
    std::uint64_t seed = 42;
    std::array<double, 6> phases{};

    WindModel();
    WindModel(
        double wind_from_true_deg,
        double speed_kt,
        double gust_kt = 0.0,
        double dir_var_deg = 0.0,
        double vertical_gust_fps = 0.0,
        std::uint64_t seed = 42);

    [[nodiscard]] WindSample sample_ne_down_fps(
        double sim_time_s, double alt_agl_ft = 0.0) const noexcept;

    [[nodiscard]] static WindModel calm();
    [[nodiscard]] static WindModel crosswind_for_runway(
        double runway_heading_true_deg,
        double crosswind_kt,
        double gust_kt = 4.0,
        bool from_right = true,
        double headwind_kt = 2.0,
        double dir_var_deg = 6.0,
        double vertical_gust_fps = 1.2,
        std::uint64_t seed = 42);
};

class DrydenTurbulence {
public:
    explicit DrydenTurbulence(std::uint64_t seed = 101);
    void reset(std::optional<std::uint64_t> seed = std::nullopt);
    WindSample sample(
        double sim_time_s, double intensity, double tas_kt, double alt_agl_ft);

private:
    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    double u_ = 0.0;
    double v_ = 0.0;
    double w_ = 0.0;
    std::optional<double> last_t_;
};

struct AtmosphericLayer {
    double altitude_msl_ft = 0.0;
    double temp_offset_c = 0.0;
    std::optional<double> wind_from_true_deg;
    std::optional<double> wind_speed_kt;
};

struct VerticalAtmosphereProfile {
    std::vector<AtmosphericLayer> layers;

    [[nodiscard]] bool empty() const noexcept { return layers.empty(); }
    [[nodiscard]] double temp_offset_at_msl_ft(double alt_msl_ft) const noexcept;
    [[nodiscard]] std::optional<std::pair<double, double>> wind_aloft_ne_fps_at_msl_ft(
        double alt_msl_ft) const noexcept;
};

struct WeatherCell {
    std::string name;
    double center_lat_deg = 0.0;
    double center_lon_deg = 0.0;
    double radius_nm = 15.0;
    double spawn_sim_time_s = 0.0;
    double drift_heading_true_deg = 0.0;
    double drift_speed_kt = 0.0;
    WindModel wind = WindModel::calm();
    std::optional<double> wind_aloft_from_deg;
    std::optional<double> wind_aloft_speed_kt;
    double wind_aloft_ref_ft = 6000.0;
    double turbulence_intensity = 0.0;
    double oat_sl_c = 15.0;
    double dewpoint_sl_c = 8.0;
    double altimeter_inhg = 29.92;
    double cloud_base_msl_ft = 12000.0;
    double cloud_top_msl_ft = 15000.0;
    double visibility_sm = 10.0;
    PrecipType precip_type = PrecipType::NONE;
    double precip_rate_norm = 0.0;
    double nexrad_dbz = 0.0;
    bool is_convective = false;
    double updraft_core_fpm = 0.0;
    double outflow_gust_kt = 0.0;
    double lightning_intensity = 0.0;
    double downdraft_fpm = 0.0;

    [[nodiscard]] chart::LatLon position_at(double sim_time_s) const noexcept;
    [[nodiscard]] double weight_at(
        double lat_deg, double lon_deg, double sim_time_s = 0.0) const noexcept;
    [[nodiscard]] double effective_nexrad_dbz() const noexcept;
    [[nodiscard]] WindSample wind_ne_down_fps(
        double sim_time_s, double alt_msl_ft, double alt_agl_ft) const noexcept;
};

class WorldModel {
public:
    explicit WorldModel(
        const chart::Airport& airport = chart::build_kpao_airport(),
        const WindModel& wind = WindModel::calm(),
        double oat_c = 15.0,
        double dewpoint_c = 8.0,
        double relative_humidity = 0.55,
        double altimeter_inhg = 29.92,
        double visibility_sm = 10.0,
        double ceiling_agl_ft = 12000.0,
        bool visible_moisture = false,
        std::optional<chart::ChartWorld> chart_world = std::nullopt,
        std::vector<WeatherCell> weather_cells = {},
        double turbulence_intensity = 0.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY,
        std::uint64_t seed = 42,
        bool has_terrain = true);

    [[nodiscard]] static WorldModel norcal(
        const std::string& primary_icao = "KPAO",
        const WindModel& wind = WindModel::calm(),
        std::vector<WeatherCell> weather_cells = {},
        double oat_c = 15.0,
        double dewpoint_c = 8.0,
        double altimeter_inhg = 29.92,
        double turbulence_intensity = 0.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY,
        std::uint64_t seed = 42,
        const std::filesystem::path& data_dir = {});

    void add_airport(const chart::Airport& airport);
    void add_weather_cell(const WeatherCell& cell);

    [[nodiscard]] double terrain_elevation_ft(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] const chart::Airport& nearest_airport(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] std::string surface_type_at(double lat_deg, double lon_deg) const;
    [[nodiscard]] double airport_contaminant_depth_mm(const std::string& icao) const noexcept;

    [[nodiscard]] EnvironmentState sample_env(
        double sim_time_s = 0.0,
        double alt_agl_ft = 0.0,
        std::optional<double> lat_deg = std::nullopt,
        std::optional<double> lon_deg = std::nullopt,
        std::optional<double> alt_msl_ft = std::nullopt,
        double tas_kt = 0.0);

    [[nodiscard]] FisbMetar metar(
        const std::optional<std::string>& icao = std::nullopt,
        std::optional<double> lat_deg = std::nullopt,
        std::optional<double> lon_deg = std::nullopt,
        double sim_time_s = 0.0) const;

    [[nodiscard]] std::vector<FisbNexradCell> sample_fisb_nexrad(
        double sim_time_s = 0.0) const;

    [[nodiscard]] bool compute_runway_in_sight(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double heading_true_deg,
        const EnvironmentState& env,
        bool weight_on_wheels = false) const;

    [[nodiscard]] std::pair<chart::IlsReading, chart::VorReading> sample_nav_aids(
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double nav_freq_mhz,
        double obs_deg = 0.0) const noexcept;

    [[nodiscard]] const chart::Airport& primary_airport() const noexcept { return airport_; }
    [[nodiscard]] const chart::ChartWorld& chart_world() const noexcept { return chart_; }
    [[nodiscard]] chart::ChartWorld& chart_world_mut() noexcept { return chart_; }
    [[nodiscard]] const std::map<std::string, chart::Airport>& airports() const noexcept {
        return chart_.airports;
    }
    [[nodiscard]] const chart::TerrainGrid* terrain_ptr() const noexcept {
        return has_terrain_ ? &chart_.terrain : nullptr;
    }
    [[nodiscard]] const chart::ObstacleCatalog& obstacles() const noexcept {
        return chart_.obstacles;
    }
    [[nodiscard]] const chart::AirspaceCatalog& airspace() const noexcept {
        return chart_.airspace;
    }
    [[nodiscard]] const chart::ProcedureCatalog& procedures() const noexcept {
        return chart_.procedures;
    }
    [[nodiscard]] const chart::TraconSectorCatalog& tracon() const noexcept {
        return chart_.tracon;
    }

    WindModel wind;
    std::vector<WeatherCell> weather_cells;
    VerticalAtmosphereProfile vertical_profile;
    double turbulence_intensity = 0.0;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    double contaminant_depth_mm = 0.0;
    PrecipType default_precip_type = PrecipType::NONE;
    double default_precip_rate_norm = 0.0;
    std::unordered_map<std::string, chart::SurfaceContamination> airport_surface_overrides;
    double oat_c = 15.0;
    double dewpoint_c = 8.0;
    double relative_humidity = 0.55;
    double altimeter_inhg = 29.92;
    double visibility_sm = 10.0;
    double ceiling_agl_ft = 12000.0;
    bool visible_moisture = false;

private:
    void rebuild_ils_index();
    [[nodiscard]] static double station_qnh_inhg(
        double p_sl_inhg, double elev_ft, double oat_sl_c) noexcept;
    struct SurfacePrecipSample {
        PrecipType precip_type = PrecipType::NONE;
        double precip_rate_norm = 0.0;
        double oat_surface_c = 15.0;
    };
    [[nodiscard]] SurfacePrecipSample sample_airport_surface_precip(
        const chart::Airport& ap, double sim_time_s, double live_base_oat_sl) const noexcept;

    chart::Airport airport_;
    chart::ChartWorld chart_;
    bool has_terrain_ = true;
    DrydenTurbulence dryden_;

    double base_isa_delta_t_c_ = 0.0;
    double base_oat_sl_c_ = 15.0;
    double base_dew_sl_c_ = 8.0;
    std::optional<double> last_contam_sim_time_s_;
    std::unordered_map<std::string, double> airport_contaminant_depth_mm_;
    double last_seeded_contaminant_depth_mm_ = 0.0;

    std::vector<chart::IlsApproach> ils_list_;
    std::unordered_map<int, std::vector<std::size_t>> ils_by_chan_;
    std::unordered_map<int, std::vector<std::size_t>> vor_by_chan_;
    struct AirportCoord {
        const chart::Airport* airport = nullptr;
        double lat = 0.0;
        double lon = 0.0;
    };
    std::vector<AirportCoord> airport_coords_;

    FisbMetar cached_metar_{};
    EnvironmentState env_buf_{};
};

}  // namespace leftseat::sim
