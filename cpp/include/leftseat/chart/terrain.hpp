#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace leftseat::chart {

class ObstacleCatalog;

struct EmergencyField {
    std::string id;
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double heading_true_deg = 0.0;
    double length_ft = 0.0;
    double width_ft = 0.0;
    std::string surface = "AG_FIELD";

    [[nodiscard]] nlohmann::json to_json() const;
    static EmergencyField from_json(const nlohmann::json& j);
};

[[nodiscard]] const std::vector<EmergencyField>& default_emergency_fields();
[[nodiscard]] std::vector<EmergencyField> load_emergency_fields(
    const std::filesystem::path& fields_path);

class TerrainGrid {
public:
    TerrainGrid() = default;
    TerrainGrid(
        double lat_min_deg,
        double lat_max_deg,
        double lon_min_deg,
        double lon_max_deg,
        std::size_t n_lat,
        std::size_t n_lon,
        std::vector<float> elev_ft_grid,
        std::vector<EmergencyField> emergency_fields = {},
        std::vector<std::uint8_t> water_mask_bits = {});

    [[nodiscard]] static TerrainGrid load_nsrm(
        const std::filesystem::path& bin_path,
        const std::filesystem::path& fields_path = {});

    void set_obstacle_catalog(const ObstacleCatalog* catalog) noexcept {
        obstacle_catalog_ = catalog;
    }
    [[nodiscard]] const ObstacleCatalog* obstacle_catalog() const noexcept {
        return obstacle_catalog_;
    }

    [[nodiscard]] double lat_min_deg() const noexcept { return lat_min_deg_; }
    [[nodiscard]] double lat_max_deg() const noexcept { return lat_max_deg_; }
    [[nodiscard]] double lon_min_deg() const noexcept { return lon_min_deg_; }
    [[nodiscard]] double lon_max_deg() const noexcept { return lon_max_deg_; }
    [[nodiscard]] std::size_t n_lat() const noexcept { return n_lat_; }
    [[nodiscard]] std::size_t n_lon() const noexcept { return n_lon_; }
    [[nodiscard]] double dlat() const noexcept { return dlat_; }
    [[nodiscard]] double dlon() const noexcept { return dlon_; }

    [[nodiscard]] const std::vector<float>& elev_ft_grid() const noexcept { return elev_ft_grid_; }
    [[nodiscard]] const std::vector<std::uint8_t>& water_mask_bits() const noexcept {
        return water_mask_bits_;
    }
    [[nodiscard]] bool has_water_mask() const noexcept { return !water_mask_bits_.empty(); }

    [[nodiscard]] const std::vector<EmergencyField>& emergency_fields() const noexcept {
        return emergency_fields_;
    }
    void set_emergency_fields(std::vector<EmergencyField> fields) {
        emergency_fields_ = std::move(fields);
    }

    [[nodiscard]] double elevation_ft(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] bool is_water(double lat_deg, double lon_deg) const noexcept;
    [[nodiscard]] bool is_water_cell(std::size_t i, std::size_t j) const noexcept;
    [[nodiscard]] std::pair<double, double> gradient_en(
        double lat_deg, double lon_deg, double span_m = 1000.0) const noexcept;
    [[nodiscard]] double slope_deg(double lat_deg, double lon_deg) const noexcept;

    [[nodiscard]] std::pair<double, double> raycast_ridge_clearance_ft(
        double lat1,
        double lon1,
        double alt1_ft,
        double lat2,
        double lon2,
        double alt2_ft,
        double step_m = 250.0,
        double clearance_pad_ft = 50.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] double raycast_glide_impact_m(
        double lat_deg,
        double lon_deg,
        double start_alt_msl_ft,
        double azimuth_true_deg,
        double eff_ld,
        double max_dist_m = 45000.0,
        double step_m = 250.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] std::array<double, 36> raycast_glide_ring_m(
        double lat_deg,
        double lon_deg,
        const std::array<double, 36>& start_alts_msl_ft,
        const std::array<double, 36>& eff_lds,
        double max_dist_m = 45000.0,
        double step_m = 250.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] double max_elevation_along_segment_ft(
        double lat1_deg,
        double lon1_deg,
        double lat2_deg,
        double lon2_deg,
        int samples = 40,
        double corridor_half_width_deg = 0.025,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] std::vector<std::pair<const EmergencyField*, double>> nearby_emergency_fields(
        double lat_deg, double lon_deg, double radius_m = 30000.0) const;

    [[nodiscard]] std::size_t water_cell_count() const noexcept;
    [[nodiscard]] float min_elevation_ft() const noexcept;
    [[nodiscard]] float max_elevation_ft() const noexcept;

private:
    double lat_min_deg_ = 36.2;
    double lat_max_deg_ = 39.8;
    double lon_min_deg_ = -123.3;
    double lon_max_deg_ = -119.5;
    std::size_t n_lat_ = 0;
    std::size_t n_lon_ = 0;
    double dlat_ = 0.004;
    double dlon_ = 0.004;
    std::vector<float> elev_ft_grid_;
    std::vector<EmergencyField> emergency_fields_;
    std::vector<std::uint8_t> water_mask_bits_;
    const ObstacleCatalog* obstacle_catalog_ = nullptr;
};

[[nodiscard]] TerrainGrid build_norcal_terrain_grid(
    const std::vector<std::array<double, 3>>& airport_flattening = {});

[[nodiscard]] TerrainGrid load_norcal_terrain(
    const std::filesystem::path& data_dir = "data");

// ---------------------------------------------------------------------------
// 36-Azimuth Glide Ring & Emergency Site Scorer
// ---------------------------------------------------------------------------

struct GlidePolarParams {
    double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD;
    double best_glide_ias_kt = leftseat::pilot::spec::BEST_GLIDE_IAS_KT;
    double flaps_deg = 0.0;
};

[[nodiscard]] double compute_effective_glide_ratio(
    double bearing_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double alt_msl_ft,
    double oat_c,
    const GlidePolarParams& polar) noexcept;

[[nodiscard]] double compute_effective_glide_ratio(
    double bearing_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double alt_msl_ft = 1500.0,
    double oat_c = 15.0,
    double flaps_deg = 0.0,
    double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD,
    double best_glide_ias_kt = leftseat::pilot::spec::BEST_GLIDE_IAS_KT) noexcept;

[[nodiscard]] double compute_turn_altitude_loss_ft(
    double turn_angle_deg,
    double alt_msl_ft,
    double oat_c,
    double bank_deg,
    const GlidePolarParams& polar) noexcept;

[[nodiscard]] double compute_turn_altitude_loss_ft(
    double turn_angle_deg,
    double alt_msl_ft = 1500.0,
    double oat_c = 15.0,
    double bank_deg = 30.0,
    double best_glide_ias_kt = leftseat::pilot::spec::BEST_GLIDE_IAS_KT,
    double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD) noexcept;

[[nodiscard]] std::array<LatLon, 36> compute_glide_ring(
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps = 0.0,
    double wind_north_mps = 0.0,
    double oat_c = 15.0,
    double flaps_deg = 0.0,
    bool prop_windmilling = false,
    double weight_scale_factor = 1.0,
    bool airframe_icing_suspected = false,
    double base_seized_ld = leftseat::pilot::spec::SEIZED_PROP_LD,
    double fallback_ground_elev_ft = 0.0);

struct GlideCandidate {
    std::string site_id;
    std::string name;
    std::string site_type;  // "RUNWAY", "EMERGENCY_FIELD", "FORWARD_CORRIDOR", "WATER_DITCHING"
    std::optional<std::string> airport_icao;
    std::optional<std::string> runway_end_id;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double heading_true_deg = 0.0;
    double length_ft = 0.0;
    double width_ft = 0.0;
    double distance_m = 0.0;
    double bearing_true_deg = 0.0;
    double turn_angle_deg = 0.0;
    double turn_alt_loss_ft = 0.0;
    double eff_ld = 8.4;
    double height_margin_ft = 0.0;
    bool reachable = false;
    bool is_turnback = false;
    double score = 0.0;
};

struct GlideSolution {
    double sim_time_s = 0.0;
    GlideCandidate best_candidate;
    std::vector<GlideCandidate> candidates;
    bool turnback_viable = false;
    double turnback_margin_ft = -999.0;
    std::array<LatLon, 36> footprint_ring_latlon{};
};

[[nodiscard]] GlideSolution score_emergency_sites(
    const std::map<std::string, Airport>& airports,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double sim_time_s,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps = 0.0,
    double wind_north_mps = 0.0,
    double oat_c = 15.0,
    double flaps_deg = 0.0,
    bool prop_windmilling = false,
    double weight_scale_factor = 1.0,
    bool airframe_icing_suspected = false,
    double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD);

class GlideFootprintSolver {
public:
    static constexpr double UPDATE_INTERVAL_S = 0.5;
    static constexpr double EFATO_LOW_AGL_FT = leftseat::pilot::spec::EFATO_LOW_AGL_FT;
    static constexpr double TURNBACK_RESERVE_FT = leftseat::pilot::spec::TURNBACK_RESERVE_FT;

    explicit GlideFootprintSolver(
        const std::map<std::string, Airport>* airports,
        const TerrainGrid* terrain = nullptr,
        const ObstacleCatalog* obstacles = nullptr,
        double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD) noexcept;

    void reset() noexcept;

    [[nodiscard]] const GlideSolution& maybe_update(
        double sim_time_s,
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double heading_true_deg,
        double wind_east_mps = 0.0,
        double wind_north_mps = 0.0,
        double oat_c = 15.0,
        double flaps_deg = 0.0,
        bool force = false,
        bool prop_windmilling = false,
        double weight_scale_factor = 1.0,
        bool airframe_icing_suspected = false);

    [[nodiscard]] GlideSolution solve(
        double sim_time_s,
        double lat_deg,
        double lon_deg,
        double alt_msl_ft,
        double heading_true_deg,
        double wind_east_mps = 0.0,
        double wind_north_mps = 0.0,
        double oat_c = 15.0,
        double flaps_deg = 0.0,
        bool prop_windmilling = false,
        double weight_scale_factor = 1.0,
        bool airframe_icing_suspected = false) const;

    [[nodiscard]] const std::optional<GlideSolution>& last_solution() const noexcept {
        return last_solution_;
    }

private:
    const std::map<std::string, Airport>* airports_ = nullptr;
    const TerrainGrid* terrain_ = nullptr;
    const ObstacleCatalog* obstacles_ = nullptr;
    double base_clean_ld_ = 8.4;
    double last_solve_t_ = -1000.0;
    std::optional<GlideSolution> last_solution_;
};

}  // namespace leftseat::chart
