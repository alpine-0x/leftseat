#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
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

enum class PropState : std::uint8_t {
    SEIZED = 0,
    WINDMILLING = 1,
};

enum class IcingState : std::uint8_t {
    CLEAN = 0,
    AIRFRAME_ICING_SUSPECTED = 1,
};

enum class SolvePolicy : std::uint8_t {
    CACHED = 0,
    FORCE_RECOMPUTE = 1,
};

struct EmergencyField {
    std::string id;
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double elevation_ft = 0.0;
    double heading_true_deg = 0.0;
    double length_ft = 0.0;
    double width_ft = 0.0;
    SurfaceType surface = SurfaceType::AG_FIELD;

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
        LatLonBox bounds,
        GridDimensions dims,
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

    [[nodiscard]] LatLonBox bounds() const noexcept {
        return {lat_min_deg_, lat_max_deg_, lon_min_deg_, lon_max_deg_};
    }
    [[nodiscard]] GridDimensions dims() const noexcept {
        return {static_cast<std::uint16_t>(n_lat_), static_cast<std::uint16_t>(n_lon_)};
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

    [[nodiscard]] double elevation_ft(LatLon pos) const noexcept;
    [[nodiscard]] bool is_water(LatLon pos) const noexcept;
    [[nodiscard]] bool is_water_cell(std::size_t i, std::size_t j) const noexcept;
    [[nodiscard]] std::pair<double, double> gradient_en(
        LatLon pos, double span_m = 1000.0) const noexcept;
    [[nodiscard]] double slope_deg(LatLon pos) const noexcept;

    [[nodiscard]] std::pair<double, double> raycast_ridge_clearance_ft(
        const GeoSegment3D& seg,
        double step_m = 250.0,
        double clearance_pad_ft = 50.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] double raycast_glide_impact_m(
        const GeoPosition& start,
        double azimuth_true_deg,
        double eff_ld,
        double max_dist_m = 45000.0,
        double step_m = 250.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] std::array<double, 36> raycast_glide_ring_m(
        LatLon pos,
        const std::array<double, 36>& start_alts_msl_ft,
        const std::array<double, 36>& eff_lds,
        double max_dist_m = 45000.0,
        double step_m = 250.0,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] double max_elevation_along_segment_ft(
        const GeoSegment2D& seg,
        int samples = 40,
        double corridor_half_width_deg = 0.025,
        const ObstacleCatalog* obstacle_catalog = nullptr) const;

    [[nodiscard]] std::vector<std::pair<const EmergencyField*, double>> nearby_emergency_fields(
        LatLon pos, double radius_m = 30000.0) const;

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
    WindVectorMps wind,
    double alt_msl_ft = 1500.0,
    double oat_c = 15.0,
    const GlidePolarParams& polar = {}) noexcept;

[[nodiscard]] double compute_turn_altitude_loss_ft(
    double turn_angle_deg,
    double alt_msl_ft = 1500.0,
    double oat_c = 15.0,
    double bank_deg = 30.0,
    const GlidePolarParams& polar = {}) noexcept;

struct GlideQuery {
    const std::map<std::string, Airport>* airports = nullptr;
    const TerrainGrid* terrain = nullptr;
    const ObstacleCatalog* obstacles = nullptr;
    double sim_time_s = 0.0;
    GeoPosition pos{};
    double heading_true_deg = 0.0;
    WindVectorMps wind{};
    double oat_c = 15.0;
    double flaps_deg = 0.0;
    PropState prop_state = PropState::SEIZED;
    double weight_scale_factor = 1.0;
    IcingState icing_state = IcingState::CLEAN;
    double base_clean_ld = leftseat::pilot::spec::BASE_CLEAN_LD;
    double base_seized_ld = leftseat::pilot::spec::SEIZED_PROP_LD;
    double fallback_ground_elev_ft = 0.0;
};

[[nodiscard]] std::array<LatLon, 36> compute_glide_ring(const GlideQuery& query);

struct GlideCandidate {
    std::string site_id;
    std::string name;
    EmergencySiteType site_type = EmergencySiteType::RUNWAY;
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

[[nodiscard]] GlideSolution score_emergency_sites(const GlideQuery& query);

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
        const GlideQuery& query,
        SolvePolicy policy = SolvePolicy::CACHED);

    [[nodiscard]] GlideSolution solve(const GlideQuery& query) const;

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
