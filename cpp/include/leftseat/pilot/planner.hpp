#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace leftseat::pilot {

using chart::GlideCandidate;
using chart::GlideFootprintSolver;
using chart::GlideSolution;
using chart::compute_effective_glide_ratio;
using chart::compute_turn_altitude_loss_ft;

enum class RouteWaypointKind : std::uint8_t {
    STANDARD = 0,
    ASTAR_HOP = 1,
    TERRAIN_PASS = 2,
    WEATHER_AVOID = 3,
};

struct RouteWaypoint {
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double target_alt_msl_ft = 0.0;
    double capture_radius_m = 450.0;
    bool is_shelf_step = false;
    RouteWaypointKind kind = RouteWaypointKind::STANDARD;
};

struct FlightPlan {
    chart::Airport departure;
    chart::Airport destination;
    std::string departure_runway_id;
    std::string destination_runway_id;
    std::string departure_parking_id = "PARK_1";
    std::string destination_parking_id = "PARK_1";
    bool is_cross_country = false;
    double cruise_alt_msl_ft = 0.0;
    double cruise_ias_kt = 95.0;
    double max_terrain_ft = 0.0;
    std::vector<RouteWaypoint> waypoints;
    double pattern_entry_lat_deg = 0.0;
    double pattern_entry_lon_deg = 0.0;
    double top_of_descent_dist_m = 0.0;
};

[[nodiscard]] double compute_cold_temp_altitude_correction_ft(
    double airport_oat_c,
    double height_above_airport_ft,
    double airport_elevation_ft = 0.0) noexcept;

[[nodiscard]] bool route_intersects_advecting_nexrad(
    const std::vector<chart::LatLon>& route_pts,
    double cruise_alt_ft,
    const std::vector<chart::FisbNexradCell>& nexrad_cells,
    double groundspeed_est_kt = 95.0,
    double min_dbz = 38.0,
    double clearance_pad_nm = 2.8) noexcept;

[[nodiscard]] std::string choose_best_runway_for_wind(
    const chart::Airport& airport, double wind_from_true_deg);

[[nodiscard]] chart::LatLon compute_pattern_entry_point(
    const chart::Airport& destination,
    const std::string& runway_end_id,
    std::optional<double> downwind_offset_m = std::nullopt,
    double entry_along_m = 1250.0);

[[nodiscard]] std::vector<RouteWaypoint> compute_pattern_entry_waypoints(
    const chart::Airport& destination,
    const std::string& runway_end_id,
    chart::LatLon approach_from,
    chart::PatternEntryMode pattern_entry_mode = chart::PatternEntryMode::AUTO);

struct RoutePlanRequest {
    chart::GeoPosition start{};
    chart::GeoPosition goal{};
    double preferred_cruise_alt_ft = 3500.0;
    const chart::TerrainGrid* terrain = nullptr;
    const chart::ObstacleCatalog* obstacles = nullptr;
    const chart::AirspaceCatalog* airspace = nullptr;
    chart::AirspaceAvoidanceFilter airspace_filter{};
    double min_terrain_clearance_ft = 1000.0;
    double max_ceiling_ft = 11500.0;
    double cell_size_m = 2500.0;
    double lateral_pad_m = 650.0;
    chart::WindVectorMps wind{};
    std::vector<chart::FisbNexradCell> nexrad_cells;
    double groundspeed_est_kt = 95.0;
};

[[nodiscard]] std::vector<RouteWaypoint> plan_xc_route_3d(const RoutePlanRequest& req);

struct FlightPlanRequest {
    const chart::Airport* departure = nullptr;
    const chart::Airport* destination = nullptr;
    std::optional<std::string> departure_runway_id;
    std::optional<std::string> destination_runway_id;
    std::string departure_parking_id = "PARK_1";
    std::string destination_parking_id = "PARK_1";
    std::optional<double> cruise_alt_msl_ft;
    double cruise_ias_kt = 95.0;
    const chart::TerrainGrid* terrain = nullptr;
    const chart::ObstacleCatalog* obstacles = nullptr;
    double wind_from_true_deg = 310.0;
    double min_terrain_clearance_ft = 1200.0;
    const chart::AirspaceCatalog* airspace = nullptr;
    chart::AirspaceAvoidanceFilter airspace_filter{};
    chart::PatternEntryMode pattern_entry_mode = chart::PatternEntryMode::AUTO;
    chart::WindVectorMps wind{};
    std::vector<chart::FisbNexradCell> nexrad_cells;
    double groundspeed_est_kt = 95.0;
};

[[nodiscard]] FlightPlan build_flight_plan(const FlightPlanRequest& req);

struct DiversionPlan {
    chart::DiversionReason reason = chart::DiversionReason::VFR_INTO_IMC;
    chart::Airport alternate_airport;
    std::string runway_end_id;
    std::optional<chart::IlsApproach> ils;
    double iaf_lat_deg = 0.0;
    double iaf_lon_deg = 0.0;
    double iaf_alt_msl_ft = 0.0;
    double course_true_deg = 0.0;
    double distance_m = 0.0;
};

[[nodiscard]] bool is_metar_imc(const std::optional<FisbMetar>& metar) noexcept;

[[nodiscard]] bool is_metar_below_ils_minimums(
    const std::optional<FisbMetar>& metar,
    double min_ceiling_agl_ft = 200.0,
    double min_visibility_sm = 0.5) noexcept;

struct WeatherDiversionRequest {
    chart::LatLon pos{};
    const std::map<std::string, chart::Airport>* airports = nullptr;
    std::unordered_set<std::string> exclude_icaos;
    double wind_from_true_deg = 310.0;
    const chart::TerrainGrid* terrain = nullptr;
    chart::DiversionReason reason = chart::DiversionReason::VFR_INTO_IMC;
    bool require_ils = true;
    const std::map<std::string, FisbMetar>* station_metars = nullptr;
};

[[nodiscard]] DiversionPlan select_weather_diversion_alternate(
    const WeatherDiversionRequest& req);

struct WindDiversionRequest {
    chart::LatLon pos{};
    const std::map<std::string, chart::Airport>* airports = nullptr;
    double wind_from_true_deg = 310.0;
    double wind_speed_kt = 0.0;
    std::unordered_set<std::string> exclude_icaos;
    const chart::TerrainGrid* terrain = nullptr;
    chart::DiversionReason reason = chart::DiversionReason::EXCESSIVE_CROSSWIND;
    double max_crosswind_kt = 17.5;
};

[[nodiscard]] DiversionPlan select_wind_diversion_alternate(
    const WindDiversionRequest& req);

}  // namespace leftseat::pilot
