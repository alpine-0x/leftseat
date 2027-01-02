#pragma once

#include <cstdint>
#include <utility>

namespace leftseat::chart {

inline constexpr double WGS84_A_M = 6378137.0;
inline constexpr double WGS84_F = 1.0 / 298.257223563;
inline constexpr double WGS84_E2 = WGS84_F * (2.0 - WGS84_F);
inline constexpr double WGS84_M_NUM = WGS84_A_M * (1.0 - WGS84_E2);

inline constexpr double PI = 3.14159265358979323846;
inline constexpr double DEG_TO_RAD = PI / 180.0;
inline constexpr double RAD_TO_DEG = 180.0 / PI;

inline constexpr double M_PER_FT = 0.3048;
inline constexpr double FT_PER_M = 1.0 / M_PER_FT;
inline constexpr double M_PER_NM = 1852.0;
inline constexpr double KT_TO_MPS = 0.5144444444444445;
inline constexpr double MPS_TO_KT = 1.0 / KT_TO_MPS;
inline constexpr double KT_TO_FPS = 1.6878098571011957;
inline constexpr double FPS_TO_KT = 1.0 / KT_TO_FPS;
inline constexpr double G_MPS2 = 9.80665;
inline constexpr double SEA_LEVEL_DENSITY_SLUG_FT3 = 0.0023769;

struct LatLon {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
};

struct GeoPosition {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_msl_ft = 0.0;

    [[nodiscard]] constexpr LatLon latlon() const noexcept { return {lat_deg, lon_deg}; }
};

struct LatLonRef {
    LatLon value{};

    constexpr LatLonRef() noexcept = default;
    explicit constexpr LatLonRef(LatLon v) noexcept : value(v) {}
};

struct LatLonBox {
    double lat_min_deg = 0.0;
    double lat_max_deg = 0.0;
    double lon_min_deg = 0.0;
    double lon_max_deg = 0.0;
};

struct GridDimensions {
    std::uint16_t n_lat = 0;
    std::uint16_t n_lon = 0;
};

struct EnuCoord {
    double east_m = 0.0;
    double north_m = 0.0;
};

struct WindVectorNE {
    double north_fps = 0.0;
    double east_fps = 0.0;
};

struct WindVectorMps {
    double east_mps = 0.0;
    double north_mps = 0.0;
};

struct EnuSegment {
    EnuCoord start{};
    EnuCoord end{};
};

struct GeoSegment2D {
    LatLon from{};
    LatLon to{};
};

struct GeoSegment3D {
    GeoPosition from{};
    GeoPosition to{};

    [[nodiscard]] constexpr GeoSegment2D horizontal() const noexcept {
        return {from.latlon(), to.latlon()};
    }
};

struct SegmentProjection {
    double along_m = 0.0;
    double cross_m = 0.0;
    double seg_len_m = 0.0;
    double seg_heading_deg = 0.0;
};

[[nodiscard]] double wrap_360(double deg) noexcept;
[[nodiscard]] double wrap_180(double deg) noexcept;
[[nodiscard]] double heading_diff_deg(double target_deg, double current_deg) noexcept;

[[nodiscard]] std::pair<double, double> wgs84_radii(double lat_deg) noexcept;
[[nodiscard]] std::pair<double, double> wgs84_deg_to_m_scales(double lat_deg) noexcept;

[[nodiscard]] EnuCoord latlon_to_enu_m(LatLon pos, LatLonRef origin) noexcept;
[[nodiscard]] LatLon enu_to_latlon(EnuCoord enu, LatLonRef origin) noexcept;

[[nodiscard]] double distance_m(const GeoSegment2D& seg) noexcept;
[[nodiscard]] double distance_m(LatLon from, LatLon to) noexcept;

[[nodiscard]] double haversine_distance_m(const GeoSegment2D& seg) noexcept;
[[nodiscard]] double haversine_distance_m(LatLon from, LatLon to) noexcept;

[[nodiscard]] double bearing_deg(const GeoSegment2D& seg) noexcept;

[[nodiscard]] LatLon destination_point(
    LatLon start, double bearing_true_deg, double dist_m) noexcept;

[[nodiscard]] EnuCoord heading_to_unit_en(double heading_true_deg) noexcept;

[[nodiscard]] SegmentProjection project_onto_segment_m(EnuCoord pt, const EnuSegment& seg) noexcept;
[[nodiscard]] double point_to_segment_distance_m(EnuCoord pt, const EnuSegment& seg) noexcept;

[[nodiscard]] WindVectorNE wind_from_to_ne_fps(
    double wind_from_true_deg, double speed_kt) noexcept;

[[nodiscard]] std::pair<double, double> wind_ne_fps_to_from_kt(WindVectorNE wind) noexcept;

}  // namespace leftseat::chart
