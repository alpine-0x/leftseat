#pragma once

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

struct EnuCoord {
    double east_m = 0.0;
    double north_m = 0.0;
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

[[nodiscard]] EnuCoord latlon_to_enu_m(
    double lat_deg, double lon_deg, double ref_lat_deg, double ref_lon_deg) noexcept;

[[nodiscard]] LatLon enu_to_latlon(
    double east_m, double north_m, double ref_lat_deg, double ref_lon_deg) noexcept;

[[nodiscard]] double distance_m(
    double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) noexcept;

[[nodiscard]] double haversine_distance_m(
    double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) noexcept;

[[nodiscard]] double bearing_deg(
    double lat1_deg, double lon1_deg, double lat2_deg, double lon2_deg) noexcept;

[[nodiscard]] LatLon destination_point(
    double lat_deg, double lon_deg, double bearing_true_deg, double dist_m) noexcept;

[[nodiscard]] EnuCoord heading_to_unit_en(double heading_true_deg) noexcept;

[[nodiscard]] SegmentProjection project_onto_segment_m(
    double east_m, double north_m, double e1, double n1, double e2, double n2) noexcept;

[[nodiscard]] double point_to_segment_distance_m(
    double east_m, double north_m, double e1, double n1, double e2, double n2) noexcept;

[[nodiscard]] std::pair<double, double> wind_from_to_ne_fps(
    double wind_from_true_deg, double speed_kt) noexcept;

[[nodiscard]] std::pair<double, double> wind_ne_fps_to_from_kt(
    double vn_fps, double ve_fps) noexcept;

}  // namespace leftseat::chart
