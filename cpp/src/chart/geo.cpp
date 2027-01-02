#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::chart {

double wrap_360(double deg) noexcept {
    double r = std::fmod(deg, 360.0);
    if (r < 0.0) {
        r += 360.0;
    }
    if (r >= 360.0) {
        r -= 360.0;
    }
    return r;
}

double wrap_180(double deg) noexcept {
    return wrap_360(deg + 180.0) - 180.0;
}

double heading_diff_deg(double target_deg, double current_deg) noexcept {
    const double d = target_deg - current_deg;
    if (d >= -180.0 && d < 180.0) {
        return d;
    }
    return wrap_180(d);
}

std::pair<double, double> wgs84_radii(double lat_deg) noexcept {
    const double sin_lat = std::sin(lat_deg * DEG_TO_RAD);
    const double denom = 1.0 - WGS84_E2 * sin_lat * sin_lat;
    const double sqrt_denom = std::sqrt(denom);
    const double n_rad = WGS84_A_M / sqrt_denom;
    const double m_rad = WGS84_M_NUM / (denom * sqrt_denom);
    return {m_rad, n_rad};
}

std::pair<double, double> wgs84_deg_to_m_scales(double lat_deg) noexcept {
    const double rad = lat_deg * DEG_TO_RAD;
    const double s = std::sin(rad);
    const double c = std::cos(rad);
    const double denom = 1.0 - WGS84_E2 * s * s;
    const double sd = std::sqrt(denom);
    const double m_per_deg_lat = (WGS84_M_NUM * DEG_TO_RAD) / (denom * sd);
    const double m_per_deg_lon = (WGS84_A_M * DEG_TO_RAD * c) / sd;
    return {m_per_deg_lat, m_per_deg_lon};
}

EnuCoord latlon_to_enu_m(LatLon pos, LatLonRef origin) noexcept {
    const double rad = origin.value.lat_deg * DEG_TO_RAD;
    const double s = std::sin(rad);
    const double c = std::cos(rad);
    const double denom = 1.0 - WGS84_E2 * s * s;
    const double sd = std::sqrt(denom);
    const double dlat_rad = (pos.lat_deg - origin.value.lat_deg) * DEG_TO_RAD;
    double dlon = pos.lon_deg - origin.value.lon_deg;
    if (dlon >= 180.0 || dlon < -180.0) {
        dlon = wrap_180(dlon);
    }
    const double north_m = dlat_rad * (WGS84_M_NUM / (denom * sd));
    const double east_m = (dlon * DEG_TO_RAD) * (WGS84_A_M / sd) * c;
    return {east_m, north_m};
}

LatLon enu_to_latlon(EnuCoord enu, LatLonRef origin) noexcept {
    const double rad = origin.value.lat_deg * DEG_TO_RAD;
    const double s = std::sin(rad);
    double c = std::cos(rad);
    if (c < 1e-6) {
        c = 1e-6;
    }
    const double denom = 1.0 - WGS84_E2 * s * s;
    const double sd = std::sqrt(denom);
    const double m_rad = WGS84_M_NUM / (denom * sd);
    const double n_rad = WGS84_A_M / sd;
    return {
        origin.value.lat_deg + (enu.north_m / m_rad) * RAD_TO_DEG,
        origin.value.lon_deg + (enu.east_m / (n_rad * c)) * RAD_TO_DEG,
    };
}

double distance_m(const GeoSegment2D& seg) noexcept {
    const auto en = latlon_to_enu_m(seg.to, LatLonRef(seg.from));
    return std::hypot(en.east_m, en.north_m);
}

double distance_m(LatLon from, LatLon to) noexcept {
    return distance_m(GeoSegment2D{from, to});
}

double haversine_distance_m(const GeoSegment2D& seg) noexcept {
    constexpr double R_EARTH_M = 6371000.0;
    const double phi1 = seg.from.lat_deg * DEG_TO_RAD;
    const double phi2 = seg.to.lat_deg * DEG_TO_RAD;
    const double dphi = (seg.to.lat_deg - seg.from.lat_deg) * DEG_TO_RAD;
    const double dlam = wrap_180(seg.to.lon_deg - seg.from.lon_deg) * DEG_TO_RAD;
    const double a = std::sin(dphi * 0.5) * std::sin(dphi * 0.5) +
                     std::cos(phi1) * std::cos(phi2) * std::sin(dlam * 0.5) * std::sin(dlam * 0.5);
    const double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(std::max(0.0, 1.0 - a)));
    return R_EARTH_M * c;
}

double haversine_distance_m(LatLon from, LatLon to) noexcept {
    return haversine_distance_m(GeoSegment2D{from, to});
}

double bearing_deg(const GeoSegment2D& seg) noexcept {
    const auto en = latlon_to_enu_m(seg.to, LatLonRef(seg.from));
    if (en.east_m * en.east_m + en.north_m * en.north_m < 1e-18) {
        return 0.0;
    }
    return wrap_360(std::atan2(en.east_m, en.north_m) * RAD_TO_DEG);
}

LatLon destination_point(
    LatLon start, double bearing_true_deg, double dist_m) noexcept {
    const auto u = heading_to_unit_en(bearing_true_deg);
    return enu_to_latlon({dist_m * u.east_m, dist_m * u.north_m}, LatLonRef(start));
}

EnuCoord heading_to_unit_en(double heading_true_deg) noexcept {
    const double rad = heading_true_deg * DEG_TO_RAD;
    return {std::sin(rad), std::cos(rad)};
}

SegmentProjection project_onto_segment_m(EnuCoord pt, const EnuSegment& seg) noexcept {
    const double de = seg.end.east_m - seg.start.east_m;
    const double dn = seg.end.north_m - seg.start.north_m;
    const double seg_len = std::hypot(de, dn);
    if (seg_len < 1e-9) {
        return {
            0.0,
            std::hypot(pt.east_m - seg.start.east_m, pt.north_m - seg.start.north_m),
            0.0,
            0.0,
        };
    }
    const double ue = de / seg_len;
    const double un = dn / seg_len;
    const double re = un;
    const double rn = -ue;
    const double pe = pt.east_m - seg.start.east_m;
    const double pn = pt.north_m - seg.start.north_m;
    const double along_m = pe * ue + pn * un;
    const double cross_m = pe * re + pn * rn;
    const double seg_hdg = wrap_360(std::atan2(ue, un) * RAD_TO_DEG);
    return {along_m, cross_m, seg_len, seg_hdg};
}

double point_to_segment_distance_m(EnuCoord pt, const EnuSegment& seg) noexcept {
    const auto proj = project_onto_segment_m(pt, seg);
    if (proj.seg_len_m < 1e-9 || proj.along_m < 0.0) {
        return std::hypot(pt.east_m - seg.start.east_m, pt.north_m - seg.start.north_m);
    }
    if (proj.along_m > proj.seg_len_m) {
        return std::hypot(pt.east_m - seg.end.east_m, pt.north_m - seg.end.north_m);
    }
    return std::abs(proj.cross_m);
}

WindVectorNE wind_from_to_ne_fps(double wind_from_true_deg, double speed_kt) noexcept {
    const double spd_fps = std::max(0.0, speed_kt) * KT_TO_FPS;
    const double to_rad = wrap_360(wind_from_true_deg + 180.0) * DEG_TO_RAD;
    const double vn_fps = spd_fps * std::cos(to_rad);
    const double ve_fps = spd_fps * std::sin(to_rad);
    return {vn_fps, ve_fps};
}

std::pair<double, double> wind_ne_fps_to_from_kt(WindVectorNE wind) noexcept {
    const double spd_fps = std::hypot(wind.north_fps, wind.east_fps);
    if (spd_fps < 1e-6) {
        return {0.0, 0.0};
    }
    const double to_deg = std::atan2(wind.east_fps, wind.north_fps) * RAD_TO_DEG;
    const double from_deg = wrap_360(to_deg + 180.0);
    return {from_deg, spd_fps * FPS_TO_KT};
}

}  // namespace leftseat::chart
