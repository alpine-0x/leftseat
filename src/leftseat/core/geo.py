"""Pure geodesy, local ENU projection, and aviation angle/wind utilities.

Lives under `leftseat.core` so both `sim/` (world, examiner) and `pilot/` (estimator,
planner, GNC) share exact WGS84-consistent math without breaching the hardware boundary.
"""

from __future__ import annotations

import math

WGS84_A_M = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)

M_PER_FT = 0.3048
FT_PER_M = 1.0 / M_PER_FT
KT_TO_MPS = 0.5144444444444445
MPS_TO_KT = 1.0 / KT_TO_MPS
KT_TO_FPS = 1.6878098571011957
FPS_TO_KT = 1.0 / KT_TO_FPS
G_MPS2 = 9.80665


def wrap_360(deg: float) -> float:
    """Wrap angle to [0, 360)."""
    return deg % 360.0


def wrap_180(deg: float) -> float:
    """Wrap angle to [-180, 180)."""
    return ((deg + 180.0) % 360.0) - 180.0


def heading_diff_deg(target_deg: float, current_deg: float) -> float:
    """Shortest signed turn from `current_deg` to `target_deg` in [-180, 180)."""
    return wrap_180(target_deg - current_deg)


def _wgs84_radii(lat_deg: float) -> tuple[float, float]:
    """Return WGS84 (meridional_radius_m, prime_vertical_radius_m) at `lat_deg`."""
    sin_lat = math.sin(math.radians(lat_deg))
    denom = 1.0 - WGS84_E2 * sin_lat * sin_lat
    sqrt_denom = math.sqrt(denom)
    n_rad = WGS84_A_M / sqrt_denom
    m_rad = WGS84_A_M * (1.0 - WGS84_E2) / (denom * sqrt_denom)
    return m_rad, n_rad


def latlon_to_enu_m(
    lat_deg: float,
    lon_deg: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
) -> tuple[float, float]:
    """Convert geodetic (lat, lon) to local tangent-plane (east_m, north_m) using WGS84 radii."""
    m_rad, n_rad = _wgs84_radii(ref_lat_deg)
    dlat_rad = math.radians(lat_deg - ref_lat_deg)
    dlon_rad = math.radians(wrap_180(lon_deg - ref_lon_deg))
    north_m = dlat_rad * m_rad
    east_m = dlon_rad * n_rad * math.cos(math.radians(ref_lat_deg))
    return east_m, north_m


def enu_to_latlon(
    east_m: float,
    north_m: float,
    ref_lat_deg: float,
    ref_lon_deg: float,
) -> tuple[float, float]:
    """Convert local tangent-plane (east_m, north_m) to geodetic (lat_deg, lon_deg)."""
    m_rad, n_rad = _wgs84_radii(ref_lat_deg)
    dlat_deg = math.degrees(north_m / m_rad)
    cos_lat = max(1e-6, math.cos(math.radians(ref_lat_deg)))
    dlon_deg = math.degrees(east_m / (n_rad * cos_lat))
    return ref_lat_deg + dlat_deg, ref_lon_deg + dlon_deg


def distance_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """Horizontal distance in meters between two nearby geodetic points."""
    e, n = latlon_to_enu_m(lat2_deg, lon2_deg, lat1_deg, lon1_deg)
    return math.hypot(e, n)


def bearing_deg(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """True bearing in [0, 360) from point 1 to point 2."""
    e, n = latlon_to_enu_m(lat2_deg, lon2_deg, lat1_deg, lon1_deg)
    if math.hypot(e, n) < 1e-9:
        return 0.0
    return wrap_360(math.degrees(math.atan2(e, n)))


def heading_to_unit_en(heading_true_deg: float) -> tuple[float, float]:
    """Unit vector (east, north) along a true heading in degrees (0=N, 90=E)."""
    rad = math.radians(heading_true_deg)
    return math.sin(rad), math.cos(rad)


def project_onto_segment_m(
    east_m: float,
    north_m: float,
    e1: float,
    n1: float,
    e2: float,
    n2: float,
) -> tuple[float, float, float, float]:
    """Project point (east_m, north_m) onto directed segment (e1,n1)->(e2,n2).

    Returns:
        (along_m, cross_m, seg_len_m, seg_heading_deg)
        where `cross_m > 0` means the point is to the RIGHT of the directed segment.
    """
    de = e2 - e1
    dn = n2 - n1
    seg_len = math.hypot(de, dn)
    if seg_len < 1e-9:
        return 0.0, math.hypot(east_m - e1, north_m - n1), 0.0, 0.0
    ue = de / seg_len
    un = dn / seg_len
    # Right-hand perpendicular to (ue, un) in ENU: (un, -ue)
    re = un
    rn = -ue
    pe = east_m - e1
    pn = north_m - n1
    along_m = pe * ue + pn * un
    cross_m = pe * re + pn * rn
    seg_hdg = wrap_360(math.degrees(math.atan2(ue, un)))
    return along_m, cross_m, seg_len, seg_hdg


def point_to_segment_distance_m(
    east_m: float,
    north_m: float,
    e1: float,
    n1: float,
    e2: float,
    n2: float,
) -> float:
    """Shortest Euclidean distance from point to finite segment [(e1,n1), (e2,n2)]."""
    along, cross, seg_len, _ = project_onto_segment_m(east_m, north_m, e1, n1, e2, n2)
    if seg_len < 1e-9:
        return math.hypot(east_m - e1, north_m - n1)
    if along < 0.0:
        return math.hypot(east_m - e1, north_m - n1)
    if along > seg_len:
        return math.hypot(east_m - e2, north_m - n2)
    return abs(cross)


def wind_from_to_ne_fps(wind_from_true_deg: float, speed_kt: float) -> tuple[float, float]:
    """Convert meteorological wind (FROM true deg, speed kt) to airmass velocity (vn_fps, ve_fps).

    Example: Wind FROM 090 (East) at 10 kt blows air toward West -> ve_fps < 0, vn_fps = 0.
    """
    spd_fps = max(0.0, speed_kt) * KT_TO_FPS
    to_rad = math.radians(wrap_360(wind_from_true_deg + 180.0))
    vn_fps = spd_fps * math.cos(to_rad)
    ve_fps = spd_fps * math.sin(to_rad)
    return vn_fps, ve_fps


def wind_ne_fps_to_from_kt(vn_fps: float, ve_fps: float) -> tuple[float, float]:
    """Inverse of `wind_from_to_ne_fps`: returns (wind_from_true_deg, speed_kt)."""
    spd_fps = math.hypot(vn_fps, ve_fps)
    if spd_fps < 1e-6:
        return 0.0, 0.0
    to_deg = math.degrees(math.atan2(ve_fps, vn_fps))
    from_deg = wrap_360(to_deg + 180.0)
    return from_deg, spd_fps * FPS_TO_KT
