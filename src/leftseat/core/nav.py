"""Published radio navigation beacons (ILS / VOR / DME) and pure reception geometry.

Lives under `leftseat.core` so both `sim/` (world, instruments) and `pilot/` (chart lookup,
flight planning) share published FAA navaid definitions without breaking the hardware boundary.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from leftseat.core.geo import (
    M_PER_FT,
    bearing_deg,
    distance_m,
    heading_diff_deg,
    heading_to_unit_en,
    latlon_to_enu_m,
    wrap_360,
)

M_PER_NM = 1852.0


@dataclass(frozen=True, slots=True)
class AirportFrequencies:
    """Published airport communication frequencies (MHz) and airspace metadata."""

    towered: bool = True
    airspace_class: str = "D"
    atis_mhz: float | None = None
    ground_mhz: float | None = None
    tower_mhz: float | None = None
    ctaf_mhz: float | None = None
    approach_mhz: float | None = None

    def primary_ground_freq(self) -> float:
        if self.towered and self.ground_mhz is not None:
            return self.ground_mhz
        if self.ctaf_mhz is not None:
            return self.ctaf_mhz
        if self.tower_mhz is not None:
            return self.tower_mhz
        return 122.80

    def primary_tower_freq(self) -> float:
        if self.towered and self.tower_mhz is not None:
            return self.tower_mhz
        if self.ctaf_mhz is not None:
            return self.ctaf_mhz
        return 122.80

    def to_dict(self) -> dict[str, Any]:
        return {
            "towered": self.towered,
            "airspace_class": self.airspace_class,
            "atis_mhz": self.atis_mhz,
            "ground_mhz": self.ground_mhz,
            "tower_mhz": self.tower_mhz,
            "ctaf_mhz": self.ctaf_mhz,
            "approach_mhz": self.approach_mhz,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> AirportFrequencies:
        return cls(
            towered=bool(d.get("towered", True)),
            airspace_class=str(d.get("airspace_class", "D")),
            atis_mhz=None if d.get("atis_mhz") is None else float(d["atis_mhz"]),
            ground_mhz=None if d.get("ground_mhz") is None else float(d["ground_mhz"]),
            tower_mhz=None if d.get("tower_mhz") is None else float(d["tower_mhz"]),
            ctaf_mhz=None if d.get("ctaf_mhz") is None else float(d["ctaf_mhz"]),
            approach_mhz=None if d.get("approach_mhz") is None else float(d["approach_mhz"]),
        )


@dataclass(frozen=True, slots=True)
class IlsApproach:
    """Published Instrument Landing System (Localizer + Glideslope) beacon."""

    ident: str
    freq_mhz: float
    course_true_deg: float
    course_mag_deg: float
    glideslope_deg: float
    loc_lat_deg: float
    loc_lon_deg: float
    gs_lat_deg: float
    gs_lon_deg: float
    gs_elev_ft: float
    range_nm: float = 18.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "ident": self.ident,
            "freq_mhz": round(self.freq_mhz, 3),
            "course_true_deg": round(self.course_true_deg, 2),
            "course_mag_deg": round(self.course_mag_deg, 2),
            "glideslope_deg": round(self.glideslope_deg, 2),
            "loc_lat_deg": round(self.loc_lat_deg, 8),
            "loc_lon_deg": round(self.loc_lon_deg, 8),
            "gs_lat_deg": round(self.gs_lat_deg, 8),
            "gs_lon_deg": round(self.gs_lon_deg, 8),
            "gs_elev_ft": round(self.gs_elev_ft, 1),
            "range_nm": self.range_nm,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> IlsApproach:
        return cls(
            ident=str(d["ident"]),
            freq_mhz=float(d["freq_mhz"]),
            course_true_deg=float(d["course_true_deg"]),
            course_mag_deg=float(d["course_mag_deg"]),
            glideslope_deg=float(d.get("glideslope_deg", 3.0)),
            loc_lat_deg=float(d["loc_lat_deg"]),
            loc_lon_deg=float(d["loc_lon_deg"]),
            gs_lat_deg=float(d["gs_lat_deg"]),
            gs_lon_deg=float(d["gs_lon_deg"]),
            gs_elev_ft=float(d["gs_elev_ft"]),
            range_nm=float(d.get("range_nm", 18.0)),
        )


@dataclass(frozen=True, slots=True)
class VorBeacon:
    """Published VHF Omnidirectional Range (VOR / VOR-DME) beacon."""

    ident: str
    name: str
    lat_deg: float
    lon_deg: float
    elevation_ft: float
    freq_mhz: float
    mag_variation_deg: float = 13.0
    has_dme: bool = True
    range_nm: float = 60.0

    def to_dict(self) -> dict[str, Any]:
        return {
            "ident": self.ident,
            "name": self.name,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "elevation_ft": self.elevation_ft,
            "freq_mhz": round(self.freq_mhz, 3),
            "mag_variation_deg": self.mag_variation_deg,
            "has_dme": self.has_dme,
            "range_nm": self.range_nm,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> VorBeacon:
        return cls(
            ident=str(d["ident"]),
            name=str(d["name"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            elevation_ft=float(d["elevation_ft"]),
            freq_mhz=float(d["freq_mhz"]),
            mag_variation_deg=float(d.get("mag_variation_deg", 13.0)),
            has_dme=bool(d.get("has_dme", True)),
            range_nm=float(d.get("range_nm", 60.0)),
        )


@dataclass(frozen=True, slots=True)
class IlsReading:
    """Computed physical ILS localizer & glideslope receiver output.

    Sign convention (standard cockpit CDI):
    - `loc_dots > 0`: localizer needle RIGHT (aircraft is LEFT of centerline -> fly right).
    - `gs_dots > 0`: glideslope needle UP (aircraft is BELOW glideslope -> fly up).
    Full scale is +-5.0 dots (+-2.5 deg LOC, +-0.7 deg GS).
    """

    valid: bool = False
    gs_valid: bool = False
    ident: str = ""
    loc_dots: float = 0.0
    gs_dots: float = 0.0
    distance_nm: float = 0.0


@dataclass(frozen=True, slots=True)
class VorReading:
    """Computed physical VOR / DME receiver output.

    Sign convention (standard OBS CDI):
    - `cdi_dots > 0`: needle RIGHT -> fly right to intercept selected OBS course.
    Full scale is +-5.0 dots (+-10.0 deg).
    """

    valid: bool = False
    ident: str = ""
    radial_mag_deg: float = 0.0
    cdi_dots: float = 0.0
    to_from: str = "OFF"  # "TO", "FROM", "OFF"
    dme_nm: float = 0.0


INVALID_ILS_READING = IlsReading(valid=False)
INVALID_VOR_READING = VorReading(valid=False)


def compute_ils_reading(
    ils: IlsApproach,
    lat_deg: float,
    lon_deg: float,
    alt_msl_ft: float,
) -> IlsReading:
    """Compute realistic physical ILS localizer & glideslope needle deflections."""
    ue, un = heading_to_unit_en(ils.course_true_deg)
    re, rn = un, -ue  # +cross = right of inbound course

    # Position relative to localizer antenna (located past departure end of runway)
    e_loc, n_loc = latlon_to_enu_m(lat_deg, lon_deg, ils.loc_lat_deg, ils.loc_lon_deg)
    along_loc_m = e_loc * ue + n_loc * un  # Negative when on approach in front of LOC
    cross_loc_m = e_loc * re + n_loc * rn
    dist_loc_m = math.hypot(e_loc, n_loc)
    dist_nm = dist_loc_m / M_PER_NM

    if along_loc_m >= 0.0 or dist_nm > ils.range_nm or dist_loc_m < 1.0:
        return INVALID_ILS_READING

    # Angular offset from localizer centerline (+ means aircraft is LEFT -> fly RIGHT)
    loc_angle_deg = math.degrees(math.atan2(-cross_loc_m, -along_loc_m))
    if abs(loc_angle_deg) > 35.0:
        return INVALID_ILS_READING

    # +-2.5 deg full scale = +-5.0 dots
    loc_dots = max(-5.0, min(5.0, loc_angle_deg * 2.0))

    # Glideslope antenna geometry
    e_gs, n_gs = latlon_to_enu_m(lat_deg, lon_deg, ils.gs_lat_deg, ils.gs_lon_deg)
    along_gs_m = e_gs * ue + n_gs * un  # Negative before touchdown aimpoint
    gs_dist_m = -along_gs_m
    gs_dist_nm = gs_dist_m / M_PER_NM
    gs_valid = (gs_dist_m > 15.0) and (gs_dist_nm <= 10.0) and (abs(loc_angle_deg) <= 8.0)

    if gs_valid:
        dh_m = (alt_msl_ft - ils.gs_elev_ft) * M_PER_FT
        elev_angle_deg = math.degrees(math.atan2(dh_m, gs_dist_m))
        # Aircraft below glideslope -> positive gs_dots (fly UP)
        gs_err_deg = ils.glideslope_deg - elev_angle_deg
        # +-0.7 deg full scale = +-5.0 dots
        gs_dots = max(-5.0, min(5.0, gs_err_deg * (5.0 / 0.7)))
    else:
        gs_dots = 0.0

    return IlsReading(
        valid=True,
        gs_valid=gs_valid,
        ident=ils.ident,
        loc_dots=loc_dots,
        gs_dots=gs_dots,
        distance_nm=dist_nm,
    )


def compute_vor_reading(
    vor: VorBeacon,
    lat_deg: float,
    lon_deg: float,
    alt_msl_ft: float,
    obs_deg: float = 0.0,
) -> VorReading:
    """Compute realistic physical VOR radial, OBS CDI deflection, TO/FROM flag, and DME."""
    e_m, n_m = latlon_to_enu_m(lat_deg, lon_deg, vor.lat_deg, vor.lon_deg)
    d_m = math.hypot(e_m, n_m)
    d_nm = d_m / M_PER_NM
    if d_nm > vor.range_nm:
        return INVALID_VOR_READING

    # Approximate VHF line-of-sight horizon check (generous floor for ground test near station)
    h_above_vor_ft = alt_msl_ft - vor.elevation_ft
    if h_above_vor_ft < 0.0:
        h_above_vor_ft = 0.0
    radio_horizon_nm = 1.23 * math.sqrt(h_above_vor_ft) + 12.0
    if radio_horizon_nm < 8.0:
        radio_horizon_nm = 8.0
    if d_nm > radio_horizon_nm:
        return INVALID_VOR_READING

    true_brg_from = (math.degrees(math.atan2(e_m, n_m)) % 360.0) if d_m >= 1e-9 else 0.0
    radial_mag = (true_brg_from - vor.mag_variation_deg) % 360.0
    brg_to_mag = (radial_mag + 180.0) % 360.0

    to_diff = heading_diff_deg(brg_to_mag, obs_deg)
    if -90.0 <= to_diff <= 90.0:
        to_from = "TO"
        cdi_deg = to_diff
    else:
        to_from = "FROM"
        # On FROM side, if radial is right of OBS, fly left (-cdi)
        cdi_deg = heading_diff_deg(obs_deg, radial_mag)

    # +-10 deg full scale = +-5.0 dots
    cdi_dots = cdi_deg * 0.5
    if cdi_dots < -5.0:
        cdi_dots = -5.0
    elif cdi_dots > 5.0:
        cdi_dots = 5.0

    dh_m = (alt_msl_ft - vor.elevation_ft) * M_PER_FT
    dme_nm = (math.hypot(d_m, dh_m) / M_PER_NM) if vor.has_dme else 0.0

    return VorReading(
        valid=True,
        ident=vor.ident,
        radial_mag_deg=radial_mag,
        cdi_dots=cdi_dots,
        to_from=to_from,
        dme_nm=dme_nm,
    )


# Curated Northern California VOR / VOR-DME beacons (published FAA coordinates & frequencies)
NORCAL_VORS: tuple[VorBeacon, ...] = (
    VorBeacon(
        ident="SJC",
        name="San Jose VOR-DME",
        lat_deg=37.374722,
        lon_deg=-121.944722,
        elevation_ft=43.0,
        freq_mhz=114.10,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=60.0,
    ),
    VorBeacon(
        ident="OSI",
        name="Woodside VOR-DME",
        lat_deg=37.392500,
        lon_deg=-122.281389,
        elevation_ft=2270.0,
        freq_mhz=113.90,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=70.0,
    ),
    VorBeacon(
        ident="OAK",
        name="Oakland VOR-DME",
        lat_deg=37.725917,
        lon_deg=-122.223583,
        elevation_ft=10.0,
        freq_mhz=116.80,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=60.0,
    ),
    VorBeacon(
        ident="SNS",
        name="Salinas VORTAC",
        lat_deg=36.663833,
        lon_deg=-121.603194,
        elevation_ft=78.0,
        freq_mhz=117.30,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=70.0,
    ),
    VorBeacon(
        ident="MOD",
        name="Modesto VOR-DME",
        lat_deg=37.627361,
        lon_deg=-120.957861,
        elevation_ft=93.0,
        freq_mhz=114.60,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=70.0,
    ),
    VorBeacon(
        ident="SWR",
        name="Squaw Valley VOR-DME",
        lat_deg=39.180333,
        lon_deg=-120.269611,
        elevation_ft=8850.0,
        freq_mhz=113.20,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=80.0,
    ),
    VorBeacon(
        ident="PYE",
        name="Point Reyes VORTAC",
        lat_deg=38.079750,
        lon_deg=-122.867833,
        elevation_ft=1340.0,
        freq_mhz=113.70,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=80.0,
    ),
    VorBeacon(
        ident="CCR",
        name="Concord VOR-DME",
        lat_deg=38.044917,
        lon_deg=-122.045194,
        elevation_ft=10.0,
        freq_mhz=117.00,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=60.0,
    ),
    VorBeacon(
        ident="SAC",
        name="Sacramento VORTAC",
        lat_deg=38.443667,
        lon_deg=-121.551611,
        elevation_ft=10.0,
        freq_mhz=115.20,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=80.0,
    ),
    VorBeacon(
        ident="FMG",
        name="Mustang VORTAC (Reno)",
        lat_deg=39.531278,
        lon_deg=-119.656083,
        elevation_ft=5949.0,
        freq_mhz=117.90,
        mag_variation_deg=13.0,
        has_dme=True,
        range_nm=80.0,
    ),
)
