"""Published NorCal TRACON (NCT), Oakland Center (ZOA) & Reno Approach sector catalog.

Lives in `leftseat.core` as shared published chart data (like `airspace.py` and `procedures.py`)
so both `sim/` (ATC radar tracking, frequency handoffs, MVA vectoring) and `pilot/` (published
chart frequencies & sector awareness) reference the same FAA/sectional sector geometry.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any

from leftseat.core.geo import distance_m, enu_to_latlon, wgs84_deg_to_m_scales
from leftseat.core.nav import M_PER_NM

if TYPE_CHECKING:
    from leftseat.core.terrain import TerrainGrid


def _point_in_polygon(lat_deg: float, lon_deg: float, polygon: tuple[tuple[float, float], ...]) -> bool:
    """Ray-casting point-in-polygon test on `(lat_deg, lon_deg)` vertices."""
    inside = False
    n = len(polygon)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        yi, xi = polygon[i]
        yj, xj = polygon[j]
        if ((yi > lat_deg) != (yj > lat_deg)) and (
            lon_deg < (xj - xi) * (lat_deg - yi) / ((yj - yi) + 1e-15) + xi
        ):
            inside = not inside
        j = i
    return inside


def _min_distance_to_polygon_edge_m(
    lat_deg: float,
    lon_deg: float,
    polygon: tuple[tuple[float, float], ...],
) -> float:
    """Shortest distance in meters from `(lat_deg, lon_deg)` to the polygon boundary."""
    m_lat, m_lon = wgs84_deg_to_m_scales(lat_deg)
    best_d2 = float("inf")
    n = len(polygon)
    for i in range(n):
        lat1, lon1 = polygon[i]
        lat2, lon2 = polygon[(i + 1) % n]
        x1 = (lon1 - lon_deg) * m_lon
        y1 = (lat1 - lat_deg) * m_lat
        x2 = (lon2 - lon_deg) * m_lon
        y2 = (lat2 - lat_deg) * m_lat
        dx = x2 - x1
        dy = y2 - y1
        len2 = dx * dx + dy * dy
        if len2 <= 1e-9:
            d2 = x1 * x1 + y1 * y1
        else:
            t = max(0.0, min(1.0, -(x1 * dx + y1 * dy) / len2))
            qx = x1 + t * dx
            qy = y1 + t * dy
            d2 = qx * qx + qy * qy
        if d2 < best_d2:
            best_d2 = d2
    return math.sqrt(best_d2)


@dataclass(frozen=True, slots=True)
class TraconSector:
    """Single published TRACON / ARTCC radar control sector."""

    id: str
    name: str
    facility_callsign: str
    facility_type: str  # "APPROACH" or "CENTER"
    freq_mhz: float
    alt_freqs_mhz: tuple[float, ...]
    airports: tuple[str, ...]
    polygon_latlon: tuple[tuple[float, float], ...]
    base_mva_ft: float
    is_mountainous: bool = False
    centroid_lat_deg: float = 37.8
    centroid_lon_deg: float = -121.5
    min_lat: float = 36.2
    max_lat: float = 39.8
    min_lon: float = -123.3
    max_lon: float = -119.5

    def contains(self, lat_deg: float, lon_deg: float) -> bool:
        if not (self.min_lat <= lat_deg <= self.max_lat and self.min_lon <= lon_deg <= self.max_lon):
            return False
        return _point_in_polygon(lat_deg, lon_deg, self.polygon_latlon)

    def matches_frequency(self, freq_mhz: float, tol_mhz: float = 0.025) -> bool:
        if abs(freq_mhz - self.freq_mhz) <= tol_mhz:
            return True
        return any(abs(freq_mhz - af) <= tol_mhz for af in self.alt_freqs_mhz)

    def distance_to_boundary_nm(self, lat_deg: float, lon_deg: float) -> float:
        """Unsigned distance (nm) to the nearest sector polygon edge."""
        return _min_distance_to_polygon_edge_m(lat_deg, lon_deg, self.polygon_latlon) / M_PER_NM

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "facility_callsign": self.facility_callsign,
            "facility_type": self.facility_type,
            "freq_mhz": self.freq_mhz,
            "alt_freqs_mhz": list(self.alt_freqs_mhz),
            "airports": list(self.airports),
            "polygon": [[round(lat, 5), round(lon, 5)] for lat, lon in self.polygon_latlon],
            "base_mva_ft": self.base_mva_ft,
            "is_mountainous": self.is_mountainous,
            "centroid_lat_deg": round(self.centroid_lat_deg, 5),
            "centroid_lon_deg": round(self.centroid_lon_deg, 5),
        }


def _make_sector(
    *,
    id: str,
    name: str,
    facility_callsign: str,
    facility_type: str,
    freq_mhz: float,
    alt_freqs_mhz: tuple[float, ...],
    airports: tuple[str, ...],
    polygon_latlon: tuple[tuple[float, float], ...],
    base_mva_ft: float,
    is_mountainous: bool = False,
) -> TraconSector:
    lats = [p[0] for p in polygon_latlon]
    lons = [p[1] for p in polygon_latlon]
    return TraconSector(
        id=id,
        name=name,
        facility_callsign=facility_callsign,
        facility_type=facility_type,
        freq_mhz=freq_mhz,
        alt_freqs_mhz=alt_freqs_mhz,
        airports=tuple(a.upper() for a in airports),
        polygon_latlon=polygon_latlon,
        base_mva_ft=base_mva_ft,
        is_mountainous=is_mountainous,
        centroid_lat_deg=sum(lats) / len(lats),
        centroid_lon_deg=sum(lons) / len(lons),
        min_lat=min(lats),
        max_lat=max(lats),
        min_lon=min(lons),
        max_lon=max(lons),
    )


class TraconSectorCatalog:
    """Fast indexed lookup catalog for NorCal TRACON / Oakland Center / Reno Approach sectors."""

    def __init__(self, sectors: tuple[TraconSector, ...]) -> None:
        self.sectors: tuple[TraconSector, ...] = sectors
        self._by_id: dict[str, TraconSector] = {s.id: s for s in sectors}
        self._by_airport: dict[str, TraconSector] = {}
        for sec in sectors:
            for icao in sec.airports:
                self._by_airport[icao.upper()] = sec

    def get(self, sector_id: str) -> TraconSector | None:
        return self._by_id.get(sector_id)

    def sector_at(self, lat_deg: float, lon_deg: float) -> TraconSector:
        """Return the active `TraconSector` containing `(lat_deg, lon_deg)` (nearest fallback)."""
        for sec in self.sectors:
            if sec.contains(lat_deg, lon_deg):
                return sec
        return min(
            self.sectors,
            key=lambda s: distance_m(lat_deg, lon_deg, s.centroid_lat_deg, s.centroid_lon_deg),
        )

    def sector_at_with_hysteresis(
        self,
        lat_deg: float,
        lon_deg: float,
        current_sector_id: str | None,
        hysteresis_nm: float = 1.5,
    ) -> TraconSector:
        """Return the sector at `(lat_deg, lon_deg)`, suppressing ping-pong near boundaries."""
        raw = self.sector_at(lat_deg, lon_deg)
        if not current_sector_id or current_sector_id == raw.id:
            return raw
        cur = self._by_id.get(current_sector_id)
        if cur is None:
            return raw
        # Only hand off once aircraft is at least `hysteresis_nm` inside the new sector
        if raw.distance_to_boundary_nm(lat_deg, lon_deg) < hysteresis_nm:
            return cur
        return raw

    def sector_for_frequency(
        self,
        freq_mhz: float,
        lat_deg: float,
        lon_deg: float,
        tol_mhz: float = 0.025,
    ) -> TraconSector | None:
        """Return the sector matching `freq_mhz` (preferring containing/nearest sector)."""
        matches = [s for s in self.sectors if s.matches_frequency(freq_mhz, tol_mhz=tol_mhz)]
        if not matches:
            return None
        if len(matches) == 1:
            return matches[0]
        for s in matches:
            if s.contains(lat_deg, lon_deg):
                return s
        return min(
            matches,
            key=lambda s: distance_m(lat_deg, lon_deg, s.centroid_lat_deg, s.centroid_lon_deg),
        )

    def sector_for_airport(self, icao: str) -> TraconSector:
        code = icao.upper()
        if code in self._by_airport:
            return self._by_airport[code]
        return self.sectors[0]

    def minimum_vectoring_altitude_ft(
        self,
        sector: TraconSector,
        lat_deg: float,
        lon_deg: float,
        terrain: TerrainGrid | None,
    ) -> float:
        """Compute TERPS / FAA JO 7110.65 Minimum Vectoring Altitude (MVA) rounded up to 100 ft.

        Samples terrain across a 3.0 nm radar-separation radius and enforces >= +1,000 ft
        clearance in flat sectors or >= +2,000 ft clearance in designated mountainous sectors.
        """
        mva = sector.base_mva_ft
        if terrain is not None:
            max_terr_ft = terrain.elevation_ft(lat_deg, lon_deg)
            for radius_nm in (1.5, 3.0):
                r_m = radius_nm * M_PER_NM
                for az_deg in range(0, 360, 45):
                    rad = math.radians(az_deg)
                    s_lat, s_lon = enu_to_latlon(r_m * math.sin(rad), r_m * math.cos(rad), lat_deg, lon_deg)
                    e_ft = terrain.elevation_ft(s_lat, s_lon)
                    if e_ft > max_terr_ft:
                        max_terr_ft = e_ft
            buffer_ft = 2000.0 if sector.is_mountainous else 1000.0
            mva = max(mva, max_terr_ft + buffer_ft)
        return math.ceil(mva / 100.0) * 100.0

    def to_list(self) -> list[dict[str, Any]]:
        return [s.to_dict() for s in self.sectors]


def build_norcal_tracon_catalog() -> TraconSectorCatalog:
    """Build the published 8-sector NorCal TRACON / Oakland Center / Reno Approach catalog.

    Forms a contiguous planar partition over the full SRTM theater
    (`36.20°N–39.80°N, 123.30°W–119.50°W`) matching all 25 curated airports' frequencies.
    """
    sectors = (
        _make_sector(
            id="NCT_PENINSULA",
            name="NorCal Approach (Peninsula / SF West)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=135.65,
            alt_freqs_mhz=(135.10,),
            airports=("KSFO", "KSQL", "KHAF"),
            polygon_latlon=(
                (38.08, -123.30),
                (38.08, -122.32),
                (37.65, -122.30),
                (37.54, -122.222),
                (37.48, -122.18),
                (37.15, -122.18),
                (37.15, -123.30),
            ),
            base_mva_ft=2600.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_SOUTH_BAY",
            name="NorCal Approach (South Bay / San Jose)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=120.10,
            alt_freqs_mhz=(),
            airports=("KPAO", "KSJC", "KRHV", "1C9"),
            polygon_latlon=(
                (37.54, -122.222),
                (37.54, -121.55),
                (37.15, -121.55),
                (37.15, -121.25),
                (36.20, -121.25),
                (36.20, -121.62),
                (37.15, -121.62),
                (37.15, -122.18),
                (37.48, -122.18),
            ),
            base_mva_ft=2200.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_EAST_BAY",
            name="NorCal Approach (East Bay / Tri-Valley)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=125.35,
            alt_freqs_mhz=(119.90,),
            airports=("KOAK", "KHWD", "KLVK", "KCCR"),
            polygon_latlon=(
                (38.08, -122.32),
                (38.08, -121.55),
                (37.54, -121.55),
                (37.54, -122.222),
                (37.65, -122.30),
            ),
            base_mva_ft=2500.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_NORTH_BAY",
            name="NorCal Approach (Marin / Wine Country)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=127.80,
            alt_freqs_mhz=(),
            airports=("KDVO", "KAPC", "KSTS"),
            polygon_latlon=(
                (39.80, -123.30),
                (39.80, -122.00),
                (38.08, -122.00),
                (38.08, -123.30),
            ),
            base_mva_ft=2800.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_MONTEREY",
            name="NorCal Approach (Monterey Bay)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=127.15,
            alt_freqs_mhz=(),
            airports=("KMRY", "KWVI"),
            polygon_latlon=(
                (37.15, -123.30),
                (37.15, -121.62),
                (36.20, -121.62),
                (36.20, -123.30),
            ),
            base_mva_ft=2600.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_VALLEY",
            name="NorCal Approach (San Joaquin / Gold Country)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=125.10,
            alt_freqs_mhz=(),
            airports=("KSCK", "KMOD", "O22"),
            polygon_latlon=(
                (38.08, -121.55),
                (38.08, -120.32),
                (36.20, -120.32),
                (36.20, -121.25),
                (37.15, -121.25),
                (37.15, -121.55),
            ),
            base_mva_ft=2000.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="NCT_SACRAMENTO",
            name="NorCal Approach (Sacramento / Foothills)",
            facility_callsign="NORCAL APPROACH",
            facility_type="APPROACH",
            freq_mhz=125.40,
            alt_freqs_mhz=(127.40,),
            airports=("KSAC", "KPVF", "KGOO"),
            polygon_latlon=(
                (39.80, -122.00),
                (39.80, -120.32),
                (38.08, -120.32),
                (38.08, -122.00),
            ),
            base_mva_ft=2200.0,
            is_mountainous=False,
        ),
        _make_sector(
            id="ZOA_SIERRA_RENO",
            name="Oakland Center / Reno Approach (High Sierra & Tahoe)",
            facility_callsign="OAKLAND CENTER",
            facility_type="CENTER",
            freq_mhz=127.95,
            alt_freqs_mhz=(119.20,),
            airports=("KTVL", "KTRK", "KRNO"),
            polygon_latlon=(
                (39.80, -120.32),
                (39.80, -119.50),
                (36.20, -119.50),
                (36.20, -120.32),
            ),
            base_mva_ft=8500.0,
            is_mountainous=True,
        ),
    )
    return TraconSectorCatalog(sectors)
