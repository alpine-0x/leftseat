"""NorCal SRTM/USGS DEM terrain heightmap, explicit water mask & surveyed emergency fields.

Lives under `leftseat.core` as published topographic & aeronautical chart data shared by
`sim/world.py` (terrain AGL / JSBSim ground elevation), `sim/examiner.py` (CFIT slope
& water auditing), and `pilot/planner.py` (terrain/obstacle clearance & ray-marched
emergency glide-footprint planning).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from leftseat.core.geo import (
    FT_PER_M,
    M_PER_FT,
    distance_m,
    enu_to_latlon,
    heading_to_unit_en,
)
from leftseat.core.obstacles import ObstacleCatalog, VerticalObstacle


@dataclass(frozen=True, slots=True)
class EmergencyField:
    """Tagged flat agricultural strip / highway corridor / meadow for forced landings."""

    id: str
    name: str
    lat_deg: float
    lon_deg: float
    elevation_ft: float
    heading_true_deg: float
    length_ft: float
    width_ft: float
    surface: str = "AG_FIELD"

    def to_dict(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "name": self.name,
            "lat_deg": round(self.lat_deg, 6),
            "lon_deg": round(self.lon_deg, 6),
            "elevation_ft": round(self.elevation_ft, 1),
            "heading_true_deg": round(self.heading_true_deg, 1),
            "length_ft": round(self.length_ft, 1),
            "width_ft": round(self.width_ft, 1),
            "surface": self.surface,
        }

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> EmergencyField:
        return cls(
            id=str(d["id"]),
            name=str(d["name"]),
            lat_deg=float(d["lat_deg"]),
            lon_deg=float(d["lon_deg"]),
            elevation_ft=float(d["elevation_ft"]),
            heading_true_deg=float(d["heading_true_deg"]),
            length_ft=float(d["length_ft"]),
            width_ft=float(d["width_ft"]),
            surface=str(d.get("surface", "AG_FIELD")),
        )


DEFAULT_EMERGENCY_FIELDS: tuple[EmergencyField, ...] = (
    # Original 6 Phase 3-7 Bay Area, Valley & Tahoe forced-landing strips (exact IDs preserved)
    EmergencyField(
        id="EF_PAO_BAYLANDS",
        name="Palo Alto Baylands Flat Levee",
        lat_deg=37.4725,
        lon_deg=-122.1265,
        elevation_ft=6.0,
        heading_true_deg=324.0,
        length_ft=2200.0,
        width_ft=120.0,
        surface="DIRT_LEVEE",
    ),
    EmergencyField(
        id="EF_HAF_HWY1",
        name="Half Moon Bay Coastal Highway 1",
        lat_deg=37.4820,
        lon_deg=-122.4520,
        elevation_ft=45.0,
        heading_true_deg=345.0,
        length_ft=3200.0,
        width_ft=80.0,
        surface="HIGHWAY",
    ),
    EmergencyField(
        id="EF_COYOTE_VALLEY",
        name="Coyote Valley Agricultural Field",
        lat_deg=37.2120,
        lon_deg=-121.7450,
        elevation_ft=260.0,
        heading_true_deg=325.0,
        length_ft=3800.0,
        width_ft=250.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_LVK_EAST_AG",
        name="Livermore East Valley Ranch Strip",
        lat_deg=37.6880,
        lon_deg=-121.7250,
        elevation_ft=485.0,
        heading_true_deg=270.0,
        length_ft=3500.0,
        width_ft=220.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_SALINAS_AG",
        name="Salinas River Valley Flat Field",
        lat_deg=36.6420,
        lon_deg=-121.6650,
        elevation_ft=75.0,
        heading_true_deg=315.0,
        length_ft=4200.0,
        width_ft=300.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_TVL_MEADOW",
        name="Upper Truckee Flat Meadow",
        lat_deg=38.9280,
        lon_deg=-119.9920,
        elevation_ft=6240.0,
        heading_true_deg=11.0,
        length_ft=2800.0,
        width_ft=180.0,
        surface="MEADOW",
    ),
    # 10 additional Phase 8 surveyed fields covering North Bay, Delta, Central Valley, Foothills & Reno
    EmergencyField(
        id="EF_MARIN_PASTURE",
        name="Novato Baylands Flat Pasture",
        lat_deg=38.1180,
        lon_deg=-122.5250,
        elevation_ft=12.0,
        heading_true_deg=315.0,
        length_ft=2900.0,
        width_ft=180.0,
        surface="PASTURE",
    ),
    EmergencyField(
        id="EF_SONOMA_VALLEY",
        name="Santa Rosa Plain Flat Pasture",
        lat_deg=38.4150,
        lon_deg=-122.7450,
        elevation_ft=110.0,
        heading_true_deg=330.0,
        length_ft=3400.0,
        width_ft=200.0,
        surface="PASTURE",
    ),
    EmergencyField(
        id="EF_NAPA_VINEYARD",
        name="Napa Valley Flat Hay Field",
        lat_deg=38.3180,
        lon_deg=-122.3120,
        elevation_ft=65.0,
        heading_true_deg=345.0,
        length_ft=3100.0,
        width_ft=170.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_DELTA_LEVEE",
        name="Sacramento Delta Flat Ag Strip",
        lat_deg=38.1250,
        lon_deg=-121.5650,
        elevation_ft=5.0,
        heading_true_deg=290.0,
        length_ft=3600.0,
        width_ft=200.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_YOLO_BYPASS",
        name="Yolo Bypass Agricultural Strip",
        lat_deg=38.5550,
        lon_deg=-121.6250,
        elevation_ft=20.0,
        heading_true_deg=355.0,
        length_ft=4500.0,
        width_ft=260.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_TRACY_AG",
        name="Tracy San Joaquin Flat Ag Field",
        lat_deg=37.7680,
        lon_deg=-121.4450,
        elevation_ft=55.0,
        heading_true_deg=285.0,
        length_ft=4000.0,
        width_ft=240.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_MODESTO_WEST",
        name="Modesto West Stanislaus Ag Strip",
        lat_deg=37.6480,
        lon_deg=-121.1150,
        elevation_ft=68.0,
        heading_true_deg=300.0,
        length_ft=3900.0,
        width_ft=240.0,
        surface="AG_FIELD",
    ),
    EmergencyField(
        id="EF_FOOTHILL_EL_DORADO",
        name="El Dorado Foothill Valley Pasture",
        lat_deg=38.6850,
        lon_deg=-120.9450,
        elevation_ft=1290.0,
        heading_true_deg=260.0,
        length_ft=2700.0,
        width_ft=160.0,
        surface="PASTURE",
    ),
    EmergencyField(
        id="EF_TRUCKEE_MARTIS",
        name="Truckee Martis Valley Meadow",
        lat_deg=39.2980,
        lon_deg=-120.1120,
        elevation_ft=5860.0,
        heading_true_deg=295.0,
        length_ft=3100.0,
        width_ft=200.0,
        surface="MEADOW",
    ),
    EmergencyField(
        id="EF_WASHOE_VALLEY",
        name="Washoe Valley Ranch Strip",
        lat_deg=39.2850,
        lon_deg=-119.7950,
        elevation_ft=5045.0,
        heading_true_deg=355.0,
        length_ft=3800.0,
        width_ft=220.0,
        surface="PASTURE",
    ),
)


class TerrainGrid:
    """Fast bilinear-interpolated regional DEM (feet MSL) with explicit water mask & ray-casting."""

    def __init__(
        self,
        lat_min_deg: float,
        lat_max_deg: float,
        lon_min_deg: float,
        lon_max_deg: float,
        elev_ft_grid: np.ndarray,
        emergency_fields: tuple[EmergencyField, ...] = (),
        water_mask: np.ndarray | None = None,
        obstacles: tuple[VerticalObstacle, ...] = (),
        obstacle_catalog: ObstacleCatalog | None = None,
    ) -> None:
        if elev_ft_grid.ndim != 2 or elev_ft_grid.shape[0] < 2 or elev_ft_grid.shape[1] < 2:
            raise ValueError("elev_ft_grid must be a 2D array with shape >= (2, 2)")
        self.lat_min_deg = float(lat_min_deg)
        self.lat_max_deg = float(lat_max_deg)
        self.lon_min_deg = float(lon_min_deg)
        self.lon_max_deg = float(lon_max_deg)
        self.elev_ft_grid = np.asarray(elev_ft_grid, dtype=np.float32)
        self.n_lat, self.n_lon = self.elev_ft_grid.shape
        self._dlat = (self.lat_max_deg - self.lat_min_deg) / (self.n_lat - 1)
        self._dlon = (self.lon_max_deg - self.lon_min_deg) / (self.n_lon - 1)
        self.emergency_fields = tuple(emergency_fields)

        if water_mask is not None:
            wm = np.asarray(water_mask, dtype=np.uint8)
            if wm.shape != self.elev_ft_grid.shape:
                raise ValueError(
                    f"water_mask shape {wm.shape} does not match elev_ft_grid {self.elev_ft_grid.shape}"
                )
            self.water_mask: np.ndarray | None = wm
        else:
            self.water_mask = None

        if obstacle_catalog is not None:
            self.obstacle_catalog: ObstacleCatalog | None = obstacle_catalog
            self.obstacles: tuple[VerticalObstacle, ...] = obstacle_catalog.obstacles
        elif obstacles:
            self.obstacles = tuple(obstacles)
            self.obstacle_catalog = ObstacleCatalog(self.obstacles)
        else:
            self.obstacles = ()
            self.obstacle_catalog = None

    def set_obstacle_catalog(self, catalog: ObstacleCatalog) -> None:
        """Attach a spatially indexed `ObstacleCatalog` to this terrain grid."""
        self.obstacle_catalog = catalog
        self.obstacles = catalog.obstacles

    def elevation_ft(self, lat_deg: float, lon_deg: float) -> float:
        """Bilinear terrain elevation in feet MSL at `(lat_deg, lon_deg)`."""
        u = (lat_deg - self.lat_min_deg) / self._dlat
        v = (lon_deg - self.lon_min_deg) / self._dlon
        u = max(0.0, min(float(self.n_lat - 1), u))
        v = max(0.0, min(float(self.n_lon - 1), v))

        i0 = int(math.floor(u))
        j0 = int(math.floor(v))
        i1 = min(self.n_lat - 1, i0 + 1)
        j1 = min(self.n_lon - 1, j0 + 1)
        fu = u - i0
        fv = v - j0

        g = self.elev_ft_grid
        z00 = float(g[i0, j0])
        z01 = float(g[i0, j1])
        z10 = float(g[i1, j0])
        z11 = float(g[i1, j1])
        return (
            z00 * (1.0 - fu) * (1.0 - fv)
            + z01 * (1.0 - fu) * fv
            + z10 * fu * (1.0 - fv)
            + z11 * fu * fv
        )

    def _elevation_ft_vec(self, lats: np.ndarray, lons: np.ndarray) -> np.ndarray:
        """Fast vectorized bilinear DEM elevation lookup (ft MSL) for numpy arrays."""
        u = np.clip((lats - self.lat_min_deg) / self._dlat, 0.0, float(self.n_lat - 1))
        v = np.clip((lons - self.lon_min_deg) / self._dlon, 0.0, float(self.n_lon - 1))
        i0 = np.floor(u).astype(np.int32)
        j0 = np.floor(v).astype(np.int32)
        i1 = np.minimum(self.n_lat - 1, i0 + 1)
        j1 = np.minimum(self.n_lon - 1, j0 + 1)
        fu = u - i0
        fv = v - j0
        g = self.elev_ft_grid
        return (
            g[i0, j0] * (1.0 - fu) * (1.0 - fv)
            + g[i0, j1] * (1.0 - fu) * fv
            + g[i1, j0] * fu * (1.0 - fv)
            + g[i1, j1] * fu * fv
        )

    def is_water(self, lat_deg: float, lon_deg: float) -> bool:
        """Return True if `(lat_deg, lon_deg)` is open water (ocean, bay, or alpine lake)."""
        if self.water_mask is not None:
            u = (lat_deg - self.lat_min_deg) / self._dlat
            v = (lon_deg - self.lon_min_deg) / self._dlon
            i = max(0, min(self.n_lat - 1, int(round(u))))
            j = max(0, min(self.n_lon - 1, int(round(v))))
            return bool(self.water_mask[i, j] != 0)
        return self.elevation_ft(lat_deg, lon_deg) <= 0.5

    def gradient_en(
        self,
        lat_deg: float,
        lon_deg: float,
        span_m: float = 1000.0,
    ) -> tuple[float, float]:
        """Mesoscale terrain slope `(dz_de, dz_dn)` (dimensionless m/m) via central differences."""
        span = max(50.0, float(span_m))
        m_per_deg_lat = 110992.0
        cos_lat = max(0.2, math.cos(math.radians(lat_deg)))
        m_per_deg_lon = 111320.0 * cos_lat
        dlat = span / m_per_deg_lat
        dlon = span / m_per_deg_lon
        z_e = self.elevation_ft(lat_deg, lon_deg + dlon)
        z_w = self.elevation_ft(lat_deg, lon_deg - dlon)
        z_n = self.elevation_ft(lat_deg + dlat, lon_deg)
        z_s = self.elevation_ft(lat_deg - dlat, lon_deg)
        inv_2span = M_PER_FT / (2.0 * span)
        return (z_e - z_w) * inv_2span, (z_n - z_s) * inv_2span

    def gradient_en_vec(
        self,
        lats: np.ndarray,
        lons: np.ndarray,
        span_m: float = 1000.0,
    ) -> tuple[np.ndarray, np.ndarray]:
        """Vectorized mesoscale terrain slope `(dz_de, dz_dn)` (dimensionless m/m)."""
        span = max(50.0, float(span_m))
        dlat = span / 110992.0
        cos_lat = np.maximum(0.2, np.cos(np.radians(lats)))
        dlon = span / (111320.0 * cos_lat)
        z_e = self._elevation_ft_vec(lats, lons + dlon)
        z_w = self._elevation_ft_vec(lats, lons - dlon)
        z_n = self._elevation_ft_vec(lats + dlat, lons)
        z_s = self._elevation_ft_vec(lats - dlat, lons)
        inv_2span = M_PER_FT / (2.0 * span)
        return (z_e - z_w) * inv_2span, (z_n - z_s) * inv_2span

    def slope_deg(self, lat_deg: float, lon_deg: float) -> float:
        """Local terrain slope magnitude (degrees) via central finite differences."""
        step_lat = self._dlat
        step_lon = self._dlon
        z_n = self.elevation_ft(lat_deg + step_lat, lon_deg)
        z_s = self.elevation_ft(lat_deg - step_lat, lon_deg)
        z_e = self.elevation_ft(lat_deg, lon_deg + step_lon)
        z_w = self.elevation_ft(lat_deg, lon_deg - step_lon)

        dy_m = max(1.0, 2.0 * step_lat * 110992.0)
        dx_m = max(1.0, 2.0 * step_lon * 111320.0 * max(0.2, math.cos(math.radians(lat_deg))))
        dz_dn = ((z_n - z_s) * M_PER_FT) / dy_m
        dz_de = ((z_e - z_w) * M_PER_FT) / dx_m
        return math.degrees(math.atan(math.hypot(dz_dn, dz_de)))

    def raycast_ridge_clearance_ft(
        self,
        lat1: float,
        lon1: float,
        alt1_ft: float,
        lat2: float,
        lon2: float,
        alt2_ft: float,
        step_m: float = 250.0,
        clearance_pad_ft: float = 50.0,
        obstacle_catalog: ObstacleCatalog | None = None,
    ) -> tuple[float, float]:
        """Ray-march a 3D glide/flight segment across DEM terrain and charted vertical obstacles.

        Returns `(min_clearance_ft, first_impact_dist_m)`:
        - `min_clearance_ft < 0` indicates terrain or an obstacle pierces the 3D ray.
        - `first_impact_dist_m` is the distance from `(lat1, lon1)` to the first impact point
          (or the full segment distance `dist_m` when completely clear).
        """
        dist_m = distance_m(lat1, lon1, lat2, lon2)
        if dist_m < 1.0:
            z = self.elevation_ft(lat1, lon1)
            clr = alt1_ft - z
            return clr, (0.0 if clr < 0.0 else dist_m)

        n_steps = max(2, int(math.ceil(dist_m / max(25.0, step_m))))
        # Interior sample fractions (exclude t=0 start and t=1 touchdown threshold)
        t_vals = np.arange(1, n_steps, dtype=np.float64) * (1.0 / n_steps)

        lats = lat1 + t_vals * (lat2 - lat1)
        lons = lon1 + t_vals * (lon2 - lon1)
        ray_alts = alt1_ft + t_vals * (alt2_ft - alt1_ft)
        terr_alts = self._elevation_ft_vec(lats, lons)

        # Smoothly taper safety pad to 0 within final 400 m of landing threshold so flat
        # approaches to a runway at (site_elev + 35 ft) do not self-clip at the threshold.
        rem_m = (1.0 - t_vals) * dist_m
        pad_vec = clearance_pad_ft * np.clip(rem_m / 400.0, 0.0, 1.0)
        clearances = ray_alts - (terr_alts + pad_vec)

        min_clr = float(np.min(clearances))
        neg_idx = np.flatnonzero(clearances < 0.0)
        if neg_idx.size > 0:
            first_idx = int(neg_idx[0])
            first_impact_m = float(t_vals[first_idx] * dist_m)
        else:
            first_impact_m = dist_m

        cat = obstacle_catalog if obstacle_catalog is not None else self.obstacle_catalog
        if cat is not None and len(cat) > 0:
            hits = cat.obstacles_along_segment(lat1, lon1, lat2, lon2, corridor_half_width_m=45.0)
            for obs, along_m in hits:
                # Ignore obstacles strictly behind start or right at/beyond touchdown end
                if along_m <= 40.0 or along_m >= dist_m - 60.0:
                    continue
                t_obs = along_m / dist_m
                ray_alt_obs = alt1_ft + t_obs * (alt2_ft - alt1_ft)
                rem_obs_m = dist_m - along_m
                pad_obs = clearance_pad_ft * max(0.0, min(1.0, rem_obs_m / 400.0))
                obs_clr = ray_alt_obs - (obs.top_msl_ft + pad_obs)
                if obs_clr < min_clr:
                    min_clr = obs_clr
                if obs_clr < 0.0 and along_m < first_impact_m:
                    first_impact_m = along_m

        return min_clr, first_impact_m

    def raycast_glide_impact_m(
        self,
        lat_deg: float,
        lon_deg: float,
        start_alt_msl_ft: float,
        azimuth_true_deg: float,
        eff_ld: float,
        max_dist_m: float = 45000.0,
        step_m: float = 250.0,
        obstacle_catalog: ObstacleCatalog | None = None,
    ) -> float:
        """Ray-march a descending glide ray along `azimuth_true_deg` until terrain/obstacle impact."""
        ld = max(0.5, float(eff_ld))
        if start_alt_msl_ft <= self.elevation_ft(lat_deg, lon_deg):
            return 0.0

        # Upper-bound search distance assuming glide down to sea level (-50 ft safety margin)
        sea_level_range_m = max(120.0, ((start_alt_msl_ft + 50.0) * M_PER_FT) * ld)
        search_m = min(max_dist_m, sea_level_range_m)
        n_steps = max(2, int(math.ceil(search_m / max(50.0, step_m))))

        ue, un = heading_to_unit_en(azimuth_true_deg)
        dists = np.arange(1, n_steps + 1, dtype=np.float64) * (search_m / n_steps)
        m_per_deg_lat = 110992.0
        m_per_deg_lon = 111320.0 * max(0.2, math.cos(math.radians(lat_deg)))
        lats = lat_deg + (dists * un) / m_per_deg_lat
        lons = lon_deg + (dists * ue) / m_per_deg_lon

        ray_alts = start_alt_msl_ft - (dists * FT_PER_M) / ld
        terr_alts = self._elevation_ft_vec(lats, lons)
        clr = ray_alts - terr_alts

        neg_idx = np.flatnonzero(clr <= 0.0)
        if neg_idx.size > 0:
            idx = int(neg_idx[0])
            if idx == 0:
                c0 = max(0.0, start_alt_msl_ft - self.elevation_ft(lat_deg, lon_deg))
                c1 = float(clr[0])
                frac = c0 / max(1e-6, c0 - c1)
                impact_m = float(dists[0] * max(0.0, min(1.0, frac)))
            else:
                c0 = float(clr[idx - 1])
                c1 = float(clr[idx])
                frac = c0 / max(1e-6, c0 - c1)
                impact_m = float(dists[idx - 1] + frac * (dists[idx] - dists[idx - 1]))
        else:
            impact_m = float(search_m)

        cat = obstacle_catalog if obstacle_catalog is not None else self.obstacle_catalog
        if cat is not None and len(cat) > 0 and impact_m > 50.0:
            end_lat, end_lon = enu_to_latlon(impact_m * ue, impact_m * un, lat_deg, lon_deg)
            hits = cat.obstacles_along_segment(
                lat_deg, lon_deg, end_lat, end_lon, corridor_half_width_m=45.0
            )
            for obs, along_m in hits:
                if along_m <= 30.0 or along_m >= impact_m:
                    continue
                ray_alt = start_alt_msl_ft - (along_m * FT_PER_M) / ld
                if ray_alt <= obs.top_msl_ft:
                    impact_m = min(impact_m, along_m)

        return max(0.0, impact_m)

    def raycast_glide_ring_m(
        self,
        lat_deg: float,
        lon_deg: float,
        start_alts_msl_ft: np.ndarray,
        ue_arr: np.ndarray,
        un_arr: np.ndarray,
        eff_lds: np.ndarray,
        max_dist_m: float = 45000.0,
        step_m: float = 250.0,
        obstacle_catalog: ObstacleCatalog | None = None,
    ) -> np.ndarray:
        """Vectorized multi-azimuth glide ray-march across DEM terrain and charted obstacles."""
        n_az = int(start_alts_msl_ft.shape[0])
        lds = np.maximum(0.5, eff_lds)
        start_terr = self.elevation_ft(lat_deg, lon_deg)
        valid = start_alts_msl_ft > start_terr
        if not np.any(valid):
            return np.zeros(n_az, dtype=np.float64)

        sea_level_range = np.maximum(120.0, ((start_alts_msl_ft + 50.0) * M_PER_FT) * lds)
        search_m = np.minimum(max_dist_m, sea_level_range)
        search_m = np.where(valid, search_m, 0.0)
        max_search = float(np.max(search_m))
        n_steps = max(2, int(math.ceil(max_search / max(50.0, step_m))))

        fracs = np.arange(1, n_steps + 1, dtype=np.float64) * (1.0 / n_steps)
        dists = search_m[:, None] * fracs[None, :]
        inv_lat = 1.0 / 110992.0
        inv_lon = 1.0 / (111320.0 * max(0.2, math.cos(math.radians(lat_deg))))
        lats = lat_deg + (dists * un_arr[:, None]) * inv_lat
        lons = lon_deg + (dists * ue_arr[:, None]) * inv_lon

        ray_alts = start_alts_msl_ft[:, None] - (dists * FT_PER_M) / lds[:, None]
        terr_alts = self._elevation_ft_vec(lats, lons)
        clr = ray_alts - terr_alts

        hit_mask = clr <= 0.0
        has_hit = np.any(hit_mask, axis=1)
        first_idx = np.argmax(hit_mask, axis=1)

        impacts = search_m.copy()
        impacts[~valid] = 0.0
        hit_rows = np.flatnonzero(valid & has_hit)
        for r in hit_rows:
            idx = int(first_idx[r])
            if idx == 0:
                c0 = max(0.0, float(start_alts_msl_ft[r]) - start_terr)
                c1 = float(clr[r, 0])
                frac = c0 / max(1e-6, c0 - c1)
                impacts[r] = float(dists[r, 0]) * max(0.0, min(1.0, frac))
            else:
                c0 = float(clr[r, idx - 1])
                c1 = float(clr[r, idx])
                frac = c0 / max(1e-6, c0 - c1)
                d0 = float(dists[r, idx - 1])
                impacts[r] = d0 + frac * (float(dists[r, idx]) - d0)

        cat = obstacle_catalog if obstacle_catalog is not None else self.obstacle_catalog
        if cat is not None and len(cat) > 0:
            for r in range(n_az):
                imp = float(impacts[r])
                if imp <= 50.0:
                    continue
                end_lat = lat_deg + (imp * float(un_arr[r])) * inv_lat
                end_lon = lon_deg + (imp * float(ue_arr[r])) * inv_lon
                hits = cat.obstacles_along_segment(
                    lat_deg, lon_deg, end_lat, end_lon, corridor_half_width_m=45.0
                )
                if hits:
                    s_alt = float(start_alts_msl_ft[r])
                    inv_ld_ft = FT_PER_M / float(lds[r])
                    for obs, along_m in hits:
                        if along_m <= 30.0 or along_m >= imp:
                            continue
                        if s_alt - along_m * inv_ld_ft <= obs.top_msl_ft:
                            imp = along_m
                    impacts[r] = imp

        np.maximum(impacts, 0.0, out=impacts)
        return impacts

    def max_elevation_along_segment_ft(
        self,
        lat1_deg: float,
        lon1_deg: float,
        lat2_deg: float,
        lon2_deg: float,
        samples: int = 40,
        corridor_half_width_deg: float = 0.025,
        obstacle_catalog: ObstacleCatalog | None = None,
    ) -> float:
        """Sample maximum terrain (+ charted obstacle top) elevation along a route corridor."""
        seg_dist_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg)
        n = max(2, samples, int(math.ceil(seg_dist_m / 1200.0)))
        dlat = lat2_deg - lat1_deg
        dlon = lon2_deg - lon1_deg
        seg_len = math.hypot(dlat, dlon)
        if seg_len > 1e-6:
            plat = -dlon / seg_len * corridor_half_width_deg
            plon = dlat / seg_len * corridor_half_width_deg
        else:
            plat, plon = 0.0, 0.0

        t = np.arange(n + 1, dtype=np.float64) * (1.0 / n)
        base_lat = lat1_deg + t * dlat
        base_lon = lon1_deg + t * dlon
        max_elev = -math.inf
        for s in (-1.0, -0.5, 0.0, 0.5, 1.0):
            zs = self._elevation_ft_vec(base_lat + s * plat, base_lon + s * plon)
            z_max = float(np.max(zs))
            if z_max > max_elev:
                max_elev = z_max

        cat = obstacle_catalog if obstacle_catalog is not None else self.obstacle_catalog
        if cat is not None and len(cat) > 0:
            corridor_m = max(600.0, corridor_half_width_deg * 111000.0)
            for obs, _ in cat.obstacles_along_segment(
                lat1_deg, lon1_deg, lat2_deg, lon2_deg, corridor_half_width_m=corridor_m
            ):
                if obs.top_msl_ft > max_elev:
                    max_elev = obs.top_msl_ft

        return 0.0 if max_elev == -math.inf else max_elev

    def nearby_emergency_fields(
        self,
        lat_deg: float,
        lon_deg: float,
        radius_m: float = 30000.0,
    ) -> list[tuple[EmergencyField, float]]:
        """Return emergency landing fields within `radius_m`, sorted by distance."""
        out: list[tuple[EmergencyField, float]] = []
        for ef in self.emergency_fields:
            d = distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg)
            if d <= radius_m:
                out.append((ef, d))
        out.sort(key=lambda item: item[1])
        return out

    def save(
        self,
        npz_path: Path,
        fields_path: Path | None = None,
        quantize_int16: bool = True,
    ) -> None:
        npz_path.parent.mkdir(parents=True, exist_ok=True)
        payload: dict[str, np.ndarray] = {
            "lat_min_deg": np.array([self.lat_min_deg], dtype=np.float64),
            "lat_max_deg": np.array([self.lat_max_deg], dtype=np.float64),
            "lon_min_deg": np.array([self.lon_min_deg], dtype=np.float64),
            "lon_max_deg": np.array([self.lon_max_deg], dtype=np.float64),
        }
        if quantize_int16:
            # Lossless 1-ft 2D-delta int16 encoding (row + col diff) keeps 901x951 real SRTM DEM < 750 KB
            q = np.rint(np.clip(self.elev_ft_grid, -30000.0, 30000.0)).astype(np.int32)
            d1 = np.diff(q, axis=1, prepend=np.zeros((q.shape[0], 1), dtype=np.int32))
            d2 = np.diff(d1, axis=0, prepend=np.zeros((1, q.shape[1]), dtype=np.int32))
            # Split byte planes (hi/lo) so zlib compresses near-zero high bytes down to almost nothing
            d2_i16 = np.clip(d2, -32768, 32767).astype(np.int16)
            raw_bytes = d2_i16.view(np.uint8).reshape(d2_i16.shape[0], d2_i16.shape[1], 2)
            payload["elev_d2_lo"] = np.ascontiguousarray(raw_bytes[:, :, 0])
            payload["elev_d2_hi"] = np.ascontiguousarray(raw_bytes[:, :, 1])
            payload["elev_scale"] = np.array([1.0], dtype=np.float32)
        else:
            payload["elev_ft_grid"] = self.elev_ft_grid.astype(np.float32)

        if self.water_mask is not None:
            payload["water_mask_bits"] = np.packbits(self.water_mask.astype(np.uint8).ravel())
            payload["water_mask_shape"] = np.array(self.water_mask.shape, dtype=np.int32)

        np.savez_compressed(npz_path, **payload)
        if fields_path is not None:
            fields_path.parent.mkdir(parents=True, exist_ok=True)
            fields_path.write_text(
                json.dumps([f.to_dict() for f in self.emergency_fields], indent=2) + "\n",
                encoding="utf-8",
            )

    @classmethod
    def load(cls, npz_path: Path, fields_path: Path | None = None) -> TerrainGrid:
        with np.load(npz_path) as data:
            lat_min = float(data["lat_min_deg"][0])
            lat_max = float(data["lat_max_deg"][0])
            lon_min = float(data["lon_min_deg"][0])
            lon_max = float(data["lon_max_deg"][0])
            scale = float(data["elev_scale"][0]) if "elev_scale" in data else 1.0
            if "elev_d2_lo" in data and "elev_d2_hi" in data:
                lo = data["elev_d2_lo"]
                hi = data["elev_d2_hi"]
                stacked = np.stack((lo, hi), axis=-1)
                d2 = np.ascontiguousarray(stacked).view(np.int16).reshape(lo.shape).astype(np.int32)
                raw_grid = np.cumsum(np.cumsum(d2, axis=0), axis=1)
            else:
                raw_grid = data["elev_ft_grid"]
            grid = raw_grid.astype(np.float32) * np.float32(scale)
            if "water_mask_bits" in data:
                wm_shape = tuple(int(v) for v in data["water_mask_shape"])
                n_total = wm_shape[0] * wm_shape[1]
                water_mask = np.unpackbits(data["water_mask_bits"])[:n_total].reshape(wm_shape).astype(np.uint8)
            else:
                water_mask = None

        fields: list[EmergencyField] = []
        if fields_path is not None and fields_path.exists():
            raw = json.loads(fields_path.read_text(encoding="utf-8"))
            fields = [EmergencyField.from_dict(item) for item in raw]
        return cls(
            lat_min_deg=lat_min,
            lat_max_deg=lat_max,
            lon_min_deg=lon_min,
            lon_max_deg=lon_max,
            elev_ft_grid=grid,
            emergency_fields=tuple(fields),
            water_mask=water_mask,
        )


def _default_terrain_dir() -> Path:
    return Path(__file__).resolve().parents[3] / "data" / "terrain"


def build_norcal_terrain_grid(
    airport_flattening: list[tuple[float, float, float]] | None = None,
) -> TerrainGrid:
    """Deterministic offline fallback elevation grid (36.2-39.8N, 123.3-119.5W) with water mask.

    Used automatically when `data/terrain/norcal_srtm.npz` (built from real AWS/Mapzen Terrarium
    SRTM + USGS 3DEP tiles via `scripts/build_norcal_dem.py`) is absent.
    """
    lat_min, lat_max = 36.2, 39.8
    lon_min, lon_max = -123.3, -119.5
    n_lat, n_lon = 181, 191  # 0.02 deg (~2.2 km) offline fallback spacing

    lats = np.linspace(lat_min, lat_max, n_lat)
    lons = np.linspace(lon_min, lon_max, n_lon)
    LON, LAT = np.meshgrid(lons, lats)

    def _gauss_peak(lat0: float, lon0: float, s_lat: float, s_lon: float, amp: float) -> np.ndarray:
        return amp * np.exp(-0.5 * (((LAT - lat0) / s_lat) ** 2 + ((LON - lon0) / s_lon) ** 2))

    def _ridge(
        lat1: float,
        lon1: float,
        lat2: float,
        lon2: float,
        width_deg: float,
        amp: float,
    ) -> np.ndarray:
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        seg2 = dlat * dlat + dlon * dlon
        t = np.clip(((LAT - lat1) * dlat + (LON - lon1) * dlon) / max(1e-9, seg2), 0.0, 1.0)
        proj_lat = lat1 + t * dlat
        proj_lon = lon1 + t * dlon
        dist2 = (LAT - proj_lat) ** 2 + (LON - proj_lon) ** 2
        return amp * np.exp(-0.5 * dist2 / (width_deg * width_deg))

    elev = np.zeros_like(LAT, dtype=np.float64)

    # 1. Coastline land mask (Pacific Ocean west of California coast -> 0 ft)
    coast_lon = np.interp(
        LAT,
        [36.2, 36.60, 36.85, 37.00, 37.25, 37.51, 37.78, 38.10, 38.60, 39.20, 39.80],
        [-121.88, -121.92, -121.82, -122.05, -122.41, -122.52, -122.51, -122.98, -123.35, -123.70, -123.85],
    )
    inland = np.clip((LON - coast_lon) / 0.04, 0.0, 1.0)
    elev += inland * 120.0

    # 2. Santa Cruz Mountains ridge
    elev += _ridge(37.58, -122.41, 37.12, -121.92, width_deg=0.055, amp=2350.0)
    elev += _gauss_peak(37.39, -122.28, 0.05, 0.04, 480.0)
    elev += _gauss_peak(37.11, -121.84, 0.08, 0.07, 1550.0)  # Loma Prieta

    # 3. East Bay Hills, Diablo Range & North Bay Coast Ranges
    elev += _ridge(37.90, -122.20, 37.30, -121.65, width_deg=0.085, amp=1650.0)
    elev += _gauss_peak(37.8816, -121.9142, 0.06, 0.06, 3550.0)  # Mt. Diablo (>3,500 ft)
    elev += _gauss_peak(37.34, -121.64, 0.09, 0.09, 2650.0)  # Mt. Hamilton
    elev += _ridge(37.58, -121.62, 36.80, -121.20, width_deg=0.14, amp=1850.0)
    elev += _ridge(38.80, -122.65, 38.00, -122.55, width_deg=0.10, amp=1450.0)

    # 4. Santa Lucia Range south of Monterey
    elev += _ridge(36.50, -121.88, 36.30, -121.45, width_deg=0.09, amp=2400.0)

    # 5. Sierra Nevada Foothills, Main Crest & Carson Range
    sierra_ramp = np.clip((LON - (-121.15)) / 1.05, 0.0, 1.0) ** 1.45
    elev += sierra_ramp * 7800.0
    elev += _ridge(39.40, -120.22, 38.45, -119.95, width_deg=0.11, amp=2600.0)  # Desolation / Donner crest
    elev += _ridge(39.35, -119.86, 38.65, -119.82, width_deg=0.08, amp=2200.0)  # Carson Range

    # 6. Carve San Francisco, San Pablo & Suisun Bays (0 ft)
    bay_mask = np.maximum(
        _ridge(37.85, -122.37, 37.45, -122.07, width_deg=0.055, amp=1.0),
        _ridge(38.08, -122.40, 38.06, -122.00, width_deg=0.045, amp=1.0),
    )
    elev *= 1.0 - np.clip(bay_mask * 1.45, 0.0, 1.0)
    elev[bay_mask >= 0.70] = 0.0

    # 7. Carve Valleys (Livermore, Santa Clara, Central Valley / Delta, Reno Basin)
    lv_valley = _gauss_peak(37.69, -121.82, 0.045, 0.075, 1.0)
    elev = elev * (1.0 - 0.88 * lv_valley) + 400.0 * (0.88 * lv_valley)

    sc_valley = _ridge(37.44, -122.04, 37.22, -121.78, width_deg=0.055, amp=0.92)
    elev = elev * (1.0 - sc_valley) + 85.0 * sc_valley

    cv_floor = _ridge(39.10, -121.55, 37.40, -121.10, width_deg=0.22, amp=0.90)
    elev = elev * (1.0 - cv_floor) + 35.0 * cv_floor

    reno_basin = _gauss_peak(39.50, -119.77, 0.09, 0.09, 1.0)
    elev = elev * (1.0 - 0.94 * reno_basin) + 4415.0 * (0.94 * reno_basin)

    # 8. Carve Lake Tahoe Basin (lake surface 6,225 ft, South Lake Tahoe valley 6,268 ft)
    tahoe_basin = _gauss_peak(39.09, -120.04, 0.14, 0.095, 1.0)
    elev = elev * (1.0 - 0.97 * tahoe_basin) + 6225.0 * (0.97 * tahoe_basin)
    ktvl_valley = _gauss_peak(38.8939, -119.9953, 0.042, 0.042, 1.0)
    elev = elev * (1.0 - 0.98 * ktvl_valley) + 6268.0 * (0.98 * ktvl_valley)

    elev *= inland
    elev = np.maximum(0.0, elev)

    # Explicit water_mask (Pacific + SF/San Pablo Bays + Lake Tahoe at 6,225 ft MSL)
    water_mask = np.zeros(elev.shape, dtype=np.uint8)
    water_mask[(LON < coast_lon) | ((elev <= 0.5) & (LON <= -121.88))] = 1
    tahoe_poly = (
        ((LAT - 39.095) / 0.135) ** 2 + ((LON - (-120.040)) / 0.078) ** 2
    ) <= 1.0
    water_mask[tahoe_poly] = 1
    elev[tahoe_poly] = 6225.0

    emergency_fields = DEFAULT_EMERGENCY_FIELDS
    for ef in emergency_fields:
        dist_deg = np.hypot(LAT - ef.lat_deg, (LON - ef.lon_deg) * math.cos(math.radians(ef.lat_deg)))
        blend = np.where(
            dist_deg <= 0.016,
            1.0,
            np.where(
                dist_deg >= 0.036,
                0.0,
                0.5 * (1.0 + np.cos(math.pi * (dist_deg - 0.016) / (0.036 - 0.016))),
            ),
        )
        elev = elev * (1.0 - blend) + ef.elevation_ft * blend
        water_mask[dist_deg <= 0.014] = 0

    default_pads = [
        (37.4611, -122.1150, 4.0),     # KPAO
        (37.5119, -122.2495, 5.0),     # KSQL
        (37.5134, -122.5012, 66.0),    # KHAF
        (37.6188, -122.3754, 13.0),    # KSFO
        (36.5870, -121.8430, 257.0),   # KMRY
        (37.3626, -121.9290, 62.0),    # KSJC
        (37.3329, -121.8198, 135.0),   # KRHV
        (36.9357, -121.7896, 163.0),   # KWVI
        (36.9530, -121.4622, 153.0),   # 1C9
        (37.7213, -122.2207, 9.0),     # KOAK
        (37.6592, -122.1217, 52.0),    # KHWD
        (37.9897, -122.0569, 26.0),    # KCCR
        (37.6934, -121.8204, 400.0),   # KLVK
        (38.1436, -122.5567, 2.0),     # KDVO
        (38.2132, -122.2807, 36.0),    # KAPC
        (38.5090, -122.8129, 129.0),   # KSTS
        (38.5125, -121.4935, 24.0),    # KSAC
        (37.8942, -121.2383, 33.0),    # KSCK
        (37.6258, -120.9544, 99.0),    # KMOD
        (38.0304, -120.4146, 2121.0),  # O22
        (38.7242, -120.7533, 2585.0),  # KPVF
        (39.2240, -121.0031, 3152.0),  # KGOO
        (38.8939, -119.9953, 6268.0),  # KTVL
        (39.3201, -120.1396, 5904.0),  # KTRK
        (39.4991, -119.7681, 4415.0),  # KRNO
    ]
    for ap_lat, ap_lon, ap_elev in (airport_flattening or default_pads):
        dist_deg = np.hypot(LAT - ap_lat, (LON - ap_lon) * math.cos(math.radians(ap_lat)))
        blend = np.where(
            dist_deg <= 0.025,
            1.0,
            np.where(
                dist_deg >= 0.048,
                0.0,
                0.5 * (1.0 + np.cos(math.pi * (dist_deg - 0.025) / (0.048 - 0.025))),
            ),
        )
        elev = elev * (1.0 - blend) + ap_elev * blend
        water_mask[dist_deg <= 0.022] = 0

    grid = TerrainGrid(
        lat_min_deg=lat_min,
        lat_max_deg=lat_max,
        lon_min_deg=lon_min,
        lon_max_deg=lon_max,
        elev_ft_grid=elev.astype(np.float32),
        emergency_fields=emergency_fields,
        water_mask=water_mask,
    )
    synced_fields = tuple(
        EmergencyField(
            id=ef.id,
            name=ef.name,
            lat_deg=ef.lat_deg,
            lon_deg=ef.lon_deg,
            elevation_ft=round(grid.elevation_ft(ef.lat_deg, ef.lon_deg), 1),
            heading_true_deg=ef.heading_true_deg,
            length_ft=ef.length_ft,
            width_ft=ef.width_ft,
            surface=ef.surface,
        )
        for ef in emergency_fields
    )
    grid.emergency_fields = synced_fields
    return grid


def load_norcal_terrain(terrain_dir: Path | None = None) -> TerrainGrid:
    """Load the NorCal SRTM terrain grid & emergency fields from `data/terrain/`."""
    directory = terrain_dir or _default_terrain_dir()
    npz_path = directory / "norcal_srtm.npz"
    fields_path = directory / "emergency_fields.json"
    if npz_path.exists():
        return TerrainGrid.load(npz_path, fields_path)
    return build_norcal_terrain_grid()
