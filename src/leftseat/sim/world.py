"""NorCal World, SRTM terrain, 3D spatial weather cells, Dryden turbulence & navaid propagation."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from leftseat.core.airspace import AirspaceCatalog, build_norcal_airspace
from leftseat.core.airport import Airport, build_kpao_airport, load_norcal_airports
from leftseat.core.bus import FisbMetar
from leftseat.core.geo import (
    KT_TO_FPS,
    M_PER_FT,
    distance_m,
    heading_diff_deg,
    wgs84_deg_to_m_scales,
    wind_from_to_ne_fps,
    wind_ne_fps_to_from_kt,
    wrap_360,
)
from leftseat.core.nav import (
    INVALID_ILS_READING,
    INVALID_VOR_READING,
    M_PER_NM,
    NORCAL_VORS,
    IlsApproach,
    IlsReading,
    VorBeacon,
    VorReading,
    compute_ils_reading,
    compute_vor_reading,
)
from leftseat.core.obstacles import ObstacleCatalog, build_norcal_obstacles
from leftseat.core.procedures import ProcedureCatalog, build_norcal_procedures
from leftseat.core.terrain import TerrainGrid, load_norcal_terrain
from leftseat.core.tracon import TraconSectorCatalog, build_norcal_tracon_catalog
from leftseat.sim.truth import EnvironmentState


@dataclass(slots=True)
class WindModel:
    """Deterministic steady wind + smooth multi-harmonic gusts & light turbulence."""

    wind_from_true_deg: float = 0.0
    speed_kt: float = 0.0
    gust_kt: float = 0.0
    dir_var_deg: float = 0.0
    vertical_gust_fps: float = 0.0
    seed: int = 42
    _phases: tuple[float, ...] = field(default=(), init=False, repr=False)

    def __post_init__(self) -> None:
        rng = np.random.default_rng(self.seed)
        self._phases = tuple(float(x) for x in rng.uniform(0.0, 2.0 * math.pi, size=6))

    def sample_ne_down_fps(
        self,
        sim_time_s: float,
        alt_agl_ft: float = 0.0,
    ) -> tuple[float, float, float]:
        """Return instantaneous (wind_north_fps, wind_east_fps, wind_down_fps)."""
        if self.speed_kt <= 1e-6 and self.gust_kt <= 1e-6 and self.vertical_gust_fps <= 1e-6:
            return 0.0, 0.0, 0.0

        p = self._phases
        g_wave = (
            0.55 * math.sin(0.41 * sim_time_s + p[0])
            + 0.30 * math.sin(0.89 * sim_time_s + p[1])
            + 0.15 * math.sin(1.73 * sim_time_s + p[2])
        )
        inst_speed_kt = max(0.0, self.speed_kt + self.gust_kt * g_wave)

        dir_wave = (
            0.65 * math.sin(0.31 * sim_time_s + p[3])
            + 0.35 * math.sin(0.77 * sim_time_s + p[4])
        )
        inst_dir_deg = wrap_360(self.wind_from_true_deg + self.dir_var_deg * dir_wave)

        vn_fps, ve_fps = wind_from_to_ne_fps(inst_dir_deg, inst_speed_kt)

        # Vertical turbulence tapers to zero near the ground
        agl_scale = max(0.0, min(1.0, (alt_agl_ft - 15.0) / 80.0))
        vd_fps = self.vertical_gust_fps * agl_scale * math.sin(1.13 * sim_time_s + p[5])
        return vn_fps, ve_fps, vd_fps

    @classmethod
    def calm(cls) -> WindModel:
        return cls()

    @classmethod
    def crosswind_for_runway(
        cls,
        runway_heading_true_deg: float,
        crosswind_kt: float,
        gust_kt: float = 4.0,
        from_right: bool = True,
        headwind_kt: float = 2.0,
        dir_var_deg: float = 6.0,
        vertical_gust_fps: float = 1.2,
        seed: int = 42,
    ) -> WindModel:
        """Construct a wind model with specified crosswind & headwind relative to runway."""
        rel_rad = math.atan2(crosswind_kt if from_right else -crosswind_kt, headwind_kt)
        wind_from_deg = wrap_360(runway_heading_true_deg + math.degrees(rel_rad))
        total_spd = math.hypot(crosswind_kt, headwind_kt)
        return cls(
            wind_from_true_deg=wind_from_deg,
            speed_kt=total_spd,
            gust_kt=gust_kt,
            dir_var_deg=dir_var_deg,
            vertical_gust_fps=vertical_gust_fps,
            seed=seed,
        )


class DrydenTurbulence:
    """Deterministic MIL-F-8785C-inspired Dryden continuous turbulence shaping filter.

    Produces smooth, time-correlated `(dn_fps, de_fps, dd_fps)` atmospheric gusts scaled
    by turbulence intensity (`0.0` calm .. `1.0` severe), airspeed, and height AGL.
    """

    def __init__(self, seed: int = 101) -> None:
        self._rng = np.random.default_rng(seed)
        self._u = 0.0
        self._v = 0.0
        self._w = 0.0
        self._last_t: float | None = None

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self._u = 0.0
        self._v = 0.0
        self._w = 0.0
        self._last_t = None

    def sample(
        self,
        sim_time_s: float,
        intensity: float,
        tas_kt: float,
        alt_agl_ft: float,
    ) -> tuple[float, float, float]:
        """Advance Dryden shaping filters and return `(vn_fps, ve_fps, vd_fps)`."""
        if intensity <= 1e-4:
            self._u *= 0.9
            self._v *= 0.9
            self._w *= 0.9
            self._last_t = sim_time_s
            return 0.0, 0.0, 0.0

        if self._last_t is None or sim_time_s <= self._last_t:
            dt = 1.0 / 60.0
        else:
            dt = min(0.25, sim_time_s - self._last_t)
        self._last_t = sim_time_s

        # MIL-F-8785C low/medium altitude turbulence scales
        h_ft = max(30.0, min(2000.0, alt_agl_ft))
        v_fps = max(50.0, tas_kt * KT_TO_FPS)
        l_u = max(120.0, h_ft / ((0.177 + 0.000823 * h_ft) ** 1.2))
        l_w = max(30.0, h_ft)

        # RMS turbulence velocity (ft/s): light ~2.5 fps (intensity=0.25), moderate ~6 fps (0.6)
        sigma_h = 10.0 * max(0.0, min(1.0, intensity))
        agl_scale = max(0.0, min(1.0, (alt_agl_ft - 12.0) / 70.0))
        sigma_w = 0.7 * sigma_h * agl_scale

        tau_u = max(0.35, l_u / v_fps)
        tau_w = max(0.25, l_w / v_fps)
        a_u = math.exp(-dt / tau_u)
        a_w = math.exp(-dt / tau_w)
        noise_u = sigma_h * math.sqrt(max(0.0, 1.0 - a_u * a_u))
        noise_w = sigma_w * math.sqrt(max(0.0, 1.0 - a_w * a_w))

        z = self._rng.standard_normal(3)
        self._u = a_u * self._u + noise_u * float(z[0])
        self._v = a_u * self._v + noise_u * float(z[1])
        self._w = a_w * self._w + noise_w * float(z[2])
        return self._u, self._v, self._w


@dataclass(slots=True)
class WeatherCell:
    """3D spatial atmospheric weather cell with lapse profiles, cloud deck, winds aloft & turbulence."""

    name: str
    center_lat_deg: float
    center_lon_deg: float
    radius_nm: float = 15.0
    wind: WindModel = field(default_factory=WindModel.calm)
    wind_aloft_from_deg: float | None = None
    wind_aloft_speed_kt: float | None = None
    wind_aloft_ref_ft: float = 6000.0
    turbulence_intensity: float = 0.0
    oat_sl_c: float = 15.0
    dewpoint_sl_c: float = 8.0
    altimeter_inhg: float = 29.92
    cloud_base_msl_ft: float = 12000.0
    cloud_top_msl_ft: float = 15000.0
    visibility_sm: float = 10.0
    precipitation: bool = False
    downdraft_fpm: float = 0.0

    def weight_at(self, lat_deg: float, lon_deg: float) -> float:
        """Smooth radial influence weight in [0, 1] at `(lat_deg, lon_deg)`."""
        r_m = max(500.0, self.radius_nm * M_PER_NM)
        d_m = distance_m(lat_deg, lon_deg, self.center_lat_deg, self.center_lon_deg)
        if d_m >= r_m:
            return 0.0
        # Smooth cosine bell: 1.0 inside core (0..0.4 R), smooth taper to 0 at R
        frac = d_m / r_m
        if frac <= 0.40:
            return 1.0
        t = (frac - 0.40) / 0.60
        return 0.5 * (1.0 + math.cos(math.pi * t))

    def wind_ne_down_fps(
        self,
        sim_time_s: float,
        alt_msl_ft: float,
        alt_agl_ft: float,
    ) -> tuple[float, float, float]:
        """Surface wind blended with optional winds aloft."""
        vn, ve, vd = self.wind.sample_ne_down_fps(sim_time_s, alt_agl_ft)
        if self.wind_aloft_from_deg is not None and self.wind_aloft_speed_kt is not None:
            aloft_frac = max(0.0, min(1.0, max(0.0, alt_agl_ft) / max(500.0, self.wind_aloft_ref_ft)))
            vn_a, ve_a = wind_from_to_ne_fps(self.wind_aloft_from_deg, self.wind_aloft_speed_kt)
            vn = (1.0 - aloft_frac) * vn + aloft_frac * vn_a
            ve = (1.0 - aloft_frac) * ve + aloft_frac * ve_a
        if abs(self.downdraft_fpm) > 1e-6:
            dd_scale = max(0.0, min(1.0, (alt_agl_ft - 35.0) / 65.0))
            vd += (self.downdraft_fpm / 60.0) * dd_scale
        return vn, ve, vd


class WorldModel:
    """Multi-airport NorCal environment, SRTM terrain, 3D spatial weather & navaid provider."""

    def __init__(
        self,
        airport: Airport | None = None,
        wind: WindModel | None = None,
        oat_c: float = 15.0,
        dewpoint_c: float = 8.0,
        relative_humidity: float = 0.55,
        altimeter_inhg: float = 29.92,
        visibility_sm: float = 10.0,
        ceiling_agl_ft: float = 12000.0,
        visible_moisture: bool = False,
        airports: dict[str, Airport] | None = None,
        terrain: TerrainGrid | None = None,
        obstacles: ObstacleCatalog | None = None,
        weather_cells: list[WeatherCell] | None = None,
        vors: tuple[VorBeacon, ...] = NORCAL_VORS,
        airspace: AirspaceCatalog | None = None,
        procedures: ProcedureCatalog | None = None,
        tracon: TraconSectorCatalog | None = None,
        turbulence_intensity: float = 0.0,
        surface_wet: bool = False,
        seed: int = 42,
    ) -> None:
        self.airport = airport or build_kpao_airport()
        self.airports: dict[str, Airport] = dict(airports) if airports is not None else {self.airport.icao: self.airport}
        self.airports.setdefault(self.airport.icao, self.airport)
        self.terrain = terrain
        if obstacles is not None:
            self.obstacles = obstacles
        elif terrain is not None and terrain.obstacle_catalog is not None:
            self.obstacles = terrain.obstacle_catalog
        elif terrain is not None:
            self.obstacles = build_norcal_obstacles(self.airports, terrain)
        else:
            self.obstacles = ObstacleCatalog()
        if self.terrain is not None and len(self.obstacles) > 0:
            self.terrain.set_obstacle_catalog(self.obstacles)
        self.wind = wind or WindModel.calm()
        self.weather_cells: list[WeatherCell] = list(weather_cells) if weather_cells else []
        self.vors = tuple(vors)
        self.airspace: AirspaceCatalog = (
            airspace if airspace is not None else build_norcal_airspace(self.airports)
        )
        self.procedures: ProcedureCatalog = (
            procedures
            if procedures is not None
            else build_norcal_procedures(self.airports, self.vors, self.terrain, self.obstacles)
        )
        self.tracon: TraconSectorCatalog = (
            tracon if tracon is not None else build_norcal_tracon_catalog()
        )
        self.turbulence_intensity = turbulence_intensity
        self.surface_wet = bool(surface_wet)
        self._dryden = DrydenTurbulence(seed=seed + 777)

        self.oat_c = oat_c
        self.dewpoint_c = dewpoint_c
        self.relative_humidity = relative_humidity
        self.altimeter_inhg = altimeter_inhg
        self.visibility_sm = visibility_sm
        self.ceiling_agl_ft = ceiling_agl_ft
        self.visible_moisture = visible_moisture

        # Sea-level reference OAT corresponding to `oat_c` at `self.airport.elevation_ft`
        self._base_isa_delta_t_c = oat_c - (15.0 - 0.0019812 * self.airport.elevation_ft)
        self._base_oat_sl_c = 15.0 + self._base_isa_delta_t_c
        self._base_dew_sl_c = dewpoint_c + 0.0005 * self.airport.elevation_ft

        # Collect all published ILS & VOR beacons in O(1) 25 kHz frequency buckets
        self._ils_list: list[IlsApproach] = []
        self._ils_by_chan: dict[int, list[IlsApproach]] = {}
        self._vor_by_chan: dict[int, list[VorBeacon]] = {}
        self._airport_coords: list[tuple[Airport, float, float]] = []
        for vor in self.vors:
            ch = int(round(vor.freq_mhz * 40.0))
            for dc in (-1, 0, 1):
                self._vor_by_chan.setdefault(ch + dc, []).append(vor)
        self._rebuild_ils_index()

        gust_peak = (self.wind.speed_kt + self.wind.gust_kt) if self.wind.gust_kt > 0.5 else 0.0
        self._cached_metar = FisbMetar(
            station_icao=self.airport.icao,
            wind_dir_deg=self.wind.wind_from_true_deg,
            wind_speed_kt=self.wind.speed_kt,
            wind_gust_kt=gust_peak,
            visibility_sm=self.visibility_sm,
            ceiling_agl_ft=self.ceiling_agl_ft,
            oat_c=self.oat_c,
            dewpoint_c=self.dewpoint_c,
            altimeter_inhg=self.altimeter_inhg,
        )
        self._env_buf = EnvironmentState(
            oat_c=self.oat_c,
            dewpoint_c=self.dewpoint_c,
            relative_humidity=self.relative_humidity,
            static_pressure_inhg=self.altimeter_inhg,
            field_elevation_ft=self.airport.elevation_ft,
            mag_variation_deg=self.airport.mag_variation_deg,
            visible_moisture=self.visible_moisture,
            visibility_sm=self.visibility_sm,
            ceiling_agl_ft=self.ceiling_agl_ft,
            surface_type=next(iter(self.airport.runways.values())).surface.upper() if self.airport.runways else "ASPHALT",
            surface_wet=self.surface_wet,
        )

    def _rebuild_ils_index(self) -> None:
        self._ils_list = []
        self._ils_by_chan = {}
        self._airport_coords = [
            (ap, ap.ref_lat_deg, ap.ref_lon_deg) for ap in self.airports.values()
        ]
        for ap in self.airports.values():
            for rwy in ap.runways.values():
                for ils in (rwy.end_a.ils, rwy.end_b.ils):
                    if ils is not None:
                        self._ils_list.append(ils)
                        ch = int(round(ils.freq_mhz * 40.0))
                        for dc in (-1, 0, 1):
                            self._ils_by_chan.setdefault(ch + dc, []).append(ils)

    def add_airport(self, airport: Airport) -> None:
        self.airports[airport.icao] = airport
        self._rebuild_ils_index()

    def add_weather_cell(self, cell: WeatherCell) -> None:
        self.weather_cells.append(cell)

    def terrain_elevation_ft(self, lat_deg: float, lon_deg: float) -> float:
        """Return terrain ground elevation (ft MSL) at `(lat_deg, lon_deg)`."""
        if self.terrain is None:
            return self.airport.elevation_ft
        return self.terrain.elevation_ft(lat_deg, lon_deg)

    def nearest_airport(self, lat_deg: float, lon_deg: float) -> Airport:
        """Return the registered `Airport` closest to `(lat_deg, lon_deg)`."""
        if len(self._airport_coords) == 1:
            return self._airport_coords[0][0]
        cos_lat = math.cos(lat_deg * (math.pi / 180.0))
        best_ap = self.airport
        best_d2 = float("inf")
        for ap, alat, alon in self._airport_coords:
            dlat = lat_deg - alat
            dlon = (lon_deg - alon) * cos_lat
            d2 = dlat * dlat + dlon * dlon
            if d2 < best_d2:
                best_d2 = d2
                best_ap = ap
        return best_ap

    def surface_type_at(self, lat_deg: float, lon_deg: float) -> str:
        """Resolve ground surface type (`ASPHALT`, `CONCRETE`, `TURF`, `GRAVEL`, etc.) at `(lat, lon)`."""
        ap = self.nearest_airport(lat_deg, lon_deg)
        if distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg) <= 5000.0:
            return ap.surface_at(lat_deg, lon_deg)
        if self.terrain is not None and self.terrain.emergency_fields:
            for ef in self.terrain.emergency_fields:
                if distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg) <= max(900.0, ef.length_ft * M_PER_FT):
                    return ef.surface.upper()
        return "TURF"

    def sample_env(
        self,
        sim_time_s: float = 0.0,
        alt_agl_ft: float = 0.0,
        lat_deg: float | None = None,
        lon_deg: float | None = None,
        alt_msl_ft: float | None = None,
        tas_kt: float = 0.0,
    ) -> EnvironmentState:
        """Compute instantaneous 3D `EnvironmentState` at `(sim_time_s, lat, lon, alt)`."""
        # Fast path for Phase 2 single-airport calm/wind worlds without spatial cells, terrain, or Dryden
        if (
            self.terrain is None
            and not self.weather_cells
            and self.turbulence_intensity <= 1e-4
        ):
            vn_fps, ve_fps, vd_fps = self.wind.sample_ne_down_fps(sim_time_s, alt_agl_ft)
            env = self._env_buf
            env.wind_north_fps = vn_fps
            env.wind_east_fps = ve_fps
            env.wind_down_fps = vd_fps
            env.orographic_vertical_fpm = 0.0
            env.surface_wet = self.surface_wet
            if alt_agl_ft <= 35.0 and lat_deg is not None and lon_deg is not None:
                env.surface_type = self.airport.surface_at(lat_deg, lon_deg)
            return env

        lat = self.airport.ref_lat_deg if lat_deg is None else lat_deg
        lon = self.airport.ref_lon_deg if lon_deg is None else lon_deg
        terr_ft = self.terrain_elevation_ft(lat, lon)
        h_msl = (terr_ft + alt_agl_ft) if alt_msl_ft is None else alt_msl_ft
        h_agl = max(0.0, h_msl - terr_ft)

        # Base atmospheric values (with standard ISA temperature lapse from sea level)
        base_vn, base_ve, base_vd = self.wind.sample_ne_down_fps(sim_time_s, h_agl)
        base_oat_sl = self._base_oat_sl_c
        base_dew_sl = self._base_dew_sl_c
        base_baro = self.altimeter_inhg
        base_vis = self.visibility_sm
        base_cloud_base_msl = terr_ft + self.ceiling_agl_ft
        base_cloud_top_msl = base_cloud_base_msl + 3000.0
        base_turb = self.turbulence_intensity
        base_precip = False

        # Blend active 3D WeatherCells smoothly by spatial weight
        if self.weather_cells:
            w_sum = 0.0
            c_vn = c_ve = c_vd = 0.0
            c_oat_sl = c_dew_sl = c_baro = c_vis = c_cbase = c_ctop = c_turb = 0.0
            c_precip = False
            for cell in self.weather_cells:
                w = cell.weight_at(lat, lon)
                if w <= 1e-4:
                    continue
                vn_i, ve_i, vd_i = cell.wind_ne_down_fps(sim_time_s, h_msl, h_agl)
                w_sum += w
                c_vn += w * vn_i
                c_ve += w * ve_i
                c_vd += w * vd_i
                c_oat_sl += w * cell.oat_sl_c
                c_dew_sl += w * cell.dewpoint_sl_c
                c_baro += w * cell.altimeter_inhg
                c_vis += w * cell.visibility_sm
                c_cbase += w * cell.cloud_base_msl_ft
                c_ctop += w * cell.cloud_top_msl_ft
                c_turb += w * cell.turbulence_intensity
                if cell.precipitation and w > 0.35:
                    c_precip = True

            if w_sum > 0.0:
                blend = min(1.0, w_sum)
                inv = 1.0 / w_sum
                base_vn = (1.0 - blend) * base_vn + blend * (c_vn * inv)
                base_ve = (1.0 - blend) * base_ve + blend * (c_ve * inv)
                base_vd = (1.0 - blend) * base_vd + blend * (c_vd * inv)
                base_oat_sl = (1.0 - blend) * base_oat_sl + blend * (c_oat_sl * inv)
                base_dew_sl = (1.0 - blend) * base_dew_sl + blend * (c_dew_sl * inv)
                base_baro = (1.0 - blend) * base_baro + blend * (c_baro * inv)
                base_vis = (1.0 - blend) * base_vis + blend * (c_vis * inv)
                base_cloud_base_msl = (1.0 - blend) * base_cloud_base_msl + blend * (c_cbase * inv)
                base_cloud_top_msl = (1.0 - blend) * base_cloud_top_msl + blend * (c_ctop * inv)
                base_turb = (1.0 - blend) * base_turb + blend * (c_turb * inv)
                base_precip = c_precip

        # Phase 10: Continuous DEM-Gradient Orographic Ridge Lift, Lee-Wave Downdrafts & Rotor Turbulence
        orographic_vertical_fpm = 0.0
        if self.terrain is not None:
            v_h_fps = math.hypot(base_ve, base_vn)
            if v_h_fps > 14.0 * KT_TO_FPS and h_agl > 25.0:
                dz_de, dz_dn = self.terrain.gradient_en(lat, lon, span_m=1000.0)
                grad_mag = math.hypot(dz_de, dz_dn)
                if grad_mag >= 0.02:
                    # Kinematic upslope velocity w0 = V_h . grad(h) (ft/s, + updraft, - lee downdraft)
                    w0_fps = base_ve * dz_de + base_vn * dz_dn
                    agl_taper = max(0.0, min(1.0, (h_agl - 25.0) / 140.0))
                    decay = math.exp(-h_agl / 2600.0)
                    v_h_kt = v_h_fps / KT_TO_FPS
                    lee_amp = 1.0
                    if w0_fps < 0.0 and v_h_kt >= 15.0 and grad_mag >= 0.05:
                        lee_amp = 1.35
                        if h_agl < 2500.0:
                            rotor_h = 1.0 - (h_agl / 2500.0)
                            spd_f = min(1.0, max(0.0, (v_h_kt - 12.0) / 18.0))
                            slope_f = min(1.0, grad_mag / 0.14)
                            base_turb = min(1.0, base_turb + 0.45 * spd_f * slope_f * rotor_h * agl_taper)
                    w_oro_fps = max(-28.0, min(22.0, w0_fps * lee_amp * agl_taper * decay))
                    # Smooth onset above 14 kt cross-slope flow (real ridge lift / mountain waves)
                    wind_ramp = max(0.0, min(1.0, (v_h_kt - 14.0) / 4.0))
                    w_oro_fps *= wind_ramp
                    orographic_vertical_fpm = w_oro_fps * 60.0
                    # wind_down_fps is positive DOWN, so positive updraft subtracts from base_vd
                    base_vd -= w_oro_fps

        # Add continuous Dryden turbulence when intensity > 0
        if base_turb > 1e-4:
            dn, de, dd = self._dryden.sample(sim_time_s, base_turb, tas_kt, h_agl)
            base_vn += dn
            base_ve += de
            base_vd += dd

        # Altitude temperature & dewpoint lapse (-1.9812 C / 1000 ft OAT, -0.5 C / 1000 ft dewpoint)
        oat_alt_c = base_oat_sl - 0.0019812 * max(0.0, h_msl)
        dew_alt_c = min(oat_alt_c, base_dew_sl - 0.0005 * max(0.0, h_msl))
        # Relative humidity from Magnus approximation
        rh = math.exp((17.625 * dew_alt_c) / (243.04 + dew_alt_c) - (17.625 * oat_alt_c) / (243.04 + oat_alt_c))
        rh = max(0.10, min(1.0, rh))

        in_cloud = (base_cloud_base_msl <= h_msl <= base_cloud_top_msl)
        vis_moisture = self.visible_moisture or in_cloud or base_precip or (base_vis < 1.0)
        ceil_agl = max(0.0, base_cloud_base_msl - terr_ft)
        surface_wet = bool(self.surface_wet or base_precip)
        surface_type = self.surface_type_at(lat, lon) if h_agl <= 35.0 else "ASPHALT"

        return EnvironmentState(
            oat_c=oat_alt_c,
            dewpoint_c=dew_alt_c,
            relative_humidity=rh,
            static_pressure_inhg=base_baro,
            field_elevation_ft=terr_ft,
            mag_variation_deg=self.airport.mag_variation_deg,
            wind_north_fps=base_vn,
            wind_east_fps=base_ve,
            wind_down_fps=base_vd,
            visible_moisture=vis_moisture,
            precipitation=bool(base_precip),
            isa_delta_t_c=base_oat_sl - 15.0,
            visibility_sm=base_vis,
            ceiling_agl_ft=ceil_agl,
            orographic_vertical_fpm=orographic_vertical_fpm,
            surface_type=surface_type,
            surface_wet=surface_wet,
        )

    def metar(
        self,
        icao: str | None = None,
        lat_deg: float | None = None,
        lon_deg: float | None = None,
        sim_time_s: float = 0.0,
    ) -> FisbMetar:
        """Publish ATIS / FIS-B METAR packet for `icao` or nearest station."""
        if icao is None and lat_deg is None and not self.weather_cells and len(self.airports) == 1:
            return self._cached_metar

        if icao is not None and icao.upper() in self.airports:
            ap = self.airports[icao.upper()]
        elif lat_deg is not None and lon_deg is not None:
            ap = self.nearest_airport(lat_deg, lon_deg)
        else:
            ap = self.airport

        if not self.weather_cells:
            oat_ap = self._base_oat_sl_c - 0.0019812 * ap.elevation_ft
            dew_ap = min(oat_ap, self._base_dew_sl_c - 0.0005 * ap.elevation_ft)
            gust_peak = (self.wind.speed_kt + self.wind.gust_kt) if self.wind.gust_kt > 0.5 else 0.0
            qnh = self._station_qnh_inhg(self.altimeter_inhg, ap.elevation_ft, self._base_oat_sl_c)
            return FisbMetar(
                station_icao=ap.icao,
                wind_dir_deg=self.wind.wind_from_true_deg,
                wind_speed_kt=self.wind.speed_kt,
                wind_gust_kt=gust_peak,
                visibility_sm=self.visibility_sm,
                ceiling_agl_ft=self.ceiling_agl_ft,
                oat_c=oat_ap,
                dewpoint_c=dew_ap,
                altimeter_inhg=qnh,
            )

        # Sample spatial weather at airport surface
        w_sum = 0.0
        vn = ve = 0.0
        gust_kt = 0.0
        oat_sl = dew_sl = baro = vis = cbase = 0.0
        for cell in self.weather_cells:
            w = cell.weight_at(ap.ref_lat_deg, ap.ref_lon_deg)
            if w <= 1e-4:
                continue
            w_sum += w
            c_vn, c_ve = wind_from_to_ne_fps(cell.wind.wind_from_true_deg, cell.wind.speed_kt)
            vn += w * c_vn
            ve += w * c_ve
            gust_kt += w * cell.wind.gust_kt
            oat_sl += w * cell.oat_sl_c
            dew_sl += w * cell.dewpoint_sl_c
            baro += w * cell.altimeter_inhg
            vis += w * cell.visibility_sm
            cbase += w * cell.cloud_base_msl_ft

        b_vn, b_ve = wind_from_to_ne_fps(self.wind.wind_from_true_deg, self.wind.speed_kt)
        if w_sum > 0.0:
            blend = min(1.0, w_sum)
            inv = 1.0 / w_sum
            vn = (1.0 - blend) * b_vn + blend * (vn * inv)
            ve = (1.0 - blend) * b_ve + blend * (ve * inv)
            g_eff = (1.0 - blend) * self.wind.gust_kt + blend * (gust_kt * inv)
            oat_sl_eff = (1.0 - blend) * self._base_oat_sl_c + blend * (oat_sl * inv)
            dew_sl_eff = (1.0 - blend) * self._base_dew_sl_c + blend * (dew_sl * inv)
            baro_eff = (1.0 - blend) * self.altimeter_inhg + blend * (baro * inv)
            vis_eff = (1.0 - blend) * self.visibility_sm + blend * (vis * inv)
            ceil_eff = max(0.0, ((1.0 - blend) * (ap.elevation_ft + self.ceiling_agl_ft) + blend * (cbase * inv)) - ap.elevation_ft)
        else:
            vn, ve = b_vn, b_ve
            g_eff = self.wind.gust_kt
            oat_sl_eff = self._base_oat_sl_c
            dew_sl_eff = self._base_dew_sl_c
            baro_eff = self.altimeter_inhg
            vis_eff = self.visibility_sm
            ceil_eff = self.ceiling_agl_ft

        w_dir, w_spd = wind_ne_fps_to_from_kt(vn, ve)
        oat_ap = oat_sl_eff - 0.0019812 * ap.elevation_ft
        dew_ap = min(oat_ap, dew_sl_eff - 0.0005 * ap.elevation_ft)
        qnh = self._station_qnh_inhg(baro_eff, ap.elevation_ft, oat_sl_eff)
        return FisbMetar(
            station_icao=ap.icao,
            wind_dir_deg=w_dir,
            wind_speed_kt=w_spd,
            wind_gust_kt=(w_spd + g_eff) if g_eff > 0.5 else 0.0,
            visibility_sm=vis_eff,
            ceiling_agl_ft=ceil_eff,
            oat_c=oat_ap,
            dewpoint_c=dew_ap,
            altimeter_inhg=qnh,
        )

    @staticmethod
    def _station_qnh_inhg(p_sl_inhg: float, elev_ft: float, oat_sl_c: float) -> float:
        """Compute FAA station QNH altimeter setting so an ISA altimeter reads `elev_ft` on the ground."""
        if elev_ft <= 50.0 or abs(oat_sl_c - 15.0) < 0.25:
            return p_sl_inhg
        # Physical station pressure in an ISA + delta_T troposphere
        t0_k = max(220.0, oat_sl_c + 273.15)
        lapse_k_per_ft = 0.0019812
        p_station_inhg = p_sl_inhg * ((1.0 - lapse_k_per_ft * elev_ft / t0_k) ** 5.25588)
        # Invert ISA altimeter formula: (P_qnh/29.92126)^a - (P_sta/29.92126)^a = elev_ft / 145366.45
        a = 0.190284
        lhs = (p_station_inhg / 29.92126) ** a + (elev_ft / 145366.45)
        qnh = 29.92126 * (max(0.1, lhs) ** (1.0 / a))
        return max(28.00, min(31.00, qnh))

    def compute_runway_in_sight(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        heading_true_deg: float,
        env: EnvironmentState,
        weight_on_wheels: bool = False,
    ) -> bool:
        """Compute physical pilot out-the-window visual runway acquisition cue (Zero-Cheat).

        Returns True when below cloud ceiling and within slant visibility (<= 5.5 nm) in the
        forward hemisphere of a registered airport runway threshold.
        """
        if weight_on_wheels:
            return env.visibility_sm >= 0.2
        max_vis_m = min(5.5 * M_PER_NM, max(0.0, env.visibility_sm) * 1609.34)
        if max_vis_m < 80.0:
            return False

        # Find nearest airport within 6.5 nm using precomputed coordinates & single WGS84 scale
        if len(self._airport_coords) != len(self.airports):
            self._rebuild_ils_index()
        m_lat, m_lon = wgs84_deg_to_m_scales(lat_deg)
        nearest_ap: Airport | None = None
        best_ap_d2 = (6.5 * M_PER_NM) ** 2
        for ap, alat, alon in self._airport_coords:
            n_m = (alat - lat_deg) * m_lat
            e_m = (alon - lon_deg) * m_lon
            d2 = e_m * e_m + n_m * n_m
            if d2 < best_ap_d2:
                best_ap_d2 = d2
                nearest_ap = ap
        if nearest_ap is None:
            return False

        # Check cloud ceiling over the airport threshold
        agl_ap_ft = max(0.0, alt_msl_ft - nearest_ap.elevation_ft)
        if env.ceiling_agl_ft < 8500.0 and agl_ap_ft >= max(0.0, env.ceiling_agl_ft - 12.0):
            return False
        if env.visible_moisture and env.visibility_sm < 1.0:
            return False

        max_vis_d2 = max_vis_m * max_vis_m
        rad_to_deg = 180.0 / math.pi
        for rwy in nearest_ap.runways.values():
            for thr in (rwy.end_a, rwy.end_b):
                n_m = (thr.lat_deg - lat_deg) * m_lat
                e_m = (thr.lon_deg - lon_deg) * m_lon
                d_horiz_d2 = e_m * e_m + n_m * n_m
                if d_horiz_d2 > max_vis_d2:
                    continue
                dh_m = (alt_msl_ft - thr.elevation_ft) * M_PER_FT
                if dh_m < 0.0:
                    dh_m = 0.0
                if d_horiz_d2 + dh_m * dh_m > max_vis_d2:
                    continue
                if d_horiz_d2 < 14400.0:
                    return True
                brg = (math.atan2(e_m, n_m) * rad_to_deg) % 360.0
                if abs(heading_diff_deg(brg, heading_true_deg)) <= 85.0:
                    return True
        return False

    def sample_nav_aids(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        nav_freq_mhz: float,
        obs_deg: float = 0.0,
    ) -> tuple[IlsReading, VorReading]:
        """Compute physical ILS and VOR/DME receiver outputs for tuned `nav_freq_mhz`."""
        ch = int(round(nav_freq_mhz * 40.0))

        best_ils = INVALID_ILS_READING
        ils_cands = self._ils_by_chan.get(ch)
        if ils_cands:
            best_ils_dist = float("inf")
            for ils in ils_cands:
                if abs(nav_freq_mhz - ils.freq_mhz) <= 0.025:
                    rd = compute_ils_reading(ils, lat_deg, lon_deg, alt_msl_ft)
                    if rd.valid and rd.distance_nm < best_ils_dist:
                        best_ils = rd
                        best_ils_dist = rd.distance_nm

        best_vor = INVALID_VOR_READING
        vor_cands = self._vor_by_chan.get(ch)
        if vor_cands:
            if len(vor_cands) == 1:
                vor = vor_cands[0]
                if abs(nav_freq_mhz - vor.freq_mhz) <= 0.025:
                    best_vor = compute_vor_reading(vor, lat_deg, lon_deg, alt_msl_ft, obs_deg=obs_deg)
            else:
                best_vor_dist_m = float("inf")
                for vor in vor_cands:
                    if abs(nav_freq_mhz - vor.freq_mhz) <= 0.025:
                        rd = compute_vor_reading(vor, lat_deg, lon_deg, alt_msl_ft, obs_deg=obs_deg)
                        if rd.valid:
                            d_m = distance_m(vor.lat_deg, vor.lon_deg, lat_deg, lon_deg)
                            if d_m < best_vor_dist_m:
                                best_vor = rd
                                best_vor_dist_m = d_m

        return best_ils, best_vor

    @classmethod
    def norcal(
        cls,
        primary_icao: str = "KPAO",
        wind: WindModel | None = None,
        weather_cells: list[WeatherCell] | None = None,
        oat_c: float = 15.0,
        dewpoint_c: float = 8.0,
        altimeter_inhg: float = 29.92,
        turbulence_intensity: float = 0.0,
        surface_wet: bool = False,
        seed: int = 42,
    ) -> WorldModel:
        """Construct the full 25-airport NorCal world with real SRTM DEM, 3D obstacles & VOR/ILS beacons."""
        airports = load_norcal_airports()
        primary = airports[primary_icao.upper()]
        terrain = load_norcal_terrain()
        obstacles = build_norcal_obstacles(airports, terrain)
        terrain.set_obstacle_catalog(obstacles)
        return cls(
            airport=primary,
            airports=airports,
            terrain=terrain,
            obstacles=obstacles,
            wind=wind or WindModel.calm(),
            weather_cells=weather_cells,
            oat_c=oat_c,
            dewpoint_c=dewpoint_c,
            altimeter_inhg=altimeter_inhg,
            turbulence_intensity=turbulence_intensity,
            surface_wet=surface_wet,
            seed=seed,
        )


def wind_kt_to_ne_fps(wind_from_true_deg: float, speed_kt: float) -> tuple[float, float]:
    """Convenience re-export for test setup."""
    return wind_from_to_ne_fps(wind_from_true_deg, speed_kt)
