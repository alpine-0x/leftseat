"""World, airport environment, and deterministic 3D wind/gust model."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from leftseat.core.airport import Airport, build_kpao_airport
from leftseat.core.bus import FisbMetar
from leftseat.core.geo import wind_from_to_ne_fps, wrap_360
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
        # Smooth multi-frequency gust wave in [0, 1] peaking realistically every ~8-15 s
        g_wave = (
            0.55 * math.sin(0.41 * sim_time_s + p[0])
            + 0.30 * math.sin(0.89 * sim_time_s + p[1])
            + 0.15 * math.sin(1.73 * sim_time_s + p[2])
        )
        # Zero-mean gust wave so `speed_kt` is the true mean wind speed and
        # gusts oscillate smoothly across [speed_kt - gust_kt, speed_kt + gust_kt]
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
        # Wind FROM angle relative to runway heading:
        # 0 deg = pure headwind, +90 deg = pure right crosswind, -90 deg = pure left crosswind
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


class WorldModel:
    """Airport + atmospheric + gusty wind provider for the simulation core."""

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
    ) -> None:
        self.airport = airport or build_kpao_airport()
        self.wind = wind or WindModel.calm()
        self.oat_c = oat_c
        self.dewpoint_c = dewpoint_c
        self.relative_humidity = relative_humidity
        self.altimeter_inhg = altimeter_inhg
        self.visibility_sm = visibility_sm
        self.ceiling_agl_ft = ceiling_agl_ft
        self.visible_moisture = visible_moisture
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
        )

    def sample_env(self, sim_time_s: float = 0.0, alt_agl_ft: float = 0.0) -> EnvironmentState:
        """Compute instantaneous `EnvironmentState` at `(sim_time_s, alt_agl_ft)`."""
        vn_fps, ve_fps, vd_fps = self.wind.sample_ne_down_fps(sim_time_s, alt_agl_ft)
        env = self._env_buf
        env.wind_north_fps = vn_fps
        env.wind_east_fps = ve_fps
        env.wind_down_fps = vd_fps
        return env

    def metar(self) -> FisbMetar:
        """Publish ATIS / FIS-B METAR packet (wind direction in degrees true)."""
        return self._cached_metar


def wind_kt_to_ne_fps(wind_from_true_deg: float, speed_kt: float) -> tuple[float, float]:
    """Convenience re-export for test setup."""
    return wind_from_to_ne_fps(wind_from_true_deg, speed_kt)
