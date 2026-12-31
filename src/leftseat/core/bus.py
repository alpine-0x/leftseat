"""Strict hardware boundary contracts between Simulation Core and Autonomy Stack.

Zero-Cheat Architectural Invariant:
- Everything flowing from `sim/` into `pilot/` MUST cross `AvionicsSensorBus`.
- Everything flowing from `pilot/` into `sim/` MUST cross `CockpitActuatorBus`.
- Neither bus carries ground-truth physics internals (no hidden ice mass,
  fouling level, true airspeed, true attitude, or fault flags).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

from leftseat.core.radio import RadioMessage


class FuelSelector(str, Enum):
    OFF = "OFF"
    LEFT = "LEFT"
    RIGHT = "RIGHT"
    BOTH = "BOTH"


class MagnetoPosition(str, Enum):
    OFF = "OFF"
    RIGHT = "RIGHT"
    LEFT = "LEFT"
    BOTH = "BOTH"
    START = "START"


@dataclass(frozen=True, slots=True)
class AdsbTarget:
    """Traffic target received via ADS-B In."""

    icao_hex: str
    callsign: str
    lat_deg: float
    lon_deg: float
    alt_msl_ft: float
    groundspeed_kt: float
    track_deg: float
    vertical_rate_fpm: float
    on_ground: bool = False


@dataclass(frozen=True, slots=True)
class FisbMetar:
    """Weather packet received via FIS-B / ATIS."""

    station_icao: str
    wind_dir_deg: float
    wind_speed_kt: float
    wind_gust_kt: float
    visibility_sm: float
    ceiling_agl_ft: float
    oat_c: float
    dewpoint_c: float
    altimeter_inhg: float


@dataclass(slots=True)
class CockpitActuatorBus:
    """Physical pilot control inputs (yoke, pedals, levers, switches, knobs)."""

    # Primary flight controls (-1.0 .. +1.0)
    aileron: float = 0.0        # +1 right roll
    elevator: float = 0.0       # +1 pull back / nose up
    rudder: float = 0.0         # +1 right yaw / nosewheel right
    elevator_trim: float = 0.0  # +1 nose up trim

    # Brakes & flaps
    left_brake: float = 0.0     # 0.0 .. 1.0
    right_brake: float = 0.0    # 0.0 .. 1.0
    parking_brake: bool = True
    flaps_detent_deg: int = 0   # 0, 10, 20, 30

    # Engine & fuel controls
    throttle: float = 0.0       # 0.0 idle .. 1.0 full open
    mixture: float = 0.0        # 0.0 ICO .. 1.0 full rich
    carb_heat: bool = False
    primer_stroke_count: int = 0  # Monotonic stroke counter; each +1 injects 1 stroke
    primer_locked: bool = True
    fuel_selector: FuelSelector = FuelSelector.BOTH
    magneto_switch: MagnetoPosition = MagnetoPosition.OFF

    # Electrical & lighting switches
    master_bat: bool = False
    master_alt: bool = False
    avionics_master: bool = False
    pitot_heat: bool = False
    beacon_light: bool = False
    nav_lights: bool = False
    strobe_lights: bool = False
    taxi_light: bool = False
    landing_light: bool = False

    # Instrument knobs & radio/nav stack
    kollsman_inhg: float = 29.92
    dg_sync_heading_deg: float | None = None
    com_freq_mhz: float = 118.60
    nav_freq_mhz: float = 114.10
    obs_deg: float = 0.0
    squawk_code: int = 1200
    radio_tx: RadioMessage | None = None

    def clamp_inplace(self) -> None:
        """Enforce physical travel stops on all analog actuators."""
        v = self.aileron
        self.aileron = -1.0 if v < -1.0 else (1.0 if v > 1.0 else float(v))
        v = self.elevator
        self.elevator = -1.0 if v < -1.0 else (1.0 if v > 1.0 else float(v))
        v = self.rudder
        self.rudder = -1.0 if v < -1.0 else (1.0 if v > 1.0 else float(v))
        v = self.elevator_trim
        self.elevator_trim = -1.0 if v < -1.0 else (1.0 if v > 1.0 else float(v))
        v = self.left_brake
        self.left_brake = 0.0 if v < 0.0 else (1.0 if v > 1.0 else float(v))
        v = self.right_brake
        self.right_brake = 0.0 if v < 0.0 else (1.0 if v > 1.0 else float(v))
        v = self.throttle
        self.throttle = 0.0 if v < 0.0 else (1.0 if v > 1.0 else float(v))
        v = self.mixture
        self.mixture = 0.0 if v < 0.0 else (1.0 if v > 1.0 else float(v))
        v = self.kollsman_inhg
        self.kollsman_inhg = 28.00 if v < 28.00 else (31.00 if v > 31.00 else float(v))
        v = self.com_freq_mhz
        self.com_freq_mhz = 118.00 if v < 118.00 else (136.975 if v > 136.975 else float(v))
        v = self.nav_freq_mhz
        self.nav_freq_mhz = 108.00 if v < 108.00 else (117.95 if v > 117.95 else float(v))
        self.obs_deg = float(self.obs_deg) % 360.0
        sq = int(self.squawk_code)
        if sq < 0 or sq > 7777:
            sq = 1200
        else:
            # Ensure each Mode A/C decimal digit is in octal range 0..7
            d0 = min(7, sq % 10)
            d1 = min(7, (sq // 10) % 10)
            d2 = min(7, (sq // 100) % 10)
            d3 = min(7, (sq // 1000) % 10)
            sq = d3 * 1000 + d2 * 100 + d1 * 10 + d0
        self.squawk_code = sq
        f = self.flaps_detent_deg
        if f != 0 and f != 10 and f != 20 and f != 30:
            # Snap to nearest mechanical flap detent
            self.flaps_detent_deg = min((0, 10, 20, 30), key=lambda d: abs(d - f))

    @classmethod
    def cold_and_dark(cls) -> CockpitActuatorBus:
        """Standard parked, secured C172P cockpit configuration."""
        return cls(
            parking_brake=True,
            flaps_detent_deg=0,
            throttle=0.0,
            mixture=0.0,
            carb_heat=False,
            primer_stroke_count=0,
            primer_locked=True,
            fuel_selector=FuelSelector.BOTH,
            magneto_switch=MagnetoPosition.OFF,
            master_bat=False,
            master_alt=False,
            avionics_master=False,
            pitot_heat=False,
            beacon_light=False,
            nav_lights=False,
            strobe_lights=False,
            taxi_light=False,
            landing_light=False,
            squawk_code=1200,
        )


@dataclass(slots=True)
class AvionicsSensorBus:
    """Realistic, noisy, failable cockpit instrument & avionics telemetry."""

    sim_time_s: float = 0.0

    # Pitot-Static instruments
    ias_kt: float = 0.0
    altimeter_ft: float = 0.0
    vsi_fpm: float = 0.0

    # Vacuum-driven gyros
    attitude_pitch_deg: float = 0.0
    attitude_roll_deg: float = 0.0
    dg_heading_deg: float = 0.0
    vacuum_inhg: float = 0.0

    # Electric Turn Coordinator (28V DC)
    turn_rate_dps: float = 0.0
    slip_ball_norm: float = 0.0  # -1 ball left .. +1 ball right
    turn_coord_powered: bool = False

    # Magnetic compass
    mag_compass_deg: float = 0.0

    # Engine & fuel gauges
    tach_rpm: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    fuel_left_gal: float = 0.0
    fuel_right_gal: float = 0.0
    fuel_flow_gph: float = 0.0
    engine_roughness_g: float = 0.0  # Observable cockpit vibration (0..1)
    engine_audible_firing: bool = False

    # Electrical gauges & annunciators
    bus_voltage_v: float = 0.0
    ammeter_a: float = 0.0  # + charging, - discharging
    low_volts_annunciator: bool = False
    flaps_position_deg: float = 0.0

    # Cockpit OAT probe
    oat_c: float = 15.0

    # Retrofit Avionics Suite (gated by avionics_powered)
    avionics_powered: bool = False
    gps_valid: bool = False
    gps_waas_lpv_valid: bool = True
    gps_lat_deg: float = 0.0
    gps_lon_deg: float = 0.0
    gps_alt_msl_ft: float = 0.0
    gps_groundspeed_kt: float = 0.0
    gps_track_deg: float = 0.0
    radar_alt_valid: bool = False
    radar_alt_agl_ft: float = 0.0
    ils_valid: bool = False
    ils_gs_valid: bool = False
    ils_ident: str = ""
    ils_loc_dots: float = 0.0
    ils_gs_dots: float = 0.0
    vor_valid: bool = False
    vor_ident: str = ""
    vor_radial_deg: float = 0.0
    vor_cdi_dots: float = 0.0
    vor_to_from: str = "OFF"
    dme_nm: float = 0.0
    adsb_targets: tuple[AdsbTarget, ...] = field(default_factory=tuple)
    fisb_metar: FisbMetar | None = None
    radio_rx: tuple[RadioMessage, ...] = field(default_factory=tuple)

    # Physical airframe / pneumatic / visual pilot cues
    weight_on_wheels: bool = True
    stall_warning_horn: bool = False
    runway_in_sight: bool = True
