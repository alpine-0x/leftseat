"""Zero-cheat instrument physics for a study-level Cessna 172P.

Transforms simulator ground truth + electrical + engine outputs into the realistic,
noisy, failable `AvionicsSensorBus` that is the sole input to `pilot/`.
"""

from __future__ import annotations

import math

import numpy as np

from leftseat.core.bus import (
    AdsbTarget,
    AvionicsSensorBus,
    CockpitActuatorBus,
    FisbMetar,
)
from leftseat.core.radio import RadioMessage
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.engine_o320 import EngineOutput
from leftseat.sim.truth import EnvironmentState, FaultConfig, SimTruthState

PSF_PER_INHG = 70.7262
RHO_SL_SLUG_FT3 = 0.0023769
FPS_TO_KT = 0.5924838
G_FPS2 = 32.17405


def _wrap_360(deg: float) -> float:
    return deg % 360.0


def _wrap_180(deg: float) -> float:
    return ((deg + 180.0) % 360.0) - 180.0


def _isa_pressure_altitude_ft(pressure_inhg: float) -> float:
    p = max(1.0, pressure_inhg)
    return 145366.45 * (1.0 - (p / 29.92126) ** 0.190284)


class InstrumentSuite:
    """Physical instrument & avionics sensor model."""

    DG_PRECESSION_DEG_PER_S = 3.0 / 900.0  # ~3 deg / 15 min
    VSI_TAU_S = 6.0                         # Calibrated capillary leak lag

    def __init__(self, seed: int = 42, noise_scale: float = 1.0) -> None:
        self._rng = np.random.default_rng(seed)
        self._gauss_buf: list[float] = []
        self._gauss_idx = 0
        self.noise_scale = noise_scale

        # Pitot-static internal state
        self.pitot_ice_fraction = 0.0
        self._trapped_pitot_psf: float | None = None
        self._trapped_static_psf: float | None = None
        self._prev_pressure_alt_ft: float | None = None
        self._vsi_fpm = 0.0

        # Vacuum gyro internal state
        self.vacuum_inhg = 0.0
        self.gyro_spin_fraction = 0.0
        self.dg_precession_deg = 0.0
        self._dg_sync_offset_deg = 0.0
        self._ai_tumble_pitch_deg = 0.0
        self._ai_tumble_roll_deg = 0.0
        self._dg_tumble_deg = 0.0

        # Electric turn coordinator internal state
        self._tc_spin_fraction = 0.0
        self._slip_ball = 0.0

        # Magnetic compass internal state
        self._compass_deg: float | None = None

        # 10 Hz WAAS GPS sample-and-hold state
        self._gps_accum_s = 0.0
        self._gps_lat = 0.0
        self._gps_lon = 0.0
        self._gps_alt_ft = 0.0
        self._gps_gs_kt = 0.0
        self._gps_track_deg = 0.0
        self._gps_initialized = False

    def reset(self, seed: int | None = None, initial_heading_mag_deg: float | None = None) -> None:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self._gauss_buf = []
        self._gauss_idx = 0
        self.pitot_ice_fraction = 0.0
        self._trapped_pitot_psf = None
        self._trapped_static_psf = None
        self._prev_pressure_alt_ft = None
        self._vsi_fpm = 0.0
        self.vacuum_inhg = 0.0
        self.gyro_spin_fraction = 0.0
        self.dg_precession_deg = 0.0
        self._dg_sync_offset_deg = 0.0
        self._ai_tumble_pitch_deg = 0.0
        self._ai_tumble_roll_deg = 0.0
        self._dg_tumble_deg = 0.0
        self._tc_spin_fraction = 0.0
        self._slip_ball = 0.0
        self._compass_deg = initial_heading_mag_deg
        self._gps_accum_s = 0.0
        self._gps_initialized = False

    @property
    def physical_slip_ball_norm(self) -> float:
        """Un-noised physical lateral-acceleration slip state (-1..+1) for physics coupling."""
        return self._slip_ball

    def _gauss(self, sigma: float) -> float:
        if self.noise_scale <= 0.0 or sigma <= 0.0:
            return 0.0
        idx = self._gauss_idx
        buf = self._gauss_buf
        if idx >= len(buf):
            buf = self._rng.standard_normal(4096).tolist()
            self._gauss_buf = buf
            idx = 0
        self._gauss_idx = idx + 1
        return buf[idx] * (sigma * self.noise_scale)

    def step(
        self,
        dt: float,
        truth: SimTruthState,
        actuators: CockpitActuatorBus,
        elec: ElectricalOutput,
        engine: EngineOutput,
        env: EnvironmentState,
        faults: FaultConfig,
        adsb_targets: tuple[AdsbTarget, ...] = (),
        fisb_metar: FisbMetar | None = None,
        ils_valid: bool = False,
        ils_gs_valid: bool = False,
        ils_ident: str = "",
        ils_loc_dots: float = 0.0,
        ils_gs_dots: float = 0.0,
        vor_valid: bool = False,
        vor_ident: str = "",
        vor_radial_deg: float = 0.0,
        vor_cdi_dots: float = 0.0,
        vor_to_from: str = "OFF",
        dme_nm: float = 0.0,
        radio_rx: tuple[RadioMessage, ...] = (),
        runway_in_sight: bool = True,
    ) -> AvionicsSensorBus:
        # 1. Pitot-Static system & icing
        if elec.pitot_heat_active:
            # Pitot heater melts ice rapidly (~10 s full clear)
            self.pitot_ice_fraction = max(0.0, self.pitot_ice_fraction - 0.12 * dt)
        elif env.visible_moisture and env.oat_c <= 0.0:
            # Freezing visible moisture accretes pitot ice (~25-40 s to block)
            self.pitot_ice_fraction = min(1.0, self.pitot_ice_fraction + 0.035 * dt)
        elif env.oat_c > 2.0:
            self.pitot_ice_fraction = max(0.0, self.pitot_ice_fraction - 0.015 * env.oat_c * dt)

        pitot_is_blocked = faults.pitot_blocked or (self.pitot_ice_fraction >= 0.85)
        true_static_psf = truth.static_pressure_psf
        true_total_psf = truth.static_pressure_psf + max(0.0, truth.dynamic_pressure_psf)

        if pitot_is_blocked:
            if self._trapped_pitot_psf is None:
                self._trapped_pitot_psf = true_total_psf
            sensed_total_psf = self._trapped_pitot_psf
        else:
            self._trapped_pitot_psf = None
            sensed_total_psf = true_total_psf

        if faults.static_port_blocked:
            if self._trapped_static_psf is None:
                self._trapped_static_psf = true_static_psf
            sensed_static_psf = self._trapped_static_psf
        else:
            self._trapped_static_psf = None
            sensed_static_psf = true_static_psf

        # ASI: IAS from (p_t - p_s)
        qc_psf = max(0.0, sensed_total_psf - sensed_static_psf)
        ias_fps = math.sqrt(2.0 * qc_psf / RHO_SL_SLUG_FT3)
        ias_kt = max(0.0, ias_fps * FPS_TO_KT + self._gauss(0.15 if ias_fps > 5.0 else 0.0))

        # Altimeter: static pressure referenced against pilot Kollsman window
        sensed_static_inhg = sensed_static_psf / PSF_PER_INHG
        pressure_alt_ft = _isa_pressure_altitude_ft(sensed_static_inhg)
        kollsman_offset_ft = _isa_pressure_altitude_ft(actuators.kollsman_inhg)
        altimeter_ft = (pressure_alt_ft - kollsman_offset_ft) + self._gauss(1.5)

        # VSI: 6-second calibrated capillary leak lag filter on sensed pressure altitude
        if self._prev_pressure_alt_ft is None:
            self._prev_pressure_alt_ft = pressure_alt_ft
            raw_vs_fpm = 0.0
        else:
            raw_vs_fpm = ((pressure_alt_ft - self._prev_pressure_alt_ft) / max(dt, 1e-6)) * 60.0
            self._prev_pressure_alt_ft = pressure_alt_ft
        alpha_vsi = dt / (self.VSI_TAU_S + dt)
        self._vsi_fpm += alpha_vsi * (raw_vs_fpm - self._vsi_fpm)
        vsi_fpm = self._vsi_fpm + self._gauss(3.0)

        # 2. Vacuum Pump & Attitude Indicator / Directional Gyro
        if faults.vacuum_pump_failed or engine.rpm < 250.0:
            target_vac = 0.0
        else:
            # Regulated positive-displacement dry vacuum pump:
            # ~3.9-4.2 inHg at idle (550-700 RPM — sustains gyros during flare/rollout),
            # ~4.65 inHg at 1000 RPM, regulated ~5.05 inHg at 1700-2700 RPM.
            if engine.rpm < 550.0:
                target_vac = 3.90 * ((engine.rpm - 250.0) / 300.0)
            elif engine.rpm < 1000.0:
                target_vac = 3.90 + 0.75 * ((engine.rpm - 550.0) / 450.0)
            else:
                target_vac = 4.65 + 0.40 * min(1.0, (engine.rpm - 1000.0) / 1000.0)
        self.vacuum_inhg += ((target_vac - self.vacuum_inhg) / 0.8) * dt

        if self.vacuum_inhg >= 3.5:
            # Spin up gyro rotors (tau ~ 7 s)
            self.gyro_spin_fraction = min(
                1.0, self.gyro_spin_fraction + (1.0 - self.gyro_spin_fraction) * (dt / 7.0) + 0.04 * dt
            )
        else:
            # Coast down on vacuum failure (tau ~ 16 s)
            self.gyro_spin_fraction = max(
                0.0, self.gyro_spin_fraction - (self.gyro_spin_fraction * (dt / 16.0) + 0.015 * dt)
            )

        true_mag_hdg = _wrap_360(truth.heading_true_deg - env.mag_variation_deg)

        # Pilot DG caging / compass sync knob
        if actuators.dg_sync_heading_deg is not None:
            self._dg_sync_offset_deg = _wrap_180(
                actuators.dg_sync_heading_deg - true_mag_hdg
            )
            self.dg_precession_deg = 0.0
            self._dg_tumble_deg = 0.0

        if self.gyro_spin_fraction >= 0.70:
            # Healthy vacuum gyros: settle tumble back to zero, apply gentle DG precession
            self._ai_tumble_pitch_deg *= math.exp(-dt / 1.5)
            self._ai_tumble_roll_deg *= math.exp(-dt / 1.5)
            self._dg_tumble_deg *= math.exp(-dt / 1.5)
            self.dg_precession_deg += self.DG_PRECESSION_DEG_PER_S * dt
            ai_pitch_deg = truth.pitch_deg + self._ai_tumble_pitch_deg + self._gauss(0.08)
            ai_roll_deg = truth.roll_deg + self._ai_tumble_roll_deg + self._gauss(0.08)
            dg_heading_deg = _wrap_360(
                true_mag_hdg + self._dg_sync_offset_deg + self.dg_precession_deg + self._dg_tumble_deg
                + self._gauss(0.1)
            )
        else:
            # Vacuum loss / low gyro spin -> rapid roll/pitch tumble and DG drift!
            instability = (0.70 - self.gyro_spin_fraction) / 0.70
            self._ai_tumble_roll_deg = max(
                -65.0, min(65.0, self._ai_tumble_roll_deg + (14.0 * instability) * dt)
            )
            self._ai_tumble_pitch_deg = max(
                -35.0, min(35.0, self._ai_tumble_pitch_deg - (7.5 * instability) * dt)
            )
            self._dg_tumble_deg += (18.0 * instability) * dt
            ai_pitch_deg = max(-85.0, min(85.0, truth.pitch_deg + self._ai_tumble_pitch_deg))
            ai_roll_deg = max(-180.0, min(180.0, truth.roll_deg + self._ai_tumble_roll_deg))
            dg_heading_deg = _wrap_360(
                true_mag_hdg + self._dg_sync_offset_deg + self.dg_precession_deg + self._dg_tumble_deg
            )

        # 3. 28V DC Electric Turn Coordinator (survives vacuum pump failure!)
        if elec.turn_coord_powered:
            self._tc_spin_fraction = min(1.0, self._tc_spin_fraction + dt / 4.0)
        else:
            self._tc_spin_fraction = max(0.0, self._tc_spin_fraction - dt / 8.0)

        # Turn rate sensed by tilted gyro (primarily yaw rate + slight roll rate sensitivity)
        raw_turn_rate_dps = math.degrees(truth.r_rad_s) + 0.15 * math.degrees(truth.p_rad_s)
        turn_rate_dps = raw_turn_rate_dps * self._tc_spin_fraction + self._gauss(
            0.05 if elec.turn_coord_powered else 0.0
        )

        # Slip/skid ball (mechanical inclinometer, works without electricity)
        # Positive ay_body pushes ball left (-), negative pushes ball right (+)
        raw_ball = max(-1.0, min(1.0, -truth.ay_body_fps2 / (0.25 * G_FPS2)))
        self._slip_ball += (dt / (0.25 + dt)) * (raw_ball - self._slip_ball)
        slip_ball_sigma = (
            0.008
            if (engine.rpm > 100.0 or not truth.weight_on_wheels or truth.groundspeed_kt > 1.0)
            else 0.002
        )
        slip_ball_norm = max(-1.0, min(1.0, self._slip_ball + self._gauss(slip_ball_sigma)))

        # 4. Magnetic Compass (ANDS acceleration error + UNOS northerly turning error)
        hdg_rad = math.radians(true_mag_hdg)
        # ANDS responds to horizontal linear acceleration (remove static gravity component g*sin(pitch)
        # from JSBSim body-axis proper acceleration so steady climbs/descents have zero false ANDS bias).
        # Accelerating East (90 deg) swings compass toward North (-), West (270 deg) toward North (+).
        ax_horiz_fps2 = truth.ax_body_fps2 - G_FPS2 * math.sin(math.radians(truth.pitch_deg))
        ands_err_deg = -25.0 * (ax_horiz_fps2 / G_FPS2) * math.sin(hdg_rad)
        # UNOS (Northern Hemisphere, ~61 deg dip in NorCal):
        # Banking right (+roll) on North (0 deg) makes compass lag behind (shows left of true -> negative error)
        # Banking right (+roll) on South (180 deg) makes compass lead ahead (shows right of true -> positive error)
        unos_err_deg = -0.85 * truth.roll_deg * math.cos(hdg_rad)
        target_compass_deg = _wrap_360(true_mag_hdg + ands_err_deg + unos_err_deg)
        if self._compass_deg is None:
            self._compass_deg = target_compass_deg
        else:
            diff = _wrap_180(target_compass_deg - self._compass_deg)
            self._compass_deg = _wrap_360(self._compass_deg + (dt / (1.5 + dt)) * diff)
        mag_compass_deg = _wrap_360(self._compass_deg + self._gauss(0.25))

        # 5. Engine & Electrical Cockpit Gauges
        # Mechanical gauges (tachometer, oil pressure): work even without master battery
        tach_rpm = max(0.0, engine.rpm + self._gauss(4.0 if engine.rpm > 100.0 else 0.0))
        oil_pressure_psi = max(
            0.0, engine.oil_pressure_psi + self._gauss(0.4 if engine.oil_pressure_psi > 1.0 else 0.0)
        )
        # Electrical gauges (fuel quantity, oil temp, CHT/EGT digital/analog): require bus power
        panel_powered = elec.bus_voltage_v >= 12.0
        fuel_left_gal = max(0.0, engine.fuel_left_gal + self._gauss(0.15)) if panel_powered else 0.0
        fuel_right_gal = max(0.0, engine.fuel_right_gal + self._gauss(0.15)) if panel_powered else 0.0
        oil_temp_f = engine.oil_temp_f + self._gauss(0.5) if panel_powered else 0.0
        cht_f = engine.cht_f + self._gauss(1.0) if panel_powered else 0.0
        egt_f = engine.egt_f + self._gauss(2.0) if panel_powered else 0.0
        fuel_flow_gph = max(0.0, engine.fuel_flow_gph + self._gauss(0.05)) if panel_powered else 0.0
        engine_roughness_g = max(
            0.0,
            min(1.0, engine.roughness + self._gauss(0.012 if engine.rpm > 100.0 else 0.0)),
        )
        bus_energized = elec.bus_voltage_v > 0.5
        bus_voltage_v = max(
            0.0, elec.bus_voltage_v + self._gauss(0.05 if bus_energized else 0.0)
        )
        ammeter_a = elec.battery_current_a + self._gauss(0.15 if bus_energized else 0.0)

        # 6. Retrofit Avionics Suite (10 Hz WAAS GPS, Radar Alt, ILS, VOR/DME, ADS-B, FIS-B)
        avionics_ok = elec.avionics_powered
        self._gps_accum_s += dt
        if avionics_ok:
            if not faults.gps_failed:
                if (not self._gps_initialized) or self._gps_accum_s >= 0.10:
                    self._gps_accum_s = 0.0
                    self._gps_initialized = True
                    # ~1.5m horizontal noise (~1.35e-5 deg), ~2.5 ft vertical noise
                    self._gps_lat = truth.lat_deg + self._gauss(1.35e-5)
                    self._gps_lon = truth.lon_deg + self._gauss(1.6e-5)
                    self._gps_alt_ft = truth.alt_msl_ft + self._gauss(2.5)
                    self._gps_gs_kt = max(0.0, truth.groundspeed_kt + self._gauss(0.15))
                    self._gps_track_deg = _wrap_360(truth.track_true_deg + self._gauss(0.4))
                gps_valid = True
                gps_waas_lpv_valid = not faults.waas_lpv_degraded
            else:
                self._gps_initialized = False
                gps_valid = False
                gps_waas_lpv_valid = False
            rad_alt_valid = truth.alt_agl_ft <= 2500.0
            rad_alt_ft = max(0.0, truth.alt_agl_ft + self._gauss(0.35)) if rad_alt_valid else 0.0
            out_adsb = adsb_targets
            out_metar = fisb_metar
            out_ils_valid = ils_valid
            out_ils_gs_valid = ils_valid and ils_gs_valid
            out_ils_ident = ils_ident if ils_valid else ""
            out_ils_loc = max(-5.0, min(5.0, ils_loc_dots + self._gauss(0.02))) if ils_valid else 0.0
            out_ils_gs = max(-5.0, min(5.0, ils_gs_dots + self._gauss(0.02))) if out_ils_gs_valid else 0.0
            out_vor_valid = vor_valid
            out_vor_ident = vor_ident if vor_valid else ""
            out_vor_rad = _wrap_360(vor_radial_deg + self._gauss(0.25)) if vor_valid else 0.0
            out_vor_cdi = max(-5.0, min(5.0, vor_cdi_dots + self._gauss(0.04))) if vor_valid else 0.0
            out_vor_tf = vor_to_from if vor_valid else "OFF"
            out_dme_nm = max(0.0, dme_nm + self._gauss(0.02)) if vor_valid else 0.0
            out_radio_rx = radio_rx
        else:
            self._gps_initialized = False
            gps_valid = False
            gps_waas_lpv_valid = False
            rad_alt_valid = False
            rad_alt_ft = 0.0
            out_adsb = ()
            out_metar = None
            out_ils_valid = False
            out_ils_gs_valid = False
            out_ils_ident = ""
            out_ils_loc = 0.0
            out_ils_gs = 0.0
            out_vor_valid = False
            out_vor_ident = ""
            out_vor_rad = 0.0
            out_vor_cdi = 0.0
            out_vor_tf = "OFF"
            out_dme_nm = 0.0
            out_radio_rx = ()

        # Pneumatic stall warning reed horn (activates ~5-7 kt before stall; leading-edge ice shifts alpha down)
        stall_horn_alpha_deg = 12.5 - 3.0 * max(0.0, min(1.0, truth.airframe_ice_fraction))
        stall_horn = (not truth.weight_on_wheels) and (truth.alpha_deg >= stall_horn_alpha_deg)

        # Sync instrument truth back for telemetry/examiner auditing
        truth.pitot_ice_fraction = self.pitot_ice_fraction
        truth.vacuum_inhg = self.vacuum_inhg
        truth.gyro_spin_fraction = self.gyro_spin_fraction
        truth.dg_precession_deg = self.dg_precession_deg

        return AvionicsSensorBus(
            sim_time_s=truth.sim_time_s,
            ias_kt=ias_kt,
            altimeter_ft=altimeter_ft,
            vsi_fpm=vsi_fpm,
            attitude_pitch_deg=ai_pitch_deg,
            attitude_roll_deg=ai_roll_deg,
            dg_heading_deg=dg_heading_deg,
            vacuum_inhg=max(0.0, self.vacuum_inhg + self._gauss(0.03)),
            turn_rate_dps=turn_rate_dps,
            slip_ball_norm=slip_ball_norm,
            turn_coord_powered=elec.turn_coord_powered,
            mag_compass_deg=mag_compass_deg,
            tach_rpm=tach_rpm,
            oil_pressure_psi=oil_pressure_psi,
            oil_temp_f=oil_temp_f,
            cht_f=cht_f,
            egt_f=egt_f,
            fuel_left_gal=fuel_left_gal,
            fuel_right_gal=fuel_right_gal,
            fuel_flow_gph=fuel_flow_gph,
            engine_roughness_g=engine_roughness_g,
            engine_audible_firing=engine.audible_firing,
            bus_voltage_v=bus_voltage_v,
            ammeter_a=ammeter_a,
            low_volts_annunciator=elec.low_volts_light,
            flaps_position_deg=elec.flaps_deg,
            oat_c=env.oat_c + self._gauss(0.1),
            avionics_powered=avionics_ok,
            gps_valid=gps_valid,
            gps_waas_lpv_valid=gps_waas_lpv_valid,
            gps_lat_deg=self._gps_lat if gps_valid else 0.0,
            gps_lon_deg=self._gps_lon if gps_valid else 0.0,
            gps_alt_msl_ft=self._gps_alt_ft if gps_valid else 0.0,
            gps_groundspeed_kt=self._gps_gs_kt if gps_valid else 0.0,
            gps_track_deg=self._gps_track_deg if gps_valid else 0.0,
            radar_alt_valid=rad_alt_valid,
            radar_alt_agl_ft=rad_alt_ft,
            ils_valid=out_ils_valid,
            ils_gs_valid=out_ils_gs_valid,
            ils_ident=out_ils_ident,
            ils_loc_dots=out_ils_loc,
            ils_gs_dots=out_ils_gs,
            vor_valid=out_vor_valid,
            vor_ident=out_vor_ident,
            vor_radial_deg=out_vor_rad,
            vor_cdi_dots=out_vor_cdi,
            vor_to_from=out_vor_tf,
            dme_nm=out_dme_nm,
            adsb_targets=out_adsb,
            fisb_metar=out_metar,
            radio_rx=out_radio_rx,
            weight_on_wheels=truth.weight_on_wheels,
            stall_warning_horn=stall_horn,
            runway_in_sight=runway_in_sight,
        )
