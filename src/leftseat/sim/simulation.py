"""Integrated 120 Hz C172P Simulation Core with 60 Hz Zero-Cheat Pilot Loop."""

from __future__ import annotations

import math
import time
from collections.abc import Callable
from dataclasses import dataclass

from leftseat.core.bus import (
    AdsbTarget,
    AvionicsSensorBus,
    CockpitActuatorBus,
    FisbMetar,
    FuelSelector,
    MagnetoPosition,
)
from leftseat.core.radio import RadioMessage
from leftseat.core.telemetry import FlightTelemetryFrame, PilotMindSnapshot
from leftseat.core.weight_balance import WeightAndBalanceConfig
from leftseat.sim.atc_traffic import AtcEngine, TrafficManager
from leftseat.sim.electrical import ElectricalSystem
from leftseat.sim.engine_o320 import LycomingO320Engine
from leftseat.sim.examiner import CheckrideExaminer
from leftseat.sim.instruments import InstrumentSuite
from leftseat.sim.jsbsim_bridge import JSBSimBridge
from leftseat.sim.truth import EnvironmentState, FaultConfig, SimTruthState
from leftseat.sim.world import WorldModel


@dataclass(slots=True)
class SimulationRunResult:
    """Summary of a headless simulation run."""

    sim_time_s: float
    wall_time_s: float
    realtime_factor: float
    steps: int
    truth: SimTruthState
    sensors: AvionicsSensorBus


class C172PSimulation:
    """120 Hz study-level Cessna 172P physics core.

    Enforces the strict hardware boundary: external pilot callbacks receive ONLY
    `AvionicsSensorBus` and write ONLY `CockpitActuatorBus`.
    """

    PHYSICS_HZ = 120
    PILOT_HZ = 60
    SUBSTEPS_PER_PILOT_TICK = PHYSICS_HZ // PILOT_HZ  # 2

    def __init__(
        self,
        env: EnvironmentState | None = None,
        faults: FaultConfig | None = None,
        seed: int = 42,
        noise_scale: float = 1.0,
        warm_start: bool = False,
        fuel_left_gal: float = 20.0,
        fuel_right_gal: float = 20.0,
        world: WorldModel | None = None,
        parking_node_id: str | None = None,
        lat_deg: float | None = None,
        lon_deg: float | None = None,
        heading_true_deg: float | None = None,
        atc: AtcEngine | None = None,
        traffic: TrafficManager | None = None,
        weight_balance: WeightAndBalanceConfig | None = None,
    ) -> None:
        self.physics_dt = 1.0 / self.PHYSICS_HZ
        self.pilot_dt = 1.0 / self.PILOT_HZ
        self.world = world
        self.atc = atc
        self.traffic = atc.traffic if (atc is not None) else traffic
        self.weight_balance = weight_balance if weight_balance is not None else WeightAndBalanceConfig()
        self.airframe_ice_fraction = 0.0
        self.adsb_targets: tuple[AdsbTarget, ...] = ()
        self._last_radio_rx: tuple[RadioMessage, ...] = ()
        self._metar_cache_t: float = -10.0
        self._metar_cached: FisbMetar | None = None
        if env is not None:
            self.env = env
        elif world is not None:
            self.env = world.sample_env(0.0, 0.0)
        else:
            self.env = EnvironmentState()
        self.faults = faults or FaultConfig()

        self.jsb = JSBSimBridge(dt=self.physics_dt)
        self.electrical = ElectricalSystem(initial_soc=self.faults.battery_initial_soc)
        self.engine = LycomingO320Engine(
            initial_fuel_left_gal=fuel_left_gal,
            initial_fuel_right_gal=fuel_right_gal,
            ambient_c=self.env.oat_c,
        )
        self.instruments = InstrumentSuite(seed=seed, noise_scale=noise_scale)

        self.actuators = CockpitActuatorBus.cold_and_dark()
        self.truth = SimTruthState(env=self.env)
        self.sensors = AvionicsSensorBus()
        self._latched_stuck_trim: float | None = None

        init_lat = 37.4611 if lat_deg is None else lat_deg
        init_lon = -122.1150 if lon_deg is None else lon_deg
        init_hdg = 310.0 if heading_true_deg is None else heading_true_deg
        if world is not None and parking_node_id is not None:
            node = world.airport.nodes[parking_node_id]
            init_lat = node.lat_deg
            init_lon = node.lon_deg
            if node.heading_deg is not None:
                init_hdg = node.heading_deg

        self.reset(
            env=self.env,
            faults=self.faults,
            seed=seed,
            warm_start=warm_start,
            fuel_left_gal=fuel_left_gal,
            fuel_right_gal=fuel_right_gal,
            lat_deg=init_lat,
            lon_deg=init_lon,
            heading_true_deg=init_hdg,
        )

    def _current_metar(self) -> FisbMetar | None:
        if self.world is None:
            return None
        t = self.truth.sim_time_s
        if self._metar_cached is None or abs(t - self._metar_cache_t) >= 1.0:
            self._metar_cache_t = t
            self._metar_cached = self.world.metar(
                lat_deg=self.truth.lat_deg,
                lon_deg=self.truth.lon_deg,
                sim_time_s=t,
            )
        return self._metar_cached

    def _step_atc_and_nav(
        self,
        dt: float,
        avionics_powered: bool,
    ) -> tuple[tuple[AdsbTarget, ...], tuple[RadioMessage, ...], dict[str, object]]:
        traffic_targets: tuple[AdsbTarget, ...] = ()
        radio_rx: tuple[RadioMessage, ...] = ()
        if self.atc is not None:
            traffic_targets, radio_rx = self.atc.step(
                dt=dt,
                sim_time_s=self.truth.sim_time_s,
                truth=self.truth,
                com_freq_mhz=self.actuators.com_freq_mhz,
                avionics_powered=avionics_powered,
                player_tx=self.actuators.radio_tx,
            )
        elif self.traffic is not None:
            player_pos = (
                self.truth.lat_deg,
                self.truth.lon_deg,
                self.truth.alt_msl_ft,
                self.truth.heading_true_deg,
                self.truth.weight_on_wheels,
            )
            traffic_targets, _ = self.traffic.step(dt, self.truth.sim_time_s, player_pos=player_pos)

        all_adsb = (
            self.adsb_targets + traffic_targets
            if (self.adsb_targets and traffic_targets)
            else (traffic_targets or self.adsb_targets)
        )
        self._last_radio_rx = radio_rx

        nav_kwargs: dict[str, object] = {}
        if self.world is not None:
            nav_kwargs["runway_in_sight"] = self.world.compute_runway_in_sight(
                lat_deg=self.truth.lat_deg,
                lon_deg=self.truth.lon_deg,
                alt_msl_ft=self.truth.alt_msl_ft,
                heading_true_deg=self.truth.heading_true_deg,
                env=self.env,
                weight_on_wheels=self.truth.weight_on_wheels,
            )
        if avionics_powered and self.world is not None:
            ils_rd, vor_rd = self.world.sample_nav_aids(
                lat_deg=self.truth.lat_deg,
                lon_deg=self.truth.lon_deg,
                alt_msl_ft=self.truth.alt_msl_ft,
                nav_freq_mhz=self.actuators.nav_freq_mhz,
                obs_deg=self.actuators.obs_deg,
            )
            nav_kwargs.update(
                {
                    "ils_valid": ils_rd.valid,
                    "ils_gs_valid": ils_rd.gs_valid,
                    "ils_ident": ils_rd.ident,
                    "ils_loc_dots": ils_rd.loc_dots,
                    "ils_gs_dots": ils_rd.gs_dots,
                    "vor_valid": vor_rd.valid,
                    "vor_ident": vor_rd.ident,
                    "vor_radial_deg": vor_rd.radial_mag_deg,
                    "vor_cdi_dots": vor_rd.cdi_dots,
                    "vor_to_from": vor_rd.to_from,
                    "dme_nm": vor_rd.dme_nm,
                }
            )
        return all_adsb, radio_rx, nav_kwargs

    def _effective_trim_override(self) -> float | None:
        if not self.faults.elevator_trim_stuck:
            self._latched_stuck_trim = None
            return None
        if self.faults.stuck_elevator_trim_value is not None:
            return float(self.faults.stuck_elevator_trim_value)
        if self._latched_stuck_trim is None:
            self._latched_stuck_trim = float(self.actuators.elevator_trim)
        return self._latched_stuck_trim

    def _step_airframe_icing(self, dt: float) -> None:
        """Integrate structural leading-edge wing/tail airframe icing ODE (ground truth only).

        Supercooled liquid water (SLW) accretes between -18 C and +0.5 C when airborne in
        visible moisture. Neither electric pitot_heat nor engine carb_heat melts wing ice;
        only warmer ambient air (> +1.0 C) thermally sheds structural airframe ice.
        """
        env = self.env
        accretion = 0.0
        if (
            (not self.truth.weight_on_wheels)
            and env.visible_moisture
            and (-18.0 <= env.oat_c <= 0.5)
        ):
            f_slw = math.exp(-0.5 * ((env.oat_c + 6.0) / 5.5) ** 2)
            # FAA AC 91-74B LWC scaling: precipitating supercooled clouds accrete ~3.5x faster than thin dry stratus
            lwc_rate = 0.0043 if env.precipitation else 0.0012
            accretion += lwc_rate * f_slw
        if (
            self.faults.force_airframe_icing_rate > 0.0
            and (not self.truth.weight_on_wheels)
            and (env.oat_c <= 0.5)
        ):
            accretion += self.faults.force_airframe_icing_rate

        melt = 0.0
        if env.oat_c > 1.0 and self.airframe_ice_fraction > 0.0:
            melt = 0.0038 * (env.oat_c - 1.0)

        self.airframe_ice_fraction = max(
            0.0,
            min(1.0, self.airframe_ice_fraction + (accretion - melt) * dt),
        )

    def reset(
        self,
        env: EnvironmentState | None = None,
        faults: FaultConfig | None = None,
        seed: int | None = None,
        warm_start: bool = False,
        fuel_left_gal: float = 20.0,
        fuel_right_gal: float = 20.0,
        lat_deg: float = 37.4611,
        lon_deg: float = -122.1150,
        heading_true_deg: float = 310.0,
        weight_balance: WeightAndBalanceConfig | None = None,
    ) -> AvionicsSensorBus:
        if weight_balance is not None:
            self.weight_balance = weight_balance
        if env is not None:
            self.env = env
        elif self.world is not None:
            self.env = self.world.sample_env(0.0, 0.0, lat_deg=lat_deg, lon_deg=lon_deg)
        self._metar_cached = None
        self._metar_cache_t = -10.0
        self._latched_stuck_trim = None
        if faults is not None:
            self.faults = faults
        if self.faults.force_wet_runway:
            self.env.surface_wet = True
        self.airframe_ice_fraction = max(0.0, min(1.0, self.faults.initial_airframe_ice))

        self.actuators = CockpitActuatorBus.cold_and_dark()
        self.electrical.reset(initial_soc=self.faults.battery_initial_soc, initial_flaps_deg=0.0)
        self.engine.reset(
            initial_fuel_left_gal=fuel_left_gal,
            initial_fuel_right_gal=fuel_right_gal,
            ambient_c=self.env.oat_c,
            faults=self.faults,
            warm_start=warm_start,
        )
        has_wind = (
            abs(self.env.wind_north_fps) > 1.0 or abs(self.env.wind_east_fps) > 1.0
        )
        self.truth = self.jsb.reset_parked(
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            field_elevation_ft=self.env.field_elevation_ft,
            heading_true_deg=heading_true_deg,
            env=self.env,
            fuel_left_gal=fuel_left_gal,
            fuel_right_gal=fuel_right_gal,
            settle_seconds=1.5 if has_wind else 0.5,
            weight_balance=self.weight_balance,
            airframe_ice_fraction=self.airframe_ice_fraction,
        )
        mag_hdg = (self.truth.heading_true_deg - self.env.mag_variation_deg) % 360.0
        self.instruments.reset(seed=seed, initial_heading_mag_deg=mag_hdg)

        # Populate initial electrical/engine truth and initial sensor reading
        self._sync_subsystem_truth()
        self.sensors = self.instruments.step(
            dt=self.physics_dt,
            truth=self.truth,
            actuators=self.actuators,
            elec=self.electrical.last_output,
            engine=self.engine.last_output,
            env=self.env,
            faults=self.faults,
            adsb_targets=self.adsb_targets,
            fisb_metar=self._current_metar(),
        )
        return self.sensors

    def reset_airborne(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_msl_ft: float,
        ias_kt: float,
        heading_true_deg: float,
        pitch_deg: float = 1.0,
        roll_deg: float = 0.0,
        flaps_deg: float = 0.0,
        throttle: float = 0.65,
        seed: int | None = None,
        fuel_left_gal: float = 18.0,
        fuel_right_gal: float = 18.0,
        weight_balance: WeightAndBalanceConfig | None = None,
    ) -> AvionicsSensorBus:
        """Reset simulation in-flight with warmed engine, powered avionics, and spun-up gyros."""
        if weight_balance is not None:
            self.weight_balance = weight_balance
        if self.world is not None:
            terr_ft = self.world.terrain_elevation_ft(lat_deg, lon_deg)
            self.env = self.world.sample_env(
                0.0,
                max(0.0, alt_msl_ft - terr_ft),
                lat_deg=lat_deg,
                lon_deg=lon_deg,
                alt_msl_ft=alt_msl_ft,
                tas_kt=ias_kt,
            )
        if self.faults.force_wet_runway:
            self.env.surface_wet = True
        self.airframe_ice_fraction = max(0.0, min(1.0, self.faults.initial_airframe_ice))
        self._metar_cached = None
        self._metar_cache_t = -10.0
        self._latched_stuck_trim = None

        self.actuators = CockpitActuatorBus(
            parking_brake=False,
            flaps_detent_deg=int(round(flaps_deg)),
            throttle=throttle,
            mixture=1.0,
            carb_heat=False,
            fuel_selector=FuelSelector.BOTH,
            magneto_switch=MagnetoPosition.BOTH,
            master_bat=True,
            master_alt=True,
            avionics_master=True,
            beacon_light=True,
            nav_lights=True,
            strobe_lights=True,
            kollsman_inhg=self.env.static_pressure_inhg,
        )
        self.electrical.reset(
            initial_soc=self.faults.battery_initial_soc,
            initial_flaps_deg=flaps_deg,
        )
        self.engine.reset(
            initial_fuel_left_gal=fuel_left_gal,
            initial_fuel_right_gal=fuel_right_gal,
            ambient_c=self.env.oat_c,
            faults=self.faults,
            warm_start=True,
        )
        self.engine.running = True
        self.engine.rpm = 1400.0 + 1100.0 * throttle
        self.engine._oil_gallery_prime = 1.0
        self.engine.oil_pressure_psi = 65.0
        self.engine.egt_f = 1250.0
        self.engine.cht_f = 320.0
        self.engine.oil_temp_f = 180.0

        self.truth = self.jsb.reset_airborne(
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_msl_ft=alt_msl_ft,
            ias_kt=ias_kt,
            heading_true_deg=heading_true_deg,
            pitch_deg=pitch_deg,
            roll_deg=roll_deg,
            flaps_deg=flaps_deg,
            throttle=throttle,
            field_elevation_ft=self.env.field_elevation_ft,
            env=self.env,
            fuel_left_gal=fuel_left_gal,
            fuel_right_gal=fuel_right_gal,
            weight_balance=self.weight_balance,
            airframe_ice_fraction=self.airframe_ice_fraction,
        )
        mag_hdg = (self.truth.heading_true_deg - self.env.mag_variation_deg) % 360.0
        self.instruments.reset(seed=seed, initial_heading_mag_deg=mag_hdg)
        self.instruments.vacuum_inhg = 5.0
        self.instruments.gyro_spin_fraction = 1.0
        self.instruments._tc_spin_fraction = 1.0

        # Run 1 electrical + engine step to populate last_output cleanly
        elec_out = self.electrical.step(self.physics_dt, self.actuators, self.engine.rpm, self.faults)
        eng_out = self.engine.step(
            self.physics_dt,
            self.actuators,
            elec_out,
            self.env,
            self.faults,
            tas_kt=self.truth.tas_kt,
            air_density_slug_ft3=self.truth.air_density_slug_ft3,
        )
        self._sync_subsystem_truth()
        self.sensors = self.instruments.step(
            dt=self.physics_dt,
            truth=self.truth,
            actuators=self.actuators,
            elec=elec_out,
            engine=eng_out,
            env=self.env,
            faults=self.faults,
            adsb_targets=self.adsb_targets,
            fisb_metar=self._current_metar(),
        )
        return self.sensors

    def _sync_subsystem_truth(self) -> None:
        e = self.electrical.last_output
        g = self.engine.last_output
        t = self.truth
        t.battery_soc = e.battery_soc
        t.bus_voltage_v = e.bus_voltage_v
        t.alternator_current_a = e.alternator_current_a
        t.total_load_a = e.total_load_a
        t.battery_current_a = e.battery_current_a
        t.starter_engaged = e.starter_engaged
        t.avionics_powered = e.avionics_powered
        t.avionics_on_during_crank_events = e.avionics_on_during_crank_events
        t.overvoltage_relay_tripped = e.overvoltage_relay_tripped
        t.low_volts_light = e.low_volts_light
        t.flaps_deg = e.flaps_deg

        t.engine_running = g.running
        t.rpm = g.rpm
        t.bhp = g.bhp
        t.thrust_lbs = g.thrust_lbs
        t.fuel_left_gal = g.fuel_left_gal
        t.fuel_right_gal = g.fuel_right_gal
        t.fuel_flow_gph = g.fuel_flow_gph
        t.fuel_starved = g.fuel_starved
        t.primer_fuel_mass_g = g.primer_fuel_mass_g
        t.cylinders_flooded = g.cylinders_flooded
        t.carb_ice_fraction = g.carb_ice_fraction
        t.carb_throat_temp_c = g.carb_throat_temp_c
        t.fouling_left = g.fouling_left
        t.fouling_right = g.fouling_right
        t.oil_pressure_psi = g.oil_pressure_psi
        t.oil_temp_f = g.oil_temp_f
        t.cht_f = g.cht_f
        t.egt_f = g.egt_f
        t.roughness = g.roughness
        t.prop_windmilling = g.prop_windmilling
        t.prop_drag_lbs = g.prop_drag_lbs
        t.airframe_ice_fraction = self.airframe_ice_fraction
        t.baggage_lbs = max(0.0, float(self.weight_balance.baggage_lbs))

    def step_physics(
        self,
        actuators: CockpitActuatorBus | None = None,
        update_world_wind: bool = True,
        update_instruments: bool = True,
        instrument_dt: float | None = None,
        clamp_actuators: bool = True,
        read_full_truth: bool = True,
    ) -> AvionicsSensorBus:
        """Advance physics by one 120 Hz step and update `AvionicsSensorBus`."""
        if actuators is not None:
            self.actuators = actuators
        if clamp_actuators:
            self.actuators.clamp_inplace()

        if update_world_wind and self.world is not None:
            self.env = self.world.sample_env(
                self.jsb.sim_time_s,
                self.truth.alt_agl_ft,
                lat_deg=self.truth.lat_deg,
                lon_deg=self.truth.lon_deg,
                alt_msl_ft=self.truth.alt_msl_ft,
                tas_kt=self.truth.tas_kt,
            )
        if self.faults.force_wet_runway:
            self.env.surface_wet = True
        self._step_airframe_icing(self.physics_dt)

        elec_out = self.electrical.step(
            dt=self.physics_dt,
            actuators=self.actuators,
            engine_rpm=self.engine.rpm,
            faults=self.faults,
        )
        eng_out = self.engine.step(
            dt=self.physics_dt,
            actuators=self.actuators,
            elec=elec_out,
            env=self.env,
            faults=self.faults,
            tas_kt=self.truth.tas_kt,
            air_density_slug_ft3=self.truth.air_density_slug_ft3,
            slip_ball_norm=self.instruments.physical_slip_ball_norm,
        )
        new_truth = self.jsb.step(
            actuators=self.actuators,
            elec=elec_out,
            engine=eng_out,
            env=self.env,
            read_full_truth=read_full_truth,
            trim_override=self._effective_trim_override(),
            airframe_ice_fraction=self.airframe_ice_fraction,
        )
        if new_truth is not None:
            self.truth = new_truth
            self._sync_subsystem_truth()
        if update_instruments:
            eff_dt = self.physics_dt if instrument_dt is None else instrument_dt
            all_adsb, radio_rx, nav_kwargs = self._step_atc_and_nav(eff_dt, elec_out.avionics_powered)
            self.sensors = self.instruments.step(
                dt=eff_dt,
                truth=self.truth,
                actuators=self.actuators,
                elec=elec_out,
                engine=eng_out,
                env=self.env,
                faults=self.faults,
                adsb_targets=all_adsb,
                fisb_metar=self._current_metar(),
                radio_rx=radio_rx,
                **nav_kwargs,
            )
        return self.sensors

    def step_pilot_cycle(
        self,
        actuators: CockpitActuatorBus,
        examiner: CheckrideExaminer | None = None,
        pilot_phase: str = "",
    ) -> AvionicsSensorBus:
        """Advance 120 Hz JSBSim (2 substeps) + 60 Hz subsystems/instruments for one pilot cycle."""
        self.actuators = actuators
        self.actuators.clamp_inplace()
        if self.world is not None:
            self.env = self.world.sample_env(
                self.jsb.sim_time_s,
                self.truth.alt_agl_ft,
                lat_deg=self.truth.lat_deg,
                lon_deg=self.truth.lon_deg,
                alt_msl_ft=self.truth.alt_msl_ft,
                tas_kt=self.truth.tas_kt,
            )
        if self.faults.force_wet_runway:
            self.env.surface_wet = True
        self._step_airframe_icing(self.pilot_dt)

        elec_out = self.electrical.step(
            dt=self.pilot_dt,
            actuators=self.actuators,
            engine_rpm=self.engine.rpm,
            faults=self.faults,
        )
        eng_out = self.engine.step(
            dt=self.pilot_dt,
            actuators=self.actuators,
            elec=elec_out,
            env=self.env,
            faults=self.faults,
            tas_kt=self.truth.tas_kt,
            air_density_slug_ft3=self.truth.air_density_slug_ft3,
            slip_ball_norm=self.instruments.physical_slip_ball_norm,
        )

        trim_override = self._effective_trim_override()
        last_idx = self.SUBSTEPS_PER_PILOT_TICK - 1
        for substep in range(self.SUBSTEPS_PER_PILOT_TICK):
            is_last = substep == last_idx
            new_truth = self.jsb.step(
                actuators=self.actuators,
                elec=elec_out,
                engine=eng_out,
                env=self.env,
                read_full_truth=is_last,
                trim_override=trim_override,
                airframe_ice_fraction=self.airframe_ice_fraction,
            )
            if new_truth is not None:
                self.truth = new_truth
                self._sync_subsystem_truth()

        all_adsb, radio_rx, nav_kwargs = self._step_atc_and_nav(
            self.pilot_dt, elec_out.avionics_powered
        )
        self.sensors = self.instruments.step(
            dt=self.pilot_dt,
            truth=self.truth,
            actuators=self.actuators,
            elec=elec_out,
            engine=eng_out,
            env=self.env,
            faults=self.faults,
            adsb_targets=all_adsb,
            fisb_metar=self._current_metar(),
            radio_rx=radio_rx,
            **nav_kwargs,
        )
        if examiner is not None:
            examiner.update(self.truth, self.actuators, self.pilot_dt, pilot_phase=pilot_phase)
        return self.sensors

    def run_headless(
        self,
        pilot_step_fn: Callable[[AvionicsSensorBus, float], tuple[CockpitActuatorBus, bool]],
        max_sim_seconds: float = 240.0,
        examiner: CheckrideExaminer | None = None,
        phase_fn: Callable[[], str] | None = None,
    ) -> SimulationRunResult:
        """Run 120 Hz physics + 60 Hz pilot callback until `done=True` or `max_sim_seconds`."""
        t_wall_start = time.perf_counter()
        t_sim_start = self.truth.sim_time_s
        max_pilot_steps = int(round(max_sim_seconds * self.PILOT_HZ))
        steps_done = 0

        if examiner is not None:
            examiner.update(
                self.truth,
                self.actuators,
                0.0,
                pilot_phase=phase_fn() if phase_fn is not None else "",
            )

        for _ in range(max_pilot_steps):
            actuators, done = pilot_step_fn(self.sensors, self.pilot_dt)
            phase_str = phase_fn() if phase_fn is not None else ""
            self.step_pilot_cycle(actuators, examiner=examiner, pilot_phase=phase_str)
            steps_done += 1
            if done:
                break

        wall_s = max(1e-6, time.perf_counter() - t_wall_start)
        sim_elapsed_s = self.truth.sim_time_s - t_sim_start
        return SimulationRunResult(
            sim_time_s=sim_elapsed_s,
            wall_time_s=wall_s,
            realtime_factor=sim_elapsed_s / wall_s,
            steps=steps_done,
            truth=self.truth,
            sensors=self.sensors,
        )

    def telemetry_frame(
        self,
        pilot_phase: str = "",
        active_checklist: str = "",
        active_node: str = "",
        events: list[str] | None = None,
    ) -> FlightTelemetryFrame:
        t = self.truth
        return FlightTelemetryFrame(
            sim_time_s=t.sim_time_s,
            lat_deg=t.lat_deg,
            lon_deg=t.lon_deg,
            alt_msl_ft=t.alt_msl_ft,
            alt_agl_ft=t.alt_agl_ft,
            heading_true_deg=t.heading_true_deg,
            pitch_deg=t.pitch_deg,
            roll_deg=t.roll_deg,
            tas_kt=t.tas_kt,
            ias_kt=self.sensors.ias_kt,
            groundspeed_kt=t.groundspeed_kt,
            vertical_speed_fpm=t.vertical_speed_fpm,
            rpm=t.rpm,
            oil_pressure_psi=t.oil_pressure_psi,
            oil_temp_f=t.oil_temp_f,
            cht_f=t.cht_f,
            egt_f=t.egt_f,
            bus_voltage_v=t.bus_voltage_v,
            ammeter_a=t.battery_current_a,
            fuel_left_gal=t.fuel_left_gal,
            fuel_right_gal=t.fuel_right_gal,
            gross_weight_lbs=t.gross_weight_lbs,
            cg_x_in=t.cg_x_in,
            airframe_ice_fraction=t.airframe_ice_fraction,
            orographic_vertical_fpm=t.env.orographic_vertical_fpm,
            runway_surface=t.env.surface_type,
            surface_wet=t.env.surface_wet,
            prop_windmilling=t.prop_windmilling,
            pilot=PilotMindSnapshot(
                phase=pilot_phase or "ColdAndDark",
                active_checklist=active_checklist,
                active_node=active_node,
            ),
            events=list(events) if events else [],
        )
