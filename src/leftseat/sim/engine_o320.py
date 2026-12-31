"""Study-level Lycoming O-320-D2J (160 BHP @ 2700 RPM) & C172P fuel/prop model.

Implements:
- Dual 20.0 gal usable wing tanks, LEFT/RIGHT/BOTH/OFF selector, gravity-feed line,
  and uncoordinated-slip fuel port uncovering at low fuel levels
- Cold / warm / flooded manual priming thermodynamics & POH flooded-start purge
- Carburetor venturi icing ODE (ambient temp, RH, throttle constriction, carb heat melt)
- Dual magnetos (OFF/R/L/BOTH/START), lead/carbon spark plug fouling & leaned high-RPM burnoff
- Coupled thermal ODEs for EGT (stoichiometric peaking), CHT, Oil Temp, and Oil Pressure
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from leftseat.core.bus import CockpitActuatorBus, FuelSelector, MagnetoPosition
from leftseat.sim.electrical import ElectricalOutput
from leftseat.sim.truth import EnvironmentState, FaultConfig


def _c_to_f(temp_c: float) -> float:
    return temp_c * 9.0 / 5.0 + 32.0


def _f_to_c(temp_f: float) -> float:
    return (temp_f - 32.0) * 5.0 / 9.0


@dataclass(slots=True)
class EngineOutput:
    """Instantaneous engine, fuel, and propeller state."""

    running: bool = False
    audible_firing: bool = False
    rpm: float = 0.0
    bhp: float = 0.0
    thrust_lbs: float = 0.0
    fuel_left_gal: float = 20.0
    fuel_right_gal: float = 20.0
    fuel_flow_gph: float = 0.0
    fuel_starved: bool = False
    primer_fuel_mass_g: float = 0.0
    cylinders_flooded: bool = False
    carb_ice_fraction: float = 0.0
    carb_throat_temp_c: float = 15.0
    fouling_left: float = 0.0
    fouling_right: float = 0.0
    oil_pressure_psi: float = 0.0
    oil_temp_f: float = 59.0
    cht_f: float = 59.0
    egt_f: float = 59.0
    roughness: float = 0.0
    exhaust_temp_k: float = 300.0
    prop_drag_lbs: float = 0.0
    prop_windmilling: bool = False


class LycomingO320Engine:
    """1982 Cessna 172P Lycoming O-320-D2J carbureted piston engine."""

    TANK_CAPACITY_GAL = 20.0
    MAX_BHP = 160.0
    RATED_RPM = 2700.0
    IDLE_RPM_NOMINAL = 680.0
    PRIMER_STROKE_GRAMS = 3.0
    HEADER_CAPACITY_GAL = 0.012  # ~3-5 s of idle fuel in carb bowl / lines

    def __init__(
        self,
        initial_fuel_left_gal: float = 20.0,
        initial_fuel_right_gal: float = 20.0,
        ambient_c: float = 15.0,
    ) -> None:
        self.fuel_left_gal = max(0.0, min(self.TANK_CAPACITY_GAL, initial_fuel_left_gal))
        self.fuel_right_gal = max(0.0, min(self.TANK_CAPACITY_GAL, initial_fuel_right_gal))
        self._header_fuel_gal = self.HEADER_CAPACITY_GAL
        self.rpm = 0.0
        self.running = False
        self.primer_fuel_mass_g = 0.0
        self._last_primer_count = 0
        self.carb_ice_fraction = 0.0
        self.fouling_left = 0.0
        self.fouling_right = 0.0
        ambient_f = _c_to_f(ambient_c)
        self.cht_f = ambient_f
        self.oil_temp_f = ambient_f
        self.egt_f = ambient_f
        self.oil_pressure_psi = 0.0
        self._oil_gallery_prime = 0.0  # 0..1 oil gallery fill after start
        self.last_output = EngineOutput(
            fuel_left_gal=self.fuel_left_gal,
            fuel_right_gal=self.fuel_right_gal,
            oil_temp_f=self.oil_temp_f,
            cht_f=self.cht_f,
            egt_f=self.egt_f,
        )

    def reset(
        self,
        initial_fuel_left_gal: float = 20.0,
        initial_fuel_right_gal: float = 20.0,
        ambient_c: float = 15.0,
        faults: FaultConfig | None = None,
        warm_start: bool = False,
    ) -> None:
        self.fuel_left_gal = max(0.0, min(self.TANK_CAPACITY_GAL, initial_fuel_left_gal))
        self.fuel_right_gal = max(0.0, min(self.TANK_CAPACITY_GAL, initial_fuel_right_gal))
        self._header_fuel_gal = self.HEADER_CAPACITY_GAL
        self.rpm = 0.0
        self.running = False
        self._last_primer_count = 0
        self.primer_fuel_mass_g = faults.initial_primer_fuel_g if faults else 0.0
        self.carb_ice_fraction = faults.initial_carb_ice if faults else 0.0
        self.fouling_left = faults.initial_fouling_left if faults else 0.0
        self.fouling_right = faults.initial_fouling_right if faults else 0.0
        ambient_f = _c_to_f(ambient_c)
        if warm_start:
            self.cht_f = max(ambient_f, 185.0)
            self.oil_temp_f = max(ambient_f, 130.0)
            self.egt_f = max(ambient_f, 200.0)
        else:
            self.cht_f = ambient_f
            self.oil_temp_f = ambient_f
            self.egt_f = ambient_f
        self.oil_pressure_psi = 0.0
        self._oil_gallery_prime = 0.0
        self.last_output = EngineOutput(
            fuel_left_gal=self.fuel_left_gal,
            fuel_right_gal=self.fuel_right_gal,
            primer_fuel_mass_g=self.primer_fuel_mass_g,
            carb_ice_fraction=self.carb_ice_fraction,
            fouling_left=self.fouling_left,
            fouling_right=self.fouling_right,
            oil_temp_f=self.oil_temp_f,
            cht_f=self.cht_f,
            egt_f=self.egt_f,
        )

    def _tank_feed_available(
        self,
        selector: FuelSelector,
        slip_ball_norm: float,
    ) -> tuple[bool, bool, bool]:
        """Determine whether gravity fuel reaches the carb from LEFT and/or RIGHT tanks.

        At low tank levels (< 3.0 gal), sustained uncoordinated slips uncover the
        inboard fuel pickup port on the raised/slipped wing.
        Returns (any_feed, left_feeding, right_feeding).
        """
        left_ok = self.fuel_left_gal > 0.01
        right_ok = self.fuel_right_gal > 0.01

        # Slip port uncovering at low fuel levels:
        # slip_ball_norm < -0.35 => ball left (left wing low / fuel sloshes outboard in left tank)
        # slip_ball_norm > +0.35 => ball right (right wing low / fuel sloshes outboard in right tank)
        if self.fuel_left_gal < 3.0 and abs(slip_ball_norm) > 0.35 and slip_ball_norm < 0.0:
            left_ok = False
        if self.fuel_right_gal < 3.0 and abs(slip_ball_norm) > 0.35 and slip_ball_norm > 0.0:
            right_ok = False

        if selector == FuelSelector.OFF:
            return False, False, False
        if selector == FuelSelector.LEFT:
            return left_ok, left_ok, False
        if selector == FuelSelector.RIGHT:
            return right_ok, False, right_ok
        # BOTH
        return (left_ok or right_ok), left_ok, right_ok

    def _active_magnetos(
        self,
        mag_pos: MagnetoPosition,
        faults: FaultConfig,
    ) -> tuple[bool, bool]:
        """Returns (left_firing, right_firing) accounting for switch & hardware faults."""
        if mag_pos == MagnetoPosition.OFF:
            return False, False
        if mag_pos == MagnetoPosition.LEFT:
            return (not faults.left_mag_dead), False
        if mag_pos == MagnetoPosition.RIGHT:
            return False, (not faults.right_mag_dead)
        if mag_pos == MagnetoPosition.START:
            # C172P ignition grounds right mag during START; left mag impulse-couples
            return (not faults.left_mag_dead), False
        # BOTH
        return (not faults.left_mag_dead), (not faults.right_mag_dead)

    def _stoich_mixture_setting(self, density_ratio: float) -> float:
        """Mixture lever position corresponding to stoichiometric AFR at given air density."""
        # At sea level (sigma=1.0), peak EGT occurs around mixture ~ 0.74
        # At high altitude (sigma=0.75, e.g. KTVL), peak EGT shifts leaner (~0.56)
        return max(0.25, min(0.85, 0.74 * density_ratio))

    def _mixture_combustion_factor(
        self,
        mixture_cmd: float,
        density_ratio: float,
    ) -> tuple[float, float]:
        """Returns (power_factor 0..1, normalized_phi where 1.0 = stoichiometric)."""
        if mixture_cmd <= 0.04:
            return 0.0, 0.0
        stoich = self._stoich_mixture_setting(density_ratio)
        phi = mixture_cmd / stoich  # 1.0 = peak EGT, ~1.35 = full rich SL (best power ~1.15)
        if phi < 0.62:
            # Too lean to sustain combustion
            return 0.0, phi
        if phi > 2.2:
            # Excessively rich quench (e.g. full rich at extreme altitude)
            return max(0.0, 1.0 - (phi - 2.2) * 1.2), phi
        if phi < 1.12:
            # Lean-of-best-power to best-power ramp
            # At phi=0.62 -> 0.35, at phi=1.0 (peak EGT) -> 0.96, at phi=1.12 -> 1.00
            t = (phi - 0.62) / 0.50
            power = 0.35 + 0.65 * math.sin(t * math.pi * 0.5)
            return power, phi
        # Rich of best power: gentle rich-power loss
        rich_excess = phi - 1.12
        power = max(0.70, 1.0 - 0.14 * rich_excess)
        return power, phi

    def step(
        self,
        dt: float,
        actuators: CockpitActuatorBus,
        elec: ElectricalOutput,
        env: EnvironmentState,
        faults: FaultConfig,
        tas_kt: float = 0.0,
        air_density_slug_ft3: float = 0.0023769,
        slip_ball_norm: float = 0.0,
    ) -> EngineOutput:
        rho_sl = 0.0023769
        density_ratio = max(0.35, min(1.25, air_density_slug_ft3 / rho_sl))
        ambient_f = _c_to_f(env.oat_c)

        # Phase 10: Asymmetric wing tank fuel leak (drains affected tank independent of selector)
        if faults.fuel_leak_side and faults.fuel_leak_rate_gph > 0.0:
            leak_gal = faults.fuel_leak_rate_gph * (dt / 3600.0)
            side = faults.fuel_leak_side.strip().upper()
            if side == "LEFT":
                self.fuel_left_gal = max(0.0, self.fuel_left_gal - leak_gal)
            elif side == "RIGHT":
                self.fuel_right_gal = max(0.0, self.fuel_right_gal - leak_gal)

        # 1. Fuel tank selection & gravity-feed header line
        tank_feed_ok, left_feed, right_feed = self._tank_feed_available(
            actuators.fuel_selector, slip_ball_norm
        )
        if tank_feed_ok:
            # Refill carb bowl / gravity line smoothly
            self._header_fuel_gal = min(
                self.HEADER_CAPACITY_GAL,
                self._header_fuel_gal + 0.025 * dt,
            )

        # 2. Manual primer plunger strokes (monotonic counter delta)
        if actuators.primer_stroke_count > self._last_primer_count:
            strokes = actuators.primer_stroke_count - self._last_primer_count
            if tank_feed_ok:
                self.primer_fuel_mass_g = min(
                    45.0,
                    self.primer_fuel_mass_g + strokes * self.PRIMER_STROKE_GRAMS,
                )
        self._last_primer_count = actuators.primer_stroke_count

        # Unlocked primer leaks extra fuel into intake manifold under engine suction
        if not actuators.primer_locked and self.rpm > 300.0 and tank_feed_ok:
            self.primer_fuel_mass_g = min(20.0, self.primer_fuel_mass_g + 0.35 * dt)

        # 3. Magneto ignition availability & effective ignition efficiency
        left_on, right_on = self._active_magnetos(actuators.magneto_switch, faults)
        any_spark = left_on or right_on

        # Single-mag vs dual-mag efficiency & plug fouling impact
        # Dual spark plugs are parallel ignition sources: one healthy plug fires the
        # cylinder at ~91.5% efficiency; the second plug adds the remaining +8.5% dual-flame bonus.
        mag_efficiency = 0.0
        fouling_roughness = 0.0
        eff_l = max(0.12, 1.0 - 0.55 * self.fouling_left)
        eff_r = max(0.12, 1.0 - 0.55 * self.fouling_right)
        if faults.left_mag_partial_fault:
            eff_l *= 0.62
        if faults.right_mag_partial_fault:
            eff_r *= 0.62
        partial_rough_l = 0.30 if faults.left_mag_partial_fault else 0.0
        partial_rough_r = 0.30 if faults.right_mag_partial_fault else 0.0
        if left_on and right_on:
            # True parallel ignition redundancy: a cylinder misfires on BOTH only if
            # BOTH plugs misfire simultaneously; dual-flame bonus occurs when both fire.
            miss_l = 1.0 - eff_l
            miss_r = 1.0 - eff_r
            mag_efficiency = min(
                1.0,
                0.905 * (1.0 - miss_l * miss_r) + 0.095 * (eff_l * eff_r),
            )
            fouling_roughness = max(
                0.18
                * (
                    self.fouling_left * self.fouling_right
                    + 0.35 * max(self.fouling_left, self.fouling_right)
                ),
                0.25 * max(partial_rough_l, partial_rough_r),
            )
        elif left_on:
            # Single left magneto: ~9.5% nominal power drop (~80 RPM drop at 1700 RPM)
            mag_efficiency = 0.905 * eff_l
            fouling_roughness = max(0.55 * self.fouling_left, partial_rough_l)
        elif right_on:
            mag_efficiency = 0.905 * eff_r
            fouling_roughness = max(0.55 * self.fouling_right, partial_rough_r)

        # 4. Carburetor venturi thermodynamics & icing ODE
        u_thr = actuators.throttle
        exhaust_temp_c = max(env.oat_c, _f_to_c(self.egt_f))
        exhaust_temp_k = exhaust_temp_c + 273.15
        # Venturi adiabatic cooling: 15-20 C drop, greatest at partially closed throttle
        venturi_drop_c = 18.0 * (1.0 - 0.35 * u_thr) if self.rpm > 350.0 else 0.0
        carb_heat_rise_c = (
            0.095 * max(0.0, exhaust_temp_c - env.oat_c) if actuators.carb_heat else 0.0
        )
        carb_throat_temp_c = env.oat_c - venturi_drop_c + carb_heat_rise_c

        # Ice accretion peaks when throat is in [-15 C, +2 C] (OAT in [-5 C, +25 C])
        if -18.0 <= carb_throat_temp_c <= 3.0 and self.rpm > 350.0:
            # Smooth bell curve peaking around -5 C throat temp
            f_temp = math.exp(-0.5 * ((carb_throat_temp_c + 5.0) / 6.5) ** 2)
        else:
            f_temp = 0.0

        k_ice = 0.0025
        k_melt = 0.00018
        accretion_rate = (
            k_ice * env.relative_humidity * f_temp * (1.0 - 0.6 * u_thr)
            + (faults.force_carb_icing_rate if self.rpm > 350.0 else 0.0)
        )
        if actuators.carb_heat:
            # Carb heat stops further venturi icing when throat > +3 C and melts existing ice
            if carb_throat_temp_c > 2.0:
                accretion_rate = 0.0
            melt_rate = k_melt * max(40.0, exhaust_temp_k - 273.15)
        else:
            # Natural slow melt if throat well above freezing
            melt_rate = 0.005 * max(0.0, carb_throat_temp_c - 4.0) if self.carb_ice_fraction > 0 else 0.0

        dm_ice_dt = accretion_rate - melt_rate
        prev_ice = self.carb_ice_fraction
        self.carb_ice_fraction = max(0.0, min(1.0, self.carb_ice_fraction + dm_ice_dt * dt))
        actively_melting = (
            actuators.carb_heat
            and prev_ice > 0.02
            and (self.carb_ice_fraction < prev_ice)
        )

        # Effective throttle area constricted by venturi ice
        u_thr_eff = u_thr * (1.0 - 0.72 * self.carb_ice_fraction)
        # Carb heat introduces warmer, less dense unfiltered air (~6.5% power loss -> ~60-75 RPM at 1700)
        carb_heat_density_factor = 0.935 if actuators.carb_heat else 1.0
        # Water ingestion transient during active ice melting
        melt_power_dip = 0.92 if actively_melting else 1.0
        melt_roughness = 0.32 if actively_melting else 0.0
        ice_roughness = 0.20 * self.carb_ice_fraction

        # 5. Priming, flooding & cranking/starting thermodynamics
        # Vaporization efficiency rises with cylinder head & ambient temperature
        cht_c = _f_to_c(self.cht_f)
        t_eff_c = 0.65 * cht_c + 0.35 * env.oat_c
        eta_vap = max(0.18, min(0.75, 0.24 + 0.0085 * t_eff_c))

        # Relative intake airflow during cranking (sub-linear vaporization dilution)
        crank_airflow = max(0.35, 0.85 + 2.55 * u_thr)
        crank_airflow_eff = crank_airflow ** 0.45

        # Vaporized fuel equivalence ratio during cranking:
        # m_vap = eta_vap * m_p + k_carb * m_air * u_mix
        phi_primer = (eta_vap * self.primer_fuel_mass_g) / (3.1 * crank_airflow_eff)
        # Carburetor cranking suction delivers richer charge when engine is warm
        carb_crank_gain = max(0.35, min(0.95, 0.42 + 0.011 * max(0.0, t_eff_c - 10.0)))
        fuel_in_bowl = self._header_fuel_gal > 0.0005
        phi_carb = carb_crank_gain * actuators.mixture if fuel_in_bowl else 0.0
        phi_crank = phi_primer + phi_carb

        phi_lean_limit = 0.65
        phi_rich_limit = 1.55
        cylinders_flooded = phi_crank > phi_rich_limit

        # Purge / evaporation of primer fuel mass
        if self.running:
            # Running engine rapidly consumes residual intake fuel
            self.primer_fuel_mass_g = max(
                0.0, self.primer_fuel_mass_g * math.exp(-0.90 * dt)
            )
        elif elec.starter_engaged or self.rpm > 120.0:
            # Closed-throttle full-rich cranking clears wet cylinders very slowly;
            # POH Flooded Start (Throttle FULL OPEN, Mixture ICO) purges smoothly!
            rpm_purge_scale = min(1.35, max(0.6, self.rpm / 170.0))
            purge_rate = (
                0.035 * (1.0 - 0.55 * actuators.mixture)
                + 0.30 * (u_thr ** 1.6) * (1.0 - 0.40 * actuators.mixture)
            ) * rpm_purge_scale
            self.primer_fuel_mass_g = max(
                0.0, self.primer_fuel_mass_g * math.exp(-purge_rate * dt)
            )
        else:
            # Slow natural evaporation while stationary
            self.primer_fuel_mass_g = max(
                0.0, self.primer_fuel_mass_g * math.exp(-(1.0 / 180.0) * dt)
            )

        # 6. Combustion state & torque generation
        # Unlocked primer leaks raw fuel into intake manifold, enriching running mixture
        effective_run_mixture = actuators.mixture
        if not actuators.primer_locked and self.running and tank_feed_ok and actuators.mixture > 0.04:
            effective_run_mixture = min(1.0, actuators.mixture + 0.14)
        mix_power_factor, phi_run = self._mixture_combustion_factor(
            effective_run_mixture, density_ratio
        )
        fuel_starved = not fuel_in_bowl

        audible_firing = False
        combustion_torque = 0.0
        bhp = 0.0
        fuel_flow_gph = 0.0

        if faults.engine_seized:
            self.running = False
            self.rpm = max(0.0, self.rpm - 2500.0 * dt)
        else:
            # Check transition between cranking and self-sustaining running
            if not self.running:
                cranking_fast_enough = self.rpm >= 95.0
                windmill_relight = (
                    self.rpm >= 500.0
                    and any_spark
                    and fuel_in_bowl
                    and mix_power_factor > 0.2
                    and (not cylinders_flooded)
                )
                if windmill_relight:
                    audible_firing = True
                    self.running = True
                    combustion_torque = 55.0 * mag_efficiency * (0.65 + 0.35 * u_thr_eff)
                elif (
                    cranking_fast_enough
                    and any_spark
                    and (phi_lean_limit <= phi_crank <= phi_rich_limit)
                    and (fuel_in_bowl or self.primer_fuel_mass_g > 0.3)
                ):
                    audible_firing = True
                    # Firing pulse accelerates engine past self-sustaining threshold
                    combustion_torque = 55.0 * mag_efficiency * (0.65 + 0.35 * u_thr_eff)
                    if self.rpm >= 360.0 and fuel_in_bowl and mix_power_factor > 0.2:
                        self.running = True
                elif (
                    elec.starter_engaged
                    and cranking_fast_enough
                    and any_spark
                    and cylinders_flooded
                ):
                    # Flooded: cranks wet without firing
                    audible_firing = False
            else:
                # Engine currently running
                can_sustain = (
                    any_spark
                    and (not fuel_starved)
                    and (mix_power_factor > 0.05)
                    and (self.rpm >= 320.0)
                )
                if not can_sustain:
                    self.running = False
                else:
                    audible_firing = True
                    # Lycoming O-320 power curve:
                    # Throttle maps idle (0.0 -> ~8% max torque) to full open (1.0 -> 100%)
                    throttle_curve = 0.072 + 0.928 * (u_thr_eff ** 0.92)
                    # Engine breathing / volumetric efficiency vs RPM
                    rpm_frac = max(0.15, min(1.15, self.rpm / self.RATED_RPM))
                    vol_eff = 0.86 + 0.18 * math.sin(min(1.0, rpm_frac) * math.pi * 0.65)
                    # Friction & pumping losses
                    bhp_raw = (
                        self.MAX_BHP
                        * throttle_curve
                        * density_ratio
                        * vol_eff
                        * mix_power_factor
                        * mag_efficiency
                        * carb_heat_density_factor
                        * melt_power_dip
                        * (rpm_frac ** 0.88)
                    )
                    # Scale so full throttle @ 2700 RPM SL gives 160 BHP
                    bhp = max(0.0, min(self.MAX_BHP * 1.05, bhp_raw * 1.03))
                    # Convert BHP to torque (ft-lbs): Q = 5252 * BHP / RPM
                    combustion_torque = 5252.0 * bhp / max(300.0, self.rpm)

                    # Fuel flow (GPH): ~1.5 GPH idle, ~8.5 GPH cruise (65% power), ~13.5 GPH full power
                    # Adjusted by mixture richness (phi_run)
                    base_gph = 1.15 + 0.076 * bhp
                    richness_scale = max(0.70, min(1.30, 0.82 + 0.18 * phi_run))
                    primer_leak_gph = 0.46 if (not actuators.primer_locked and tank_feed_ok) else 0.0
                    fuel_flow_gph = base_gph * richness_scale + primer_leak_gph

                    # Consume fuel from header line / tanks
                    fuel_used_gal = fuel_flow_gph * (dt / 3600.0)
                    if tank_feed_ok:
                        if left_feed and right_feed:
                            half = 0.5 * fuel_used_gal
                            self.fuel_left_gal = max(0.0, self.fuel_left_gal - half)
                            self.fuel_right_gal = max(0.0, self.fuel_right_gal - half)
                        elif left_feed:
                            self.fuel_left_gal = max(0.0, self.fuel_left_gal - fuel_used_gal)
                        elif right_feed:
                            self.fuel_right_gal = max(0.0, self.fuel_right_gal - fuel_used_gal)
                    else:
                        # Draining remaining fuel in carb bowl / gravity line
                        self._header_fuel_gal = max(0.0, self._header_fuel_gal - fuel_used_gal)

            # 7. Starter torque, propeller load torque & RPM integration
            starter_torque = 0.0
            if elec.starter_engaged and self.rpm < 320.0:
                # Starter spins O-320 at ~160-200 RPM with healthy battery
                starter_torque = 28.0 * elec.starter_power_factor * max(
                    0.0, 1.0 - self.rpm / 320.0
                )

            # Fixed-pitch McCauley prop aerodynamic drag torque (quadratic in RPM)
            # Calibrated so:
            # - throttle=0.0 -> ~680 RPM
            # - throttle=0.14 -> ~1000 RPM
            # - throttle=0.45 -> ~1700 RPM
            # - throttle=1.0 static (TAS=0) -> ~2340 RPM
            # - throttle=1.0 @ 110 KTAS -> ~2660 RPM
            advance_unload = max(0.68, 1.0 - 0.0023 * max(0.0, tas_kt))
            prop_torque = 5.85e-5 * density_ratio * advance_unload * (self.rpm ** 2)
            # Internal mechanical & compression friction
            friction_torque = 4.5 + 0.006 * self.rpm if self.rpm > 5.0 else 0.0

            # Phase 10: Aerodynamic windmilling torque when unpowered and not seized
            v_eas_kt = max(0.0, tas_kt) * math.sqrt(density_ratio)
            windmill_torque = 0.0
            if (not self.running) and v_eas_kt >= 45.0:
                rpm_wm = 13.5 * v_eas_kt
                wm_ramp = min(1.0, (v_eas_kt - 45.0) / 5.0)
                eq_load = (
                    5.85e-5 * density_ratio * advance_unload * (rpm_wm ** 2)
                    + (4.5 + 0.006 * rpm_wm)
                )
                windmill_torque = wm_ramp * eq_load * max(0.0, 1.0 + 0.0018 * (rpm_wm - self.rpm))

            net_torque = combustion_torque + starter_torque + windmill_torque - prop_torque - friction_torque
            # Rotational inertia (prop + crankshaft + flywheel): I_eff ~ 1.6 slug*ft^2
            # d(omega)/dt = net_torque / I_eff => d(RPM)/dt = (60 / 2pi) * net_torque / I_eff
            drpm_dt = (9.5493 / 1.45) * net_torque
            self.rpm = max(0.0, min(3100.0, self.rpm + drpm_dt * dt))

            if self.running and self.rpm < 300.0:
                self.running = False

        # 8. Propeller thrust vs. windmilling disc drag (lbs) for JSBSim 6-DOF integration
        v_eas_kt = max(0.0, tas_kt) * math.sqrt(density_ratio)
        prop_windmilling = (
            (not self.running)
            and (not faults.engine_seized)
            and (self.rpm >= 350.0)
            and (v_eas_kt >= 42.0)
        )
        if prop_windmilling:
            prop_drag_lbs = (
                23.5
                * density_ratio
                * ((max(0.0, tas_kt) / 65.0) ** 2)
                * min(1.15, self.rpm / 880.0)
            )
            thrust_lbs = 0.0
        elif self.running and self.rpm > 50.0:
            v_fps = max(0.0, tas_kt * 1.68781)
            # Simple momentum / blade-element fit for McCauley 75" fixed-pitch prop
            static_thrust = 445.0 * density_ratio * ((self.rpm / 2350.0) ** 2)
            # Thrust decreases with forward speed as blade angle of attack reduces
            speed_factor = max(0.15, 1.0 - 0.0024 * v_fps * (2400.0 / max(800.0, self.rpm)))
            thrust_lbs = max(0.0, static_thrust * speed_factor)
            prop_drag_lbs = 0.0
        else:
            thrust_lbs = 0.0
            prop_drag_lbs = 0.0

        # 9. Spark plug fouling accumulation & high-RPM leaned burnoff ODE
        if self.running:
            if self.rpm < 1050.0 and actuators.mixture > 0.85:
                # Extended low-RPM full-rich ground idling deposits lead/carbon
                # (~8-10 min at 700 RPM full rich reaches > 150 RPM single-mag drop)
                foul_rate = 0.012 * (actuators.mixture - 0.80) * (1.0 - self.rpm / 1100.0)
                self.fouling_left = min(1.0, self.fouling_left + foul_rate * dt)
                self.fouling_right = min(1.0, self.fouling_right + foul_rate * dt)
            elif self.rpm >= 1900.0 and 0.85 <= phi_run <= 1.15:
                # High-RPM leaned plug burnoff (peak EGT region): clears fouling in ~15-25 s
                rpm_bonus = min(1.5, max(0.75, (self.rpm - 1700.0) / 300.0))
                egt_bonus = max(0.5, min(1.3, (self.egt_f - 1050.0) / 250.0))
                burn_rate = 0.055 * rpm_bonus * egt_bonus
                self.fouling_left = max(0.0, self.fouling_left - burn_rate * dt)
                self.fouling_right = max(0.0, self.fouling_right - burn_rate * dt)

        # 10. Coupled thermal ODEs: EGT, CHT, Oil Temp, Oil Pressure
        if self.running:
            # EGT peaks sharply at stoichiometric (phi_run = 1.0)
            power_frac = max(0.05, min(1.1, bhp / self.MAX_BHP))
            peak_egt_f = 980.0 + 500.0 * (power_frac ** 0.65)
            # Symmetric-ish dropoff around phi = 1.0 (rich cools by ~180 F at full rich)
            egt_offset = -520.0 * (phi_run - 1.0) ** 2
            # Single-mag operation actually raises EGT slightly (~40 F) due to slower flame front
            if left_on ^ right_on:
                egt_offset += 40.0
            egt_target_f = max(ambient_f + 120.0, peak_egt_f + egt_offset)
            tau_egt = 3.5
        else:
            egt_target_f = ambient_f
            tau_egt = 25.0
        self.egt_f += ((egt_target_f - self.egt_f) / tau_egt) * dt

        # CHT: heats with power & lean mixture, cools with ram airflow + propwash
        airflow_cooling = 1.0 + 0.012 * max(0.0, tas_kt) + 0.00018 * self.rpm
        if self.running:
            lean_heat = 1.0 + 0.12 * max(0.0, 1.15 - phi_run)
            cht_target_f = ambient_f + (165.0 + 235.0 * (bhp / self.MAX_BHP)) * lean_heat / (
                0.75 + 0.25 * airflow_cooling
            )
            tau_cht = 40.0
        else:
            cht_target_f = ambient_f
            tau_cht = 120.0
        self.cht_f += ((cht_target_f - self.cht_f) / tau_cht) * dt

        # Oil Temp: lags behind CHT
        if self.running:
            oil_temp_target_f = min(
                245.0,
                ambient_f + 0.58 * (self.cht_f - ambient_f) + 25.0 * (bhp / self.MAX_BHP),
            )
            tau_oil = 85.0
        else:
            oil_temp_target_f = ambient_f
            tau_oil = 160.0
        self.oil_temp_f += ((oil_temp_target_f - self.oil_temp_f) / tau_oil) * dt

        # Oil Pressure: gear-driven pump + cold viscosity curve + gallery prime lag
        if faults.oil_pump_failed:
            target_oil_psi = 3.0 * min(1.0, self.rpm / 1000.0)
            self._oil_gallery_prime = 0.0
        elif self.rpm > 150.0:
            # Prime oil galleries over ~3-5 s after startup
            self._oil_gallery_prime = min(1.0, self._oil_gallery_prime + (dt / 3.5))
            rpm_psi_factor = max(0.0, min(1.0, (self.rpm - 120.0) / 850.0))
            # Cold oil is thicker (higher pressure: ~85 psi cold -> ~62 psi warm at 1000+ RPM)
            viscosity_factor = max(0.72, min(1.28, 1.25 - 0.0028 * max(0.0, self.oil_temp_f - 60.0)))
            target_oil_psi = 70.0 * rpm_psi_factor * viscosity_factor * self._oil_gallery_prime
        else:
            self._oil_gallery_prime = max(0.0, self._oil_gallery_prime - dt / 15.0)
            target_oil_psi = 0.0
        self.oil_pressure_psi += ((target_oil_psi - self.oil_pressure_psi) / 1.2) * dt

        # 11. Observable airframe vibration / engine roughness (0..1)
        roughness = 0.0
        if self.running:
            roughness = fouling_roughness + melt_roughness + ice_roughness
            if not actuators.primer_locked:
                roughness += 0.12
            if phi_run < 0.72:
                roughness += 0.25 * (0.72 - phi_run) / 0.10
            roughness = max(0.0, min(1.0, roughness))

        out = EngineOutput(
            running=self.running,
            audible_firing=audible_firing,
            rpm=self.rpm,
            bhp=bhp,
            thrust_lbs=thrust_lbs,
            fuel_left_gal=self.fuel_left_gal,
            fuel_right_gal=self.fuel_right_gal,
            fuel_flow_gph=fuel_flow_gph,
            fuel_starved=fuel_starved,
            primer_fuel_mass_g=self.primer_fuel_mass_g,
            cylinders_flooded=cylinders_flooded,
            carb_ice_fraction=self.carb_ice_fraction,
            carb_throat_temp_c=carb_throat_temp_c,
            fouling_left=self.fouling_left,
            fouling_right=self.fouling_right,
            oil_pressure_psi=self.oil_pressure_psi,
            oil_temp_f=self.oil_temp_f,
            cht_f=self.cht_f,
            egt_f=self.egt_f,
            roughness=roughness,
            exhaust_temp_k=exhaust_temp_k,
            prop_drag_lbs=prop_drag_lbs,
            prop_windmilling=prop_windmilling,
        )
        self.last_output = out
        return out
