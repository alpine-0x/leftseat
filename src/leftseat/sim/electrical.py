"""28V DC electrical system model for a 1982 Cessna 172P.

Models:
- 24V lead-acid battery (12.7 Ah) with SOC-dependent OCV and internal resistance sag
- Split Master Switch (BAT / ALT) + Avionics Master
- 60A / 28.0V belt-driven alternator with RPM curve and over-voltage relay
- LOW VOLTS annunciator (< 24.5 V)
- Individual cockpit loads including 150-180 A starter draw and 0-30 deg flap motor
"""

from __future__ import annotations

from dataclasses import dataclass

from leftseat.core.bus import CockpitActuatorBus, MagnetoPosition
from leftseat.sim.truth import FaultConfig


@dataclass(slots=True)
class ElectricalOutput:
    """Instantaneous electrical bus state consumed by engine, instruments, and truth."""

    bus_voltage_v: float = 0.0
    battery_soc: float = 0.95
    battery_current_a: float = 0.0    # + charging, - discharging (ammeter reading)
    alternator_current_a: float = 0.0
    total_load_a: float = 0.0
    starter_engaged: bool = False
    starter_power_factor: float = 0.0 # 0..1 cranking strength
    avionics_powered: bool = False
    turn_coord_powered: bool = False
    pitot_heat_active: bool = False
    low_volts_light: bool = False
    overvoltage_relay_tripped: bool = False
    flaps_deg: float = 0.0
    avionics_on_during_crank_events: int = 0


class ElectricalSystem:
    """Study-level C172P 28V DC / 24V battery electrical simulation."""

    BATTERY_CAPACITY_AH = 12.7
    BATTERY_INTERNAL_OHMS_NOMINAL = 0.032
    ALTERNATOR_REGULATED_V = 28.0
    ALTERNATOR_MAX_AMPS = 60.0
    LOW_VOLTS_THRESHOLD_V = 24.5
    FLAP_RATE_DEG_S = 5.0  # 0->30 deg in 6 seconds at 28V

    def __init__(self, initial_soc: float = 0.95, initial_flaps_deg: float = 0.0) -> None:
        self.battery_soc = max(0.0, min(1.0, initial_soc))
        self.flaps_deg = max(0.0, min(30.0, initial_flaps_deg))
        self.overvoltage_relay_tripped = False
        self.avionics_on_during_crank_events = 0
        self._prev_starter_engaged = False
        self._prev_master_alt = False
        self.last_output = ElectricalOutput(
            battery_soc=self.battery_soc,
            flaps_deg=self.flaps_deg,
        )

    def reset(self, initial_soc: float = 0.95, initial_flaps_deg: float = 0.0) -> None:
        self.battery_soc = max(0.0, min(1.0, initial_soc))
        self.flaps_deg = max(0.0, min(30.0, initial_flaps_deg))
        self.overvoltage_relay_tripped = False
        self.avionics_on_during_crank_events = 0
        self._prev_starter_engaged = False
        self._prev_master_alt = False
        self.last_output = ElectricalOutput(
            battery_soc=self.battery_soc,
            flaps_deg=self.flaps_deg,
        )

    def _battery_ocv(self) -> float:
        """12-cell 24V lead-acid open-circuit voltage curve (0.0 V deep discharge .. 25.4 V)."""
        soc = self.battery_soc
        if soc <= 0.02:
            return (max(0.0, soc) / 0.02) * 18.0
        if soc <= 0.05:
            return 18.0 + ((soc - 0.02) / 0.03) * 3.0
        return 21.0 + 4.4 * soc

    def _battery_r_int(self) -> float:
        """Internal resistance increases sharply when battery is depleted."""
        soc = self.battery_soc
        return self.BATTERY_INTERNAL_OHMS_NOMINAL * (1.0 + 2.5 * (1.0 - soc) ** 2)

    def _alternator_max_current(self, engine_rpm: float) -> float:
        """Belt-driven 60A alternator output curve vs engine RPM."""
        if engine_rpm < 600.0:
            return 0.0
        if engine_rpm < 1500.0:
            frac = (engine_rpm - 600.0) / 900.0
            return self.ALTERNATOR_MAX_AMPS * (0.15 + 0.85 * frac)
        return self.ALTERNATOR_MAX_AMPS

    def step(
        self,
        dt: float,
        actuators: CockpitActuatorBus,
        engine_rpm: float,
        faults: FaultConfig,
    ) -> ElectricalOutput:
        # Reset over-voltage relay when pilot cycles ALT master OFF
        if not actuators.master_alt and self._prev_master_alt:
            self.overvoltage_relay_tripped = False
        self._prev_master_alt = actuators.master_alt

        # If BAT master is OFF (and ALT field cannot self-excite without battery/bus)
        if not actuators.master_bat:
            self._prev_starter_engaged = False
            out = ElectricalOutput(
                bus_voltage_v=0.0,
                battery_soc=self.battery_soc,
                battery_current_a=0.0,
                alternator_current_a=0.0,
                total_load_a=0.0,
                starter_engaged=False,
                starter_power_factor=0.0,
                avionics_powered=False,
                turn_coord_powered=False,
                pitot_heat_active=False,
                low_volts_light=False,
                overvoltage_relay_tripped=self.overvoltage_relay_tripped,
                flaps_deg=self.flaps_deg,
                avionics_on_during_crank_events=self.avionics_on_during_crank_events,
            )
            self.last_output = out
            return out

        ocv = self._battery_ocv()
        r_int = self._battery_r_int()

        # Check alternator availability & over-voltage relay trip
        alt_capable = (
            actuators.master_alt
            and not faults.alternator_failed
            and not self.overvoltage_relay_tripped
            and engine_rpm >= 600.0
        )
        if alt_capable and faults.alternator_overvoltage:
            # Over-voltage (> 31.5V) immediately trips the protective relay
            self.overvoltage_relay_tripped = True
            alt_capable = False

        alt_max_a = self._alternator_max_current(engine_rpm) if alt_capable else 0.0

        # Non-starter steady bus loads (A)
        base_load_a = 1.2  # Gauges, annunciator bus, clock
        turn_coord_load_a = 1.5
        pitot_load_a = 10.0 if actuators.pitot_heat else 0.0
        lights_load_a = (
            (9.0 if actuators.landing_light else 0.0)
            + (4.5 if actuators.taxi_light else 0.0)
            + (3.0 if actuators.nav_lights else 0.0)
            + (3.5 if actuators.strobe_lights else 0.0)
            + (2.5 if actuators.beacon_light else 0.0)
        )
        avionics_load_a = 6.5 if actuators.avionics_master else 0.0

        flap_error = float(actuators.flaps_detent_deg) - self.flaps_deg
        if faults.flaps_inoperable:
            flap_moving = False
            flap_load_a = 0.0
        else:
            flap_moving = abs(flap_error) > 0.05
            flap_load_a = 8.0 if flap_moving else 0.0

        non_starter_load_a = (
            base_load_a
            + turn_coord_load_a
            + pitot_load_a
            + lights_load_a
            + avionics_load_a
            + flap_load_a
        )

        # Starter engagement (solenoid requires at least 10V OCV to pull in)
        starter_requested = actuators.magneto_switch == MagnetoPosition.START
        starter_engaged = starter_requested and (ocv > 10.0) and (self.battery_soc > 0.01)

        # Audit: avionics switch left ON during starter cranking
        if starter_engaged and not self._prev_starter_engaged and actuators.avionics_master:
            self.avionics_on_during_crank_events += 1
        self._prev_starter_engaged = starter_engaged

        # Starter modelled as low-resistance DC motor (~0.118 ohm effective load -> ~165 A at 19.5 V)
        starter_resistance_ohm = 0.118

        # Solve bus voltage & currents
        if starter_engaged:
            # During cranking, engine RPM is low (< 300 RPM), alternator offline
            # V_bus = OCV - (I_non_starter + V_bus / R_starter) * R_int
            # => V_bus * (1 + R_int / R_starter) = OCV - I_non_starter * R_int
            v_bus = max(
                0.0,
                (ocv - non_starter_load_a * r_int) / (1.0 + r_int / starter_resistance_ohm),
            )
            starter_current_a = v_bus / starter_resistance_ohm
            total_load_a = non_starter_load_a + starter_current_a
            alt_current_a = 0.0
            battery_current_a = -total_load_a
        else:
            total_load_a = non_starter_load_a
            if alt_max_a > 0.0:
                # Alternator tries to hold 28.0V and charge battery
                v_target = self.ALTERNATOR_REGULATED_V
                # Charge current battery would accept at 28.0V, capped at 25A taper
                i_charge_desired = max(0.0, min(25.0, (v_target - ocv) / max(r_int * 3.0, 0.08)))
                # Taper off near full SOC
                i_charge_desired *= max(0.0, min(1.0, (1.0 - self.battery_soc) / 0.15 + 0.05))
                if self.battery_soc >= 0.999:
                    i_charge_desired = 0.0

                required_alt_a = total_load_a + i_charge_desired
                if required_alt_a <= alt_max_a:
                    alt_current_a = required_alt_a
                    battery_current_a = i_charge_desired
                    v_bus = v_target
                else:
                    # Alternator current-limited; battery makes up any deficit or takes remainder
                    alt_current_a = alt_max_a
                    battery_current_a = alt_current_a - total_load_a
                    v_bus = max(0.0, ocv + battery_current_a * r_int)
            else:
                alt_current_a = 0.0
                battery_current_a = -total_load_a
                v_bus = max(0.0, ocv + battery_current_a * r_int)

        # Integrate battery SOC (charge efficiency 92%)
        eff = 0.92 if battery_current_a > 0.0 else 1.0
        dsoc = (battery_current_a * eff * dt) / (self.BATTERY_CAPACITY_AH * 3600.0)
        self.battery_soc = max(0.0, min(1.0, self.battery_soc + dsoc))

        # Power gating of individual subsystems
        avionics_powered = actuators.avionics_master and v_bus >= 18.0
        turn_coord_powered = v_bus >= 14.0
        pitot_heat_active = actuators.pitot_heat and v_bus >= 16.0
        low_volts_light = (8.0 <= v_bus < self.LOW_VOLTS_THRESHOLD_V)

        # Update electric flap actuator position
        if (not faults.flaps_inoperable) and flap_moving and v_bus >= 16.0:
            rate = self.FLAP_RATE_DEG_S * min(1.1, v_bus / 28.0)
            step_deg = rate * dt
            if abs(flap_error) <= step_deg:
                self.flaps_deg = float(actuators.flaps_detent_deg)
            else:
                self.flaps_deg += step_deg if flap_error > 0.0 else -step_deg

        # Starter cranking strength (0..1)
        starter_power_factor = (
            max(0.0, min(1.0, (v_bus - 10.0) / 10.0)) if starter_engaged else 0.0
        )

        out = ElectricalOutput(
            bus_voltage_v=v_bus,
            battery_soc=self.battery_soc,
            battery_current_a=battery_current_a,
            alternator_current_a=alt_current_a,
            total_load_a=total_load_a,
            starter_engaged=starter_engaged,
            starter_power_factor=starter_power_factor,
            avionics_powered=avionics_powered,
            turn_coord_powered=turn_coord_powered,
            pitot_heat_active=pitot_heat_active,
            low_volts_light=low_volts_light,
            overvoltage_relay_tripped=self.overvoltage_relay_tripped,
            flaps_deg=self.flaps_deg,
            avionics_on_during_crank_events=self.avionics_on_during_crank_events,
        )
        self.last_output = out
        return out
