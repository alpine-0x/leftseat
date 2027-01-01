#include "leftseat/sim/electrical.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::sim {

ElectricalSystem::ElectricalSystem(
    double initial_soc, double initial_flaps_deg, double ambient_oat_c) {
    reset(initial_soc, initial_flaps_deg, ambient_oat_c);
}

void ElectricalSystem::reset(
    double initial_soc, double initial_flaps_deg, double ambient_oat_c) {
    battery_soc_ = std::clamp(initial_soc, 0.0, 1.0);
    battery_temp_c_ = std::clamp(ambient_oat_c, -45.0, 65.0);
    flaps_deg_ = std::clamp(initial_flaps_deg, 0.0, 30.0);
    overvoltage_relay_tripped_ = false;
    avionics_on_during_crank_events_ = 0;
    prev_starter_engaged_ = false;
    prev_master_alt_ = false;
    last_output_ = ElectricalOutput{};
    last_output_.battery_soc = battery_soc_;
    last_output_.flaps_deg = flaps_deg_;
}

double ElectricalSystem::battery_ocv() const noexcept {
    const double soc = battery_soc_;
    if (soc <= 0.02) {
        return (std::max(0.0, soc) / 0.02) * 18.0;
    }
    if (soc <= 0.05) {
        return 18.0 + ((soc - 0.02) / 0.03) * 3.0;
    }
    return 21.0 + 4.4 * soc;
}

double ElectricalSystem::temp_resistance_factor() const noexcept {
    if (battery_temp_c_ < 10.0) {
        const double d = 15.0 - battery_temp_c_;
        return 1.0 + 0.032 * d + 0.0006 * d * d;
    }
    if (battery_temp_c_ <= 30.0) {
        return 1.0;
    }
    return std::max(0.88, 1.0 - 0.004 * (battery_temp_c_ - 30.0));
}

double ElectricalSystem::battery_r_int() const noexcept {
    const double soc = battery_soc_;
    const double d = 1.0 - soc;
    return BATTERY_INTERNAL_OHMS_NOMINAL * (1.0 + 2.5 * d * d) * temp_resistance_factor();
}

double ElectricalSystem::alternator_max_current(double engine_rpm) const noexcept {
    if (engine_rpm < 600.0) {
        return 0.0;
    }
    if (engine_rpm < 1500.0) {
        const double frac = (engine_rpm - 600.0) / 900.0;
        return ALTERNATOR_MAX_AMPS * (0.15 + 0.85 * frac);
    }
    return ALTERNATOR_MAX_AMPS;
}

ElectricalOutput ElectricalSystem::step(
    double dt,
    const CockpitActuatorBus_t& actuators,
    double engine_rpm,
    const FaultConfig& faults,
    double ambient_oat_c) {
    const double cowl_ambient_c =
        std::clamp(ambient_oat_c + ((engine_rpm > 500.0) ? 8.0 : 0.0), -45.0, 75.0);
    battery_temp_c_ += ((cowl_ambient_c - battery_temp_c_) / 900.0) * std::max(0.0, dt);
    const bool master_alt = actuators.master_alt != 0;
    const bool master_bat = actuators.master_bat != 0;
    const bool avionics_master = actuators.avionics_master != 0;
    const bool pitot_heat = actuators.pitot_heat != 0;

    if (!master_alt && prev_master_alt_) {
        overvoltage_relay_tripped_ = false;
    }
    prev_master_alt_ = master_alt;

    if (!master_bat) {
        prev_starter_engaged_ = false;
        ElectricalOutput out{};
        out.bus_voltage_v = 0.0;
        out.battery_soc = battery_soc_;
        out.overvoltage_relay_tripped = overvoltage_relay_tripped_;
        out.flaps_deg = flaps_deg_;
        out.avionics_on_during_crank_events = avionics_on_during_crank_events_;
        last_output_ = out;
        return out;
    }

    const double ocv = battery_ocv();
    const double r_int = battery_r_int();

    bool alt_capable =
        master_alt && !faults.alternator_failed && !overvoltage_relay_tripped_ && engine_rpm >= 600.0;
    if (alt_capable && faults.alternator_overvoltage) {
        overvoltage_relay_tripped_ = true;
        alt_capable = false;
    }

    const double alt_max_a = alt_capable ? alternator_max_current(engine_rpm) : 0.0;

    constexpr double base_load_a = 1.2;
    constexpr double turn_coord_load_a = 1.5;
    const double pitot_load_a = pitot_heat ? 10.0 : 0.0;
    const double lights_load_a =
        (actuators.landing_light ? 9.0 : 0.0) +
        (actuators.taxi_light ? 4.5 : 0.0) +
        (actuators.nav_lights ? 3.0 : 0.0) +
        (actuators.strobe_lights ? 3.5 : 0.0) +
        (actuators.beacon_light ? 2.5 : 0.0);
    const double avionics_load_a = avionics_master ? 6.5 : 0.0;

    const double flap_error = static_cast<double>(actuators.flaps_detent_deg) - flaps_deg_;
    bool flap_moving = false;
    double flap_load_a = 0.0;
    if (!faults.flaps_inoperable) {
        flap_moving = std::abs(flap_error) > 0.05;
        flap_load_a = flap_moving ? 8.0 : 0.0;
    }

    const double non_starter_load_a =
        base_load_a + turn_coord_load_a + pitot_load_a + lights_load_a + avionics_load_a + flap_load_a;

    const bool starter_requested = (actuators.magneto_switch == MAG_START);
    const bool starter_engaged = starter_requested && (ocv > 10.0) && (battery_soc_ > 0.01);

    if (starter_engaged && !prev_starter_engaged_ && avionics_master) {
        ++avionics_on_during_crank_events_;
    }
    prev_starter_engaged_ = starter_engaged;

    constexpr double starter_resistance_ohm = 0.118;

    double v_bus = 0.0;
    double total_load_a = 0.0;
    double alt_current_a = 0.0;
    double battery_current_a = 0.0;

    if (starter_engaged) {
        v_bus = std::max(
            0.0,
            (ocv - non_starter_load_a * r_int) / (1.0 + r_int / starter_resistance_ohm));
        const double starter_current_a = v_bus / starter_resistance_ohm;
        total_load_a = non_starter_load_a + starter_current_a;
        alt_current_a = 0.0;
        battery_current_a = -total_load_a;
    } else {
        total_load_a = non_starter_load_a;
        if (alt_max_a > 0.0) {
            constexpr double v_target = ALTERNATOR_REGULATED_V;
            double i_charge_desired =
                std::clamp((v_target - ocv) / std::max(r_int * 3.0, 0.08), 0.0, 25.0);
            i_charge_desired *= std::clamp((1.0 - battery_soc_) / 0.15 + 0.05, 0.0, 1.0);
            if (battery_soc_ >= 0.999) {
                i_charge_desired = 0.0;
            }
            const double required_alt_a = total_load_a + i_charge_desired;
            if (required_alt_a <= alt_max_a) {
                alt_current_a = required_alt_a;
                battery_current_a = i_charge_desired;
                v_bus = v_target;
            } else {
                alt_current_a = alt_max_a;
                battery_current_a = alt_current_a - total_load_a;
                v_bus = std::max(0.0, ocv + battery_current_a * r_int);
            }
        } else {
            alt_current_a = 0.0;
            battery_current_a = -total_load_a;
            v_bus = std::max(0.0, ocv + battery_current_a * r_int);
        }
    }

    const double k_r = temp_resistance_factor();
    const double eff_cap_ah =
        (battery_current_a < 0.0)
            ? (BATTERY_CAPACITY_AH / std::clamp(std::sqrt(k_r), 0.94, 1.85))
            : BATTERY_CAPACITY_AH;
    const double eff = (battery_current_a > 0.0) ? 0.92 : 1.0;
    const double dsoc = (battery_current_a * eff * dt) / (eff_cap_ah * 3600.0);
    battery_soc_ = std::clamp(battery_soc_ + dsoc, 0.0, 1.0);
    battery_temp_c_ = std::clamp(
        battery_temp_c_ + 0.0012 * (battery_current_a * battery_current_a) * r_int * std::max(0.0, dt),
        -45.0,
        75.0);

    const bool avionics_powered = avionics_master && (v_bus >= 18.0);
    const bool turn_coord_powered = (v_bus >= 14.0);
    const bool pitot_heat_active = pitot_heat && (v_bus >= 16.0);
    const bool low_volts_light = (8.0 <= v_bus && v_bus < LOW_VOLTS_THRESHOLD_V);

    if (!faults.flaps_inoperable && flap_moving && v_bus >= 16.0) {
        const double rate = FLAP_RATE_DEG_S * std::min(1.1, v_bus / 28.0);
        const double step_deg = rate * dt;
        if (std::abs(flap_error) <= step_deg) {
            flaps_deg_ = static_cast<double>(actuators.flaps_detent_deg);
        } else {
            flaps_deg_ += (flap_error > 0.0) ? step_deg : -step_deg;
        }
    }

    const double starter_power_factor =
        starter_engaged ? std::clamp((v_bus - 10.0) / 10.0, 0.0, 1.0) : 0.0;

    ElectricalOutput out{};
    out.bus_voltage_v = v_bus;
    out.battery_soc = battery_soc_;
    out.battery_current_a = battery_current_a;
    out.alternator_current_a = alt_current_a;
    out.total_load_a = total_load_a;
    out.starter_engaged = starter_engaged;
    out.starter_power_factor = starter_power_factor;
    out.avionics_powered = avionics_powered;
    out.turn_coord_powered = turn_coord_powered;
    out.pitot_heat_active = pitot_heat_active;
    out.low_volts_light = low_volts_light;
    out.overvoltage_relay_tripped = overvoltage_relay_tripped_;
    out.flaps_deg = flaps_deg_;
    out.avionics_on_during_crank_events = avionics_on_during_crank_events_;
    last_output_ = out;
    return out;
}

}  // namespace leftseat::sim
