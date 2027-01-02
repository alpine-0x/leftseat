#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/sim/truth.hpp"

namespace leftseat::sim {

struct FuelTankPair {
    double left_gal = 20.0;
    double right_gal = 20.0;
};

struct ElectricalOutput {
    double bus_voltage_v = 0.0;
    double battery_soc = 0.95;
    double battery_current_a = 0.0;
    double alternator_current_a = 0.0;
    double total_load_a = 0.0;
    bool starter_engaged = false;
    double starter_power_factor = 0.0;
    bool avionics_powered = false;
    bool turn_coord_powered = false;
    bool pitot_heat_active = false;
    bool low_volts_light = false;
    bool overvoltage_relay_tripped = false;
    double flaps_deg = 0.0;
    int avionics_on_during_crank_events = 0;
};

class ElectricalSystem {
public:
    static constexpr double BATTERY_CAPACITY_AH = 12.7;
    static constexpr double BATTERY_INTERNAL_OHMS_NOMINAL = 0.032;
    static constexpr double ALTERNATOR_REGULATED_V = 28.0;
    static constexpr double ALTERNATOR_MAX_AMPS = 60.0;
    static constexpr double LOW_VOLTS_THRESHOLD_V = 24.5;
    static constexpr double FLAP_RATE_DEG_S = 5.0;

    explicit ElectricalSystem(
        double initial_soc = 0.95,
        double initial_flaps_deg = 0.0,
        double ambient_oat_c = 15.0);

    void reset(
        double initial_soc = 0.95,
        double initial_flaps_deg = 0.0,
        double ambient_oat_c = 15.0);

    ElectricalOutput step(
        double dt,
        const CockpitActuatorBus_t& actuators,
        double engine_rpm,
        const FaultConfig& faults,
        double ambient_oat_c = 15.0);

    [[nodiscard]] const ElectricalOutput& last_output() const noexcept { return last_output_; }
    [[nodiscard]] double battery_soc() const noexcept { return battery_soc_; }
    [[nodiscard]] double battery_temp_c() const noexcept { return battery_temp_c_; }
    [[nodiscard]] double flaps_deg() const noexcept { return flaps_deg_; }

private:
    [[nodiscard]] double battery_ocv() const noexcept;
    [[nodiscard]] double temp_resistance_factor() const noexcept;
    [[nodiscard]] double battery_r_int() const noexcept;
    [[nodiscard]] double alternator_max_current(double engine_rpm) const noexcept;

    double battery_soc_ = 0.95;
    double battery_temp_c_ = 15.0;
    double flaps_deg_ = 0.0;
    bool overvoltage_relay_tripped_ = false;
    int avionics_on_during_crank_events_ = 0;
    bool prev_starter_engaged_ = false;
    bool prev_master_alt_ = false;
    ElectricalOutput last_output_{};
};

}  // namespace leftseat::sim
