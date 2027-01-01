#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/sim/electrical.hpp"
#include "leftseat/sim/truth.hpp"

#include <utility>

namespace leftseat::sim {

struct EngineOutput {
    bool running = false;
    bool audible_firing = false;
    double rpm = 0.0;
    double bhp = 0.0;
    double thrust_lbs = 0.0;
    double fuel_left_gal = 20.0;
    double fuel_right_gal = 20.0;
    double fuel_flow_gph = 0.0;
    bool fuel_starved = false;
    double primer_fuel_mass_g = 0.0;
    bool cylinders_flooded = false;
    double carb_ice_fraction = 0.0;
    double carb_throat_temp_c = 15.0;
    double fouling_left = 0.0;
    double fouling_right = 0.0;
    double oil_pressure_psi = 0.0;
    double oil_temp_f = 59.0;
    double cht_f = 59.0;
    double egt_f = 59.0;
    double roughness = 0.0;
    double exhaust_temp_k = 300.0;
    double prop_drag_lbs = 0.0;
    bool prop_windmilling = false;
};

class LycomingO320Engine {
public:
    static constexpr double TANK_CAPACITY_GAL = 20.0;
    static constexpr double MAX_BHP = 160.0;
    static constexpr double RATED_RPM = 2700.0;
    static constexpr double IDLE_RPM_NOMINAL = 680.0;
    static constexpr double PRIMER_STROKE_GRAMS = 3.0;
    static constexpr double HEADER_CAPACITY_GAL = 0.012;

    explicit LycomingO320Engine(
        double initial_fuel_left_gal = 20.0,
        double initial_fuel_right_gal = 20.0,
        double ambient_c = 15.0);

    void reset(
        double initial_fuel_left_gal = 20.0,
        double initial_fuel_right_gal = 20.0,
        double ambient_c = 15.0,
        const FaultConfig* faults = nullptr,
        bool warm_start = false);

    void set_airborne_warm_state(double throttle);

    EngineOutput step(
        double dt,
        const CockpitActuatorBus_t& actuators,
        const ElectricalOutput& elec,
        const EnvironmentState& env,
        const FaultConfig& faults,
        double tas_kt = 0.0,
        double air_density_slug_ft3 = 0.0023769,
        double slip_ball_norm = 0.0);

    [[nodiscard]] const EngineOutput& last_output() const noexcept { return last_output_; }
    [[nodiscard]] double rpm() const noexcept { return rpm_; }
    [[nodiscard]] bool running() const noexcept { return running_; }
    [[nodiscard]] double carb_ice_fraction() const noexcept { return carb_ice_fraction_; }
    void set_carb_ice_fraction(double v) noexcept;

private:
    struct TankFeed {
        bool any_feed = false;
        bool left_feed = false;
        bool right_feed = false;
    };

    [[nodiscard]] TankFeed tank_feed_available(uint8_t selector, double slip_ball_norm) const noexcept;
    [[nodiscard]] std::pair<bool, bool> active_magnetos(
        uint8_t mag_pos, const FaultConfig& faults) const noexcept;
    [[nodiscard]] double stoich_mixture_setting(double density_ratio) const noexcept;
    [[nodiscard]] std::pair<double, double> mixture_combustion_factor(
        double mixture_cmd, double density_ratio) const noexcept;

    double fuel_left_gal_ = 20.0;
    double fuel_right_gal_ = 20.0;
    double header_fuel_gal_ = HEADER_CAPACITY_GAL;
    double rpm_ = 0.0;
    bool running_ = false;
    double primer_fuel_mass_g_ = 0.0;
    int last_primer_count_ = 0;
    double carb_ice_fraction_ = 0.0;
    double fouling_left_ = 0.0;
    double fouling_right_ = 0.0;
    double cht_f_ = 59.0;
    double oil_temp_f_ = 59.0;
    double egt_f_ = 59.0;
    double oil_pressure_psi_ = 0.0;
    double oil_gallery_prime_ = 0.0;
    EngineOutput last_output_{};
};

}  // namespace leftseat::sim
