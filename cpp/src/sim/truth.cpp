#include "leftseat/sim/truth.hpp"

namespace leftseat::sim {

FaultConfig::FaultConfig() {
    fcc_fault_injection_bus_init(&fcc_faults);
}

void FaultConfig::clear_faults() {
    alternator_failed = false;
    alternator_overvoltage = false;
    oil_pump_failed = false;
    left_mag_dead = false;
    right_mag_dead = false;
    left_mag_partial_fault = false;
    right_mag_partial_fault = false;
    initial_fouling_left = 0.0;
    initial_fouling_right = 0.0;
    initial_carb_ice = 0.0;
    force_carb_icing_rate = 0.0;
    initial_primer_fuel_g = 0.0;
    engine_seized = false;

    pitot_blocked = false;
    static_port_blocked = false;
    vacuum_pump_failed = false;
    gps_failed = false;
    waas_lpv_degraded = false;

    flaps_inoperable = false;
    elevator_trim_stuck = false;
    stuck_elevator_trim_value.reset();

    initial_airframe_ice = 0.0;
    force_airframe_icing_rate = 0.0;
    fuel_leak_side.reset();
    fuel_leak_rate_gph = 0.0;
    force_surface_contamination.reset();

    fcc_fault_injection_bus_init(&fcc_faults);
}

}  // namespace leftseat::sim
