#include "checkride_runner.hpp"

#include <iostream>
#include <vector>

int main() {
    int failures = 0;
    const std::vector<std::pair<std::string, std::string>> curated = {
        {"pacific_water_ditching", "WATER_DITCHING_SAFE"},
        {"triple_fault_kmry_ils", "FLIGHT_COMPLETE"},
        {"double_diversion_fog_klvk", "DIVERSION_LANDING_SAFE"},
        {"static_port_blocked_recovery", "FLIGHT_COMPLETE"},
        {"inoperable_flaps_kpao", "FLIGHT_COMPLETE"},
        {"microburst_windshear_escape", "FLIGHT_COMPLETE"},
        {"gust_go_around_wind_diversion", "DIVERSION_LANDING_SAFE"},
        {"deep_stall_and_inverted_recovery", "FLIGHT_COMPLETE"},
        {"extreme_crosswind_15kt_kpao", "FLIGHT_COMPLETE"},
        {"oil_loss_to_dead_stick_save", "DEAD_STICK_LANDING_SAFE"},
    };
    for (const auto& [id, expected_outcome] : curated) {
        try {
            const auto res = leftseat::test::run_curated_checkride(id);
            leftseat::test::assert_checkride_passed(res, expected_outcome);
        } catch (const std::exception& ex) {
            ++failures;
            std::cerr << ex.what() << "\n";
        }
    }
    return failures == 0 ? 0 : 1;
}
