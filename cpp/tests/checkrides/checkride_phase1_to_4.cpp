#include "checkride_runner.hpp"

#include <iostream>
#include <vector>

int main() {
    int failures = 0;
    using leftseat::chart::MissionOutcome;
    const std::vector<std::pair<std::string, MissionOutcome>> curated = {
        {"nominal_kpao_khaf_xc", MissionOutcome::FLIGHT_COMPLETE},
        {"efato_kpao_save", MissionOutcome::EFATO_LANDING_SAFE},
        {"imc_vacuum_out_ksjc_ils", MissionOutcome::FLIGHT_COMPLETE},
        {"carb_ice_fouled_mag_runbook", MissionOutcome::FLIGHT_COMPLETE},
        {"dead_stick_ksjc_runway", MissionOutcome::DEAD_STICK_LANDING_SAFE},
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
    for (const char* live_id : {"kpao_gate_to_gate", "ktvl_high_da"}) {
        try {
            const auto res = leftseat::test::run_live_session_checkride(live_id, 1500.0);
            leftseat::test::assert_checkride_passed(res, MissionOutcome::FLIGHT_COMPLETE);
        } catch (const std::exception& ex) {
            ++failures;
            std::cerr << ex.what() << "\n";
        }
    }
    return failures == 0 ? 0 : 1;
}
