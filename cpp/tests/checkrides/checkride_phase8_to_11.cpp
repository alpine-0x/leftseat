#include "checkride_runner.hpp"

#include <iostream>
#include <vector>

int main() {
    int failures = 0;
    const std::vector<std::pair<std::string, std::string>> curated = {
        {"sierra_crossing_kpvf_to_ktvl", "FLIGHT_COMPLETE"},
        {"tahoe_alpine_water_ditching", "WATER_DITCHING_SAFE"},
        {"echo_summit_pass_right_teardrop", "FLIGHT_COMPLETE"},
        {"ktvl_rnav_lpv_to_lnav_downgrade", "FLIGHT_COMPLETE"},
        {"kccr_gps_denied_vor_dme_19r", "FLIGHT_COMPLETE"},
        {"khaf_rnav_missed_approach_hold", "MISSED_APPROACH_HOLD_ESTABLISHED"},
        {"sierra_lee_wave_and_ridge_lift", "FLIGHT_COMPLETE"},
        {"freezing_imc_structural_icing_escape", "FLIGHT_COMPLETE"},
        {"o22_columbia_soft_field_turf", "FLIGHT_COMPLETE"},
        {"tracon_multi_sector_vectors_ksjc_ils", "FLIGHT_COMPLETE"},
        {"far91113_enroute_cpa_collision_avoidance", "FLIGHT_COMPLETE"},
        {"ground_taxi_clearance_and_traffic_yield", "FLIGHT_COMPLETE"},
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
