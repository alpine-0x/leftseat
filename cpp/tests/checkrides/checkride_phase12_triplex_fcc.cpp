#include "checkride_runner.hpp"

#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

int main() {
    int failures = 0;
    using leftseat::chart::MissionOutcome;
    using leftseat::sim::ChaosFaultId;
    // 1. All 3 Phase 12 DAL-A Triplex-FCC / Simplex curated checkrides (indices 27..29)
    try {
        const auto res = leftseat::test::run_curated_checkride("triplex_fcc_lane_a_fault_failover");
        leftseat::test::assert_checkride_passed(res, MissionOutcome::FLIGHT_COMPLETE);
        if (res.final_fcc_redundancy_mode != static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX) ||
            res.final_active_lane == static_cast<uint8_t>(FCC_LANE_A)) {
            throw std::runtime_error("triplex_fcc_lane_a_fault_failover did not remain in DEGRADED_DUPLEX off LANE_A");
        }
    } catch (const std::exception& ex) {
        ++failures;
        std::cerr << ex.what() << "\n";
    }
    try {
        const auto res = leftseat::test::run_curated_checkride("triplex_fcc_dual_fault_simplex_mon");
        leftseat::test::assert_checkride_passed(res, MissionOutcome::SIMPLEX_SAFE_ENVELOPE_ACTIVE);
        if (res.final_fcc_redundancy_mode != static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON) ||
            res.final_active_lane != static_cast<uint8_t>(FCC_LANE_MON_SIMPLEX)) {
            throw std::runtime_error("triplex_fcc_dual_fault_simplex_mon did not promote MON Simplex");
        }
    } catch (const std::exception& ex) {
        ++failures;
        std::cerr << ex.what() << "\n";
    }
    try {
        const auto res = leftseat::test::run_curated_checkride("triplex_adahrs_ssm_voter_recovery");
        leftseat::test::assert_checkride_passed(res, MissionOutcome::FLIGHT_COMPLETE);
        if (res.final_adahrs_health_mask != 0x04u) {
            throw std::runtime_error("triplex_adahrs_ssm_voter_recovery did not isolate ch0+ch1 leaving ch2 (0x04)");
        }
    } catch (const std::exception& ex) {
        ++failures;
        std::cerr << ex.what() << "\n";
    }

    // 2. Live SimSession + PilotSessionAdapter chaos checkrides: fault_fcc_lane_a/b/c + clear_faults
    for (const ChaosFaultId chaos_id :
         {ChaosFaultId::FAULT_FCC_LANE_A, ChaosFaultId::FAULT_FCC_LANE_B, ChaosFaultId::FAULT_FCC_LANE_C}) {
        const std::string chaos(leftseat::sim::chaos_name_from_id(static_cast<std::uint8_t>(chaos_id)));
        try {
            bool injected = false;
            bool verified_duplex = false;
            bool saw_simplex = false;
            bool cleared = false;
            bool recovery_checked = false;
            bool verified_triplex_recovery = false;

            const auto res = leftseat::test::run_live_session_checkride(
                "imc_ksjc_ils",
                600.0,
                [&](leftseat::sim::SimSession& sess, int /*step*/, bool& /*stop*/) {
                    const double t = sess.sim().truth().sim_time_s;
                    const uint8_t mode = sess.last_pilot_telemetry().fcc_redundancy_mode;
                    if (!injected && t >= 4.0) {
                        injected = true;
                        if (!sess.inject_chaos(chaos_id)) {
                            throw std::runtime_error("Failed to inject chaos: " + chaos);
                        }
                    }
                    if (injected && !cleared && t >= 4.25) {
                        if (mode == static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX)) {
                            verified_duplex = true;
                        } else if (mode == static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON)) {
                            saw_simplex = true;
                        }
                    }
                    if (injected && !cleared && t >= 12.0) {
                        cleared = true;
                        sess.clear_faults();
                    }
                    if (cleared && !recovery_checked && t >= 13.0) {
                        recovery_checked = true;
                        verified_triplex_recovery =
                            (mode == static_cast<uint8_t>(FCC_REDUNDANCY_TRIPLEX)) &&
                            (sess.active_faults_mask() == 0u);
                    }
                });

            if (!verified_duplex || saw_simplex || !verified_triplex_recovery) {
                throw std::runtime_error(
                    "Live chaos checkride " + chaos + " failed duplex/triplex cycle: duplex=" +
                    std::to_string(verified_duplex) + " simplex=" + std::to_string(saw_simplex) +
                    " recovery=" + std::to_string(verified_triplex_recovery));
            }
            leftseat::test::assert_checkride_passed(res, MissionOutcome::FLIGHT_COMPLETE);
        } catch (const std::exception& ex) {
            ++failures;
            std::cerr << ex.what() << "\n";
        }
    }
    return failures == 0 ? 0 : 1;
}
