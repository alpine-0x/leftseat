#pragma once

#include "leftseat/pilot/executive/blackboard.hpp"
#include "leftseat/pilot/executive/bt.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace leftseat::pilot::executive {

enum class NormalCrankPhase : std::uint8_t {
    INIT = 0,
    CRANKING = 1,
    VERIFY_RUN = 2,
};

enum class FloodedRecoveryStage : std::uint8_t {
    REST = 0,
    PURGE_CRANK = 1,
    CATCH = 2,
    VERIFY = 3,
};

enum class CarbHeatCheckStage : std::uint8_t {
    INIT = 0,
    HEAT_ON = 1,
    HEAT_OFF_VERIFY = 2,
};

enum class MagnetoCheckStage : std::uint8_t {
    INIT = 0,
    SAMPLE_BASE = 1,
    TEST_RIGHT = 2,
    RECOVER_BOTH_1 = 3,
    TEST_LEFT = 4,
    RECOVER_BOTH_2 = 5,
};

enum class PlugBurnoffStage : std::uint8_t {
    INIT = 0,
    SET_2100 = 1,
    LEAN_TO_PEAK_EGT = 2,
    HOLD_BURN = 3,
    ENRICH_RECOVER = 4,
};

enum class StallFailPolicy : std::uint8_t {
    CONTINUE = 0,
    FAIL_ON_STALL = 1,
};

struct SetTargetRpmSpec {
    double target_rpm = 1700.0;
    double tolerance_rpm = 30.0;
    double hold_s = 1.5;
    double timeout_s = 15.0;
    double min_throttle = 0.0;
    double max_throttle = 0.90;
    StallFailPolicy stall_policy = StallFailPolicy::FAIL_ON_STALL;
};

class SetTargetRpm : public BTNode {
public:
    explicit SetTargetRpm(std::string name, SetTargetRpmSpec spec = {});

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double target_rpm = 1700.0;
    double tolerance_rpm = 30.0;
    double hold_s = 1.5;
    double timeout_s = 15.0;
    double min_throttle = 0.0;
    double max_throttle = 0.90;
    StallFailPolicy stall_policy = StallFailPolicy::FAIL_ON_STALL;

private:
    std::optional<double> start_t_;
    std::optional<double> in_band_since_;
    std::optional<double> stall_since_;
};

class PrimeEngineNode : public BTNode {
public:
    explicit PrimeEngineNode(std::string name = "PrimeEngine", int extra_strokes = 0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    int extra_strokes = 0;

private:
    std::optional<int> target_strokes_;
    int strokes_given_ = 0;
    std::optional<double> last_stroke_t_;
};

class NormalCrankNode : public BTNode {
public:
    explicit NormalCrankNode(std::string name = "NormalCrank", double max_crank_s = 5.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double max_crank_s = 5.0;

private:
    NormalCrankPhase phase_ = NormalCrankPhase::INIT;
    std::optional<double> t0_;
};

class FloodedStartRecoveryNode : public BTNode {
public:
    explicit FloodedStartRecoveryNode(
        std::string name = "FloodedStartRecovery", double max_purge_s = 9.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double max_purge_s = 9.0;

private:
    FloodedRecoveryStage stage_ = FloodedRecoveryStage::REST;
    std::optional<double> t0_;
    int purge_cycles_ = 0;
};

class PostStartOilPressureCheck : public BTNode {
public:
    explicit PostStartOilPressureCheck(
        std::string name = "VerifyOilPressure", double timeout_s = 26.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double timeout_s = 26.0;

private:
    std::optional<double> start_t_;
    std::optional<double> green_since_;
    std::optional<double> stall_since_;
};

class ColdOilWarmupNode : public BTNode {
public:
    explicit ColdOilWarmupNode(
        std::string name = "ColdOilWarmup",
        double min_oil_temp_f = 55.0,
        double max_oil_pressure_psi = 94.0,
        double timeout_s = 120.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double min_oil_temp_f = 55.0;
    double max_oil_pressure_psi = 94.0;
    double timeout_s = 120.0;

private:
    std::optional<double> start_t_;
    std::optional<double> stall_since_;
    bool holding_logged_ = false;
};

class WaitEngineRunningNode : public BTNode {
public:
    WaitEngineRunningNode(std::string name, double duration_s);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double duration_s = 0.0;

private:
    std::optional<double> start_t_;
    std::optional<double> stall_since_;
};

class CarbHeatRunupCheckNode : public BTNode {
public:
    explicit CarbHeatRunupCheckNode(
        std::string name = "CarbHeatCheck", double max_clear_s = 35.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double max_clear_s = 35.0;

private:
    CarbHeatCheckStage stage_ = CarbHeatCheckStage::INIT;
    std::optional<double> t0_;
    double rpm_ema_ = 0.0;
    double rough_ema_ = 0.0;
    double min_ch_rpm_ = 9999.0;
    std::optional<double> stable_since_;
    std::optional<double> rate_sample_t_;
    double rate_sample_rpm_ = 0.0;
    double rpm_rate_s_ = 999.0;
    bool ice_suspected_ = false;
    std::optional<double> stall_since_;
};

class MagnetoRunupCheckNode : public BTNode {
public:
    static constexpr double MAX_DROP_RPM = 125.0;
    static constexpr double MAX_DIFF_RPM = 50.0;

    explicit MagnetoRunupCheckNode(std::string name = "MagnetoCheck");

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    std::optional<Status> check_both_stall(PilotBlackboard& bb, double now, double grace_s);

    MagnetoCheckStage stage_ = MagnetoCheckStage::INIT;
    std::optional<double> t0_;
    double rpm_ema_ = 1700.0;
    double rough_ema_ = 0.0;
    double base_right_rpm_ = 1700.0;
    double base_left_rpm_ = 1700.0;
    double r_rpm_settled_ = 1700.0;
    double l_rpm_settled_ = 1700.0;
    double r_rough_max_ = 0.0;
    double l_rough_max_ = 0.0;
    bool r_dead_ = false;
    bool l_dead_ = false;
    std::optional<double> stall_since_;
};

class PlugBurnoffNode : public BTNode {
public:
    explicit PlugBurnoffNode(
        std::string name = "PlugBurnoff", double burn_duration_s = 20.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double burn_duration_s = 20.0;

private:
    PlugBurnoffStage stage_ = PlugBurnoffStage::INIT;
    std::optional<double> t0_;
    double egt_ema_ = 0.0;
    double rpm_ema_ = 1700.0;
    double peak_egt_ = 0.0;
    double peak_mixture_ = 0.74;
    std::optional<double> last_step_t_;
    std::optional<double> stall_since_;
};

class IdleCheckNode : public BTNode {
public:
    explicit IdleCheckNode(std::string name = "IdleCheck");

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    std::optional<double> t0_;
    std::optional<double> stall_since_;
};

class WaitPropStoppedNode : public BTNode {
public:
    explicit WaitPropStoppedNode(
        std::string name = "MixtureIcoWaitPropStop", double timeout_s = 15.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    double timeout_s = 15.0;

private:
    std::optional<double> t0_;
};

[[nodiscard]] BTNodePtr build_shutdown_tree(std::string name = "ShutdownAndSecure");
[[nodiscard]] BTNodePtr build_cold_start_tree(int extra_prime_strokes = 0);
[[nodiscard]] BTNodePtr build_post_start_tree();
[[nodiscard]] BTNodePtr build_runup_tree();
[[nodiscard]] BTNodePtr build_phase1_ground_mission_tree(
    int extra_prime_strokes = 0,
    bool shutdown_after_runup = false);

}  // namespace leftseat::pilot::executive
