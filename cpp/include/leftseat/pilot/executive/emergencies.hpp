#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/control/glide.hpp"
#include "leftseat/pilot/control/ils.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/executive/blackboard.hpp"
#include "leftseat/pilot/executive/bt.hpp"
#include "leftseat/pilot/planner.hpp"
#include "leftseat/pilot/radio.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <string>

namespace leftseat::pilot::executive {

enum class EngineRestartStage : std::uint8_t {
    INIT = 0,
    WINDMILL_WAIT = 1,
    CRANK = 2,
    VERIFY = 3,
};

enum class AlternatorStage : std::uint8_t {
    NORMAL = 0,
    RESET_OFF = 1,
    RESET_ON = 2,
    VERIFY = 3,
    LOAD_SHED = 4,
};

class EngineRestartChecklistNode : public BTNode {
public:
    explicit EngineRestartChecklistNode(std::string name = "EngineRestartChecklist");

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    EngineRestartStage stage_ = EngineRestartStage::INIT;
    std::optional<double> t0_;
    double ok_s_ = 0.0;
};

class EngineOutEmergencyNode : public BTNode {
public:
    EngineOutEmergencyNode(
        std::string name,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        GlideFootprintSolver& glide_solver,
        const std::map<std::string, chart::Airport>& airports,
        RadioClient* radio = nullptr,
        bool use_atc = false,
        const chart::TerrainGrid* terrain = nullptr);

    [[nodiscard]] bool recovered_via_restart() const noexcept { return recovered_via_restart_; }

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    GlideFootprintSolver& glide_solver_;
    const std::map<std::string, chart::Airport>& airports_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    const chart::TerrainGrid* terrain_ = nullptr;

    bool initialized_ = false;
    bool efato_mode_ = false;
    std::unique_ptr<control::DeadStickGlideController> glide_ctrl_;
    EngineRestartChecklistNode restart_node_;
    bool restart_done_ = false;
    std::optional<GlideCandidate> committed_target_;
    bool securing_flaps_done_ = false;
    bool securing_fuel_mags_done_ = false;
    bool securing_master_done_ = false;
    bool mayday_sent_ = false;
    bool recovered_via_restart_ = false;
};

enum class AtcUsagePolicy : std::uint8_t {
    NONE = 0,
    USE_ATC = 1,
};

enum class PostLandingPolicy : std::uint8_t {
    CONTINUE_TAXI = 0,
    STOP_ON_RUNWAY = 1,
};

class WeatherDiversionAndIlsNode : public BTNode {
public:
    WeatherDiversionAndIlsNode(
        std::string name,
        DiversionPlan diversion,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        const chart::TerrainGrid* terrain = nullptr,
        RadioClient* radio = nullptr,
        AtcUsagePolicy atc_policy = AtcUsagePolicy::NONE,
        PostLandingPolicy post_landing = PostLandingPolicy::STOP_ON_RUNWAY);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

    DiversionPlan diversion;

private:
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    const chart::TerrainGrid* terrain_ = nullptr;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    bool stop_after_landing_ = true;

    bool initialized_ = false;
    std::unique_ptr<control::IlsApproachController> ils_ctrl_;
    bool approach_called_ = false;
    bool final_called_ = false;
    bool altimeter_synced_ = false;
    double stop_s_ = 0.0;
    double dg_sync_t_ = -1000.0;
    double level_unaccel_s_ = 0.0;
};

class AlternatorFailureSupervisor {
public:
    static constexpr double LOW_VOLTS_V = 25.0;
    static constexpr double DETECT_S = 1.5;

    AlternatorFailureSupervisor() = default;

    void reset() noexcept;
    [[nodiscard]] bool load_shed_active() const noexcept {
        return stage_ == AlternatorStage::LOAD_SHED;
    }
    bool update(const EstimatedState& est, PilotBlackboard& bb);

private:
    static void apply_load_shed_mask(const EstimatedState& est, PilotControlState& act) noexcept;

    AlternatorStage stage_ = AlternatorStage::NORMAL;
    double fault_s_ = 0.0;
    double stage_t0_ = 0.0;
    bool reset_attempted_ = false;
};

class AirborneCarbIceSupervisor {
public:
    AirborneCarbIceSupervisor() = default;

    void reset() noexcept;
    [[nodiscard]] bool active() const noexcept { return active_; }
    bool update(const EstimatedState& est, PilotBlackboard& bb);

private:
    double suspect_s_ = 0.0;
    double heat_timer_s_ = 0.0;
    double cooldown_s_ = 0.0;
    bool active_ = false;
};

class FuelBalanceSupervisor {
public:
    static constexpr double START_IMBALANCE_GAL = 2.5;
    static constexpr double STOP_IMBALANCE_GAL = 0.8;
    static constexpr double CRITICAL_LOW_GAL = 1.5;

    FuelBalanceSupervisor() = default;

    void reset() noexcept;
    [[nodiscard]] bool active() const noexcept { return active_side_ != FUEL_SEL_BOTH; }
    bool update(const EstimatedState& est, PilotBlackboard& bb);

private:
    FuelSelector_t active_side_ = FUEL_SEL_BOTH;
    bool isolated_leak_ = false;
};

class AirframeIcingSupervisor {
public:
    AirframeIcingSupervisor(
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        const std::map<std::string, chart::Airport>& airports,
        const chart::TerrainGrid* terrain = nullptr);

    void reset() noexcept;
    [[nodiscard]] std::optional<chart::Airport> consume_warm_diversion_airport();
    [[nodiscard]] bool active() const noexcept { return active_; }
    [[nodiscard]] const std::optional<chart::Airport>& warm_target_airport() const noexcept {
        return warm_target_airport_;
    }
    bool update(const EstimatedState& est, PilotBlackboard& bb, const chart::Airport& destination);

private:
    [[nodiscard]] chart::Airport select_warm_valley_airport(
        const EstimatedState& est, const chart::Airport& destination) const;

    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    const std::map<std::string, chart::Airport>& airports_;
    const chart::TerrainGrid* terrain_ = nullptr;

    bool active_ = false;
    std::optional<chart::Airport> warm_target_airport_;
    std::optional<double> escape_hdg_true_deg_;
    std::optional<chart::Airport> pending_warm_diversion_;
};

class MountainDowndraftSupervisor {
public:
    MountainDowndraftSupervisor(
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        const chart::TerrainGrid* terrain = nullptr) noexcept;

    void reset() noexcept;
    [[nodiscard]] bool active() const noexcept { return active_; }
    bool update(const EstimatedState& est, PilotBlackboard& bb);

private:
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    const chart::TerrainGrid* terrain_ = nullptr;

    bool active_ = false;
    std::optional<double> escape_hdg_deg_;
};

class ThermalManagementSupervisor {
public:
    static constexpr double ACTIVATE_CHT_F = 435.0;
    static constexpr double CLEAR_CHT_F = 405.0;
    static constexpr double ACTIVATE_OIL_F = 220.0;
    static constexpr double CLEAR_OIL_F = 208.0;

    ThermalManagementSupervisor() = default;

    void reset() noexcept;
    [[nodiscard]] bool active() const noexcept { return active_; }
    bool update(const EstimatedState& est, PilotBlackboard& bb);

private:
    bool active_ = false;
};

class ConvectiveWeatherSupervisor {
public:
    ConvectiveWeatherSupervisor(
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        const chart::TerrainGrid* terrain = nullptr) noexcept;

    void reset() noexcept;
    [[nodiscard]] bool active() const noexcept { return core_escape_active_; }
    [[nodiscard]] bool va_mode_active() const noexcept { return va_mode_active_; }
    [[nodiscard]] bool consume_destination_storm_diversion() noexcept;
    bool update(
        const EstimatedState& est,
        PilotBlackboard& bb,
        const chart::Airport& destination);

private:
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    const chart::TerrainGrid* terrain_ = nullptr;

    bool va_mode_active_ = false;
    double va_hold_s_ = 0.0;
    bool core_escape_active_ = false;
    std::optional<double> escape_hdg_true_deg_;
    bool dest_diversion_latched_ = false;
    bool pending_dest_diversion_ = false;
};

}  // namespace leftseat::pilot::executive
