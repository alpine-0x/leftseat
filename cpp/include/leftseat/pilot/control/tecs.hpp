#pragma once

#include "leftseat/fcc/gfc_modes.h"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>

namespace leftseat::pilot::control {

enum class EngineCondition : std::uint8_t {
    OPERATING = 0,
    ENGINE_OUT = 1,
};

enum class TecsPriority : std::uint8_t {
    BALANCED = 0,
    SPEED_PRIORITY = 1,
};

struct TecsLimits {
    double min_vs_fpm = -750.0;
    double max_vs_fpm = 750.0;
    double min_pitch_deg = -8.0;
    double max_pitch_deg = 12.5;
    double min_throttle = 0.0;
    double max_throttle = 1.0;
};

struct TecsTargets {
    double target_ias_kt = 80.0;
    std::optional<double> target_alt_ft = std::nullopt;
    std::optional<double> target_vs_fpm = std::nullopt;
    TecsLimits limits{};
    EngineCondition engine_condition = EngineCondition::OPERATING;
    TecsPriority priority = TecsPriority::BALANCED;
    GfcVerticalMode_t vert_mode_hint = GFC_VERT_NONE;
};

[[nodiscard]] double stall_speed_kias(double flaps_deg) noexcept;

struct TECSOutput {
    double throttle = 0.0;
    double elevator = 0.0;
    double elevator_trim = 0.0;
    double pitch_cmd_deg = 0.0;
    double vs_cmd_fpm = 0.0;
    double effective_target_ias_kt = 0.0;
    bool underspeed_active = false;
};

class TECSController {
public:
    TECSController() = default;

    void reset(
        double initial_throttle = 0.60,
        double initial_pitch_deg = 2.0,
        double initial_trim = 0.0) noexcept;

    TECSOutput step(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        const TecsTargets& targets);

private:
    double thr_int_ = 0.55;
    double pitch_int_deg_ = 2.0;
    double ele_trim_ = 0.0;
    double ele_int_ = 0.0;
    bool initialized_ = false;
};

}  // namespace leftseat::pilot::control
