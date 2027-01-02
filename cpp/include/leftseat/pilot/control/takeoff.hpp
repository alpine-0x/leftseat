#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace leftseat::pilot::control {

enum class TakeoffSubphase : std::uint8_t {
    STATIC_POWER = 0,
    ROLL = 1,
    ROTATE = 2,
    GROUND_EFFECT_ACCEL = 3,
    CLIMB_VX = 4,
    CLIMB_VY = 5,
    COMPLETE = 6,
    ABORT_ROLL = 7,
    ABORTED = 8,
};

enum class TakeoffAbortReason : std::uint8_t {
    NONE = 0,
    ENGINE_POWER_LOSS = 1,
    ENGINE_ROUGHNESS = 2,
    LOW_OIL_PRESSURE = 3,
    INSUFFICIENT_ACCEL = 4,
    CONTAMINATED_DRAG = 5,
};

[[nodiscard]] inline const char* to_string(TakeoffSubphase sub) noexcept {
    switch (sub) {
    case TakeoffSubphase::STATIC_POWER:
        return "STATIC_POWER";
    case TakeoffSubphase::ROLL:
        return "ROLL";
    case TakeoffSubphase::ROTATE:
        return "ROTATE";
    case TakeoffSubphase::GROUND_EFFECT_ACCEL:
        return "GROUND_EFFECT_ACCEL";
    case TakeoffSubphase::CLIMB_VX:
        return "CLIMB_VX";
    case TakeoffSubphase::CLIMB_VY:
        return "CLIMB_VY";
    case TakeoffSubphase::COMPLETE:
        return "COMPLETE";
    case TakeoffSubphase::ABORT_ROLL:
        return "ABORT_ROLL";
    case TakeoffSubphase::ABORTED:
        return "ABORTED";
    }
    return "ROLL";
}

[[nodiscard]] inline const char* to_string(TakeoffAbortReason reason) noexcept {
    switch (reason) {
    case TakeoffAbortReason::NONE:
        return "NONE";
    case TakeoffAbortReason::ENGINE_POWER_LOSS:
        return "ENGINE_POWER_LOSS";
    case TakeoffAbortReason::ENGINE_ROUGHNESS:
        return "ENGINE_ROUGHNESS";
    case TakeoffAbortReason::LOW_OIL_PRESSURE:
        return "LOW_OIL_PRESSURE";
    case TakeoffAbortReason::INSUFFICIENT_ACCEL:
        return "INSUFFICIENT_ACCEL";
    case TakeoffAbortReason::CONTAMINATED_DRAG:
        return "CONTAMINATED_DRAG";
    }
    return "NONE";
}

struct TakeoffStatus {
    TakeoffSubphase subphase = TakeoffSubphase::ROLL;
    double cross_m = 0.0;
    double along_m = 0.0;
    double wheel_agl_ft = 0.0;
    double ias_kt = 0.0;
    bool complete = false;
    bool aborted = false;
    std::optional<TakeoffAbortReason> abort_reason;
};

class TakeoffController {
public:
    static constexpr double VR_KIAS = 55.0;
    static constexpr double VX_KIAS = 60.0;
    static constexpr double VY_KIAS = 76.0;
    static constexpr double OBSTACLE_CLEAR_FT = 50.0;

    TakeoffController(
        const chart::Airport& airport,
        const std::string& runway_end_id,
        TECSController& tecs,
        L1LateralController& lateral,
        double handoff_agl_ft = 400.0,
        double takeoff_mixture = 1.0,
        double obstacle_clearance_agl_ft = 50.0,
        chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::NORMAL,
        double weight_scale_factor = 1.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    void reset();

    [[nodiscard]] TakeoffSubphase subphase() const noexcept { return subphase_; }
    [[nodiscard]] chart::FieldOpsMode field_ops_mode() const noexcept { return field_ops_mode_; }
    [[nodiscard]] bool ground_effect_accel_used() const noexcept { return ground_effect_accel_used_; }
    [[nodiscard]] bool static_power_hold_used() const noexcept { return static_power_hold_used_; }

    TakeoffStatus step(const EstimatedState& est, PilotControlState& actuators, double dt);

private:
    [[nodiscard]] std::optional<TakeoffAbortReason> detect_roll_anomaly(
        const EstimatedState& est, double elapsed, double along_m) const;

    chart::Airport airport_;
    std::string runway_end_id_;
    chart::Runway runway_;
    chart::RunwayThreshold thr_;
    chart::RunwayThreshold opp_;
    TECSController* tecs_ = nullptr;
    L1LateralController* lateral_ = nullptr;
    double handoff_agl_ft_ = 400.0;
    double takeoff_mixture_ = 1.0;
    double obstacle_clearance_agl_ft_ = 50.0;
    chart::FieldOpsMode field_ops_mode_ = chart::FieldOpsMode::NORMAL;
    double weight_scale_factor_ = 1.0;
    chart::SurfaceContamination surface_contamination_ = chart::SurfaceContamination::DRY;

    double e1_ = 0.0;
    double n1_ = 0.0;
    double e2_ = 0.0;
    double n2_ = 0.0;

    TakeoffSubphase subphase_ = TakeoffSubphase::ROLL;
    std::optional<double> t_start_;
    std::optional<double> roll_start_t_;
    std::optional<double> airborne_since_;
    double rud_int_ = 0.0;
    double anomaly_s_ = 0.0;
    std::optional<TakeoffAbortReason> abort_reason_;
    double abort_stopped_s_ = 0.0;
    bool ground_effect_accel_used_ = false;
    bool static_power_hold_used_ = false;
};

}  // namespace leftseat::pilot::control
