#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <optional>
#include <string>

namespace leftseat::pilot::control {

struct TakeoffStatus {
    std::string subphase;  // "STATIC_POWER", "ROLL", "ROTATE", "GROUND_EFFECT_ACCEL", "CLIMB_VX", "CLIMB_VY", "COMPLETE", "ABORT_ROLL", "ABORTED"
    double cross_m = 0.0;
    double along_m = 0.0;
    double wheel_agl_ft = 0.0;
    double ias_kt = 0.0;
    bool complete = false;
    bool aborted = false;
    std::optional<std::string> abort_reason;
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
        const std::string& field_ops_mode = "NORMAL",
        double weight_scale_factor = 1.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    void reset();

    [[nodiscard]] const std::string& subphase() const noexcept { return subphase_; }
    [[nodiscard]] bool ground_effect_accel_used() const noexcept { return ground_effect_accel_used_; }
    [[nodiscard]] bool static_power_hold_used() const noexcept { return static_power_hold_used_; }

    TakeoffStatus step(const EstimatedState& est, PilotControlState& actuators, double dt);

private:
    [[nodiscard]] std::optional<std::string> detect_roll_anomaly(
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
    std::string field_ops_mode_ = "NORMAL";
    double weight_scale_factor_ = 1.0;
    chart::SurfaceContamination surface_contamination_ = chart::SurfaceContamination::DRY;

    double e1_ = 0.0;
    double n1_ = 0.0;
    double e2_ = 0.0;
    double n2_ = 0.0;

    std::string subphase_ = "ROLL";
    std::optional<double> t_start_;
    std::optional<double> roll_start_t_;
    std::optional<double> airborne_since_;
    double rud_int_ = 0.0;
    double anomaly_s_ = 0.0;
    std::optional<std::string> abort_reason_;
    double abort_stopped_s_ = 0.0;
    bool ground_effect_accel_used_ = false;
    bool static_power_hold_used_ = false;
};

}  // namespace leftseat::pilot::control
