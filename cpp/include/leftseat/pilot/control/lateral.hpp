#pragma once

#include "leftseat/fcc/gfc_modes.h"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <optional>
#include <utility>

namespace leftseat::pilot::control {

struct LateralOutput {
    double bank_cmd_deg = 0.0;
    double aileron = 0.0;
    double rudder = 0.0;
    double cross_track_m = 0.0;
    double along_m = 0.0;
    double eta_deg = 0.0;
};

class L1LateralController {
public:
    L1LateralController() = default;

    void reset() noexcept;

    std::pair<double, double> apply_bank_and_yaw(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        double bank_cmd_deg,
        double max_bank_deg = 25.0,
        std::optional<double> rudder_override = std::nullopt,
        GfcLateralMode_t lat_mode_hint = GFC_LAT_ROL);

    LateralOutput track_heading(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        double target_heading_true_deg,
        bool use_track = true,
        double max_bank_deg = 25.0,
        GfcLateralMode_t lat_mode_hint = GFC_LAT_HDG);

    LateralOutput track_line(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        double e1,
        double n1,
        double e2,
        double n2,
        double l1_period_s = 19.0,
        double l1_damping = 0.88,
        double min_l1_m = 130.0,
        double max_bank_deg = 22.0,
        GfcLateralMode_t lat_mode_hint = GFC_LAT_NAV);

private:
    double roll_int_ = 0.0;
    double yaw_int_ = 0.0;
};

}  // namespace leftseat::pilot::control
