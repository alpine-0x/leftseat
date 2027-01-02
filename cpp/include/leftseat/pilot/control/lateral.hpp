#pragma once

#include "leftseat/chart/geo.hpp"
#include "leftseat/fcc/gfc_modes.h"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <utility>

namespace leftseat::pilot::control {

enum class HeadingReference : std::uint8_t {
    HEADING = 0,
    GROUND_TRACK = 1,
};

struct L1TrackParams {
    double l1_period_s = 19.0;
    double l1_damping = 0.88;
    double min_l1_m = 130.0;
    double max_bank_deg = 22.0;
    GfcLateralMode_t lat_mode_hint = GFC_LAT_NAV;
};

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
        HeadingReference ref = HeadingReference::GROUND_TRACK,
        double max_bank_deg = 25.0,
        GfcLateralMode_t lat_mode_hint = GFC_LAT_HDG);

    LateralOutput track_line(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        const chart::EnuSegment& seg,
        const L1TrackParams& params = {});

private:
    double roll_int_ = 0.0;
    double yaw_int_ = 0.0;
};

}  // namespace leftseat::pilot::control
