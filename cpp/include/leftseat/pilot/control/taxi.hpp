#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

namespace leftseat::pilot::control {

enum class TaxiStopPolicy : std::uint8_t {
    PASS_THROUGH = 0,
    STOP_AT_END = 1,
};

enum class TaxiSurfaceClass : std::uint8_t {
    PAVED = 0,
    SOFT_UNPAVED = 1,
};

struct TaxiStatus {
    bool arrived = false;
    double remaining_dist_m = 0.0;
    double cross_track_err_m = 0.0;
    double heading_err_deg = 0.0;
    double target_speed_kt = 0.0;
    int active_segment_idx = 0;
};

[[nodiscard]] std::pair<double, double> compute_poh_crosswind_taxi_controls(
    double heading_true_deg,
    double wind_from_true_deg,
    double wind_speed_kt) noexcept;

class StanleyTaxiController {
public:
    static constexpr double STRAIGHT_SPEED_KT = 7.2;
    static constexpr double TURN_SPEED_KT = 2.8;
    static constexpr double HOLD_SHORT_STANDOFF_M = 5.0;
    static constexpr double STOP_TOLERANCE_M = 1.6;
    static constexpr double STOP_SPEED_KT = 0.45;

    StanleyTaxiController(
        const chart::Airport& airport,
        std::vector<chart::AirportNode> route,
        std::optional<double> stop_before_m = std::nullopt,
        double straight_speed_kt = STRAIGHT_SPEED_KT,
        double turn_speed_kt = TURN_SPEED_KT,
        TaxiStopPolicy stop_policy = TaxiStopPolicy::STOP_AT_END,
        TaxiSurfaceClass surface_class = TaxiSurfaceClass::PAVED,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    void reset() noexcept;

    [[nodiscard]] const std::vector<chart::AirportNode>& route() const noexcept { return route_; }
    [[nodiscard]] int active_segment_idx() const noexcept { return seg_idx_; }

    TaxiStatus step(
        const EstimatedState& est,
        PilotControlState& actuators,
        double dt,
        std::optional<double> traffic_speed_cap_kt = std::nullopt);

private:
    [[nodiscard]] static double slew(double prev, double target, double max_rate, double dt) noexcept;
    [[nodiscard]] double remaining_path_distance_m(int seg_idx, double along_m) const noexcept;
    [[nodiscard]] std::pair<double, double> distance_to_next_turn_m(int seg_idx, double along_m) const noexcept;

    const chart::Airport* airport_ = nullptr;
    std::vector<chart::AirportNode> route_;
    double stop_before_m_ = 0.0;
    double straight_speed_kt_ = STRAIGHT_SPEED_KT;
    double turn_speed_kt_ = TURN_SPEED_KT;
    bool stop_at_end_ = true;
    bool soft_surface_ = false;
    chart::SurfaceContamination surface_contamination_ = chart::SurfaceContamination::DRY;

    std::vector<chart::EnuCoord> pts_;
    std::vector<double> seg_lens_;
    std::vector<double> seg_hdgs_;
    std::vector<double> corner_deg_;

    int seg_idx_ = 0;
    double speed_int_ = 0.0;
    std::optional<double> stopped_since_;
    bool started_ = false;
    double prev_rudder_ = 0.0;
    double prev_lbrk_ = 0.0;
    double prev_rbrk_ = 0.0;
};

}  // namespace leftseat::pilot::control
