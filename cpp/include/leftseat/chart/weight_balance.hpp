#pragma once

#include <array>
#include <optional>
#include <string>

namespace leftseat::chart {

inline constexpr double LBS_PER_GAL_AVGAS = 6.0;
inline constexpr double BASELINE_GROSS_WEIGHT_LBS = 1920.0;

inline constexpr double MAX_GROSS_NORMAL_LBS = 2400.0;
inline constexpr double MAX_GROSS_UTILITY_LBS = 2100.0;
inline constexpr double MAX_BAGGAGE_LBS = 120.0;
inline constexpr double AFT_CG_LIMIT_NORMAL_IN = 47.3;
inline constexpr double AFT_CG_LIMIT_UTILITY_IN = 40.5;
inline constexpr double FWD_CG_BASE_IN = 35.0;
inline constexpr double FWD_CG_BASE_WT_LBS = 1950.0;
inline constexpr double FWD_CG_MAX_IN = 38.5;

inline constexpr double STATION_EMPTY_X_IN = 41.0;
inline constexpr double STATION_FRONT_X_IN = 36.0;
inline constexpr double STATION_REAR_X_IN = 70.0;
inline constexpr double STATION_BAGGAGE_X_IN = 95.0;
inline constexpr double STATION_FUEL_X_IN = 56.0;

inline constexpr double STATION_LEFT_SEAT_Y_IN = -14.0;
inline constexpr double STATION_RIGHT_SEAT_Y_IN = 14.0;
inline constexpr double STATION_FUEL_LEFT_Y_IN = -112.0;
inline constexpr double STATION_FUEL_RIGHT_Y_IN = 112.0;

[[nodiscard]] double forward_cg_limit_in(double gross_weight_lbs) noexcept;

struct WeightAndBalanceReport {
    double gross_weight_lbs = 0.0;
    double cg_x_in = STATION_EMPTY_X_IN;
    double cg_y_in = 0.0;
    double forward_limit_in = FWD_CG_BASE_IN;
    double aft_limit_in = AFT_CG_LIMIT_NORMAL_IN;
    bool within_normal_envelope = false;
    bool within_utility_envelope = false;
    std::optional<std::string> violation_reason;
    double speed_scale_factor = 1.0;
};

struct WeightAndBalanceConfig {
    double empty_weight_lbs = 1500.0;
    double empty_cg_x_in = STATION_EMPTY_X_IN;
    double pilot_lbs = 180.0;
    double copilot_lbs = 0.0;
    double rear_left_pax_lbs = 0.0;
    double rear_right_pax_lbs = 0.0;
    double baggage_lbs = 0.0;

    [[nodiscard]] std::array<double, 5> pointmass_weights_lbs() const noexcept;

    [[nodiscard]] WeightAndBalanceReport evaluate(
        double fuel_left_gal = 20.0,
        double fuel_right_gal = 20.0) const;
};

[[nodiscard]] WeightAndBalanceReport compute_wb(
    const WeightAndBalanceConfig& cfg,
    double fuel_left_gal = 20.0,
    double fuel_right_gal = 20.0);

}  // namespace leftseat::chart
