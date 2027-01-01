#include "leftseat/chart/weight_balance.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

namespace leftseat::chart {

double forward_cg_limit_in(double gross_weight_lbs) noexcept {
    if (gross_weight_lbs <= FWD_CG_BASE_WT_LBS) {
        return FWD_CG_BASE_IN;
    }
    constexpr double slope =
        (FWD_CG_MAX_IN - FWD_CG_BASE_IN) / (MAX_GROSS_NORMAL_LBS - FWD_CG_BASE_WT_LBS);
    return FWD_CG_BASE_IN + slope * (gross_weight_lbs - FWD_CG_BASE_WT_LBS);
}

std::array<double, 5> WeightAndBalanceConfig::pointmass_weights_lbs() const noexcept {
    return {
        std::max(0.0, pilot_lbs),
        std::max(0.0, copilot_lbs),
        std::max(0.0, rear_left_pax_lbs),
        std::max(0.0, rear_right_pax_lbs),
        std::max(0.0, baggage_lbs),
    };
}

WeightAndBalanceReport WeightAndBalanceConfig::evaluate(
    double fuel_left_gal, double fuel_right_gal) const {
    const double w_empty = std::max(0.0, empty_weight_lbs);
    const auto wts = pointmass_weights_lbs();
    const double w_pilot = wts[0];
    const double w_copilot = wts[1];
    const double w_rl = wts[2];
    const double w_rr = wts[3];
    const double w_bag = wts[4];
    const double w_fl = std::max(0.0, fuel_left_gal) * LBS_PER_GAL_AVGAS;
    const double w_fr = std::max(0.0, fuel_right_gal) * LBS_PER_GAL_AVGAS;

    const double gross = w_empty + w_pilot + w_copilot + w_rl + w_rr + w_bag + w_fl + w_fr;
    if (gross <= 1e-6) {
        WeightAndBalanceReport rpt;
        rpt.gross_weight_lbs = 0.0;
        rpt.cg_x_in = empty_cg_x_in;
        rpt.cg_y_in = 0.0;
        rpt.forward_limit_in = FWD_CG_BASE_IN;
        rpt.aft_limit_in = AFT_CG_LIMIT_NORMAL_IN;
        rpt.within_normal_envelope = false;
        rpt.within_utility_envelope = false;
        rpt.violation_reason = std::string("INVALID_ZERO_GROSS_WEIGHT");
        rpt.speed_scale_factor = 1.0;
        return rpt;
    }

    const double moment_x = w_empty * empty_cg_x_in
        + (w_pilot + w_copilot) * STATION_FRONT_X_IN
        + (w_rl + w_rr) * STATION_REAR_X_IN
        + w_bag * STATION_BAGGAGE_X_IN
        + (w_fl + w_fr) * STATION_FUEL_X_IN;

    const double moment_y = w_pilot * STATION_LEFT_SEAT_Y_IN
        + w_copilot * STATION_RIGHT_SEAT_Y_IN
        + w_rl * STATION_LEFT_SEAT_Y_IN
        + w_rr * STATION_RIGHT_SEAT_Y_IN
        + w_fl * STATION_FUEL_LEFT_Y_IN
        + w_fr * STATION_FUEL_RIGHT_Y_IN;

    const double cg_x = moment_x / gross;
    const double cg_y = moment_y / gross;
    const double fwd_lim = forward_cg_limit_in(gross);
    const double aft_lim = AFT_CG_LIMIT_NORMAL_IN;

    std::vector<std::string> reasons;
    char buf[96];
    if (gross > MAX_GROSS_NORMAL_LBS + 1e-6) {
        (void)std::snprintf(buf, sizeof(buf), "OVERWEIGHT_%.0f_GT_%.0fLBS", gross, MAX_GROSS_NORMAL_LBS);
        reasons.emplace_back(buf);
    }
    if (w_bag > MAX_BAGGAGE_LBS + 1e-6) {
        (void)std::snprintf(buf, sizeof(buf), "BAGGAGE_EXCEEDED_%.0f_GT_%.0fLBS", w_bag, MAX_BAGGAGE_LBS);
        reasons.emplace_back(buf);
    }
    if (cg_x < fwd_lim - 1e-6) {
        (void)std::snprintf(buf, sizeof(buf), "CG_FORWARD_%.2f_LT_%.2fIN", cg_x, fwd_lim);
        reasons.emplace_back(buf);
    }
    if (cg_x > aft_lim + 1e-6) {
        (void)std::snprintf(buf, sizeof(buf), "CG_AFT_%.2f_GT_%.2fIN", cg_x, aft_lim);
        reasons.emplace_back(buf);
    }

    std::optional<std::string> violation;
    if (!reasons.empty()) {
        std::string joined;
        for (std::size_t i = 0; i < reasons.size(); ++i) {
            if (i > 0) joined += "; ";
            joined += reasons[i];
        }
        violation = std::move(joined);
    }

    const bool within_normal = !violation.has_value();
    const bool within_utility = within_normal
        && gross <= MAX_GROSS_UTILITY_LBS + 1e-6
        && cg_x <= AFT_CG_LIMIT_UTILITY_IN + 1e-6
        && w_rl <= 1e-6
        && w_rr <= 1e-6
        && w_bag <= 1e-6;

    const double speed_scale = std::sqrt(std::max(1200.0, gross) / BASELINE_GROSS_WEIGHT_LBS);

    return WeightAndBalanceReport{
        gross,
        cg_x,
        cg_y,
        fwd_lim,
        aft_lim,
        within_normal,
        within_utility,
        std::move(violation),
        speed_scale,
    };
}

WeightAndBalanceReport compute_wb(
    const WeightAndBalanceConfig& cfg,
    double fuel_left_gal,
    double fuel_right_gal) {
    return cfg.evaluate(fuel_left_gal, fuel_right_gal);
}

}  // namespace leftseat::chart
