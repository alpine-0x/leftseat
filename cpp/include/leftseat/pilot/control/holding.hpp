#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace leftseat::pilot::control {

enum class HoldingSubphase : std::uint8_t {
    ENROUTE_TO_FIX = 0,
    ENTRY_PARALLEL = 1,
    PARALLEL_TURN_INBOUND = 2,
    ENTRY_TEARDROP = 3,
    TURN_OUTBOUND = 4,
    OUTBOUND = 5,
    TURN_INBOUND = 6,
    INBOUND = 7,
};

enum class HoldDirective : std::uint8_t {
    CONTINUE = 0,
    EXIT_AT_FIX = 1,
};

[[nodiscard]] inline const char* to_string(HoldingSubphase sub) noexcept {
    switch (sub) {
    case HoldingSubphase::ENROUTE_TO_FIX:
        return "ENROUTE_TO_FIX";
    case HoldingSubphase::ENTRY_PARALLEL:
        return "ENTRY_PARALLEL";
    case HoldingSubphase::PARALLEL_TURN_INBOUND:
        return "PARALLEL_TURN_INBOUND";
    case HoldingSubphase::ENTRY_TEARDROP:
        return "ENTRY_TEARDROP";
    case HoldingSubphase::TURN_OUTBOUND:
        return "TURN_OUTBOUND";
    case HoldingSubphase::OUTBOUND:
        return "OUTBOUND";
    case HoldingSubphase::TURN_INBOUND:
        return "TURN_INBOUND";
    case HoldingSubphase::INBOUND:
        return "INBOUND";
    }
    return "ENROUTE_TO_FIX";
}

[[nodiscard]] chart::HoldingEntryType select_hold_entry(
    double track_true_deg,
    double inbound_course_true_deg,
    chart::LateralDirection turn_direction = chart::LateralDirection::RIGHT) noexcept;

struct HoldingStatus {
    HoldingSubphase subphase = HoldingSubphase::ENROUTE_TO_FIX;
    chart::HoldingEntryType entry_type = chart::HoldingEntryType::NONE;
    int circuits_completed = 0;
    bool established = false;
    double dist_to_fix_nm = 0.0;
    double leg_elapsed_s = 0.0;
    bool exit_ready = false;
};

class HoldingPatternController {
public:
    HoldingPatternController(
        const chart::HoldingPattern& hold,
        const chart::Airport& airport,
        TECSController& tecs,
        L1LateralController& lateral,
        std::optional<double> target_alt_msl_ft = std::nullopt,
        double hold_ias_kt = 85.0,
        double approach_mixture = 1.0);

    [[nodiscard]] HoldingSubphase subphase() const noexcept { return subphase_; }
    [[nodiscard]] chart::HoldingEntryType entry_type() const noexcept { return entry_type_; }
    [[nodiscard]] int circuits_completed() const noexcept { return circuits_completed_; }
    [[nodiscard]] bool established() const noexcept { return established_; }

    void reset() noexcept;

    [[nodiscard]] HoldingStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        HoldDirective directive = HoldDirective::CONTINUE);

    chart::HoldingPattern hold;
    const chart::Airport& airport;
    double target_alt_msl_ft = 0.0;
    double hold_ias_kt = 85.0;
    double approach_mixture = 1.0;
    double turn_sign = 1.0;
    double inbound_true = 0.0;
    double outbound_true = 180.0;

private:
    [[nodiscard]] std::pair<double, double> compute_wind_corrections(const EstimatedState& est) const noexcept;

    double turn_toward_heading(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        double target_hdg_deg,
        std::optional<double> forced_turn_sign,
        double max_bank_deg);

    TECSController& tecs_;
    L1LateralController& lateral_;

    double in_start_lat_ = 0.0;
    double in_start_lon_ = 0.0;

    HoldingSubphase subphase_ = HoldingSubphase::ENROUTE_TO_FIX;
    chart::HoldingEntryType entry_type_ = chart::HoldingEntryType::NONE;
    int circuits_completed_ = 0;
    bool established_ = false;
    double leg_timer_s_ = 0.0;
    bool abeam_passed_ = false;
    chart::VorToFrom prev_vor_tf_ = chart::VorToFrom::OFF;
    double vor_cdi_int_ = 0.0;
    double prev_vor_cdi_ = 0.0;
    double vor_cdi_rate_ = 0.0;
};

}  // namespace leftseat::pilot::control
