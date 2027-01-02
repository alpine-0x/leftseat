#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/control/holding.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::control {

enum class IfrProcedureSubphase : std::uint8_t {
    TRANSITION_TO_IAF = 0,
    COURSE_REVERSAL_HOLD = 1,
    INTERMEDIATE_IF_FAF = 2,
    FINAL_APPROACH = 3,
    FINAL_LANDING = 4,
    EXIT_READY = 5,
    MISSED_APPROACH = 6,
    MISSED_HOLD = 7,
};

enum class IfrActiveMode : std::uint8_t {
    RNAV_LPV = 0,
    RNAV_LNAV = 1,
    VOR_DME = 2,
};

[[nodiscard]] inline const char* to_string(IfrProcedureSubphase sub) noexcept {
    switch (sub) {
    case IfrProcedureSubphase::TRANSITION_TO_IAF:
        return "TRANSITION_TO_IAF";
    case IfrProcedureSubphase::COURSE_REVERSAL_HOLD:
        return "COURSE_REVERSAL_HOLD";
    case IfrProcedureSubphase::INTERMEDIATE_IF_FAF:
        return "INTERMEDIATE_IF_FAF";
    case IfrProcedureSubphase::FINAL_APPROACH:
        return "FINAL_APPROACH";
    case IfrProcedureSubphase::FINAL_LANDING:
        return "FINAL_LANDING";
    case IfrProcedureSubphase::EXIT_READY:
        return "EXIT_READY";
    case IfrProcedureSubphase::MISSED_APPROACH:
        return "MISSED_APPROACH";
    case IfrProcedureSubphase::MISSED_HOLD:
        return "MISSED_HOLD";
    }
    return "TRANSITION_TO_IAF";
}

[[nodiscard]] inline const char* to_string(IfrActiveMode mode) noexcept {
    switch (mode) {
    case IfrActiveMode::RNAV_LPV:
        return "RNAV_LPV";
    case IfrActiveMode::RNAV_LNAV:
        return "RNAV_LNAV";
    case IfrActiveMode::VOR_DME:
        return "VOR_DME";
    }
    return "RNAV_LPV";
}

struct IfrProcedureStatus {
    IfrProcedureSubphase subphase = IfrProcedureSubphase::TRANSITION_TO_IAF;
    IfrActiveMode active_mode = IfrActiveMode::RNAV_LPV;
    std::string active_fix;
    chart::NavCdiSource nav_cdi_source = chart::NavCdiSource::GPS;
    double cdi_dots = 0.0;
    double gp_dots = 0.0;
    bool gp_valid = false;
    bool downgraded_to_lnav = false;
    bool missed_approach_triggered = false;
    bool missed_hold_complete = false;
    bool holding_active = false;
    std::string holding_fix;
    chart::HoldingEntryType holding_entry_type = chart::HoldingEntryType::NONE;
    bool exit_ready = false;
    bool rnav_gps_lost = false;
    bool cold_alt_correction_active = false;
    std::optional<ApproachStatus> approach_status;
    std::optional<HoldingStatus> holding_status;
};

class InstrumentProcedureController {
public:
    InstrumentProcedureController(
        const chart::Airport& airport,
        const chart::InstrumentApproachProcedure& procedure,
        TECSController& tecs,
        L1LateralController& lateral,
        double approach_mixture = 1.0,
        int hold_at_iaf_circuits = 0,
        int missed_hold_circuits = 1,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    [[nodiscard]] IfrProcedureSubphase subphase() const noexcept { return subphase_; }

    [[nodiscard]] IfrProcedureStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        ApproachAtcDirectives atc = {
            GoAroundPolicy::DISALLOWED,
            AtcGoAroundDirective::NONE,
            AtcHoldDirective::NONE});

    const chart::Airport& airport;
    chart::InstrumentApproachProcedure procedure;
    std::string runway_end_id;
    const chart::Runway& runway;
    const chart::RunwayThreshold& thr;
    const chart::RunwayThreshold& opp;
    double approach_mixture = 1.0;
    int hold_at_iaf_circuits = 0;
    int missed_hold_circuits = 1;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;

    IfrActiveMode active_mode = IfrActiveMode::RNAV_LPV;
    bool downgraded_to_lnav = false;
    bool rnav_gps_lost_missed = false;
    bool missed_approach_triggered = false;
    bool missed_hold_complete = false;
    bool lpv_gp_captured = false;

private:
    void begin_missed_approach() noexcept;
    void enter_final_landing();
    [[nodiscard]] std::tuple<bool, bool, bool> compute_vor_stepdown_progress(
        const EstimatedState& est) const noexcept;

    TECSController& tecs_;
    L1LateralController& lateral_;

    chart::ApproachFix if_fix_;
    chart::ApproachFix faf_fix_;
    std::vector<chart::ApproachFix> stepdowns_;
    chart::ApproachFix map_fix_;
    std::optional<chart::ApproachFix> selected_iaf_;

    IfrProcedureSubphase subphase_ = IfrProcedureSubphase::TRANSITION_TO_IAF;
    std::unique_ptr<HoldingPatternController> hold_ctrl_;
    std::unique_ptr<ApproachAndLandingController> final_ctrl_;
    double prev_cdi_dots_ = 0.0;
    double cdi_dot_rate_ = 0.0;
    double cdi_int_ = 0.0;
    bool faf_passed_ = false;
    double missed_climb_s_ = 0.0;
    chart::VorToFrom prev_vor_tf_ = chart::VorToFrom::OFF;
    bool initialized_ = false;
};

}  // namespace leftseat::pilot::control
