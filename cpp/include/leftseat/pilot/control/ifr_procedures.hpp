#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/control/holding.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::control {

struct IfrProcedureStatus {
    std::string subphase;
    std::string active_mode;     // "RNAV_LPV" | "RNAV_LNAV" | "VOR_DME"
    std::string active_fix;
    std::string nav_cdi_source;  // "LPV" | "LNAV" | "VOR" | "GPS"
    double cdi_dots = 0.0;
    double gp_dots = 0.0;
    bool gp_valid = false;
    bool downgraded_to_lnav = false;
    bool missed_approach_triggered = false;
    bool missed_hold_complete = false;
    bool holding_active = false;
    std::string holding_fix;
    std::string holding_entry_type;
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

    [[nodiscard]] const std::string& subphase() const noexcept { return subphase_; }

    [[nodiscard]] IfrProcedureStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        bool atc_hold_active = false,
        bool atc_go_around = false);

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

    std::string active_mode;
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

    std::string subphase_ = "TRANSITION_TO_IAF";
    std::unique_ptr<HoldingPatternController> hold_ctrl_;
    std::unique_ptr<ApproachAndLandingController> final_ctrl_;
    double prev_cdi_dots_ = 0.0;
    double cdi_dot_rate_ = 0.0;
    double cdi_int_ = 0.0;
    bool faf_passed_ = false;
    double missed_climb_s_ = 0.0;
    std::string prev_vor_tf_ = "OFF";
    bool initialized_ = false;
};

}  // namespace leftseat::pilot::control
