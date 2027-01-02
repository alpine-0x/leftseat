#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/pilot/control/approach.hpp"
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

enum class IlsSubphase : std::uint8_t {
    IAF_ENROUTE = 0,
    LOC_CAPTURE = 1,
    ILS_TRACK = 2,
    FINAL_LANDING = 3,
    EXIT_READY = 4,
    GO_AROUND = 5,
};

[[nodiscard]] inline const char* to_string(IlsSubphase sub) noexcept {
    switch (sub) {
    case IlsSubphase::IAF_ENROUTE:
        return "IAF_ENROUTE";
    case IlsSubphase::LOC_CAPTURE:
        return "LOC_CAPTURE";
    case IlsSubphase::ILS_TRACK:
        return "ILS_TRACK";
    case IlsSubphase::FINAL_LANDING:
        return "FINAL_LANDING";
    case IlsSubphase::EXIT_READY:
        return "EXIT_READY";
    case IlsSubphase::GO_AROUND:
        return "GO_AROUND";
    }
    return "IAF_ENROUTE";
}

struct IlsApproachStatus {
    IlsSubphase subphase = IlsSubphase::IAF_ENROUTE;
    double along_m = 0.0;
    double cross_m = 0.0;
    double loc_dots = 0.0;
    double gs_dots = 0.0;
    bool loc_captured = false;
    bool gs_captured = false;
    double wheel_agl_ft = 0.0;
    bool exit_ready = false;
    bool go_around_triggered = false;
    bool cold_alt_correction_active = false;
    std::optional<ApproachStatus> approach_status;
};

class IlsApproachController {
public:
    static constexpr double HANDOFF_ALONG_M = -1650.0;

    IlsApproachController(
        const chart::Airport& airport,
        const std::string& runway_end_id,
        const std::optional<chart::IlsApproach>& ils,
        TECSController& tecs,
        L1LateralController& lateral,
        const chart::GeoPosition& iaf_pos,
        double approach_mixture = 1.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    [[nodiscard]] IlsSubphase subphase() const noexcept { return subphase_; }
    void set_subphase(IlsSubphase sub) noexcept { subphase_ = sub; }
    [[nodiscard]] double max_abs_loc_dots_on_beam() const noexcept { return max_abs_loc_dots_on_beam_; }
    [[nodiscard]] double max_abs_gs_dots_on_beam() const noexcept { return max_abs_gs_dots_on_beam_; }

    void reset() noexcept;

    [[nodiscard]] IlsApproachStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        ApproachAtcDirectives atc = {
            GoAroundPolicy::DISALLOWED,
            AtcGoAroundDirective::NONE,
            AtcHoldDirective::NONE});

    const chart::Airport& airport;
    std::string runway_end_id;
    std::optional<chart::IlsApproach> ils;
    const chart::Runway& runway;
    const chart::RunwayThreshold& thr;
    const chart::RunwayThreshold& opp;
    double course_true_deg = 0.0;
    double glideslope_deg = 3.0;
    double iaf_lat_deg = 0.0;
    double iaf_lon_deg = 0.0;
    double iaf_alt_msl_ft = 0.0;
    double approach_mixture = 1.0;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;

private:
    void resequence_after_go_around(double cross_m = 0.0) noexcept;

    TECSController& tecs_;
    L1LateralController& lateral_;

    double e1_ = 0.0;
    double n1_ = 0.0;
    double e2_ = 0.0;
    double n2_ = 0.0;
    double iaf_e_ = 0.0;
    double iaf_n_ = 0.0;
    double iaf_along_m_ = 0.0;
    double iaf_cross_m_ = 0.0;

    IlsSubphase subphase_ = IlsSubphase::IAF_ENROUTE;
    bool missed_approach_outbound_ = false;
    double missed_approach_side_ = 1.0;
    bool loc_captured_ = false;
    bool gs_captured_ = false;
    double prev_loc_dots_ = 0.0;
    double loc_dot_rate_ = 0.0;
    double loc_int_ = 0.0;
    double pp_roll_int_ = 0.0;
    std::unique_ptr<ApproachAndLandingController> final_ctrl_;
    double max_abs_loc_dots_on_beam_ = 0.0;
    double max_abs_gs_dots_on_beam_ = 0.0;
};

}  // namespace leftseat::pilot::control
