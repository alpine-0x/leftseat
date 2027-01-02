#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace leftseat::pilot::control {

enum class ApproachSubphase : std::uint8_t {
    FINAL = 0,
    FLARE = 1,
    ROLLOUT = 2,
    GO_AROUND = 3,
    EXIT_READY = 4,
};

enum class GoAroundReason : std::uint8_t {
    NONE = 0,
    ATC_DIRECTED_GO_AROUND = 1,
    WIND_SHEAR_ESCAPE = 2,
    EXCESSIVE_CROSSWIND_LIMIT = 3,
    BALKED_LANDING_GUST = 4,
    LONG_FLOAT_BALKED_LANDING = 5,
    RUNWAY_OCCUPIED_ADSB = 6,
    RUNWAY_INCURSION_ADSB = 7,
    UNSTABLE_AIRSPEED = 8,
    OFF_CENTERLINE = 9,
    OFF_GLIDESLOPE = 10,
    EXCESSIVE_SINK = 11,
    EXCESSIVE_BANK = 12,
};

[[nodiscard]] inline const char* to_string(ApproachSubphase sub) noexcept {
    switch (sub) {
    case ApproachSubphase::FINAL:
        return "FINAL";
    case ApproachSubphase::FLARE:
        return "FLARE";
    case ApproachSubphase::ROLLOUT:
        return "ROLLOUT";
    case ApproachSubphase::GO_AROUND:
        return "GO_AROUND";
    case ApproachSubphase::EXIT_READY:
        return "EXIT_READY";
    }
    return "FINAL";
}

[[nodiscard]] inline const char* to_string(GoAroundReason reason) noexcept {
    switch (reason) {
    case GoAroundReason::NONE:
        return "NONE";
    case GoAroundReason::ATC_DIRECTED_GO_AROUND:
        return "ATC_DIRECTED_GO_AROUND";
    case GoAroundReason::WIND_SHEAR_ESCAPE:
        return "WIND_SHEAR_ESCAPE";
    case GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT:
        return "EXCESSIVE_CROSSWIND_LIMIT";
    case GoAroundReason::BALKED_LANDING_GUST:
        return "BALKED_LANDING_GUST";
    case GoAroundReason::LONG_FLOAT_BALKED_LANDING:
        return "LONG_FLOAT_BALKED_LANDING";
    case GoAroundReason::RUNWAY_OCCUPIED_ADSB:
        return "RUNWAY_OCCUPIED_ADSB";
    case GoAroundReason::RUNWAY_INCURSION_ADSB:
        return "RUNWAY_INCURSION_ADSB";
    case GoAroundReason::UNSTABLE_AIRSPEED:
        return "UNSTABLE_AIRSPEED";
    case GoAroundReason::OFF_CENTERLINE:
        return "OFF_CENTERLINE";
    case GoAroundReason::OFF_GLIDESLOPE:
        return "OFF_GLIDESLOPE";
    case GoAroundReason::EXCESSIVE_SINK:
        return "EXCESSIVE_SINK";
    case GoAroundReason::EXCESSIVE_BANK:
        return "EXCESSIVE_BANK";
    }
    return "NONE";
}

[[nodiscard]] constexpr std::optional<GoAroundReason> go_around_reason_from_string(
    std::string_view s) noexcept {
    if (s == "NONE") return GoAroundReason::NONE;
    if (s == "ATC_DIRECTED_GO_AROUND") return GoAroundReason::ATC_DIRECTED_GO_AROUND;
    if (s == "WIND_SHEAR_ESCAPE") return GoAroundReason::WIND_SHEAR_ESCAPE;
    if (s == "EXCESSIVE_CROSSWIND_LIMIT") return GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT;
    if (s == "BALKED_LANDING_GUST") return GoAroundReason::BALKED_LANDING_GUST;
    if (s == "LONG_FLOAT_BALKED_LANDING") return GoAroundReason::LONG_FLOAT_BALKED_LANDING;
    if (s == "RUNWAY_OCCUPIED_ADSB") return GoAroundReason::RUNWAY_OCCUPIED_ADSB;
    if (s == "RUNWAY_INCURSION_ADSB") return GoAroundReason::RUNWAY_INCURSION_ADSB;
    if (s == "UNSTABLE_AIRSPEED") return GoAroundReason::UNSTABLE_AIRSPEED;
    if (s == "OFF_CENTERLINE") return GoAroundReason::OFF_CENTERLINE;
    if (s == "OFF_GLIDESLOPE") return GoAroundReason::OFF_GLIDESLOPE;
    if (s == "EXCESSIVE_SINK") return GoAroundReason::EXCESSIVE_SINK;
    if (s == "EXCESSIVE_BANK") return GoAroundReason::EXCESSIVE_BANK;
    return std::nullopt;
}

enum class GoAroundPolicy : std::uint8_t {
    DISALLOWED = 0,
    ALLOWED = 1,
};

enum class AtcGoAroundDirective : std::uint8_t {
    NONE = 0,
    GO_AROUND = 1,
};

enum class AtcHoldDirective : std::uint8_t {
    NONE = 0,
    HOLD_ACTIVE = 1,
};

struct ApproachAtcDirectives {
    GoAroundPolicy allow_go_around = GoAroundPolicy::ALLOWED;
    AtcGoAroundDirective atc_go_around = AtcGoAroundDirective::NONE;
    AtcHoldDirective atc_hold_active = AtcHoldDirective::NONE;
};

struct ApproachStatus {
    ApproachSubphase subphase = ApproachSubphase::FINAL;
    double along_m = 0.0;
    double cross_m = 0.0;
    double glideslope_err_ft = 0.0;
    double wheel_agl_ft = 0.0;
    double ias_kt = 0.0;
    double crab_deg = 0.0;
    std::optional<bool> stabilized_gate_passed;
    std::optional<GoAroundReason> go_around_reason;
    bool exit_ready = false;
    bool go_around_complete = false;
    bool antiskid_active = false;
};

class ApproachAndLandingController {
public:
    static constexpr double APPROACH_IAS_KT = 65.0;
    static constexpr double GLIDESLOPE_DEG = 3.0;
    static constexpr double AIMPOINT_ALONG_M = 80.0;
    static constexpr double STABILIZED_GATE_AGL_FT = 200.0;
    static constexpr double DECRAB_START_AGL_FT = 35.0;
    static constexpr double FLARE_START_AGL_FT = 20.0;
    static constexpr double ROLLOUT_EXIT_SPEED_KT = 10.0;

    ApproachAndLandingController(
        const chart::Airport& airport,
        const std::string& runway_end_id,
        TECSController& tecs,
        L1LateralController& lateral,
        double approach_mixture = 1.0,
        chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::NORMAL,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    [[nodiscard]] ApproachSubphase subphase() const noexcept { return subphase_; }
    [[nodiscard]] bool antiskid_active() const noexcept { return antiskid_active_; }

    void reset() noexcept;

    [[nodiscard]] std::pair<bool, std::optional<GoAroundReason>> check_stabilized_gate(
        const EstimatedState& est,
        double cross_m,
        double gs_err_ft,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets) const;

    void trigger_go_around(GoAroundReason reason);

    [[nodiscard]] ApproachStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        ApproachAtcDirectives atc = {});

    const chart::Airport& airport;
    std::string runway_end_id;
    const chart::Runway& runway;
    const chart::RunwayThreshold& thr;
    const chart::RunwayThreshold& opp;
    double approach_mixture = 1.0;
    chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::NORMAL;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;

private:
    [[nodiscard]] bool runway_occupied(const std::vector<LsfbAdsbEntry_t>& adsb_targets) const;

    void step_decrab_lateral(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        double cross_m,
        double rwy_hdg);

    void step_radar_alt_flare(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt);

    [[nodiscard]] ApproachStatus step_go_around(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        double along_m,
        double cross_m,
        double gs_err_ft,
        double crab_deg);

    [[nodiscard]] ApproachStatus step_rollout(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        double along_m,
        double cross_m,
        double rwy_hdg,
        double gs_err_ft,
        double crab_deg);

    TECSController& tecs_;
    L1LateralController& lateral_;

    double e1_ = 0.0;
    double n1_ = 0.0;
    double e2_ = 0.0;
    double n2_ = 0.0;
    double ue_ = 0.0;
    double un_ = 1.0;
    double re_ = 1.0;
    double rn_ = 0.0;

    ApproachSubphase subphase_ = ApproachSubphase::FINAL;
    bool gate_checked_ = false;
    std::optional<bool> gate_passed_;
    std::optional<GoAroundReason> go_around_reason_;

    double flare_pitch_cmd_ = 1.5;
    double flare_vs_int_ = 0.0;
    double flare_ele_int_ = 0.0;
    double decrab_rud_int_ = 0.0;
    double decrab_bank_int_ = 0.0;
    double decrab_ail_int_ = 0.0;
    double flare_thr_start_ = 0.25;
    double rollout_rud_int_ = 0.0;
    double wow_confirmed_s_ = 0.0;
    bool go_around_init_ = false;
    double windshear_s_ = 0.0;
    double xwind_limit_s_ = 0.0;
    double flare_balloon_s_ = 0.0;
    bool no_flap_landing_ = false;
    bool antiskid_active_ = false;
    double pp_cross_int_ = 0.0;
};

}  // namespace leftseat::pilot::control
