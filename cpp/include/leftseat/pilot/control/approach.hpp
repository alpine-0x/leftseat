#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::control {

struct ApproachStatus {
    std::string subphase;  // "FINAL", "FLARE", "ROLLOUT", "GO_AROUND", "EXIT_READY"
    double along_m = 0.0;
    double cross_m = 0.0;
    double glideslope_err_ft = 0.0;
    double wheel_agl_ft = 0.0;
    double ias_kt = 0.0;
    double crab_deg = 0.0;
    std::optional<bool> stabilized_gate_passed;
    std::optional<std::string> go_around_reason;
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
        const std::string& field_ops_mode = "NORMAL",
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY);

    [[nodiscard]] const std::string& subphase() const noexcept { return subphase_; }
    [[nodiscard]] bool antiskid_active() const noexcept { return antiskid_active_; }

    void reset() noexcept;

    [[nodiscard]] std::pair<bool, std::optional<std::string>> check_stabilized_gate(
        const EstimatedState& est,
        double cross_m,
        double gs_err_ft,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets) const;

    void trigger_go_around(const std::string& reason);

    [[nodiscard]] ApproachStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        bool allow_go_around = true,
        bool atc_go_around = false);

    const chart::Airport& airport;
    std::string runway_end_id;
    const chart::Runway& runway;
    const chart::RunwayThreshold& thr;
    const chart::RunwayThreshold& opp;
    double approach_mixture = 1.0;
    std::string field_ops_mode = "NORMAL";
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

    std::string subphase_ = "FINAL";
    bool gate_checked_ = false;
    std::optional<bool> gate_passed_;
    std::optional<std::string> go_around_reason_;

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
