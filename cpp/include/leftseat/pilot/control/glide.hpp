#pragma once

#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <string>

namespace leftseat::pilot::control {

struct DeadStickStatus {
    std::string subphase;  // "GLIDE_ENROUTE", "HIGH_KEY_ORBIT", "FINAL_GLIDE", "FLARE", "ROLLOUT", "STOPPED"
    std::string target_site_id;
    double distance_m = 0.0;
    double height_above_target_ft = 0.0;
    double height_excess_ft = 0.0;
    int flaps_cmd_deg = 0;
    bool forward_slip_active = false;
    bool touchdown_detected = false;
    bool stopped = false;
};

class DeadStickGlideController {
public:
    static constexpr double BEST_GLIDE_KIAS = 65.0;
    static constexpr double FINAL_FLAP_GLIDE_KIAS = 65.0;
    static constexpr double FLARE_START_AGL_FT = 26.0;

    DeadStickGlideController(
        TECSController& tecs,
        L1LateralController& lateral,
        double initial_agl_ft = 1000.0,
        chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY) noexcept;

    [[nodiscard]] bool orbiting() const noexcept { return orbiting_; }

    void reset(double initial_agl_ft = 1000.0) noexcept;

    [[nodiscard]] DeadStickStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const chart::GlideCandidate& target,
        bool allow_flaps = true);

    double initial_agl_ft = 1000.0;
    bool is_efato = false;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;

    // Diagnostic flags
    bool forward_slip_used = false;
    bool flaps_energy_mgmt_used = false;
    bool high_key_orbit_used = false;
    bool touchdown_detected = false;

private:
    struct LocalFrameResult {
        double along_m;
        double cross_m;
        double e_ac;
        double n_ac;
    };

    [[nodiscard]] static LocalFrameResult site_local_frame(
        double ac_lat,
        double ac_lon,
        const chart::GlideCandidate& target) noexcept;

    [[nodiscard]] DeadStickStatus step_flare(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const chart::GlideCandidate& target,
        double dist_aim_m,
        double h_agl_ft,
        double h_excess_ft);

    [[nodiscard]] DeadStickStatus step_rollout(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const chart::GlideCandidate& target,
        double dist_aim_m,
        double h_agl_ft,
        double h_excess_ft);

    TECSController& tecs_;
    L1LateralController& lateral_;

    std::string subphase_ = "GLIDE_ENROUTE";
    bool orbiting_ = false;
    double sturn_side_ = -1.0;
    bool slip_active_ = false;
    double wow_s_ = 0.0;
    bool flare_wow_latched_ = false;
    double rollout_s_ = 0.0;
    double flare_ele_int_ = 0.0;
    double flare_entry_h_ft_ = FLARE_START_AGL_FT;
    double flare_entry_vs_fpm_ = -850.0;
    double flare_prev_vs_fpm_ = -850.0;
    double flare_vs_dot_fpm_s_ = 0.0;
    double flare_ele_prev_ = 0.0;
    double rad_baro_bias_ft_ = 0.0;
    bool tecs_seeded_ = false;
};

}  // namespace leftseat::pilot::control
