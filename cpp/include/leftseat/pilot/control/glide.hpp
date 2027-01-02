#pragma once

#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <string>

namespace leftseat::pilot::control {

enum class DeadStickSubphase : std::uint8_t {
    GLIDE_ENROUTE = 0,
    HIGH_KEY_ORBIT = 1,
    FINAL_GLIDE = 2,
    FLARE = 3,
    ROLLOUT = 4,
    STOPPED = 5,
};

enum class FlapAvailability : std::uint8_t {
    INOPERABLE = 0,
    AVAILABLE = 1,
};

[[nodiscard]] inline const char* to_string(DeadStickSubphase sub) noexcept {
    switch (sub) {
    case DeadStickSubphase::GLIDE_ENROUTE:
        return "GLIDE_ENROUTE";
    case DeadStickSubphase::HIGH_KEY_ORBIT:
        return "HIGH_KEY_ORBIT";
    case DeadStickSubphase::FINAL_GLIDE:
        return "FINAL_GLIDE";
    case DeadStickSubphase::FLARE:
        return "FLARE";
    case DeadStickSubphase::ROLLOUT:
        return "ROLLOUT";
    case DeadStickSubphase::STOPPED:
        return "STOPPED";
    }
    return "GLIDE_ENROUTE";
}

struct DeadStickStatus {
    DeadStickSubphase subphase = DeadStickSubphase::GLIDE_ENROUTE;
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

    [[nodiscard]] DeadStickSubphase subphase() const noexcept { return subphase_; }
    [[nodiscard]] bool orbiting() const noexcept { return orbiting_; }

    void reset(double initial_agl_ft = 1000.0) noexcept;

    [[nodiscard]] DeadStickStatus step(
        const EstimatedState& est,
        PilotControlState& ctrl,
        double dt,
        const chart::GlideCandidate& target,
        FlapAvailability flap_availability = FlapAvailability::AVAILABLE);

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

    DeadStickSubphase subphase_ = DeadStickSubphase::GLIDE_ENROUTE;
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
