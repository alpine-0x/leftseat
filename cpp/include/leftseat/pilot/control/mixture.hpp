#pragma once

#include "leftseat/pilot/sensor_input.hpp"

#include <string>
#include <utility>

namespace leftseat::pilot::control {

[[nodiscard]] double estimate_density_altitude_ft(
    double altimeter_ft, double kollsman_inhg, double oat_c) noexcept;

struct MixtureStatus {
    std::string mode = "FULL_RICH";  // "FULL_RICH", "SWEEPING", "ENRICHING", "LOCKED_ROP", "LOCKED_BEST_POWER"
    double density_alt_ft = 0.0;
    double commanded_mixture = 1.0;
    double peak_egt_f = 0.0;
    double peak_rpm = 0.0;
    bool leaned = false;
};

class MixtureLeaningController {
public:
    static constexpr double DA_THRESHOLD_FT = 3000.0;
    static constexpr double MIN_SAFE_MIXTURE = 0.44;

    MixtureLeaningController() = default;

    void reset(double initial_mixture = 1.0) noexcept;

    [[nodiscard]] double commanded_mixture() const noexcept { return cmd_mix_; }
    [[nodiscard]] bool is_leaned() const noexcept {
        return (mode_ == "LOCKED_ROP" || mode_ == "LOCKED_BEST_POWER") && cmd_mix_ < 0.92;
    }
    [[nodiscard]] bool is_sweeping() const noexcept {
        return mode_ == "SWEEPING" || mode_ == "ENRICHING";
    }

    std::pair<MixtureStatus, bool> step_takeoff_lean(
        const AvionicsSensorInput& sensors,
        PilotControlState& actuators,
        double dt);

    MixtureStatus step_cruise_lean(
        const AvionicsSensorInput& sensors,
        PilotControlState& actuators,
        double dt,
        double altimeter_override_ft = -1e9);

private:
    std::string mode_ = "FULL_RICH";
    double cmd_mix_ = 1.0;
    double sweep_start_mix_ = 1.0;
    double sweep_min_egt_f_ = 0.0;
    double enrich_target_mix_ = 1.0;
    double peak_egt_f_ = 0.0;
    double peak_egt_mix_ = 1.0;
    double peak_rpm_ = 0.0;
    double peak_rpm_mix_ = 1.0;
    double egt_filt_f_ = 0.0;
    double rpm_filt_ = 0.0;
    double settle_s_ = 0.0;
    double lock_alt_ft_ = 0.0;
    bool initialized_ = false;
};

}  // namespace leftseat::pilot::control
