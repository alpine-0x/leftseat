#include "leftseat/pilot/control/mixture.hpp"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::control {

double estimate_density_altitude_ft(
    double altimeter_ft, double kollsman_inhg, double oat_c) noexcept {
    const double pressure_alt_ft = altimeter_ft + (29.92 - kollsman_inhg) * 1000.0;
    const double isa_temp_c = 15.0 - 0.0019812 * pressure_alt_ft;
    return pressure_alt_ft + 118.8 * (oat_c - isa_temp_c);
}

void MixtureLeaningController::reset(double initial_mixture) noexcept {
    mode_ = MixtureMode::FULL_RICH;
    cmd_mix_ = std::clamp(initial_mixture, MIN_SAFE_MIXTURE, 1.0);
    sweep_start_mix_ = cmd_mix_;
    sweep_min_egt_f_ = 0.0;
    enrich_target_mix_ = 1.0;
    peak_egt_f_ = 0.0;
    peak_egt_mix_ = cmd_mix_;
    peak_rpm_ = 0.0;
    peak_rpm_mix_ = cmd_mix_;
    egt_filt_f_ = 0.0;
    rpm_filt_ = 0.0;
    settle_s_ = 0.0;
    lock_alt_ft_ = 0.0;
    initialized_ = false;
}

std::pair<MixtureStatus, bool> MixtureLeaningController::step_takeoff_lean(
    const AvionicsSensorInput& sensors,
    PilotControlState& actuators,
    double dt) {
    dt = std::max(1e-4, dt);
    const double da_ft = estimate_density_altitude_ft(
        sensors.altimeter_ft, static_cast<double>(actuators.bus.kollsman_inhg), sensors.oat_c);
    if (da_ft <= DA_THRESHOLD_FT) {
        mode_ = MixtureMode::FULL_RICH;
        cmd_mix_ = 1.0;
        actuators.bus.mixture = 1.0f;
        return {MixtureStatus{MixtureMode::FULL_RICH, da_ft, 1.0, sensors.egt_f, sensors.tach_rpm, false}, true};
    }

    if (!initialized_) {
        initialized_ = true;
        mode_ = MixtureMode::SWEEPING;
        cmd_mix_ = 1.0;
        sweep_start_mix_ = 1.0;
        egt_filt_f_ = sensors.egt_f;
        rpm_filt_ = sensors.tach_rpm;
        peak_rpm_ = sensors.tach_rpm;
        peak_rpm_mix_ = 1.0;
        peak_egt_f_ = sensors.egt_f;
        peak_egt_mix_ = 1.0;
        settle_s_ = 0.0;
    }

    const double a = dt / (0.6 + dt);
    egt_filt_f_ += a * (sensors.egt_f - egt_filt_f_);
    rpm_filt_ += a * (sensors.tach_rpm - rpm_filt_);

    if (mode_ == MixtureMode::SWEEPING) {
        if (settle_s_ < 2.0) {
            settle_s_ += dt;
            peak_rpm_ = rpm_filt_;
            peak_rpm_mix_ = cmd_mix_;
            peak_egt_f_ = egt_filt_f_;
            peak_egt_mix_ = cmd_mix_;
            actuators.bus.mixture = static_cast<float>(cmd_mix_);
            return {MixtureStatus{MixtureMode::SWEEPING, da_ft, cmd_mix_, peak_egt_f_, peak_rpm_, false}, false};
        }

        cmd_mix_ = std::max(MIN_SAFE_MIXTURE, cmd_mix_ - 0.032 * dt);
        if (rpm_filt_ >= peak_rpm_) {
            peak_rpm_ = rpm_filt_;
            peak_rpm_mix_ = cmd_mix_;
        }
        if (egt_filt_f_ >= peak_egt_f_) {
            peak_egt_f_ = egt_filt_f_;
            peak_egt_mix_ = cmd_mix_;
        }

        const bool rpm_past_peak = ((peak_rpm_ - rpm_filt_) >= 18.0) && (cmd_mix_ < 0.88);
        const bool egt_past_peak = ((peak_egt_f_ - egt_filt_f_) >= 20.0) && (cmd_mix_ < 0.85);
        const bool rough = (sensors.engine_roughness_g > 0.14) && (cmd_mix_ < 0.92);
        if (rpm_past_peak || egt_past_peak || rough || cmd_mix_ <= MIN_SAFE_MIXTURE + 0.01) {
            cmd_mix_ = std::clamp(peak_rpm_mix_ + 0.035, MIN_SAFE_MIXTURE + 0.04, 0.88);
            mode_ = MixtureMode::LOCKED_BEST_POWER;
            lock_alt_ft_ = sensors.altimeter_ft;
            actuators.bus.mixture = static_cast<float>(cmd_mix_);
            return {
                MixtureStatus{MixtureMode::LOCKED_BEST_POWER, da_ft, cmd_mix_, peak_egt_f_, peak_rpm_, true},
                true};
        }

        actuators.bus.mixture = static_cast<float>(cmd_mix_);
        return {MixtureStatus{MixtureMode::SWEEPING, da_ft, cmd_mix_, peak_egt_f_, peak_rpm_, false}, false};
    }

    actuators.bus.mixture = static_cast<float>(cmd_mix_);
    return {MixtureStatus{mode_, da_ft, cmd_mix_, peak_egt_f_, peak_rpm_, true}, true};
}

MixtureStatus MixtureLeaningController::step_cruise_lean(
    const AvionicsSensorInput& sensors,
    PilotControlState& actuators,
    double dt,
    double altimeter_override_ft) {
    dt = std::max(1e-4, dt);
    const double alt_ft = (altimeter_override_ft > -1e8) ? altimeter_override_ft : sensors.altimeter_ft;
    const double da_ft = estimate_density_altitude_ft(
        alt_ft, static_cast<double>(actuators.bus.kollsman_inhg), sensors.oat_c);

    if (da_ft <= DA_THRESHOLD_FT) {
        cmd_mix_ = std::min(1.0, cmd_mix_ + 0.08 * dt);
        mode_ = MixtureMode::FULL_RICH;
        initialized_ = false;
        actuators.bus.mixture = static_cast<float>(cmd_mix_);
        return MixtureStatus{MixtureMode::FULL_RICH, da_ft, cmd_mix_, sensors.egt_f, sensors.tach_rpm, false};
    }

    if (mode_ == MixtureMode::LOCKED_ROP && std::abs(alt_ft - lock_alt_ft_) > 600.0) {
        const bool descended = alt_ft < (lock_alt_ft_ - 600.0);
        initialized_ = false;
        if (descended) {
            enrich_target_mix_ = std::min(1.0, std::max(0.85, cmd_mix_ + 0.22));
            mode_ = MixtureMode::ENRICHING;
        }
    }

    if (mode_ == MixtureMode::ENRICHING) {
        cmd_mix_ = std::min(enrich_target_mix_, cmd_mix_ + 0.08 * dt);
        actuators.bus.mixture = static_cast<float>(cmd_mix_);
        if (cmd_mix_ >= enrich_target_mix_ - 1e-3) {
            mode_ = MixtureMode::SWEEPING;
            initialized_ = false;
        }
        return MixtureStatus{MixtureMode::ENRICHING, da_ft, cmd_mix_, sensors.egt_f, sensors.tach_rpm, false};
    }

    if (!initialized_) {
        initialized_ = true;
        mode_ = MixtureMode::SWEEPING;
        cmd_mix_ = std::clamp(static_cast<double>(actuators.bus.mixture), MIN_SAFE_MIXTURE, 1.0);
        sweep_start_mix_ = cmd_mix_;
        egt_filt_f_ = sensors.egt_f;
        rpm_filt_ = sensors.tach_rpm;
        peak_egt_f_ = sensors.egt_f;
        peak_egt_mix_ = cmd_mix_;
        peak_rpm_ = sensors.tach_rpm;
        peak_rpm_mix_ = cmd_mix_;
        settle_s_ = 0.0;
    }

    const double a_egt = dt / (1.0 + dt);
    egt_filt_f_ += a_egt * (sensors.egt_f - egt_filt_f_);
    rpm_filt_ += a_egt * (sensors.tach_rpm - rpm_filt_);

    if (mode_ == MixtureMode::SWEEPING) {
        if (settle_s_ < 3.0) {
            settle_s_ += dt;
            sweep_min_egt_f_ = egt_filt_f_;
            peak_egt_f_ = egt_filt_f_;
            peak_egt_mix_ = cmd_mix_;
            peak_rpm_ = rpm_filt_;
            peak_rpm_mix_ = cmd_mix_;
            actuators.bus.mixture = static_cast<float>(cmd_mix_);
            return MixtureStatus{MixtureMode::SWEEPING, da_ft, cmd_mix_, peak_egt_f_, peak_rpm_, false};
        }

        cmd_mix_ = std::max(MIN_SAFE_MIXTURE, cmd_mix_ - 0.022 * dt);
        if (peak_egt_f_ < sweep_min_egt_f_ + 12.0 && egt_filt_f_ < sweep_min_egt_f_) {
            sweep_min_egt_f_ = egt_filt_f_;
            peak_egt_f_ = egt_filt_f_;
            peak_egt_mix_ = cmd_mix_;
        }
        if (egt_filt_f_ >= peak_egt_f_) {
            peak_egt_f_ = egt_filt_f_;
            peak_egt_mix_ = cmd_mix_;
        }
        if (rpm_filt_ >= peak_rpm_) {
            peak_rpm_ = rpm_filt_;
            peak_rpm_mix_ = cmd_mix_;
        }

        const bool swept_enough = (sweep_start_mix_ - cmd_mix_) >= 0.05;
        const bool saw_real_peak = (peak_egt_f_ - sweep_min_egt_f_) >= 15.0;
        const bool egt_dropped =
            swept_enough && saw_real_peak && ((peak_egt_f_ - egt_filt_f_) >= 15.0) && (cmd_mix_ < 0.88);
        const bool rough = swept_enough && (sensors.engine_roughness_g > 0.14);
        if (egt_dropped || rough || cmd_mix_ <= MIN_SAFE_MIXTURE + 0.01) {
            cmd_mix_ = std::clamp(peak_egt_mix_ + 0.065, MIN_SAFE_MIXTURE + 0.05, 0.88);
            mode_ = MixtureMode::LOCKED_ROP;
            lock_alt_ft_ = alt_ft;
        }
    }

    actuators.bus.mixture = static_cast<float>(cmd_mix_);
    return MixtureStatus{
        mode_,
        da_ft,
        cmd_mix_,
        peak_egt_f_,
        peak_rpm_,
        (mode_ == MixtureMode::LOCKED_ROP && cmd_mix_ < 0.92)};
}

}  // namespace leftseat::pilot::control
