#include "leftseat/pilot/executive/checklists.hpp"

#include "leftseat/bus/actuator_bus.h"

#include <algorithm>
#include <cmath>

namespace leftseat::pilot::executive {

namespace {

bool engine_stalled_cue(const PilotBlackboard& bb) noexcept {
    return (!bb.sensors.engine_audible_firing) || (bb.sensors.tach_rpm < 380.0);
}

}  // namespace

SetTargetRpm::SetTargetRpm(std::string name_in, SetTargetRpmSpec spec)
    : BTNode(std::move(name_in)),
      target_rpm(spec.target_rpm),
      tolerance_rpm(spec.tolerance_rpm),
      hold_s(spec.hold_s),
      timeout_s(spec.timeout_s),
      min_throttle(spec.min_throttle),
      max_throttle(spec.max_throttle),
      stall_policy(spec.stall_policy) {}

Status SetTargetRpm::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!start_t_.has_value()) {
        start_t_ = now;
        stall_since_.reset();
    }

    if (stall_policy == StallFailPolicy::FAIL_ON_STALL) {
        if (engine_stalled_cue(bb)) {
            in_band_since_.reset();
            if (!stall_since_.has_value()) {
                stall_since_ = now;
            } else if (now - *stall_since_ >= 0.35) {
                bb.engine_stall_detected = true;
                bb.log_event("RUNUP_ENGINE_STALL_DETECTED");
                reset();
                last_status = Status::FAILURE;
                return Status::FAILURE;
            }
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        stall_since_.reset();
    }

    const double rpm = bb.sensors.tach_rpm;
    const double err = target_rpm - rpm;
    const double delta = std::max(-0.35, std::min(0.35, err * 0.00055)) * bb.dt;
    bb.actuators.bus.throttle = static_cast<float>(
        std::max(min_throttle, std::min(max_throttle, static_cast<double>(bb.actuators.bus.throttle) + delta)));

    if (std::abs(err) <= tolerance_rpm) {
        if (!in_band_since_.has_value()) {
            in_band_since_ = now;
        } else if (now - *in_band_since_ >= hold_s) {
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
    } else {
        in_band_since_.reset();
    }

    if (now - *start_t_ >= timeout_s) {
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void SetTargetRpm::reset() {
    BTNode::reset();
    start_t_.reset();
    in_band_since_.reset();
    stall_since_.reset();
}

PrimeEngineNode::PrimeEngineNode(std::string name_in, int extra_strokes_in)
    : BTNode(std::move(name_in)), extra_strokes(extra_strokes_in) {}

Status PrimeEngineNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!target_strokes_.has_value()) {
        const double cht_f = bb.sensors.cht_f;
        const double oat_c = bb.sensors.oat_c;
        int base = 1;
        if (cht_f >= 95.0) {
            base = 0;
        } else if (oat_c <= -15.0) {
            base = 6;
        } else if (oat_c <= -7.0) {
            base = 5;
        } else if (oat_c <= -1.0) {
            base = 4;
        } else if (oat_c <= 5.0) {
            base = 3;
        } else if (oat_c <= 22.0) {
            base = 2;
        }
        target_strokes_ = std::max(0, base + extra_strokes);
        strokes_given_ = 0;
        last_stroke_t_ = now;
        if (*target_strokes_ == 0) {
            bb.actuators.bus.primer_locked = 1;
            bb.priming_strokes_done = 0;
            bb.log_event("PRIME_NOT_REQUIRED_WARM");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        bb.actuators.bus.primer_locked = 0;
        bb.log_event("PRIMING_" + std::to_string(*target_strokes_) + "_STROKES");
    }

    if (!last_stroke_t_.has_value()) {
        last_stroke_t_ = now;
    }
    const int target_strokes = target_strokes_.value_or(0);
    if (strokes_given_ < target_strokes) {
        if (now - last_stroke_t_.value() >= 0.35) {
            bb.actuators.bus.primer_stroke_count += 1;
            strokes_given_ += 1;
            bb.priming_strokes_done += 1;
            last_stroke_t_ = now;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (now - last_stroke_t_.value() < 0.25) {
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    bb.actuators.bus.primer_locked = 1;
    bb.log_event("PRIMER_IN_AND_LOCKED");
    reset();
    last_status = Status::SUCCESS;
    return Status::SUCCESS;
}

void PrimeEngineNode::reset() {
    BTNode::reset();
    target_strokes_.reset();
    strokes_given_ = 0;
    last_stroke_t_.reset();
}

NormalCrankNode::NormalCrankNode(std::string name_in, double max_crank_s_in)
    : BTNode(std::move(name_in)), max_crank_s(max_crank_s_in) {}

Status NormalCrankNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (phase_ == NormalCrankPhase::INIT) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::EngineStart);
        bb.start_attempts += 1;
        bb.actuators.bus.avionics_master = 0;
        bb.actuators.bus.throttle = 0.16f;
        bb.actuators.bus.mixture = 1.0f;
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.primer_locked = 1;
        bb.actuators.bus.magneto_switch = MAG_START;
        t0_ = now;
        phase_ = NormalCrankPhase::CRANKING;
        bb.log_event("STARTER_ENGAGED");
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    const double t0 = t0_.value_or(now);
    if (phase_ == NormalCrankPhase::CRANKING) {
        if (bb.sensors.tach_rpm >= 520.0) {
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            phase_ = NormalCrankPhase::VERIFY_RUN;
            bb.log_event("ENGINE_CAUGHT");
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        const double eff_max_crank_s =
            (bb.sensors.oat_c < 0.0) ? std::max(max_crank_s, 7.5) : max_crank_s;
        if (now - t0 >= eff_max_crank_s) {
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            bb.log_event("NORMAL_START_NO_CATCH");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (now - t0 >= 1.2) {
        if (bb.sensors.tach_rpm >= 600.0 && bb.sensors.engine_audible_firing) {
            bb.log_event("ENGINE_STARTED");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        bb.log_event("ENGINE_STALLED_AFTER_CATCH");
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void NormalCrankNode::reset() {
    BTNode::reset();
    phase_ = NormalCrankPhase::INIT;
    t0_.reset();
}

FloodedStartRecoveryNode::FloodedStartRecoveryNode(std::string name_in, double max_purge_s_in)
    : BTNode(std::move(name_in)), max_purge_s(max_purge_s_in) {}

Status FloodedStartRecoveryNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!t0_.has_value()) {
        t0_ = now;
        stage_ = FloodedRecoveryStage::REST;
        purge_cycles_ = 0;
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::FloodedStartRecovery);
        bb.flooded_recovery_used = true;
        bb.actuators.bus.magneto_switch = MAG_BOTH;
        bb.actuators.bus.avionics_master = 0;
        bb.log_event("FLOODED_START_RECOVERY_INITIATED");
    }

    if (stage_ == FloodedRecoveryStage::REST) {
        bb.actuators.bus.mixture = 0.0f;
        bb.actuators.bus.throttle = 1.0f;
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.primer_locked = 1;
        if (now - *t0_ >= 1.0) {
            bb.actuators.bus.magneto_switch = MAG_START;
            t0_ = now;
            stage_ = FloodedRecoveryStage::PURGE_CRANK;
            purge_cycles_ += 1;
            bb.log_event("FLOODED_PURGE_CRANKING");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == FloodedRecoveryStage::PURGE_CRANK) {
        const double elapsed = now - *t0_;
        if (bb.sensors.tach_rpm >= 340.0 || elapsed >= 3.5) {
            bb.actuators.bus.throttle = 0.22f;
            bb.actuators.bus.mixture = 1.0f;
            t0_ = now;
            stage_ = FloodedRecoveryStage::CATCH;
            bb.log_event("FLOODED_CLEARED_ADVANCING_MIXTURE");
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        if (elapsed >= max_purge_s) {
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            bb.actuators.bus.throttle = 0.0f;
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == FloodedRecoveryStage::CATCH) {
        if (bb.sensors.tach_rpm >= 520.0) {
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            stage_ = FloodedRecoveryStage::VERIFY;
            bb.log_event("FLOODED_RECOVERY_CAUGHT");
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
        if (now - t0_.value_or(now) >= 2.5) {
            if (purge_cycles_ < 3) {
                bb.actuators.bus.mixture = 0.0f;
                bb.actuators.bus.throttle = 1.0f;
                t0_ = now;
                stage_ = FloodedRecoveryStage::PURGE_CRANK;
                purge_cycles_ += 1;
                bb.log_event("FLOODED_EXTENDED_PURGE");
                last_status = Status::RUNNING;
                return Status::RUNNING;
            }
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            bb.actuators.bus.throttle = 0.0f;
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (now - *t0_ >= 1.2) {
        if (bb.sensors.tach_rpm >= 600.0 && bb.sensors.engine_audible_firing) {
            bb.log_event("FLOODED_RECOVERY_SUCCESS");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void FloodedStartRecoveryNode::reset() {
    BTNode::reset();
    stage_ = FloodedRecoveryStage::REST;
    t0_.reset();
    purge_cycles_ = 0;
}

PostStartOilPressureCheck::PostStartOilPressureCheck(std::string name_in, double timeout_s_in)
    : BTNode(std::move(name_in)), timeout_s(timeout_s_in) {}

Status PostStartOilPressureCheck::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!start_t_.has_value()) {
        start_t_ = now;
        stall_since_.reset();
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::PostStartCheck);
        bb.log_event("CHECKING_OIL_PRESSURE");
    }

    if (engine_stalled_cue(bb)) {
        green_since_.reset();
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.oil_pressure_ok = false;
            bb.engine_stall_detected = true;
            bb.abort_reason = chart::AbortReason::POST_START_ENGINE_STALL;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_ENGINE_STALL);
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
            bb.log_event("POST_START_ENGINE_STALL_ABORT");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    const double err = 1000.0 - bb.sensors.tach_rpm;
    bb.actuators.bus.throttle = static_cast<float>(std::max(
        0.05,
        std::min(
            0.45,
            static_cast<double>(bb.actuators.bus.throttle) +
                std::max(-0.25, std::min(0.25, err * 0.0005)) * bb.dt)));

    if (bb.sensors.oil_pressure_psi >= 25.0) {
        if (!green_since_.has_value()) {
            green_since_ = now;
        } else if (now - *green_since_ >= 1.0) {
            bb.oil_pressure_ok = true;
            bb.log_event("OIL_PRESSURE_GREEN");
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
    } else {
        green_since_.reset();
    }

    if (now - *start_t_ >= timeout_s) {
        bb.oil_pressure_ok = false;
        bb.abort_reason = chart::AbortReason::LOW_OIL_PRESSURE;
        (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_LOW_OIL_PRESSURE);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
        bb.log_event("LOW_OIL_PRESSURE_ABORT");
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void PostStartOilPressureCheck::reset() {
    BTNode::reset();
    start_t_.reset();
    green_since_.reset();
    stall_since_.reset();
}

ColdOilWarmupNode::ColdOilWarmupNode(
    std::string name_in,
    double min_oil_temp_f_in,
    double max_oil_pressure_psi_in,
    double timeout_s_in)
    : BTNode(std::move(name_in)),
      min_oil_temp_f(min_oil_temp_f_in),
      max_oil_pressure_psi(max_oil_pressure_psi_in),
      timeout_s(timeout_s_in) {}

Status ColdOilWarmupNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    const bool warm_ok =
        (bb.sensors.oil_temp_f >= min_oil_temp_f) &&
        (bb.sensors.oil_pressure_psi <= max_oil_pressure_psi);
    if (!start_t_.has_value()) {
        if (warm_ok) {
            bb.cold_warmup_hold_active = false;
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        start_t_ = now;
        stall_since_.reset();
        holding_logged_ = true;
        bb.cold_warmup_hold_active = true;
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::ColdOilWarmup);
        bb.active_checklist = {chart::ChecklistId::COLD_OIL_WARMUP, {}};
        bb.actuators.bus.parking_brake = 1;
        bb.log_event("COLD_OIL_WARMUP_HOLD_1000RPM");
    }

    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.cold_warmup_hold_active = false;
            bb.engine_stall_detected = true;
            bb.abort_reason = chart::AbortReason::POST_START_ENGINE_STALL;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_ENGINE_STALL);
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
            bb.log_event("COLD_OIL_WARMUP_ENGINE_STALL_ABORT");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    bb.cold_warmup_hold_active = true;
    bb.actuators.bus.parking_brake = 1;
    const double err = 1000.0 - bb.sensors.tach_rpm;
    bb.actuators.bus.throttle = static_cast<float>(std::max(
        0.06,
        std::min(
            0.38,
            static_cast<double>(bb.actuators.bus.throttle) +
                std::max(-0.22, std::min(0.22, err * 0.00045)) * bb.dt)));

    if (warm_ok || (now - *start_t_ >= timeout_s)) {
        bb.cold_warmup_hold_active = false;
        bb.log_event("COLD_OIL_WARMUP_COMPLETE");
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void ColdOilWarmupNode::reset() {
    BTNode::reset();
    start_t_.reset();
    stall_since_.reset();
    holding_logged_ = false;
}

WaitEngineRunningNode::WaitEngineRunningNode(std::string name_in, double duration_s_in)
    : BTNode(std::move(name_in)), duration_s(duration_s_in) {}

Status WaitEngineRunningNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!start_t_.has_value()) {
        start_t_ = now;
        stall_since_.reset();
    }

    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.engine_stall_detected = true;
            bb.abort_reason = chart::AbortReason::POST_START_ENGINE_STALL;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_ENGINE_STALL);
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
            bb.log_event("POST_START_ENGINE_STALL_ABORT");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    if (now - *start_t_ >= duration_s) {
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void WaitEngineRunningNode::reset() {
    BTNode::reset();
    start_t_.reset();
    stall_since_.reset();
}

CarbHeatRunupCheckNode::CarbHeatRunupCheckNode(std::string name_in, double max_clear_s_in)
    : BTNode(std::move(name_in)), max_clear_s(max_clear_s_in) {}

Status CarbHeatRunupCheckNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    const double rpm = bb.sensors.tach_rpm;
    const double rough = bb.sensors.engine_roughness_g;

    if (stage_ == CarbHeatCheckStage::INIT) {
        rpm_ema_ = rpm;
        rough_ema_ = rough;
        bb.carb_heat_pre_rpm = rpm;
        bb.actuators.bus.carb_heat = 1;
        t0_ = now;
        min_ch_rpm_ = rpm;
        rate_sample_t_ = now;
        rate_sample_rpm_ = rpm;
        rpm_rate_s_ = 999.0;
        stable_since_.reset();
        ice_suspected_ = false;
        stall_since_.reset();
        stage_ = CarbHeatCheckStage::HEAT_ON;
        bb.log_event("CARB_HEAT_ON_CHECK");
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.actuators.bus.carb_heat = 0;
            bb.engine_stall_detected = true;
            bb.log_event("RUNUP_ENGINE_STALL_DETECTED");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    const double alpha = bb.dt / (0.35 + bb.dt);
    rpm_ema_ += alpha * (rpm - rpm_ema_);
    rough_ema_ += (bb.dt / (0.15 + bb.dt)) * (rough - rough_ema_);

    const double rate_sample_t = rate_sample_t_.value_or(now);
    if (now - rate_sample_t >= 0.5) {
        rpm_rate_s_ = std::abs(rpm_ema_ - rate_sample_rpm_) / std::max(now - rate_sample_t, 1e-4);
        rate_sample_t_ = now;
        rate_sample_rpm_ = rpm_ema_;
    }

    const double t0 = t0_.value_or(now);
    if (stage_ == CarbHeatCheckStage::HEAT_ON) {
        const double elapsed = now - t0;
        if (elapsed >= 0.8) {
            min_ch_rpm_ = std::min(min_ch_rpm_, rpm_ema_);
        }

        if (elapsed >= 1.0 && (rough_ema_ > 0.16 || (rpm_ema_ - min_ch_rpm_) > 25.0)) {
            if (!ice_suspected_) {
                ice_suspected_ = true;
                bb.carb_ice_detected = true;
                bb.log_event("CARB_ICE_DETECTED_CLEARING");
            }
        }

        if (ice_suspected_) {
            if (rough_ema_ < 0.09 && rpm_rate_s_ < 10.0 && elapsed >= 3.5) {
                if (!stable_since_.has_value()) {
                    stable_since_ = now;
                } else if (now - *stable_since_ >= 2.0) {
                    bb.carb_heat_min_rpm = min_ch_rpm_;
                    bb.actuators.bus.carb_heat = 0;
                    t0_ = now;
                    stage_ = CarbHeatCheckStage::HEAT_OFF_VERIFY;
                    bb.log_event("CARB_ICE_CLEARED_HEAT_OFF");
                }
            } else {
                stable_since_.reset();
            }

            if (elapsed >= max_clear_s) {
                bb.carb_heat_min_rpm = min_ch_rpm_;
                bb.actuators.bus.carb_heat = 0;
                t0_ = now;
                stage_ = CarbHeatCheckStage::HEAT_OFF_VERIFY;
                bb.log_event("CARB_ICE_CLEAR_TIMEOUT_HEAT_OFF");
            }
        } else {
            if (elapsed >= 3.5) {
                bb.carb_heat_min_rpm = min_ch_rpm_;
                bb.actuators.bus.carb_heat = 0;
                t0_ = now;
                stage_ = CarbHeatCheckStage::HEAT_OFF_VERIFY;
            }
        }

        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (now - t0 >= 2.5) {
        bb.carb_heat_post_rpm = rpm_ema_;
        if (bb.carb_heat_post_rpm > bb.carb_heat_pre_rpm + 35.0) {
            bb.carb_ice_detected = true;
            bb.log_event("CARB_ICE_CONFIRMED_BY_RPM_RECOVERY");
        }
        bb.log_event("CARB_HEAT_CHECK_COMPLETE");
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void CarbHeatRunupCheckNode::reset() {
    BTNode::reset();
    stage_ = CarbHeatCheckStage::INIT;
    t0_.reset();
    rpm_ema_ = 0.0;
    rough_ema_ = 0.0;
    min_ch_rpm_ = 9999.0;
    stable_since_.reset();
    rate_sample_t_.reset();
    rate_sample_rpm_ = 0.0;
    rpm_rate_s_ = 999.0;
    ice_suspected_ = false;
    stall_since_.reset();
}

MagnetoRunupCheckNode::MagnetoRunupCheckNode(std::string name_in)
    : BTNode(std::move(name_in)) {}

std::optional<Status> MagnetoRunupCheckNode::check_both_stall(
    PilotBlackboard& bb, double now, double grace_s) {
    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= grace_s) {
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            bb.engine_stall_detected = true;
            bb.log_event("RUNUP_ENGINE_STALL_DETECTED");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();
    return std::nullopt;
}

Status MagnetoRunupCheckNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    const double rpm = bb.sensors.tach_rpm;
    const double rough = bb.sensors.engine_roughness_g;

    if (stage_ == MagnetoCheckStage::INIT) {
        rpm_ema_ = rpm;
        rough_ema_ = rough;
        r_rough_max_ = 0.0;
        l_rough_max_ = 0.0;
        r_dead_ = false;
        l_dead_ = false;
        stall_since_.reset();
        t0_ = now;
        stage_ = MagnetoCheckStage::SAMPLE_BASE;
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    const double alpha = bb.dt / (0.25 + bb.dt);
    rpm_ema_ += alpha * (rpm - rpm_ema_);
    rough_ema_ += (bb.dt / (0.15 + bb.dt)) * (rough - rough_ema_);

    const double elapsed = now - t0_.value_or(now);

    if (stage_ == MagnetoCheckStage::SAMPLE_BASE) {
        if (const auto st = check_both_stall(bb, now, 0.35)) {
            return *st;
        }
        if (elapsed >= 0.4) {
            base_right_rpm_ = rpm_ema_;
            bb.baseline_runup_rpm = rpm_ema_;
            bb.actuators.bus.magneto_switch = MAG_RIGHT;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::TEST_RIGHT;
            bb.log_event("MAG_CHECK_RIGHT");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == MagnetoCheckStage::TEST_RIGHT) {
        r_rough_max_ = std::max(r_rough_max_, rough_ema_);
        if ((elapsed >= 0.35 && !bb.sensors.engine_audible_firing) || rpm_ema_ < 1050.0) {
            r_dead_ = !bb.sensors.engine_audible_firing;
            r_rpm_settled_ = std::min(rpm_ema_, rpm);
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::RECOVER_BOTH_1;
            bb.log_event("MAG_RIGHT_SEVERE_DROP");
        } else if (elapsed >= 3.0) {
            r_rpm_settled_ = rpm_ema_;
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::RECOVER_BOTH_1;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == MagnetoCheckStage::RECOVER_BOTH_1) {
        if (const auto st = check_both_stall(bb, now, 0.50)) {
            return *st;
        }
        if (elapsed >= 2.5) {
            base_left_rpm_ = rpm_ema_;
            bb.actuators.bus.magneto_switch = MAG_LEFT;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::TEST_LEFT;
            bb.log_event("MAG_CHECK_LEFT");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == MagnetoCheckStage::TEST_LEFT) {
        l_rough_max_ = std::max(l_rough_max_, rough_ema_);
        if ((elapsed >= 0.35 && !bb.sensors.engine_audible_firing) || rpm_ema_ < 1050.0) {
            l_dead_ = !bb.sensors.engine_audible_firing;
            l_rpm_settled_ = std::min(rpm_ema_, rpm);
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::RECOVER_BOTH_2;
            bb.log_event("MAG_LEFT_SEVERE_DROP");
        } else if (elapsed >= 3.0) {
            l_rpm_settled_ = rpm_ema_;
            bb.actuators.bus.magneto_switch = MAG_BOTH;
            t0_ = now;
            stall_since_.reset();
            stage_ = MagnetoCheckStage::RECOVER_BOTH_2;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (const auto st = check_both_stall(bb, now, 0.50)) {
        return *st;
    }
    if (elapsed < 2.0) {
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    bb.right_mag_drop_rpm = std::max(0.0, base_right_rpm_ - r_rpm_settled_);
    bb.left_mag_drop_rpm = std::max(0.0, base_left_rpm_ - l_rpm_settled_);
    bb.right_mag_dead_detected = r_dead_;
    bb.left_mag_dead_detected = l_dead_;

    const double diff = std::abs(bb.left_mag_drop_rpm - bb.right_mag_drop_rpm);
    const bool passed = (!r_dead_) && (!l_dead_) &&
                        (bb.right_mag_drop_rpm <= MAX_DROP_RPM) &&
                        (bb.left_mag_drop_rpm <= MAX_DROP_RPM) &&
                        (diff <= MAX_DIFF_RPM) &&
                        (r_rough_max_ < 0.22) &&
                        (l_rough_max_ < 0.22);

    reset();
    if (passed) {
        bb.log_event("MAG_CHECK_PASSED");
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    bb.log_event("MAG_CHECK_OUT_OF_LIMITS");
    last_status = Status::FAILURE;
    return Status::FAILURE;
}

void MagnetoRunupCheckNode::reset() {
    BTNode::reset();
    stage_ = MagnetoCheckStage::INIT;
    t0_.reset();
    rpm_ema_ = 1700.0;
    rough_ema_ = 0.0;
    base_right_rpm_ = 1700.0;
    base_left_rpm_ = 1700.0;
    r_rpm_settled_ = 1700.0;
    l_rpm_settled_ = 1700.0;
    r_rough_max_ = 0.0;
    l_rough_max_ = 0.0;
    r_dead_ = false;
    l_dead_ = false;
    stall_since_.reset();
}

PlugBurnoffNode::PlugBurnoffNode(std::string name_in, double burn_duration_s_in)
    : BTNode(std::move(name_in)), burn_duration_s(burn_duration_s_in) {}

Status PlugBurnoffNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    const double rpm = bb.sensors.tach_rpm;
    const double egt = bb.sensors.egt_f;

    if (stage_ == PlugBurnoffStage::INIT) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::PlugBurnoff);
        bb.burnoff_attempts += 1;
        bb.actuators.bus.magneto_switch = MAG_BOTH;
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.mixture = 1.0f;
        t0_ = now;
        egt_ema_ = egt;
        rpm_ema_ = rpm;
        peak_egt_ = egt;
        peak_mixture_ = 1.0;
        stall_since_.reset();
        stage_ = PlugBurnoffStage::SET_2100;
        bb.log_event("PLUG_BURNOFF_STARTED");
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.actuators.bus.mixture = 1.0f;
            bb.actuators.bus.carb_heat = 0;
            bb.engine_stall_detected = true;
            bb.log_event("RUNUP_ENGINE_STALL_DETECTED");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    egt_ema_ += (bb.dt / (0.35 + bb.dt)) * (egt - egt_ema_);
    rpm_ema_ += (bb.dt / (0.25 + bb.dt)) * (rpm - rpm_ema_);

    const double t0 = t0_.value_or(now);
    if (stage_ == PlugBurnoffStage::SET_2100) {
        const double err = 2100.0 - rpm_ema_;
        bb.actuators.bus.throttle = static_cast<float>(std::max(
            0.20,
            std::min(
                0.95,
                static_cast<double>(bb.actuators.bus.throttle) +
                    std::max(-0.40, std::min(0.40, err * 0.0007)) * bb.dt)));
        if (std::abs(err) <= 45.0 || (now - t0 >= 6.0)) {
            stage_ = PlugBurnoffStage::LEAN_TO_PEAK_EGT;
            t0_ = now;
            last_step_t_ = now;
            peak_egt_ = egt_ema_;
            peak_mixture_ = static_cast<double>(bb.actuators.bus.mixture);
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == PlugBurnoffStage::LEAN_TO_PEAK_EGT) {
        const double err = 2100.0 - rpm_ema_;
        bb.actuators.bus.throttle = static_cast<float>(std::max(
            0.20,
            std::min(
                0.95,
                static_cast<double>(bb.actuators.bus.throttle) +
                    std::max(-0.25, std::min(0.25, err * 0.0004)) * bb.dt)));
        if (egt_ema_ > peak_egt_) {
            peak_egt_ = egt_ema_;
            peak_mixture_ = static_cast<double>(bb.actuators.bus.mixture);
        }

        if (now - last_step_t_.value_or(now) >= 0.75) {
            last_step_t_ = now;
            if ((peak_egt_ - egt_ema_) >= 12.0 || bb.actuators.bus.mixture <= 0.40f || rpm_ema_ < 1800.0) {
                bb.actuators.bus.mixture = static_cast<float>(std::min(1.0, peak_mixture_ + 0.02));
                t0_ = now;
                stage_ = PlugBurnoffStage::HOLD_BURN;
                bb.log_event("PLUG_BURNOFF_PEAK_EGT_HOLD");
            } else {
                bb.actuators.bus.mixture =
                    static_cast<float>(std::max(0.38, static_cast<double>(bb.actuators.bus.mixture) - 0.035));
            }
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == PlugBurnoffStage::HOLD_BURN) {
        const double err = 2100.0 - rpm_ema_;
        bb.actuators.bus.throttle = static_cast<float>(std::max(
            0.20,
            std::min(
                0.95,
                static_cast<double>(bb.actuators.bus.throttle) +
                    std::max(-0.25, std::min(0.25, err * 0.0004)) * bb.dt)));
        if (now - t0 >= burn_duration_s) {
            bb.actuators.bus.mixture = 1.0f;
            t0_ = now;
            stage_ = PlugBurnoffStage::ENRICH_RECOVER;
            bb.log_event("PLUG_BURNOFF_COMPLETE_ENRICHING");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    bb.actuators.bus.mixture = 1.0f;
    if (now - t0 >= 1.5) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RunupDiagnostics);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void PlugBurnoffNode::reset() {
    BTNode::reset();
    stage_ = PlugBurnoffStage::INIT;
    t0_.reset();
    last_step_t_.reset();
    stall_since_.reset();
}

IdleCheckNode::IdleCheckNode(std::string name_in) : BTNode(std::move(name_in)) {}

Status IdleCheckNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!t0_.has_value()) {
        t0_ = now;
        stall_since_.reset();
        bb.actuators.bus.throttle = 0.0f;
        bb.actuators.bus.carb_heat = bb.carb_ice_detected ? 1 : 0;
        bb.log_event("RUNUP_IDLE_CHECK");
    }

    if (engine_stalled_cue(bb)) {
        if (!stall_since_.has_value()) {
            stall_since_ = now;
        } else if (now - *stall_since_ >= 0.35) {
            bb.actuators.bus.carb_heat = 0;
            bb.engine_stall_detected = true;
            bb.log_event("RUNUP_ENGINE_STALL_DETECTED");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }
    stall_since_.reset();

    if (now - *t0_ < 2.8) {
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    bb.idle_check_rpm = bb.sensors.tach_rpm;
    bb.actuators.bus.carb_heat = 0;
    const bool ok = (bb.idle_check_rpm >= 500.0 && bb.idle_check_rpm <= 850.0);
    reset();
    if (ok) {
        bb.log_event("IDLE_CHECK_PASSED");
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }
    bb.log_event("IDLE_CHECK_FAILED");
    last_status = Status::FAILURE;
    return Status::FAILURE;
}

void IdleCheckNode::reset() {
    BTNode::reset();
    t0_.reset();
    stall_since_.reset();
}

WaitPropStoppedNode::WaitPropStoppedNode(std::string name_in, double timeout_s_in)
    : BTNode(std::move(name_in)), timeout_s(timeout_s_in) {}

Status WaitPropStoppedNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!t0_.has_value()) {
        t0_ = now;
        bb.actuators.bus.throttle = 0.0f;
        bb.actuators.bus.mixture = 0.0f;
        bb.actuators.bus.carb_heat = 0;
        bb.log_event("MIXTURE_ICO");
    }

    if (bb.sensors.tach_rpm < 30.0 || (now - *t0_ >= timeout_s)) {
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void WaitPropStoppedNode::reset() {
    BTNode::reset();
    t0_.reset();
}

BTNodePtr build_shutdown_tree(std::string name) {
    auto pre_shutdown = std::make_shared<Action>(
        "PreShutdownSwitchesOff",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            if (bb.phase != chart::FlightPhase::EmergencyShutdown &&
                bb.phase != chart::FlightPhase::TaxiAbortToRamp) {
                (void)chart::transition_phase(bb.phase, chart::FlightPhase::ShutdownAndSecure);
            }
            bb.active_checklist = {chart::ChecklistId::SHUTDOWN_AND_SECURE, {}};
            bb.actuators.bus.parking_brake = 1;
            bb.actuators.bus.left_brake = 0.0f;
            bb.actuators.bus.right_brake = 0.0f;
            bb.actuators.bus.avionics_master = 0;
            bb.actuators.bus.pitot_heat = 0;
            bb.actuators.bus.landing_light = 0;
            bb.actuators.bus.taxi_light = 0;
            bb.actuators.bus.nav_lights = 0;
            bb.actuators.bus.strobe_lights = 0;
            bb.log_event("AVIONICS_AND_LIGHTS_OFF");
            return Status::SUCCESS;
        });

    auto secure_switches = std::make_shared<Action>(
        "SecureMagsAndMasterOff",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            bb.actuators.bus.magneto_switch = MAG_OFF;
            bb.actuators.bus.beacon_light = 0;
            bb.actuators.bus.master_alt = 0;
            bb.actuators.bus.master_bat = 0;
            bb.actuators.bus.flaps_detent_deg = 0;
            if (bb.outcome == chart::MissionOutcome::IN_PROGRESS) {
                (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::SHUTDOWN_COMPLETE);
            }
            bb.log_event("SHUTDOWN_COMPLETE");
            return Status::SUCCESS;
        });

    return std::make_shared<Sequence>(
        std::move(name),
        std::vector<BTNodePtr>{
            pre_shutdown,
            std::make_shared<WaitPropStoppedNode>("MixtureIcoWaitPropStop"),
            secure_switches,
        },
        BtMemoryPolicy::WITH_MEMORY);
}

BTNodePtr build_cold_start_tree(int extra_prime_strokes) {
    auto before_start = std::make_shared<Action>(
        "ConfigureBeforeStart",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::ColdAndDark);
            bb.active_checklist = {chart::ChecklistId::COLD_AND_DARK_STARTUP, {}};
            bb.actuators.bus.parking_brake = 1;
            bb.actuators.bus.left_brake = 0.0f;
            bb.actuators.bus.right_brake = 0.0f;
            bb.actuators.bus.avionics_master = 0;
            bb.actuators.bus.pitot_heat = 0;
            bb.actuators.bus.landing_light = 0;
            bb.actuators.bus.taxi_light = 0;
            bb.actuators.bus.nav_lights = 0;
            bb.actuators.bus.strobe_lights = 0;
            bb.actuators.bus.carb_heat = 0;
            bb.actuators.bus.flaps_detent_deg = 0;
            bb.actuators.bus.fuel_selector = FUEL_SEL_BOTH;
            bb.actuators.bus.throttle = 0.0f;
            bb.actuators.bus.mixture = 0.0f;
            bb.actuators.bus.magneto_switch = MAG_OFF;
            bb.actuators.bus.master_bat = 1;
            bb.actuators.bus.master_alt = 1;
            bb.actuators.bus.beacon_light = 1;
            bb.log_event("BEFORE_START_CHECKLIST_SET");
            return Status::SUCCESS;
        });

    auto check_bus_fuel = std::make_shared<Condition>(
        "VerifyBusAndFuel",
        [](const PilotBlackboard& bb) {
            return bb.sensors.bus_voltage_v >= 21.0 &&
                   (bb.sensors.fuel_left_gal + bb.sensors.fuel_right_gal) > 2.0;
        });

    auto mark_preflight_abort = std::make_shared<Action>(
        "MarkPreflightAbort",
        [](PilotBlackboard& bb) {
            bb.abort_reason = chart::AbortReason::PREFLIGHT_BUS_OR_FUEL_FAIL;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_PREFLIGHT);
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
            bb.log_event("PREFLIGHT_BUS_OR_FUEL_ABORT");
            return Status::SUCCESS;
        });

    auto mark_start_failed = std::make_shared<Action>(
        "MarkStartAbort",
        [](PilotBlackboard& bb) {
            bb.abort_reason = chart::AbortReason::ENGINE_START_FAILED;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_START_FAILURE);
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
            bb.log_event("ENGINE_START_ABORT");
            return Status::SUCCESS;
        });

    auto start_selector = std::make_shared<Selector>(
        "StartOrFloodedRecovery",
        std::vector<BTNodePtr>{
            std::make_shared<NormalCrankNode>("NormalCrank", 5.0),
            std::make_shared<FloodedStartRecoveryNode>("FloodedStartRecovery", 9.0),
            std::make_shared<Sequence>(
                "AbortStart",
                std::vector<BTNodePtr>{
                    mark_start_failed,
                    build_shutdown_tree("StartAbortShutdown"),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);

    return std::make_shared<Sequence>(
        "ColdAndDarkStartup",
        std::vector<BTNodePtr>{
            before_start,
            std::make_shared<WaitDuration>("WaitBusSettle", 0.2),
            std::make_shared<Selector>(
                "PreflightCheckOrAbort",
                std::vector<BTNodePtr>{
                    std::make_shared<Sequence>(
                        "PreflightNominal",
                        std::vector<BTNodePtr>{
                            check_bus_fuel,
                            std::make_shared<PrimeEngineNode>("PrimeEngine", extra_prime_strokes),
                            start_selector,
                        },
                        BtMemoryPolicy::WITH_MEMORY),
                    std::make_shared<Sequence>(
                        "PreflightAbort",
                        std::vector<BTNodePtr>{
                            mark_preflight_abort,
                            build_shutdown_tree("PreflightAbortShutdown"),
                        },
                        BtMemoryPolicy::WITH_MEMORY),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);
}

BTNodePtr build_post_start_tree() {
    auto enable_avionics = std::make_shared<Action>(
        "EnableAvionicsAfterStart",
        [](PilotBlackboard& bb) {
            bb.actuators.bus.avionics_master = 1;
            bb.log_event("AVIONICS_MASTER_ON");
            return Status::SUCCESS;
        });

    return std::make_shared<Selector>(
        "PostStartOrAbort",
        std::vector<BTNodePtr>{
            std::make_shared<Sequence>(
                "PostStartNominal",
                std::vector<BTNodePtr>{
                    std::make_shared<PostStartOilPressureCheck>("VerifyOilPressure", 26.0),
                    enable_avionics,
                    std::make_shared<WaitEngineRunningNode>("WaitAvionicsAndGyros", 2.0),
                    std::make_shared<ColdOilWarmupNode>("PostStartColdOilWarmup", 55.0, 94.0, 110.0),
                },
                BtMemoryPolicy::WITH_MEMORY),
            build_shutdown_tree("PostStartAbortShutdown"),
        },
        BtMemoryPolicy::WITH_MEMORY);
}

BTNodePtr build_runup_tree() {
    auto enter_runup = std::make_shared<Action>(
        "EnterRunupConfig",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::RunupDiagnostics);
            bb.active_checklist = {chart::ChecklistId::RUNUP_DIAGNOSTICS, {}};
            bb.engine_stall_detected = false;
            bb.actuators.bus.parking_brake = 1;
            bb.actuators.bus.left_brake = 0.85f;
            bb.actuators.bus.right_brake = 0.85f;
            bb.actuators.bus.aileron = 0.0f;
            bb.actuators.bus.elevator = 0.0f;
            bb.actuators.bus.rudder = 0.0f;
            bb.actuators.bus.mixture = 1.0f;
            bb.actuators.bus.fuel_selector = FUEL_SEL_BOTH;
            bb.actuators.bus.carb_heat = 0;
            bb.log_event("RUNUP_INITIATED");
            return Status::SUCCESS;
        });

    auto can_burnoff = std::make_shared<Condition>(
        "EligibleForPlugBurnoff",
        [](const PilotBlackboard& bb) {
            return bb.burnoff_attempts == 0 && !bb.engine_stall_detected &&
                   !bb.left_mag_dead_detected && !bb.right_mag_dead_detected;
        });

    auto mark_mag_abort = std::make_shared<Action>(
        "DeclareMagAbort",
        [](PilotBlackboard& bb) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::TaxiAbortToRamp);
            bb.abort_reason = chart::AbortReason::PERSISTENT_MAG_FAULT;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_MAG_FAULT);
            bb.log_event("PERSISTENT_MAG_FAULT_ABORT");
            return Status::SUCCESS;
        });

    auto verify_gauges = std::make_shared<Condition>(
        "VerifyVacuumOilVolts",
        [](const PilotBlackboard& bb) {
            return bb.sensors.oil_pressure_psi >= 25.0 &&
                   bb.sensors.vacuum_inhg >= 4.2 &&
                   bb.sensors.bus_voltage_v >= 26.0;
        });

    auto mark_runup_passed = std::make_shared<Action>(
        "MarkRunupPassed",
        [](PilotBlackboard& bb) {
            bb.runup_passed = true;
            bb.actuators.bus.left_brake = 0.0f;
            bb.actuators.bus.right_brake = 0.0f;
            bb.log_event("RUNUP_PASSED");
            if (!bb.shutdown_after_runup) {
                (void)chart::transition_phase(bb.phase, chart::FlightPhase::HoldShort);
                (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::READY_FOR_TAKEOFF);
            }
            return Status::SUCCESS;
        });

    auto mag_branch = std::make_shared<Selector>(
        "MagCheckWithBurnoff",
        std::vector<BTNodePtr>{
            std::make_shared<MagnetoRunupCheckNode>("InitialMagnetoCheck"),
            std::make_shared<Sequence>(
                "BurnoffAndRetest",
                std::vector<BTNodePtr>{
                    can_burnoff,
                    std::make_shared<PlugBurnoffNode>("HighRpmLeanBurnoff", 20.0),
                    std::make_shared<SetTargetRpm>(
                        "ReturnTo1700ForRetest",
                        SetTargetRpmSpec{1700.0, 30.0, 1.5}),
                    std::make_shared<MagnetoRunupCheckNode>("PostBurnoffMagnetoRetest"),
                },
                BtMemoryPolicy::WITH_MEMORY),
            std::make_shared<Sequence>(
                "PersistentMagFaultAbort",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "NotEngineStall", [](const PilotBlackboard& bb) { return !bb.engine_stall_detected; }),
                    mark_mag_abort,
                    build_shutdown_tree("MagAbortShutdown"),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);

    auto make_mark_sys_abort = [](const std::string& node_name) {
        return std::make_shared<Action>(
            node_name,
            [](PilotBlackboard& bb) {
                if (bb.engine_stall_detected) {
                    (void)chart::transition_phase(bb.phase, chart::FlightPhase::EmergencyShutdown);
                    bb.abort_reason = chart::AbortReason::RUNUP_ENGINE_STALL;
                    (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_ENGINE_STALL);
                    bb.log_event("RUNUP_ENGINE_STALL_ABORT");
                } else {
                    (void)chart::transition_phase(bb.phase, chart::FlightPhase::TaxiAbortToRamp);
                    bb.abort_reason = chart::AbortReason::RUNUP_SYSTEM_FAULT;
                    (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_SYSTEM_FAULT);
                    bb.log_event("RUNUP_SYSTEM_FAULT_ABORT");
                }
                return Status::SUCCESS;
            });
    };

    auto nominal_post_mag = std::make_shared<Selector>(
        "PostMagChecksOrAbort",
        std::vector<BTNodePtr>{
            std::make_shared<Sequence>(
                "PostMagChecks",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "NotAbortedDuringMagCheck",
                        [](const PilotBlackboard& bb) { return bb.abort_reason == chart::AbortReason::NONE; }),
                    verify_gauges,
                    std::make_shared<IdleCheckNode>("IdleCheck"),
                    std::make_shared<SetTargetRpm>(
                        "Restore1000Rpm",
                        SetTargetRpmSpec{1000.0, 30.0, 1.0}),
                    mark_runup_passed,
                },
                BtMemoryPolicy::WITH_MEMORY),
            std::make_shared<Sequence>(
                "SystemFaultAbort",
                std::vector<BTNodePtr>{
                    make_mark_sys_abort("DeclareSystemAbort"),
                    build_shutdown_tree("SystemAbortShutdown"),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);

    auto runup_sequence = std::make_shared<Sequence>(
        "RunupDiagnostics",
        std::vector<BTNodePtr>{
            std::make_shared<ColdOilWarmupNode>("RunupColdOilWarmup", 75.0, 92.0, 95.0),
            enter_runup,
            std::make_shared<Selector>(
                "Set1700OrSuspectCarbIce",
                std::vector<BTNodePtr>{
                    std::make_shared<SetTargetRpm>(
                        "Set1700RpmInitial",
                        SetTargetRpmSpec{1700.0, 30.0, 1.5, 10.0}),
                    std::make_shared<Sequence>(
                        "SuspectCarbIceIfRunning",
                        std::vector<BTNodePtr>{
                            std::make_shared<Condition>(
                                "EngineNotStalled",
                                [](const PilotBlackboard& bb) { return !bb.engine_stall_detected; }),
                            std::make_shared<Action>(
                                "LowPowerSuspectCarbIce",
                                [](PilotBlackboard& bb) {
                                    bb.log_event("LOW_RUNUP_POWER_CHECKING_CARB_HEAT");
                                    return Status::SUCCESS;
                                }),
                        },
                        BtMemoryPolicy::WITH_MEMORY),
                },
                BtMemoryPolicy::WITH_MEMORY),
            std::make_shared<CarbHeatRunupCheckNode>("CarbHeatCheck"),
            std::make_shared<SetTargetRpm>(
                "ReTrim1700AfterCarbHeat",
                SetTargetRpmSpec{1700.0, 30.0, 1.2}),
            mag_branch,
            std::make_shared<Selector>(
                "FinishOrAlreadyAborted",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "AlreadyAborted",
                        [](const PilotBlackboard& bb) { return bb.abort_reason != chart::AbortReason::NONE; }),
                    nominal_post_mag,
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);

    return std::make_shared<Selector>(
        "RunupOrAbortShutdown",
        std::vector<BTNodePtr>{
            runup_sequence,
            std::make_shared<Sequence>(
                "RunupFailureShutdown",
                std::vector<BTNodePtr>{
                    make_mark_sys_abort("DeclareRunupAbort"),
                    build_shutdown_tree("RunupAbortShutdown"),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);
}

BTNodePtr build_phase1_ground_mission_tree(int extra_prime_strokes, bool shutdown_after_runup) {
    auto should_shutdown = [shutdown_after_runup](const PilotBlackboard& bb) {
        return bb.shutdown_after_runup || shutdown_after_runup;
    };

    std::vector<BTNodePtr> steps{
        build_cold_start_tree(extra_prime_strokes),
        std::make_shared<Selector>(
            "PostStartGate",
            std::vector<BTNodePtr>{
                std::make_shared<Condition>(
                    "AbortedInStart",
                    [](const PilotBlackboard& bb) { return bb.abort_reason != chart::AbortReason::NONE; }),
                build_post_start_tree(),
            },
            BtMemoryPolicy::WITH_MEMORY),
        std::make_shared<Selector>(
            "RunupGate",
            std::vector<BTNodePtr>{
                std::make_shared<Condition>(
                    "AbortedBeforeRunup",
                    [](const PilotBlackboard& bb) { return bb.abort_reason != chart::AbortReason::NONE; }),
                build_runup_tree(),
            },
            BtMemoryPolicy::WITH_MEMORY),
        std::make_shared<Selector>(
            "OptionalShutdownGate",
            std::vector<BTNodePtr>{
                std::make_shared<Condition>(
                    "SkipShutdown",
                    [should_shutdown](PilotBlackboard& bb) {
                        return bb.abort_reason != chart::AbortReason::NONE || !should_shutdown(bb);
                    }),
                build_shutdown_tree("MissionShutdownAndSecure"),
            },
            BtMemoryPolicy::WITH_MEMORY),
    };

    return std::make_shared<Timeout>(
        "Phase1GroundMissionTimeout",
        std::make_shared<Sequence>("Phase1GroundMission", std::move(steps), BtMemoryPolicy::WITH_MEMORY),
        240.0);
}

}  // namespace leftseat::pilot::executive
