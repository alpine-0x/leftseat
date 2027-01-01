#include "leftseat/fcc/fcc.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#include <stddef.h>
#include <string.h>

_Static_assert(FCC_FAULT_MAX_LANES == MAX_FCC_LANES, "FCC fault bus lane count must match MAX_FCC_LANES");
_Static_assert(FCC_MAX_LANES == MAX_FCC_LANES, "FCC_MAX_LANES must match MAX_FCC_LANES");
_Static_assert(FCC_ADAHRS_CHANNELS == MAX_ADAHRS_CHANNELS, "FCC_ADAHRS_CHANNELS must match MAX_ADAHRS_CHANNELS");

void fcc_guidance_cmd_init(FccGuidanceCmd_t *cmd) {
    if (cmd == NULL) {
        return;
    }
    memset(cmd, 0, sizeof(*cmd));
    cmd->max_bank_deg = 25.0f;
    cmd->target_ias_kt = 75.0f;
    cmd->min_vs_fpm = -750.0f;
    cmd->max_vs_fpm = 750.0f;
    cmd->min_pitch_deg = -8.0f;
    cmd->max_pitch_deg = 12.5f;
    cmd->min_throttle = 0.0f;
    cmd->max_throttle = 1.0f;
    cmd->fuel_selector = (uint8_t)FUEL_SEL_BOTH;
    cmd->magneto_switch = (uint8_t)MAG_OFF;
    cmd->parking_brake = 1u;
    cmd->primer_locked = 1u;
    cmd->esp_enabled = 1u;
    cmd->kollsman_inhg = 29.92f;
    cmd->com_freq_mhz = 118.60f;
    cmd->nav_freq_mhz = 114.10f;
    cmd->squawk_code = 1200u;
}

void fcc_init(FccState_t *fcc) {
    if (fcc == NULL) {
        return;
    }
    memset(fcc, 0, sizeof(*fcc));
    adahrs_voter_reset(&fcc->voter);
    fcc_lanes_reset(&fcc->lanes);
    fcc_mvs_simplex_reset(&fcc->mvs);
    fcc_actuators_reset(&fcc->actuators);
}

void fcc_reset_fault_latches(FccState_t *fcc) {
    if (fcc == NULL) {
        return;
    }
    adahrs_voter_reset(&fcc->voter);
    fcc_lanes_reset_fault_state(&fcc->lanes);
    fcc_mvs_simplex_reset(&fcc->mvs);
}

void fcc_step(
    FccState_t *fcc,
    const TriplexAdahrsBus_t *adahrs,
    const FccGuidanceCmd_t *guidance,
    const FccFaultInjectionBus_t *faults,
    float dt,
    CockpitActuatorBus_t *actuators_out
) {
    FccGuidanceCmd_t default_guidance;
    const FccGuidanceCmd_t *eff_guidance;

    if (fcc == NULL || actuators_out == NULL) {
        return;
    }

    if (guidance == NULL) {
        fcc_guidance_cmd_init(&default_guidance);
        eff_guidance = &default_guidance;
    } else {
        eff_guidance = guidance;
    }

    /* 1. Triplex ADAHRS SSM + Median/Cross-check Voter */
    adahrs_voter_step(&fcc->voter, adahrs, faults, &fcc->last_sensors);

    /* 2. GFC-500 Flight Director V-bar target computation */
    fcc_compute_flight_director(
        &fcc->last_sensors,
        eff_guidance,
        &fcc->fd_pitch_deg,
        &fcc->fd_roll_deg,
        &fcc->fd_active
    );

    /* 3. Three dissimilar DAL-A FCC lanes (with optional FccFaultInjectionBus hook) */
    fcc_lanes_step(
        &fcc->lanes,
        &fcc->last_sensors,
        eff_guidance,
        faults,
        dt,
        fcc->last_lane_outputs
    );

    /* 4. Mid-Value Selector, 0-tick NaN isolation, 0.25s comparator failover, & MON Simplex */
    fcc_mvs_simplex_step(
        &fcc->mvs,
        fcc->last_lane_outputs,
        &fcc->last_sensors,
        eff_guidance,
        &fcc->last_voted_output
    );

    /* 5. Unconditional Actuator Safety Interlocks (both AUTO & MANUAL paths) */
    fcc_actuators_apply(
        &fcc->actuators,
        &fcc->last_sensors,
        eff_guidance,
        &fcc->last_voted_output,
        dt,
        actuators_out
    );
}
