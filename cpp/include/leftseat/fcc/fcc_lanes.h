#ifndef LEFTSEAT_FCC_LANES_H
#define LEFTSEAT_FCC_LANES_H

#include <stdint.h>

#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/gfc_modes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    /* LANE_A: TECS + L1 nonlinear guidance */
    float   a_thr_int;
    float   a_pitch_int_deg;
    float   a_ele_trim;
    float   a_ele_int;
    float   a_roll_int;
    float   a_yaw_int;
    float   a_prev_ias_mps;
    float   a_ias_dot_mps2;
    uint8_t a_initialized;

    /* LANE_B: Decoupled state-feedback PI/PD */
    float   b_alt_int;
    float   b_ias_int;
    float   b_ele_int;
    float   b_roll_int;
    float   b_yaw_int;
    float   b_trim;
    uint8_t b_initialized;

    /* LANE_C: Inner-outer attitude/rate cascade */
    float   c_pitch_int_deg;
    float   c_q_int;
    float   c_p_int;
    float   c_thr_int;
    float   c_yaw_int;
    float   c_trim;
    uint8_t c_initialized;

    uint8_t _pad0;

    /* Fault-injection runtime state (freeze / drift) */
    float   fault_freeze_ail[MAX_FCC_LANES];
    float   fault_freeze_ele[MAX_FCC_LANES];
    float   fault_freeze_rud[MAX_FCC_LANES];
    float   fault_freeze_thr[MAX_FCC_LANES];
    float   fault_drift_accum[MAX_FCC_LANES];
    uint8_t fault_frozen[MAX_FCC_LANES];
    uint8_t _pad1;
} FccLanesState_t;

void fcc_lanes_reset(FccLanesState_t *lanes);
void fcc_lanes_reset_fault_state(FccLanesState_t *lanes);

void fcc_compute_flight_director(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float *fd_pitch_deg_out,
    float *fd_roll_deg_out,
    uint8_t *fd_active_out
);

void fcc_lanes_step(
    FccLanesState_t *lanes,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const FccFaultInjectionBus_t *faults,
    float dt,
    FccControlSurfaceTarget_t out_lanes[MAX_FCC_LANES]
);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_LANES_H */
