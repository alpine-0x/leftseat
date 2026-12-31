#ifndef LEFTSEAT_FCC_H
#define LEFTSEAT_FCC_H

#include <stdint.h>

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_lanes.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/gfc_modes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    AdahrsVoterState_t        voter;
    FccLanesState_t           lanes;
    FccMvsState_t             mvs;
    FccActuatorState_t        actuators;

    AdahrsVoterOutput_t       last_sensors;
    FccControlSurfaceTarget_t last_lane_outputs[MAX_FCC_LANES];
    FccControlSurfaceTarget_t last_voted_output;

    float                     fd_pitch_deg;
    float                     fd_roll_deg;
    uint8_t                   fd_active;
    uint8_t                   _pad[3];
} FccState_t;

void fcc_init(FccState_t *fcc);
void fcc_reset_fault_latches(FccState_t *fcc);

void fcc_step(
    FccState_t *fcc,
    const TriplexAdahrsBus_t *adahrs,
    const FccGuidanceCmd_t *guidance,
    const FccFaultInjectionBus_t *faults,
    float dt,
    CockpitActuatorBus_t *actuators_out
);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_H */
