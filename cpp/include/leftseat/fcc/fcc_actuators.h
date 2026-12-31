#ifndef LEFTSEAT_FCC_ACTUATORS_H
#define LEFTSEAT_FCC_ACTUATORS_H

#include <stdint.h>

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/gfc_modes.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float   prev_aileron;
    float   prev_elevator;
    float   prev_rudder;
    float   prev_elevator_trim;
    uint8_t initialized;
    uint8_t _pad[3];
} FccActuatorState_t;

void fcc_actuators_reset(FccActuatorState_t *act_state);

/* Unconditional safety interlocks + ESP + qbar rate limiter for BOTH AUTO & MANUAL */
void fcc_actuators_apply(
    FccActuatorState_t *act_state,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const FccControlSurfaceTarget_t *auto_target,
    float dt,
    CockpitActuatorBus_t *out
);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_ACTUATORS_H */
