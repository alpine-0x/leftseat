#ifndef LEFTSEAT_FCC_MVS_SIMPLEX_H
#define LEFTSEAT_FCC_MVS_SIMPLEX_H

#include <stdint.h>

#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc_spec_constants.h"
#include "leftseat/fcc/gfc_modes.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FCC_MVS_TRIP_TICKS FCC_MVS_TRIP_TICKS_SPEC /* 0.25 s at 60 Hz */
#define FCC_MVS_EPS_CMP    FCC_MVS_EPS_CMP_SPEC

typedef struct {
    uint8_t redundancy_mode; /* FccRedundancyMode_t */
    uint8_t active_lane;     /* FccActiveLane_t */
    uint8_t lane_healthy[MAX_FCC_LANES];
    uint8_t miscompare_ticks[MAX_FCC_LANES];
    uint8_t duplex_miscompare_ticks;
    uint8_t _pad[3];
} FccMvsState_t;

void fcc_mvs_simplex_reset(FccMvsState_t *mvs);

/* Exposed directly so CBMC harnesses can verify MVS + MON without trig */
void fcc_mvs_simplex_step(
    FccMvsState_t *mvs,
    const FccControlSurfaceTarget_t lane_cmd[MAX_FCC_LANES],
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    FccControlSurfaceTarget_t *out
);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_MVS_SIMPLEX_H */
