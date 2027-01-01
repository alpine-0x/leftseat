#ifndef LEFTSEAT_BUS_FCC_FAULT_BUS_H
#define LEFTSEAT_BUS_FCC_FAULT_BUS_H

#include <stdint.h>

#include "leftseat/bus/arinc429.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FCC_FAULT_MAX_LANES 3

typedef enum {
    FCC_FAULT_NONE         = 0,
    FCC_FAULT_HARDOVER_POS = 1,
    FCC_FAULT_HARDOVER_NEG = 2,
    FCC_FAULT_FREEZE       = 3,
    FCC_FAULT_NAN_INF      = 4,
    FCC_FAULT_SLOW_DRIFT   = 5,
    FCC_FAULT_POLARITY_INV = 6
} FccLaneFaultMode_t;

/* Explicit hardware fault-injection bus (only legal fault entry into FCC) */
typedef struct {
    uint8_t lane_fault_mode[FCC_FAULT_MAX_LANES];
    uint8_t _pad0;
    float   lane_fault_param[FCC_FAULT_MAX_LANES];
    uint8_t adahrs_ssm_override[MAX_ADAHRS_CHANNELS]; /* 0xFF = no override, 0..3 = Arinc429Ssm_t */
    uint8_t adahrs_inject_nan[MAX_ADAHRS_CHANNELS];   /* 1 = inject NaN into channel */
    uint8_t _pad1[2];
} FccFaultInjectionBus_t;

void fcc_fault_injection_bus_init(FccFaultInjectionBus_t *bus);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_BUS_FCC_FAULT_BUS_H */
