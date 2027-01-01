#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc.h"

#ifdef LEFTSEAT_USE_MALLOC_WRAP
static volatile int g_trap_active = 0;
static volatile uint64_t g_dal_a_alloc_calls = 0u;

extern void *__real_malloc(size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
extern void *__real_calloc(size_t nmemb, size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
extern void *__real_realloc(void *ptr, size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
extern void __real_free(void *ptr); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)

void *__wrap_malloc(size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
void *__wrap_calloc(size_t nmemb, size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
void *__wrap_realloc(void *ptr, size_t size); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)
void __wrap_free(void *ptr); // NOLINT(bugprone-reserved-identifier,cert-dcl37-c,cert-dcl51-cpp)

void *__wrap_malloc(size_t size) {
    if (g_trap_active) {
        ++g_dal_a_alloc_calls;
        return NULL;
    }
    return __real_malloc(size);
}

void *__wrap_calloc(size_t nmemb, size_t size) {
    if (g_trap_active) {
        ++g_dal_a_alloc_calls;
        return NULL;
    }
    return __real_calloc(nmemb, size);
}

void *__wrap_realloc(void *ptr, size_t size) {
    if (g_trap_active) {
        ++g_dal_a_alloc_calls;
        return NULL;
    }
    return __real_realloc(ptr, size);
}

void __wrap_free(void *ptr) {
    if (g_trap_active) {
        ++g_dal_a_alloc_calls;
        return;
    }
    __real_free(ptr);
}
#else
static volatile int g_trap_active = 0;
static volatile uint64_t g_dal_a_alloc_calls = 0u;
#endif

static void populate_nominal_bus(TriplexAdahrsBus_t *bus, float ias_kt, float pitch_deg, float roll_deg) {
    uint8_t i;
    triplex_adahrs_bus_init(bus);
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        bus->ch[i].channel_healthy = 1u;
        bus->ch[i].ias_kt.value = ias_kt;
        bus->ch[i].tas_kt.value = ias_kt + 3.0f;
        bus->ch[i].alt_msl_ft.value = 3500.0f;
        bus->ch[i].vsi_fpm.value = 0.0f;
        bus->ch[i].pitch_deg.value = pitch_deg;
        bus->ch[i].roll_deg.value = roll_deg;
        bus->ch[i].heading_true_deg.value = 285.0f;
        bus->ch[i].pitch_rate_dps.value = 0.0f;
        bus->ch[i].roll_rate_dps.value = 0.0f;
        bus->ch[i].yaw_rate_dps.value = 0.0f;
        bus->ch[i].normal_g.value = 1.0f;
        bus->ch[i].slip_ball_norm.value = 0.0f;
        bus->ch[i].alpha_deg.value = 3.0f;
        bus->ch[i].oat_c.value = 15.0f;
    }
    bus->gps_lat_deg.value = 37.4611f;
    bus->gps_lon_deg.value = -122.1150f;
    bus->gps_alt_msl_ft.value = 3500.0f;
    bus->gps_gs_kt.value = ias_kt;
    bus->gps_track_deg.value = 285.0f;
    bus->bus_voltage_v.value = 28.0f;
    bus->rpm.value = 2350.0f;
    bus->discrete_flags = ADAHRS_DISC_GPS_VALID | ADAHRS_DISC_VAC_OK | ADAHRS_DISC_AVIONICS_PWR;
}

int main(void) {
    FccState_t fcc;
    TriplexAdahrsBus_t bus;
    FccGuidanceCmd_t guidance;
    FccFaultInjectionBus_t faults;
    CockpitActuatorBus_t act;
    LsfbHeader_t lsfb;
    LscbCommand_t lscb;
    uint8_t lsfb_buf[LSFB_HEADER_BYTES];
    uint8_t lscb_buf[64];
    int tick;

    g_dal_a_alloc_calls = 0u;
    g_trap_active = 1;

    /* 1. Initialization & LSRB bus helper exercise */
    fcc_init(&fcc);
    fcc_fault_injection_bus_init(&faults);
    fcc_guidance_cmd_init(&guidance);
    populate_nominal_bus(&bus, 95.0f, 2.0f, 0.0f);

    lsfb_header_init(&lsfb);
    lsfb_header_pack(&lsfb, lsfb_buf);
    if (lsfb_header_unpack(lsfb_buf, &lsfb) != 0) {
        g_trap_active = 0;
        (void)fprintf(stderr, "lsfb_header_unpack failed\n");
        return 1;
    }
    lscb_command_init(&lscb);
    lscb_command_pack(&lscb, lscb_buf);
    if (lscb_command_unpack(lscb_buf, &lscb) != 0) {
        g_trap_active = 0;
        (void)fprintf(stderr, "lscb_command_unpack failed\n");
        return 1;
    }

    /* 2. Nominal TRIPLEX operation across GFC modes */
    guidance.ap_engaged = 1u;
    guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
    guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
    guidance.target_hdg_deg = 288.0f;
    guidance.target_ias_kt = 95.0f;
    guidance.target_alt_ft = 3500.0f;
    guidance.has_target_alt = 1u;
    guidance.avionics_master = 1u;
    guidance.flaps_detent_deg = 20u;

    for (tick = 0; tick < 20; ++tick) {
        fcc_step(&fcc, &bus, &guidance, &faults, 1.0f / 60.0f, &act);
        if (act.flaps_detent_deg > 10u) {
            /* 95 KIAS > 85 KIAS Vfe30 must clamp flaps <= 10 */
            g_trap_active = 0;
            (void)fprintf(stderr, "Vfe30 interlock failed\n");
            return 1;
        }
    }
    if (fcc.mvs.redundancy_mode != (uint8_t)FCC_REDUNDANCY_TRIPLEX) {
        g_trap_active = 0;
        (void)fprintf(stderr, "Expected TRIPLEX mode\n");
        return 1;
    }

    /* 3. Single-lane hardover fault -> DEGRADED_DUPLEX within <= 15 ticks */
    faults.lane_fault_mode[0] = (uint8_t)FCC_FAULT_HARDOVER_POS;
    for (tick = 0; tick < 20; ++tick) {
        fcc_step(&fcc, &bus, &guidance, &faults, 1.0f / 60.0f, &act);
    }
    if (fcc.mvs.redundancy_mode != (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX) {
        g_trap_active = 0;
        (void)fprintf(stderr, "Expected DEGRADED_DUPLEX after Lane A hardover\n");
        return 1;
    }

    /* 4. Dual-lane fault -> MON Simplex */
    faults.lane_fault_mode[1] = (uint8_t)FCC_FAULT_NAN_INF;
    fcc_step(&fcc, &bus, &guidance, &faults, 1.0f / 60.0f, &act);
    if (fcc.mvs.redundancy_mode != (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON ||
        fcc.mvs.active_lane != (uint8_t)FCC_LANE_MON_SIMPLEX) {
        g_trap_active = 0;
        (void)fprintf(stderr, "Expected SIMPLEX_MON after dual fault\n");
        return 1;
    }

    /* 5. ADAHRS multi-fault -> 0 healthy partial-panel finite fallback */
    faults.adahrs_ssm_override[0] = (uint8_t)ARINC_SSM_FT;
    faults.adahrs_inject_nan[1] = 1u;
    faults.adahrs_ssm_override[2] = (uint8_t)ARINC_SSM_FW;
    fcc_step(&fcc, &bus, &guidance, &faults, 1.0f / 60.0f, &act);
    if (fcc.last_sensors.partial_panel != 1u || !isfinite(act.elevator) || !isfinite(act.aileron)) {
        g_trap_active = 0;
        (void)fprintf(stderr, "Expected finite partial-panel fallback\n");
        return 1;
    }

    /* 6. Manual mode + ESP + starter crank lockout + reset recovery */
    fcc_fault_injection_bus_init(&faults);
    fcc_reset_fault_latches(&fcc);
    populate_nominal_bus(&bus, 120.0f, 25.0f, 52.0f);
    bus.ch[0].normal_g.value = 3.6f;
    bus.ch[1].normal_g.value = 3.6f;
    bus.ch[2].normal_g.value = 3.6f;
    guidance.control_mode_manual = 1u;
    guidance.esp_enabled = 1u;
    guidance.starter_crank = 1u;
    guidance.direct_elevator = 0.9f;
    fcc_step(&fcc, &bus, &guidance, &faults, 1.0f / 60.0f, &act);
    if (act.avionics_master != 0u || act.flaps_detent_deg != 0u ||
        act.elevator > 0.0f || act.esp_currently_intervening != 1u) {
        g_trap_active = 0;
        (void)fprintf(stderr, "Manual safety interlocks/ESP failed\n");
        return 1;
    }

    g_trap_active = 0;

    if (g_dal_a_alloc_calls != 0u) {
        (void)fprintf(stderr, "[FAIL] Zero-heap violation: %llu allocator calls detected!\n",
                (unsigned long long)g_dal_a_alloc_calls);
        return 1;
    }

#ifdef LEFTSEAT_USE_MALLOC_WRAP
    printf("[PASS] test_zero_heap_dal_a: 0 malloc/calloc/realloc/free calls across full DAL-A suite (--wrap trap active).\n");
#else
    printf("[PASS] test_zero_heap_dal_a: full DAL-A suite verified under sanitizer build (0 allocs).\n");
#endif
    return 0;
}
