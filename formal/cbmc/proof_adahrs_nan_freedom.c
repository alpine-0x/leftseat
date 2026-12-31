#include <math.h>
#include <stdint.h>

#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/adahrs_voter.h"

#ifdef __CPROVER__
extern uint8_t nondet_u8(void);
extern uint32_t nondet_u32(void);
extern float nondet_float(void);

float fmodf(float x, float y) {
    float r;
    float ay;
    float ar;
    if (!__CPROVER_isfinitef(x) || !__CPROVER_isfinitef(y) || y == 0.0f) {
        return 0.0f;
    }
    r = nondet_float();
    __CPROVER_assume(__CPROVER_isfinitef(r));
    ay = (y < 0.0f) ? -y : y;
    ar = (r < 0.0f) ? -r : r;
    __CPROVER_assume(ar < ay);
    if (x >= 0.0f) {
        __CPROVER_assume(r >= 0.0f);
    } else {
        __CPROVER_assume(r <= 0.0f);
    }
    return r;
}
#else
#include <assert.h>
#define __CPROVER_assume(x) do { if (!(x)) { return 0; } } while (0)
#define __CPROVER_assert(x, msg) assert((x) && (msg))
static uint8_t nondet_u8(void) { return 0u; }
static uint32_t nondet_u32(void) { return 0u; }
static float nondet_float(void) { return 0.0f; }
#endif

static void make_nondet_signal(Arinc429Signal_t *s) {
    s->value = nondet_float();
    s->ssm = nondet_u8();
    s->label = nondet_u8();
    s->age_ticks = 0u;
}

static void make_nondet_channel(AdahrsChannel_t *ch) {
    make_nondet_signal(&ch->ias_kt);
    make_nondet_signal(&ch->tas_kt);
    make_nondet_signal(&ch->alt_msl_ft);
    make_nondet_signal(&ch->vsi_fpm);
    make_nondet_signal(&ch->pitch_deg);
    make_nondet_signal(&ch->roll_deg);
    make_nondet_signal(&ch->heading_true_deg);
    make_nondet_signal(&ch->pitch_rate_dps);
    make_nondet_signal(&ch->roll_rate_dps);
    make_nondet_signal(&ch->yaw_rate_dps);
    make_nondet_signal(&ch->normal_g);
    make_nondet_signal(&ch->slip_ball_norm);
    make_nondet_signal(&ch->alpha_deg);
    make_nondet_signal(&ch->oat_c);
    ch->channel_healthy = nondet_u8() & 1u;
}

static void make_nondet_bus(TriplexAdahrsBus_t *bus) {
    uint8_t i;
    triplex_adahrs_bus_init(bus);
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        make_nondet_channel(&bus->ch[i]);
    }
    make_nondet_signal(&bus->gps_lat_deg);
    make_nondet_signal(&bus->gps_lon_deg);
    make_nondet_signal(&bus->gps_alt_msl_ft);
    make_nondet_signal(&bus->gps_gs_kt);
    make_nondet_signal(&bus->gps_track_deg);
    make_nondet_signal(&bus->radar_alt_agl_ft);
    make_nondet_signal(&bus->ils_loc_dots);
    make_nondet_signal(&bus->ils_gs_dots);
    make_nondet_signal(&bus->vor_cdi_dots);
    make_nondet_signal(&bus->dme_nm);
    make_nondet_signal(&bus->bus_voltage_v);
    make_nondet_signal(&bus->flaps_pos_deg);
    make_nondet_signal(&bus->rpm);
    bus->discrete_flags = nondet_u32();
    bus->weight_scale_factor = nondet_float();
}

static void make_nondet_faults(FccFaultInjectionBus_t *faults) {
    uint8_t i;
    fcc_fault_injection_bus_init(faults);
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        faults->adahrs_ssm_override[i] = nondet_u8();
        faults->adahrs_inject_nan[i] = nondet_u8() & 1u;
    }
}

static uint8_t sig_has_non_no_or_non_finite(const Arinc429Signal_t *s, uint8_t ssm_ovr) {
    uint8_t eff_ssm = (ssm_ovr <= (uint8_t)ARINC_SSM_FW) ? ssm_ovr : s->ssm;
    if (eff_ssm != (uint8_t)ARINC_SSM_NO || !isfinite(s->value)) {
        return 1u;
    }
    return 0u;
}

static uint8_t channel_has_fault(const AdahrsChannel_t *ch, uint8_t ssm_ovr, uint8_t inj_nan) {
    if (inj_nan != 0u || ch->channel_healthy == 0u) {
        return 1u;
    }
    if (sig_has_non_no_or_non_finite(&ch->ias_kt, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->tas_kt, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->alt_msl_ft, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->vsi_fpm, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->pitch_deg, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->roll_deg, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->heading_true_deg, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->pitch_rate_dps, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->roll_rate_dps, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->yaw_rate_dps, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->normal_g, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->slip_ball_norm, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->alpha_deg, ssm_ovr)) { return 1u; }
    if (sig_has_non_no_or_non_finite(&ch->oat_c, ssm_ovr)) { return 1u; }
    return 0u;
}

static void assert_voter_output_valid(
    const TriplexAdahrsBus_t *bus,
    const FccFaultInjectionBus_t *faults,
    const AdahrsVoterOutput_t *out
) {
    uint8_t i;

    /* Universal isfinite() on all 28 float fields of AdahrsVoterOutput_t */
    __CPROVER_assert(isfinite(out->ias_kt) && out->ias_kt >= 0.0f && out->ias_kt <= 260.0f, "ias_kt finite");
    __CPROVER_assert(isfinite(out->tas_kt) && out->tas_kt >= 0.0f && out->tas_kt <= 300.0f, "tas_kt finite");
    __CPROVER_assert(isfinite(out->alt_msl_ft) && out->alt_msl_ft >= -1500.0f && out->alt_msl_ft <= 30000.0f, "alt_msl_ft finite");
    __CPROVER_assert(isfinite(out->vsi_fpm) && out->vsi_fpm >= -10000.0f && out->vsi_fpm <= 10000.0f, "vsi_fpm finite");
    __CPROVER_assert(isfinite(out->pitch_deg) && out->pitch_deg >= -90.0f && out->pitch_deg <= 90.0f, "pitch_deg finite");
    __CPROVER_assert(isfinite(out->roll_deg) && out->roll_deg >= -180.0f && out->roll_deg <= 180.0f, "roll_deg finite");
    __CPROVER_assert(isfinite(out->heading_true_deg) && out->heading_true_deg >= 0.0f && out->heading_true_deg <= 360.0f, "heading_true_deg finite");
    __CPROVER_assert(isfinite(out->pitch_rate_dps) && out->pitch_rate_dps >= -500.0f && out->pitch_rate_dps <= 500.0f, "pitch_rate_dps finite");
    __CPROVER_assert(isfinite(out->roll_rate_dps) && out->roll_rate_dps >= -500.0f && out->roll_rate_dps <= 500.0f, "roll_rate_dps finite");
    __CPROVER_assert(isfinite(out->yaw_rate_dps) && out->yaw_rate_dps >= -500.0f && out->yaw_rate_dps <= 500.0f, "yaw_rate_dps finite");
    __CPROVER_assert(isfinite(out->normal_g) && out->normal_g >= -6.0f && out->normal_g <= 10.0f, "normal_g finite");
    __CPROVER_assert(isfinite(out->slip_ball_norm) && out->slip_ball_norm >= -1.0f && out->slip_ball_norm <= 1.0f, "slip_ball_norm finite");
    __CPROVER_assert(isfinite(out->alpha_deg) && out->alpha_deg >= -45.0f && out->alpha_deg <= 60.0f, "alpha_deg finite");
    __CPROVER_assert(isfinite(out->oat_c) && out->oat_c >= -70.0f && out->oat_c <= 70.0f, "oat_c finite");

    __CPROVER_assert(isfinite(out->gps_lat_deg), "gps_lat_deg finite");
    __CPROVER_assert(isfinite(out->gps_lon_deg), "gps_lon_deg finite");
    __CPROVER_assert(isfinite(out->gps_alt_msl_ft), "gps_alt_msl_ft finite");
    __CPROVER_assert(isfinite(out->gps_gs_kt), "gps_gs_kt finite");
    __CPROVER_assert(isfinite(out->gps_track_deg), "gps_track_deg finite");
    __CPROVER_assert(isfinite(out->radar_alt_agl_ft), "radar_alt_agl_ft finite");
    __CPROVER_assert(isfinite(out->ils_loc_dots), "ils_loc_dots finite");
    __CPROVER_assert(isfinite(out->ils_gs_dots), "ils_gs_dots finite");
    __CPROVER_assert(isfinite(out->vor_cdi_dots), "vor_cdi_dots finite");
    __CPROVER_assert(isfinite(out->dme_nm), "dme_nm finite");
    __CPROVER_assert(isfinite(out->bus_voltage_v), "bus_voltage_v finite");
    __CPROVER_assert(isfinite(out->flaps_pos_deg), "flaps_pos_deg finite");
    __CPROVER_assert(isfinite(out->rpm), "rpm finite");
    __CPROVER_assert(isfinite(out->weight_scale_factor), "weight_scale_factor finite");

    /* 0-tick isolation of any non-NO or non-finite channel */
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        if (channel_has_fault(&bus->ch[i], faults->adahrs_ssm_override[i], faults->adahrs_inject_nan[i]) != 0u) {
            __CPROVER_assert((out->channel_healthy_mask & (uint8_t)(1u << i)) == 0u,
                             "0-tick isolation of non-NO or non-finite ADAHRS channel");
        }
    }

    if (out->healthy_count == 0u) {
        __CPROVER_assert(out->voted_ssm == (uint8_t)ARINC_SSM_FW && out->partial_panel == 1u,
                         "0 healthy channels triggers partial_panel + SSM=FW");
    }
}

int main(void) {
    AdahrsVoterState_t voter;
    TriplexAdahrsBus_t bus1;
    FccFaultInjectionBus_t faults1;
    AdahrsVoterOutput_t out;

    adahrs_voter_reset(&voter);
    voter.initialized = nondet_u8() & 1u;

    /* Covers both initialized=0 and initialized=1 fallback paths, and 0..3 arbitrary NaN/Inf/SSM faults */
    make_nondet_bus(&bus1);
    make_nondet_faults(&faults1);
    adahrs_voter_step(&voter, &bus1, &faults1, &out);
    assert_voter_output_valid(&bus1, &faults1, &out);

    return 0;
}
