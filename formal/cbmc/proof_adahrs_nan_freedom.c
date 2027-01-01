#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc_spec_constants.h"

static float abs_diff_f(float a, float b) {
    return (a >= b) ? (a - b) : (b - a);
}

static float pick_float3(float a, float b, float c) {
    uint8_t sel = nondet_u8();
    __CPROVER_assume(sel < 3u);
    if (sel == 0u) { return a; }
    if (sel == 1u) { return b; }
    return c;
}

static void init_nominal_channel(
    AdahrsChannel_t *ch,
    float ias, float alt, float pitch, float roll, float hdg
) {
    ch->ias_kt.value = ias;
    ch->ias_kt.ssm = (uint8_t)ARINC_SSM_NO;
    ch->tas_kt.value = ias + 2.0f;
    ch->tas_kt.ssm = (uint8_t)ARINC_SSM_NO;
    ch->alt_msl_ft.value = alt;
    ch->alt_msl_ft.ssm = (uint8_t)ARINC_SSM_NO;
    ch->vsi_fpm.value = 0.0f;
    ch->vsi_fpm.ssm = (uint8_t)ARINC_SSM_NO;
    ch->pitch_deg.value = pitch;
    ch->pitch_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->roll_deg.value = roll;
    ch->roll_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->heading_true_deg.value = hdg;
    ch->heading_true_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->pitch_rate_dps.value = 0.0f;
    ch->pitch_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->roll_rate_dps.value = 0.0f;
    ch->roll_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->yaw_rate_dps.value = 0.0f;
    ch->yaw_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->normal_g.value = 1.0f;
    ch->normal_g.ssm = (uint8_t)ARINC_SSM_NO;
    ch->slip_ball_norm.value = 0.0f;
    ch->slip_ball_norm.ssm = (uint8_t)ARINC_SSM_NO;
    ch->alpha_deg.value = 3.0f;
    ch->alpha_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->oat_c.value = 15.0f;
    ch->oat_c.ssm = (uint8_t)ARINC_SSM_NO;
    ch->channel_healthy = 1u;
}

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 0 || PROOF_SCENARIO == 5
static void inject_channel_signal(AdahrsChannel_t *ch, uint8_t sig_idx, float bad_v, uint8_t bad_ssm) {
    if (sig_idx == 0u) { ch->ias_kt.value = bad_v; ch->ias_kt.ssm = bad_ssm; }
    else if (sig_idx == 1u) { ch->tas_kt.value = bad_v; ch->tas_kt.ssm = bad_ssm; }
    else if (sig_idx == 2u) { ch->alt_msl_ft.value = bad_v; ch->alt_msl_ft.ssm = bad_ssm; }
    else if (sig_idx == 3u) { ch->vsi_fpm.value = bad_v; ch->vsi_fpm.ssm = bad_ssm; }
    else if (sig_idx == 4u) { ch->pitch_deg.value = bad_v; ch->pitch_deg.ssm = bad_ssm; }
    else if (sig_idx == 5u) { ch->roll_deg.value = bad_v; ch->roll_deg.ssm = bad_ssm; }
    else if (sig_idx == 6u) { ch->heading_true_deg.value = bad_v; ch->heading_true_deg.ssm = bad_ssm; }
    else if (sig_idx == 7u) { ch->pitch_rate_dps.value = bad_v; ch->pitch_rate_dps.ssm = bad_ssm; }
    else if (sig_idx == 8u) { ch->roll_rate_dps.value = bad_v; ch->roll_rate_dps.ssm = bad_ssm; }
    else if (sig_idx == 9u) { ch->yaw_rate_dps.value = bad_v; ch->yaw_rate_dps.ssm = bad_ssm; }
    else if (sig_idx == 10u) { ch->normal_g.value = bad_v; ch->normal_g.ssm = bad_ssm; }
    else if (sig_idx == 11u) { ch->slip_ball_norm.value = bad_v; ch->slip_ball_norm.ssm = bad_ssm; }
    else if (sig_idx == 12u) { ch->alpha_deg.value = bad_v; ch->alpha_deg.ssm = bad_ssm; }
    else { ch->oat_c.value = bad_v; ch->oat_c.ssm = bad_ssm; }
}

static void init_nominal_bus_aux(TriplexAdahrsBus_t *bus) {
    bus->gps_lat_deg.value = 37.5f;
    bus->gps_lon_deg.value = -122.0f;
    bus->gps_alt_msl_ft.value = 3500.0f;
    bus->gps_gs_kt.value = 80.0f;
    bus->gps_track_deg.value = 180.0f;
    bus->radar_alt_agl_ft.value = 500.0f;
    bus->ils_loc_dots.value = 0.0f;
    bus->ils_gs_dots.value = 0.0f;
    bus->vor_cdi_dots.value = 0.0f;
    bus->dme_nm.value = 10.0f;
    bus->bus_voltage_v.value = 28.0f;
    bus->flaps_pos_deg.value = 0.0f;
    bus->rpm.value = 2300.0f;
    bus->weight_scale_factor = 1.0f;
    bus->discrete_flags = nondet_u32();
}

static void make_nondet_bus_channels(TriplexAdahrsBus_t *bus) {
    AdahrsChannel_t base_ch;
    uint8_t i;
    uint8_t target_ch = nondet_u8();
    uint8_t inject_sig = nondet_u8() & 1u;
    uint8_t sig_idx = nondet_u8();
    uint8_t bad_ssm = nondet_u8();
    float bad_v = nondet_float();

    __CPROVER_assume(target_ch < (uint8_t)MAX_ADAHRS_CHANNELS);
    __CPROVER_assume(sig_idx < 14u);

    triplex_adahrs_bus_init(bus);
    init_nominal_channel(&base_ch, 80.0f, 3500.0f, 2.0f, 0.0f, 180.0f);

    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        bus->ch[i] = base_ch;
        bus->ch[i].channel_healthy = nondet_u8() & 1u;
    }
    if (inject_sig != 0u) {
        inject_channel_signal(&bus->ch[target_ch], sig_idx, bad_v, bad_ssm);
    }
    init_nominal_bus_aux(bus);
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
#endif

static void assert_all_28_fields_bounded(const AdahrsVoterOutput_t *out) {
    __CPROVER_assert(isfinite(out->ias_kt) && out->ias_kt >= ADAHRS_IAS_OUT_MIN_KT && out->ias_kt <= ADAHRS_IAS_MAX_KT, "ias_kt bounded");
    __CPROVER_assert(isfinite(out->tas_kt) && out->tas_kt >= ADAHRS_TAS_OUT_MIN_KT && out->tas_kt <= ADAHRS_TAS_MAX_KT, "tas_kt bounded");
    __CPROVER_assert(isfinite(out->alt_msl_ft) && out->alt_msl_ft >= ADAHRS_ALT_MIN_FT && out->alt_msl_ft <= ADAHRS_ALT_MAX_FT, "alt_msl_ft bounded");
    __CPROVER_assert(isfinite(out->vsi_fpm) && out->vsi_fpm >= -ADAHRS_VSI_ABS_MAX_FPM && out->vsi_fpm <= ADAHRS_VSI_ABS_MAX_FPM, "vsi_fpm bounded");
    __CPROVER_assert(isfinite(out->pitch_deg) && out->pitch_deg >= -ADAHRS_PITCH_ABS_MAX_DEG && out->pitch_deg <= ADAHRS_PITCH_ABS_MAX_DEG, "pitch_deg bounded");
    __CPROVER_assert(isfinite(out->roll_deg) && out->roll_deg >= -ADAHRS_ROLL_ABS_MAX_DEG && out->roll_deg <= ADAHRS_ROLL_ABS_MAX_DEG, "roll_deg bounded");
    __CPROVER_assert(isfinite(out->heading_true_deg) && out->heading_true_deg >= 0.0f && out->heading_true_deg <= 360.0f, "heading_true_deg bounded");
    __CPROVER_assert(isfinite(out->pitch_rate_dps) && out->pitch_rate_dps >= -ADAHRS_RATE_ABS_MAX_DPS && out->pitch_rate_dps <= ADAHRS_RATE_ABS_MAX_DPS, "pitch_rate_dps bounded");
    __CPROVER_assert(isfinite(out->roll_rate_dps) && out->roll_rate_dps >= -ADAHRS_RATE_ABS_MAX_DPS && out->roll_rate_dps <= ADAHRS_RATE_ABS_MAX_DPS, "roll_rate_dps bounded");
    __CPROVER_assert(isfinite(out->yaw_rate_dps) && out->yaw_rate_dps >= -ADAHRS_RATE_ABS_MAX_DPS && out->yaw_rate_dps <= ADAHRS_RATE_ABS_MAX_DPS, "yaw_rate_dps bounded");
    __CPROVER_assert(isfinite(out->normal_g) && out->normal_g >= ADAHRS_NORMAL_G_MIN && out->normal_g <= ADAHRS_NORMAL_G_MAX, "normal_g bounded");
    __CPROVER_assert(isfinite(out->slip_ball_norm) && out->slip_ball_norm >= -1.0f && out->slip_ball_norm <= 1.0f, "slip_ball_norm bounded");
    __CPROVER_assert(isfinite(out->alpha_deg) && out->alpha_deg >= ADAHRS_ALPHA_MIN_DEG && out->alpha_deg <= ADAHRS_ALPHA_MAX_DEG, "alpha_deg bounded");
    __CPROVER_assert(isfinite(out->oat_c) && out->oat_c >= -ADAHRS_OAT_ABS_MAX_C && out->oat_c <= ADAHRS_OAT_ABS_MAX_C, "oat_c bounded");

    __CPROVER_assert(isfinite(out->gps_lat_deg) && out->gps_lat_deg >= -90.0f && out->gps_lat_deg <= 90.0f, "gps_lat_deg bounded");
    __CPROVER_assert(isfinite(out->gps_lon_deg) && out->gps_lon_deg >= -180.0f && out->gps_lon_deg <= 180.0f, "gps_lon_deg bounded");
    __CPROVER_assert(isfinite(out->gps_alt_msl_ft) && out->gps_alt_msl_ft >= ADAHRS_ALT_MIN_FT && out->gps_alt_msl_ft <= ADAHRS_ALT_MAX_FT, "gps_alt_msl_ft bounded");
    __CPROVER_assert(isfinite(out->gps_gs_kt) && out->gps_gs_kt >= 0.0f && out->gps_gs_kt <= ADAHRS_TAS_MAX_KT, "gps_gs_kt bounded");
    __CPROVER_assert(isfinite(out->gps_track_deg) && out->gps_track_deg >= 0.0f && out->gps_track_deg <= 360.0f, "gps_track_deg bounded");
    __CPROVER_assert(isfinite(out->radar_alt_agl_ft) && out->radar_alt_agl_ft >= 0.0f && out->radar_alt_agl_ft <= ADAHRS_RADALT_MAX_FT, "radar_alt_agl_ft bounded");
    __CPROVER_assert(isfinite(out->ils_loc_dots) && out->ils_loc_dots >= -5.0f && out->ils_loc_dots <= 5.0f, "ils_loc_dots bounded");
    __CPROVER_assert(isfinite(out->ils_gs_dots) && out->ils_gs_dots >= -5.0f && out->ils_gs_dots <= 5.0f, "ils_gs_dots bounded");
    __CPROVER_assert(isfinite(out->vor_cdi_dots) && out->vor_cdi_dots >= -5.0f && out->vor_cdi_dots <= 5.0f, "vor_cdi_dots bounded");
    __CPROVER_assert(isfinite(out->dme_nm) && out->dme_nm >= 0.0f && out->dme_nm <= 500.0f, "dme_nm bounded");
    __CPROVER_assert(isfinite(out->bus_voltage_v) && out->bus_voltage_v >= 0.0f && out->bus_voltage_v <= 40.0f, "bus_voltage_v bounded");
    __CPROVER_assert(isfinite(out->flaps_pos_deg) && out->flaps_pos_deg >= 0.0f && out->flaps_pos_deg <= 30.0f, "flaps_pos_deg bounded");
    __CPROVER_assert(isfinite(out->rpm) && out->rpm >= 0.0f && out->rpm <= 3500.0f, "rpm bounded");
    __CPROVER_assert(isfinite(out->weight_scale_factor) && out->weight_scale_factor >= ADAHRS_WEIGHT_SCALE_MIN && out->weight_scale_factor <= ADAHRS_WEIGHT_SCALE_MAX, "weight_scale_factor bounded");
}

int main(void) {
    AdahrsVoterState_t voter;
    TriplexAdahrsBus_t bus;
    FccFaultInjectionBus_t faults;
    AdahrsVoterOutput_t out;

    const float base_ias = 90.0f;
    const float base_alt = 4500.0f;
    const float base_pitch = 2.0f;
    const float base_roll = 0.0f;
    const float base_hdg = 359.0f;

    (void)base_ias;
    (void)base_alt;
    (void)base_pitch;
    (void)base_roll;
    (void)base_hdg;

    adahrs_voter_reset(NULL);
    adahrs_voter_step(NULL, NULL, NULL, NULL);
    adahrs_voter_reset(&voter);

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 0
    {
        uint8_t i;
        voter.initialized = nondet_u8() & 1u;
        make_nondet_bus_channels(&bus);
        make_nondet_faults(&faults);

        adahrs_voter_step(&voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);

        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            if (channel_has_fault(&bus.ch[i], faults.adahrs_ssm_override[i], faults.adahrs_inject_nan[i]) != 0u) {
                __CPROVER_assert((out.channel_healthy_mask & (uint8_t)(1u << i)) == 0u,
                                 "0-tick isolation of non-NO or non-finite ADAHRS channel");
            }
        }
        if (out.healthy_count == 0u) {
            __CPROVER_assert(out.voted_ssm == (uint8_t)ARINC_SSM_FW && out.partial_panel == 1u,
                             "0 healthy channels triggers partial_panel + SSM=FW");
        }
        LEFTSEAT_CBMC_COVER_GOAL(out.healthy_count == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(out.healthy_count == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(out.healthy_count == 2u);
        LEFTSEAT_CBMC_COVER_GOAL(out.healthy_count == 3u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 1
    {
        uint8_t bad_ch = nondet_u8();
        uint8_t h0;
        uint8_t h1;
        uint8_t sub = nondet_u8() & 1u;
        uint8_t k = nondet_u8();
        uint8_t c = nondet_u8();
        uint8_t mis_hdg_only = nondet_u8() & 1u;

        __CPROVER_assume(bad_ch < 3u);
        h0 = (uint8_t)((bad_ch + 1u) % 3u);
        h1 = (uint8_t)((bad_ch + 2u) % 3u);

        triplex_adahrs_bus_init(&bus);
        fcc_fault_injection_bus_init(&faults);
        bus.discrete_flags = ADAHRS_DISC_VAC_OK | ADAHRS_DISC_GPS_VALID;
        init_nominal_channel(&bus.ch[h0], base_ias, base_alt, base_pitch, base_roll, base_hdg);
        init_nominal_channel(&bus.ch[h1], base_ias + 0.5f, base_alt + 5.0f, base_pitch, base_roll, 1.0f);

        if (sub == 0u) {
            float bad_hdg = mis_hdg_only ? 180.0f : 359.0f;
            float bad_ias = mis_hdg_only ? base_ias : (base_ias + 25.0f);
            __CPROVER_assume(k < (uint8_t)FCC_ADAHRS_MISCOMPARE_TRIP_TICKS);
            init_nominal_channel(&bus.ch[bad_ch], bad_ias, base_alt, base_pitch, base_roll, bad_hdg);
            voter.miscompare_ticks[bad_ch] = k;
        } else {
            __CPROVER_assume(c < (uint8_t)FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS);
            init_nominal_channel(&bus.ch[bad_ch], base_ias, base_alt, base_pitch, base_roll, base_hdg);
            voter.miscompare_ticks[bad_ch] = 5u;
            voter.clear_ticks[bad_ch] = c;
        }

        adahrs_voter_step(&voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);

        if (sub == 0u) {
            __CPROVER_assert(voter.miscompare_ticks[bad_ch] == (uint8_t)(k + 1u),
                             "ADAHRS miscompare counter increments");
            __CPROVER_assert(voter.channel_latched_failed[h0] == 0u && voter.channel_latched_failed[h1] == 0u,
                             "Agreeing channels never latched failed");
            __CPROVER_assert(abs_diff_f(out.ias_kt, base_ias) <= 0.6f &&
                             abs_diff_f(out.alt_msl_ft, base_alt) <= 6.0f,
                             "Healthy-envelope median rejects Byzantine finite channel");
            if (k == (uint8_t)(FCC_ADAHRS_MISCOMPARE_TRIP_TICKS - 1u)) {
                __CPROVER_assert(voter.channel_latched_failed[bad_ch] == 1u &&
                                 (out.channel_healthy_mask & (uint8_t)(1u << bad_ch)) == 0u,
                                 "15th miscompare tick latches channel failed");
            }
            LEFTSEAT_CBMC_COVER_GOAL(k == (uint8_t)(FCC_ADAHRS_MISCOMPARE_TRIP_TICKS - 1u) && mis_hdg_only == 1u);
        } else {
            if (c == (uint8_t)(FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS - 1u)) {
                __CPROVER_assert(voter.miscompare_ticks[bad_ch] == 0u && voter.clear_ticks[bad_ch] == 0u,
                                 "7 consecutive agreeing ticks clear miscompare counter");
            } else {
                __CPROVER_assert(voter.clear_ticks[bad_ch] == (uint8_t)(c + 1u) && voter.miscompare_ticks[bad_ch] == 5u,
                                 "Fewer than 7 agreeing ticks preserve miscompare counter");
            }
            LEFTSEAT_CBMC_COVER_GOAL(c == (uint8_t)(FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS - 1u));
        }
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 2
    {
        float p0 = nondet_float();
        float p1 = nondet_float();
        float r0 = nondet_float();
        float r1 = nondet_float();
        __CPROVER_assume(isfinite(p0) && p0 >= -45.0f && p0 <= 45.0f);
        __CPROVER_assume(isfinite(p1) && p1 >= -45.0f && p1 <= 45.0f);
        __CPROVER_assume(isfinite(r0) && r0 >= -90.0f && r0 <= 90.0f);
        __CPROVER_assume(isfinite(r1) && r1 >= -90.0f && r1 <= 90.0f);
        __CPROVER_assume(abs_diff_f(p0, p1) > ADAHRS_DUPLEX_PITCH_DIV_DEG ||
                         abs_diff_f(r0, r1) > ADAHRS_DUPLEX_ROLL_DIV_DEG);

        triplex_adahrs_bus_init(&bus);
        fcc_fault_injection_bus_init(&faults);
        bus.discrete_flags = ADAHRS_DISC_VAC_OK | ADAHRS_DISC_GPS_VALID;
        init_nominal_channel(&bus.ch[0], 85.0f, 3000.0f, p0, r0, 90.0f);
        init_nominal_channel(&bus.ch[1], 85.0f, 3000.0f, p1, r1, 90.0f);
        bus.ch[2].channel_healthy = 0u;

        adahrs_voter_step(&voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);
        __CPROVER_assert(out.healthy_count == 2u && out.partial_panel == 1u,
                         "2-channel attitude divergence triggers partial_panel");
        LEFTSEAT_CBMC_COVER_GOAL(out.healthy_count == 2u && out.partial_panel == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 3
    {
        float byz_ias = nondet_float();
        float byz_alt = nondet_float();
        float byz_pitch = nondet_float();
        float byz_roll = nondet_float();
        __CPROVER_assume(isfinite(byz_ias) && byz_ias >= ADAHRS_IAS_MIN_KT && byz_ias <= ADAHRS_IAS_MAX_KT);
        __CPROVER_assume(isfinite(byz_alt) && byz_alt >= ADAHRS_ALT_MIN_FT && byz_alt <= ADAHRS_ALT_MAX_FT);
        __CPROVER_assume(isfinite(byz_pitch) && byz_pitch >= -ADAHRS_PITCH_ABS_MAX_DEG && byz_pitch <= ADAHRS_PITCH_ABS_MAX_DEG);
        __CPROVER_assume(isfinite(byz_roll) && byz_roll >= -ADAHRS_ROLL_ABS_MAX_DEG && byz_roll <= ADAHRS_ROLL_ABS_MAX_DEG);

        triplex_adahrs_bus_init(&bus);
        fcc_fault_injection_bus_init(&faults);
        bus.discrete_flags = ADAHRS_DISC_VAC_OK;
        init_nominal_channel(&bus.ch[0], 75.0f, 2500.0f, 2.0f, 5.0f, 120.0f);
        init_nominal_channel(&bus.ch[1], 75.0f, 2500.0f, 2.0f, 5.0f, 120.0f);
        init_nominal_channel(&bus.ch[2], byz_ias, byz_alt, byz_pitch, byz_roll, 120.0f);

        adahrs_voter_step(&voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);
        __CPROVER_assert(out.ias_kt == 75.0f && out.alt_msl_ft == 2500.0f &&
                         out.pitch_deg == 2.0f && out.roll_deg == 5.0f,
                         "Median voter completely immune to single finite Byzantine channel");
        LEFTSEAT_CBMC_COVER_GOAL(byz_ias > 200.0f);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 4
    {
        uint8_t bad_ch = nondet_u8();
        uint8_t sub = nondet_u8() & 1u;
        __CPROVER_assume(bad_ch < 3u);

        triplex_adahrs_bus_init(&bus);
        fcc_fault_injection_bus_init(&faults);
        bus.discrete_flags = ADAHRS_DISC_VAC_OK;
        init_nominal_channel(&bus.ch[0], base_ias, base_alt, base_pitch, base_roll, 90.0f);
        init_nominal_channel(&bus.ch[1], base_ias, base_alt, base_pitch, base_roll, 90.0f);
        init_nominal_channel(&bus.ch[2], base_ias, base_alt, base_pitch, base_roll, 90.0f);
        voter.channel_latched_failed[bad_ch] = 1u;

        adahrs_voter_step((sub == 1u) ? NULL : &voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);
        if (sub == 1u) {
            __CPROVER_assert(out.partial_panel == 1u && out.voted_ssm == (uint8_t)ARINC_SSM_FW,
                             "NULL voter safe fallback");
        } else {
            __CPROVER_assert(voter.channel_latched_failed[bad_ch] == 1u &&
                             (out.channel_healthy_mask & (uint8_t)(1u << bad_ch)) == 0u,
                             "channel_latched_failed is permanent without reset");
        }
        LEFTSEAT_CBMC_COVER_GOAL(sub == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(sub == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 5
    {
        uint8_t aux_idx = nondet_u8();
        float bad_aux = nondet_float();
        uint8_t i;

        __CPROVER_assume(aux_idx < 14u);
        triplex_adahrs_bus_init(&bus);
        fcc_fault_injection_bus_init(&faults);
        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            init_nominal_channel(&bus.ch[i], 80.0f, 3500.0f, 2.0f, 0.0f, 180.0f);
        }
        init_nominal_bus_aux(&bus);

        if (aux_idx == 0u) { bus.gps_lat_deg.value = bad_aux; }
        else if (aux_idx == 1u) { bus.gps_lon_deg.value = bad_aux; }
        else if (aux_idx == 2u) { bus.gps_alt_msl_ft.value = bad_aux; }
        else if (aux_idx == 3u) { bus.gps_gs_kt.value = bad_aux; }
        else if (aux_idx == 4u) { bus.gps_track_deg.value = bad_aux; }
        else if (aux_idx == 5u) { bus.radar_alt_agl_ft.value = bad_aux; }
        else if (aux_idx == 6u) { bus.ils_loc_dots.value = bad_aux; }
        else if (aux_idx == 7u) { bus.ils_gs_dots.value = bad_aux; }
        else if (aux_idx == 8u) { bus.vor_cdi_dots.value = bad_aux; }
        else if (aux_idx == 9u) { bus.dme_nm.value = bad_aux; }
        else if (aux_idx == 10u) { bus.bus_voltage_v.value = bad_aux; }
        else if (aux_idx == 11u) { bus.flaps_pos_deg.value = bad_aux; }
        else if (aux_idx == 12u) { bus.rpm.value = bad_aux; }
        else { bus.weight_scale_factor = bad_aux; }

        adahrs_voter_step(&voter, &bus, &faults, &out);
        assert_all_28_fields_bounded(&out);
        LEFTSEAT_CBMC_COVER_GOAL(!isfinite(bad_aux));
        LEFTSEAT_CBMC_COVER_GOAL(isfinite(bad_aux));
    }
#endif

    return 0;
}
