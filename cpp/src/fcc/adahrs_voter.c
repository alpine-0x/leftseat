#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float fcc_clampf(float x, float lo, float hi) {
    if (!isfinite(x)) {
        return lo;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float fcc_finite_or(float x, float fallback) {
    return isfinite(x) ? x : fallback;
}

static float fcc_finite_clamped(float x, float lo, float hi, float fallback) {
    if (!isfinite(x)) {
        return fallback;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float fcc_median3f(float a, float b, float c) {
    if (a > b) {
        if (b > c) {
            return b;
        }
        return (a > c) ? c : a;
    }
    if (a > c) {
        return a;
    }
    return (b > c) ? c : b;
}

static float fcc_wrap_180f(float deg) {
    int k;
    float d = deg;
    if (!isfinite(d)) {
        return 0.0f;
    }
    for (k = 0; k < ADAHRS_ANGLE_WRAP_FAST_STEPS; ++k) {
        if (d >= 180.0f) {
            d -= 360.0f;
        } else if (d < -180.0f) {
            d += 360.0f;
        } else {
            break;
        }
    }
    if (d >= 180.0f || d < -180.0f) {
        d = fmodf(d, 360.0f);
        if (d >= 180.0f) {
            d -= 360.0f;
        } else if (d < -180.0f) {
            d += 360.0f;
        }
    }
    return fcc_clampf(d, -180.0f, 180.0f);
}

static float fcc_wrap_360f(float deg) {
    int k;
    float d = deg;
    if (!isfinite(d)) {
        return 0.0f;
    }
    for (k = 0; k < ADAHRS_ANGLE_WRAP_FAST_STEPS; ++k) {
        if (d >= 360.0f) {
            d -= 360.0f;
        } else if (d < 0.0f) {
            d += 360.0f;
        } else {
            break;
        }
    }
    if (d >= 360.0f || d < 0.0f) {
        d = fmodf(d, 360.0f);
        if (d < 0.0f) {
            d += 360.0f;
        }
    }
    return fcc_clampf(d, 0.0f, 360.0f);
}

static float fcc_angle_median3f(float a, float b, float c) {
    float va = fcc_wrap_360f(a);
    float vb = fcc_wrap_360f(b);
    float vc = fcc_wrap_360f(c);
    float dab = fabsf(fcc_wrap_180f(va - vb));
    float dbc = fabsf(fcc_wrap_180f(vb - vc));
    float dca = fabsf(fcc_wrap_180f(vc - va));
    float sa = dab + dca;
    float sb = dab + dbc;
    float sc = dbc + dca;
    float best_v = va;
    float best_s = sa;

    if (sb < best_s || (sb == best_s && vb < best_v)) {
        best_v = vb;
        best_s = sb;
    }
    if (sc < best_s || (sc == best_s && vc < best_v)) {
        best_v = vc;
    }
    return best_v;
}

static float fcc_angle_avg2f(float a, float b) {
    float db = fcc_wrap_180f(b - a);
    return fcc_wrap_360f(a + 0.5f * db);
}

static uint8_t sig_ok(const Arinc429Signal_t *s, uint8_t ssm_override, float lo, float hi) {
    uint8_t eff_ssm;
    if (s == NULL) {
        return 0u;
    }
    eff_ssm = (ssm_override <= (uint8_t)ARINC_SSM_FW) ? ssm_override : s->ssm;
    if (eff_ssm != (uint8_t)ARINC_SSM_NO) {
        return 0u;
    }
    if (!isfinite(s->value)) {
        return 0u;
    }
    if (s->value < lo || s->value > hi) {
        return 0u;
    }
    return 1u;
}

static uint8_t channel_is_valid(const AdahrsChannel_t *ch, uint8_t ssm_override, uint8_t inject_nan) {
    if (ch == NULL || inject_nan != 0u || ch->channel_healthy == 0u) {
        return 0u;
    }
    if (!sig_ok(&ch->ias_kt, ssm_override, ADAHRS_IAS_MIN_KT, ADAHRS_IAS_MAX_KT)) { return 0u; }
    if (!sig_ok(&ch->tas_kt, ssm_override, ADAHRS_TAS_MIN_KT, ADAHRS_TAS_MAX_KT)) { return 0u; }
    if (!sig_ok(&ch->alt_msl_ft, ssm_override, ADAHRS_ALT_MIN_FT, ADAHRS_ALT_MAX_FT)) { return 0u; }
    if (!sig_ok(&ch->vsi_fpm, ssm_override, -ADAHRS_VSI_ABS_MAX_FPM, ADAHRS_VSI_ABS_MAX_FPM)) { return 0u; }
    if (!sig_ok(&ch->pitch_deg, ssm_override, -ADAHRS_PITCH_ABS_MAX_DEG, ADAHRS_PITCH_ABS_MAX_DEG)) { return 0u; }
    if (!sig_ok(&ch->roll_deg, ssm_override, -ADAHRS_ROLL_ABS_MAX_DEG, ADAHRS_ROLL_ABS_MAX_DEG)) { return 0u; }
    if (!sig_ok(&ch->heading_true_deg, ssm_override, -360.0f, 720.0f)) { return 0u; }
    if (!sig_ok(&ch->pitch_rate_dps, ssm_override, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS)) { return 0u; }
    if (!sig_ok(&ch->roll_rate_dps, ssm_override, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS)) { return 0u; }
    if (!sig_ok(&ch->yaw_rate_dps, ssm_override, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS)) { return 0u; }
    if (!sig_ok(&ch->normal_g, ssm_override, ADAHRS_NORMAL_G_MIN, ADAHRS_NORMAL_G_MAX)) { return 0u; }
    if (!sig_ok(&ch->slip_ball_norm, ssm_override, -2.0f, 2.0f)) { return 0u; }
    if (!sig_ok(&ch->alpha_deg, ssm_override, ADAHRS_ALPHA_MIN_DEG, ADAHRS_ALPHA_MAX_DEG)) { return 0u; }
    if (!sig_ok(&ch->oat_c, ssm_override, -ADAHRS_OAT_ABS_MAX_C, ADAHRS_OAT_ABS_MAX_C)) { return 0u; }
    return 1u;
}

static uint8_t compute_channel_ssm(const AdahrsChannel_t *ch, uint8_t ssm_override, uint8_t inject_nan) {
    uint8_t worst = (uint8_t)ARINC_SSM_NO;
    if (ch == NULL || inject_nan != 0u || ch->channel_healthy == 0u) {
        return (uint8_t)ARINC_SSM_FW;
    }
    if (ssm_override <= (uint8_t)ARINC_SSM_FW) {
        return ssm_override;
    }
    if (ch->ias_kt.ssm > worst) { worst = ch->ias_kt.ssm; }
    if (ch->tas_kt.ssm > worst) { worst = ch->tas_kt.ssm; }
    if (ch->alt_msl_ft.ssm > worst) { worst = ch->alt_msl_ft.ssm; }
    if (ch->vsi_fpm.ssm > worst) { worst = ch->vsi_fpm.ssm; }
    if (ch->pitch_deg.ssm > worst) { worst = ch->pitch_deg.ssm; }
    if (ch->roll_deg.ssm > worst) { worst = ch->roll_deg.ssm; }
    if (ch->heading_true_deg.ssm > worst) { worst = ch->heading_true_deg.ssm; }
    if (ch->pitch_rate_dps.ssm > worst) { worst = ch->pitch_rate_dps.ssm; }
    if (ch->roll_rate_dps.ssm > worst) { worst = ch->roll_rate_dps.ssm; }
    if (ch->yaw_rate_dps.ssm > worst) { worst = ch->yaw_rate_dps.ssm; }
    if (ch->normal_g.ssm > worst) { worst = ch->normal_g.ssm; }
    if (ch->slip_ball_norm.ssm > worst) { worst = ch->slip_ball_norm.ssm; }
    if (ch->alpha_deg.ssm > worst) { worst = ch->alpha_deg.ssm; }
    if (ch->oat_c.ssm > worst) { worst = ch->oat_c.ssm; }
    if (worst > (uint8_t)ARINC_SSM_FW) {
        worst = (uint8_t)ARINC_SSM_FW;
    }
    if (!isfinite(ch->ias_kt.value) || !isfinite(ch->tas_kt.value) ||
        !isfinite(ch->alt_msl_ft.value) || !isfinite(ch->vsi_fpm.value) ||
        !isfinite(ch->pitch_deg.value) || !isfinite(ch->roll_deg.value) ||
        !isfinite(ch->heading_true_deg.value) || !isfinite(ch->pitch_rate_dps.value) ||
        !isfinite(ch->roll_rate_dps.value) || !isfinite(ch->yaw_rate_dps.value) ||
        !isfinite(ch->normal_g.value) || !isfinite(ch->slip_ball_norm.value) ||
        !isfinite(ch->alpha_deg.value) || !isfinite(ch->oat_c.value)) {
        return (uint8_t)ARINC_SSM_FW;
    }
    if (worst == (uint8_t)ARINC_SSM_NO && channel_is_valid(ch, ssm_override, inject_nan) == 0u) {
        return (uint8_t)ARINC_SSM_FW;
    }
    return worst;
}

/* Algebraic C172P power-glide polar for 2-channel pitot cross-check (zero trig) */
static float aero_crosscheck_ias_kt(
    float rpm,
    float flaps_deg,
    float vsi_fpm,
    float weight_scale_factor
) {
    float f = fcc_clampf(flaps_deg, 0.0f, 30.0f);
    float s_w = fcc_clampf(weight_scale_factor, 1.0f, 1.20f);
    float vs_c = fcc_clampf(vsi_fpm, -3000.0f, 3000.0f);
    float r = fcc_clampf(rpm, 0.0f, 3200.0f);
    float v_power;
    if (r < 950.0f) {
        float nominal_sink = (-720.0f - 8.2f * f) * s_w;
        float extra_sink = fcc_clampf(nominal_sink - vs_c, -300.0f, 900.0f);
        v_power = 65.0f * s_w + 0.032f * extra_sink - 0.12f * f;
    } else {
        float weight_drag_kt = 28.0f * (s_w - 1.0f);
        float excess_rpm = (r > 1780.0f) ? (r - 1780.0f) : 0.0f;
        float v_level = 65.0f + 0.088f * excess_rpm - 0.42f * f - weight_drag_kt;
        v_power = v_level - 0.035f * vs_c;
    }
    return fcc_clampf(v_power, 45.0f, 145.0f);
}

static void copy_channel_to_out(const AdahrsChannel_t *ch, AdahrsVoterOutput_t *out) {
    out->ias_kt = ch->ias_kt.value;
    out->tas_kt = ch->tas_kt.value;
    out->alt_msl_ft = ch->alt_msl_ft.value;
    out->vsi_fpm = ch->vsi_fpm.value;
    out->pitch_deg = ch->pitch_deg.value;
    out->roll_deg = ch->roll_deg.value;
    out->heading_true_deg = fcc_wrap_360f(ch->heading_true_deg.value);
    out->pitch_rate_dps = ch->pitch_rate_dps.value;
    out->roll_rate_dps = ch->roll_rate_dps.value;
    out->yaw_rate_dps = ch->yaw_rate_dps.value;
    out->normal_g = ch->normal_g.value;
    out->slip_ball_norm = ch->slip_ball_norm.value;
    out->alpha_deg = ch->alpha_deg.value;
    out->oat_c = ch->oat_c.value;
}

static void sanitize_voter_output(AdahrsVoterOutput_t *out) {
    out->ias_kt = fcc_finite_clamped(out->ias_kt, ADAHRS_IAS_OUT_MIN_KT, ADAHRS_IAS_MAX_KT, 0.0f);
    out->tas_kt = fcc_finite_clamped(out->tas_kt, ADAHRS_TAS_OUT_MIN_KT, ADAHRS_TAS_MAX_KT, out->ias_kt);
    out->alt_msl_ft = fcc_finite_clamped(out->alt_msl_ft, ADAHRS_ALT_MIN_FT, ADAHRS_ALT_MAX_FT, 0.0f);
    out->vsi_fpm = fcc_finite_clamped(out->vsi_fpm, -ADAHRS_VSI_ABS_MAX_FPM, ADAHRS_VSI_ABS_MAX_FPM, 0.0f);
    out->pitch_deg = fcc_finite_clamped(out->pitch_deg, -ADAHRS_PITCH_ABS_MAX_DEG, ADAHRS_PITCH_ABS_MAX_DEG, 0.0f);
    out->roll_deg = fcc_finite_clamped(out->roll_deg, -ADAHRS_ROLL_ABS_MAX_DEG, ADAHRS_ROLL_ABS_MAX_DEG, 0.0f);
    out->heading_true_deg = fcc_wrap_360f(fcc_finite_or(out->heading_true_deg, 0.0f));
    out->pitch_rate_dps = fcc_finite_clamped(out->pitch_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS, 0.0f);
    out->roll_rate_dps = fcc_finite_clamped(out->roll_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS, 0.0f);
    out->yaw_rate_dps = fcc_finite_clamped(out->yaw_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS, 0.0f);
    out->normal_g = fcc_finite_clamped(out->normal_g, ADAHRS_NORMAL_G_MIN, ADAHRS_NORMAL_G_MAX, 1.0f);
    out->slip_ball_norm = fcc_finite_clamped(out->slip_ball_norm, -1.0f, 1.0f, 0.0f);
    out->alpha_deg = fcc_finite_clamped(out->alpha_deg, ADAHRS_ALPHA_MIN_DEG, ADAHRS_ALPHA_MAX_DEG, 0.0f);
    out->oat_c = fcc_finite_clamped(out->oat_c, -ADAHRS_OAT_ABS_MAX_C, ADAHRS_OAT_ABS_MAX_C, 15.0f);

    out->gps_lat_deg = fcc_finite_clamped(out->gps_lat_deg, -90.0f, 90.0f, 0.0f);
    out->gps_lon_deg = fcc_finite_clamped(out->gps_lon_deg, -180.0f, 180.0f, 0.0f);
    out->gps_alt_msl_ft = fcc_finite_clamped(out->gps_alt_msl_ft, ADAHRS_ALT_MIN_FT, ADAHRS_ALT_MAX_FT, 0.0f);
    out->gps_gs_kt = fcc_finite_clamped(out->gps_gs_kt, 0.0f, ADAHRS_TAS_MAX_KT, 0.0f);
    out->gps_track_deg = fcc_wrap_360f(fcc_finite_or(out->gps_track_deg, 0.0f));
    out->radar_alt_agl_ft = fcc_finite_clamped(out->radar_alt_agl_ft, 0.0f, ADAHRS_RADALT_MAX_FT, 0.0f);
    out->ils_loc_dots = fcc_finite_clamped(out->ils_loc_dots, -5.0f, 5.0f, 0.0f);
    out->ils_gs_dots = fcc_finite_clamped(out->ils_gs_dots, -5.0f, 5.0f, 0.0f);
    out->vor_cdi_dots = fcc_finite_clamped(out->vor_cdi_dots, -5.0f, 5.0f, 0.0f);
    out->dme_nm = fcc_finite_clamped(out->dme_nm, 0.0f, 500.0f, 0.0f);
    out->bus_voltage_v = fcc_finite_clamped(out->bus_voltage_v, 0.0f, 40.0f, 0.0f);
    out->flaps_pos_deg = fcc_finite_clamped(out->flaps_pos_deg, 0.0f, 30.0f, 0.0f);
    out->rpm = fcc_finite_clamped(out->rpm, 0.0f, 3500.0f, 0.0f);
    out->weight_scale_factor = fcc_finite_clamped(out->weight_scale_factor, ADAHRS_WEIGHT_SCALE_MIN, ADAHRS_WEIGHT_SCALE_MAX, 1.0f);
}

void adahrs_voter_reset(AdahrsVoterState_t *voter) {
    if (voter == NULL) {
        return;
    }
    memset(voter, 0, sizeof(*voter));
    voter->last_good_normal_g = 1.0f;
    voter->last_good_oat_c = 15.0f;
}

void adahrs_voter_step(
    AdahrsVoterState_t *voter,
    const TriplexAdahrsBus_t *bus,
    const FccFaultInjectionBus_t *faults,
    AdahrsVoterOutput_t *out
) {
    uint8_t valid[MAX_ADAHRS_CHANNELS];
    uint8_t idx[MAX_ADAHRS_CHANNELS];
    uint8_t healthy_count = 0u;
    uint8_t i;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->normal_g = 1.0f;
    out->oat_c = 15.0f;
    out->weight_scale_factor = 1.0f;
    out->voted_ssm = (uint8_t)ARINC_SSM_FW;

    if (voter == NULL || bus == NULL) {
        out->partial_panel = 1u;
        sanitize_voter_output(out);
        return;
    }

    /* Sanitize auxiliary non-ADAHRS bus fields */
    out->discrete_flags = bus->discrete_flags;
    out->gps_lat_deg = fcc_finite_clamped(bus->gps_lat_deg.value, -90.0f, 90.0f, 0.0f);
    out->gps_lon_deg = fcc_finite_clamped(bus->gps_lon_deg.value, -180.0f, 180.0f, 0.0f);
    out->gps_alt_msl_ft = fcc_finite_clamped(bus->gps_alt_msl_ft.value, ADAHRS_ALT_MIN_FT, ADAHRS_ALT_MAX_FT, 0.0f);
    out->gps_gs_kt = fcc_finite_clamped(bus->gps_gs_kt.value, 0.0f, ADAHRS_TAS_MAX_KT, 0.0f);
    out->gps_track_deg = fcc_wrap_360f(fcc_finite_or(bus->gps_track_deg.value, 0.0f));
    out->radar_alt_agl_ft = fcc_finite_clamped(bus->radar_alt_agl_ft.value, 0.0f, ADAHRS_RADALT_MAX_FT, 0.0f);
    out->ils_loc_dots = fcc_finite_clamped(bus->ils_loc_dots.value, -5.0f, 5.0f, 0.0f);
    out->ils_gs_dots = fcc_finite_clamped(bus->ils_gs_dots.value, -5.0f, 5.0f, 0.0f);
    out->vor_cdi_dots = fcc_finite_clamped(bus->vor_cdi_dots.value, -5.0f, 5.0f, 0.0f);
    out->dme_nm = fcc_finite_clamped(bus->dme_nm.value, 0.0f, 500.0f, 0.0f);
    out->bus_voltage_v = fcc_finite_clamped(bus->bus_voltage_v.value, 0.0f, 40.0f, 0.0f);
    out->flaps_pos_deg = fcc_finite_clamped(bus->flaps_pos_deg.value, 0.0f, 30.0f, 0.0f);
    out->rpm = fcc_finite_clamped(bus->rpm.value, 0.0f, 3500.0f, 0.0f);
    out->weight_scale_factor = fcc_finite_clamped(bus->weight_scale_factor, ADAHRS_WEIGHT_SCALE_MIN, ADAHRS_WEIGHT_SCALE_MAX, 1.0f);

    /* Step 1: 0-tick NaN/Inf/SSM/envelope isolation */
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        uint8_t ssm_ovr = (faults != NULL) ? faults->adahrs_ssm_override[i] : 0xFFu;
        uint8_t inj_nan = (faults != NULL) ? faults->adahrs_inject_nan[i] : 0u;
        uint8_t ch_ok = channel_is_valid(&bus->ch[i], ssm_ovr, inj_nan);
        out->channel_ssm[i] = compute_channel_ssm(&bus->ch[i], ssm_ovr, inj_nan);

        if (ch_ok == 0u || voter->channel_latched_failed[i] != 0u) {
            valid[i] = 0u;
        } else {
            valid[i] = 1u;
            idx[healthy_count] = i;
            healthy_count = (uint8_t)(healthy_count + 1u);
        }
    }

    /* Step 2: 3-channel median & 15-tick miscompare trip with 7-tick clear hysteresis */
    if (healthy_count == 3u) {
        float med_ias = fcc_median3f(bus->ch[0].ias_kt.value, bus->ch[1].ias_kt.value, bus->ch[2].ias_kt.value);
        float med_alt = fcc_median3f(bus->ch[0].alt_msl_ft.value, bus->ch[1].alt_msl_ft.value, bus->ch[2].alt_msl_ft.value);
        float med_pitch = fcc_median3f(bus->ch[0].pitch_deg.value, bus->ch[1].pitch_deg.value, bus->ch[2].pitch_deg.value);
        float med_roll = fcc_wrap_180f(fcc_angle_median3f(
            bus->ch[0].roll_deg.value,
            bus->ch[1].roll_deg.value,
            bus->ch[2].roll_deg.value
        ));
        float med_hdg = fcc_angle_median3f(
            bus->ch[0].heading_true_deg.value,
            bus->ch[1].heading_true_deg.value,
            bus->ch[2].heading_true_deg.value
        );

        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            float d_ias = fabsf(bus->ch[i].ias_kt.value - med_ias);
            float d_alt = fabsf(bus->ch[i].alt_msl_ft.value - med_alt);
            float d_pit = fabsf(bus->ch[i].pitch_deg.value - med_pitch);
            float d_rol = fabsf(fcc_wrap_180f(bus->ch[i].roll_deg.value - med_roll));
            float d_hdg = fabsf(fcc_wrap_180f(bus->ch[i].heading_true_deg.value - med_hdg));
            uint8_t mis = (d_ias > ADAHRS_MIS_IAS_KT || d_alt > ADAHRS_MIS_ALT_FT ||
                           d_pit > ADAHRS_MIS_PITCH_DEG || d_rol > ADAHRS_MIS_ROLL_DEG ||
                           d_hdg > ADAHRS_MIS_HDG_DEG) ? 1u : 0u;
            if (mis != 0u) {
                voter->clear_ticks[i] = 0u;
                if (voter->miscompare_ticks[i] < 255u) {
                    voter->miscompare_ticks[i] = (uint8_t)(voter->miscompare_ticks[i] + 1u);
                }
                if (voter->miscompare_ticks[i] >= ADAHRS_MISCOMPARE_TRIP_TICKS) {
                    voter->channel_latched_failed[i] = 1u;
                    valid[i] = 0u;
                }
            } else {
                if (voter->miscompare_ticks[i] > 0u) {
                    if (voter->clear_ticks[i] < 255u) {
                        voter->clear_ticks[i] = (uint8_t)(voter->clear_ticks[i] + 1u);
                    }
                    if (voter->clear_ticks[i] >= ADAHRS_MISCOMPARE_CLEAR_TICKS) {
                        voter->miscompare_ticks[i] = 0u;
                        voter->clear_ticks[i] = 0u;
                    }
                }
            }
        }

        healthy_count = 0u;
        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            if (valid[i] != 0u) {
                idx[healthy_count] = i;
                healthy_count = (uint8_t)(healthy_count + 1u);
            }
        }
    }

    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        if (valid[i] != 0u) {
            out->channel_healthy_mask = (uint8_t)(out->channel_healthy_mask | (uint8_t)(1u << i));
        }
    }
    out->healthy_count = healthy_count;

    /* Step 3: Vote output based on surviving healthy channels */
    if (healthy_count == 3u) {
        out->ias_kt = fcc_median3f(bus->ch[0].ias_kt.value, bus->ch[1].ias_kt.value, bus->ch[2].ias_kt.value);
        out->tas_kt = fcc_median3f(bus->ch[0].tas_kt.value, bus->ch[1].tas_kt.value, bus->ch[2].tas_kt.value);
        out->alt_msl_ft = fcc_median3f(bus->ch[0].alt_msl_ft.value, bus->ch[1].alt_msl_ft.value, bus->ch[2].alt_msl_ft.value);
        out->vsi_fpm = fcc_median3f(bus->ch[0].vsi_fpm.value, bus->ch[1].vsi_fpm.value, bus->ch[2].vsi_fpm.value);
        out->pitch_deg = fcc_median3f(bus->ch[0].pitch_deg.value, bus->ch[1].pitch_deg.value, bus->ch[2].pitch_deg.value);
        out->roll_deg = fcc_wrap_180f(fcc_angle_median3f(
            bus->ch[0].roll_deg.value,
            bus->ch[1].roll_deg.value,
            bus->ch[2].roll_deg.value
        ));
        out->heading_true_deg = fcc_angle_median3f(
            bus->ch[0].heading_true_deg.value,
            bus->ch[1].heading_true_deg.value,
            bus->ch[2].heading_true_deg.value
        );
        out->pitch_rate_dps = fcc_median3f(bus->ch[0].pitch_rate_dps.value, bus->ch[1].pitch_rate_dps.value, bus->ch[2].pitch_rate_dps.value);
        out->roll_rate_dps = fcc_median3f(bus->ch[0].roll_rate_dps.value, bus->ch[1].roll_rate_dps.value, bus->ch[2].roll_rate_dps.value);
        out->yaw_rate_dps = fcc_median3f(bus->ch[0].yaw_rate_dps.value, bus->ch[1].yaw_rate_dps.value, bus->ch[2].yaw_rate_dps.value);
        out->normal_g = fcc_median3f(bus->ch[0].normal_g.value, bus->ch[1].normal_g.value, bus->ch[2].normal_g.value);
        out->slip_ball_norm = fcc_median3f(bus->ch[0].slip_ball_norm.value, bus->ch[1].slip_ball_norm.value, bus->ch[2].slip_ball_norm.value);
        out->alpha_deg = fcc_median3f(bus->ch[0].alpha_deg.value, bus->ch[1].alpha_deg.value, bus->ch[2].alpha_deg.value);
        out->oat_c = fcc_median3f(bus->ch[0].oat_c.value, bus->ch[1].oat_c.value, bus->ch[2].oat_c.value);
        out->voted_ssm = (uint8_t)ARINC_SSM_NO;
    } else if (healthy_count == 2u) {
        const AdahrsChannel_t *a = &bus->ch[idx[0]];
        const AdahrsChannel_t *b = &bus->ch[idx[1]];
        float avg_vsi = 0.5f * (a->vsi_fpm.value + b->vsi_fpm.value);
        float ias_diff = fabsf(a->ias_kt.value - b->ias_kt.value);
        float alt_diff = fabsf(a->alt_msl_ft.value - b->alt_msl_ft.value);

        out->tas_kt = 0.5f * (a->tas_kt.value + b->tas_kt.value);
        out->vsi_fpm = avg_vsi;
        out->pitch_deg = 0.5f * (a->pitch_deg.value + b->pitch_deg.value);
        out->roll_deg = fcc_wrap_180f(fcc_angle_avg2f(a->roll_deg.value, b->roll_deg.value));
        out->heading_true_deg = fcc_angle_avg2f(a->heading_true_deg.value, b->heading_true_deg.value);
        out->pitch_rate_dps = 0.5f * (a->pitch_rate_dps.value + b->pitch_rate_dps.value);
        out->roll_rate_dps = 0.5f * (a->roll_rate_dps.value + b->roll_rate_dps.value);
        out->yaw_rate_dps = 0.5f * (a->yaw_rate_dps.value + b->yaw_rate_dps.value);
        out->normal_g = 0.5f * (a->normal_g.value + b->normal_g.value);
        out->slip_ball_norm = 0.5f * (a->slip_ball_norm.value + b->slip_ball_norm.value);
        out->alpha_deg = 0.5f * (a->alpha_deg.value + b->alpha_deg.value);
        out->oat_c = 0.5f * (a->oat_c.value + b->oat_c.value);

        /* Cross-check IAS if 2 surviving channels diverge */
        if (ias_diff > ADAHRS_MIS_IAS_KT) {
            float v_ref = aero_crosscheck_ias_kt(out->rpm, out->flaps_pos_deg, avg_vsi, out->weight_scale_factor);
            if ((out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u && out->gps_gs_kt > 20.0f) {
                v_ref = 0.5f * (v_ref + out->gps_gs_kt);
            }
            out->ias_kt = (fabsf(a->ias_kt.value - v_ref) <= fabsf(b->ias_kt.value - v_ref))
                              ? a->ias_kt.value
                              : b->ias_kt.value;
            out->pitot_blocked = 1u;
        } else {
            out->ias_kt = 0.5f * (a->ias_kt.value + b->ias_kt.value);
        }

        /* Cross-check Altitude against GPS if 2 surviving channels diverge */
        if (alt_diff > ADAHRS_MIS_ALT_FT && (out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u) {
            out->alt_msl_ft = (fabsf(a->alt_msl_ft.value - out->gps_alt_msl_ft) <=
                               fabsf(b->alt_msl_ft.value - out->gps_alt_msl_ft))
                                  ? a->alt_msl_ft.value
                                  : b->alt_msl_ft.value;
            out->static_port_blocked = 1u;
        } else {
            out->alt_msl_ft = 0.5f * (a->alt_msl_ft.value + b->alt_msl_ft.value);
        }

        /* Flag partial-panel if surviving duplex channels diverge in attitude */
        if (fabsf(a->pitch_deg.value - b->pitch_deg.value) > ADAHRS_DUPLEX_PITCH_DIV_DEG ||
            fabsf(fcc_wrap_180f(a->roll_deg.value - b->roll_deg.value)) > ADAHRS_DUPLEX_ROLL_DIV_DEG) {
            out->partial_panel = 1u;
        }
        out->voted_ssm = (uint8_t)ARINC_SSM_NO;
    } else if (healthy_count == 1u) {
        copy_channel_to_out(&bus->ch[idx[0]], out);
        out->voted_ssm = (uint8_t)ARINC_SSM_NO;
    } else {
        /* 0 healthy channels: SSM=FW partial-panel finite fallback */
        out->voted_ssm = (uint8_t)ARINC_SSM_FW;
        out->partial_panel = 1u;
        if (voter->initialized != 0u) {
            out->ias_kt = voter->last_good_ias_kt;
            out->tas_kt = voter->last_good_tas_kt;
            out->alt_msl_ft = ((out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u)
                                  ? out->gps_alt_msl_ft
                                  : voter->last_good_alt_msl_ft;
            out->vsi_fpm = voter->last_good_vsi_fpm;
            out->pitch_deg = voter->last_good_pitch_deg;
            out->roll_deg = voter->last_good_roll_deg;
            out->heading_true_deg = ((out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u && out->gps_gs_kt > 15.0f)
                                        ? out->gps_track_deg
                                        : voter->last_good_heading_deg;
            out->normal_g = voter->last_good_normal_g;
            out->alpha_deg = voter->last_good_alpha_deg;
            out->oat_c = voter->last_good_oat_c;
        } else {
            out->ias_kt = ((out->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 0.0f : 65.0f;
            out->tas_kt = out->ias_kt;
            out->alt_msl_ft = ((out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u) ? out->gps_alt_msl_ft : 0.0f;
            out->heading_true_deg = ((out->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u) ? out->gps_track_deg : 0.0f;
            out->normal_g = 1.0f;
            out->oat_c = 15.0f;
        }
    }

    if ((out->discrete_flags & ADAHRS_DISC_VAC_OK) == 0u && (out->discrete_flags & ADAHRS_DISC_WOW) == 0u) {
        out->partial_panel = 1u;
    }

    sanitize_voter_output(out);

    if (healthy_count >= 1u) {
        voter->initialized = 1u;
        voter->last_good_ias_kt = out->ias_kt;
        voter->last_good_tas_kt = out->tas_kt;
        voter->last_good_alt_msl_ft = out->alt_msl_ft;
        voter->last_good_vsi_fpm = out->vsi_fpm;
        voter->last_good_pitch_deg = out->pitch_deg;
        voter->last_good_roll_deg = out->roll_deg;
        voter->last_good_heading_deg = out->heading_true_deg;
        voter->last_good_normal_g = out->normal_g;
        voter->last_good_alpha_deg = out->alpha_deg;
        voter->last_good_oat_c = out->oat_c;
    }
}
