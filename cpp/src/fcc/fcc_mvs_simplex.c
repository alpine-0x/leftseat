#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float mvs_clampf(float x, float lo, float hi) {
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

static float mvs_finite_clamped(float x, float lo, float hi, float fallback) {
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

static float mvs_median3f(float a, float b, float c) {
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

static float mvs_max4f(float a, float b, float c, float d) {
    float m = (a > b) ? a : b;
    if (c > m) { m = c; }
    if (d > m) { m = d; }
    return m;
}

static uint8_t mvs_majority3_u8(uint8_t a, uint8_t b, uint8_t c) {
    uint8_t ba = (a != 0u) ? 1u : 0u;
    uint8_t bb = (b != 0u) ? 1u : 0u;
    uint8_t bc = (c != 0u) ? 1u : 0u;
    return (uint8_t)((ba & bb) | (bb & bc) | (ba & bc));
}

static uint8_t lane_cmd_is_finite(const FccControlSurfaceTarget_t *c) {
    if (c == NULL || c->valid == 0u) {
        return 0u;
    }
    if (!isfinite(c->aileron) || !isfinite(c->elevator) ||
        !isfinite(c->rudder) || !isfinite(c->elevator_trim) ||
        !isfinite(c->throttle)) {
        return 0u;
    }
    if (!isfinite(c->pitch_cmd_deg) || !isfinite(c->roll_cmd_deg) ||
        !isfinite(c->vs_cmd_fpm) || !isfinite(c->effective_target_ias_kt)) {
        return 0u;
    }
    return 1u;
}

static void simplex_safe_envelope_law(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    FccControlSurfaceTarget_t *out
) {
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float roll_rate_dps = 0.0f;
    float pitch_rate_dps = 0.0f;
    float slip_ball = 0.0f;
    float ias_kt = 70.0f;
    float flaps_deg = 0.0f;
    float w_scale = 1.0f;
    float normal_g = 1.0f;
    uint8_t engine_out = 0u;
    uint8_t ice_active = 0u;
    float phi_cmd = 0.0f;
    float vs_kt;
    float v_safe;
    float pitch_target;
    float ail_cmd;
    float ele_cmd;
    float rud_cmd;
    float thr_cmd;

    if (sensors != NULL) {
        roll_deg = mvs_finite_clamped(sensors->roll_deg, -ADAHRS_ROLL_ABS_MAX_DEG, ADAHRS_ROLL_ABS_MAX_DEG, 0.0f);
        pitch_deg = mvs_finite_clamped(sensors->pitch_deg, -ADAHRS_PITCH_ABS_MAX_DEG, ADAHRS_PITCH_ABS_MAX_DEG, 0.0f);
        roll_rate_dps = mvs_finite_clamped(sensors->roll_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS, 0.0f);
        pitch_rate_dps = mvs_finite_clamped(sensors->pitch_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS, ADAHRS_RATE_ABS_MAX_DPS, 0.0f);
        slip_ball = mvs_finite_clamped(sensors->slip_ball_norm, -1.0f, 1.0f, 0.0f);
        ias_kt = mvs_finite_clamped(sensors->ias_kt, ADAHRS_IAS_OUT_MIN_KT, ADAHRS_IAS_MAX_KT, 70.0f);
        flaps_deg = mvs_finite_clamped(sensors->flaps_pos_deg, 0.0f, 30.0f, 0.0f);
        w_scale = mvs_finite_clamped(sensors->weight_scale_factor, FCC_WEIGHT_SCALE_NORM_MIN, FCC_WEIGHT_SCALE_NORM_MAX, 1.0f);
        normal_g = mvs_finite_clamped(sensors->normal_g, ADAHRS_NORMAL_G_MIN, ADAHRS_NORMAL_G_MAX, 1.0f);
        if ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u) {
            ice_active = 1u;
        }
    }

    if (guidance != NULL) {
        engine_out = guidance->engine_out ? 1u : 0u;
        if (guidance->icing_suspected != 0u) {
            ice_active = 1u;
        }
        if (guidance->lat_mode == (uint8_t)GFC_LAT_ROL && isfinite(guidance->target_bank_deg)) {
            phi_cmd = mvs_clampf(guidance->target_bank_deg, -FCC_MON_MAX_BANK_DEG, FCC_MON_MAX_BANK_DEG);
        }
    }

    /* Wings-level safe envelope (<= 15 deg bank) */
    ail_cmd = mvs_clampf(0.035f * (phi_cmd - roll_deg) - 0.010f * roll_rate_dps, -0.50f, 0.50f);
    rud_cmd = mvs_clampf(0.40f * slip_ball, -0.40f, 0.40f);

    /* Safe airspeed floor: 1.30 * Vs(flaps) * weight_scale (+ 8 kt icing margin <= 84.375 < Va) */
    vs_kt = FCC_C172_VS_CLEAN_KIAS - FCC_C172_VS_FLAP_DELTA_KIAS * (flaps_deg / 30.0f);
    v_safe = FCC_MON_VS_SCALE * vs_kt * w_scale + ((ice_active != 0u) ? FCC_ICE_MARGIN_KIAS : 0.0f);

    if (ias_kt < v_safe) {
        /* Nose-down unload to recover airspeed margin >= 1.30 * Vs */
        float deficit = mvs_clampf(v_safe - ias_kt, 0.0f, 60.0f);
        pitch_target = mvs_clampf(-2.0f - 0.20f * deficit, -8.0f, -1.0f);
        thr_cmd = (engine_out != 0u) ? 0.0f : 1.0f;
        out->underspeed_active = 1u;
        out->w_h_zero = 1u;
    } else {
        /* Proportional pitch hold in [0 .. +3 deg] */
        pitch_target = FCC_MON_PITCH_HOLD_DEG;
        thr_cmd = (engine_out != 0u) ? 0.0f : 0.65f;
        out->underspeed_active = 0u;
        out->w_h_zero = (engine_out != 0u) ? 1u : 0u;
    }

    ele_cmd = mvs_clampf(0.050f * (pitch_target - pitch_deg) - 0.015f * pitch_rate_dps, -0.55f, 0.55f);

    /* Hard G-limit awareness inside MON */
    if (normal_g >= FCC_MON_G_LIM_POS && ele_cmd > 0.0f) {
        ele_cmd = 0.0f;
    }
    if (normal_g <= FCC_MON_G_LIM_NEG && ele_cmd < 0.0f) {
        ele_cmd = 0.0f;
    }

    out->aileron = ail_cmd;
    out->elevator = ele_cmd;
    out->rudder = rud_cmd;
    out->elevator_trim = 0.0f;
    out->throttle = thr_cmd;
    out->pitch_cmd_deg = pitch_target;
    out->roll_cmd_deg = phi_cmd;
    out->vs_cmd_fpm = 0.0f;
    out->effective_target_ias_kt = v_safe;
    out->valid = 1u;
}

void fcc_mvs_simplex_reset(FccMvsState_t *mvs) {
    uint8_t i;
    if (mvs == NULL) {
        return;
    }
    memset(mvs, 0, sizeof(*mvs));
    mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_TRIPLEX;
    mvs->active_lane = (uint8_t)FCC_LANE_A;
    for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
        mvs->lane_healthy[i] = 1u;
        mvs->miscompare_ticks[i] = 0u;
    }
    mvs->duplex_miscompare_ticks = 0u;
}

void fcc_mvs_simplex_step(
    FccMvsState_t *mvs,
    const FccControlSurfaceTarget_t lane_cmd[MAX_FCC_LANES],
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    FccControlSurfaceTarget_t *out
) {
    FccControlSurfaceTarget_t san[MAX_FCC_LANES];
    uint8_t healthy_idx[MAX_FCC_LANES];
    uint8_t healthy_count = 0u;
    uint8_t i;

    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    if (mvs == NULL || lane_cmd == NULL) {
        simplex_safe_envelope_law(sensors, guidance, out);
        return;
    }

    /* Step 1: 0-tick non-finite isolation + bounded clamping on finite lanes */
    for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
        if (lane_cmd_is_finite(&lane_cmd[i]) == 0u) {
            mvs->lane_healthy[i] = 0u;
            memset(&san[i], 0, sizeof(san[i]));
        } else {
            san[i] = lane_cmd[i];
            san[i].aileron = mvs_clampf(san[i].aileron, -1.0f, 1.0f);
            san[i].elevator = mvs_clampf(san[i].elevator, -1.0f, 1.0f);
            san[i].rudder = mvs_clampf(san[i].rudder, -1.0f, 1.0f);
            san[i].elevator_trim = mvs_clampf(san[i].elevator_trim, -1.0f, 1.0f);
            san[i].throttle = mvs_clampf(san[i].throttle, 0.0f, 1.0f);
            san[i].pitch_cmd_deg = mvs_clampf(san[i].pitch_cmd_deg, -45.0f, 45.0f);
            san[i].roll_cmd_deg = mvs_clampf(san[i].roll_cmd_deg, -60.0f, 60.0f);
            san[i].vs_cmd_fpm = mvs_clampf(san[i].vs_cmd_fpm, -4000.0f, 4000.0f);
            san[i].effective_target_ias_kt = mvs_clampf(san[i].effective_target_ias_kt, 0.0f, 260.0f);
        }

        if (mvs->lane_healthy[i] != 0u) {
            healthy_idx[healthy_count] = i;
            healthy_count = (uint8_t)(healthy_count + 1u);
        }
    }

    /* Step 2: Stay latched in SIMPLEX_MON once promoted until explicit reset */
    if (mvs->redundancy_mode == (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON || healthy_count <= 1u) {
        mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON;
        mvs->active_lane = (uint8_t)FCC_LANE_MON_SIMPLEX;
        simplex_safe_envelope_law(sensors, guidance, out);
        return;
    }

    /* Step 3: TRIPLEX MVS + 15-tick comparator */
    if (healthy_count == 3u && mvs->redundancy_mode == (uint8_t)FCC_REDUNDANCY_TRIPLEX) {
        float med_ail = mvs_median3f(san[0].aileron, san[1].aileron, san[2].aileron);
        float med_ele = mvs_median3f(san[0].elevator, san[1].elevator, san[2].elevator);
        float med_rud = mvs_median3f(san[0].rudder, san[1].rudder, san[2].rudder);
        float med_trm = mvs_median3f(san[0].elevator_trim, san[1].elevator_trim, san[2].elevator_trim);
        float med_thr = mvs_median3f(san[0].throttle, san[1].throttle, san[2].throttle);
        float med_pit = mvs_median3f(san[0].pitch_cmd_deg, san[1].pitch_cmd_deg, san[2].pitch_cmd_deg);
        float med_rol = mvs_median3f(san[0].roll_cmd_deg, san[1].roll_cmd_deg, san[2].roll_cmd_deg);
        float med_vs  = mvs_median3f(san[0].vs_cmd_fpm, san[1].vs_cmd_fpm, san[2].vs_cmd_fpm);
        float med_ias = mvs_median3f(san[0].effective_target_ias_kt, san[1].effective_target_ias_kt, san[2].effective_target_ias_kt);

        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            float d = mvs_max4f(
                fabsf(san[i].aileron - med_ail),
                fabsf(san[i].elevator - med_ele),
                fabsf(san[i].rudder - med_rud),
                fabsf(san[i].throttle - med_thr)
            );
            if (d > FCC_MVS_EPS_CMP) {
                if (mvs->miscompare_ticks[i] < 255u) {
                    mvs->miscompare_ticks[i] = (uint8_t)(mvs->miscompare_ticks[i] + 1u);
                }
                if (mvs->miscompare_ticks[i] >= FCC_MVS_TRIP_TICKS) {
                    mvs->lane_healthy[i] = 0u;
                }
            } else {
                mvs->miscompare_ticks[i] = 0u;
            }
        }

        healthy_count = 0u;
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            if (mvs->lane_healthy[i] != 0u) {
                healthy_idx[healthy_count] = i;
                healthy_count = (uint8_t)(healthy_count + 1u);
            }
        }

        if (healthy_count == 3u) {
            mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_TRIPLEX;
            mvs->active_lane = (uint8_t)FCC_LANE_A;
            out->aileron = med_ail;
            out->elevator = med_ele;
            out->rudder = med_rud;
            out->elevator_trim = med_trm;
            out->throttle = med_thr;
            out->pitch_cmd_deg = med_pit;
            out->roll_cmd_deg = med_rol;
            out->vs_cmd_fpm = med_vs;
            out->effective_target_ias_kt = med_ias;
            out->underspeed_active = mvs_majority3_u8(
                san[0].underspeed_active, san[1].underspeed_active, san[2].underspeed_active
            );
            out->w_h_zero = mvs_majority3_u8(
                san[0].w_h_zero, san[1].w_h_zero, san[2].w_h_zero
            );
            out->valid = 1u;
            return;
        }
    }

    /* Step 4: DEGRADED_DUPLEX (2 healthy lanes) */
    if (healthy_count == 2u) {
        uint8_t a = healthy_idx[0];
        uint8_t b = healthy_idx[1];
        float d_ab = mvs_max4f(
            fabsf(san[a].aileron - san[b].aileron),
            fabsf(san[a].elevator - san[b].elevator),
            fabsf(san[a].rudder - san[b].rudder),
            fabsf(san[a].throttle - san[b].throttle)
        );
        mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX;
        mvs->active_lane = a;

        if (d_ab > FCC_MVS_EPS_CMP) {
            if (mvs->duplex_miscompare_ticks < 255u) {
                mvs->duplex_miscompare_ticks = (uint8_t)(mvs->duplex_miscompare_ticks + 1u);
            }
            if (mvs->duplex_miscompare_ticks >= FCC_MVS_TRIP_TICKS) {
                float da;
                float db;
                mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON;
                mvs->active_lane = (uint8_t)FCC_LANE_MON_SIMPLEX;
                simplex_safe_envelope_law(sensors, guidance, out);
                da = mvs_max4f(
                    fabsf(san[a].aileron - out->aileron),
                    fabsf(san[a].elevator - out->elevator),
                    fabsf(san[a].rudder - out->rudder),
                    fabsf(san[a].throttle - out->throttle)
                );
                db = mvs_max4f(
                    fabsf(san[b].aileron - out->aileron),
                    fabsf(san[b].elevator - out->elevator),
                    fabsf(san[b].rudder - out->rudder),
                    fabsf(san[b].throttle - out->throttle)
                );
                if (da >= db) {
                    mvs->lane_healthy[a] = 0u;
                } else {
                    mvs->lane_healthy[b] = 0u;
                }
                return;
            }
        } else {
            mvs->duplex_miscompare_ticks = 0u;
        }

        out->aileron = 0.5f * (san[a].aileron + san[b].aileron);
        out->elevator = 0.5f * (san[a].elevator + san[b].elevator);
        out->rudder = 0.5f * (san[a].rudder + san[b].rudder);
        out->elevator_trim = 0.5f * (san[a].elevator_trim + san[b].elevator_trim);
        out->throttle = 0.5f * (san[a].throttle + san[b].throttle);
        out->pitch_cmd_deg = 0.5f * (san[a].pitch_cmd_deg + san[b].pitch_cmd_deg);
        out->roll_cmd_deg = 0.5f * (san[a].roll_cmd_deg + san[b].roll_cmd_deg);
        out->vs_cmd_fpm = 0.5f * (san[a].vs_cmd_fpm + san[b].vs_cmd_fpm);
        out->effective_target_ias_kt = 0.5f * (san[a].effective_target_ias_kt + san[b].effective_target_ias_kt);
        out->underspeed_active = (san[a].underspeed_active || san[b].underspeed_active) ? 1u : 0u;
        out->w_h_zero = (san[a].w_h_zero || san[b].w_h_zero) ? 1u : 0u;
        out->valid = 1u;
        return;
    }

    /* Step 5: <= 1 healthy lane -> promote MON SIMPLEX_SAFE_ENVELOPE */
    mvs->redundancy_mode = (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON;
    mvs->active_lane = (uint8_t)FCC_LANE_MON_SIMPLEX;
    simplex_safe_envelope_law(sensors, guidance, out);
}
