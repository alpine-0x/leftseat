#include "leftseat/fcc/fcc_lanes.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define FCC_G_MPS2      9.80665f
#define FCC_KT_TO_MPS   0.514444444f
#define FCC_M_PER_FT    0.3048f
#define FCC_RAD_TO_DEG  57.2957795f
#define FCC_DEG_TO_RAD  0.0174532925f
#define FCC_PI          3.14159265f

static float lanes_clampf(float x, float lo, float hi) {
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

static float lanes_finite_clamped(float x, float lo, float hi, float fallback) {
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

static float lanes_median3f(float a, float b, float c) {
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

static float lanes_heading_diff_deg(float target_deg, float current_deg) {
    float d = target_deg - current_deg;
    int k;
    if (!isfinite(d)) {
        return 0.0f;
    }
    for (k = 0; k < 4; ++k) {
        if (d >= 180.0f) {
            d -= 360.0f;
        } else if (d < -180.0f) {
            d += 360.0f;
        } else {
            break;
        }
    }
    return lanes_clampf(d, -180.0f, 180.0f);
}

static float lanes_stall_speed_kias(float flaps_deg) {
    float f = lanes_clampf(flaps_deg, 0.0f, 30.0f);
    return FCC_C172_VS_CLEAN_KIAS - FCC_C172_VS_FLAP_DELTA_KIAS * (f / 30.0f);
}

static float lanes_trim_alpha_deg(float ias_kt, float flaps_deg) {
    float v = lanes_clampf(ias_kt, 44.0f, 160.0f);
    float f = lanes_clampf(flaps_deg, 0.0f, 30.0f);
    float ratio = v / 65.0f;
    float flap_shift;
    if (f <= 10.0f) {
        flap_shift = -1.89f * (f / 10.0f);
    } else if (f <= 20.0f) {
        flap_shift = -1.89f - 1.05f * ((f - 10.0f) / 10.0f);
    } else {
        flap_shift = -2.94f - 0.51f * ((f - 20.0f) / 10.0f);
    }
    return lanes_clampf(-3.26f + 8.77f / (ratio * ratio) + flap_shift, -3.5f, 14.5f);
}

static float lanes_throttle_ff(
    const AdahrsVoterOutput_t *sensors,
    float v_cmd_kt,
    float gamma_cmd
) {
    float ff = 0.50f + 2.6f * gamma_cmd + 0.004f * (v_cmd_kt - 80.0f);
    if (sensors->flaps_pos_deg > 5.0f) {
        ff += 0.08f * (sensors->flaps_pos_deg / 30.0f);
    }
    return ff;
}

static uint8_t lanes_is_ice_active(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance
) {
    if ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u) {
        return 1u;
    }
    return (guidance->icing_suspected != 0u) ? 1u : 0u;
}

static uint8_t lanes_is_turb_active(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance
) {
    if ((sensors->discrete_flags & ADAHRS_DISC_SEVERE_TURB) != 0u) {
        return 1u;
    }
    return (guidance->turbulence_mode != 0u) ? 1u : 0u;
}

static float lanes_effective_target_ias_kt(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float *v_min_kt_out
) {
    float flaps_deg = lanes_finite_clamped(sensors->flaps_pos_deg, 0.0f, 30.0f, 0.0f);
    float w_scale = lanes_finite_clamped(sensors->weight_scale_factor, FCC_WEIGHT_SCALE_NORM_MIN, FCC_WEIGHT_SCALE_NORM_MAX, 1.0f);
    float ice_margin = (lanes_is_ice_active(sensors, guidance) != 0u) ? FCC_ICE_MARGIN_KIAS : 0.0f;
    float v_min_kt = FCC_NORMAL_VS_SCALE * lanes_stall_speed_kias(flaps_deg) * w_scale + ice_margin;
    float target_ias = lanes_finite_clamped(guidance->target_ias_kt, 30.0f, 180.0f, 75.0f);
    float v_cmd_kt = (target_ias > v_min_kt) ? target_ias : v_min_kt;

    if (lanes_is_turb_active(sensors, guidance) != 0u) {
        float va_kt = lanes_clampf(FCC_C172_VA_REF_KIAS * w_scale, v_min_kt, FCC_C172_VA_MAX_KIAS);
        if (v_cmd_kt > va_kt) {
            v_cmd_kt = va_kt;
        }
    }

    if (flaps_deg > 10.0f) {
        if (v_cmd_kt > 80.0f) { v_cmd_kt = 80.0f; }
    } else if (flaps_deg > 2.0f) {
        if (v_cmd_kt > 104.0f) { v_cmd_kt = 104.0f; }
    } else {
        if (v_cmd_kt > 145.0f) { v_cmd_kt = 145.0f; }
    }

    *v_min_kt_out = v_min_kt;
    return v_cmd_kt;
}

static float lanes_compute_vs_cmd_fpm(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance
) {
    float min_vs = lanes_finite_clamped(guidance->min_vs_fpm, -3000.0f, 0.0f, -750.0f);
    float max_vs = lanes_finite_clamped(guidance->max_vs_fpm, 0.0f, 3000.0f, 750.0f);

    if (guidance->has_target_vs != 0u ||
        guidance->vert_mode == (uint8_t)GFC_VERT_VS ||
        guidance->vert_mode == (uint8_t)GFC_VERT_GS ||
        guidance->vert_mode == (uint8_t)GFC_VERT_GP) {
        return lanes_clampf(lanes_finite_clamped(guidance->target_vs_fpm, -3000.0f, 3000.0f, 0.0f), min_vs, max_vs);
    }

    if (guidance->has_target_alt != 0u ||
        guidance->vert_mode == (uint8_t)GFC_VERT_ALT ||
        guidance->vert_mode == (uint8_t)GFC_VERT_ALTS) {
        float alt_err = lanes_finite_clamped(guidance->target_alt_ft, -1500.0f, 30000.0f, sensors->alt_msl_ft) - sensors->alt_msl_ft;
        float alt_kp = (lanes_is_turb_active(sensors, guidance) != 0u)
                           ? FCC_TURB_ALT_KP_FPM_PER_FT
                           : 8.0f;
        return lanes_clampf(alt_err * alt_kp, min_vs, max_vs);
    }

    return 0.0f;
}

static float lanes_compute_bank_cmd_deg(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance
) {
    float max_bank = lanes_finite_clamped(guidance->max_bank_deg, 5.0f, 45.0f, 25.0f);
    uint8_t pp = (guidance->partial_panel != 0u || sensors->partial_panel != 0u) ? 1u : 0u;
    if (pp != 0u && max_bank > FCC_PP_MAX_BANK_DEG) {
        max_bank = FCC_PP_MAX_BANK_DEG;
    }

    if (guidance->has_track_line != 0u) {
        float eta_deg = lanes_finite_clamped(guidance->track_line_eta_deg, -180.0f, 180.0f, 0.0f);
        float vg_kt = ((sensors->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u && sensors->gps_gs_kt > 15.0f)
                          ? sensors->gps_gs_kt
                          : sensors->tas_kt;
        float vg = lanes_clampf(vg_kt * FCC_KT_TO_MPS, 18.0f, 120.0f);
        float l1_dist = (1.0f / FCC_PI) * 0.88f * 19.0f * vg;
        float eta_rad;
        float a_lat;
        float bank;
        if (l1_dist < 130.0f) {
            l1_dist = 130.0f;
        }
        eta_rad = lanes_clampf(eta_deg * FCC_DEG_TO_RAD, -FCC_PI * 0.45f, FCC_PI * 0.45f);
        a_lat = 2.0f * (vg * vg / l1_dist) * sinf(eta_rad);
        bank = atan2f(a_lat, FCC_G_MPS2) * FCC_RAD_TO_DEG;
        return lanes_clampf(bank, -max_bank, max_bank);
    }

    if (guidance->lat_mode == (uint8_t)GFC_LAT_ROL) {
        return lanes_clampf(lanes_finite_clamped(guidance->target_bank_deg, -45.0f, 45.0f, 0.0f), -max_bank, max_bank);
    }

    if (guidance->lat_mode == (uint8_t)GFC_LAT_HDG ||
        guidance->lat_mode == (uint8_t)GFC_LAT_TOGA ||
        guidance->lat_mode == (uint8_t)GFC_LAT_NAV ||
        guidance->lat_mode == (uint8_t)GFC_LAT_LOC ||
        guidance->lat_mode == (uint8_t)GFC_LAT_BC) {
        float ref_hdg = (guidance->use_track != 0u &&
                         (sensors->discrete_flags & ADAHRS_DISC_GPS_VALID) != 0u &&
                         sensors->gps_gs_kt > 15.0f)
                            ? sensors->gps_track_deg
                            : sensors->heading_true_deg;
        float tgt_hdg = lanes_finite_clamped(guidance->target_hdg_deg, -360.0f, 720.0f, ref_hdg);
        float err_deg = lanes_heading_diff_deg(tgt_hdg, ref_hdg);
        return lanes_clampf(1.35f * err_deg, -max_bank, max_bank);
    }

    return 0.0f;
}

void fcc_lanes_reset(FccLanesState_t *lanes) {
    if (lanes == NULL) {
        return;
    }
    memset(lanes, 0, sizeof(*lanes));
    lanes->a_thr_int = 0.55f;
    lanes->a_pitch_int_deg = 2.0f;
    lanes->a_ele_int = 0.0f;
    lanes->a_ias_dot_mps2 = 0.0f;
    lanes->b_alt_int = 2.0f;
    lanes->b_ias_int = 0.55f;
    lanes->b_ele_int = 0.0f;
    lanes->c_thr_int = 0.55f;
    lanes->c_pitch_int_deg = 2.0f;
    lanes->c_q_int = 0.0f;
}

void fcc_lanes_reset_fault_state(FccLanesState_t *lanes) {
    uint8_t i;
    if (lanes == NULL) {
        return;
    }
    for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
        lanes->fault_freeze_ail[i] = 0.0f;
        lanes->fault_freeze_ele[i] = 0.0f;
        lanes->fault_freeze_rud[i] = 0.0f;
        lanes->fault_freeze_thr[i] = 0.0f;
        lanes->fault_drift_accum[i] = 0.0f;
        lanes->fault_frozen[i] = 0u;
    }
    lanes->a_initialized = 0u;
    lanes->b_initialized = 0u;
    lanes->c_initialized = 0u;
    lanes->a_ele_int = 0.0f;
    lanes->b_ele_int = 0.0f;
    lanes->c_q_int = 0.0f;
    lanes->c_pitch_int_deg = 2.0f;
    lanes->a_ias_dot_mps2 = 0.0f;
}

void fcc_compute_flight_director(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float *fd_pitch_deg_out,
    float *fd_roll_deg_out,
    uint8_t *fd_active_out
) {
    float fd_pitch = 0.0f;
    float fd_roll = 0.0f;
    uint8_t fd_active = 0u;

    if (sensors != NULL && guidance != NULL) {
        uint8_t wow = ((sensors->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 1u : 0u;
        if (wow == 0u && (guidance->ap_engaged != 0u ||
                          guidance->lat_mode != (uint8_t)GFC_LAT_NONE ||
                          guidance->vert_mode != (uint8_t)GFC_VERT_NONE)) {
            float min_p = lanes_finite_clamped(guidance->min_pitch_deg, -20.0f, 10.0f, -8.0f);
            float max_p = lanes_finite_clamped(guidance->max_pitch_deg, 0.0f, 25.0f, 12.5f);
            float v_min_kt = 55.0f;
            float v_cmd_kt;
            if (max_p < min_p) { max_p = min_p; }
            v_cmd_kt = lanes_effective_target_ias_kt(sensors, guidance, &v_min_kt);

            fd_active = 1u;
            fd_roll = lanes_compute_bank_cmd_deg(sensors, guidance);

            if (guidance->vert_mode == (uint8_t)GFC_VERT_PIT) {
                fd_pitch = lanes_clampf(lanes_finite_clamped(guidance->target_pitch_deg, -20.0f, 25.0f, 2.0f), min_p, max_p);
            } else if (guidance->vert_mode == (uint8_t)GFC_VERT_TOGA) {
                fd_pitch = lanes_clampf(8.5f, min_p, max_p);
            } else {
                float vs_cmd_fpm = lanes_compute_vs_cmd_fpm(sensors, guidance);
                float ias_mps = lanes_clampf(sensors->ias_kt * FCC_KT_TO_MPS, 18.0f, 120.0f);
                float trim_alpha = lanes_trim_alpha_deg(sensors->ias_kt, sensors->flaps_pos_deg);
                float speed_corr = 0.25f * (sensors->ias_kt - v_cmd_kt);
                if (guidance->engine_out != 0u || guidance->speed_priority != 0u || sensors->ias_kt < v_min_kt + 1.5f) {
                    fd_pitch = lanes_clampf(sensors->pitch_deg + speed_corr, min_p, max_p);
                } else {
                    float gamma_deg = (vs_cmd_fpm / 60.0f * FCC_M_PER_FT / ias_mps) * FCC_RAD_TO_DEG;
                    fd_pitch = lanes_clampf(gamma_deg + trim_alpha + 0.12f * speed_corr, min_p, max_p);
                }
            }
        }
    }

    if (fd_pitch_deg_out != NULL) { *fd_pitch_deg_out = fd_pitch; }
    if (fd_roll_deg_out != NULL) { *fd_roll_deg_out = fd_roll; }
    if (fd_active_out != NULL) { *fd_active_out = fd_active; }
}

/* LANE A: TECS + L1 Nonlinear Guidance + Yaw Damper */
static void step_lane_a(
    FccLanesState_t *lanes,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float dt,
    float ias_dot_mps2,
    FccControlSurfaceTarget_t *out
) {
    float min_pitch = lanes_finite_clamped(guidance->min_pitch_deg, -20.0f, 10.0f, -8.0f);
    float max_pitch = lanes_finite_clamped(guidance->max_pitch_deg, 0.0f, 25.0f, 12.5f);
    float min_thr = lanes_finite_clamped(guidance->min_throttle, 0.0f, 1.0f, 0.0f);
    float max_thr = lanes_finite_clamped(guidance->max_throttle, 0.0f, 1.0f, 1.0f);
    float v_min_kt = 55.0f;
    float v_cmd_kt = lanes_effective_target_ias_kt(sensors, guidance, &v_min_kt);
    float ias_mps = sensors->ias_kt * FCC_KT_TO_MPS;
    float v_meas_mps = (ias_mps > 18.0f) ? ias_mps : 18.0f;
    float v_cmd_mps = v_cmd_kt * FCC_KT_TO_MPS;
    float vs_cmd_fpm = lanes_compute_vs_cmd_fpm(sensors, guidance);
    float vs_cmd_mps = (vs_cmd_fpm / 60.0f) * FCC_M_PER_FT;
    float vs_meas_mps = (sensors->vsi_fpm / 60.0f) * FCC_M_PER_FT;
    float gamma_cmd = vs_cmd_mps / v_meas_mps;
    float gamma_meas = vs_meas_mps / v_meas_mps;
    float ff_thr;
    float v_err_mps;
    float v_gain;
    float vdot_lim;
    float vdot_cmd;
    float ske_cmd;
    float ske_meas;
    float edot_cmd;
    float edot_meas;
    float edot_err;
    uint8_t underspeed;
    uint8_t pp;
    uint8_t stall_warn;
    uint8_t wow;
    float thr_cmd;
    float w_h;
    float w_v;
    float bdot_cmd;
    float bdot_meas;
    float bdot_err;
    float pitch_cmd_deg;
    float pitch_err_deg;
    float ele_cmd;
    float bank_cmd_deg;
    float max_bank_deg;
    float ail_cmd;
    float rud_cmd;
    float omega_cmd_dps = 0.0f;

    if (max_pitch < min_pitch) { max_pitch = min_pitch; }
    if (max_thr < min_thr) { max_thr = min_thr; }

    ff_thr = lanes_throttle_ff(sensors, v_cmd_kt, gamma_cmd);

    if (lanes->a_initialized == 0u) {
        float thr0 = lanes_clampf(ff_thr, min_thr, max_thr);
        if (isfinite(guidance->direct_throttle) && guidance->direct_throttle > 0.05f) {
            float d_thr0 = lanes_clampf(guidance->direct_throttle, min_thr, max_thr);
            thr0 = lanes_clampf(0.5f * (thr0 + d_thr0), min_thr, max_thr);
        }
        lanes->a_thr_int = thr0;
        lanes->a_pitch_int_deg = lanes_clampf(sensors->pitch_deg, min_pitch, max_pitch);
        lanes->a_ele_trim = lanes_finite_clamped(guidance->direct_elevator_trim, -0.55f, 0.55f, 0.0f);
        lanes->a_ele_int = 0.0f;
        lanes->a_roll_int = 0.0f;
        lanes->a_yaw_int = 0.0f;
        lanes->a_initialized = 1u;
    }

    v_err_mps = v_cmd_mps - ias_mps;
    v_gain = (guidance->engine_out != 0u || guidance->has_target_alt == 0u) ? 0.30f : 0.42f;
    vdot_lim = (guidance->engine_out != 0u) ? 1.6f : 2.0f;
    vdot_cmd = lanes_clampf(v_gain * v_err_mps, -vdot_lim, vdot_lim);

    ske_cmd = vdot_cmd / FCC_G_MPS2;
    ske_meas = ias_dot_mps2 / FCC_G_MPS2;

    edot_cmd = gamma_cmd + ske_cmd;
    edot_meas = gamma_meas + ske_meas;
    edot_err = edot_cmd - edot_meas;

    stall_warn = ((sensors->discrete_flags & ADAHRS_DISC_STALL_HORN) != 0u) ? 1u : 0u;
    wow = ((sensors->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 1u : 0u;
    pp = (guidance->partial_panel != 0u || sensors->partial_panel != 0u) ? 1u : 0u;

    underspeed = (stall_warn != 0u || sensors->ias_kt < v_min_kt + 1.5f || guidance->engine_out != 0u) ? 1u : 0u;

    if (guidance->engine_out != 0u) {
        thr_cmd = 0.0f;
    } else {
        float thr_raw;
        uint8_t at_high;
        uint8_t at_low;
        if (underspeed != 0u) {
            thr_raw = max_thr;
        } else {
            float v_gust = (guidance->has_target_alt != 0u && pp == 0u)
                               ? 0.025f * (v_cmd_kt - sensors->ias_kt)
                               : 0.0f;
            float edot_k = (guidance->has_target_alt != 0u && pp == 0u) ? 2.15f : 1.85f;
            thr_raw = lanes->a_thr_int + edot_k * edot_err + 0.35f * (ff_thr - lanes->a_thr_int) + v_gust;
        }
        thr_cmd = lanes_clampf(thr_raw, min_thr, max_thr);
        at_high = (thr_cmd >= max_thr - 1e-3f && edot_err > 0.0f) ? 1u : 0u;
        at_low = (thr_cmd <= min_thr + 1e-3f && edot_err < 0.0f) ? 1u : 0u;
        if (at_high == 0u && at_low == 0u) {
            lanes->a_thr_int = lanes_clampf(lanes->a_thr_int + 0.55f * edot_err * dt, min_thr, max_thr);
        }
    }

    if (guidance->engine_out != 0u || underspeed != 0u || guidance->speed_priority != 0u) {
        w_h = 0.0f;
        w_v = 2.0f;
        out->w_h_zero = 1u;
    } else if (thr_cmd >= max_thr - 0.02f && sensors->ias_kt < v_cmd_kt - 1.5f) {
        w_h = 0.15f;
        w_v = 1.85f;
        out->w_h_zero = 0u;
    } else if (thr_cmd <= min_thr + 0.02f && sensors->ias_kt > v_cmd_kt + 2.5f) {
        w_h = 0.25f;
        w_v = 1.75f;
        out->w_h_zero = 0u;
    } else {
        w_h = 1.0f;
        w_v = (guidance->has_target_alt != 0u && pp == 0u) ? 1.25f : 1.0f;
        out->w_h_zero = 0u;
    }

    bdot_cmd = w_h * gamma_cmd - w_v * ske_cmd;
    bdot_meas = w_h * gamma_meas - w_v * ske_meas;
    bdot_err = bdot_cmd - bdot_meas;

    if (guidance->vert_mode == (uint8_t)GFC_VERT_PIT && underspeed == 0u) {
        pitch_cmd_deg = lanes_clampf(lanes_finite_clamped(guidance->target_pitch_deg, -20.0f, 25.0f, 2.0f), min_pitch, max_pitch);
    } else if (pp != 0u) {
        float pitch_raw = lanes->a_pitch_int_deg + 0.45f * bdot_err * FCC_RAD_TO_DEG;
        uint8_t at_p_hi;
        uint8_t at_p_lo;
        if (stall_warn != 0u && pitch_raw > 0.0f) { pitch_raw = 0.0f; }
        pitch_cmd_deg = lanes_clampf(pitch_raw, min_pitch, max_pitch);
        at_p_hi = (pitch_cmd_deg >= max_pitch - 0.05f && bdot_err > 0.0f) ? 1u : 0u;
        at_p_lo = (pitch_cmd_deg <= min_pitch + 0.05f && bdot_err < 0.0f) ? 1u : 0u;
        if (at_p_hi == 0u && at_p_lo == 0u) {
            float k_i = (guidance->engine_out != 0u || underspeed != 0u) ? 0.42f : 0.28f;
            lanes->a_pitch_int_deg = lanes_clampf(lanes->a_pitch_int_deg + k_i * bdot_err * FCC_RAD_TO_DEG * dt, min_pitch, max_pitch);
        }
    } else {
        float pitch_raw = lanes->a_pitch_int_deg + 0.85f * bdot_err * FCC_RAD_TO_DEG;
        uint8_t at_p_hi;
        uint8_t at_p_lo;
        if (stall_warn != 0u && pitch_raw > 1.0f) { pitch_raw = 1.0f; }
        pitch_cmd_deg = lanes_clampf(pitch_raw, min_pitch, max_pitch);
        at_p_hi = (pitch_cmd_deg >= max_pitch - 0.05f && bdot_err > 0.0f) ? 1u : 0u;
        at_p_lo = (pitch_cmd_deg <= min_pitch + 0.05f && bdot_err < 0.0f) ? 1u : 0u;
        if (at_p_hi == 0u && at_p_lo == 0u) {
            float k_i = (guidance->engine_out != 0u || underspeed != 0u) ? 0.72f : 0.42f;
            lanes->a_pitch_int_deg = lanes_clampf(lanes->a_pitch_int_deg + k_i * bdot_err * FCC_RAD_TO_DEG * dt, min_pitch, max_pitch);
        }
    }

    pitch_err_deg = pitch_cmd_deg - sensors->pitch_deg;
    if (pp != 0u) {
        if (guidance->engine_out != 0u) {
            lanes->a_ele_int = 0.0f;
        } else if (fabsf(lanes->a_ele_trim) >= 0.48f && fabsf(pitch_err_deg) < 12.0f) {
            lanes->a_ele_int = lanes_clampf(lanes->a_ele_int + 0.020f * pitch_err_deg * dt, -0.45f, 0.45f);
        }
        ele_cmd = 0.022f * pitch_err_deg - 0.010f * sensors->pitch_rate_dps + 0.020f * ias_dot_mps2 + lanes->a_ele_int;
        ele_cmd = lanes_clampf(ele_cmd, -0.55f, 0.55f);
        lanes->a_ele_trim = lanes_clampf(lanes->a_ele_trim + 0.30f * ele_cmd * dt, -0.55f, 0.55f);
    } else {
        if (guidance->engine_out != 0u) {
            lanes->a_ele_int = 0.0f;
        } else if (fabsf(lanes->a_ele_trim) >= 0.48f && fabsf(pitch_err_deg) < 12.0f) {
            lanes->a_ele_int = lanes_clampf(lanes->a_ele_int + 0.028f * pitch_err_deg * dt, -0.48f, 0.48f);
        }
        ele_cmd = 0.056f * pitch_err_deg - 0.017f * sensors->pitch_rate_dps + lanes->a_ele_int;
        ele_cmd = lanes_clampf(ele_cmd, -0.80f, 0.80f);
        lanes->a_ele_trim = lanes_clampf(lanes->a_ele_trim + 0.22f * ele_cmd * dt, -0.55f, 0.55f);
    }

    /* Lateral L1 + inner roll & coordinated yaw */
    max_bank_deg = lanes_finite_clamped(guidance->max_bank_deg, 5.0f, 45.0f, 25.0f);
    bank_cmd_deg = lanes_compute_bank_cmd_deg(sensors, guidance);

    if (pp != 0u && wow == 0u) {
        float eff_max = (max_bank_deg < 15.0f) ? max_bank_deg : 15.0f;
        float phi_cmd = lanes_clampf(bank_cmd_deg, -eff_max, eff_max);
        float gs_mps = sensors->gps_gs_kt * FCC_KT_TO_MPS;
        float v_mps = v_meas_mps;
        float omega_meas_dps;
        float omega_err;
        if (gs_mps > v_mps) { v_mps = gs_mps; }
        if (v_mps < 24.0f) { v_mps = 24.0f; }
        omega_cmd_dps = lanes_clampf((FCC_G_MPS2 * tanf(phi_cmd * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG, -3.2f, 3.2f);
        omega_meas_dps = (FCC_G_MPS2 * tanf(lanes_clampf(sensors->roll_deg, -60.0f, 60.0f) * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG;
        omega_err = omega_cmd_dps - omega_meas_dps;
        if (fabsf(omega_err) < 3.5f) {
            lanes->a_roll_int = lanes_clampf(lanes->a_roll_int + 0.010f * omega_err * dt, -0.12f, 0.12f);
        }
        ail_cmd = lanes_clampf(0.022f * omega_err + lanes->a_roll_int, -0.22f, 0.22f);
    } else {
        float phi_cmd = lanes_clampf(bank_cmd_deg, -max_bank_deg, max_bank_deg);
        float roll_err = phi_cmd - sensors->roll_deg;
        if (fabsf(roll_err) < 12.0f) {
            lanes->a_roll_int = lanes_clampf(lanes->a_roll_int + 0.004f * roll_err * dt, -0.18f, 0.18f);
        }
        ail_cmd = lanes_clampf(0.036f * roll_err - 0.011f * sensors->roll_rate_dps + lanes->a_roll_int, -0.80f, 0.80f);
    }

    if (guidance->has_rudder_override != 0u) {
        rud_cmd = lanes_clampf(lanes_finite_clamped(guidance->direct_rudder_override, -1.0f, 1.0f, 0.0f), -1.0f, 1.0f);
    } else if (pp != 0u && wow == 0u) {
        float yd_term = 0.055f * (omega_cmd_dps - sensors->yaw_rate_dps);
        lanes->a_yaw_int = lanes_clampf(lanes->a_yaw_int + 0.12f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.25f * sensors->slip_ball_norm + lanes->a_yaw_int + yd_term + 0.18f * ail_cmd, -0.65f, 0.65f);
    } else {
        lanes->a_yaw_int = lanes_clampf(lanes->a_yaw_int + 0.25f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.55f * sensors->slip_ball_norm + lanes->a_yaw_int + 0.12f * ail_cmd, -0.75f, 0.75f);
    }

    out->aileron = ail_cmd;
    out->elevator = ele_cmd;
    out->rudder = rud_cmd;
    out->elevator_trim = lanes->a_ele_trim;
    out->throttle = thr_cmd;
    out->pitch_cmd_deg = pitch_cmd_deg;
    out->roll_cmd_deg = bank_cmd_deg;
    out->vs_cmd_fpm = vs_cmd_fpm;
    out->effective_target_ias_kt = v_cmd_kt;
    out->underspeed_active = underspeed;
    out->valid = 1u;
}

/* LANE B: Decoupled State-Feedback PI/PD (alt/VS -> pitch, IAS -> throttle, track/hdg -> roll) */
static void step_lane_b(
    FccLanesState_t *lanes,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float dt,
    float ias_dot_mps2,
    FccControlSurfaceTarget_t *out
) {
    float min_pitch = lanes_finite_clamped(guidance->min_pitch_deg, -20.0f, 10.0f, -8.0f);
    float max_pitch = lanes_finite_clamped(guidance->max_pitch_deg, 0.0f, 25.0f, 12.5f);
    float min_thr = lanes_finite_clamped(guidance->min_throttle, 0.0f, 1.0f, 0.0f);
    float max_thr = lanes_finite_clamped(guidance->max_throttle, 0.0f, 1.0f, 1.0f);
    float v_min_kt = 55.0f;
    float v_cmd_kt = lanes_effective_target_ias_kt(sensors, guidance, &v_min_kt);
    float ias_mps = sensors->ias_kt * FCC_KT_TO_MPS;
    float v_meas_mps = (ias_mps > 18.0f) ? ias_mps : 18.0f;
    float vs_cmd_fpm = lanes_compute_vs_cmd_fpm(sensors, guidance);
    float vs_cmd_mps = (vs_cmd_fpm / 60.0f) * FCC_M_PER_FT;
    float vs_meas_mps = (sensors->vsi_fpm / 60.0f) * FCC_M_PER_FT;
    float gamma_cmd = vs_cmd_mps / v_meas_mps;
    float gamma_meas = vs_meas_mps / v_meas_mps;
    float gamma_err = gamma_cmd - gamma_meas;
    float ske_meas = ias_dot_mps2 / FCC_G_MPS2;
    float vdot_lim = (guidance->engine_out != 0u) ? 1.6f : 2.0f;
    float v_gain = (guidance->engine_out != 0u || guidance->has_target_alt == 0u) ? 0.30f : 0.42f;
    float ff_thr;
    uint8_t stall_warn = ((sensors->discrete_flags & ADAHRS_DISC_STALL_HORN) != 0u) ? 1u : 0u;
    uint8_t wow = ((sensors->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 1u : 0u;
    uint8_t pp = (guidance->partial_panel != 0u || sensors->partial_panel != 0u) ? 1u : 0u;
    uint8_t underspeed = (stall_warn != 0u || sensors->ias_kt < v_min_kt + 1.5f || guidance->engine_out != 0u) ? 1u : 0u;
    float thr_cmd;
    float pitch_cmd_deg;
    float ele_cmd;
    float bank_cmd_deg;
    float max_bank_deg;
    float ail_cmd;
    float rud_cmd;
    float omega_cmd_dps = 0.0f;

    if (max_pitch < min_pitch) { max_pitch = min_pitch; }
    if (max_thr < min_thr) { max_thr = min_thr; }

    ff_thr = lanes_throttle_ff(sensors, v_cmd_kt, gamma_cmd);

    if (lanes->b_initialized == 0u) {
        float thr0 = lanes_clampf(ff_thr, min_thr, max_thr);
        if (isfinite(guidance->direct_throttle) && guidance->direct_throttle > 0.05f) {
            float d_thr0 = lanes_clampf(guidance->direct_throttle, min_thr, max_thr);
            thr0 = lanes_clampf(0.5f * (thr0 + d_thr0), min_thr, max_thr);
        }
        lanes->b_alt_int = lanes_clampf(sensors->pitch_deg, min_pitch, max_pitch);
        lanes->b_ias_int = thr0;
        lanes->b_ele_int = 0.0f;
        lanes->b_roll_int = 0.0f;
        lanes->b_yaw_int = 0.0f;
        lanes->b_trim = lanes_finite_clamped(guidance->direct_elevator_trim, -0.55f, 0.55f, 0.0f);
        lanes->b_initialized = 1u;
    }

    /* Decoupled IAS/gamma -> throttle PI with matched ff_thr base & filtered ske_meas */
    if (guidance->engine_out != 0u) {
        thr_cmd = 0.0f;
    } else if (underspeed != 0u) {
        thr_cmd = max_thr;
    } else {
        float ias_err = v_cmd_kt - sensors->ias_kt;
        float vdot_cmd = lanes_clampf(v_gain * (ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err = (vdot_cmd / FCC_G_MPS2) - ske_meas;
        float edot_k = (guidance->has_target_alt != 0u && pp == 0u) ? 2.15f : 1.85f;
        float v_gust = (guidance->has_target_alt != 0u && pp == 0u) ? 0.025f * ias_err : 0.0f;
        float raw_thr = lanes->b_ias_int + edot_k * (gamma_err + ske_err) + 0.35f * (ff_thr - lanes->b_ias_int) + v_gust;
        float int_err = gamma_err + ske_err;
        thr_cmd = lanes_clampf(raw_thr, min_thr, max_thr);
        if (!((thr_cmd >= max_thr - 1e-3f && int_err > 0.0f) || (thr_cmd <= min_thr + 1e-3f && int_err < 0.0f))) {
            lanes->b_ias_int = lanes_clampf(lanes->b_ias_int + 0.55f * int_err * dt, min_thr, max_thr);
        }
    }

    /* Decoupled VS/altitude or speed-priority -> pitch PI -> PD elevator */
    if (guidance->engine_out != 0u || underspeed != 0u || guidance->speed_priority != 0u) {
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float k_p = (pp != 0u) ? 0.90f : 1.70f;
        float p_raw = lanes->b_alt_int - k_p * ske_err_deg;
        pitch_cmd_deg = lanes_clampf(p_raw, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && -ske_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && -ske_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.84f : 1.44f;
            lanes->b_alt_int = lanes_clampf(lanes->b_alt_int - k_i * ske_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 1u;
    } else if (guidance->vert_mode == (uint8_t)GFC_VERT_PIT) {
        pitch_cmd_deg = lanes_clampf(lanes_finite_clamped(guidance->target_pitch_deg, -20.0f, 25.0f, 2.0f), min_pitch, max_pitch);
        out->w_h_zero = 0u;
    } else if (thr_cmd >= max_thr - 0.02f && sensors->ias_kt < v_cmd_kt - 1.5f) {
        /* Throttle saturated at max during climb: pitch for airspeed like TECS w_v=1.85 */
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float b_err_deg = 0.15f * (gamma_err * FCC_RAD_TO_DEG) - 1.85f * ske_err_deg;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        float p_raw = lanes->b_alt_int + k_p * b_err_deg;
        pitch_cmd_deg = lanes_clampf(p_raw, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.28f : 0.42f;
            lanes->b_alt_int = lanes_clampf(lanes->b_alt_int + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    } else if (thr_cmd <= min_thr + 0.02f && sensors->ias_kt > v_cmd_kt + 2.5f) {
        /* Throttle saturated at idle during steep descent: pitch up to prevent overspeed */
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float b_err_deg = 0.25f * (gamma_err * FCC_RAD_TO_DEG) - 1.75f * ske_err_deg;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        float p_raw = lanes->b_alt_int + k_p * b_err_deg;
        pitch_cmd_deg = lanes_clampf(p_raw, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.28f : 0.42f;
            lanes->b_alt_int = lanes_clampf(lanes->b_alt_int + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    } else {
        float vs_err = vs_cmd_fpm - sensors->vsi_fpm;
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float w_v_b = (guidance->has_target_alt != 0u && pp == 0u) ? 1.25f : 1.0f;
        float k_vs = (pp != 0u) ? 0.0034f : 0.0065f;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        float p_raw = lanes->b_alt_int + k_vs * vs_err - k_p * w_v_b * ske_err_deg;
        pitch_cmd_deg = lanes_clampf(p_raw, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && vs_err > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && vs_err < 0.0f))) {
            float k_i = (pp != 0u) ? 0.0018f : 0.0032f;
            lanes->b_alt_int = lanes_clampf(lanes->b_alt_int + k_i * vs_err * dt - (pp != 0u ? 0.28f : 0.42f) * w_v_b * ske_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    }

    if (stall_warn != 0u) {
        float stall_cap = (pp != 0u) ? 0.0f : 1.0f;
        if (pitch_cmd_deg > stall_cap) {
            pitch_cmd_deg = stall_cap;
        }
    }

    {
        float pitch_err_deg = pitch_cmd_deg - sensors->pitch_deg;
        if (pp != 0u) {
            if (guidance->engine_out != 0u) {
                lanes->b_ele_int = 0.0f;
            } else if (fabsf(lanes->b_trim) >= 0.48f && fabsf(pitch_err_deg) < 12.0f) {
                lanes->b_ele_int = lanes_clampf(lanes->b_ele_int + 0.020f * pitch_err_deg * dt, -0.45f, 0.45f);
            }
            ele_cmd = lanes_clampf(0.022f * pitch_err_deg - 0.010f * sensors->pitch_rate_dps + 0.020f * ias_dot_mps2 + lanes->b_ele_int, -0.55f, 0.55f);
            lanes->b_trim = lanes_clampf(lanes->b_trim + 0.30f * ele_cmd * dt, -0.55f, 0.55f);
        } else {
            if (guidance->engine_out != 0u) {
                lanes->b_ele_int = 0.0f;
            } else if (fabsf(lanes->b_trim) >= 0.48f && fabsf(pitch_err_deg) < 12.0f) {
                lanes->b_ele_int = lanes_clampf(lanes->b_ele_int + 0.028f * pitch_err_deg * dt, -0.48f, 0.48f);
            }
            ele_cmd = lanes_clampf(0.054f * pitch_err_deg - 0.016f * sensors->pitch_rate_dps + lanes->b_ele_int, -0.80f, 0.80f);
            lanes->b_trim = lanes_clampf(lanes->b_trim + 0.22f * ele_cmd * dt, -0.55f, 0.55f);
        }
    }

    /* Lateral state-feedback roll PD + coordinated rudder */
    max_bank_deg = lanes_finite_clamped(guidance->max_bank_deg, 5.0f, 45.0f, 25.0f);
    bank_cmd_deg = lanes_compute_bank_cmd_deg(sensors, guidance);

    if (pp != 0u && wow == 0u) {
        float eff_max = (max_bank_deg < 15.0f) ? max_bank_deg : 15.0f;
        float phi_cmd = lanes_clampf(bank_cmd_deg, -eff_max, eff_max);
        float gs_mps = sensors->gps_gs_kt * FCC_KT_TO_MPS;
        float v_mps = v_meas_mps;
        float omega_meas_dps;
        float omega_err;
        if (gs_mps > v_mps) { v_mps = gs_mps; }
        if (v_mps < 24.0f) { v_mps = 24.0f; }
        omega_cmd_dps = lanes_clampf((FCC_G_MPS2 * tanf(phi_cmd * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG, -3.2f, 3.2f);
        omega_meas_dps = (FCC_G_MPS2 * tanf(lanes_clampf(sensors->roll_deg, -60.0f, 60.0f) * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG;
        omega_err = omega_cmd_dps - omega_meas_dps;
        if (fabsf(omega_err) < 3.5f) {
            lanes->b_roll_int = lanes_clampf(lanes->b_roll_int + 0.010f * omega_err * dt, -0.12f, 0.12f);
        }
        ail_cmd = lanes_clampf(0.022f * omega_err + lanes->b_roll_int, -0.22f, 0.22f);
    } else {
        float phi_cmd = lanes_clampf(bank_cmd_deg, -max_bank_deg, max_bank_deg);
        float roll_err = phi_cmd - sensors->roll_deg;
        if (fabsf(roll_err) < 12.0f) {
            lanes->b_roll_int = lanes_clampf(lanes->b_roll_int + 0.004f * roll_err * dt, -0.18f, 0.18f);
        }
        ail_cmd = lanes_clampf(0.035f * roll_err - 0.011f * sensors->roll_rate_dps + lanes->b_roll_int, -0.80f, 0.80f);
    }

    if (guidance->has_rudder_override != 0u) {
        rud_cmd = lanes_clampf(lanes_finite_clamped(guidance->direct_rudder_override, -1.0f, 1.0f, 0.0f), -1.0f, 1.0f);
    } else if (pp != 0u && wow == 0u) {
        float yd_term = 0.055f * (omega_cmd_dps - sensors->yaw_rate_dps);
        lanes->b_yaw_int = lanes_clampf(lanes->b_yaw_int + 0.12f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.25f * sensors->slip_ball_norm + lanes->b_yaw_int + yd_term + 0.18f * ail_cmd, -0.65f, 0.65f);
    } else {
        lanes->b_yaw_int = lanes_clampf(lanes->b_yaw_int + 0.25f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.54f * sensors->slip_ball_norm + lanes->b_yaw_int + 0.12f * ail_cmd, -0.75f, 0.75f);
    }

    out->aileron = ail_cmd;
    out->elevator = ele_cmd;
    out->rudder = rud_cmd;
    out->elevator_trim = lanes->b_trim;
    out->throttle = thr_cmd;
    out->pitch_cmd_deg = pitch_cmd_deg;
    out->roll_cmd_deg = bank_cmd_deg;
    out->vs_cmd_fpm = vs_cmd_fpm;
    out->effective_target_ias_kt = v_cmd_kt;
    out->underspeed_active = underspeed;
    out->valid = 1u;
}

/* LANE C: Inner-Outer Attitude/Rate Cascade (flight-path -> q_cmd -> ele, bank -> p_cmd -> ail) */
static void step_lane_c(
    FccLanesState_t *lanes,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    float dt,
    float ias_dot_mps2,
    FccControlSurfaceTarget_t *out
) {
    float min_pitch = lanes_finite_clamped(guidance->min_pitch_deg, -20.0f, 10.0f, -8.0f);
    float max_pitch = lanes_finite_clamped(guidance->max_pitch_deg, 0.0f, 25.0f, 12.5f);
    float min_thr = lanes_finite_clamped(guidance->min_throttle, 0.0f, 1.0f, 0.0f);
    float max_thr = lanes_finite_clamped(guidance->max_throttle, 0.0f, 1.0f, 1.0f);
    float v_min_kt = 55.0f;
    float v_cmd_kt = lanes_effective_target_ias_kt(sensors, guidance, &v_min_kt);
    float ias_mps = sensors->ias_kt * FCC_KT_TO_MPS;
    float v_meas_mps = (ias_mps > 18.0f) ? ias_mps : 18.0f;
    float vs_cmd_fpm = lanes_compute_vs_cmd_fpm(sensors, guidance);
    float vs_cmd_mps = (vs_cmd_fpm / 60.0f) * FCC_M_PER_FT;
    float vs_meas_mps = (sensors->vsi_fpm / 60.0f) * FCC_M_PER_FT;
    float gamma_cmd = vs_cmd_mps / v_meas_mps;
    float gamma_meas = vs_meas_mps / v_meas_mps;
    float gamma_cmd_deg = gamma_cmd * FCC_RAD_TO_DEG;
    float gamma_meas_deg = gamma_meas * FCC_RAD_TO_DEG;
    float ske_meas = ias_dot_mps2 / FCC_G_MPS2;
    float vdot_lim = (guidance->engine_out != 0u) ? 1.6f : 2.0f;
    float v_gain = (guidance->engine_out != 0u || guidance->has_target_alt == 0u) ? 0.30f : 0.42f;
    float ff_thr;
    uint8_t stall_warn = ((sensors->discrete_flags & ADAHRS_DISC_STALL_HORN) != 0u) ? 1u : 0u;
    uint8_t wow = ((sensors->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 1u : 0u;
    uint8_t pp = (guidance->partial_panel != 0u || sensors->partial_panel != 0u) ? 1u : 0u;
    uint8_t underspeed = (stall_warn != 0u || sensors->ias_kt < v_min_kt + 1.5f || guidance->engine_out != 0u) ? 1u : 0u;
    float thr_cmd;
    float pitch_cmd_deg;
    float q_cmd_dps;
    float q_err;
    float ele_cmd;
    float bank_cmd_deg;
    float max_bank_deg;
    float ail_cmd;
    float rud_cmd;
    float omega_cmd_dps = 0.0f;

    if (max_pitch < min_pitch) { max_pitch = min_pitch; }
    if (max_thr < min_thr) { max_thr = min_thr; }

    ff_thr = lanes_throttle_ff(sensors, v_cmd_kt, gamma_cmd);

    if (lanes->c_initialized == 0u) {
        float thr0 = lanes_clampf(ff_thr, min_thr, max_thr);
        if (isfinite(guidance->direct_throttle) && guidance->direct_throttle > 0.05f) {
            float d_thr0 = lanes_clampf(guidance->direct_throttle, min_thr, max_thr);
            thr0 = lanes_clampf(0.5f * (thr0 + d_thr0), min_thr, max_thr);
        }
        lanes->c_pitch_int_deg = lanes_clampf(sensors->pitch_deg, min_pitch, max_pitch);
        lanes->c_q_int = 0.0f;
        lanes->c_p_int = 0.0f;
        lanes->c_thr_int = thr0;
        lanes->c_yaw_int = 0.0f;
        lanes->c_trim = lanes_finite_clamped(guidance->direct_elevator_trim, -0.55f, 0.55f, 0.0f);
        lanes->c_initialized = 1u;
    }

    /* Outer energy -> throttle cascade with matched ff_thr base & filtered ske_meas */
    if (guidance->engine_out != 0u) {
        thr_cmd = 0.0f;
    } else if (underspeed != 0u) {
        thr_cmd = max_thr;
    } else {
        float ias_err = v_cmd_kt - sensors->ias_kt;
        float vdot_cmd = lanes_clampf(v_gain * (ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err = (vdot_cmd / FCC_G_MPS2) - ske_meas;
        float gamma_err_deg = gamma_cmd_deg - gamma_meas_deg;
        float edot_k = (guidance->has_target_alt != 0u && pp == 0u) ? 2.15f : 1.85f;
        float v_gust = (guidance->has_target_alt != 0u && pp == 0u) ? 0.025f * ias_err : 0.0f;
        float raw_thr = lanes->c_thr_int + (edot_k * FCC_DEG_TO_RAD) * gamma_err_deg + edot_k * ske_err + 0.35f * (ff_thr - lanes->c_thr_int) + v_gust;
        float int_err = (gamma_cmd - gamma_meas) + ske_err;
        thr_cmd = lanes_clampf(raw_thr, min_thr, max_thr);
        if (!((thr_cmd >= max_thr - 1e-3f && int_err > 0.0f) || (thr_cmd <= min_thr + 1e-3f && int_err < 0.0f))) {
            lanes->c_thr_int = lanes_clampf(lanes->c_thr_int + 0.55f * int_err * dt, min_thr, max_thr);
        }
    }

    /* Outer flight-path / airspeed -> pitch -> q_cmd -> elevator cascade */
    if (guidance->engine_out != 0u || underspeed != 0u || guidance->speed_priority != 0u) {
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float k_p = (pp != 0u) ? 0.90f : 1.70f;
        float b_err_deg = -2.0f * ske_err_deg;
        pitch_cmd_deg = lanes_clampf(lanes->c_pitch_int_deg + 0.5f * k_p * b_err_deg, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.42f : 0.72f;
            lanes->c_pitch_int_deg = lanes_clampf(lanes->c_pitch_int_deg + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 1u;
    } else if (guidance->vert_mode == (uint8_t)GFC_VERT_PIT) {
        pitch_cmd_deg = lanes_clampf(lanes_finite_clamped(guidance->target_pitch_deg, -20.0f, 25.0f, 2.0f), min_pitch, max_pitch);
        out->w_h_zero = 0u;
    } else if (thr_cmd >= max_thr - 0.02f && sensors->ias_kt < v_cmd_kt - 1.5f) {
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float b_err_deg = 0.15f * (gamma_cmd_deg - gamma_meas_deg) - 1.85f * ske_err_deg;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        pitch_cmd_deg = lanes_clampf(lanes->c_pitch_int_deg + k_p * b_err_deg, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.28f : 0.42f;
            lanes->c_pitch_int_deg = lanes_clampf(lanes->c_pitch_int_deg + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    } else if (thr_cmd <= min_thr + 0.02f && sensors->ias_kt > v_cmd_kt + 2.5f) {
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float b_err_deg = 0.25f * (gamma_cmd_deg - gamma_meas_deg) - 1.75f * ske_err_deg;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        pitch_cmd_deg = lanes_clampf(lanes->c_pitch_int_deg + k_p * b_err_deg, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.28f : 0.42f;
            lanes->c_pitch_int_deg = lanes_clampf(lanes->c_pitch_int_deg + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    } else {
        float ias_err = sensors->ias_kt - v_cmd_kt;
        float vdot_cmd = lanes_clampf(v_gain * (-ias_err * FCC_KT_TO_MPS), -vdot_lim, vdot_lim);
        float ske_err_deg = ((vdot_cmd / FCC_G_MPS2) - ske_meas) * FCC_RAD_TO_DEG;
        float w_v_c = (guidance->has_target_alt != 0u && pp == 0u) ? 1.25f : 1.0f;
        float b_err_deg = (gamma_cmd_deg - gamma_meas_deg) - w_v_c * ske_err_deg;
        float k_p = (pp != 0u) ? 0.45f : 0.85f;
        pitch_cmd_deg = lanes_clampf(lanes->c_pitch_int_deg + k_p * b_err_deg, min_pitch, max_pitch);
        if (!((pitch_cmd_deg >= max_pitch - 0.05f && b_err_deg > 0.0f) || (pitch_cmd_deg <= min_pitch + 0.05f && b_err_deg < 0.0f))) {
            float k_i = (pp != 0u) ? 0.28f : 0.42f;
            lanes->c_pitch_int_deg = lanes_clampf(lanes->c_pitch_int_deg + k_i * b_err_deg * dt, min_pitch, max_pitch);
        }
        out->w_h_zero = 0u;
    }

    if (stall_warn != 0u) {
        float stall_cap = (pp != 0u) ? 0.0f : 1.0f;
        if (pitch_cmd_deg > stall_cap) {
            pitch_cmd_deg = stall_cap;
        }
    }

    if (pp != 0u) {
        q_cmd_dps = lanes_clampf(2.2f * (pitch_cmd_deg - sensors->pitch_deg), -35.0f, 35.0f);
        q_err = q_cmd_dps - sensors->pitch_rate_dps;
        ele_cmd = lanes_clampf(0.010f * q_err + lanes->c_q_int, -0.55f, 0.55f);
        lanes->c_trim = lanes_clampf(lanes->c_trim + 0.30f * ele_cmd * dt, -0.55f, 0.55f);
    } else {
        q_cmd_dps = lanes_clampf(3.1f * (pitch_cmd_deg - sensors->pitch_deg), -50.0f, 50.0f);
        q_err = q_cmd_dps - sensors->pitch_rate_dps;
        lanes->c_q_int = lanes_clampf(lanes->c_q_int + 0.010f * q_err * dt, -0.48f, 0.48f);
        ele_cmd = lanes_clampf(0.018f * q_err + lanes->c_q_int, -0.80f, 0.80f);
        lanes->c_trim = lanes_clampf(lanes->c_trim + 0.22f * ele_cmd * dt, -0.55f, 0.55f);
    }

    /* Outer bank -> p_cmd -> aileron cascade */
    max_bank_deg = lanes_finite_clamped(guidance->max_bank_deg, 5.0f, 45.0f, 25.0f);
    bank_cmd_deg = lanes_compute_bank_cmd_deg(sensors, guidance);

    if (pp != 0u && wow == 0u) {
        float eff_max = (max_bank_deg < 15.0f) ? max_bank_deg : 15.0f;
        float phi_cmd = lanes_clampf(bank_cmd_deg, -eff_max, eff_max);
        float gs_mps = sensors->gps_gs_kt * FCC_KT_TO_MPS;
        float v_mps = v_meas_mps;
        float omega_meas_dps;
        float omega_err;
        if (gs_mps > v_mps) { v_mps = gs_mps; }
        if (v_mps < 24.0f) { v_mps = 24.0f; }
        omega_cmd_dps = lanes_clampf((FCC_G_MPS2 * tanf(phi_cmd * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG, -3.2f, 3.2f);
        omega_meas_dps = (FCC_G_MPS2 * tanf(lanes_clampf(sensors->roll_deg, -60.0f, 60.0f) * FCC_DEG_TO_RAD) / v_mps) * FCC_RAD_TO_DEG;
        omega_err = omega_cmd_dps - omega_meas_dps;
        if (fabsf(omega_err) < 3.5f) {
            lanes->c_p_int = lanes_clampf(lanes->c_p_int + 0.010f * omega_err * dt, -0.12f, 0.12f);
        }
        ail_cmd = lanes_clampf(0.022f * omega_err + lanes->c_p_int, -0.22f, 0.22f);
    } else {
        float phi_cmd = lanes_clampf(bank_cmd_deg, -max_bank_deg, max_bank_deg);
        float roll_err = phi_cmd - sensors->roll_deg;
        float p_cmd_dps = lanes_clampf(3.0f * roll_err, -80.0f, 80.0f);
        float p_err = p_cmd_dps - sensors->roll_rate_dps;
        if (fabsf(roll_err) < 12.0f) {
            lanes->c_p_int = lanes_clampf(lanes->c_p_int + 0.004f * roll_err * dt, -0.18f, 0.18f);
        }
        ail_cmd = lanes_clampf(0.0118f * p_err + lanes->c_p_int, -0.80f, 0.80f);
    }

    if (guidance->has_rudder_override != 0u) {
        rud_cmd = lanes_clampf(lanes_finite_clamped(guidance->direct_rudder_override, -1.0f, 1.0f, 0.0f), -1.0f, 1.0f);
    } else if (pp != 0u && wow == 0u) {
        float yd_term = 0.055f * (omega_cmd_dps - sensors->yaw_rate_dps);
        lanes->c_yaw_int = lanes_clampf(lanes->c_yaw_int + 0.12f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.25f * sensors->slip_ball_norm + lanes->c_yaw_int + yd_term + 0.18f * ail_cmd, -0.65f, 0.65f);
    } else {
        lanes->c_yaw_int = lanes_clampf(lanes->c_yaw_int + 0.25f * sensors->slip_ball_norm * dt, -0.22f, 0.22f);
        rud_cmd = lanes_clampf(0.53f * sensors->slip_ball_norm + lanes->c_yaw_int + 0.12f * ail_cmd, -0.75f, 0.75f);
    }

    out->aileron = ail_cmd;
    out->elevator = ele_cmd;
    out->rudder = rud_cmd;
    out->elevator_trim = lanes->c_trim;
    out->throttle = thr_cmd;
    out->pitch_cmd_deg = pitch_cmd_deg;
    out->roll_cmd_deg = bank_cmd_deg;
    out->vs_cmd_fpm = vs_cmd_fpm;
    out->effective_target_ias_kt = v_cmd_kt;
    out->underspeed_active = underspeed;
    out->valid = 1u;
}

/* Pre-fault cross-lane integrator equalization prevents slow trim random-walk divergence */
static void equalize_healthy_integrators(
    FccLanesState_t *lanes,
    const FccGuidanceCmd_t *guidance,
    const FccControlSurfaceTarget_t pre_fault_lanes[MAX_FCC_LANES],
    float dt
) {
    float alpha = lanes_clampf(10.0f * dt, 0.05f, 0.35f);
    float min_thr = lanes_finite_clamped(guidance->min_throttle, 0.0f, 1.0f, 0.0f);
    float max_thr = lanes_finite_clamped(guidance->max_throttle, 0.0f, 1.0f, 1.0f);
    float min_pitch = lanes_finite_clamped(guidance->min_pitch_deg, -20.0f, 10.0f, -8.0f);
    float max_pitch = lanes_finite_clamped(guidance->max_pitch_deg, 0.0f, 25.0f, 12.5f);
    float med_thr_int;
    float med_trim;
    float med_roll;
    float med_yaw;
    float med_ele;
    float med_pit;
    float a_pit_target;
    float b_pit_target;
    float c_pit_target;
    float a_ele_target;
    float b_ele_target;
    float c_q_target;

    if (max_thr < min_thr) { max_thr = min_thr; }
    if (max_pitch < min_pitch) { max_pitch = min_pitch; }

    med_thr_int = lanes_median3f(lanes->a_thr_int, lanes->b_ias_int, lanes->c_thr_int);
    lanes->a_thr_int = lanes_clampf(lanes->a_thr_int + alpha * (med_thr_int - lanes->a_thr_int), min_thr, max_thr);
    lanes->b_ias_int = lanes_clampf(lanes->b_ias_int + alpha * (med_thr_int - lanes->b_ias_int), min_thr, max_thr);
    lanes->c_thr_int = lanes_clampf(lanes->c_thr_int + alpha * (med_thr_int - lanes->c_thr_int), min_thr, max_thr);

    med_trim = lanes_median3f(lanes->a_ele_trim, lanes->b_trim, lanes->c_trim);
    lanes->a_ele_trim = lanes_clampf(lanes->a_ele_trim + alpha * (med_trim - lanes->a_ele_trim), -0.55f, 0.55f);
    lanes->b_trim = lanes_clampf(lanes->b_trim + alpha * (med_trim - lanes->b_trim), -0.55f, 0.55f);
    lanes->c_trim = lanes_clampf(lanes->c_trim + alpha * (med_trim - lanes->c_trim), -0.55f, 0.55f);

    med_roll = lanes_median3f(lanes->a_roll_int, lanes->b_roll_int, lanes->c_p_int);
    lanes->a_roll_int = lanes_clampf(lanes->a_roll_int + alpha * (med_roll - lanes->a_roll_int), -0.18f, 0.18f);
    lanes->b_roll_int = lanes_clampf(lanes->b_roll_int + alpha * (med_roll - lanes->b_roll_int), -0.18f, 0.18f);
    lanes->c_p_int = lanes_clampf(lanes->c_p_int + alpha * (med_roll - lanes->c_p_int), -0.18f, 0.18f);

    med_yaw = lanes_median3f(lanes->a_yaw_int, lanes->b_yaw_int, lanes->c_yaw_int);
    lanes->a_yaw_int = lanes_clampf(lanes->a_yaw_int + alpha * (med_yaw - lanes->a_yaw_int), -0.22f, 0.22f);
    lanes->b_yaw_int = lanes_clampf(lanes->b_yaw_int + alpha * (med_yaw - lanes->b_yaw_int), -0.22f, 0.22f);
    lanes->c_yaw_int = lanes_clampf(lanes->c_yaw_int + alpha * (med_yaw - lanes->c_yaw_int), -0.22f, 0.22f);

    med_pit = lanes_median3f(pre_fault_lanes[0].pitch_cmd_deg, pre_fault_lanes[1].pitch_cmd_deg, pre_fault_lanes[2].pitch_cmd_deg);
    a_pit_target = lanes_clampf(med_pit - (pre_fault_lanes[0].pitch_cmd_deg - lanes->a_pitch_int_deg), min_pitch, max_pitch);
    b_pit_target = lanes_clampf(med_pit - (pre_fault_lanes[1].pitch_cmd_deg - lanes->b_alt_int), min_pitch, max_pitch);
    c_pit_target = lanes_clampf(med_pit - (pre_fault_lanes[2].pitch_cmd_deg - lanes->c_pitch_int_deg), min_pitch, max_pitch);
    lanes->a_pitch_int_deg = lanes_clampf(lanes->a_pitch_int_deg + alpha * (a_pit_target - lanes->a_pitch_int_deg), min_pitch, max_pitch);
    lanes->b_alt_int = lanes_clampf(lanes->b_alt_int + alpha * (b_pit_target - lanes->b_alt_int), min_pitch, max_pitch);
    lanes->c_pitch_int_deg = lanes_clampf(lanes->c_pitch_int_deg + alpha * (c_pit_target - lanes->c_pitch_int_deg), min_pitch, max_pitch);

    med_ele = lanes_median3f(pre_fault_lanes[0].elevator, pre_fault_lanes[1].elevator, pre_fault_lanes[2].elevator);
    a_ele_target = lanes_clampf(med_ele - (pre_fault_lanes[0].elevator - lanes->a_ele_int), -0.48f, 0.48f);
    b_ele_target = lanes_clampf(med_ele - (pre_fault_lanes[1].elevator - lanes->b_ele_int), -0.48f, 0.48f);
    c_q_target = lanes_clampf(med_ele - (pre_fault_lanes[2].elevator - lanes->c_q_int), -0.48f, 0.48f);
    lanes->a_ele_int = lanes_clampf(lanes->a_ele_int + alpha * (a_ele_target - lanes->a_ele_int), -0.48f, 0.48f);
    lanes->b_ele_int = lanes_clampf(lanes->b_ele_int + alpha * (b_ele_target - lanes->b_ele_int), -0.48f, 0.48f);
    lanes->c_q_int = lanes_clampf(lanes->c_q_int + alpha * (c_q_target - lanes->c_q_int), -0.48f, 0.48f);
}

static void apply_lane_fault(
    FccLanesState_t *lanes,
    uint8_t lane_idx,
    const FccFaultInjectionBus_t *faults,
    float dt,
    FccControlSurfaceTarget_t *cmd
) {
    uint8_t mode = (uint8_t)FCC_FAULT_NONE;
    float param = 0.0f;

    if (faults != NULL) {
        mode = faults->lane_fault_mode[lane_idx];
        param = isfinite(faults->lane_fault_param[lane_idx]) ? faults->lane_fault_param[lane_idx] : 0.0f;
    }

    switch (mode) {
    case (uint8_t)FCC_FAULT_NONE:
        lanes->fault_frozen[lane_idx] = 0u;
        lanes->fault_drift_accum[lane_idx] = 0.0f;
        break;

    case (uint8_t)FCC_FAULT_HARDOVER_POS: {
        float mag = (param > 0.0f) ? lanes_clampf(param, 0.1f, 1.0f) : 1.0f;
        cmd->aileron = mag;
        cmd->elevator = mag;
        cmd->rudder = mag;
        break;
    }

    case (uint8_t)FCC_FAULT_HARDOVER_NEG: {
        float mag = (param > 0.0f) ? lanes_clampf(param, 0.1f, 1.0f) : 1.0f;
        cmd->aileron = -mag;
        cmd->elevator = -mag;
        cmd->rudder = -mag;
        break;
    }

    case (uint8_t)FCC_FAULT_FREEZE:
        if (lanes->fault_frozen[lane_idx] == 0u) {
            lanes->fault_freeze_ail[lane_idx] = cmd->aileron;
            lanes->fault_freeze_ele[lane_idx] = cmd->elevator;
            lanes->fault_freeze_rud[lane_idx] = cmd->rudder;
            lanes->fault_freeze_thr[lane_idx] = cmd->throttle;
            lanes->fault_frozen[lane_idx] = 1u;
        }
        cmd->aileron = lanes->fault_freeze_ail[lane_idx];
        cmd->elevator = lanes->fault_freeze_ele[lane_idx];
        cmd->rudder = lanes->fault_freeze_rud[lane_idx];
        cmd->throttle = lanes->fault_freeze_thr[lane_idx];
        break;

    case (uint8_t)FCC_FAULT_NAN_INF:
        cmd->aileron = NAN;
        cmd->elevator = NAN;
        break;

    case (uint8_t)FCC_FAULT_SLOW_DRIFT: {
        float rate = (param != 0.0f) ? lanes_clampf(param, -2.0f, 2.0f) : 0.15f;
        lanes->fault_drift_accum[lane_idx] = lanes_clampf(lanes->fault_drift_accum[lane_idx] + rate * dt, -1.0f, 1.0f);
        cmd->aileron = lanes_clampf(cmd->aileron + lanes->fault_drift_accum[lane_idx], -1.0f, 1.0f);
        cmd->elevator = lanes_clampf(cmd->elevator + lanes->fault_drift_accum[lane_idx], -1.0f, 1.0f);
        break;
    }

    case (uint8_t)FCC_FAULT_POLARITY_INV:
        cmd->aileron = -cmd->aileron;
        cmd->elevator = -cmd->elevator;
        cmd->rudder = -cmd->rudder;
        break;

    default:
        break;
    }
}

void fcc_lanes_step(
    FccLanesState_t *lanes,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const FccFaultInjectionBus_t *faults,
    float dt,
    FccControlSurfaceTarget_t out_lanes[MAX_FCC_LANES]
) {
    float dt_safe;
    uint8_t i;

    if (out_lanes == NULL) {
        return;
    }
    for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
        memset(&out_lanes[i], 0, sizeof(out_lanes[i]));
    }
    if (lanes == NULL || sensors == NULL || guidance == NULL) {
        return;
    }

    dt_safe = lanes_finite_clamped(dt, FCC_DT_MIN_S, FCC_DT_MAX_S, FCC_DT_NOMINAL_S);

    if (guidance->direct_surface_override != 0u ||
        guidance->control_mode_manual != 0u ||
        guidance->ap_engaged == 0u) {
        float d_ail = lanes_finite_clamped(guidance->direct_aileron, -1.0f, 1.0f, 0.0f);
        float d_ele = lanes_finite_clamped(guidance->direct_elevator, -1.0f, 1.0f, 0.0f);
        float d_rud = lanes_finite_clamped(guidance->direct_rudder, -1.0f, 1.0f, 0.0f);
        float d_trm = lanes_finite_clamped(guidance->direct_elevator_trim, -1.0f, 1.0f, 0.0f);
        float d_thr = lanes_finite_clamped(guidance->direct_throttle, 0.0f, 1.0f, 0.0f);
        float v_min_kt = 55.0f;
        float v_cmd_kt = lanes_effective_target_ias_kt(sensors, guidance, &v_min_kt);

        lanes->a_initialized = 0u;
        lanes->b_initialized = 0u;
        lanes->c_initialized = 0u;
        lanes->a_ias_dot_mps2 = 0.0f;

        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            out_lanes[i].aileron = d_ail;
            out_lanes[i].elevator = d_ele;
            out_lanes[i].rudder = d_rud;
            out_lanes[i].elevator_trim = d_trm;
            out_lanes[i].throttle = d_thr;
            out_lanes[i].pitch_cmd_deg = lanes_finite_clamped(sensors->pitch_deg, -45.0f, 45.0f, 0.0f);
            out_lanes[i].roll_cmd_deg = lanes_finite_clamped(sensors->roll_deg, -60.0f, 60.0f, 0.0f);
            out_lanes[i].vs_cmd_fpm = lanes_finite_clamped(sensors->vsi_fpm, -4000.0f, 4000.0f, 0.0f);
            out_lanes[i].effective_target_ias_kt = v_cmd_kt;
            out_lanes[i].underspeed_active = 0u;
            out_lanes[i].w_h_zero = (guidance->engine_out != 0u || guidance->speed_priority != 0u) ? 1u : 0u;
            out_lanes[i].valid = 1u;
        }
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            apply_lane_fault(lanes, i, faults, dt_safe, &out_lanes[i]);
        }
        return;
    }

    {
        float ias_mps = sensors->ias_kt * FCC_KT_TO_MPS;
        float ias_dot_mps2;
        if (lanes->a_initialized == 0u) {
            lanes->a_prev_ias_mps = ias_mps;
            lanes->a_ias_dot_mps2 = 0.0f;
            ias_dot_mps2 = 0.0f;
        } else {
            float raw_ias_dot = lanes_clampf((ias_mps - lanes->a_prev_ias_mps) / dt_safe, -8.0f, 8.0f);
            float lpf_alpha = dt_safe / (0.50f + dt_safe);
            lanes->a_prev_ias_mps = ias_mps;
            lanes->a_ias_dot_mps2 += lpf_alpha * (raw_ias_dot - lanes->a_ias_dot_mps2);
            ias_dot_mps2 = lanes_clampf(lanes->a_ias_dot_mps2, -4.0f, 4.0f);
        }

        step_lane_a(lanes, sensors, guidance, dt_safe, ias_dot_mps2, &out_lanes[0]);
        step_lane_b(lanes, sensors, guidance, dt_safe, ias_dot_mps2, &out_lanes[1]);
        step_lane_c(lanes, sensors, guidance, dt_safe, ias_dot_mps2, &out_lanes[2]);
    }

    equalize_healthy_integrators(lanes, guidance, out_lanes, dt_safe);

    for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
        apply_lane_fault(lanes, i, faults, dt_safe, &out_lanes[i]);
    }
}
