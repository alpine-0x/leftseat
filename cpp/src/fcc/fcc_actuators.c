#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float act_clampf(float x, float lo, float hi) {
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

static float act_finite_clamped(float x, float lo, float hi, float fallback) {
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

static float act_rate_limit(float target, float prev, float max_step) {
    float diff = target - prev;
    if (diff > max_step) {
        return prev + max_step;
    }
    if (diff < -max_step) {
        return prev - max_step;
    }
    return target;
}

void fcc_actuators_reset(FccActuatorState_t *act_state) {
    if (act_state == NULL) {
        return;
    }
    memset(act_state, 0, sizeof(*act_state));
}

void fcc_actuators_apply(
    FccActuatorState_t *act_state,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const FccControlSurfaceTarget_t *auto_target,
    float dt,
    CockpitActuatorBus_t *out
) {
    float ail = 0.0f;
    float ele = 0.0f;
    float rud = 0.0f;
    float trim = 0.0f;
    float thr = 0.0f;

    float ias_raw = 0.0f;
    float ias_safe = 0.0f;
    float normal_g = 1.0f;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    float flaps_pos = 0.0f;
    float w_scale = 1.0f;
    float oat_c = 15.0f;
    uint8_t wow = 0u;
    uint8_t is_manual = 0u;
    uint8_t esp_intervening = 0u;
    uint8_t crank = 0u;
    uint8_t flaps_req = 0u;
    uint8_t ice_active = 0u;
    uint8_t turb_active = 0u;

    float dt_safe;
    float q_scale;
    float max_step;

    if (out == NULL) {
        return;
    }

    cockpit_actuator_bus_cold_and_dark(out);

    if (sensors != NULL) {
        ias_raw = sensors->ias_kt;
        ias_safe = act_finite_clamped(sensors->ias_kt, 0.0f, 300.0f, 0.0f);
        normal_g = act_finite_clamped(sensors->normal_g, -10.0f, 15.0f, 1.0f);
        roll_deg = act_finite_clamped(sensors->roll_deg, -180.0f, 180.0f, 0.0f);
        pitch_deg = act_finite_clamped(sensors->pitch_deg, -90.0f, 90.0f, 0.0f);
        flaps_pos = act_finite_clamped(sensors->flaps_pos_deg, 0.0f, 30.0f, 0.0f);
        w_scale = act_finite_clamped(sensors->weight_scale_factor, FCC_WEIGHT_SCALE_NORM_MIN, FCC_WEIGHT_SCALE_NORM_MAX, 1.0f);
        oat_c = act_finite_clamped(sensors->oat_c, -ADAHRS_OAT_ABS_MAX_C, ADAHRS_OAT_ABS_MAX_C, 15.0f);
        wow = ((sensors->discrete_flags & ADAHRS_DISC_WOW) != 0u) ? 1u : 0u;
        if ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u) {
            ice_active = 1u;
        }
        if ((sensors->discrete_flags & ADAHRS_DISC_SEVERE_TURB) != 0u) {
            turb_active = 1u;
        }
    }

    if (guidance != NULL) {
        if (guidance->icing_suspected != 0u) {
            ice_active = 1u;
        }
        if (guidance->turbulence_mode != 0u) {
            turb_active = 1u;
        }
        is_manual = (guidance->control_mode_manual != 0u || guidance->direct_surface_override != 0u) ? 1u : 0u;
        if (is_manual != 0u) {
            ail = act_finite_clamped(guidance->direct_aileron, -1.0f, 1.0f, 0.0f);
            ele = act_finite_clamped(guidance->direct_elevator, -1.0f, 1.0f, 0.0f);
            rud = act_finite_clamped(guidance->direct_rudder, -1.0f, 1.0f, 0.0f);
            trim = act_finite_clamped(guidance->direct_elevator_trim, -1.0f, 1.0f, 0.0f);
            thr = act_finite_clamped(guidance->direct_throttle, 0.0f, 1.0f, 0.0f);
        } else if (auto_target != NULL && auto_target->valid != 0u) {
            ail = act_finite_clamped(auto_target->aileron, -1.0f, 1.0f, 0.0f);
            ele = act_finite_clamped(auto_target->elevator, -1.0f, 1.0f, 0.0f);
            rud = act_finite_clamped(auto_target->rudder, -1.0f, 1.0f, 0.0f);
            trim = act_finite_clamped(auto_target->elevator_trim, -1.0f, 1.0f, 0.0f);
            thr = act_finite_clamped(auto_target->throttle, 0.0f, 1.0f, 0.0f);
        }
    } else if (auto_target != NULL && auto_target->valid != 0u) {
        ail = act_finite_clamped(auto_target->aileron, -1.0f, 1.0f, 0.0f);
        ele = act_finite_clamped(auto_target->elevator, -1.0f, 1.0f, 0.0f);
        rud = act_finite_clamped(auto_target->rudder, -1.0f, 1.0f, 0.0f);
        trim = act_finite_clamped(auto_target->elevator_trim, -1.0f, 1.0f, 0.0f);
        thr = act_finite_clamped(auto_target->throttle, 0.0f, 1.0f, 0.0f);
    }

    /* 1. Manual-mode toggleable Garmin ESP (<= 0.35 authority restoring nudge) */
    if (is_manual != 0u && guidance->esp_enabled != 0u && wow == 0u) {
        float vs_kt = FCC_C172_VS_CLEAN_KIAS - FCC_C172_VS_FLAP_DELTA_KIAS * (flaps_pos / 30.0f);
        float esp_vmin = FCC_ESP_VS_SCALE * vs_kt * w_scale + ((ice_active != 0u) ? FCC_ICE_MARGIN_KIAS : 0.0f);
        float va_kt = act_clampf(FCC_C172_VA_REF_KIAS * w_scale, esp_vmin, FCC_C172_VA_MAX_KIAS);
        float esp_vmax = (turb_active != 0u) ? (va_kt + 4.0f) : FCC_ESP_VMAX_KIAS;
        float esp_ele_nudge = 0.0f;

        if (roll_deg > FCC_ESP_MAX_BANK_DEG) {
            float nudge = act_clampf(-0.025f * (roll_deg - FCC_ESP_MAX_BANK_DEG), -FCC_ESP_MAX_AUTHORITY, 0.0f);
            ail = act_clampf(ail + nudge, -1.0f, 1.0f);
            esp_intervening = 1u;
        } else if (roll_deg < -FCC_ESP_MAX_BANK_DEG) {
            float nudge = act_clampf(-0.025f * (roll_deg + FCC_ESP_MAX_BANK_DEG), 0.0f, FCC_ESP_MAX_AUTHORITY);
            ail = act_clampf(ail + nudge, -1.0f, 1.0f);
            esp_intervening = 1u;
        }

        if (pitch_deg > FCC_ESP_MAX_PITCH_DEG) {
            esp_ele_nudge += act_clampf(-0.025f * (pitch_deg - FCC_ESP_MAX_PITCH_DEG), -FCC_ESP_MAX_AUTHORITY, 0.0f);
            esp_intervening = 1u;
        } else if (pitch_deg < FCC_ESP_MIN_PITCH_DEG) {
            esp_ele_nudge += act_clampf(-0.025f * (pitch_deg - FCC_ESP_MIN_PITCH_DEG), 0.0f, FCC_ESP_MAX_AUTHORITY);
            esp_intervening = 1u;
        }

        if (ias_safe < esp_vmin) {
            esp_ele_nudge += act_clampf(-0.030f * (esp_vmin - ias_safe), -FCC_ESP_MAX_AUTHORITY, 0.0f);
            esp_intervening = 1u;
        } else if (ias_safe > esp_vmax) {
            esp_ele_nudge += act_clampf(0.030f * (ias_safe - esp_vmax), 0.0f, FCC_ESP_MAX_AUTHORITY);
            esp_intervening = 1u;
        }

        if (esp_ele_nudge != 0.0f) {
            esp_ele_nudge = act_clampf(esp_ele_nudge, -FCC_ESP_MAX_AUTHORITY, FCC_ESP_MAX_AUTHORITY);
            ele = act_clampf(ele + esp_ele_nudge, -1.0f, 1.0f);
        }
    }

    /* 2. Dynamic-pressure (qbar) servo rate limiter:
     *    sqrt(q0 / qbar) == V_q0 / IAS for q0 = 15.0 psf (V_q0 = 66.563011 KIAS).
     *    Closed-form quotient avoids sqrtf() and intermediate float squaring overflow.
     */
    dt_safe = act_finite_clamped(dt, FCC_DT_MIN_S, FCC_DT_MAX_S, FCC_DT_NOMINAL_S);
    {
        const float v_q0_kt = FCC_QBAR_REF_KIAS;
        q_scale = (ias_safe > v_q0_kt) ? act_clampf(v_q0_kt / ias_safe, FCC_QBAR_MIN_SCALE, 1.0f) : 1.0f;
    }
    max_step = FCC_SERVO_MAX_RATE_PER_S * q_scale * dt_safe;

    if (act_state != NULL && act_state->initialized != 0u) {
        float prev_ail = act_finite_clamped(act_state->prev_aileron, -1.0f, 1.0f, 0.0f);
        float prev_ele = act_finite_clamped(act_state->prev_elevator, -1.0f, 1.0f, 0.0f);
        float prev_rud = act_finite_clamped(act_state->prev_rudder, -1.0f, 1.0f, 0.0f);
        ail = act_rate_limit(ail, prev_ail, max_step);
        ele = act_rate_limit(ele, prev_ele, max_step);
        rud = act_rate_limit(rud, prev_rud, max_step);
    }

    /* 3. Hard Load-Factor Limiter ([-1.2G, +3.5G]) enforced post-rate-limit */
    if (normal_g >= FCC_G_LIM_POS && ele > 0.0f) {
        ele = 0.0f;
    }
    if (normal_g <= FCC_G_LIM_NEG && ele < 0.0f) {
        ele = 0.0f;
    }

    ail = act_clampf(ail, -1.0f, 1.0f);
    ele = act_clampf(ele, -1.0f, 1.0f);
    rud = act_clampf(rud, -1.0f, 1.0f);
    trim = act_clampf(trim, -1.0f, 1.0f);
    thr = act_clampf(thr, 0.0f, 1.0f);

    if (act_state != NULL) {
        act_state->prev_aileron = ail;
        act_state->prev_elevator = ele;
        act_state->prev_rudder = rud;
        act_state->prev_elevator_trim = trim;
        act_state->initialized = 1u;
    }

    out->aileron = ail;
    out->elevator = ele;
    out->rudder = rud;
    out->elevator_trim = trim;
    out->throttle = thr;
    out->esp_currently_intervening = esp_intervening;

    /* 4. Switches, knobs & secondary controls */
    if (guidance != NULL) {
        flaps_req = guidance->flaps_detent_deg;
        if (flaps_req <= 5u) {
            flaps_req = 0u;
        } else if (flaps_req <= 15u) {
            flaps_req = 10u;
        } else if (flaps_req <= 25u) {
            flaps_req = 20u;
        } else {
            flaps_req = 30u;
        }

        out->fuel_selector = guidance->fuel_selector;
        out->magneto_switch = guidance->magneto_switch;
        out->primer_stroke_count = guidance->primer_stroke_count;
        out->carb_heat = guidance->carb_heat ? 1u : 0u;
        out->pitot_heat = guidance->pitot_heat ? 1u : 0u;
        out->master_bat = guidance->master_bat ? 1u : 0u;
        out->master_alt = guidance->master_alt ? 1u : 0u;
        out->parking_brake = guidance->parking_brake ? 1u : 0u;
        out->primer_locked = guidance->primer_locked ? 1u : 0u;
        out->beacon_light = guidance->beacon_light ? 1u : 0u;
        out->nav_lights = guidance->nav_lights ? 1u : 0u;
        out->strobe_lights = guidance->strobe_lights ? 1u : 0u;
        out->taxi_light = guidance->taxi_light ? 1u : 0u;
        out->landing_light = guidance->landing_light ? 1u : 0u;
        out->dg_sync_requested = guidance->dg_sync_requested ? 1u : 0u;
        out->squawk_code = guidance->squawk_code;

        out->mixture = act_finite_clamped(guidance->mixture, 0.0f, 1.0f, 0.0f);
        out->left_brake = act_finite_clamped(guidance->left_brake, 0.0f, 1.0f, 0.0f);
        out->right_brake = act_finite_clamped(guidance->right_brake, 0.0f, 1.0f, 0.0f);
        out->kollsman_inhg = act_finite_clamped(guidance->kollsman_inhg, 28.00f, 31.00f, 29.92f);
        out->com_freq_mhz = act_finite_clamped(guidance->com_freq_mhz, 118.00f, 136.975f, 118.60f);
        out->nav_freq_mhz = act_finite_clamped(guidance->nav_freq_mhz, 108.00f, 117.95f, 114.10f);
        out->obs_deg = guidance->obs_deg;
        out->dg_sync_heading_deg = guidance->dg_sync_heading_deg;
    }

    /* 5. POH Tailplane-Ice Flap Lockout (<=10 deg) & Vfe Flap Overspeed Lockout */
    if (ice_active != 0u && flaps_req > (uint8_t)FCC_ICE_MAX_FLAPS_DEG) {
        flaps_req = (uint8_t)FCC_ICE_MAX_FLAPS_DEG;
    }
    if (sensors != NULL) {
        if (!isfinite(ias_raw) || ias_raw > FCC_VFE_10_KIAS) {
            flaps_req = 0u;
        } else if (ias_raw > FCC_VFE_FULL_KIAS && flaps_req > 10u) {
            flaps_req = 10u;
        }
    }
    out->flaps_detent_deg = flaps_req;

    /* 6. Starter-crank avionics_master lockout & airborne cold-ice auto pitot_heat */
    if (guidance != NULL) {
        if (guidance->starter_crank != 0u || guidance->magneto_switch == (uint8_t)MAG_START) {
            crank = 1u;
        }
    }
    if (sensors != NULL && (sensors->discrete_flags & ADAHRS_DISC_STARTER_CRANK) != 0u) {
        crank = 1u;
    }
    if (crank != 0u) {
        out->avionics_master = 0u;
        out->starter_crank_lockout = 1u;
    } else {
        out->avionics_master = (guidance != NULL && guidance->avionics_master != 0u) ? 1u : 0u;
        out->starter_crank_lockout = 0u;
    }
    if (wow == 0u && crank == 0u) {
        if (ice_active != 0u && oat_c <= FCC_PITOT_HEAT_AUTO_OAT_C) {
            out->pitot_heat = 1u;
        }
    }

    /* 7. Global isfinite & travel-stop barrier */
    cockpit_actuator_bus_clamp(out);
}
