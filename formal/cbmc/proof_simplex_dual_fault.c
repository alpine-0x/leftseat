#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/actuator_bus.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/fcc_spec_constants.h"

static void init_valid_lane(
    FccControlSurfaceTarget_t *dst,
    float ail, float ele, float rud, float thr
) {
    dst->aileron = ail;
    dst->elevator = ele;
    dst->rudder = rud;
    dst->elevator_trim = 0.0f;
    dst->throttle = thr;
    dst->pitch_cmd_deg = 2.0f;
    dst->roll_cmd_deg = 0.0f;
    dst->vs_cmd_fpm = 0.0f;
    dst->effective_target_ias_kt = 75.0f;
    dst->underspeed_active = 0u;
    dst->w_h_zero = 0u;
    dst->valid = 1u;
}

static void check_mon_envelope(
    const FccMvsState_t *mvs,
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const FccControlSurfaceTarget_t *voted,
    const CockpitActuatorBus_t *act_out
) {
    __CPROVER_assert(mvs->redundancy_mode == (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON,
                     "Promoted/latched in FCC_REDUNDANCY_SIMPLEX_MON");
    __CPROVER_assert(mvs->active_lane == (uint8_t)FCC_LANE_MON_SIMPLEX,
                     "Active lane is FCC_LANE_MON_SIMPLEX");
    __CPROVER_assert(voted->valid == 1u, "MON output valid");
    __CPROVER_assert(isfinite(voted->aileron) && isfinite(voted->elevator) &&
                     isfinite(voted->rudder) && isfinite(voted->throttle) &&
                     isfinite(voted->pitch_cmd_deg) && isfinite(voted->roll_cmd_deg) &&
                     isfinite(voted->effective_target_ias_kt),
                     "MON voted fields finite");

    /* Wings-level safe envelope (<= 15 deg bank) */
    __CPROVER_assert(voted->roll_cmd_deg >= -FCC_MON_MAX_BANK_DEG &&
                     voted->roll_cmd_deg <= FCC_MON_MAX_BANK_DEG,
                     "MON wings-level bank command bounded [-15, 15]");

    /* 1.30 * Vs * weight_scale (+ 8 kt icing margin) airspeed floor protection (< Va) */
    {
        uint8_t ice_on = ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u ||
                          guidance->icing_suspected != 0u)
                             ? 1u
                             : 0u;
        float min_expected = (ice_on != 0u) ? 59.9f : 51.9f;
        float max_expected = (ice_on != 0u) ? 84.5f : 76.5f;
        __CPROVER_assert(voted->effective_target_ias_kt >= min_expected &&
                         voted->effective_target_ias_kt <= max_expected &&
                         voted->effective_target_ias_kt < FCC_C172_VA_REF_KIAS,
                         "MON 1.30*Vs(+ice) floor in valid C172P envelope strictly below Va");
    }
    if (sensors->ias_kt < voted->effective_target_ias_kt) {
        __CPROVER_assert(voted->underspeed_active == 1u && voted->w_h_zero == 1u,
                         "MON underspeed activates nose-down unload & w_h_zero");
        __CPROVER_assert(voted->pitch_cmd_deg >= -8.0f && voted->pitch_cmd_deg <= -1.0f,
                         "MON underspeed unloads pitch [-8, -1] deg");
    } else {
        __CPROVER_assert(voted->underspeed_active == 0u,
                         "MON above v_safe clears underspeed");
        __CPROVER_assert(voted->pitch_cmd_deg >= 0.0f && voted->pitch_cmd_deg <= 3.0f,
                         "MON nominal pitch hold [0, +3] deg");
    }

    if (guidance->engine_out != 0u) {
        __CPROVER_assert(voted->throttle == 0.0f && voted->w_h_zero == 1u,
                         "MON engine_out commands zero throttle and w_h_zero");
    }

    /* Final actuator safety outputs finite and within travel/G-limits */
    __CPROVER_assert(isfinite(act_out->aileron) && act_out->aileron >= -1.0f && act_out->aileron <= 1.0f &&
                     isfinite(act_out->elevator) && act_out->elevator >= -1.0f && act_out->elevator <= 1.0f &&
                     isfinite(act_out->rudder) && act_out->rudder >= -1.0f && act_out->rudder <= 1.0f &&
                     isfinite(act_out->throttle) && act_out->throttle >= 0.0f && act_out->throttle <= 1.0f,
                     "MON actuator output finite and bounded");

    if (sensors->normal_g >= FCC_G_LIM_POS) {
        __CPROVER_assert(act_out->elevator <= 0.0f, "MON enforces +3.5G limit");
    }
    if (sensors->normal_g <= FCC_G_LIM_NEG) {
        __CPROVER_assert(act_out->elevator >= 0.0f, "MON enforces -1.2G limit");
    }
}

int main(void) {
    FccMvsState_t mvs;
    FccActuatorState_t act_state;
    AdahrsVoterOutput_t sensors = {0};
    FccGuidanceCmd_t guidance;
    FccControlSurfaceTarget_t lane_cmd[MAX_FCC_LANES];
    FccControlSurfaceTarget_t voted;
    CockpitActuatorBus_t act_out;

    uint8_t f0 = nondet_u8();
    uint8_t f1 = nondet_u8();
    uint8_t surv;
    uint8_t mode = nondet_u8(); /* 0 = dual NaN/Inf, 1 = NaN + duplex induction, 2 = SIMPLEX_MON latch permanence */

    float ias_kt = nondet_float();
    float pitch_deg = nondet_float();
    float roll_deg = nondet_float();
    float normal_g = nondet_float();
    uint8_t flaps_idx = nondet_u8();
    float flaps_pos;
    float w_scale = nondet_float();
    float tgt_bank = nondet_float();

    __CPROVER_assume(mode < 3u);
    __CPROVER_assume(f0 < 3u && f1 < 3u && f0 != f1);
    surv = (uint8_t)(3u - f0 - f1);
    __CPROVER_assume(flaps_idx < 4u);
    flaps_pos = (flaps_idx == 0u) ? 0.0f : ((flaps_idx == 1u) ? 10.0f : ((flaps_idx == 2u) ? 20.0f : 30.0f));

    __CPROVER_assume(isfinite(ias_kt) && ias_kt >= 0.0f && ias_kt <= 200.0f);
    __CPROVER_assume(isfinite(pitch_deg) && pitch_deg >= -45.0f && pitch_deg <= 45.0f);
    __CPROVER_assume(isfinite(roll_deg) && roll_deg >= -90.0f && roll_deg <= 90.0f);
    __CPROVER_assume(isfinite(normal_g) && normal_g >= -3.0f && normal_g <= 5.0f);
    __CPROVER_assume(isfinite(w_scale) && w_scale >= FCC_WEIGHT_SCALE_NORM_MIN && w_scale <= FCC_WEIGHT_SCALE_NORM_MAX);
    __CPROVER_assume(isfinite(tgt_bank) && tgt_bank >= -45.0f && tgt_bank <= 45.0f);

    sensors.ias_kt = ias_kt;
    sensors.tas_kt = ias_kt;
    sensors.alt_msl_ft = 2500.0f;
    sensors.pitch_deg = pitch_deg;
    sensors.roll_deg = roll_deg;
    sensors.normal_g = normal_g;
    sensors.flaps_pos_deg = flaps_pos;
    sensors.weight_scale_factor = w_scale;
    sensors.oat_c = 15.0f;
    sensors.healthy_count = 3u;
    sensors.channel_healthy_mask = 0x07u;
    sensors.discrete_flags = (nondet_u8() & 1u) ? ADAHRS_DISC_ICE_SUSPECTED : 0u;

    fcc_guidance_cmd_init(&guidance);
    guidance.ap_engaged = 1u;
    guidance.control_mode_manual = 0u;
    guidance.direct_surface_override = 0u;
    guidance.engine_out = nondet_u8() & 1u;
    guidance.icing_suspected = nondet_u8() & 1u;
    guidance.turbulence_mode = nondet_u8() & 1u;
    guidance.lat_mode = (nondet_u8() & 1u) ? (uint8_t)GFC_LAT_ROL : (uint8_t)GFC_LAT_HDG;
    guidance.target_bank_deg = tgt_bank;

    fcc_mvs_simplex_reset(&mvs);
    fcc_actuators_reset(&act_state);

    init_valid_lane(&lane_cmd[surv], 0.0f, 0.0f, 0.0f, 0.5f);

    if (mode == 0u) {
        /* Dual immediate NaN/Inf fault -> 0-tick transition to SIMPLEX_MON */
        float bad0 = nondet_float();
        float bad1 = nondet_float();
        __CPROVER_assume(!isfinite(bad0));
        __CPROVER_assume(!isfinite(bad1));
        init_valid_lane(&lane_cmd[f0], bad0, 0.0f, 0.0f, 0.5f);
        init_valid_lane(&lane_cmd[f1], 0.0f, bad1, 0.0f, 0.5f);

        fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);
    } else if (mode == 1u) {
        /* Inductive proof over all ticks k in [0, 14] for f0 NaN + f1 persistent divergence */
        uint8_t k = nondet_u8();
        float bad0 = nondet_float();
        __CPROVER_assume(k < (uint8_t)FCC_MVS_TRIP_TICKS);
        __CPROVER_assume(!isfinite(bad0));

        init_valid_lane(&lane_cmd[f0], bad0, 0.0f, 0.0f, 0.5f);
        init_valid_lane(&lane_cmd[f1], 0.80f, -0.80f, 0.0f, 0.5f);

        mvs.lane_healthy[f0] = 0u;
        mvs.redundancy_mode = (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX;
        mvs.duplex_miscompare_ticks = k;

        fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);

        __CPROVER_assert(mvs.duplex_miscompare_ticks == (uint8_t)(k + 1u),
                         "Duplex miscompare counter advances");
        __CPROVER_assert(voted.valid == 1u &&
                         isfinite(voted.aileron) && isfinite(voted.elevator) &&
                         isfinite(voted.rudder) && isfinite(voted.throttle),
                         "All ticks remain finite and valid");
        LEFTSEAT_CBMC_COVER_GOAL(k == (uint8_t)(FCC_MVS_TRIP_TICKS - 1u));
        LEFTSEAT_CBMC_COVER_GOAL(k == 0u);
    } else {
        /* Inductive proof of SIMPLEX_MON latch permanence: arbitrary healthy lanes cannot exit SIMPLEX_MON */
        float h_ail = nondet_float();
        float h_ele = nondet_float();
        float h_rud = nondet_float();
        float h_thr = nondet_float();
        uint8_t i;
        __CPROVER_assume(isfinite(h_ail) && h_ail >= -1.0f && h_ail <= 1.0f);
        __CPROVER_assume(isfinite(h_ele) && h_ele >= -1.0f && h_ele <= 1.0f);
        __CPROVER_assume(isfinite(h_rud) && h_rud >= -1.0f && h_rud <= 1.0f);
        __CPROVER_assume(isfinite(h_thr) && h_thr >= 0.0f && h_thr <= 1.0f);

        mvs.redundancy_mode = (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON;
        mvs.active_lane = (uint8_t)FCC_LANE_MON_SIMPLEX;
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            mvs.lane_healthy[i] = 1u;
            init_valid_lane(&lane_cmd[i], h_ail, h_ele, h_rud, h_thr);
        }

        fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);
        __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON &&
                         mvs.active_lane == (uint8_t)FCC_LANE_MON_SIMPLEX,
                         "SIMPLEX_MON latch is permanent without explicit reset");
    }

    fcc_actuators_apply(&act_state, &sensors, &guidance, &voted, FCC_DT_NOMINAL_S, &act_out);
    __CPROVER_assert(isfinite(act_out.aileron) && act_out.aileron >= -1.0f && act_out.aileron <= 1.0f &&
                     isfinite(act_out.elevator) && act_out.elevator >= -1.0f && act_out.elevator <= 1.0f &&
                     isfinite(act_out.rudder) && act_out.rudder >= -1.0f && act_out.rudder <= 1.0f &&
                     isfinite(act_out.throttle) && act_out.throttle >= 0.0f && act_out.throttle <= 1.0f,
                     "Actuator output always finite and bounded");

    if (mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON || mode == 0u || mode == 2u) {
        check_mon_envelope(&mvs, &sensors, &guidance, &voted, &act_out);
    }

    LEFTSEAT_CBMC_COVER_GOAL(mode == 0u && voted.underspeed_active == 1u);
    LEFTSEAT_CBMC_COVER_GOAL(mode == 0u && voted.underspeed_active == 0u);
    LEFTSEAT_CBMC_COVER_GOAL(mode == 0u && guidance.engine_out == 1u);
    LEFTSEAT_CBMC_COVER_GOAL(mode == 0u && voted.effective_target_ias_kt > 77.0f);
    LEFTSEAT_CBMC_COVER_GOAL(mode == 2u);

    return 0;
}
