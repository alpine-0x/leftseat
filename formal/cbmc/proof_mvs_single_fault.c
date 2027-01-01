#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/actuator_bus.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/fcc_spec_constants.h"

static float abs_diff_f(float a, float b) {
    return (a >= b) ? (a - b) : (b - a);
}

static void init_healthy_lane(
    FccControlSurfaceTarget_t *dst,
    float base_ail, float base_ele, float base_rud, float base_thr,
    float d_ail, float d_ele, float d_rud, float d_thr,
    uint8_t underspeed_flag, uint8_t wh_zero_flag
) {
    dst->aileron = base_ail + d_ail;
    dst->elevator = base_ele + d_ele;
    dst->rudder = base_rud + d_rud;
    dst->elevator_trim = 0.0f;
    dst->throttle = base_thr + d_thr;
    dst->pitch_cmd_deg = 2.0f;
    dst->roll_cmd_deg = 0.0f;
    dst->vs_cmd_fpm = 0.0f;
    dst->effective_target_ias_kt = 75.0f;
    dst->underspeed_active = underspeed_flag;
    dst->w_h_zero = wh_zero_flag;
    dst->valid = 1u;
}

static void init_symbolic_sensors_and_guidance(
    AdahrsVoterOutput_t *sensors,
    FccGuidanceCmd_t *guidance
) {
    AdahrsVoterOutput_t zero = {0};
    *sensors = zero;
    sensors->ias_kt = nondet_float();
    sensors->tas_kt = nondet_float();
    sensors->alt_msl_ft = nondet_float();
    sensors->pitch_deg = nondet_float();
    sensors->roll_deg = nondet_float();
    sensors->normal_g = nondet_float();
    sensors->oat_c = 15.0f;
    sensors->flaps_pos_deg = nondet_float();
    sensors->weight_scale_factor = nondet_float();
    sensors->discrete_flags = nondet_u32();
    sensors->healthy_count = 3u;
    sensors->channel_healthy_mask = 0x07u;

    __CPROVER_assume(isfinite(sensors->ias_kt) && sensors->ias_kt >= 0.0f && sensors->ias_kt <= 200.0f);
    __CPROVER_assume(isfinite(sensors->tas_kt) && sensors->tas_kt >= 0.0f && sensors->tas_kt <= 240.0f);
    __CPROVER_assume(isfinite(sensors->alt_msl_ft) && sensors->alt_msl_ft >= -1000.0f && sensors->alt_msl_ft <= 20000.0f);
    __CPROVER_assume(isfinite(sensors->pitch_deg) && sensors->pitch_deg >= -45.0f && sensors->pitch_deg <= 45.0f);
    __CPROVER_assume(isfinite(sensors->roll_deg) && sensors->roll_deg >= -90.0f && sensors->roll_deg <= 90.0f);
    __CPROVER_assume(isfinite(sensors->normal_g) && sensors->normal_g >= -3.0f && sensors->normal_g <= 5.0f);
    __CPROVER_assume(isfinite(sensors->flaps_pos_deg) && sensors->flaps_pos_deg >= 0.0f && sensors->flaps_pos_deg <= 30.0f);
    __CPROVER_assume(isfinite(sensors->weight_scale_factor) &&
                     sensors->weight_scale_factor >= FCC_WEIGHT_SCALE_NORM_MIN &&
                     sensors->weight_scale_factor <= FCC_WEIGHT_SCALE_NORM_MAX);

    fcc_guidance_cmd_init(guidance);
    guidance->ap_engaged = 1u;
    guidance->control_mode_manual = 0u;
    guidance->direct_surface_override = 0u;
    guidance->engine_out = nondet_u8() & 1u;
}

int main(void) {
    FccMvsState_t mvs;
    FccActuatorState_t act_state;
    AdahrsVoterOutput_t sensors;
    FccGuidanceCmd_t guidance;
    FccControlSurfaceTarget_t lane_cmd[MAX_FCC_LANES];
    FccControlSurfaceTarget_t voted;
    CockpitActuatorBus_t act_out;

    uint8_t fault_lane = nondet_u8();
    uint8_t fault_kind = nondet_u8() & 1u; /* 0 = NaN/Inf/valid=0 across 9+1 fields, 1 = hardover/freeze + 2-of-3 discrete */
    uint8_t h0;
    uint8_t h1;
    uint8_t u_maj = nondet_u8() & 1u;
    uint8_t w_maj = nondet_u8() & 1u;
    uint8_t u_bad = (uint8_t)(1u - u_maj);
    uint8_t w_bad = (uint8_t)(1u - w_maj);
    float base_ail = nondet_float();
    float base_ele = nondet_float();
    float d_ail = nondet_float();
    float d_ele = nondet_float();
    float h_mid_ail;
    float h_mid_ele;

    uint8_t field = nondet_u8();
    uint8_t k = nondet_u8();

    __CPROVER_assume(fault_lane < 3u);
    __CPROVER_assume(isfinite(base_ail) && base_ail >= -0.50f && base_ail <= 0.50f);
    __CPROVER_assume(isfinite(base_ele) && base_ele >= -0.50f && base_ele <= 0.50f);
    __CPROVER_assume(isfinite(d_ail) && d_ail >= -0.04f && d_ail <= 0.04f);
    __CPROVER_assume(isfinite(d_ele) && d_ele >= -0.04f && d_ele <= 0.04f);

    h0 = (uint8_t)((fault_lane + 1u) % 3u);
    h1 = (uint8_t)((fault_lane + 2u) % 3u);

    init_symbolic_sensors_and_guidance(&sensors, &guidance);
    init_healthy_lane(&lane_cmd[h0], base_ail, base_ele, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, u_maj, w_maj);
    init_healthy_lane(&lane_cmd[h1], base_ail, base_ele, 0.0f, 0.5f, d_ail, d_ele, 0.0f, 0.0f, u_maj, w_maj);

    h_mid_ail = 0.5f * (lane_cmd[h0].aileron + lane_cmd[h1].aileron);
    h_mid_ele = 0.5f * (lane_cmd[h0].elevator + lane_cmd[h1].elevator);

    fcc_mvs_simplex_reset(&mvs);
    fcc_actuators_reset(&act_state);

    if (fault_kind == 0u) {
        float bad_val = nondet_float();
        __CPROVER_assume(field < 10u);
        __CPROVER_assume(!isfinite(bad_val));

        init_healthy_lane(&lane_cmd[fault_lane], base_ail, base_ele, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, u_bad, w_bad);
        if (field == 0u) {
            lane_cmd[fault_lane].aileron = bad_val;
        } else if (field == 1u) {
            lane_cmd[fault_lane].elevator = bad_val;
        } else if (field == 2u) {
            lane_cmd[fault_lane].rudder = bad_val;
        } else if (field == 3u) {
            lane_cmd[fault_lane].elevator_trim = bad_val;
        } else if (field == 4u) {
            lane_cmd[fault_lane].throttle = bad_val;
        } else if (field == 5u) {
            lane_cmd[fault_lane].pitch_cmd_deg = bad_val;
        } else if (field == 6u) {
            lane_cmd[fault_lane].roll_cmd_deg = bad_val;
        } else if (field == 7u) {
            lane_cmd[fault_lane].vs_cmd_fpm = bad_val;
        } else if (field == 8u) {
            lane_cmd[fault_lane].effective_target_ias_kt = bad_val;
        } else {
            lane_cmd[fault_lane].valid = 0u;
        }
    } else {
        float f_ail = nondet_float();
        float f_ele = nondet_float();
        float f_rud = nondet_float();
        float f_thr = nondet_float();

        __CPROVER_assume(k < (uint8_t)FCC_MVS_TRIP_TICKS);
        __CPROVER_assume(isfinite(f_ail) && f_ail >= -1.0f && f_ail <= 1.0f);
        __CPROVER_assume(isfinite(f_ele) && f_ele >= -1.0f && f_ele <= 1.0f);
        __CPROVER_assume(isfinite(f_rud) && f_rud >= -1.0f && f_rud <= 1.0f);
        __CPROVER_assume(isfinite(f_thr) && f_thr >= 0.0f && f_thr <= 1.0f);
        __CPROVER_assume(abs_diff_f(f_ail, base_ail) > 0.25f || abs_diff_f(f_ele, base_ele) > 0.25f);

        init_healthy_lane(&lane_cmd[fault_lane], base_ail, base_ele, 0.0f, 0.5f, 0.0f, 0.0f, 0.0f, 0.0f, u_bad, w_bad);
        lane_cmd[fault_lane].aileron = f_ail;
        lane_cmd[fault_lane].elevator = f_ele;
        lane_cmd[fault_lane].rudder = f_rud;
        lane_cmd[fault_lane].throttle = f_thr;
        mvs.miscompare_ticks[fault_lane] = k;
    }

    fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);
    fcc_actuators_apply(&act_state, &sensors, &guidance, &voted, FCC_DT_NOMINAL_S, &act_out);

    __CPROVER_assert(mvs.lane_healthy[h0] == 1u && mvs.lane_healthy[h1] == 1u,
                     "Healthy lanes remain healthy");
    __CPROVER_assert(mvs.miscompare_ticks[h0] == 0u && mvs.miscompare_ticks[h1] == 0u,
                     "Healthy lanes do not accumulate miscompare ticks");
    __CPROVER_assert(isfinite(voted.aileron) && isfinite(voted.elevator) &&
                     isfinite(voted.rudder) && isfinite(voted.throttle) &&
                     isfinite(voted.pitch_cmd_deg) && isfinite(voted.roll_cmd_deg) &&
                     isfinite(voted.vs_cmd_fpm) && isfinite(voted.effective_target_ias_kt),
                     "Voted output finite");
    __CPROVER_assert(isfinite(act_out.aileron) && isfinite(act_out.elevator) &&
                     act_out.aileron >= -1.0f && act_out.aileron <= 1.0f &&
                     act_out.elevator >= -1.0f && act_out.elevator <= 1.0f,
                     "Actuator output finite and bounded");

    if (fault_kind == 0u) {
        __CPROVER_assert(mvs.lane_healthy[fault_lane] == 0u,
                         "NaN/Inf/invalid lane isolated in 0 ticks");
        __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX,
                         "Transitions to DEGRADED_DUPLEX in 0 ticks");
        __CPROVER_assert(mvs.active_lane != fault_lane,
                         "Active lane is not faulted lane");
        __CPROVER_assert(abs_diff_f(voted.aileron, h_mid_ail) <= 1e-4f &&
                         abs_diff_f(voted.elevator, h_mid_ele) <= 1e-4f,
                         "Voted output never adopts faulted NaN/Inf/invalid lane");

        LEFTSEAT_CBMC_COVER_GOAL(field == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(field == 8u);
        LEFTSEAT_CBMC_COVER_GOAL(field == 9u);
    } else {
        __CPROVER_assert(mvs.miscompare_ticks[fault_lane] == (uint8_t)(k + 1u),
                         "Miscompare counter strictly advances each faulted tick");
        __CPROVER_assert(abs_diff_f(voted.aileron, h_mid_ail) <= 0.05f &&
                         abs_diff_f(voted.elevator, h_mid_ele) <= 0.05f,
                         "MVS never adopts faulted hardover/freeze lane");

        if (k < (uint8_t)(FCC_MVS_TRIP_TICKS - 1u)) {
            __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_TRIPLEX,
                             "Remains in TRIPLEX before tick 15");
            __CPROVER_assert(voted.underspeed_active == u_maj && voted.w_h_zero == w_maj,
                             "2-of-3 discrete majority vote rejects single-lane discrete flip");
        } else {
            __CPROVER_assert(mvs.lane_healthy[fault_lane] == 0u,
                             "Hardover/freeze lane isolated at tick 15");
            __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX,
                             "Transitions to DEGRADED_DUPLEX at tick 15");
            __CPROVER_assert(mvs.active_lane != fault_lane,
                             "Active lane is not faulted lane after isolation");
        }

        LEFTSEAT_CBMC_COVER_GOAL(k == 0u && u_maj == 0u && u_bad == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(k == 0u && u_maj == 1u && u_bad == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(k == (uint8_t)(FCC_MVS_TRIP_TICKS - 1u));
    }

    return 0;
}
