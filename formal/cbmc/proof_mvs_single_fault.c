#include <math.h>
#include <stdint.h>

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"

#ifdef __CPROVER__
extern uint8_t nondet_u8(void);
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
static float nondet_float(void) { return 0.0f; }
#endif

static float abs_diff_f(float a, float b) {
    return (a >= b) ? (a - b) : (b - a);
}

static void init_healthy_lane(
    FccControlSurfaceTarget_t *dst,
    float base_ail, float base_ele, float base_rud, float base_thr,
    float d_ail, float d_ele, float d_rud, float d_thr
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
    dst->underspeed_active = 0u;
    dst->w_h_zero = 0u;
    dst->valid = 1u;
}

static void init_nominal_sensors_and_guidance(
    AdahrsVoterOutput_t *sensors,
    FccGuidanceCmd_t *guidance
) {
    AdahrsVoterOutput_t zero = {0};
    *sensors = zero;
    sensors->ias_kt = 75.0f;
    sensors->tas_kt = 77.0f;
    sensors->alt_msl_ft = 3500.0f;
    sensors->normal_g = 1.0f;
    sensors->oat_c = 15.0f;
    sensors->weight_scale_factor = 1.0f;
    sensors->healthy_count = 3u;
    sensors->channel_healthy_mask = 0x07u;

    fcc_guidance_cmd_init(guidance);
    guidance->ap_engaged = 1u;
    guidance->control_mode_manual = 0u;
    guidance->direct_surface_override = 0u;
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
    uint8_t fault_kind = nondet_u8() & 1u; /* 0 = NaN/Inf, 1 = hardover/freeze induction */
    uint8_t h0;
    uint8_t h1;
    float base_ail = nondet_float();
    float base_ele = nondet_float();
    float base_rud = nondet_float();
    float base_thr = nondet_float();
    float d_ail = nondet_float();
    float d_ele = nondet_float();
    float d_rud = nondet_float();
    float d_thr = nondet_float();
    float h_mid_ail;
    float h_mid_ele;

    __CPROVER_assume(fault_lane < 3u);
    __CPROVER_assume(isfinite(base_ail) && base_ail >= -0.50f && base_ail <= 0.50f);
    __CPROVER_assume(isfinite(base_ele) && base_ele >= -0.50f && base_ele <= 0.50f);
    __CPROVER_assume(isfinite(base_rud) && base_rud >= -0.50f && base_rud <= 0.50f);
    __CPROVER_assume(isfinite(base_thr) && base_thr >= 0.10f && base_thr <= 0.90f);

    /* Healthy pair agrees well within FCC_MVS_EPS_CMP (0.18f) */
    __CPROVER_assume(isfinite(d_ail) && d_ail >= -0.04f && d_ail <= 0.04f);
    __CPROVER_assume(isfinite(d_ele) && d_ele >= -0.04f && d_ele <= 0.04f);
    __CPROVER_assume(isfinite(d_rud) && d_rud >= -0.04f && d_rud <= 0.04f);
    __CPROVER_assume(isfinite(d_thr) && d_thr >= -0.04f && d_thr <= 0.04f);

    h0 = (uint8_t)((fault_lane + 1u) % 3u);
    h1 = (uint8_t)((fault_lane + 2u) % 3u);

    init_nominal_sensors_and_guidance(&sensors, &guidance);
    init_healthy_lane(&lane_cmd[h0], base_ail, base_ele, base_rud, base_thr, 0.0f, 0.0f, 0.0f, 0.0f);
    init_healthy_lane(&lane_cmd[h1], base_ail, base_ele, base_rud, base_thr, d_ail, d_ele, d_rud, d_thr);

    h_mid_ail = 0.5f * (lane_cmd[h0].aileron + lane_cmd[h1].aileron);
    h_mid_ele = 0.5f * (lane_cmd[h0].elevator + lane_cmd[h1].elevator);

    fcc_mvs_simplex_reset(&mvs);
    fcc_actuators_reset(&act_state);

    if (fault_kind == 0u) {
        /* 0-tick NaN/Inf isolation proof */
        uint8_t axis = nondet_u8();
        float bad_val = nondet_float();
        __CPROVER_assume(axis < 4u);
        __CPROVER_assume(!isfinite(bad_val));
        init_healthy_lane(&lane_cmd[fault_lane], base_ail, base_ele, base_rud, base_thr, 0.0f, 0.0f, 0.0f, 0.0f);
        if (axis == 0u) {
            lane_cmd[fault_lane].aileron = bad_val;
        } else if (axis == 1u) {
            lane_cmd[fault_lane].elevator = bad_val;
        } else if (axis == 2u) {
            lane_cmd[fault_lane].rudder = bad_val;
        } else {
            lane_cmd[fault_lane].throttle = bad_val;
        }

        fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);
        fcc_actuators_apply(&act_state, &sensors, &guidance, &voted, 1.0f / 60.0f, &act_out);

        __CPROVER_assert(mvs.lane_healthy[fault_lane] == 0u,
                         "NaN/Inf lane isolated in 0 ticks");
        __CPROVER_assert(mvs.lane_healthy[h0] == 1u && mvs.lane_healthy[h1] == 1u,
                         "Healthy lanes remain healthy");
        __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX,
                         "Transitions to DEGRADED_DUPLEX in 0 ticks");
        __CPROVER_assert(mvs.active_lane != fault_lane,
                         "Active lane is not faulted lane");
        __CPROVER_assert(isfinite(voted.aileron) && isfinite(voted.elevator) &&
                         isfinite(voted.rudder) && isfinite(voted.throttle),
                         "Voted output finite");
        __CPROVER_assert(abs_diff_f(voted.aileron, h_mid_ail) <= 1e-4f &&
                         abs_diff_f(voted.elevator, h_mid_ele) <= 1e-4f,
                         "Voted output never adopts faulted NaN/Inf lane");
        __CPROVER_assert(isfinite(act_out.aileron) && isfinite(act_out.elevator) &&
                         act_out.aileron >= -1.0f && act_out.aileron <= 1.0f &&
                         act_out.elevator >= -1.0f && act_out.elevator <= 1.0f,
                         "Actuator output finite and bounded");
    } else {
        /* Inductive proof over all ticks k in [0, FCC_MVS_TRIP_TICKS - 1] for hardover/freeze:
         *  - For any tick k in [0, 14]: counter advances k -> k+1, healthy lanes stay healthy,
         *    and MVS voted output never adopts the faulted lane.
         *  - On tick k == 14 (15th tick): fault_lane isolates and transitions to DEGRADED_DUPLEX.
         */
        uint8_t k = nondet_u8();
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

        init_healthy_lane(&lane_cmd[fault_lane], base_ail, base_ele, base_rud, base_thr, 0.0f, 0.0f, 0.0f, 0.0f);
        lane_cmd[fault_lane].aileron = f_ail;
        lane_cmd[fault_lane].elevator = f_ele;
        lane_cmd[fault_lane].rudder = f_rud;
        lane_cmd[fault_lane].throttle = f_thr;

        mvs.miscompare_ticks[fault_lane] = k;

        fcc_mvs_simplex_step(&mvs, lane_cmd, &sensors, &guidance, &voted);
        fcc_actuators_apply(&act_state, &sensors, &guidance, &voted, 1.0f / 60.0f, &act_out);

        __CPROVER_assert(mvs.miscompare_ticks[fault_lane] == (uint8_t)(k + 1u),
                         "Miscompare counter strictly advances each faulted tick");
        __CPROVER_assert(mvs.lane_healthy[h0] == 1u && mvs.lane_healthy[h1] == 1u,
                         "Healthy lanes never falsely isolated");
        __CPROVER_assert(mvs.miscompare_ticks[h0] == 0u && mvs.miscompare_ticks[h1] == 0u,
                         "Healthy lanes do not accumulate miscompare ticks");
        __CPROVER_assert(isfinite(voted.aileron) && isfinite(voted.elevator) &&
                         isfinite(voted.rudder) && isfinite(voted.throttle),
                         "Voted output always finite");
        __CPROVER_assert(abs_diff_f(voted.aileron, h_mid_ail) <= 0.05f &&
                         abs_diff_f(voted.elevator, h_mid_ele) <= 0.05f,
                         "MVS never adopts faulted hardover/freeze lane");
        __CPROVER_assert(isfinite(act_out.aileron) && isfinite(act_out.elevator) &&
                         act_out.aileron >= -1.0f && act_out.aileron <= 1.0f &&
                         act_out.elevator >= -1.0f && act_out.elevator <= 1.0f,
                         "Actuator output finite and bounded");

        if (k == (uint8_t)(FCC_MVS_TRIP_TICKS - 1u)) {
            __CPROVER_assert(mvs.lane_healthy[fault_lane] == 0u,
                             "Hardover/freeze lane isolated at tick 15");
            __CPROVER_assert(mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_DEGRADED_DUPLEX,
                             "Transitions to DEGRADED_DUPLEX at tick 15");
            __CPROVER_assert(mvs.active_lane != fault_lane,
                             "Active lane is not faulted lane after isolation");
        }
    }

    return 0;
}
