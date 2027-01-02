#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/fcc_lanes.h"
#include "leftseat/fcc/fcc_spec_constants.h"

static float g_bad_f;

static float pick_float3(float a, float b, float c) {
    uint8_t sel = nondet_u8();
    __CPROVER_assume(sel < 3u);
    if (sel == 0u) { return a; }
    if (sel == 1u) { return b; }
    return c;
}

static float pick_float_or_nonfinite(float a, float b) {
    uint8_t sel = nondet_u8();
    __CPROVER_assume(sel < 3u);
    if (sel == 0u) { return a; }
    if (sel == 1u) { return b; }
    return g_bad_f;
}

static void make_sanitized_sensors(AdahrsVoterOutput_t *s, uint8_t compact) {
    memset(s, 0, sizeof(*s));
    if (compact != 0u) {
        s->ias_kt = (nondet_u8() & 1u) ? 45.0f : 95.0f;
        s->tas_kt = s->ias_kt;
        s->alt_msl_ft = 3500.0f;
        s->vsi_fpm = (nondet_u8() & 1u) ? -500.0f : 500.0f;
        s->pitch_deg = (nondet_u8() & 1u) ? -5.0f : 10.0f;
        s->roll_deg = (nondet_u8() & 1u) ? -25.0f : 25.0f;
        s->heading_true_deg = 180.0f;
        s->normal_g = 1.0f;
        s->flaps_pos_deg = (nondet_u8() & 1u) ? 0.0f : 30.0f;
        s->weight_scale_factor = 1.0f;
    } else {
        s->ias_kt = pick_float3(0.0f, 45.0f, 110.0f);
        s->tas_kt = s->ias_kt;
        s->alt_msl_ft = pick_float3(0.0f, 3500.0f, 15000.0f);
        s->vsi_fpm = pick_float3(-1500.0f, 0.0f, 1500.0f);
        s->pitch_deg = pick_float3(-15.0f, 2.0f, 25.0f);
        s->roll_deg = pick_float3(-55.0f, 0.0f, 55.0f);
        s->heading_true_deg = pick_float3(0.0f, 180.0f, 359.0f);
        s->pitch_rate_dps = pick_float3(-20.0f, 0.0f, 20.0f);
        s->roll_rate_dps = pick_float3(-20.0f, 0.0f, 20.0f);
        s->yaw_rate_dps = pick_float3(-20.0f, 0.0f, 20.0f);
        s->normal_g = pick_float3(-1.0f, 1.0f, 3.0f);
        s->slip_ball_norm = pick_float3(-0.5f, 0.0f, 0.5f);
        s->alpha_deg = pick_float3(-5.0f, 3.0f, 18.0f);
        s->gps_gs_kt = pick_float3(0.0f, 70.0f, 120.0f);
        s->flaps_pos_deg = pick_float3(0.0f, 10.0f, 30.0f);
        s->weight_scale_factor = pick_float3(0.8f, 1.0f, 1.25f);
    }
    s->oat_c = 15.0f;
    s->gps_track_deg = s->heading_true_deg;
    s->discrete_flags = nondet_u32();
    s->partial_panel = nondet_u8() & 1u;
    s->healthy_count = 3u;
    s->channel_healthy_mask = 0x07u;
}

static void make_guidance(FccGuidanceCmd_t *g, uint8_t full_unconstrained) {
    memset(g, 0, sizeof(*g));
    g->lat_mode = nondet_u8();
    g->vert_mode = nondet_u8();
    g->ap_engaged = nondet_u8() & 1u;
    g->esp_enabled = nondet_u8() & 1u;
    g->engine_out = nondet_u8() & 1u;
    g->speed_priority = nondet_u8() & 1u;
    g->partial_panel = nondet_u8() & 1u;
    g->direct_surface_override = nondet_u8() & 1u;
    g->control_mode_manual = nondet_u8() & 1u;
    g->has_target_alt = nondet_u8() & 1u;
    g->has_target_vs = nondet_u8() & 1u;
    g->use_track = nondet_u8() & 1u;
    g->has_rudder_override = nondet_u8() & 1u;
    g->has_track_line = nondet_u8() & 1u;
    g->icing_suspected = nondet_u8() & 1u;
    g->turbulence_mode = nondet_u8() & 1u;

    if (full_unconstrained != 0u) {
        g->target_hdg_deg = pick_float_or_nonfinite(90.0f, 500.0f);
        g->target_bank_deg = pick_float_or_nonfinite(15.0f, -60.0f);
        g->track_line_cross_m = pick_float_or_nonfinite(0.0f, 6000.0f);
        g->track_line_eta_deg = pick_float_or_nonfinite(10.0f, -150.0f);
        g->max_bank_deg = pick_float_or_nonfinite(25.0f, 60.0f);
        g->direct_rudder_override = pick_float_or_nonfinite(0.2f, -2.0f);

        g->target_ias_kt = pick_float_or_nonfinite(75.0f, 200.0f);
        g->target_alt_ft = pick_float_or_nonfinite(5000.0f, -2000.0f);
        g->target_vs_fpm = pick_float_or_nonfinite(500.0f, -4000.0f);
        g->target_pitch_deg = pick_float_or_nonfinite(4.0f, -25.0f);
        g->min_vs_fpm = pick_float_or_nonfinite(-750.0f, 200.0f);
        g->max_vs_fpm = pick_float_or_nonfinite(750.0f, -200.0f);
        g->min_pitch_deg = pick_float_or_nonfinite(-8.0f, 8.0f);
        g->max_pitch_deg = pick_float_or_nonfinite(12.5f, -10.0f);
        g->min_throttle = pick_float_or_nonfinite(0.0f, 0.8f);
        g->max_throttle = pick_float_or_nonfinite(1.0f, 0.2f);

        g->direct_aileron = pick_float_or_nonfinite(0.1f, 2.0f);
        g->direct_elevator = pick_float_or_nonfinite(-0.1f, -2.0f);
        g->direct_rudder = pick_float_or_nonfinite(0.0f, 2.0f);
        g->direct_elevator_trim = pick_float_or_nonfinite(0.0f, -1.5f);
        g->direct_throttle = pick_float_or_nonfinite(0.5f, 1.5f);
    } else {
        g->target_hdg_deg = 180.0f;
        g->target_bank_deg = 15.0f;
        g->max_bank_deg = 25.0f;
        g->target_ias_kt = 75.0f;
        g->target_alt_ft = 3500.0f;
        g->target_vs_fpm = 0.0f;
        g->target_pitch_deg = 2.0f;
        g->min_vs_fpm = -750.0f;
        g->max_vs_fpm = 750.0f;
        g->min_pitch_deg = (nondet_u8() & 1u) ? -8.0f : 2.0f;
        g->max_pitch_deg = 12.5f;
        g->min_throttle = 0.0f;
        g->max_throttle = (nondet_u8() & 1u) ? 1.0f : 0.85f;
    }
}

static float pick_bounded_nondet(float lo, float hi) {
    float v = nondet_float();
    __CPROVER_assume(isfinite(v) && v >= lo && v <= hi);
    return v;
}

static float ref_finite_clamped(float x, float lo, float hi, float fallback) {
    if (!isfinite(x)) { return fallback; }
    if (x < lo) { return lo; }
    if (x > hi) { return hi; }
    return x;
}

static void assert_lane_target_bounded(const FccControlSurfaceTarget_t *t) {
    __CPROVER_assert(t->valid == 1u, "lane target valid");
    __CPROVER_assert(isfinite(t->aileron) && t->aileron >= -1.0f && t->aileron <= 1.0f, "aileron bounded");
    __CPROVER_assert(isfinite(t->elevator) && t->elevator >= -1.0f && t->elevator <= 1.0f, "elevator bounded");
    __CPROVER_assert(isfinite(t->rudder) && t->rudder >= -1.0f && t->rudder <= 1.0f, "rudder bounded");
    __CPROVER_assert(isfinite(t->elevator_trim) && t->elevator_trim >= -1.0f && t->elevator_trim <= 1.0f, "trim bounded");
    __CPROVER_assert(isfinite(t->throttle) && t->throttle >= 0.0f && t->throttle <= 1.0f, "throttle bounded");
    __CPROVER_assert(isfinite(t->pitch_cmd_deg) && t->pitch_cmd_deg >= -45.0f && t->pitch_cmd_deg <= 45.0f, "pitch_cmd bounded");
    __CPROVER_assert(isfinite(t->roll_cmd_deg) && t->roll_cmd_deg >= -60.0f && t->roll_cmd_deg <= 60.0f, "roll_cmd bounded");
    __CPROVER_assert(isfinite(t->vs_cmd_fpm) && t->vs_cmd_fpm >= -4000.0f && t->vs_cmd_fpm <= 4000.0f, "vs_cmd bounded");
    __CPROVER_assert(isfinite(t->effective_target_ias_kt) && t->effective_target_ias_kt >= 0.0f && t->effective_target_ias_kt <= 260.0f, "eff_ias bounded");
}

static void assert_integrators_bounded(const FccLanesState_t *lanes) {
    __CPROVER_assert(isfinite(lanes->a_thr_int) && lanes->a_thr_int >= 0.0f && lanes->a_thr_int <= 1.0f, "a_thr_int finite");
    __CPROVER_assert(isfinite(lanes->a_pitch_int_deg) && lanes->a_pitch_int_deg >= -20.0f && lanes->a_pitch_int_deg <= 25.0f, "a_pitch_int finite");
    __CPROVER_assert(isfinite(lanes->a_ele_trim) && lanes->a_ele_trim >= -0.55f && lanes->a_ele_trim <= 0.55f, "a_ele_trim finite");
    __CPROVER_assert(isfinite(lanes->a_ele_int) && lanes->a_ele_int >= -0.48f && lanes->a_ele_int <= 0.48f, "a_ele_int finite");
    __CPROVER_assert(isfinite(lanes->a_roll_int) && lanes->a_roll_int >= -0.18f && lanes->a_roll_int <= 0.18f, "a_roll_int finite");
    __CPROVER_assert(isfinite(lanes->a_yaw_int) && lanes->a_yaw_int >= -0.22f && lanes->a_yaw_int <= 0.22f, "a_yaw_int finite");
    __CPROVER_assert(isfinite(lanes->a_prev_ias_mps) && isfinite(lanes->a_ias_dot_mps2), "a_ias_dot finite");

    __CPROVER_assert(isfinite(lanes->b_alt_int) && lanes->b_alt_int >= -20.0f && lanes->b_alt_int <= 25.0f, "b_alt_int finite");
    __CPROVER_assert(isfinite(lanes->b_ias_int) && lanes->b_ias_int >= 0.0f && lanes->b_ias_int <= 1.0f, "b_ias_int finite");
    __CPROVER_assert(isfinite(lanes->b_ele_int) && lanes->b_ele_int >= -0.48f && lanes->b_ele_int <= 0.48f, "b_ele_int finite");
    __CPROVER_assert(isfinite(lanes->b_roll_int) && lanes->b_roll_int >= -0.18f && lanes->b_roll_int <= 0.18f, "b_roll_int finite");
    __CPROVER_assert(isfinite(lanes->b_yaw_int) && lanes->b_yaw_int >= -0.22f && lanes->b_yaw_int <= 0.22f, "b_yaw_int finite");
    __CPROVER_assert(isfinite(lanes->b_trim) && lanes->b_trim >= -0.55f && lanes->b_trim <= 0.55f, "b_trim finite");

    __CPROVER_assert(isfinite(lanes->c_pitch_int_deg) && lanes->c_pitch_int_deg >= -20.0f && lanes->c_pitch_int_deg <= 25.0f, "c_pitch_int finite");
    __CPROVER_assert(isfinite(lanes->c_q_int) && lanes->c_q_int >= -0.48f && lanes->c_q_int <= 0.48f, "c_q_int finite");
    __CPROVER_assert(isfinite(lanes->c_p_int) && lanes->c_p_int >= -0.18f && lanes->c_p_int <= 0.18f, "c_p_int finite");
    __CPROVER_assert(isfinite(lanes->c_thr_int) && lanes->c_thr_int >= 0.0f && lanes->c_thr_int <= 1.0f, "c_thr_int finite");
    __CPROVER_assert(isfinite(lanes->c_yaw_int) && lanes->c_yaw_int >= -0.22f && lanes->c_yaw_int <= 0.22f, "c_yaw_int finite");
    __CPROVER_assert(isfinite(lanes->c_trim) && lanes->c_trim >= -0.55f && lanes->c_trim <= 0.55f, "c_trim finite");
}

int main(void) {
    FccLanesState_t lanes;
    AdahrsVoterOutput_t sensors;
    FccGuidanceCmd_t guidance;
    FccFaultInjectionBus_t faults;
    FccControlSurfaceTarget_t out_lanes[MAX_FCC_LANES];
    float fd_pitch = 0.0f;
    float fd_roll = 0.0f;
    uint8_t fd_active = 0u;
    uint8_t i;

    g_bad_f = nondet_float();
    __CPROVER_assume(!isfinite(g_bad_f));
    fcc_lanes_reset(&lanes);
    fcc_fault_injection_bus_init(&faults);

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 0
    {
        /* Scenario 0: NULL safety + Flight Director with unconstrained guidance */
        fcc_lanes_reset(NULL);
        fcc_lanes_reset_fault_state(NULL);
        fcc_compute_flight_director(NULL, NULL, &fd_pitch, &fd_roll, &fd_active);
        __CPROVER_assert(fd_active == 0u && fd_pitch == 0.0f && fd_roll == 0.0f, "FD NULL safe");
        fcc_compute_flight_director(NULL, NULL, NULL, NULL, NULL);
        fcc_lanes_step(NULL, NULL, NULL, NULL, 0.0f, NULL);
        fcc_lanes_step(NULL, NULL, NULL, NULL, 0.0f, out_lanes);
        __CPROVER_assert(out_lanes[0].valid == 0u && out_lanes[1].valid == 0u && out_lanes[2].valid == 0u,
                         "lanes_step NULL safe");

        make_sanitized_sensors(&sensors, 0u);
        make_guidance(&guidance, 1u);

        fcc_compute_flight_director(&sensors, &guidance, &fd_pitch, &fd_roll, &fd_active);
        __CPROVER_assert(isfinite(fd_pitch) && isfinite(fd_roll), "FD outputs always finite");
        if ((sensors.discrete_flags & ADAHRS_DISC_WOW) != 0u) {
            __CPROVER_assert(fd_active == 0u, "FD inhibited on ground (WOW=1)");
        }
        if (fd_active != 0u) {
            float eff_min_p = ref_finite_clamped(guidance.min_pitch_deg, -20.0f, 10.0f, -8.0f);
            float eff_max_p = ref_finite_clamped(guidance.max_pitch_deg, 0.0f, 25.0f, 12.5f);
            float eff_max_b = ref_finite_clamped(guidance.max_bank_deg, 5.0f, 45.0f, 25.0f);
            uint8_t pp = (guidance.partial_panel != 0u || sensors.partial_panel != 0u) ? 1u : 0u;
            if (eff_max_p < eff_min_p) { eff_max_p = eff_min_p; }
            if (pp != 0u && eff_max_b > FCC_PP_MAX_BANK_DEG) { eff_max_b = FCC_PP_MAX_BANK_DEG; }
            __CPROVER_assert(fd_pitch >= eff_min_p && fd_pitch <= eff_max_p, "FD pitch within [min_pitch, max_pitch]");
            __CPROVER_assert(fd_roll >= -eff_max_b && fd_roll <= eff_max_b, "FD roll within [-max_bank, +max_bank]");
        }

        LEFTSEAT_CBMC_COVER_GOAL((sensors.discrete_flags & ADAHRS_DISC_WOW) != 0u && fd_active == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(fd_active == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(fd_active == 1u && (guidance.partial_panel != 0u || sensors.partial_panel != 0u));
        LEFTSEAT_CBMC_COVER_GOAL(fd_active == 1u && guidance.has_track_line != 0u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 1
    {
        /* Scenario 1: Direct/manual bypass + arbitrary dt (0/<0/NaN/+Inf/min/nom/max) + NaN/Inf/inverted guidance */
        float dt = pick_float_or_nonfinite(FCC_DT_NOMINAL_S, -0.5f);
        make_sanitized_sensors(&sensors, 0u);
        make_guidance(&guidance, 1u);
        __CPROVER_assume(guidance.ap_engaged == 0u || guidance.control_mode_manual != 0u || guidance.direct_surface_override != 0u);

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, dt, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }
        LEFTSEAT_CBMC_COVER_GOAL(guidance.control_mode_manual != 0u);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.direct_surface_override != 0u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 2
    {
        /* Scenario 2: AUTO-engaged mode (a_initialized=0/1) + engine_out / underspeed / stall_warn assertions */
        uint8_t init_flag = nondet_u8() & 1u;
        float eff_min_thr;
        float eff_max_thr;
        float eff_min_p;
        uint8_t pp;
        uint8_t stall_warn;
        float stall_cap;
        float stall_cap_a;

        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = (nondet_u8() & 1u) ? 45.0f : 95.0f;
        sensors.tas_kt = sensors.ias_kt;
        sensors.alt_msl_ft = 3500.0f;
        sensors.vsi_fpm = 0.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.partial_panel = 0u;
        sensors.discrete_flags = (nondet_u8() & 1u) ? ADAHRS_DISC_STALL_HORN : 0u;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.engine_out = nondet_u8() & 1u;
        guidance.speed_priority = nondet_u8() & 1u;
        guidance.partial_panel = nondet_u8() & 1u;
        guidance.icing_suspected = nondet_u8() & 1u;
        guidance.turbulence_mode = nondet_u8() & 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = (nondet_u8() & 1u) ? 75.0f : 115.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = (nondet_u8() & 1u) ? -8.0f : 2.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = (nondet_u8() & 1u) ? 1.0f : 0.85f;

        lanes.a_initialized = init_flag;
        lanes.b_initialized = init_flag;
        lanes.c_initialized = init_flag;
        lanes.a_prev_ias_mps = sensors.ias_kt * 0.514444444f;

        eff_min_thr = ref_finite_clamped(guidance.min_throttle, 0.0f, 1.0f, 0.0f);
        eff_max_thr = ref_finite_clamped(guidance.max_throttle, 0.0f, 1.0f, 1.0f);
        eff_min_p = ref_finite_clamped(guidance.min_pitch_deg, -20.0f, 10.0f, -8.0f);
        pp = (guidance.partial_panel != 0u || sensors.partial_panel != 0u) ? 1u : 0u;
        stall_warn = ((sensors.discrete_flags & ADAHRS_DISC_STALL_HORN) != 0u) ? 1u : 0u;
        stall_cap = (pp != 0u) ? 0.0f : 1.0f;
        stall_cap_a = (eff_min_p > stall_cap) ? eff_min_p : stall_cap;
        if (eff_max_thr < eff_min_thr) { eff_max_thr = eff_min_thr; }

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);

        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
            if (guidance.turbulence_mode != 0u) {
                __CPROVER_assert(out_lanes[i].effective_target_ias_kt <= FCC_C172_VA_REF_KIAS + 1e-4f,
                                 "turbulence_mode caps target IAS at Va(w)");
            }
            if (guidance.engine_out != 0u) {
                __CPROVER_assert(out_lanes[i].throttle == 0.0f && out_lanes[i].w_h_zero == 1u,
                                 "engine_out => throttle == 0 && w_h_zero == 1");
            } else if (out_lanes[i].underspeed_active != 0u) {
                __CPROVER_assert(out_lanes[i].throttle == eff_max_thr && out_lanes[i].w_h_zero == 1u,
                                 "underspeed => throttle == eff_max_thr && w_h_zero == 1");
            }
        }
        if (stall_warn != 0u) {
            __CPROVER_assert(out_lanes[0].pitch_cmd_deg <= stall_cap_a,
                             "Lane A stall_warn pitch cap (respecting min_pitch)");
            __CPROVER_assert(out_lanes[1].pitch_cmd_deg <= stall_cap,
                             "Lane B stall_warn pitch cap");
            __CPROVER_assert(out_lanes[2].pitch_cmd_deg <= stall_cap,
                             "Lane C stall_warn pitch cap");
        }

        LEFTSEAT_CBMC_COVER_GOAL(guidance.engine_out != 0u);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.engine_out == 0u && out_lanes[0].underspeed_active != 0u);
        LEFTSEAT_CBMC_COVER_GOAL((sensors.discrete_flags & ADAHRS_DISC_STALL_HORN) != 0u);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.turbulence_mode != 0u && guidance.target_ias_kt > 100.0f);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 3
    {
        /* Scenario 3: All 7 FccLaneFaultMode_t modes + out-of-range enum + reset */
        make_sanitized_sensors(&sensors, 1u);
        sensors.ias_kt = 85.0f;
        sensors.roll_deg = 0.0f;
        sensors.pitch_deg = 2.0f;
        sensors.vsi_fpm = 0.0f;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;
        make_guidance(&guidance, 0u);
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.control_mode_manual = 0u;
        guidance.direct_surface_override = 0u;
        guidance.has_track_line = 0u;
        guidance.partial_panel = 0u;
        sensors.partial_panel = 0u;

        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            faults.lane_fault_mode[i] = nondet_u8();
            faults.lane_fault_param[i] = pick_float_or_nonfinite(0.5f, -0.5f);
        }
        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            if (faults.lane_fault_mode[i] != (uint8_t)FCC_FAULT_NAN_INF) {
                assert_lane_target_bounded(&out_lanes[i]);
            }
        }
        fcc_lanes_reset_fault_state(&lanes);
        assert_integrators_bounded(&lanes);

        LEFTSEAT_CBMC_COVER_GOAL(faults.lane_fault_mode[0] == (uint8_t)FCC_FAULT_HARDOVER_POS);
        LEFTSEAT_CBMC_COVER_GOAL(faults.lane_fault_mode[0] == (uint8_t)FCC_FAULT_NAN_INF);
        LEFTSEAT_CBMC_COVER_GOAL(faults.lane_fault_mode[0] > 6u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 4
    {
        /* Scenario 4: AUTO-engaged (FCC_FAULT_NONE) with L1 has_track_line=1 (sinf/atan2f/tanf). */
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.gps_gs_kt = (nondet_u8() & 1u) ? 45.0f : 110.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_NAV;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.has_track_line = 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = 75.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = -8.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = 1.0f;
        guidance.track_line_cross_m = pick_float_or_nonfinite(-500.0f, 6000.0f);
        guidance.track_line_eta_deg = pick_float_or_nonfinite(-45.0f, 150.0f);

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(guidance.ap_engaged == 1u && guidance.has_track_line == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 5
    {
        /* Scenario 5: AUTO-engaged (FCC_FAULT_NONE) with unconstrained NaN/Inf/inverted longitudinal guidance limits. */
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.gps_gs_kt = 85.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.has_target_alt = nondet_u8() & 1u;
        guidance.has_target_vs = nondet_u8() & 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = pick_float_or_nonfinite(75.0f, 200.0f);
        guidance.target_alt_ft = pick_float_or_nonfinite(5000.0f, -2000.0f);
        guidance.target_vs_fpm = pick_float_or_nonfinite(500.0f, -4000.0f);
        guidance.target_pitch_deg = pick_float_or_nonfinite(4.0f, -25.0f);
        guidance.min_vs_fpm = pick_float_or_nonfinite(-750.0f, 200.0f);
        guidance.max_vs_fpm = pick_float_or_nonfinite(750.0f, -200.0f);
        guidance.min_pitch_deg = pick_float_or_nonfinite(-8.0f, 8.0f);
        guidance.max_pitch_deg = pick_float_or_nonfinite(12.5f, -10.0f);
        guidance.min_throttle = pick_float_or_nonfinite(0.0f, 0.8f);
        guidance.max_throttle = pick_float_or_nonfinite(1.0f, 0.2f);

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(out_lanes[0].valid == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 6
    {
        /* Scenario 6: AUTO-engaged Lane A arbitrary bounded integrator states (a_initialized=0/1). */
        uint8_t init_flag = nondet_u8() & 1u;
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = 75.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = -8.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = 1.0f;

        lanes.a_initialized = init_flag;
        lanes.a_thr_int = pick_bounded_nondet(0.0f, 1.0f);
        lanes.a_pitch_int_deg = pick_bounded_nondet(-20.0f, 25.0f);
        lanes.a_ele_trim = pick_bounded_nondet(-0.55f, 0.55f);
        lanes.a_ele_int = pick_bounded_nondet(-0.48f, 0.48f);
        lanes.a_roll_int = pick_bounded_nondet(-0.18f, 0.18f);
        lanes.a_yaw_int = pick_bounded_nondet(-0.22f, 0.22f);
        lanes.a_prev_ias_mps = pick_bounded_nondet(0.0f, 100.0f);

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(init_flag == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(init_flag == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 7
    {
        /* Scenario 7: AUTO-engaged Lane B & C arbitrary bounded integrator states (b/c_initialized=0/1). */
        uint8_t init_flag = nondet_u8() & 1u;
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = 75.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = -8.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = 1.0f;

        lanes.b_initialized = init_flag;
        lanes.c_initialized = init_flag;
        lanes.b_alt_int = pick_bounded_nondet(-20.0f, 25.0f);
        lanes.b_ias_int = pick_bounded_nondet(0.0f, 1.0f);
        lanes.b_ele_int = pick_bounded_nondet(-0.48f, 0.48f);
        lanes.b_roll_int = pick_bounded_nondet(-0.18f, 0.18f);
        lanes.b_yaw_int = pick_bounded_nondet(-0.22f, 0.22f);
        lanes.b_trim = pick_bounded_nondet(-0.55f, 0.55f);

        lanes.c_pitch_int_deg = pick_bounded_nondet(-20.0f, 25.0f);
        lanes.c_q_int = pick_bounded_nondet(-0.48f, 0.48f);
        lanes.c_p_int = pick_bounded_nondet(-0.18f, 0.18f);
        lanes.c_thr_int = pick_bounded_nondet(0.0f, 1.0f);
        lanes.c_yaw_int = pick_bounded_nondet(-0.22f, 0.22f);
        lanes.c_trim = pick_bounded_nondet(-0.55f, 0.55f);

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(init_flag == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(init_flag == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 8
    {
        /* Scenario 8: AUTO-engaged (FCC_FAULT_NONE) with non-nominal dt (0/<0/NaN/+Inf/boundary). */
        float dt = pick_float_or_nonfinite(0.0f, -0.5f);
        if ((nondet_u8() & 1u) != 0u) {
            dt = pick_float3(0.001f, FCC_DT_NOMINAL_S, 0.5f);
        }
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.gps_gs_kt = 85.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = (uint8_t)GFC_LAT_HDG;
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.target_hdg_deg = 180.0f;
        guidance.max_bank_deg = 25.0f;
        guidance.target_ias_kt = 75.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = -8.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = 1.0f;

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, dt, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(!isfinite(dt) || dt <= 0.0f);
        LEFTSEAT_CBMC_COVER_GOAL(isfinite(dt) && dt > 0.0f);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 9
    {
        /* Scenario 9: AUTO-engaged (FCC_FAULT_NONE) with unconstrained NaN/Inf lateral guidance limits & modes. */
        memset(&sensors, 0, sizeof(sensors));
        sensors.ias_kt = 85.0f;
        sensors.tas_kt = 85.0f;
        sensors.alt_msl_ft = 3500.0f;
        sensors.pitch_deg = 2.0f;
        sensors.roll_deg = 0.0f;
        sensors.heading_true_deg = 180.0f;
        sensors.gps_track_deg = 180.0f;
        sensors.gps_gs_kt = 85.0f;
        sensors.normal_g = 1.0f;
        sensors.oat_c = 15.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.healthy_count = 3u;
        sensors.channel_healthy_mask = 0x07u;
        sensors.discrete_flags = ADAHRS_DISC_VAC_OK;

        memset(&guidance, 0, sizeof(guidance));
        guidance.lat_mode = nondet_u8();
        guidance.vert_mode = (uint8_t)GFC_VERT_ALT;
        guidance.ap_engaged = 1u;
        guidance.use_track = nondet_u8() & 1u;
        guidance.has_rudder_override = nondet_u8() & 1u;
        guidance.target_hdg_deg = pick_float_or_nonfinite(90.0f, 500.0f);
        guidance.target_bank_deg = pick_float_or_nonfinite(15.0f, -60.0f);
        guidance.max_bank_deg = pick_float_or_nonfinite(25.0f, 60.0f);
        guidance.direct_rudder_override = pick_float_or_nonfinite(0.2f, -2.0f);
        guidance.target_ias_kt = 75.0f;
        guidance.target_alt_ft = 3500.0f;
        guidance.min_vs_fpm = -750.0f;
        guidance.max_vs_fpm = 750.0f;
        guidance.min_pitch_deg = -8.0f;
        guidance.max_pitch_deg = 12.5f;
        guidance.min_throttle = 0.0f;
        guidance.max_throttle = 1.0f;

        fcc_lanes_step(&lanes, &sensors, &guidance, &faults, FCC_DT_NOMINAL_S, out_lanes);
        assert_integrators_bounded(&lanes);
        for (i = 0u; i < (uint8_t)MAX_FCC_LANES; ++i) {
            assert_lane_target_bounded(&out_lanes[i]);
        }

        LEFTSEAT_CBMC_COVER_GOAL(guidance.has_rudder_override == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.lat_mode == (uint8_t)GFC_LAT_ROL);
    }
#endif

    return 0;
}
