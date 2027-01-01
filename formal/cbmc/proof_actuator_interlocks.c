#include <math.h>
#include <stddef.h>
#include <stdint.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_spec_constants.h"

static float abs_f(float x) {
    return (x < 0.0f) ? -x : x;
}

static void make_nondet_sensors(AdahrsVoterOutput_t *s) {
    s->ias_kt = nondet_float();
    s->tas_kt = nondet_float();
    s->alt_msl_ft = nondet_float();
    s->vsi_fpm = nondet_float();
    s->pitch_deg = nondet_float();
    s->roll_deg = nondet_float();
    s->heading_true_deg = nondet_float();
    s->pitch_rate_dps = nondet_float();
    s->roll_rate_dps = nondet_float();
    s->yaw_rate_dps = nondet_float();
    s->normal_g = nondet_float();
    s->slip_ball_norm = nondet_float();
    s->alpha_deg = nondet_float();
    s->oat_c = nondet_float();
    s->flaps_pos_deg = nondet_float();
    s->weight_scale_factor = nondet_float();
    s->discrete_flags = nondet_u32();
}

static void make_nondet_guidance(FccGuidanceCmd_t *g, uint8_t manual_mode) {
    fcc_guidance_cmd_init(g);
    g->control_mode_manual = manual_mode ? 1u : 0u;
    g->direct_surface_override = manual_mode ? nondet_u8() : 0u;
    g->esp_enabled = nondet_u8() & 1u;
    g->starter_crank = nondet_u8() & 1u;
    g->avionics_master = nondet_u8() & 1u;
    g->pitot_heat = nondet_u8() & 1u;
    g->icing_suspected = nondet_u8() & 1u;
    g->turbulence_mode = nondet_u8() & 1u;
    g->master_bat = nondet_u8() & 1u;
    g->master_alt = nondet_u8() & 1u;
    g->magneto_switch = nondet_u8();
    g->fuel_selector = nondet_u8();
    g->flaps_detent_deg = nondet_u8();
    g->squawk_code = nondet_u16();
    g->direct_aileron = nondet_float();
    g->direct_elevator = nondet_float();
    g->direct_rudder = nondet_float();
    g->direct_elevator_trim = nondet_float();
    g->direct_throttle = nondet_float();
    g->mixture = nondet_float();
    g->left_brake = nondet_float();
    g->right_brake = nondet_float();
    g->kollsman_inhg = nondet_float();
    g->com_freq_mhz = nondet_float();
    g->nav_freq_mhz = nondet_float();
    g->obs_deg = nondet_float();
    g->dg_sync_heading_deg = nondet_float();
}

static void make_nondet_target(FccControlSurfaceTarget_t *t) {
    t->aileron = nondet_float();
    t->elevator = nondet_float();
    t->rudder = nondet_float();
    t->elevator_trim = nondet_float();
    t->throttle = nondet_float();
    t->pitch_cmd_deg = nondet_float();
    t->roll_cmd_deg = nondet_float();
    t->vs_cmd_fpm = nondet_float();
    t->effective_target_ias_kt = nondet_float();
    t->underspeed_active = nondet_u8() & 1u;
    t->w_h_zero = nondet_u8() & 1u;
    t->valid = 1u;
}

static void check_interlocks(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const CockpitActuatorBus_t *out
) {
    __CPROVER_assert(isfinite(out->aileron) && out->aileron >= -1.0f && out->aileron <= 1.0f,
                     "aileron finite and bounded [-1,1]");
    __CPROVER_assert(isfinite(out->elevator) && out->elevator >= -1.0f && out->elevator <= 1.0f,
                     "elevator finite and bounded [-1,1]");
    __CPROVER_assert(isfinite(out->rudder) && out->rudder >= -1.0f && out->rudder <= 1.0f,
                     "rudder finite and bounded [-1,1]");
    __CPROVER_assert(isfinite(out->elevator_trim) && out->elevator_trim >= -1.0f && out->elevator_trim <= 1.0f,
                     "elevator_trim finite and bounded [-1,1]");
    __CPROVER_assert(isfinite(out->throttle) && out->throttle >= 0.0f && out->throttle <= 1.0f,
                     "throttle finite and bounded [0,1]");
    __CPROVER_assert(isfinite(out->mixture) && out->mixture >= 0.0f && out->mixture <= 1.0f,
                     "mixture finite and bounded [0,1]");
    __CPROVER_assert(isfinite(out->left_brake) && out->left_brake >= 0.0f && out->left_brake <= 1.0f,
                     "left_brake finite and bounded [0,1]");
    __CPROVER_assert(isfinite(out->right_brake) && out->right_brake >= 0.0f && out->right_brake <= 1.0f,
                     "right_brake finite and bounded [0,1]");
    __CPROVER_assert(isfinite(out->kollsman_inhg) && out->kollsman_inhg >= 28.00f && out->kollsman_inhg <= 31.00f,
                     "kollsman finite and bounded");
    __CPROVER_assert(isfinite(out->com_freq_mhz) && out->com_freq_mhz >= 118.00f && out->com_freq_mhz <= 136.975f,
                     "com_freq finite and bounded");
    __CPROVER_assert(isfinite(out->nav_freq_mhz) && out->nav_freq_mhz >= 108.00f && out->nav_freq_mhz <= 117.95f,
                     "nav_freq finite and bounded");
    __CPROVER_assert(isfinite(out->obs_deg) && out->obs_deg >= 0.0f && out->obs_deg <= 360.0f,
                     "obs_deg finite and wrapped");
    __CPROVER_assert(isfinite(out->dg_sync_heading_deg) && out->dg_sync_heading_deg >= 0.0f && out->dg_sync_heading_deg <= 360.0f,
                     "dg_sync_heading_deg finite and wrapped");

    __CPROVER_assert(
        out->flaps_detent_deg == 0u || out->flaps_detent_deg == 10u ||
        out->flaps_detent_deg == 20u || out->flaps_detent_deg == 30u,
        "valid mechanical flap detent");

    if (guidance->starter_crank != 0u ||
        guidance->magneto_switch == (uint8_t)MAG_START ||
        (sensors->discrete_flags & ADAHRS_DISC_STARTER_CRANK) != 0u) {
        __CPROVER_assert(out->avionics_master == 0u && out->starter_crank_lockout == 1u,
                         "starter_crank => !avionics_master");
    }

    if (!isfinite(sensors->ias_kt) || sensors->ias_kt > FCC_VFE_10_KIAS) {
        __CPROVER_assert(out->flaps_detent_deg == 0u, "ias > 110 or nonfinite => flaps == 0");
    } else if (sensors->ias_kt > FCC_VFE_FULL_KIAS) {
        __CPROVER_assert(out->flaps_detent_deg <= 10u, "ias > 85 => flaps <= 10");
    }

    if ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u ||
        guidance->icing_suspected != 0u) {
        __CPROVER_assert(out->flaps_detent_deg <= (uint8_t)FCC_ICE_MAX_FLAPS_DEG,
                         "ice_active => POH tailplane-ice flap lockout <= 10 deg");
    }

    if ((sensors->discrete_flags & ADAHRS_DISC_WOW) == 0u &&
        guidance->starter_crank == 0u &&
        guidance->magneto_switch != (uint8_t)MAG_START &&
        (sensors->discrete_flags & ADAHRS_DISC_STARTER_CRANK) == 0u &&
        ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u || guidance->icing_suspected != 0u) &&
        isfinite(sensors->oat_c) &&
        sensors->oat_c >= -ADAHRS_OAT_ABS_MAX_C &&
        sensors->oat_c <= FCC_PITOT_HEAT_AUTO_OAT_C) {
        __CPROVER_assert(out->pitot_heat == 1u, "airborne cold icing => auto pitot_heat == 1");
    }

    if (isfinite(sensors->normal_g) && sensors->normal_g >= FCC_G_LIM_POS) {
        __CPROVER_assert(out->elevator <= 0.0f, "normal_g >= 3.5 => elevator <= 0");
    }
    if (isfinite(sensors->normal_g) && sensors->normal_g <= FCC_G_LIM_NEG) {
        __CPROVER_assert(out->elevator >= 0.0f, "normal_g <= -1.2 => elevator >= 0");
    }
}

int main(void) {
    uint8_t scenario = nondet_u8();
    __CPROVER_assume(scenario < 3u);

    fcc_actuators_reset(NULL);
    fcc_actuators_apply(NULL, NULL, NULL, NULL, 0.0f, NULL);

    if (scenario == 0u) {
        /* Scenario 0: Universal interlocks across arbitrary AUTO / MANUAL inputs */
        FccActuatorState_t act_state;
        AdahrsVoterOutput_t sensors;
        FccGuidanceCmd_t guidance;
        FccControlSurfaceTarget_t auto_target;
        CockpitActuatorBus_t out;
        float dt = nondet_float();
        uint8_t manual_mode = nondet_u8() & 1u;

        fcc_actuators_reset(&act_state);
        act_state.initialized = nondet_u8() & 1u;
        act_state.prev_aileron = nondet_float();
        act_state.prev_elevator = nondet_float();
        act_state.prev_rudder = nondet_float();
        act_state.prev_elevator_trim = nondet_float();

        make_nondet_sensors(&sensors);
        make_nondet_guidance(&guidance, manual_mode);
        make_nondet_target(&auto_target);

        fcc_actuators_apply(&act_state, &sensors, &guidance, &auto_target, dt, &out);
        check_interlocks(&sensors, &guidance, &out);

        LEFTSEAT_CBMC_COVER_GOAL(manual_mode == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(manual_mode == 1u && out.esp_currently_intervening == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(out.starter_crank_lockout == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(out.flaps_detent_deg == 10u && isfinite(sensors.ias_kt) && sensors.ias_kt > FCC_VFE_FULL_KIAS);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.icing_suspected == 1u && guidance.flaps_detent_deg >= 20u &&
                                 isfinite(sensors.ias_kt) && sensors.ias_kt <= FCC_VFE_FULL_KIAS &&
                                 out.flaps_detent_deg == 10u);
        LEFTSEAT_CBMC_COVER_GOAL(guidance.pitot_heat == 0u && out.pitot_heat == 1u);
    } else if (scenario == 1u) {
        /* Scenario 1: ESP restoring direction & combined <= 0.35 authority cap under simultaneous roll+pitch+speed excursions */
        FccActuatorState_t act_state;
        AdahrsVoterOutput_t sensors = {0};
        FccGuidanceCmd_t guidance;
        FccControlSurfaceTarget_t auto_target = {0};
        CockpitActuatorBus_t out;
        float base_ail = nondet_float();
        float base_ele = nondet_float();
        float roll_deg = nondet_float();
        float pitch_deg = nondet_float();
        float ias_kt = nondet_float();
        uint8_t branch = nondet_u8() & 1u;

        __CPROVER_assume(isfinite(base_ail) && base_ail >= -0.50f && base_ail <= 0.50f);
        __CPROVER_assume(isfinite(base_ele) && base_ele >= -0.50f && base_ele <= 0.50f);
        __CPROVER_assume(isfinite(roll_deg) && roll_deg >= -180.0f && roll_deg <= 180.0f);
        __CPROVER_assume(isfinite(pitch_deg) && pitch_deg >= -90.0f && pitch_deg <= 90.0f);
        __CPROVER_assume(isfinite(ias_kt) && ias_kt >= 0.0f && ias_kt <= 220.0f);

        if (branch == 0u) {
            /* Simultaneous positive overbank (> +45) + nose-up overpitch (> +20) + underspeed (< esp_vmin) */
            __CPROVER_assume(roll_deg > FCC_ESP_MAX_BANK_DEG);
            __CPROVER_assume(pitch_deg > FCC_ESP_MAX_PITCH_DEG);
            __CPROVER_assume(ias_kt < 45.0f);
        } else {
            /* Simultaneous negative overbank (< -45) + nose-down overpitch (< -15) + overspeed (> 145) */
            __CPROVER_assume(roll_deg < -FCC_ESP_MAX_BANK_DEG);
            __CPROVER_assume(pitch_deg < FCC_ESP_MIN_PITCH_DEG);
            __CPROVER_assume(ias_kt > FCC_ESP_VMAX_KIAS);
        }

        sensors.ias_kt = ias_kt;
        sensors.roll_deg = roll_deg;
        sensors.pitch_deg = pitch_deg;
        sensors.normal_g = 1.0f;
        sensors.flaps_pos_deg = 0.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.discrete_flags = 0u; /* WOW == 0 */

        fcc_guidance_cmd_init(&guidance);
        guidance.control_mode_manual = 1u;
        guidance.esp_enabled = 1u;
        guidance.direct_aileron = base_ail;
        guidance.direct_elevator = base_ele;

        fcc_actuators_reset(&act_state); /* initialized = 0 -> isolates ESP authority from rate-limiter */

        fcc_actuators_apply(&act_state, &sensors, &guidance, &auto_target, FCC_DT_NOMINAL_S, &out);

        __CPROVER_assert(out.esp_currently_intervening == 1u, "ESP intervenes on envelope excursion");
        __CPROVER_assert(abs_f(out.aileron - base_ail) <= FCC_ESP_MAX_AUTHORITY + 1e-5f,
                         "ESP roll authority capped at <= 0.35");
        __CPROVER_assert(abs_f(out.elevator - base_ele) <= FCC_ESP_MAX_AUTHORITY + 1e-5f,
                         "ESP combined pitch+speed authority capped at <= 0.35");
        if (branch == 0u) {
            __CPROVER_assert(out.aileron <= base_ail && out.elevator <= base_ele,
                             "ESP nudges roll left and pitch down on positive overbank + pitch-up + underspeed");
        } else {
            __CPROVER_assert(out.aileron >= base_ail && out.elevator >= base_ele,
                             "ESP nudges roll right and pitch up on negative overbank + nose-down + overspeed");
        }
        LEFTSEAT_CBMC_COVER_GOAL(branch == 0u && out.esp_currently_intervening == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(branch == 1u && out.esp_currently_intervening == 1u);
    } else {
        /* Scenario 2: qbar rate-limit monotonicity: ias_2 > ias_1 > FCC_QBAR_REF_KIAS => max_step_2 <= max_step_1 */
        FccActuatorState_t s1;
        FccActuatorState_t s2;
        AdahrsVoterOutput_t sens1 = {0};
        AdahrsVoterOutput_t sens2 = {0};
        FccGuidanceCmd_t guidance;
        FccControlSurfaceTarget_t target = {0};
        CockpitActuatorBus_t out1;
        CockpitActuatorBus_t out2;
        uint8_t ref_idx = nondet_u8();
        float ias1;
        float ias2 = nondet_float();
        float dt = FCC_DT_NOMINAL_S;

        __CPROVER_assume(ref_idx < 4u);
        ias1 = (ref_idx == 0u) ? 75.0f : ((ref_idx == 1u) ? 95.0f : ((ref_idx == 2u) ? 120.0f : 150.0f));
        __CPROVER_assume(isfinite(ias2) && ias2 > ias1 && ias2 <= 260.0f);

        fcc_actuators_reset(&s1);
        s1.initialized = 1u;
        s1.prev_aileron = 0.0f;
        s2 = s1;

        sens1.ias_kt = ias1;
        sens1.normal_g = 1.0f;
        sens1.weight_scale_factor = 1.0f;
        sens2 = sens1;
        sens2.ias_kt = ias2;

        fcc_guidance_cmd_init(&guidance);
        guidance.control_mode_manual = 1u;
        guidance.esp_enabled = 0u;
        guidance.direct_aileron = 1.0f;

        fcc_actuators_apply(&s1, &sens1, &guidance, &target, dt, &out1);
        fcc_actuators_apply(&s2, &sens2, &guidance, &target, dt, &out2);

        __CPROVER_assert(out2.aileron <= out1.aileron,
                         "qbar rate limit monotonically tightens as IAS increases above V_q0");
        LEFTSEAT_CBMC_COVER_GOAL(out2.aileron < out1.aileron);
    }

    return 0;
}
