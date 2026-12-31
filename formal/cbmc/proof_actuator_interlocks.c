#include <math.h>
#include <stdint.h>

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/fcc/fcc_actuators.h"

#ifdef __CPROVER__
extern uint8_t nondet_u8(void);
extern uint16_t nondet_u16(void);
extern uint32_t nondet_u32(void);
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
static uint16_t nondet_u16(void) { return 0u; }
static uint32_t nondet_u32(void) { return 0u; }
static float nondet_float(void) { return 0.0f; }
#endif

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

    if (!isfinite(sensors->ias_kt) || sensors->ias_kt > 110.0f) {
        __CPROVER_assert(out->flaps_detent_deg == 0u, "ias > 110 or nonfinite => flaps == 0");
    } else if (sensors->ias_kt > 85.0f) {
        __CPROVER_assert(out->flaps_detent_deg <= 10u, "ias > 85 => flaps <= 10");
    }

    if (isfinite(sensors->normal_g) && sensors->normal_g >= 3.50f) {
        __CPROVER_assert(out->elevator <= 0.0f, "normal_g >= 3.5 => elevator <= 0");
    }
    if (isfinite(sensors->normal_g) && sensors->normal_g <= -1.20f) {
        __CPROVER_assert(out->elevator >= 0.0f, "normal_g <= -1.2 => elevator >= 0");
    }
}

int main(void) {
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

    return 0;
}
