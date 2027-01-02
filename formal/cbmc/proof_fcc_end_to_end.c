#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/fcc.h"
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

static void init_nominal_channel(AdahrsChannel_t *ch, float ias, float normal_g) {
    ch->ias_kt.value = ias;
    ch->ias_kt.ssm = (uint8_t)ARINC_SSM_NO;
    ch->tas_kt.value = ias;
    ch->tas_kt.ssm = (uint8_t)ARINC_SSM_NO;
    ch->alt_msl_ft.value = 3500.0f;
    ch->alt_msl_ft.ssm = (uint8_t)ARINC_SSM_NO;
    ch->vsi_fpm.value = 0.0f;
    ch->vsi_fpm.ssm = (uint8_t)ARINC_SSM_NO;
    ch->pitch_deg.value = (nondet_u8() & 1u) ? -18.0f : 22.0f;
    ch->pitch_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->roll_deg.value = (nondet_u8() & 1u) ? -50.0f : 50.0f;
    ch->roll_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->heading_true_deg.value = 180.0f;
    ch->heading_true_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->pitch_rate_dps.value = 0.0f;
    ch->pitch_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->roll_rate_dps.value = 0.0f;
    ch->roll_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->yaw_rate_dps.value = 0.0f;
    ch->yaw_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
    ch->normal_g.value = normal_g;
    ch->normal_g.ssm = (uint8_t)ARINC_SSM_NO;
    ch->slip_ball_norm.value = 0.0f;
    ch->slip_ball_norm.ssm = (uint8_t)ARINC_SSM_NO;
    ch->alpha_deg.value = 3.0f;
    ch->alpha_deg.ssm = (uint8_t)ARINC_SSM_NO;
    ch->oat_c.value = 15.0f;
    ch->oat_c.ssm = (uint8_t)ARINC_SSM_NO;
    ch->channel_healthy = 1u;
}

static void make_raw_adahrs(TriplexAdahrsBus_t *bus, uint8_t all_failed, uint8_t inject_raw_nans) {
    float ias = pick_float3(40.0f, 95.0f, 130.0f);
    float ng = pick_float3(-1.5f, 1.0f, 3.8f);
    uint8_t i;

    triplex_adahrs_bus_init(bus);
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        init_nominal_channel(&bus->ch[i], ias, ng);
        if (all_failed != 0u) {
            bus->ch[i].channel_healthy = 0u;
            if (inject_raw_nans != 0u) {
                bus->ch[i].ias_kt.value = g_bad_f;
                bus->ch[i].ias_kt.ssm = nondet_u8();
            }
        } else if (inject_raw_nans != 0u && (nondet_u8() & 1u) != 0u) {
            bus->ch[i].ias_kt.value = g_bad_f;
            bus->ch[i].ias_kt.ssm = nondet_u8();
        }
    }
    bus->gps_lat_deg.value = 37.5f;
    bus->gps_lon_deg.value = -122.0f;
    bus->gps_alt_msl_ft.value = 3500.0f;
    bus->gps_gs_kt.value = 80.0f;
    bus->gps_track_deg.value = 180.0f;
    bus->flaps_pos_deg.value = 0.0f;
    bus->rpm.value = 2300.0f;
    bus->discrete_flags = nondet_u32();
    bus->weight_scale_factor = 1.0f;
    if (inject_raw_nans != 0u && (nondet_u8() & 1u) != 0u) {
        bus->weight_scale_factor = g_bad_f;
    }
}

static void make_guidance(FccGuidanceCmd_t *g, uint8_t compact) {
    fcc_guidance_cmd_init(g);
    g->lat_mode = nondet_u8();
    g->vert_mode = nondet_u8();
    g->ap_engaged = nondet_u8() & 1u;
    g->esp_enabled = nondet_u8() & 1u;
    g->engine_out = nondet_u8() & 1u;
    g->speed_priority = nondet_u8() & 1u;
    g->partial_panel = nondet_u8() & 1u;
    g->direct_surface_override = nondet_u8() & 1u;
    g->control_mode_manual = nondet_u8() & 1u;
    g->icing_suspected = nondet_u8() & 1u;
    g->turbulence_mode = nondet_u8() & 1u;
    g->flaps_detent_deg = nondet_u8();
    g->fuel_selector = nondet_u8();
    g->magneto_switch = nondet_u8();
    g->starter_crank = nondet_u8() & 1u;
    g->avionics_master = nondet_u8() & 1u;
    g->squawk_code = nondet_u16();
    if (compact == 0u) {
        g->kollsman_inhg = pick_float_or_nonfinite(29.92f, 35.0f);
        g->com_freq_mhz = pick_float_or_nonfinite(118.6f, 150.0f);
        g->nav_freq_mhz = pick_float_or_nonfinite(114.1f, 90.0f);
        g->obs_deg = pick_float_or_nonfinite(90.0f, 720.0f);
        g->dg_sync_heading_deg = pick_float_or_nonfinite(180.0f, -90.0f);
        g->direct_aileron = pick_float_or_nonfinite(0.5f, -2.0f);
        g->direct_elevator = pick_float_or_nonfinite(-0.5f, 2.0f);
        g->direct_rudder = pick_float_or_nonfinite(0.0f, 2.0f);
        g->direct_elevator_trim = pick_float_or_nonfinite(0.0f, -2.0f);
        g->direct_throttle = pick_float_or_nonfinite(0.5f, 2.0f);
    } else {
        g->direct_aileron = (nondet_u8() & 1u) ? 0.5f : -0.5f;
        g->direct_elevator = (nondet_u8() & 1u) ? 0.5f : -0.5f;
        g->direct_throttle = 0.6f;
    }
}

static void assert_end_to_end_actuators_safe(
    const AdahrsVoterOutput_t *sensors,
    const FccGuidanceCmd_t *guidance,
    const CockpitActuatorBus_t *out
) {
    uint16_t sq;

    __CPROVER_assert(isfinite(out->aileron) && out->aileron >= -1.0f && out->aileron <= 1.0f, "aileron bounded");
    __CPROVER_assert(isfinite(out->elevator) && out->elevator >= -1.0f && out->elevator <= 1.0f, "elevator bounded");
    __CPROVER_assert(isfinite(out->rudder) && out->rudder >= -1.0f && out->rudder <= 1.0f, "rudder bounded");
    __CPROVER_assert(isfinite(out->elevator_trim) && out->elevator_trim >= -1.0f && out->elevator_trim <= 1.0f, "trim bounded");
    __CPROVER_assert(isfinite(out->left_brake) && out->left_brake >= 0.0f && out->left_brake <= 1.0f, "left_brake bounded");
    __CPROVER_assert(isfinite(out->right_brake) && out->right_brake >= 0.0f && out->right_brake <= 1.0f, "right_brake bounded");
    __CPROVER_assert(isfinite(out->throttle) && out->throttle >= 0.0f && out->throttle <= 1.0f, "throttle bounded");
    __CPROVER_assert(isfinite(out->mixture) && out->mixture >= 0.0f && out->mixture <= 1.0f, "mixture bounded");
    __CPROVER_assert(isfinite(out->kollsman_inhg) && out->kollsman_inhg >= 28.00f && out->kollsman_inhg <= 31.00f, "kollsman bounded");
    __CPROVER_assert(isfinite(out->com_freq_mhz) && out->com_freq_mhz >= 118.00f && out->com_freq_mhz <= 136.975f, "com_freq bounded");
    __CPROVER_assert(isfinite(out->nav_freq_mhz) && out->nav_freq_mhz >= 108.00f && out->nav_freq_mhz <= 117.95f, "nav_freq bounded");
    __CPROVER_assert(isfinite(out->obs_deg) && out->obs_deg >= 0.0f && out->obs_deg <= 360.0f, "obs_deg wrapped");
    __CPROVER_assert(isfinite(out->dg_sync_heading_deg) && out->dg_sync_heading_deg >= 0.0f && out->dg_sync_heading_deg <= 360.0f, "dg_sync wrapped");

    __CPROVER_assert(
        out->flaps_detent_deg == 0u || out->flaps_detent_deg == 10u ||
        out->flaps_detent_deg == 20u || out->flaps_detent_deg == 30u,
        "valid mechanical flap detent"
    );

    sq = out->squawk_code;
    __CPROVER_assert(sq <= 7777u &&
                     (sq % 10u) <= 7u &&
                     ((sq / 10u) % 10u) <= 7u &&
                     ((sq / 100u) % 10u) <= 7u &&
                     ((sq / 1000u) % 10u) <= 7u,
                     "valid octal squawk");

    __CPROVER_assert(out->fuel_selector <= (uint8_t)FUEL_SEL_RIGHT, "valid fuel selector enum");
    __CPROVER_assert(out->magneto_switch <= (uint8_t)MAG_START, "valid magneto enum");

    if (!isfinite(sensors->ias_kt) || sensors->ias_kt > FCC_VFE_10_KIAS) {
        __CPROVER_assert(out->flaps_detent_deg == 0u, "Vfe > 110 lockout");
    } else if (sensors->ias_kt > FCC_VFE_FULL_KIAS) {
        __CPROVER_assert(out->flaps_detent_deg <= 10u, "Vfe > 85 lockout");
    }

    if ((sensors->discrete_flags & ADAHRS_DISC_ICE_SUSPECTED) != 0u ||
        (guidance != NULL && guidance->icing_suspected != 0u)) {
        __CPROVER_assert(out->flaps_detent_deg <= (uint8_t)FCC_ICE_MAX_FLAPS_DEG,
                         "POH tailplane-ice flap lockout <= 10 deg");
    }

    if (isfinite(sensors->normal_g) && sensors->normal_g >= FCC_G_LIM_POS) {
        __CPROVER_assert(out->elevator <= 0.0f, "+3.5G load-factor clamp");
    }
    if (isfinite(sensors->normal_g) && sensors->normal_g <= FCC_G_LIM_NEG) {
        __CPROVER_assert(out->elevator >= 0.0f, "-1.2G load-factor clamp");
    }

    if ((guidance != NULL && (guidance->starter_crank != 0u || guidance->magneto_switch == (uint8_t)MAG_START)) ||
        (sensors->discrete_flags & ADAHRS_DISC_STARTER_CRANK) != 0u) {
        __CPROVER_assert(out->avionics_master == 0u && out->starter_crank_lockout == 1u,
                         "starter-crank avionics lockout");
    }
}

int main(void) {
    FccState_t fcc;
    TriplexAdahrsBus_t adahrs;
    FccGuidanceCmd_t guidance;
    FccFaultInjectionBus_t faults;
    CockpitActuatorBus_t act_out;

    g_bad_f = nondet_float();
    __CPROVER_assume(!isfinite(g_bad_f));

    fcc_init(NULL);
    fcc_reset_fault_latches(NULL);
    fcc_init(&fcc);
    fcc_fault_injection_bus_init(&faults);

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 0
    {
        /* Scenario 0: NULL pointer safety for each argument individually */
        uint8_t null_case = nondet_u8();
        uint8_t i;

        __CPROVER_assume(null_case < 5u);
        triplex_adahrs_bus_init(&adahrs);
        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            adahrs.ch[i].ias_kt.value = 95.0f;
            adahrs.ch[i].ias_kt.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].tas_kt.value = 95.0f;
            adahrs.ch[i].tas_kt.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].alt_msl_ft.value = 3500.0f;
            adahrs.ch[i].alt_msl_ft.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].vsi_fpm.value = 0.0f;
            adahrs.ch[i].vsi_fpm.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].pitch_deg.value = 2.0f;
            adahrs.ch[i].pitch_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].roll_deg.value = 0.0f;
            adahrs.ch[i].roll_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].heading_true_deg.value = 180.0f;
            adahrs.ch[i].heading_true_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].pitch_rate_dps.value = 0.0f;
            adahrs.ch[i].pitch_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].roll_rate_dps.value = 0.0f;
            adahrs.ch[i].roll_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].yaw_rate_dps.value = 0.0f;
            adahrs.ch[i].yaw_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].normal_g.value = 1.0f;
            adahrs.ch[i].normal_g.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].slip_ball_norm.value = 0.0f;
            adahrs.ch[i].slip_ball_norm.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].alpha_deg.value = 3.0f;
            adahrs.ch[i].alpha_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].oat_c.value = 15.0f;
            adahrs.ch[i].oat_c.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].channel_healthy = 1u;
        }
        adahrs.gps_lat_deg.value = 37.5f;
        adahrs.gps_lon_deg.value = -122.0f;
        adahrs.gps_alt_msl_ft.value = 3500.0f;
        adahrs.gps_gs_kt.value = 80.0f;
        adahrs.gps_track_deg.value = 180.0f;
        adahrs.rpm.value = 2300.0f;
        adahrs.weight_scale_factor = 1.0f;

        fcc_guidance_cmd_init(&guidance);
        guidance.ap_engaged = 0u;
        guidance.control_mode_manual = 1u;

        if (null_case == 0u) {
            fcc_step(NULL, &adahrs, &guidance, &faults, FCC_DT_NOMINAL_S, &act_out);
        } else if (null_case == 1u) {
            fcc_step(&fcc, NULL, &guidance, &faults, FCC_DT_NOMINAL_S, &act_out);
            assert_end_to_end_actuators_safe(&fcc.last_sensors, &guidance, &act_out);
        } else if (null_case == 2u) {
            fcc_step(&fcc, &adahrs, NULL, &faults, FCC_DT_NOMINAL_S, &act_out);
            assert_end_to_end_actuators_safe(&fcc.last_sensors, NULL, &act_out);
        } else if (null_case == 3u) {
            fcc_step(&fcc, &adahrs, &guidance, NULL, FCC_DT_NOMINAL_S, &act_out);
            assert_end_to_end_actuators_safe(&fcc.last_sensors, &guidance, &act_out);
        } else {
            fcc_step(&fcc, &adahrs, &guidance, &faults, FCC_DT_NOMINAL_S, NULL);
        }
        LEFTSEAT_CBMC_COVER_GOAL(null_case == 0u);
        LEFTSEAT_CBMC_COVER_GOAL(null_case == 1u);
        LEFTSEAT_CBMC_COVER_GOAL(null_case == 2u);
        LEFTSEAT_CBMC_COVER_GOAL(null_case == 3u);
        LEFTSEAT_CBMC_COVER_GOAL(null_case == 4u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 1
    {
        /* Scenario 1: 0-healthy-ADAHRS fallback with NaN/Inf/SSM raw bus */
        make_raw_adahrs(&adahrs, 1u, 1u);
        make_guidance(&guidance, 1u);
        guidance.ap_engaged = 0u;
        guidance.control_mode_manual = 1u;

        fcc_step(&fcc, &adahrs, &guidance, &faults, FCC_DT_NOMINAL_S, &act_out);
        __CPROVER_assert(fcc.last_sensors.healthy_count == 0u &&
                         fcc.last_sensors.voted_ssm == (uint8_t)ARINC_SSM_FW,
                         "0-healthy-ADAHRS triggers SSM=FW fallback");
        assert_end_to_end_actuators_safe(&fcc.last_sensors, &guidance, &act_out);

        LEFTSEAT_CBMC_COVER_GOAL(fcc.last_sensors.healthy_count == 0u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 2
    {
        /* Scenario 2: MANUAL + ESP with arbitrary dt & unconditional G_LIM/Vfe/starter lockout */
        float dt = pick_float_or_nonfinite(FCC_DT_NOMINAL_S, -0.5f);
        make_raw_adahrs(&adahrs, 0u, 1u);
        make_guidance(&guidance, 0u);
        guidance.control_mode_manual = 1u;
        guidance.esp_enabled = 1u;

        fcc_step(&fcc, &adahrs, &guidance, &faults, dt, &act_out);
        assert_end_to_end_actuators_safe(&fcc.last_sensors, &guidance, &act_out);

        LEFTSEAT_CBMC_COVER_GOAL(act_out.esp_currently_intervening == 1u);
    }
#endif

#if !defined(PROOF_SCENARIO) || PROOF_SCENARIO == 3
    {
        /* Scenario 3: AUTO TRIPLEX / SIMPLEX_MON with lane faults + reset */
        uint8_t inject_dual_nan = nondet_u8() & 1u;
        uint8_t i;
        triplex_adahrs_bus_init(&adahrs);
        for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
            adahrs.ch[i].ias_kt.value = 95.0f;
            adahrs.ch[i].ias_kt.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].tas_kt.value = 95.0f;
            adahrs.ch[i].tas_kt.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].alt_msl_ft.value = 3500.0f;
            adahrs.ch[i].alt_msl_ft.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].vsi_fpm.value = 0.0f;
            adahrs.ch[i].vsi_fpm.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].pitch_deg.value = 2.0f;
            adahrs.ch[i].pitch_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].roll_deg.value = 0.0f;
            adahrs.ch[i].roll_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].heading_true_deg.value = 180.0f;
            adahrs.ch[i].heading_true_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].pitch_rate_dps.value = 0.0f;
            adahrs.ch[i].pitch_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].roll_rate_dps.value = 0.0f;
            adahrs.ch[i].roll_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].yaw_rate_dps.value = 0.0f;
            adahrs.ch[i].yaw_rate_dps.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].normal_g.value = 1.0f;
            adahrs.ch[i].normal_g.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].slip_ball_norm.value = 0.0f;
            adahrs.ch[i].slip_ball_norm.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].alpha_deg.value = 3.0f;
            adahrs.ch[i].alpha_deg.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].oat_c.value = 15.0f;
            adahrs.ch[i].oat_c.ssm = (uint8_t)ARINC_SSM_NO;
            adahrs.ch[i].channel_healthy = 1u;
        }
        adahrs.gps_lat_deg.value = 37.5f;
        adahrs.gps_lon_deg.value = -122.0f;
        adahrs.gps_alt_msl_ft.value = 3500.0f;
        adahrs.gps_gs_kt.value = 80.0f;
        adahrs.gps_track_deg.value = 180.0f;
        adahrs.rpm.value = 2300.0f;
        adahrs.weight_scale_factor = 1.0f;
        adahrs.discrete_flags = (uint32_t)(ADAHRS_DISC_VAC_OK | ADAHRS_DISC_GPS_VALID);

        fcc_guidance_cmd_init(&guidance);
        guidance.ap_engaged = 1u;
        guidance.control_mode_manual = 0u;
        guidance.direct_surface_override = 0u;
        guidance.has_track_line = 0u;
        guidance.partial_panel = 0u;
        guidance.engine_out = nondet_u8() & 1u;

        if (inject_dual_nan != 0u) {
            faults.lane_fault_mode[0] = (uint8_t)FCC_FAULT_NAN_INF;
            faults.lane_fault_mode[1] = (uint8_t)FCC_FAULT_NAN_INF;
        }

        fcc_step(&fcc, &adahrs, &guidance, &faults, FCC_DT_NOMINAL_S, &act_out);
        assert_end_to_end_actuators_safe(&fcc.last_sensors, &guidance, &act_out);

        LEFTSEAT_CBMC_COVER_GOAL(fcc.mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_TRIPLEX);
        LEFTSEAT_CBMC_COVER_GOAL(fcc.mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_SIMPLEX_MON);

        fcc_reset_fault_latches(&fcc);
        __CPROVER_assert(fcc.mvs.redundancy_mode == (uint8_t)FCC_REDUNDANCY_TRIPLEX,
                         "reset restores TRIPLEX");
    }
#endif

    return 0;
}
