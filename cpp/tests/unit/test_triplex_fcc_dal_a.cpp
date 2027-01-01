#include "test_harness.hpp"

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_lanes.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/gfc_modes.h"

#include <cmath>
#include <limits>

namespace {

TriplexAdahrsBus_t make_healthy_adahrs_bus() {
    TriplexAdahrsBus_t bus{};
    triplex_adahrs_bus_init(&bus);
    for (int i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
        auto& c = bus.ch[i];
        c.channel_healthy = 1u;
        c.ias_kt = Arinc429Signal_t{95.0f, ARINC_SSM_NO, 0206, 0u};
        c.tas_kt = Arinc429Signal_t{98.0f, ARINC_SSM_NO, 0210, 0u};
        c.alt_msl_ft = Arinc429Signal_t{3500.0f, ARINC_SSM_NO, 0203, 0u};
        c.vsi_fpm = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0212, 0u};
        c.pitch_deg = Arinc429Signal_t{1.5f, ARINC_SSM_NO, 0324, 0u};
        c.roll_deg = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0325, 0u};
        c.heading_true_deg = Arinc429Signal_t{270.0f, ARINC_SSM_NO, 0314, 0u};
        c.pitch_rate_dps = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0326, 0u};
        c.roll_rate_dps = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0327, 0u};
        c.yaw_rate_dps = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0330, 0u};
        c.normal_g = Arinc429Signal_t{1.0f, ARINC_SSM_NO, 0333, 0u};
        c.slip_ball_norm = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0334, 0u};
        c.alpha_deg = Arinc429Signal_t{3.0f, ARINC_SSM_NO, 0241, 0u};
        c.oat_c = Arinc429Signal_t{10.0f, ARINC_SSM_NO, 0213, 0u};
    }
    bus.gps_lat_deg = Arinc429Signal_t{37.5f, ARINC_SSM_NO, 0310, 0u};
    bus.gps_lon_deg = Arinc429Signal_t{-122.1f, ARINC_SSM_NO, 0311, 0u};
    bus.gps_alt_msl_ft = Arinc429Signal_t{3500.0f, ARINC_SSM_NO, 0076, 0u};
    bus.gps_gs_kt = Arinc429Signal_t{98.0f, ARINC_SSM_NO, 0312, 0u};
    bus.gps_track_deg = Arinc429Signal_t{270.0f, ARINC_SSM_NO, 0313, 0u};
    bus.bus_voltage_v = Arinc429Signal_t{28.0f, ARINC_SSM_NO, 0270, 0u};
    bus.flaps_pos_deg = Arinc429Signal_t{0.0f, ARINC_SSM_NO, 0137, 0u};
    bus.rpm = Arinc429Signal_t{2350.0f, ARINC_SSM_NO, 0340, 0u};
    bus.discrete_flags = ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_GPS_VALID | ADAHRS_DISC_VAC_OK;
    bus.weight_scale_factor = 1.0f;
    return bus;
}

FccGuidanceCmd_t make_cruise_guidance() {
    FccGuidanceCmd_t g{};
    fcc_guidance_cmd_init(&g);
    g.ap_engaged = 1u;
    g.esp_enabled = 1u;
    g.lat_mode = GFC_LAT_HDG;
    g.vert_mode = GFC_VERT_ALT;
    g.has_target_alt = 1u;
    g.target_hdg_deg = 270.0f;
    g.target_alt_ft = 3500.0f;
    g.target_ias_kt = 95.0f;
    g.max_bank_deg = 25.0f;
    g.min_throttle = 0.0f;
    g.max_throttle = 1.0f;
    g.master_bat = 1u;
    g.master_alt = 1u;
    g.avionics_master = 1u;
    g.fuel_selector = FUEL_SEL_BOTH;
    g.magneto_switch = MAG_BOTH;
    g.mixture = 0.88f;
    g.kollsman_inhg = 29.92f;
    g.primer_locked = 1u;
    return g;
}

LS_TEST(triplex_adahrs_voter_nan_ssm_isolation_and_hysteresis) {
    AdahrsVoterState_t voter{};
    adahrs_voter_reset(&voter);

    TriplexAdahrsBus_t bus = make_healthy_adahrs_bus();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    AdahrsVoterOutput_t out{};

    // Nominal triplex agreement
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 3);
    LS_CHECK_EQ(out.channel_healthy_mask, 0x07u);
    LS_CHECK_EQ(out.voted_ssm, ARINC_SSM_NO);
    LS_CHECK_EQ(out.partial_panel, 0u);
    LS_CHECK_NEAR(out.ias_kt, 95.0f, 1e-3f);

    // 1. 0-tick NaN isolation on channel 0
    bus.ch[0].pitch_deg.value = std::numeric_limits<float>::quiet_NaN();
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 2);
    LS_CHECK_EQ((out.channel_healthy_mask & 0x01u), 0u);
    LS_CHECK_EQ(out.voted_ssm, ARINC_SSM_NO);
    LS_CHECK(std::isfinite(out.pitch_deg));
    LS_CHECK_NEAR(out.pitch_deg, 1.5f, 1e-3f);

    // Restore channel 0, test 0-tick SSM isolation via fault injection
    bus.ch[0].pitch_deg.value = 1.5f;
    adahrs_voter_reset(&voter);
    faults.adahrs_ssm_override[1] = ARINC_SSM_FW;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 2);
    LS_CHECK_EQ((out.channel_healthy_mask & 0x02u), 0u);
    LS_CHECK_EQ(out.voted_ssm, ARINC_SSM_NO);
    fcc_fault_injection_bus_init(&faults);

    // 2. 15-tick miscompare trip & 7-tick clear hysteresis
    adahrs_voter_reset(&voter);
    bus = make_healthy_adahrs_bus();
    bus.ch[2].roll_deg.value = 35.0f;  // large persistent miscompare
    for (unsigned t = 1; t <= ADAHRS_MISCOMPARE_TRIP_TICKS - 1u; ++t) {
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_EQ(voter.channel_latched_failed[2], 0u);
    }
    // 7-tick recovery before trip clears miscompare counter
    bus.ch[2].roll_deg.value = 0.0f;
    for (unsigned t = 0; t < ADAHRS_MISCOMPARE_CLEAR_TICKS; ++t) {
        adahrs_voter_step(&voter, &bus, &faults, &out);
    }
    LS_CHECK_EQ(voter.miscompare_ticks[2], 0u);
    LS_CHECK_EQ(voter.channel_latched_failed[2], 0u);

    // Now hold miscompare for full 15 ticks -> permanently latches channel 2 failed
    bus.ch[2].roll_deg.value = 35.0f;
    for (unsigned t = 0; t < ADAHRS_MISCOMPARE_TRIP_TICKS; ++t) {
        adahrs_voter_step(&voter, &bus, &faults, &out);
    }
    LS_CHECK_EQ(voter.channel_latched_failed[2], 1u);
    LS_CHECK_EQ(out.healthy_count, 2);

    // 3. 0 healthy channels -> voted_ssm == ARINC_SSM_FW & partial_panel == 1
    faults.adahrs_inject_nan[0] = 1u;
    faults.adahrs_inject_nan[1] = 1u;
    faults.adahrs_inject_nan[2] = 1u;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 0);
    LS_CHECK_EQ(out.voted_ssm, ARINC_SSM_FW);
    LS_CHECK_EQ(out.partial_panel, 1u);
    LS_CHECK(std::isfinite(out.ias_kt));

    // 4. Two-channel pitot / static block detection against GPS crosscheck (healthy_count == 2u)
    fcc_fault_injection_bus_init(&faults);
    adahrs_voter_reset(&voter);
    bus = make_healthy_adahrs_bus();
    faults.adahrs_ssm_override[0] = ARINC_SSM_FW;  // isolate ch 0 -> 2 surviving channels
    bus.ch[1].ias_kt.value = 148.0f;               // ch 1 blocked pitot (> 8 kt diff vs ch 2)
    bus.ch[2].ias_kt.value = 95.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 2);
    LS_CHECK_EQ(out.pitot_blocked, 1u);
    LS_CHECK_NEAR(out.ias_kt, 95.0f, 1e-3f);

    bus = make_healthy_adahrs_bus();
    bus.ch[1].alt_msl_ft.value = 4200.0f;          // ch 1 static blocked (> 150 ft diff vs ch 2)
    bus.ch[2].alt_msl_ft.value = 3500.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 2);
    LS_CHECK_EQ(out.static_port_blocked, 1u);
    LS_CHECK_NEAR(out.alt_msl_ft, 3500.0f, 1e-3f);
}

LS_TEST(triplex_fcc_three_dissimilar_lanes_mvs_failover_and_mon_simplex) {
    FccState_t fcc{};
    fcc_init(&fcc);

    TriplexAdahrsBus_t bus = make_healthy_adahrs_bus();
    FccGuidanceCmd_t guid = make_cruise_guidance();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    CockpitActuatorBus_t act{};

    // Nominal run: all 3 dissimilar lanes valid & agree -> TRIPLEX, LANE_A
    for (int i = 0; i < 10; ++i) {
        fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
    }
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_TRIPLEX);
    LS_CHECK_EQ(fcc.mvs.active_lane, FCC_LANE_A);
    LS_CHECK_EQ(fcc.last_lane_outputs[0].valid, 1u);
    LS_CHECK_EQ(fcc.last_lane_outputs[1].valid, 1u);
    LS_CHECK_EQ(fcc.last_lane_outputs[2].valid, 1u);

    // 1. Inject hardover fault on LANE_A -> 14 ticks remain triplex, 15th tick trips DEGRADED_DUPLEX
    faults.lane_fault_mode[0] = FCC_FAULT_HARDOVER_POS;
    for (unsigned t = 1; t < FCC_MVS_TRIP_TICKS; ++t) {
        fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
        LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_TRIPLEX);
    }
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_DEGRADED_DUPLEX);
    LS_CHECK_EQ(fcc.mvs.lane_healthy[0], 0u);
    LS_CHECK(fcc.mvs.active_lane == FCC_LANE_B || fcc.mvs.active_lane == FCC_LANE_C);
    LS_CHECK_MSG(std::abs(act.aileron) < 0.5f,
                 "MVS failover must isolate hardover LANE_A before full deflection");

    // 2. Inject opposite fault on LANE_B -> after 15 duplex miscompare ticks, failover to SIMPLEX_MON
    faults.lane_fault_mode[1] = FCC_FAULT_HARDOVER_NEG;
    for (unsigned t = 0; t < FCC_MVS_TRIP_TICKS + 2u; ++t) {
        fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
    }
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_SIMPLEX_MON);
    LS_CHECK_EQ(fcc.mvs.active_lane, FCC_LANE_MON_SIMPLEX);
    LS_CHECK(std::abs(fcc.last_voted_output.roll_cmd_deg) <= 15.0f + 1e-4f);

    // 3. Test MON Simplex direct envelope clamping (underspeed + bank clamp + G limiter)
    FccMvsState_t mvs{};
    fcc_mvs_simplex_reset(&mvs);
    mvs.redundancy_mode = FCC_REDUNDANCY_SIMPLEX_MON;
    mvs.active_lane = FCC_LANE_MON_SIMPLEX;
    mvs.lane_healthy[0] = 0u;
    mvs.lane_healthy[1] = 0u;
    mvs.lane_healthy[2] = 0u;

    FccControlSurfaceTarget_t bad_lanes[MAX_FCC_LANES]{};
    AdahrsVoterOutput_t sensors{};
    sensors.ias_kt = 52.0f;  // < 1.30 * 47.0 = 61.1 kt -> MON underspeed unload!
    sensors.pitch_deg = 12.0f;
    sensors.roll_deg = 0.0f;
    sensors.normal_g = 1.0f;
    sensors.weight_scale_factor = 1.0f;

    FccGuidanceCmd_t steep_guid = make_cruise_guidance();
    steep_guid.lat_mode = GFC_LAT_ROL;
    steep_guid.target_bank_deg = 40.0f;
    FccControlSurfaceTarget_t mon_out{};
    fcc_mvs_simplex_step(&mvs, bad_lanes, &sensors, &steep_guid, &mon_out);
    LS_CHECK_EQ(mon_out.valid, 1u);
    LS_CHECK(mon_out.roll_cmd_deg <= 15.0f + 1e-4f);
    LS_CHECK_EQ(mon_out.underspeed_active, 1u);
    LS_CHECK_MSG(mon_out.elevator < 0.0f && mon_out.throttle > 0.75f,
                 "MON underspeed protection must unload pitch & add throttle");

    // 4. Test fcc_reset_fault_latches() restores full TRIPLEX LANE_A
    fcc_fault_injection_bus_init(&faults);
    fcc_reset_fault_latches(&fcc);
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_TRIPLEX);
    LS_CHECK_EQ(fcc.mvs.active_lane, FCC_LANE_A);
    LS_CHECK_EQ(fcc.mvs.lane_healthy[0], 1u);
    LS_CHECK_EQ(fcc.mvs.lane_healthy[1], 1u);
    LS_CHECK_EQ(fcc.mvs.lane_healthy[2], 1u);

    // 5. 0-tick NaN lane isolation
    faults.lane_fault_mode[2] = FCC_FAULT_NAN_INF;
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act);
    LS_CHECK_EQ(fcc.mvs.lane_healthy[2], 0u);
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, FCC_REDUNDANCY_DEGRADED_DUPLEX);
}

LS_TEST(unconditional_actuator_interlocks_both_auto_and_manual) {
    for (uint8_t manual_mode : {uint8_t{0u}, uint8_t{1u}}) {
        // 1. qbar rate limiter: higher dynamic pressure reduces single-step servo authority
        FccActuatorState_t st_low{};
        FccActuatorState_t st_high{};
        fcc_actuators_reset(&st_low);
        fcc_actuators_reset(&st_high);

        AdahrsVoterOutput_t s_low{};
        s_low.ias_kt = 40.0f;
        s_low.normal_g = 1.0f;
        s_low.weight_scale_factor = 1.0f;
        AdahrsVoterOutput_t s_high = s_low;
        s_high.ias_kt = 140.0f;  // high q_psf -> smaller q_scale -> stricter slew limit

        FccGuidanceCmd_t g = make_cruise_guidance();
        g.control_mode_manual = manual_mode;
        g.direct_aileron = 0.0f;
        FccControlSurfaceTarget_t target{};
        target.valid = 1u;
        target.aileron = 0.0f;
        CockpitActuatorBus_t out_low{};
        CockpitActuatorBus_t out_high{};
        constexpr float dt = 1.0f / 60.0f;

        fcc_actuators_apply(&st_low, &s_low, &g, &target, dt, &out_low);
        fcc_actuators_apply(&st_high, &s_high, &g, &target, dt, &out_high);

        g.direct_aileron = 1.0f;
        target.aileron = 1.0f;
        fcc_actuators_apply(&st_low, &s_low, &g, &target, dt, &out_low);
        fcc_actuators_apply(&st_high, &s_high, &g, &target, dt, &out_high);
        LS_CHECK_MSG(out_high.aileron < out_low.aileron,
                     "qbar rate limiter must restrict slew more strictly at high IAS");

        // 2. Hard Load-Factor Limiter [-1.2G, +3.5G]
        FccActuatorState_t st_g{};
        fcc_actuators_reset(&st_g);
        s_low.normal_g = 3.60f;
        g.direct_elevator = 0.85f;
        target.elevator = 0.85f;
        CockpitActuatorBus_t out_g{};
        fcc_actuators_apply(&st_g, &s_low, &g, &target, dt, &out_g);
        LS_CHECK_MSG(out_g.elevator <= 0.0f,
                     "+3.5G limiter must block positive (nose-up) elevator on AUTO & MANUAL");

        fcc_actuators_reset(&st_g);
        s_low.normal_g = -1.25f;
        g.direct_elevator = -0.85f;
        target.elevator = -0.85f;
        fcc_actuators_apply(&st_g, &s_low, &g, &target, dt, &out_g);
        LS_CHECK_MSG(out_g.elevator >= 0.0f,
                     "-1.2G limiter must block negative (nose-down) elevator on AUTO & MANUAL");

        // 3. Vfe flap speed lockout (85 / 110 kt)
        s_low.normal_g = 1.0f;
        g.flaps_detent_deg = 30u;
        s_low.ias_kt = 92.0f;
        fcc_actuators_apply(&st_g, &s_low, &g, &target, dt, &out_g);
        LS_CHECK_MSG(out_g.flaps_detent_deg <= 10u,
                     "Vfe > 85 kt must cap flaps at 10 deg on AUTO & MANUAL");

        s_low.ias_kt = 115.0f;
        fcc_actuators_apply(&st_g, &s_low, &g, &target, dt, &out_g);
        LS_CHECK_EQ(out_g.flaps_detent_deg, 0u);

        // 4. Starter-crank avionics_master = 0 lockout
        s_low.ias_kt = 0.0f;
        g.flaps_detent_deg = 0u;
        g.avionics_master = 1u;
        g.starter_crank = 1u;
        g.magneto_switch = MAG_START;
        fcc_actuators_apply(&st_g, &s_low, &g, &target, dt, &out_g);
        LS_CHECK_EQ(out_g.avionics_master, 0u);
        LS_CHECK_EQ(out_g.starter_crank_lockout, 1u);
    }

    // 5. Manual-mode toggleable ESP (enabled -> bank > 45 deg triggers nudge; disabled -> raw manual)
    FccActuatorState_t st_esp{};
    fcc_actuators_reset(&st_esp);
    AdahrsVoterOutput_t s_bank{};
    s_bank.ias_kt = 95.0f;
    s_bank.normal_g = 1.0f;
    s_bank.roll_deg = 57.0f;  // > 45 deg triggers -0.30 roll nudge
    s_bank.weight_scale_factor = 1.0f;

    FccGuidanceCmd_t g_man = make_cruise_guidance();
    g_man.control_mode_manual = 1u;
    g_man.esp_enabled = 1u;
    g_man.direct_aileron = 0.0f;

    CockpitActuatorBus_t out_esp{};
    fcc_actuators_apply(&st_esp, &s_bank, &g_man, nullptr, 1.0f / 60.0f, &out_esp);
    LS_CHECK_EQ(out_esp.esp_currently_intervening, 1u);
    LS_CHECK_MSG(out_esp.aileron < -0.15f && out_esp.aileron >= -0.35f,
                 "Manual ESP must apply <= 0.35 authority restoring aileron nudge");

    // Disable ESP -> intervention stops
    g_man.esp_enabled = 0u;
    fcc_actuators_reset(&st_esp);
    fcc_actuators_apply(&st_esp, &s_bank, &g_man, nullptr, 1.0f / 60.0f, &out_esp);
    LS_CHECK_EQ(out_esp.esp_currently_intervening, 0u);
    LS_CHECK_NEAR(out_esp.aileron, 0.0f, 1e-6f);
}

LS_TEST(esp_combined_authority_cap_and_adahrs_alpha_nan_ssm) {
    // 1. Simultaneous pitch + airspeed manual ESP excursion must remain <= 0.35 authority
    struct EspCase {
        float pitch_deg;
        float ias_kt;
    };
    for (const auto& tc : {EspCase{40.0f, 30.0f}, EspCase{-35.0f, 160.0f}}) {
        FccActuatorState_t st{};
        fcc_actuators_reset(&st);
        AdahrsVoterOutput_t sensors{};
        sensors.ias_kt = tc.ias_kt;
        sensors.pitch_deg = tc.pitch_deg;
        sensors.roll_deg = 0.0f;
        sensors.normal_g = 1.0f;
        sensors.weight_scale_factor = 1.0f;
        sensors.discrete_flags = ADAHRS_DISC_AVIONICS_PWR;  // wow = 0

        FccGuidanceCmd_t g = make_cruise_guidance();
        g.control_mode_manual = 1u;
        g.esp_enabled = 1u;
        g.direct_elevator = 0.0f;

        CockpitActuatorBus_t act{};
        fcc_actuators_apply(&st, &sensors, &g, nullptr, 1.0f / 60.0f, &act);
        LS_CHECK_EQ(act.esp_currently_intervening, 1u);
        LS_CHECK_MSG(std::fabs(act.elevator) <= 0.35f + 1e-5f,
                     "Combined pitch + airspeed ESP nudge must stay capped at <= 0.35");
    }

    // 2. alpha_deg = NAN on channel 0 must isolate ch0 on 0 ticks and mark channel_ssm[0] != ARINC_SSM_NO
    AdahrsVoterState_t voter{};
    adahrs_voter_reset(&voter);
    TriplexAdahrsBus_t bus = make_healthy_adahrs_bus();
    bus.ch[0].alpha_deg.value = std::numeric_limits<float>::quiet_NaN();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    AdahrsVoterOutput_t out{};

    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ((out.channel_healthy_mask & 0x01u), 0u);
    LS_CHECK_EQ(out.healthy_count, 2);
    LS_CHECK_MSG(out.channel_ssm[0] != ARINC_SSM_NO,
                 "NaN in 14th ADAHRS channel signal (alpha_deg) must fail ch0 SSM");
    LS_CHECK_EQ(out.voted_ssm, ARINC_SSM_NO);
    LS_CHECK(std::isfinite(out.alpha_deg));
}

LS_TEST(phase13_fcc_weather_va_cap_icing_margin_and_flap_lockout) {
    FccState_t fcc{};
    fcc_init(&fcc);
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);

    // 1. Severe turbulence caps effective_target_ias_kt to Va(w) and softens altitude hold VS command
    TriplexAdahrsBus_t bus = make_healthy_adahrs_bus();
    bus.weight_scale_factor = 1.0f;
    for (int ch = 0; ch < MAX_ADAHRS_CHANNELS; ++ch) {
        bus.ch[ch].alt_msl_ft.value = 3440.0f;
    }
    FccGuidanceCmd_t guid = make_cruise_guidance();
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
    guid.has_target_alt = 1u;
    guid.target_alt_ft = 3500.0f;
    guid.target_ias_kt = 112.0f;

    CockpitActuatorBus_t act_calm{};
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act_calm);
    const float vs_calm = fcc.last_voted_output.vs_cmd_fpm;
    LS_CHECK_NEAR(fcc.last_voted_output.effective_target_ias_kt, 112.0f, 1e-3f);

    fcc_init(&fcc);
    bus.discrete_flags |= ADAHRS_DISC_SEVERE_TURB;
    CockpitActuatorBus_t act_turb{};
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act_turb);
    LS_CHECK_NEAR(fcc.last_voted_output.effective_target_ias_kt, FCC_C172_VA_REF_KIAS, 1e-3f);
    LS_CHECK(fcc.last_voted_output.vs_cmd_fpm < vs_calm);

    // 2. Airframe icing enforces <= 10 deg flap lockout, +8 kt stall floor, and airborne auto pitot_heat
    fcc_init(&fcc);
    bus = make_healthy_adahrs_bus();
    bus.discrete_flags |= ADAHRS_DISC_ICE_SUSPECTED;
    for (int ch = 0; ch < MAX_ADAHRS_CHANNELS; ++ch) {
        bus.ch[ch].ias_kt.value = 72.0f;
        bus.ch[ch].oat_c.value = -3.0f;
    }
    guid = make_cruise_guidance();
    guid.flaps_detent_deg = 30u;
    guid.pitot_heat = 0u;
    guid.target_ias_kt = 54.0f;

    CockpitActuatorBus_t act_ice{};
    fcc_step(&fcc, &bus, &guid, &faults, 1.0f / 60.0f, &act_ice);
    LS_CHECK_EQ(act_ice.flaps_detent_deg, 10u);
    LS_CHECK_EQ(act_ice.pitot_heat, 1u);
    LS_CHECK(fcc.last_voted_output.effective_target_ias_kt >= 65.5f);
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_triplex_fcc_dal_a");
}
