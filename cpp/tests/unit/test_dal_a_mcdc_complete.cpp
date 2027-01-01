#include "test_harness.hpp"

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/fcc/fcc.h"
#include "leftseat/fcc/fcc_actuators.h"
#include "leftseat/fcc/fcc_lanes.h"
#include "leftseat/fcc/fcc_mvs_simplex.h"
#include "leftseat/fcc/fcc_spec_constants.h"
#include "leftseat/fcc/gfc_modes.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

namespace {

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kPosInf = std::numeric_limits<float>::infinity();
constexpr float kNegInf = -std::numeric_limits<float>::infinity();

TriplexAdahrsBus_t make_nominal_bus() {
    TriplexAdahrsBus_t bus{};
    triplex_adahrs_bus_init(&bus);
    for (int i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
        auto& c = bus.ch[i];
        c.channel_healthy = 1u;
        c.ias_kt = Arinc429Signal_t{95.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0206u, 0u};
        c.tas_kt = Arinc429Signal_t{98.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0210u, 0u};
        c.alt_msl_ft = Arinc429Signal_t{3500.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0203u, 0u};
        c.vsi_fpm = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0212u, 0u};
        c.pitch_deg = Arinc429Signal_t{1.5f, static_cast<uint8_t>(ARINC_SSM_NO), 0324u, 0u};
        c.roll_deg = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0325u, 0u};
        c.heading_true_deg = Arinc429Signal_t{270.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0314u, 0u};
        c.pitch_rate_dps = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0326u, 0u};
        c.roll_rate_dps = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0327u, 0u};
        c.yaw_rate_dps = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0330u, 0u};
        c.normal_g = Arinc429Signal_t{1.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0333u, 0u};
        c.slip_ball_norm = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0334u, 0u};
        c.alpha_deg = Arinc429Signal_t{3.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0241u, 0u};
        c.oat_c = Arinc429Signal_t{10.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0213u, 0u};
    }
    bus.gps_lat_deg = Arinc429Signal_t{37.5f, static_cast<uint8_t>(ARINC_SSM_NO), 0310u, 0u};
    bus.gps_lon_deg = Arinc429Signal_t{-122.1f, static_cast<uint8_t>(ARINC_SSM_NO), 0311u, 0u};
    bus.gps_alt_msl_ft = Arinc429Signal_t{3500.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0076u, 0u};
    bus.gps_gs_kt = Arinc429Signal_t{98.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0312u, 0u};
    bus.gps_track_deg = Arinc429Signal_t{270.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0313u, 0u};
    bus.radar_alt_agl_ft = Arinc429Signal_t{1200.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0164u, 0u};
    bus.bus_voltage_v = Arinc429Signal_t{28.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0270u, 0u};
    bus.flaps_pos_deg = Arinc429Signal_t{0.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0137u, 0u};
    bus.rpm = Arinc429Signal_t{2350.0f, static_cast<uint8_t>(ARINC_SSM_NO), 0340u, 0u};
    bus.discrete_flags = ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_GPS_VALID | ADAHRS_DISC_VAC_OK;
    bus.weight_scale_factor = 1.0f;
    return bus;
}

AdahrsVoterOutput_t make_nominal_sensors() {
    AdahrsVoterOutput_t s{};
    s.ias_kt = 95.0f;
    s.tas_kt = 98.0f;
    s.alt_msl_ft = 3500.0f;
    s.vsi_fpm = 0.0f;
    s.pitch_deg = 1.5f;
    s.roll_deg = 0.0f;
    s.heading_true_deg = 270.0f;
    s.normal_g = 1.0f;
    s.oat_c = 10.0f;
    s.gps_gs_kt = 98.0f;
    s.gps_track_deg = 270.0f;
    s.bus_voltage_v = 28.0f;
    s.rpm = 2350.0f;
    s.weight_scale_factor = 1.0f;
    s.discrete_flags = ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_GPS_VALID | ADAHRS_DISC_VAC_OK;
    s.healthy_count = 3u;
    s.channel_healthy_mask = 0x07u;
    s.voted_ssm = static_cast<uint8_t>(ARINC_SSM_NO);
    return s;
}

FccGuidanceCmd_t make_auto_guidance() {
    FccGuidanceCmd_t g{};
    fcc_guidance_cmd_init(&g);
    g.ap_engaged = 1u;
    g.esp_enabled = 1u;
    g.lat_mode = static_cast<uint8_t>(GFC_LAT_HDG);
    g.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
    g.has_target_alt = 1u;
    g.target_hdg_deg = 270.0f;
    g.target_alt_ft = 3500.0f;
    g.target_ias_kt = 95.0f;
    g.max_bank_deg = 25.0f;
    g.master_bat = 1u;
    g.master_alt = 1u;
    g.avionics_master = 1u;
    g.fuel_selector = static_cast<uint8_t>(FUEL_SEL_BOTH);
    g.magneto_switch = static_cast<uint8_t>(MAG_BOTH);
    g.mixture = 0.90f;
    return g;
}

FccControlSurfaceTarget_t make_lane_target(float ail, float ele, float rud, float thr) {  // NOLINT(bugprone-easily-swappable-parameters)
    FccControlSurfaceTarget_t t{};
    t.aileron = ail;
    t.elevator = ele;
    t.rudder = rud;
    t.elevator_trim = 0.0f;
    t.throttle = thr;
    t.pitch_cmd_deg = 2.0f;
    t.roll_cmd_deg = 0.0f;
    t.vs_cmd_fpm = 0.0f;
    t.effective_target_ias_kt = 95.0f;
    t.valid = 1u;
    return t;
}

LS_TEST(bus_protocol_round_trip_and_bounds) {
    // NULL-pointer guards across all bus_helpers.c functions
    triplex_adahrs_bus_init(nullptr);
    cockpit_actuator_bus_cold_and_dark(nullptr);
    cockpit_actuator_bus_clamp(nullptr);
    fcc_fault_injection_bus_init(nullptr);

    LsfbHeader_t lsfb{};
    uint8_t buf544[LSFB_HEADER_BYTES]{};
    lsfb_header_init(nullptr);
    lsfb_header_pack(nullptr, buf544);
    lsfb_header_pack(&lsfb, nullptr);
    LS_CHECK_EQ(lsfb_header_unpack(nullptr, &lsfb), -1);
    LS_CHECK_EQ(lsfb_header_unpack(buf544, nullptr), -1);

    lsfb_header_init(&lsfb);
    lsfb.flags = 0x1234u;
    lsfb.sim_time_s = 42.25;
    lsfb.lat_deg = 37.6;
    lsfb.lon_deg = -122.4;
    lsfb.alt_msl_ft = 5500.0f;
    lsfb.squawk_code = 4242u;
    lsfb.precip_rate_norm = 0.65f;
    lsfb.nexrad_dbz = 48.0f;
    lsfb.runway_rcc = 3u;
    lsfb.isa_delta_t_c = -12;
    lsfb_header_pack(&lsfb, buf544);
    LsfbHeader_t lsfb_out{};
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &lsfb_out), 0);
    LS_CHECK_EQ(lsfb_out.flags, 0x1234u);
    LS_CHECK_EQ(lsfb_out.squawk_code, 4242u);
    LS_CHECK_EQ(lsfb_out.runway_rcc, 3u);
    LS_CHECK_EQ(lsfb_out.isa_delta_t_c, static_cast<int8_t>(-12));
    buf544[0] = 'X';
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &lsfb_out), -1);
    buf544[0] = LSFB_MAGIC_0;
    buf544[1] = 'X';
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &lsfb_out), -1);
    buf544[1] = LSFB_MAGIC_1;
    buf544[2] = 'X';
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &lsfb_out), -1);
    buf544[2] = LSFB_MAGIC_2;
    buf544[3] = 'X';
    LS_CHECK_EQ(lsfb_header_unpack(buf544, &lsfb_out), -1);

    // LSCB
    LscbCommand_t lscb{};
    uint8_t buf64[64]{};
    lscb_command_init(nullptr);
    lscb_command_pack(nullptr, buf64);
    lscb_command_pack(&lscb, nullptr);
    LS_CHECK_EQ(lscb_command_unpack(nullptr, &lscb), -1);
    LS_CHECK_EQ(lscb_command_unpack(buf64, nullptr), -1);

    lscb_command_init(&lscb);
    lscb.aileron_e4 = -10000;
    lscb.elevator_e4 = 10000;
    lscb.client_seq = 0xCAFEBABEu;
    lscb_command_pack(&lscb, buf64);
    LscbCommand_t lscb_out{};
    LS_CHECK_EQ(lscb_command_unpack(buf64, &lscb_out), 0);
    LS_CHECK_EQ(lscb_out.aileron_e4, -10000);
    LS_CHECK_EQ(lscb_out.elevator_e4, 10000);
    LS_CHECK_EQ(lscb_out.client_seq, 0xCAFEBABEu);
    for (int m = 0; m < 4; ++m) {
        uint8_t bad64[64]{};
        std::memcpy(bad64, buf64, 64);
        bad64[m] = 0x00u;
        LS_CHECK_EQ(lscb_command_unpack(bad64, &lscb_out), -1);
    }

    // LSRB
    LsrbHeader_t lsrb{};
    uint8_t buf48[48]{};
    lsrb_header_init(nullptr);
    lsrb_header_pack(nullptr, buf48);
    lsrb_header_pack(&lsrb, nullptr);
    LS_CHECK_EQ(lsrb_header_unpack(nullptr, &lsrb), -1);
    LS_CHECK_EQ(lsrb_header_unpack(buf48, nullptr), -1);
    lsrb_header_init(&lsrb);
    lsrb.duration_s = 123.5;
    lsrb.sample_hz = 2.0f;
    lsrb.frame_count = 247u;
    lsrb_header_pack(&lsrb, buf48);
    LsrbHeader_t lsrb_out{};
    LS_CHECK_EQ(lsrb_header_unpack(buf48, &lsrb_out), 0);
    LS_CHECK_EQ(lsrb_out.frame_count, 247u);
    for (int m = 0; m < 4; ++m) {
        uint8_t bad48[48]{};
        std::memcpy(bad48, buf48, 48);
        bad48[m] = 0x00u;
        LS_CHECK_EQ(lsrb_header_unpack(bad48, &lsrb_out), -1);
    }

    // LSWB
    LswbHeader_t lswb{};
    uint8_t buf32[32]{};
    lswb_header_init(nullptr);
    lswb_header_pack(nullptr, buf32);
    lswb_header_pack(&lswb, nullptr);
    LS_CHECK_EQ(lswb_header_unpack(nullptr, &lswb), -1);
    LS_CHECK_EQ(lswb_header_unpack(buf32, nullptr), -1);
    lswb_header_init(&lswb);
    lswb.world_seq = 5u;
    lswb.origin_elev_ft = 14.0f;
    lswb_header_pack(&lswb, buf32);
    LswbHeader_t lswb_out{};
    LS_CHECK_EQ(lswb_header_unpack(buf32, &lswb_out), 0);
    LS_CHECK_EQ(lswb_out.world_seq, 5u);
    for (int m = 0; m < 4; ++m) {
        uint8_t bad32[32]{};
        std::memcpy(bad32, buf32, 32);
        bad32[m] = 0x00u;
        LS_CHECK_EQ(lswb_header_unpack(bad32, &lswb_out), -1);
    }

    // LSMN
    LsmnHeader_t lsmn{};
    uint8_t buf16[16]{};
    lsmn_header_init(nullptr);
    lsmn_header_pack(nullptr, buf16);
    lsmn_header_pack(&lsmn, nullptr);
    LS_CHECK_EQ(lsmn_header_unpack(nullptr, &lsmn), -1);
    LS_CHECK_EQ(lsmn_header_unpack(buf16, nullptr), -1);
    lsmn_header_init(&lsmn);
    lsmn.count = 30u;
    lsmn.generated_epoch_s = 1735689600ULL;
    lsmn_header_pack(&lsmn, buf16);
    LsmnHeader_t lsmn_out{};
    LS_CHECK_EQ(lsmn_header_unpack(buf16, &lsmn_out), 0);
    LS_CHECK_EQ(lsmn_out.count, 30u);
    LS_CHECK_EQ(lsmn_out.generated_epoch_s, 1735689600ULL);
    for (int m = 0; m < 4; ++m) {
        uint8_t bad16[16]{};
        std::memcpy(bad16, buf16, 16);
        bad16[m] = 0x00u;
        LS_CHECK_EQ(lsmn_header_unpack(bad16, &lsmn_out), -1);
    }

    // TLV header
    LsfbTlvHeader_t tlv{};
    uint8_t buf8[8]{};
    lsfb_tlv_header_pack(nullptr, buf8);
    lsfb_tlv_header_pack(&tlv, nullptr);
    lsfb_tlv_header_unpack(nullptr, &tlv);
    lsfb_tlv_header_unpack(buf8, nullptr);
    tlv.tag = 7u;
    tlv.count = 3u;
    tlv.byte_len = 128u;
    lsfb_tlv_header_pack(&tlv, buf8);
    LsfbTlvHeader_t tlv_out{};
    lsfb_tlv_header_unpack(buf8, &tlv_out);
    LS_CHECK_EQ(tlv_out.tag, 7u);
    LS_CHECK_EQ(tlv_out.count, 3u);
    LS_CHECK_EQ(tlv_out.byte_len, 128u);
}

LS_TEST(cockpit_actuator_bus_clamp_exhaustive_boundaries) {
    CockpitActuatorBus_t act{};
    cockpit_actuator_bus_cold_and_dark(&act);

    // Lower/upper/NaN bounds for floats
    act.aileron = kNaN;
    act.elevator = -5.0f;
    act.rudder = 5.0f;
    act.elevator_trim = kPosInf;
    act.left_brake = -1.0f;
    act.right_brake = 2.0f;
    act.throttle = kNegInf;
    act.mixture = 1.5f;
    act.kollsman_inhg = kNaN;
    act.com_freq_mhz = kPosInf;
    act.nav_freq_mhz = kNegInf;
    act.obs_deg = kNaN;
    act.dg_sync_heading_deg = -45.0f;
    act.squawk_code = 8888u;  // > 7777 -> 1200
    act.flaps_detent_deg = 5u;
    act.fuel_selector = 99u;
    act.magneto_switch = 99u;
    act.carb_heat = 2u;
    act.pitot_heat = 3u;
    act.avionics_master = 4u;
    act.master_bat = 5u;
    act.master_alt = 6u;
    act.parking_brake = 7u;
    act.beacon_light = 8u;
    act.nav_lights = 9u;
    act.strobe_lights = 10u;
    act.taxi_light = 11u;
    act.landing_light = 12u;
    act.primer_locked = 13u;
    act.starter_crank_lockout = 14u;
    act.esp_currently_intervening = 15u;
    act.dg_sync_requested = 16u;

    cockpit_actuator_bus_clamp(&act);
    LS_CHECK_NEAR(act.aileron, 0.0f, 1e-6f);
    LS_CHECK_NEAR(act.elevator, -1.0f, 1e-6f);
    LS_CHECK_NEAR(act.rudder, 1.0f, 1e-6f);
    LS_CHECK_NEAR(act.elevator_trim, 0.0f, 1e-6f);
    LS_CHECK_NEAR(act.left_brake, 0.0f, 1e-6f);
    LS_CHECK_NEAR(act.right_brake, 1.0f, 1e-6f);
    LS_CHECK_NEAR(act.throttle, 0.0f, 1e-6f);
    LS_CHECK_NEAR(act.mixture, 1.0f, 1e-6f);
    LS_CHECK_NEAR(act.kollsman_inhg, 29.92f, 1e-4f);
    LS_CHECK_NEAR(act.com_freq_mhz, 118.60f, 1e-4f);
    LS_CHECK_NEAR(act.nav_freq_mhz, 114.10f, 1e-4f);
    LS_CHECK_NEAR(act.obs_deg, 0.0f, 1e-4f);
    LS_CHECK_NEAR(act.dg_sync_heading_deg, 315.0f, 1e-3f);
    LS_CHECK_EQ(act.squawk_code, 1200u);
    LS_CHECK_EQ(act.flaps_detent_deg, 0u);
    LS_CHECK_EQ(act.fuel_selector, static_cast<uint8_t>(FUEL_SEL_BOTH));
    LS_CHECK_EQ(act.magneto_switch, static_cast<uint8_t>(MAG_OFF));
    LS_CHECK_EQ(act.carb_heat, 1u);
    LS_CHECK_EQ(act.dg_sync_requested, 1u);

    // Finite radio/kollsman clamping, octal squawk digit clamping, flap detents
    act.kollsman_inhg = 25.0f;
    act.com_freq_mhz = 150.0f;
    act.nav_freq_mhz = 100.0f;
    act.obs_deg = 725.0f;
    act.squawk_code = 7778u;  // > 7777 -> 1200
    act.flaps_detent_deg = 6u;
    cockpit_actuator_bus_clamp(&act);
    LS_CHECK_NEAR(act.kollsman_inhg, 28.00f, 1e-4f);
    LS_CHECK_NEAR(act.com_freq_mhz, 136.975f, 1e-4f);
    LS_CHECK_NEAR(act.nav_freq_mhz, 108.00f, 1e-4f);
    LS_CHECK_NEAR(act.obs_deg, 5.0f, 1e-3f);
    LS_CHECK_EQ(act.squawk_code, 1200u);
    LS_CHECK_EQ(act.flaps_detent_deg, 10u);

    // Individual octal digits > 7 within <= 7777
    for (const uint16_t raw_sq : {uint16_t{8u}, uint16_t{80u}, uint16_t{800u}, uint16_t{1989u}}) {
        act.squawk_code = raw_sq;
        cockpit_actuator_bus_clamp(&act);
        const uint16_t d0 = act.squawk_code % 10u;
        const uint16_t d1 = (act.squawk_code / 10u) % 10u;
        const uint16_t d2 = (act.squawk_code / 100u) % 10u;
        const uint16_t d3 = (act.squawk_code / 1000u) % 10u;
        LS_CHECK(d0 <= 7u && d1 <= 7u && d2 <= 7u && d3 <= 7u);
    }

    act.flaps_detent_deg = 16u;
    cockpit_actuator_bus_clamp(&act);
    LS_CHECK_EQ(act.flaps_detent_deg, 20u);

    act.flaps_detent_deg = 26u;
    cockpit_actuator_bus_clamp(&act);
    LS_CHECK_EQ(act.flaps_detent_deg, 30u);

    // Zero all booleans
    act.carb_heat = 0u;
    act.pitot_heat = 0u;
    act.avionics_master = 0u;
    act.master_bat = 0u;
    act.master_alt = 0u;
    act.parking_brake = 0u;
    act.beacon_light = 0u;
    act.nav_lights = 0u;
    act.strobe_lights = 0u;
    act.taxi_light = 0u;
    act.landing_light = 0u;
    act.primer_locked = 0u;
    act.starter_crank_lockout = 0u;
    act.esp_currently_intervening = 0u;
    act.dg_sync_requested = 0u;
    cockpit_actuator_bus_clamp(&act);
    LS_CHECK_EQ(act.carb_heat, 0u);
    LS_CHECK_EQ(act.dg_sync_requested, 0u);
}

LS_TEST(fault_bus_lane_dimension_and_init) {
    LS_CHECK_EQ(FCC_FAULT_MAX_LANES, MAX_FCC_LANES);
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    for (int i = 0; i < FCC_FAULT_MAX_LANES; ++i) {
        LS_CHECK_EQ(faults.lane_fault_mode[i], static_cast<uint8_t>(FCC_FAULT_NONE));
        LS_CHECK_NEAR(faults.lane_fault_param[i], 0.0f, 1e-6f);
    }
    for (int i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
        LS_CHECK_EQ(faults.adahrs_ssm_override[i], 0xFFu);
        LS_CHECK_EQ(faults.adahrs_inject_nan[i], 0u);
    }
}

LS_TEST(adahrs_all_14_signals_bounds_and_ssm) {
    AdahrsVoterState_t voter{};
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    AdahrsVoterOutput_t out{};

    struct SignalCase {
        Arinc429Signal_t AdahrsChannel_t::*field;
        float low_bad;
        float high_bad;
    };
    const SignalCase cases[] = {
        {&AdahrsChannel_t::ias_kt, ADAHRS_IAS_MIN_KT - 1.0f, ADAHRS_IAS_MAX_KT + 1.0f},
        {&AdahrsChannel_t::tas_kt, ADAHRS_TAS_MIN_KT - 1.0f, ADAHRS_TAS_MAX_KT + 1.0f},
        {&AdahrsChannel_t::alt_msl_ft, ADAHRS_ALT_MIN_FT - 10.0f, ADAHRS_ALT_MAX_FT + 10.0f},
        {&AdahrsChannel_t::vsi_fpm, -ADAHRS_VSI_ABS_MAX_FPM - 10.0f, ADAHRS_VSI_ABS_MAX_FPM + 10.0f},
        {&AdahrsChannel_t::pitch_deg, -ADAHRS_PITCH_ABS_MAX_DEG - 1.0f, ADAHRS_PITCH_ABS_MAX_DEG + 1.0f},
        {&AdahrsChannel_t::roll_deg, -ADAHRS_ROLL_ABS_MAX_DEG - 1.0f, ADAHRS_ROLL_ABS_MAX_DEG + 1.0f},
        {&AdahrsChannel_t::heading_true_deg, -361.0f, 721.0f},
        {&AdahrsChannel_t::pitch_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS - 1.0f, ADAHRS_RATE_ABS_MAX_DPS + 1.0f},
        {&AdahrsChannel_t::roll_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS - 1.0f, ADAHRS_RATE_ABS_MAX_DPS + 1.0f},
        {&AdahrsChannel_t::yaw_rate_dps, -ADAHRS_RATE_ABS_MAX_DPS - 1.0f, ADAHRS_RATE_ABS_MAX_DPS + 1.0f},
        {&AdahrsChannel_t::normal_g, ADAHRS_NORMAL_G_MIN - 1.0f, ADAHRS_NORMAL_G_MAX + 1.0f},
        {&AdahrsChannel_t::slip_ball_norm, -2.5f, 2.5f},
        {&AdahrsChannel_t::alpha_deg, ADAHRS_ALPHA_MIN_DEG - 1.0f, ADAHRS_ALPHA_MAX_DEG + 1.0f},
        {&AdahrsChannel_t::oat_c, -ADAHRS_OAT_ABS_MAX_C - 1.0f, ADAHRS_OAT_ABS_MAX_C + 1.0f},
    };

    for (const auto& sc : cases) {
        for (const float bad_val : {sc.low_bad, sc.high_bad, kNaN, kPosInf, kNegInf}) {
            adahrs_voter_reset(&voter);
            TriplexAdahrsBus_t bus = make_nominal_bus();
            (bus.ch[0].*sc.field).value = bad_val;
            adahrs_voter_step(&voter, &bus, &faults, &out);
            LS_CHECK_EQ(out.healthy_count, 2u);
            LS_CHECK_EQ(out.channel_healthy_mask & 0x01u, 0u);
            LS_CHECK_EQ(out.channel_ssm[0], static_cast<uint8_t>(ARINC_SSM_FW));
        }
        // Test SSM != ARINC_SSM_NO on each of the 14 signals
        for (const uint8_t ssm : {static_cast<uint8_t>(ARINC_SSM_NCD), static_cast<uint8_t>(ARINC_SSM_FT), static_cast<uint8_t>(ARINC_SSM_FW), uint8_t{7u}}) {
            adahrs_voter_reset(&voter);
            TriplexAdahrsBus_t bus = make_nominal_bus();
            (bus.ch[1].*sc.field).ssm = ssm;
            adahrs_voter_step(&voter, &bus, &faults, &out);
            LS_CHECK_EQ(out.healthy_count, 2u);
            LS_CHECK_EQ(out.channel_healthy_mask & 0x02u, 0u);
            LS_CHECK_EQ(out.channel_ssm[1], ssm > 3u ? 3u : ssm);
        }
    }

    // channel_healthy == 0 & faults == nullptr
    adahrs_voter_reset(&voter);
    TriplexAdahrsBus_t bus = make_nominal_bus();
    bus.ch[2].channel_healthy = 0u;
    adahrs_voter_step(&voter, &bus, nullptr, &out);
    LS_CHECK_EQ(out.healthy_count, 2u);
    LS_CHECK_EQ(out.channel_ssm[2], static_cast<uint8_t>(ARINC_SSM_FW));
}

LS_TEST(adahrs_3ch_miscompare_all_axes_and_hysteresis) {
    AdahrsVoterState_t voter{};
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    AdahrsVoterOutput_t out{};

    // Test all 5 miscompare axes (IAS, ALT, PITCH, ROLL, HDG across 0/360 wrap)
    for (int axis = 0; axis < 5; ++axis) {
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        if (axis == 0) {
            bus.ch[0].ias_kt.value = 115.0f;
        } else if (axis == 1) {
            bus.ch[0].alt_msl_ft.value = 3900.0f;
        } else if (axis == 2) {
            bus.ch[0].pitch_deg.value = 12.0f;
        } else if (axis == 3) {
            bus.ch[0].roll_deg.value = 18.0f;
        } else {
            bus.ch[0].heading_true_deg.value = 355.0f;
            bus.ch[1].heading_true_deg.value = 356.0f;
            bus.ch[2].heading_true_deg.value = 25.0f;  // circular miscompare > 12 deg
        }
        const uint8_t suspect = (axis == 4) ? 2u : 0u;
        for (unsigned t = 0; t < ADAHRS_MISCOMPARE_TRIP_TICKS; ++t) {
            adahrs_voter_step(&voter, &bus, &faults, &out);
        }
        LS_CHECK_EQ(voter.channel_latched_failed[suspect], 1u);
        LS_CHECK_EQ(out.healthy_count, 2u);
    }

    // 6 ticks of clear followed by 1 miscompare tick must reset clear_ticks without clearing miscompare
    adahrs_voter_reset(&voter);
    TriplexAdahrsBus_t bus = make_nominal_bus();
    bus.ch[1].ias_kt.value = 120.0f;
    for (int t = 0; t < 5; ++t) {
        adahrs_voter_step(&voter, &bus, &faults, &out);
    }
    LS_CHECK_EQ(voter.miscompare_ticks[1], 5u);
    bus.ch[1].ias_kt.value = 95.0f;
    for (unsigned t = 0; t < ADAHRS_MISCOMPARE_CLEAR_TICKS - 1u; ++t) {
        adahrs_voter_step(&voter, &bus, &faults, &out);
    }
    LS_CHECK_EQ(voter.miscompare_ticks[1], 5u);
    LS_CHECK_EQ(voter.clear_ticks[1], 6u);
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(voter.miscompare_ticks[1], 0u);
    LS_CHECK_EQ(voter.clear_ticks[1], 0u);

    // Exercise all 6 median permutations on fcc_median3f via ch[0..2]
    const float perms[6][3] = {
        {90.0f, 95.0f, 100.0f},
        {90.0f, 100.0f, 95.0f},
        {95.0f, 90.0f, 100.0f},
        {95.0f, 100.0f, 90.0f},
        {100.0f, 90.0f, 95.0f},
        {100.0f, 95.0f, 90.0f},
    };
    for (const auto& p : perms) {
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t pbus = make_nominal_bus();
        pbus.ch[0].ias_kt.value = p[0];
        pbus.ch[1].ias_kt.value = p[1];
        pbus.ch[2].ias_kt.value = p[2];
        adahrs_voter_step(&voter, &pbus, &faults, &out);
        LS_CHECK_NEAR(out.ias_kt, 95.0f, 1e-4f);
    }
}

LS_TEST(adahrs_duplex_divergence_and_zero_ch_fallback) {
    AdahrsVoterState_t voter{};
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    AdahrsVoterOutput_t out{};

    // 2-channel pitot divergence WITHOUT GPS_VALID & RPM < 950 -> aero crosscheck
    adahrs_voter_reset(&voter);
    TriplexAdahrsBus_t bus = make_nominal_bus();
    bus.discrete_flags = ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_VAC_OK;  // no GPS_VALID
    bus.rpm.value = 600.0f;
    bus.flaps_pos_deg.value = 20.0f;
    faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FW);
    bus.ch[1].ias_kt.value = 66.0f;
    bus.ch[2].ias_kt.value = 140.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 2u);
    LS_CHECK_EQ(out.pitot_blocked, 1u);
    LS_CHECK_NEAR(out.ias_kt, 66.0f, 1e-3f);

    // 2-channel pitot divergence WITH GPS_VALID & ch[2] closer to v_ref
    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    bus.rpm.value = 2400.0f;
    bus.ch[1].ias_kt.value = 160.0f;
    bus.ch[2].ias_kt.value = 97.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.pitot_blocked, 1u);
    LS_CHECK_NEAR(out.ias_kt, 97.0f, 1e-3f);

    // 2-channel altitude divergence with GPS_VALID (ch[2] closer, then ch[1] closer) & without GPS_VALID
    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    bus.ch[1].alt_msl_ft.value = 4200.0f;
    bus.ch[2].alt_msl_ft.value = 3510.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.static_port_blocked, 1u);
    LS_CHECK_NEAR(out.alt_msl_ft, 3510.0f, 1e-3f);

    bus.discrete_flags = ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_VAC_OK;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.static_port_blocked, 0u);
    LS_CHECK_NEAR(out.alt_msl_ft, 3855.0f, 1e-3f);

    // 2-channel attitude divergence (pitch & roll) triggers partial_panel
    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    bus.ch[1].pitch_deg.value = 10.0f;
    bus.ch[2].pitch_deg.value = 0.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.partial_panel, 1u);

    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    bus.ch[1].roll_deg.value = 175.0f;
    bus.ch[2].roll_deg.value = -170.0f;  // circular wrap diff = 15 > 10 deg
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.partial_panel, 1u);

    // 1-channel survival & large angle wrap (> 1440 / < -1440 deg)
    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FW);
    faults.adahrs_ssm_override[1] = static_cast<uint8_t>(ARINC_SSM_FW);
    bus.ch[2].heading_true_deg.value = 700.0f;
    bus.gps_track_deg.value = 1890.0f;  // > 4 * 360 -> triggers fmodf fallback
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 1u);
    LS_CHECK_NEAR(out.heading_true_deg, 340.0f, 1e-2f);
    LS_CHECK_NEAR(out.gps_track_deg, 90.0f, 1e-2f);

    // Negative large wrap
    bus.gps_track_deg.value = -1890.0f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_NEAR(out.gps_track_deg, 270.0f, 1e-2f);

    // 0-channel fallback with initialized == 1 (GPS valid & invalid)
    faults.adahrs_ssm_override[2] = static_cast<uint8_t>(ARINC_SSM_FW);
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.healthy_count, 0u);
    LS_CHECK_EQ(out.voted_ssm, static_cast<uint8_t>(ARINC_SSM_FW));
    LS_CHECK_EQ(out.partial_panel, 1u);
    LS_CHECK_NEAR(out.alt_msl_ft, 3500.0f, 1e-2f);

    bus.discrete_flags = 0u;  // no GPS, no VAC, no WOW -> partial_panel=1, last_good fallback
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_EQ(out.partial_panel, 1u);
    LS_CHECK_NEAR(out.heading_true_deg, 340.0f, 1e-2f);

    // 0-channel fallback with initialized == 0 (WOW=1 vs WOW=0, GPS=1 vs GPS=0)
    adahrs_voter_reset(&voter);
    bus.discrete_flags = ADAHRS_DISC_WOW | ADAHRS_DISC_GPS_VALID;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_NEAR(out.ias_kt, 0.0f, 1e-6f);

    adahrs_voter_reset(&voter);
    bus.discrete_flags = 0u;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_NEAR(out.ias_kt, 65.0f, 1e-6f);
    LS_CHECK_NEAR(out.alt_msl_ft, 0.0f, 1e-6f);

    // Auxiliary non-finite bus fields sanitization + null guards
    adahrs_voter_reset(nullptr);
    adahrs_voter_step(&voter, &bus, &faults, nullptr);
    adahrs_voter_step(nullptr, &bus, &faults, &out);
    adahrs_voter_step(&voter, nullptr, &faults, &out);
    LS_CHECK_EQ(out.partial_panel, 1u);

    adahrs_voter_reset(&voter);
    bus = make_nominal_bus();
    bus.gps_lat_deg.value = kNaN;
    bus.gps_lon_deg.value = 300.0f;
    bus.gps_track_deg.value = kPosInf;
    bus.weight_scale_factor = 0.2f;
    adahrs_voter_step(&voter, &bus, &faults, &out);
    LS_CHECK_NEAR(out.gps_lat_deg, 0.0f, 1e-6f);
    LS_CHECK_NEAR(out.gps_lon_deg, 180.0f, 1e-6f);
    LS_CHECK_NEAR(out.gps_track_deg, 0.0f, 1e-6f);
    LS_CHECK_NEAR(out.weight_scale_factor, ADAHRS_WEIGHT_SCALE_MIN, 1e-4f);
}

LS_TEST(fcc_lanes_flight_director_and_modes) {
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    float fd_p = 0.0f;
    float fd_r = 0.0f;
    uint8_t fd_act = 0u;

    // NULL safety
    fcc_compute_flight_director(nullptr, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK_EQ(fd_act, 0u);
    fcc_compute_flight_director(&sensors, nullptr, &fd_p, &fd_r, &fd_act);
    LS_CHECK_EQ(fd_act, 0u);
    fcc_compute_flight_director(&sensors, &guid, nullptr, nullptr, nullptr);

    // WOW == 1 -> FD inactive
    sensors.discrete_flags |= ADAHRS_DISC_WOW;
    fcc_compute_flight_director(&sensors, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK_EQ(fd_act, 0u);
    sensors.discrete_flags &= ~ADAHRS_DISC_WOW;

    // PIT, TOGA, VS, ALT, inverted min > max pitch
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_PIT);
    guid.target_pitch_deg = 5.0f;
    guid.min_pitch_deg = 4.0f;
    guid.max_pitch_deg = 1.0f;  // inverted -> clamps to min_p = 4.0
    fcc_compute_flight_director(&sensors, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK_EQ(fd_act, 1u);
    LS_CHECK_NEAR(fd_p, 4.0f, 1e-4f);

    guid = make_auto_guidance();
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_TOGA);
    fcc_compute_flight_director(&sensors, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK_NEAR(fd_p, 8.5f, 1e-4f);

    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_VS);
    guid.has_target_vs = 1u;
    guid.target_vs_fpm = 500.0f;
    fcc_compute_flight_director(&sensors, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK(std::isfinite(fd_p));

    guid.engine_out = 1u;
    fcc_compute_flight_director(&sensors, &guid, &fd_p, &fd_r, &fd_act);
    LS_CHECK(std::isfinite(fd_p));
}

LS_TEST(fcc_lanes_all_modes_and_priority_dominance) {
    FccLanesState_t lanes{};
    fcc_lanes_reset(&lanes);
    fcc_lanes_reset(nullptr);
    fcc_lanes_reset_fault_state(nullptr);

    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    FccControlSurfaceTarget_t out[MAX_FCC_LANES]{};

    // NULL guards
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 0.02f, nullptr);
    fcc_lanes_step(nullptr, &sensors, &guid, &faults, 0.02f, out);
    fcc_lanes_step(&lanes, nullptr, &guid, &faults, 0.02f, out);
    fcc_lanes_step(&lanes, &sensors, nullptr, &faults, 0.02f, out);

    // Direct / manual bypass
    guid.direct_surface_override = 1u;
    guid.direct_aileron = 0.25f;
    guid.engine_out = 1u;
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 0.02f, out);
    for (int i = 0; i < MAX_FCC_LANES; ++i) {
        LS_CHECK_NEAR(out[i].aileron, 0.25f, 1e-5f);
        LS_CHECK_EQ(out[i].w_h_zero, 1u);
    }

    // All lateral modes (NONE..TOGA) + track_line (L1 & linear) + partial_panel
    const GfcLateralMode_t lat_modes[] = {
        GFC_LAT_NONE, GFC_LAT_ROL, GFC_LAT_HDG, GFC_LAT_NAV, GFC_LAT_LOC, GFC_LAT_BC, GFC_LAT_TOGA
    };
    const GfcVerticalMode_t vert_modes[] = {
        GFC_VERT_NONE, GFC_VERT_PIT, GFC_VERT_VS, GFC_VERT_ALT, GFC_VERT_ALTS,
        GFC_VERT_GS, GFC_VERT_GP, GFC_VERT_IAS, GFC_VERT_TOGA
    };
    for (const auto lm : lat_modes) {
        for (const auto vm : vert_modes) {
            guid = make_auto_guidance();
            guid.lat_mode = static_cast<uint8_t>(lm);
            guid.vert_mode = static_cast<uint8_t>(vm);
            guid.direct_throttle = 0.65f;
            guid.use_track = 1u;
            fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
            for (int i = 0; i < MAX_FCC_LANES; ++i) {
                LS_CHECK_EQ(out[i].valid, 1u);
                LS_CHECK(std::isfinite(out[i].aileron) && std::isfinite(out[i].elevator));
            }
        }
    }

    // Track line + partial panel + flaps + icing + rudder override
    guid = make_auto_guidance();
    guid.has_track_line = 1u;
    guid.track_line_eta_deg = 25.0f;
    guid.track_line_cross_m = 120.0f;
    guid.partial_panel = 1u;
    guid.has_rudder_override = 1u;
    guid.direct_rudder_override = -0.2f;
    sensors.flaps_pos_deg = 20.0f;
    sensors.discrete_flags |= ADAHRS_DISC_ICE_SUSPECTED;
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
    for (int i = 0; i < MAX_FCC_LANES; ++i) {
        LS_CHECK_NEAR(out[i].rudder, -0.2f, 1e-4f);
    }

    // Engine out dominance
    fcc_lanes_reset(&lanes);
    guid = make_auto_guidance();
    guid.engine_out = 1u;
    sensors = make_nominal_sensors();
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
    for (int i = 0; i < MAX_FCC_LANES; ++i) {
        LS_CHECK_NEAR(out[i].throttle, 0.0f, 1e-6f);
        LS_CHECK_EQ(out[i].w_h_zero, 1u);
    }

    // Underspeed + stall_warn dominance (both full-panel and partial-panel)
    for (const uint8_t pp_flag : {uint8_t{0u}, uint8_t{1u}}) {
        fcc_lanes_reset(&lanes);
        guid = make_auto_guidance();
        guid.partial_panel = pp_flag;
        guid.max_throttle = 0.90f;
        sensors = make_nominal_sensors();
        sensors.ias_kt = 48.0f;
        sensors.discrete_flags |= ADAHRS_DISC_STALL_HORN;
        fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
        const float cap = (pp_flag != 0u) ? 0.0f : 1.0f;
        for (int i = 0; i < MAX_FCC_LANES; ++i) {
            LS_CHECK_EQ(out[i].underspeed_active, 1u);
            LS_CHECK_EQ(out[i].w_h_zero, 1u);
            LS_CHECK_NEAR(out[i].throttle, 0.90f, 1e-4f);
            LS_CHECK(out[i].pitch_cmd_deg <= cap + 1e-4f);
        }
    }

    // Throttle saturation (at_high climb & at_low descent) + inverted min/max
    fcc_lanes_reset(&lanes);
    guid = make_auto_guidance();
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_VS);
    guid.target_vs_fpm = 1200.0f;
    guid.target_ias_kt = 110.0f;
    sensors.ias_kt = 85.0f;
    sensors.vsi_fpm = -200.0f;
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);

    guid.target_vs_fpm = -1500.0f;
    guid.target_ias_kt = 75.0f;
    sensors.ias_kt = 125.0f;
    sensors.vsi_fpm = 200.0f;
    fcc_lanes_step(&lanes, &sensors, &guid, &faults, 1.0f / 60.0f, out);
    LS_CHECK(std::isfinite(out[0].elevator));
}

LS_TEST(fcc_lanes_all_7_fault_injections) {
    FccLanesState_t lanes{};
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccFaultInjectionBus_t faults{};
    FccControlSurfaceTarget_t out[MAX_FCC_LANES]{};

    const uint8_t modes[] = {
        static_cast<uint8_t>(FCC_FAULT_NONE),
        static_cast<uint8_t>(FCC_FAULT_HARDOVER_POS),
        static_cast<uint8_t>(FCC_FAULT_HARDOVER_NEG),
        static_cast<uint8_t>(FCC_FAULT_FREEZE),
        static_cast<uint8_t>(FCC_FAULT_NAN_INF),
        static_cast<uint8_t>(FCC_FAULT_SLOW_DRIFT),
        static_cast<uint8_t>(FCC_FAULT_POLARITY_INV),
        uint8_t{99u},  // default out-of-range enum
    };

    for (const uint8_t m : modes) {
        fcc_lanes_reset(&lanes);
        fcc_fault_injection_bus_init(&faults);
        faults.lane_fault_mode[0] = m;
        faults.lane_fault_param[0] = (m == static_cast<uint8_t>(FCC_FAULT_SLOW_DRIFT)) ? 0.5f : 0.75f;
        fcc_lanes_step(&lanes, &sensors, &guid, &faults, 0.02f, out);
        fcc_lanes_step(&lanes, &sensors, &guid, &faults, 0.02f, out);  // second step exercises frozen==1
        if (m == static_cast<uint8_t>(FCC_FAULT_NAN_INF)) {
            LS_CHECK(std::isnan(out[0].aileron));
        } else {
            LS_CHECK(std::isfinite(out[0].aileron));
        }
        LS_CHECK(std::isfinite(out[1].aileron));
        LS_CHECK(std::isfinite(out[2].aileron));
    }
    fcc_lanes_reset_fault_state(&lanes);
    LS_CHECK_EQ(lanes.fault_frozen[0], 0u);
}

LS_TEST(mvs_triplex_discrete_majority_and_nan_isolation) {
    FccMvsState_t mvs{};
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccControlSurfaceTarget_t out{};

    // Majority 2-of-3 discrete voting in TRIPLEX (all combinations where 2 agree vs 1 disagrees)
    for (int disagree = 0; disagree < 3; ++disagree) {
        fcc_mvs_simplex_reset(&mvs);
        FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
        for (int i = 0; i < 3; ++i) {
            lanes[i] = make_lane_target(0.1f, 0.05f, 0.0f, 0.6f);
            lanes[i].underspeed_active = (i == disagree) ? 0u : 1u;
            lanes[i].w_h_zero = (i == disagree) ? 1u : 0u;
        }
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_TRIPLEX));
        LS_CHECK_EQ(out.underspeed_active, 1u);
        LS_CHECK_EQ(out.w_h_zero, 0u);
    }

    // 0-tick isolation across all 9 float fields + valid==0
    for (int field = 0; field < 10; ++field) {
        fcc_mvs_simplex_reset(&mvs);
        FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
        for (int i = 0; i < 3; ++i) {
            lanes[i] = make_lane_target(0.1f, 0.05f, 0.0f, 0.6f);
        }
        if (field == 0) lanes[1].aileron = kNaN;
        else if (field == 1) lanes[1].elevator = kPosInf;
        else if (field == 2) lanes[1].rudder = kNegInf;
        else if (field == 3) lanes[1].elevator_trim = kNaN;
        else if (field == 4) lanes[1].throttle = kNaN;
        else if (field == 5) lanes[1].pitch_cmd_deg = kNaN;
        else if (field == 6) lanes[1].roll_cmd_deg = kNaN;
        else if (field == 7) lanes[1].vs_cmd_fpm = kNaN;
        else if (field == 8) lanes[1].effective_target_ias_kt = kNaN;
        else lanes[1].valid = 0u;

        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(mvs.lane_healthy[1], 0u);
        LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX));
        LS_CHECK(std::isfinite(out.aileron));
    }

    // NULL safety
    fcc_mvs_simplex_reset(nullptr);
    FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, nullptr);
    fcc_mvs_simplex_step(nullptr, lanes, &sensors, &guid, &out);
    LS_CHECK_EQ(out.valid, 1u);
}

LS_TEST(mvs_duplex_to_simplex_mon_latch_and_reset) {
    FccMvsState_t mvs{};
    fcc_mvs_simplex_reset(&mvs);
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccControlSurfaceTarget_t out{};

    // Isolate lane 0 -> DEGRADED_DUPLEX
    FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
    lanes[0] = make_lane_target(0.0f, 0.0f, 0.0f, 0.5f);
    lanes[0].valid = 0u;
    lanes[1] = make_lane_target(0.10f, 0.05f, 0.0f, 0.60f);
    lanes[2] = make_lane_target(0.10f, 0.05f, 0.0f, 0.60f);
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX));

    // Miscompare in duplex < 15 ticks then recover clears duplex_miscompare_ticks
    lanes[1].aileron = 0.80f;
    for (int t = 0; t < 5; ++t) {
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    }
    LS_CHECK_EQ(mvs.duplex_miscompare_ticks, 5u);
    lanes[1].aileron = 0.10f;
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    LS_CHECK_EQ(mvs.duplex_miscompare_ticks, 0u);

    // Hold duplex miscompare for 15 ticks -> da >= db isolates lane A (1), promotes SIMPLEX_MON
    lanes[1].aileron = 0.90f;
    for (unsigned t = 0; t < FCC_MVS_TRIP_TICKS; ++t) {
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    }
    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON));
    LS_CHECK_EQ(mvs.active_lane, static_cast<uint8_t>(FCC_LANE_MON_SIMPLEX));
    LS_CHECK_EQ(mvs.lane_healthy[1], 0u);

    // Once latched in SIMPLEX_MON, healthy lanes CANNOT exit SIMPLEX_MON without explicit reset
    lanes[0] = make_lane_target(0.0f, 0.0f, 0.0f, 0.6f);
    lanes[1] = make_lane_target(0.0f, 0.0f, 0.0f, 0.6f);
    lanes[2] = make_lane_target(0.0f, 0.0f, 0.0f, 0.6f);
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON));

    // Also test da < db branch (lane B farther from MON)
    fcc_mvs_simplex_reset(&mvs);
    lanes[0].valid = 0u;
    lanes[1] = make_lane_target(0.0f, 0.0f, 0.0f, 0.65f);
    lanes[2] = make_lane_target(-0.90f, -0.90f, 0.0f, 0.65f);
    for (unsigned t = 0; t <= FCC_MVS_TRIP_TICKS; ++t) {
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    }
    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON));
    LS_CHECK_EQ(mvs.lane_healthy[2], 0u);

    // Explicit reset restores TRIPLEX
    fcc_mvs_simplex_reset(&mvs);
    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_TRIPLEX));
}

LS_TEST(mon_simplex_envelope_and_g_protection) {
    FccMvsState_t mvs{};
    fcc_mvs_simplex_reset(&mvs);
    mvs.redundancy_mode = static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON);

    FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
    FccControlSurfaceTarget_t out{};

    // NULL sensors + NULL guidance inside MON
    fcc_mvs_simplex_step(&mvs, lanes, nullptr, nullptr, &out);
    LS_CHECK_EQ(out.valid, 1u);
    LS_CHECK(std::isfinite(out.elevator));

    // GFC_LAT_ROL + engine_out + nominal IAS >= v_safe + +3.2G limit
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    sensors.ias_kt = 95.0f;
    sensors.pitch_deg = -10.0f;
    sensors.normal_g = 3.3f;
    FccGuidanceCmd_t guid = make_auto_guidance();
    guid.lat_mode = static_cast<uint8_t>(GFC_LAT_ROL);
    guid.target_bank_deg = -35.0f;  // clamped to -15 deg
    guid.engine_out = 1u;
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    LS_CHECK_NEAR(out.roll_cmd_deg, -FCC_MON_MAX_BANK_DEG, 1e-4f);
    LS_CHECK_NEAR(out.throttle, 0.0f, 1e-6f);
    LS_CHECK_EQ(out.w_h_zero, 1u);
    LS_CHECK(out.elevator <= 0.0f);

    // Underspeed + -1.0G limit + engine_out == 0
    sensors.ias_kt = 50.0f;
    sensors.pitch_deg = 12.0f;
    sensors.normal_g = -1.1f;
    guid.engine_out = 0u;
    fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    LS_CHECK_EQ(out.underspeed_active, 1u);
    LS_CHECK_NEAR(out.throttle, 1.0f, 1e-4f);
    LS_CHECK(out.elevator >= 0.0f);
    LS_CHECK(out.pitch_cmd_deg >= -8.0f && out.pitch_cmd_deg <= -1.0f);
}

LS_TEST(actuators_qbar_and_esp_boundary_mcdc) {
    FccActuatorState_t st{};
    fcc_actuators_reset(&st);
    fcc_actuators_reset(nullptr);

    CockpitActuatorBus_t out{};
    // NULL out_bus guard
    fcc_actuators_apply(&st, nullptr, nullptr, nullptr, 0.02f, nullptr);

    // guidance == NULL, auto_target != NULL & valid
    FccControlSurfaceTarget_t auto_tgt = make_lane_target(0.2f, -0.1f, 0.05f, 0.7f);
    fcc_actuators_apply(nullptr, nullptr, nullptr, &auto_tgt, 0.02f, &out);
    LS_CHECK_NEAR(out.aileron, 0.2f, 1e-5f);

    // guidance != NULL, auto_target valid == 0
    FccGuidanceCmd_t guid = make_auto_guidance();
    auto_tgt.valid = 0u;
    fcc_actuators_apply(&st, nullptr, &guid, &auto_tgt, 0.02f, &out);
    LS_CHECK_NEAR(out.aileron, 0.0f, 1e-5f);

    // ESP bank < -45 deg, pitch > 20 & < -15, airspeed < vmin & > vmax, WOW == 0 vs 1
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    sensors.roll_deg = -60.0f;
    sensors.pitch_deg = 25.0f;
    sensors.ias_kt = 35.0f;
    guid.control_mode_manual = 1u;
    guid.esp_enabled = 1u;
    guid.direct_aileron = 0.0f;
    guid.direct_elevator = 0.0f;
    fcc_actuators_reset(&st);
    fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.10f, &out);
    LS_CHECK_EQ(out.esp_currently_intervening, 1u);
    LS_CHECK(out.aileron > 0.0f);
    LS_CHECK(out.elevator < 0.0f && out.elevator >= -FCC_ESP_MAX_AUTHORITY - 1e-5f);

    // Positive roll > +45, pitch < -15, IAS > 145
    sensors.roll_deg = 60.0f;
    sensors.pitch_deg = -25.0f;
    sensors.ias_kt = 165.0f;
    fcc_actuators_reset(&st);
    fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.10f, &out);
    LS_CHECK_EQ(out.esp_currently_intervening, 1u);
    LS_CHECK(out.aileron < 0.0f);
    LS_CHECK(out.elevator > 0.0f && out.elevator <= FCC_ESP_MAX_AUTHORITY + 1e-5f);

    // qbar negative rate limit branch (target < prev - max_step)
    sensors = make_nominal_sensors();
    sensors.ias_kt = 120.0f;
    guid.esp_enabled = 0u;
    guid.direct_aileron = -1.0f;
    fcc_actuators_apply(&st, &sensors, &guid, nullptr, 1.0f / 60.0f, &out);
    LS_CHECK(out.aileron > -1.0f);

    // Vfe with NaN IAS -> 0 deg flaps, and starter crank from ADAHRS_DISC_STARTER_CRANK
    sensors.ias_kt = kNaN;
    sensors.discrete_flags |= ADAHRS_DISC_STARTER_CRANK;
    guid.flaps_detent_deg = 30u;
    guid.avionics_master = 1u;
    fcc_actuators_apply(&st, &sensors, &guid, nullptr, 1.0f / 60.0f, &out);
    LS_CHECK_EQ(out.flaps_detent_deg, 0u);
    LS_CHECK_EQ(out.avionics_master, 0u);
    LS_CHECK_EQ(out.starter_crank_lockout, 1u);
}

LS_TEST(fcc_step_null_safety_and_end_to_end_mcdc) {
    FccState_t fcc{};
    TriplexAdahrsBus_t bus = make_nominal_bus();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    CockpitActuatorBus_t act{};

    // NULL guards on fcc.c entrypoints
    fcc_guidance_cmd_init(nullptr);
    fcc_init(nullptr);
    fcc_reset_fault_latches(nullptr);
    fcc_step(nullptr, &bus, &guid, &faults, 0.02f, &act);
    fcc_step(&fcc, &bus, &guid, &faults, 0.02f, nullptr);

    fcc_init(&fcc);
    // guidance == nullptr -> initializes default_guidance inside fcc_step
    fcc_step(&fcc, &bus, nullptr, nullptr, 0.02f, &act);
    LS_CHECK(std::isfinite(act.aileron));
    LS_CHECK(std::isfinite(act.elevator));

    // Full end-to-end with 0 healthy ADAHRS + manual + faults
    faults.adahrs_inject_nan[0] = 1u;
    faults.adahrs_inject_nan[1] = 1u;
    faults.adahrs_inject_nan[2] = 1u;
    guid.control_mode_manual = 1u;
    guid.esp_enabled = 1u;
    fcc_step(&fcc, &bus, &guid, &faults, 0.02f, &act);
    LS_CHECK_EQ(fcc.last_sensors.voted_ssm, static_cast<uint8_t>(ARINC_SSM_FW));
    LS_CHECK_EQ(fcc.last_sensors.partial_panel, 1u);

    fcc_reset_fault_latches(&fcc);
    LS_CHECK_EQ(fcc.mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_TRIPLEX));
}

LS_TEST(fcc_dal_a_remaining_mcdc_paths) {
    // 1. adahrs_voter.c remaining MC/DC & branches:
    //    - wrap_180 fast loop + fmodf wrap >= 180 and < -180 (roll_deg difference)
    //    - channel_latched_failed[i] != 0 when channel recovers healthy (line 325)
    //    - 2-ch IAS divergence with GPS_VALID && gps_gs_kt <= 20 (line 437)
    //    - 0-ch initialized fallback with GPS_VALID && gps_gs_kt <= 15 (line 481)
    {
        AdahrsVoterState_t voter{};
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        AdahrsVoterOutput_t out{};

        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        // Trigger channel 0 latch via sustained miscompare (5 ticks)
        bus.ch[0].pitch_deg.value = 35.0f;
        for (unsigned k = 0; k < ADAHRS_MISCOMPARE_TRIP_TICKS; ++k) {
            adahrs_voter_step(&voter, &bus, &faults, &out);
        }
        LS_CHECK_EQ(voter.channel_latched_failed[0], 1u);
        // Now ch[0] returns healthy (ch_ok == 1), but voter->channel_latched_failed[0] != 0 still holds!
        bus.ch[0].pitch_deg.value = 2.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_EQ(out.healthy_count, 2u);

        // 2-ch pitot divergence WITH GPS_VALID set, but gps_gs_kt <= 20.0f
        adahrs_voter_reset(&voter);
        bus = make_nominal_bus();
        faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FW);
        bus.gps_gs_kt.value = 12.0f;
        bus.ch[1].ias_kt.value = 60.0f;
        bus.ch[2].ias_kt.value = 130.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_EQ(out.pitot_blocked, 1u);

        // 2-ch roll divergence triggering fcc_wrap_180f fast/fmodf positive and negative (>=180 and <-180)
        bus.ch[1].ias_kt.value = 95.0f;
        bus.ch[2].ias_kt.value = 95.0f;
        bus.ch[1].roll_deg.value = 2000.0f;
        bus.ch[2].roll_deg.value = 0.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        bus.ch[1].roll_deg.value = -2000.0f;
        bus.ch[2].roll_deg.value = 0.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);

        // 0-ch initialized fallback with GPS_VALID && gps_gs_kt <= 15.0f
        faults.adahrs_ssm_override[1] = static_cast<uint8_t>(ARINC_SSM_FW);
        faults.adahrs_ssm_override[2] = static_cast<uint8_t>(ARINC_SSM_FW);
        bus.gps_gs_kt.value = 10.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_EQ(out.voted_ssm, static_cast<uint8_t>(ARINC_SSM_FW));
    }

    // 2. fcc_actuators.c remaining MC/DC:
    //    - NULL guidance + non-NULL valid/invalid auto_target (lines 108, 115)
    //    - manual with esp_enabled && wow == 1 (line 124)
    //    - normal_g >= 3.8 with ele <= 0, normal_g <= -1.5 with ele >= 0 (lines 182, 185)
    //    - starter_crank == 0 with magneto_switch == MAG_START (line 262)
    {
        FccActuatorState_t st{};
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        FccControlSurfaceTarget_t auto_cmd{};
        CockpitActuatorBus_t out{};

        fcc_actuators_reset(&st);
        auto_cmd.valid = 0u;
        fcc_actuators_apply(&st, &sensors, nullptr, &auto_cmd, 0.02f, &out);
        auto_cmd.valid = 1u;
        auto_cmd.aileron = 0.1f;
        fcc_actuators_apply(&st, &sensors, nullptr, &auto_cmd, 0.02f, &out);
        // guidance != nullptr, auto_mode, auto_cmd == nullptr
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.02f, &out);

        // Manual + esp_enabled + WOW == 1 (ESP suppressed on ground)
        guid.control_mode_manual = 1u;
        guid.esp_enabled = 1u;
        sensors.discrete_flags |= ADAHRS_DISC_WOW;
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.02f, &out);

        // G-limit negative/positive polarity mismatch (no-op on opposing stick)
        sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_WOW);
        guid.esp_enabled = 0u;
        sensors.normal_g = FCC_G_LIM_POS + 0.5f;
        guid.direct_elevator = -0.5f;
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.2f, &out);
        sensors.normal_g = FCC_G_LIM_NEG - 0.5f;
        guid.direct_elevator = 0.5f;
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.2f, &out);

        // magneto_switch == MAG_START with starter_crank == 0
        guid.starter_crank = 0u;
        guid.magneto_switch = static_cast<uint8_t>(MAG_START);
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.02f, &out);
        LS_CHECK_EQ(out.starter_crank_lockout, 1u);
    }

    // 3. fcc_mvs_simplex.c remaining MC/DC:
    //    - NULL guards (mvs != NULL && lane_cmd == NULL)
    //    - simplex GFC_LAT_ROL with NaN target_bank_deg (line 115)
    //    - simplex normal_g >= pos with ele <= 0 and normal_g <= neg with ele >= 0 (lines 146, 149)
    //    - DUPLEX -> TRIPLEX recovery (healthy_count == 3 && redundancy_mode != TRIPLEX, line 235)
    //    - DUPLEX san[a].underspeed_active || san[b].underspeed_active and w_h_zero (lines 351, 352)
    //    - 1 healthy lane -> SIMPLEX_MON promotion (lines 358-361)
    {
        FccMvsState_t mvs{};
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
        FccControlSurfaceTarget_t out{};

        fcc_mvs_simplex_reset(&mvs);
        fcc_mvs_simplex_step(&mvs, nullptr, &sensors, &guid, &out);  // lane_cmd == NULL

        for (int i = 0; i < 3; ++i) {
            lanes[i] = make_lane_target(0.05f, 0.05f, 0.0f, 0.6f);
        }
        // Force duplex (isolate lane 2)
        lanes[2].valid = 0u;
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX));

        // Exercise DUPLEX OR flags individually (san[0].underspeed=1 alone, then san[1].underspeed=1 alone)
        lanes[0].underspeed_active = 1u;
        lanes[1].underspeed_active = 0u;
        lanes[0].w_h_zero = 1u;
        lanes[1].w_h_zero = 0u;
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(out.underspeed_active, 1u);
        LS_CHECK_EQ(out.w_h_zero, 1u);

        lanes[0].underspeed_active = 0u;
        lanes[1].underspeed_active = 1u;
        lanes[0].w_h_zero = 0u;
        lanes[1].w_h_zero = 1u;
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(out.underspeed_active, 1u);
        LS_CHECK_EQ(out.w_h_zero, 1u);

        // Recover lane 2 healthy while mvs is in DEGRADED_DUPLEX -> healthy_count == 3 && mode != TRIPLEX
        lanes[2].valid = 1u;
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX));

        // 1 healthy lane -> promotes MON SIMPLEX directly (step 5)
        fcc_mvs_simplex_reset(&mvs);
        lanes[0].valid = 0u;
        lanes[1].valid = 0u;
        guid.lat_mode = static_cast<uint8_t>(GFC_LAT_ROL);
        guid.target_bank_deg = kNaN;  // C2 false on line 115
        sensors.normal_g = FCC_MON_G_LIM_POS + 0.5f;
        guid.has_target_alt = 1u;
        guid.target_alt_ft = 1000.0f;  // target below -> negative pitch_err / ele <= 0
        sensors.alt_msl_ft = 4000.0f;
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON));

        sensors.normal_g = FCC_MON_G_LIM_NEG - 0.5f;
        guid.target_alt_ft = 8000.0f;  // target above -> ele >= 0
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
    }

    // 4. fcc_lanes.c & fcc_compute_flight_director remaining MC/DC & branches:
    //    Hits lines 66/118/136/149/164/171/187/204/270/364/412/426/440-493/589-956/1168
    {
        FccLanesState_t st{};
        fcc_lanes_reset(&st);
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

        // Partial panel + WOW == 1 (covers all 6 pp != 0 && wow == 0 C2-false pairs!)
        // + gps_gs_kt <= 15 with GPS_VALID, max_bank <= 15 with pp, max_vs < min_vs, flaps 2..12
        sensors.discrete_flags |= ADAHRS_DISC_WOW;
        sensors.gps_gs_kt = 10.0f;
        sensors.flaps_pos_deg = 10.0f;
        guid.partial_panel = 1u;
        guid.max_bank_deg = 12.0f;
        guid.min_vs_fpm = -200.0f;
        guid.max_vs_fpm = -500.0f;  // max_vs < min_vs
        guid.max_pitch_deg = -15.0f;  // max_p < min_p
        guid.speed_priority = 1u;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALTS);
        guid.has_track_line = 1u;
        guid.track_line_eta_deg = 10.0f;
        guid.has_target_alt = 0u;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Flight director with GFC_VERT_NONE + GFC_LAT_NONE + ap_engaged == 0 -> fd_active == 0
        float fdp = 0.0f;
        float fdr = 0.0f;
        uint8_t fda = 1u;
        sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_WOW);
        guid.ap_engaged = 0u;
        guid.lat_mode = static_cast<uint8_t>(GFC_LAT_NONE);
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_NONE);
        fcc_compute_flight_director(&sensors, &guid, &fdp, &fdr, &fda);
        LS_CHECK_EQ(fda, 0u);
        // lat_mode == NONE, vert_mode == ALTS, ap_engaged == 0 -> C4 true!
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALTS);
        fcc_compute_flight_director(&sensors, &guid, &fdp, &fdr, &fda);
        LS_CHECK_EQ(fda, 1u);

        // Switch off partial_panel and exercise non-PP track_line L1 fallback (GPS invalid vs slow GS)
        guid.partial_panel = 0u;
        guid.ap_engaged = 1u;
        guid.max_bank_deg = 25.0f;
        guid.min_vs_fpm = -800.0f;
        guid.max_vs_fpm = 800.0f;
        guid.min_pitch_deg = -10.0f;
        guid.max_pitch_deg = 15.0f;
        sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_GPS_VALID);
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // GFC_VERT_PIT sustained positive & negative with partial panel + normal + direct_throttle <= 0.05 + stall + engine_out + underspeed
        fcc_lanes_reset(&st);
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_PIT);
        guid.direct_throttle = 0.01f;  // finite <= 0.05f (hits C2 false on direct_throttle > 0.05)
        guid.target_pitch_deg = 24.0f;
        guid.partial_panel = 1u;
        sensors.ias_kt = 42.0f;  // forces underspeed=1 in GFC_VERT_PIT -> enters else if (pp) branch!
        sensors.alt_msl_ft = 6000.0f;
        guid.target_alt_ft = 3000.0f;
        sensors.pitch_deg = -10.0f;
        sensors.vsi_fpm = -1500.0f;
        for (int k = 0; k < 60; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Negative bdot_err while already clamped at max_pitch -> hits at_p_hi unwind check!
        sensors.vsi_fpm = 2000.0f;
        sensors.ias_kt = 140.0f;
        guid.target_vs_fpm = -1500.0f;
        guid.has_target_vs = 1u;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);

        // PP + stall_warn with positive vs negative pitch_raw, and negative pitch clamp
        guid.direct_throttle = kNaN;
        sensors.ias_kt = 40.0f;
        sensors.discrete_flags |= ADAHRS_DISC_STALL_HORN;
        guid.target_vs_fpm = 1200.0f;
        sensors.vsi_fpm = -500.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        // engine_out == 1 with underspeed == 0 in PP & normal + stall_warn
        sensors.ias_kt = 95.0f;
        guid.engine_out = 1u;
        guid.target_vs_fpm = -1500.0f;
        sensors.vsi_fpm = 800.0f;
        for (int k = 0; k < 40; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Negative clamp in PP & normal
        guid.engine_out = 0u;
        sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_STALL_HORN);
        guid.partial_panel = 0u;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_VS);
        sensors.ias_kt = 145.0f;
        guid.target_ias_kt = 85.0f;
        guid.target_vs_fpm = -1500.0f;
        sensors.vsi_fpm = 1200.0f;
        for (int k = 0; k < 80; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Flip sign to test min_pitch + positive error & min_thr + negative int_err
        sensors.vsi_fpm = -1500.0f;
        guid.target_vs_fpm = 1200.0f;
        sensors.ias_kt = 120.0f;
        for (int k = 0; k < 40; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Switch back to trim-saturated high/low pitch with pitch_err >= 12 vs < 12
        sensors.pitch_deg = -25.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        guid.partial_panel = 1u;
        sensors.pitch_deg = 25.0f;
        for (int k = 0; k < 60; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // GFC_VERT_NONE throttle anti-windup high/low + pitch saturation positive/negative
        guid.partial_panel = 0u;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_NONE);
        guid.has_target_vs = 0u;
        guid.has_target_alt = 1u;
        guid.target_alt_ft = 12000.0f;
        sensors.alt_msl_ft = 1000.0f;
        sensors.ias_kt = 65.0f;
        for (int k = 0; k < 50; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_alt_ft = 500.0f;
        sensors.alt_msl_ft = 9000.0f;
        sensors.ias_kt = 140.0f;
        for (int k = 0; k < 60; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Flip errors at saturation boundary for anti-windup C2/C4
        sensors.ias_kt = 75.0f;
        guid.target_ias_kt = 110.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        LS_CHECK(std::isfinite(lanes_out[0].elevator));
    }
}

LS_TEST(fcc_dal_a_final_mcdc_polish) {
    // 1. adahrs_voter.c line 450 (2-ch alt divergence where ch[1] is closer than ch[2] to GPS)
    {
        AdahrsVoterState_t voter{};
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        AdahrsVoterOutput_t out{};
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FW);
        bus.gps_alt_msl_ft.value = 3500.0f;
        bus.ch[1].alt_msl_ft.value = 3505.0f;
        bus.ch[2].alt_msl_ft.value = 4500.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_NEAR(out.alt_msl_ft, 3505.0f, 1e-2f);
    }

    // 2. fcc_actuators.c lines 115 (guidance==nullptr && auto_target==nullptr), 235, 237
    {
        FccActuatorState_t st{};
        fcc_actuators_reset(&st);
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        CockpitActuatorBus_t out{};

        fcc_actuators_apply(&st, &sensors, nullptr, nullptr, 0.02f, &out);
        guid.taxi_light = 1u;
        guid.dg_sync_requested = 1u;
        fcc_actuators_apply(&st, &sensors, &guid, nullptr, 0.02f, &out);
        LS_CHECK_EQ(out.taxi_light, 1u);
        LS_CHECK_EQ(out.dg_sync_requested, 1u);
    }

    // 3. fcc_mvs_simplex.c line 132 (SIMPLEX_MON with engine_out == 1)
    {
        FccMvsState_t mvs{};
        fcc_mvs_simplex_reset(&mvs);
        mvs.redundancy_mode = static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON);
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        guid.engine_out = 1u;
        FccControlSurfaceTarget_t lanes[MAX_FCC_LANES]{};
        FccControlSurfaceTarget_t out{};
        fcc_mvs_simplex_step(&mvs, lanes, &sensors, &guid, &out);
        LS_CHECK_NEAR(out.throttle, 0.0f, 1e-5f);
    }

    // 4. fcc_lanes.c final MC/DC & branch sweep
    {
        FccLanesState_t st{};
        fcc_lanes_reset(&st);
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

        // speed_priority=1 with wow=0 & engine_out=0 (line 1168), flaps=15 (line 84), clean target_ias=150 (line 121)
        guid.speed_priority = 1u;
        guid.engine_out = 0u;
        sensors.flaps_pos_deg = 15.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        LS_CHECK_EQ(lanes_out[0].w_h_zero, 1u);

        sensors.flaps_pos_deg = 0.0f;
        guid.target_ias_kt = 160.0f;  // > 145
        guid.speed_priority = 0u;
        // FD active via GFC_LAT_HDG while GFC_VERT_NONE and ap_engaged=0 (line 269)
        guid.ap_engaged = 0u;
        guid.lat_mode = static_cast<uint8_t>(GFC_LAT_HDG);
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_NONE);
        float fdp = 0.0f;
        float fdr = 0.0f;
        uint8_t fda = 0u;
        fcc_compute_flight_director(&sensors, &guid, &fdp, &fdr, &fda);
        LS_CHECK_EQ(fda, 1u);

        // Lateral track/heading ref branch: use_track=1 with GPS_VALID=1 & gs<=15, GPS_VALID=0 & gs=50 (line 204)
        guid.ap_engaged = 1u;
        guid.has_track_line = 0u;
        guid.use_track = 1u;
        sensors.gps_gs_kt = 10.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        sensors.gps_gs_kt = 50.0f;
        sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_GPS_VALID);
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        sensors.discrete_flags |= ADAHRS_DISC_GPS_VALID;

        // pp=1, wow=0, max_bank=10 (<15 -> eff_max=10), omega_err >= 3.5 (roll=-45, target_bank=+15)
        guid.partial_panel = 1u;
        guid.max_bank_deg = 10.0f;
        guid.lat_mode = static_cast<uint8_t>(GFC_LAT_ROL);
        guid.target_bank_deg = 15.0f;
        sensors.roll_deg = -45.0f;
        sensors.ias_kt = 20.0f;  // ias_mps < 18.0 -> floor 18.0
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // GFC_VERT_PIT with underspeed==0 (ias=95) + direct_throttle=NaN then 0.01 (lines 364/589/815) + b_err both signs (646/660/871/883)
        sensors.ias_kt = 95.0f;
        sensors.roll_deg = 0.0f;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_PIT);
        guid.direct_throttle = kNaN;
        guid.target_pitch_deg = 25.0f;
        guid.has_target_alt = 1u;
        guid.target_alt_ft = 10000.0f;
        sensors.alt_msl_ft = 2000.0f;
        sensors.vsi_fpm = -1500.0f;
        for (int k = 0; k < 15; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }
        guid.direct_throttle = 0.01f;
        guid.target_pitch_deg = -25.0f;
        guid.target_alt_ft = 500.0f;
        sensors.alt_msl_ft = 8000.0f;
        sensors.vsi_fpm = 1500.0f;
        for (int k = 0; k < 20; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }

        // Now force thr_cmd <= min_thr + 0.02 WHILE ias_kt <= v_cmd_kt + 2.5 (via max_thr < min_thr clamping thr_cmd!)
        // AND min_pitch > max_pitch (lines 357-358, 582-583, 808-809)
        guid.partial_panel = 0u;
        guid.direct_throttle = kNaN;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
        guid.min_throttle = 0.25f;
        guid.max_throttle = 0.10f;  // clamps max_thr = min_thr -> thr_cmd == min_thr == max_thr
        guid.min_pitch_deg = 5.0f;
        guid.max_pitch_deg = -5.0f;  // clamps max_pitch = min_pitch -> pitch_cmd == min_pitch == max_pitch
        guid.target_ias_kt = 95.0f;
        sensors.ias_kt = 85.0f;     // ias_kt <= v_cmd_kt + 2.5, edot_err > 0, int_err > 0
        guid.target_alt_ft = 9000.0f;
        sensors.alt_msl_ft = 1000.0f;
        sensors.vsi_fpm = -1500.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Flip error sign at clamped bounds: ias > v_cmd, target_alt below, vsi > 0 -> hits C2/C4 anti-windup false!
        sensors.ias_kt = 130.0f;
        guid.target_alt_ft = 500.0f;
        sensors.alt_msl_ft = 9000.0f;
        sensors.vsi_fpm = 1500.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Same min/max thr inversion for overspeed-idle branch with ias=140 -> hits 660/883 all 4 anti-windup conditions!
        guid.min_throttle = 0.05f;
        guid.max_throttle = 0.05f;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = 140.0f;
        guid.partial_panel = 1u;
        guid.target_alt_ft = 12000.0f;
        sensors.alt_msl_ft = 1000.0f;
        sensors.vsi_fpm = -1200.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        guid.partial_panel = 0u;
        guid.target_alt_ft = 500.0f;
        sensors.alt_msl_ft = 9000.0f;
        sensors.vsi_fpm = 1200.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        guid.partial_panel = 1u;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        // Flip back to climb error inside overspeed branch (b_err > 0, not at max_pitch -> hits line 660-662 & 883-885!)
        guid.target_alt_ft = 12000.0f;
        sensors.alt_msl_ft = 1000.0f;
        sensors.vsi_fpm = -200.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);

        // Same in GFC_VERT_NONE for ske_err > 0 at min_pitch & < 0 at max_pitch (lines 629, 856)
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_NONE);
        guid.min_pitch_deg = 2.0f;
        guid.max_pitch_deg = 2.0f;
        guid.partial_panel = 0u;
        sensors.ias_kt = 120.0f;
        guid.target_ias_kt = 85.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        sensors.ias_kt = 65.0f;
        guid.target_ias_kt = 110.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        LS_CHECK(std::isfinite(lanes_out[0].elevator));
    }
}

LS_TEST(fcc_dal_a_lanes_precise_mcdc) {
    FccLanesState_t st{};
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

    // A. manual/override w_h_zero with engine_out == 0 && speed_priority == 1 (line 1168)
    fcc_lanes_reset(&st);
    guid.direct_surface_override = 1u;
    guid.engine_out = 0u;
    guid.speed_priority = 1u;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    LS_CHECK_EQ(lanes_out[0].w_h_zero, 1u);
    guid.direct_surface_override = 0u;
    guid.speed_priority = 0u;

    // B. Init-time direct_throttle == NAN (C1 false) and == 0.01f (C2 false) on lines 364/589/815
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    guid.direct_throttle = kNaN;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    fcc_lanes_reset(&st);
    guid.direct_throttle = 0.01f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // C. GFC_VERT_ALTS with has_target_alt=0, has_target_vs=0, and vs GFC_VERT_IAS (line 149 C2/C3)
    guid = make_auto_guidance();
    guid.has_target_alt = 0u;
    guid.has_target_vs = 0u;
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALTS);
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    guid.vert_mode = static_cast<uint8_t>(GFC_VERT_IAS);
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // D. min_thr idle while ias_kt <= v_cmd_kt + 2.5 (lines 426, 651, 876 C2 false) & min_thr anti-windup (616/843)
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    guid.min_throttle = 0.05f;
    guid.max_throttle = 1.0f;
    guid.target_ias_kt = 85.0f;
    sensors.ias_kt = 85.0f;  // NOT > v_cmd + 2.5, AND NOT < v_cmd - 1.5!
    guid.target_alt_ft = 1000.0f;
    sensors.alt_msl_ft = 9000.0f;
    sensors.vsi_fpm = 1800.0f;
    for (int k = 0; k < 25; ++k) {
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
    }

    // E. Overspeed-idle branch (660/883): thr_cmd <= 0.07 AND ias_kt > v_cmd + 2.5 with BOTH signs of b_err_deg
    //    and both clamped & unclamped pitch_cmd_deg!
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    guid.min_throttle = 0.05f;
    guid.max_throttle = 1.0f;
    guid.min_pitch_deg = -15.0f;
    guid.max_pitch_deg = 25.0f;
    guid.target_ias_kt = 85.0f;
    sensors.ias_kt = 89.0f;  // > v_cmd + 2.5 -> moderate positive b_err
    guid.target_alt_ft = 100.0f;
    sensors.alt_msl_ft = 9000.0f;
    sensors.vsi_fpm = 2000.0f;  // large negative gamma_err pulls thr to 0.05 & drives b_err < 0!
    for (int k = 0; k < 10; ++k) {
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    }
    // Positive b_err inside unclamped window -> hits lines 661-662 & 884-885!
    sensors.ias_kt = 95.0f;
    sensors.vsi_fpm = 1200.0f;
    guid.target_alt_ft = 4000.0f;
    sensors.alt_msl_ft = 6000.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    // Negative b_err clamped at min_pitch
    guid.min_pitch_deg = -2.0f;
    guid.max_pitch_deg = 12.0f;
    sensors.ias_kt = 89.0f;
    guid.target_alt_ft = 100.0f;
    sensors.alt_msl_ft = 9000.0f;
    sensors.vsi_fpm = 2500.0f;
    for (int k = 0; k < 15; ++k) {
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
    }
    // Flip b_err positive while at min_pitch
    sensors.ias_kt = 140.0f;
    sensors.vsi_fpm = -500.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // F. Climb max-thr branch (646/871): thr_cmd >= max_thr - 0.02 AND ias_kt < v_cmd - 1.5
    //    Hit max_pitch, min_pitch, and opposite error signs at each bound!
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    guid.min_pitch_deg = -8.0f;
    guid.max_pitch_deg = 10.0f;
    guid.target_ias_kt = 95.0f;
    sensors.ias_kt = 70.0f;
    guid.target_alt_ft = 9000.0f;
    sensors.alt_msl_ft = 1000.0f;
    sensors.vsi_fpm = -1200.0f;
    for (int k = 0; k < 15; ++k) {
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
    }
    // Flip b_err negative while still at max_pitch (or clamped near min_pitch)
    guid.min_pitch_deg = 15.0f;
    guid.max_pitch_deg = 25.0f;
    sensors.vsi_fpm = 1800.0f;
    guid.target_alt_ft = 500.0f;
    sensors.alt_msl_ft = 4000.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // G. Partial-panel pitch PI (lines 446, 449, 451) + stall_warn positive vs negative pitch_raw
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    guid.partial_panel = 1u;
    guid.engine_out = 0u;
    sensors.ias_kt = 95.0f;  // underspeed == 0!
    sensors.discrete_flags |= ADAHRS_DISC_STALL_HORN;
    guid.target_alt_ft = 8000.0f;
    sensors.alt_msl_ft = 2000.0f;
    sensors.vsi_fpm = -500.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);  // stall_warn=1, pitch_raw > 0!
    sensors.vsi_fpm = 1500.0f;
    guid.target_alt_ft = 1000.0f;
    sensors.alt_msl_ft = 6000.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);  // stall_warn=1, pitch_raw <= 0!
    sensors.discrete_flags &= static_cast<uint32_t>(~ADAHRS_DISC_STALL_HORN);
    // vs_err > 0 & < 0 at opposite clamps for line 675/896
    guid.partial_panel = 0u;
    guid.min_pitch_deg = -4.0f;
    guid.max_pitch_deg = 4.0f;
    sensors.vsi_fpm = 2000.0f;
    guid.target_alt_ft = 9000.0f;
    sensors.alt_msl_ft = 1000.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    LS_CHECK(std::isfinite(lanes_out[0].elevator));
}

LS_TEST(fcc_dal_a_mcdc_95_plus) {
    // 1. adahrs_voter.c lines 210 (rpm <= 1780), 357 (miscompare_ticks == 255), 366 (clear_ticks == 255)
    {
        AdahrsVoterState_t voter{};
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        AdahrsVoterOutput_t out{};
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FW);
        bus.rpm.value = 1200.0f;  // <= 1780 -> excess_rpm == 0 branch at line 210
        bus.ch[1].ias_kt.value = 60.0f;
        bus.ch[2].ias_kt.value = 130.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);

        // Saturate clear_ticks[0] (260 nominal ticks), then miscompare_ticks[0] (260 single-channel ticks)
        adahrs_voter_reset(&voter);
        fcc_fault_injection_bus_init(&faults);
        bus = make_nominal_bus();
        for (int k = 0; k < 260; ++k) {
            adahrs_voter_step(&voter, &bus, &faults, &out);
        }
        bus.ch[0].ias_kt.value = 150.0f;
        for (int k = 0; k < 260; ++k) {
            adahrs_voter_step(&voter, &bus, &faults, &out);
        }
        LS_CHECK_EQ(voter.miscompare_ticks[0], 15u);
    }

    // 2. fcc_lanes.c lines 84-85 (FD flaps=15), 149 (ALT with has_target_alt=0),
    //    1055 (param=NAN), 1100 (SLOW_DRIFT param=0.0f), plus ALL anti-windup boundary MC/DC flips!
    {
        FccLanesState_t st{};
        AdahrsVoterOutput_t sensors = make_nominal_sensors();
        FccGuidanceCmd_t guid = make_auto_guidance();
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

        // FD flaps 15 -> line 85; vert_mode == ALT with has_target_alt=0, has_target_vs=0 -> line 149 C2-Pair
        sensors.flaps_pos_deg = 15.0f;
        guid.has_target_alt = 0u;
        guid.has_target_vs = 0u;
        guid.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
        float fdp = 0.0f, fdr = 0.0f;
        uint8_t fda = 0u;
        fcc_compute_flight_director(&sensors, &guid, &fdp, &fdr, &fda);
        LS_CHECK_EQ(fda, 1u);

        // Fault param = NaN (1055) + SLOW_DRIFT with param = 0.0f (1100)
        fcc_lanes_reset(&st);
        faults.lane_fault_mode[0] = static_cast<uint8_t>(FCC_FAULT_SLOW_DRIFT);
        faults.lane_fault_param[0] = kNaN;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        faults.lane_fault_param[0] = 0.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        fcc_fault_injection_bus_init(&faults);

        // Line 449 (partial_panel=1, engine_out=1): saturate a_pitch_int_deg down to min_pitch=-5, then tiny +bdot_err
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.partial_panel = 1u;
        guid.engine_out = 1u;
        guid.min_pitch_deg = -5.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_vs_fpm = -1500.0f;
        sensors.vsi_fpm = 1500.0f;
        for (int k = 0; k < 25; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Now a_pitch_int_deg == -5.0; set tiny +bdot_err (< 0.05 deg / 0.45) via target_vs = vsi + 5 fpm
        sensors.ias_kt = 95.0f;
        guid.target_ias_kt = 95.0f;
        sensors.vsi_fpm = 0.0f;
        guid.target_vs_fpm = 5.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Lines 616 & 843 (thr_cmd, int_err) with min_thr=0.05, max_thr=1.00:
        //   (a) Drive thr_int to 1.00, then apply tiny -int_err so raw_thr >= 0.999 with int_err < 0 (C1=T, C2=F, C3=F)
        //   (b) Drive thr_int to 0.05, then apply tiny +int_err so raw_thr <= 0.051 with int_err > 0 (C1=F, C3=T, C4=F)
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.min_throttle = 0.05f;
        guid.max_throttle = 1.0f;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_vs_fpm = 1500.0f;
        sensors.vsi_fpm = -1000.0f;
        guid.target_ias_kt = 110.0f;
        sensors.ias_kt = 65.0f;
        for (int k = 0; k < 25; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Tiny negative int_err & tiny negative vs_err at max_thr/max_pitch!
        sensors.ias_kt = 110.0f;
        guid.target_ias_kt = 110.0f;
        guid.target_vs_fpm = 0.0f;
        sensors.vsi_fpm = 2.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Drive thr_int to 0.05 & alt/pitch_int to -8.0:
        guid.target_vs_fpm = -1500.0f;
        sensors.vsi_fpm = 1500.0f;
        guid.target_ias_kt = 65.0f;
        sensors.ias_kt = 120.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Tiny positive int_err & tiny positive vs_err at min_thr/min_pitch (and ias == target_ias so normal branch 675/896 runs)!
        sensors.ias_kt = 65.0f;
        guid.target_ias_kt = 65.0f;
        guid.target_vs_fpm = 2.0f;
        sensors.vsi_fpm = 0.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        // Same tiny positive vs_err after driving alt_int to -8 via 675/896 directly (ias == target_ias = 90):
        sensors.ias_kt = 90.0f;
        guid.target_ias_kt = 90.0f;
        guid.target_vs_fpm = -1500.0f;
        sensors.vsi_fpm = 1500.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_vs_fpm = 1.0f;
        sensors.vsi_fpm = 0.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        // And climb to +12.0 via 675/896 directly then tiny negative vs_err:
        guid.target_vs_fpm = 1500.0f;
        sensors.vsi_fpm = -1500.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_vs_fpm = -1.0f;
        sensors.vsi_fpm = 0.0f;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Lines 629 & 856 (speed_priority=1 -> ske_err_deg): drive int down to -8, then tiny negative ske_err_deg (ias slightly above target)
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.speed_priority = 1u;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = 65.0f;  // negative ias_err -> positive vdot_cmd -> +ske_err_deg -> integrates DOWN to -8.0
        for (int k = 0; k < 25; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        sensors.ias_kt = 85.05f;  // tiny positive ias_err -> tiny negative ske_err_deg -> b_alt_int = -8 still <= -7.95, while C4 (-ske_err_deg < 0) = F!
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

        // Lines 646 & 871 (climb max_thr branch):
        // Drive b_alt_int/c_pitch_int_deg to +12 then give tiny negative b_err_deg;
        // then drive to -8 and give tiny positive b_err_deg!
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = 83.0f;  // < v_cmd - 1.5, thr_cmd == max_thr
        // First drive int to +12 with huge +gamma_err:
        guid.target_vs_fpm = 2000.0f;
        sensors.vsi_fpm = -2500.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        // Now at +12, cancel ske_err (-3.55 deg) with gamma_err to make b_err_deg ~ -0.03 deg:
        guid.target_vs_fpm = 1200.0f;
        sensors.vsi_fpm = -1500.0f;  // (2700/60*0.3048)/42.7 * 57.3 * 0.15 = +2.76; vary until small!
        for (int idx = 0; idx <= 20; ++idx) {
            sensors.vsi_fpm = -1900.0f - static_cast<float>(idx) * 25.0f;
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }
        // Now drive int to -8 with large negative gamma_err & sweep vsi_test up for tiny +b_err_deg:
        guid.target_vs_fpm = -1000.0f;
        sensors.vsi_fpm = 1000.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_vs_fpm = 1200.0f;
        for (int idx = 0; idx <= 24; ++idx) {
            sensors.vsi_fpm = -2400.0f + static_cast<float>(idx) * 25.0f;
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }

        // Lines 660 & 883 (overspeed idle branch): thr_cmd <= 0.07 & ias_kt > v_cmd + 2.5
        // Drive int up to +12 then sweep for tiny -b_err_deg; then drive int down to -8 then sweep for tiny +b_err_deg!
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.min_throttle = 0.05f;
        guid.max_throttle = 0.05f;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = 89.0f;  // > v_cmd + 2.5 -> moderate +ske term
        guid.target_vs_fpm = 1500.0f;
        sensors.vsi_fpm = -1500.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_vs_fpm = -1200.0f;
        for (int idx = 0; idx <= 40; ++idx) {
            sensors.vsi_fpm = 1600.0f + static_cast<float>(idx) * 30.0f;
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }
        guid.target_vs_fpm = -2000.0f;
        sensors.vsi_fpm = 2800.0f;
        for (int k = 0; k < 35; ++k) {
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.1f, lanes_out);
        }
        guid.target_vs_fpm = -1200.0f;
        for (int idx = 0; idx <= 43; ++idx) {
            sensors.vsi_fpm = 2800.0f - static_cast<float>(idx) * 30.0f;
            fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
        }
        LS_CHECK(std::isfinite(lanes_out[0].elevator));
    }
}

LS_TEST(fcc_dal_a_mcdc_97_unlock) {
    FccLanesState_t st{};
    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    FccGuidanceCmd_t guid = make_auto_guidance();
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);
    FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

    // 1. Line 449 (partial_panel=1, engine_out=1): walk a_pitch_int_deg smoothly down to -5.0 without tripping at_p_lo, then tiny +bdot_err
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    sensors = make_nominal_sensors();
    guid.partial_panel = 1u;
    guid.engine_out = 1u;
    guid.min_vs_fpm = -3000.0f;
    guid.max_vs_fpm = 3000.0f;
    guid.min_pitch_deg = -5.0f;
    guid.max_pitch_deg = 12.0f;
    guid.has_target_vs = 1u;
    guid.target_ias_kt = 95.0f;
    sensors.ias_kt = 95.0f;
    guid.target_vs_fpm = -15.0f;
    sensors.vsi_fpm = 0.0f;
    for (int k = 0; k < 400; ++k) {
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.25f, lanes_out);
    }
    guid.target_vs_fpm = 2.0f;
    sensors.vsi_fpm = 0.0f;
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // 2. Lines 616 & 843 C4-Pair: tick-1 with thr0 == 0.05, ff_thr << 0, tiny +int_err, ZERO ias_dot!
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    sensors = make_nominal_sensors();
    guid.min_throttle = 0.05f;
    guid.max_throttle = 1.0f;
    guid.min_vs_fpm = -3000.0f;
    guid.max_vs_fpm = 3000.0f;
    guid.has_target_vs = 1u;
    guid.target_ias_kt = 65.0f;
    sensors.ias_kt = 65.0f;
    guid.target_vs_fpm = -2800.0f;
    sensors.vsi_fpm = -2830.0f;  // tick 1: ias_dot == 0, thr0 = 0.05, ff_thr < -0.5, int_err > 0, raw_thr < 0.05 -> C4!
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // 3. Lines 629 & 856 C4-Pair: tick-1 speed_priority=1, pitch_deg=-8.0, ias=85.01 (ias_dot==0!)
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    sensors = make_nominal_sensors();
    guid.speed_priority = 1u;
    guid.min_pitch_deg = -8.0f;
    guid.max_pitch_deg = 12.0f;
    guid.target_ias_kt = 85.0f;
    sensors.ias_kt = 85.01f;
    sensors.pitch_deg = -8.0f;  // tick 1 sets b_alt_int = c_pitch_int_deg = -8.0 and ias_dot = 0!
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // 4. Lines 675 & 896 C2-Pair & C4-Pair: tick-1 normal pitch PI (ias==target_ias=90 -> ske=0)
    fcc_lanes_reset(&st);
    guid = make_auto_guidance();
    sensors = make_nominal_sensors();
    guid.min_vs_fpm = -3000.0f;
    guid.max_vs_fpm = 3000.0f;
    guid.min_pitch_deg = -8.0f;
    guid.max_pitch_deg = 12.0f;
    guid.has_target_vs = 1u;
    guid.target_ias_kt = 90.0f;
    sensors.ias_kt = 90.0f;
    sensors.pitch_deg = 12.0f;  // max_pitch
    guid.target_vs_fpm = 0.0f;
    sensors.vsi_fpm = 2.0f;  // vs_err = -2 -> b_err_deg < 0, p_raw >= 11.95 -> C2!
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    fcc_lanes_reset(&st);
    sensors.pitch_deg = -8.0f;  // min_pitch
    guid.target_vs_fpm = 2.0f;
    sensors.vsi_fpm = 0.0f;  // vs_err = +2 -> b_err_deg > 0, p_raw <= -7.95 -> C4!
    fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);

    // 5. Lines 646 & 871 (climb max_thr branch): exact gamma_err_deg = gamma_cmd - gamma_meas (note in C: atan2f -> degrees!)
    //    Solve gamma_meas_deg precisely using tick-1 (ske_meas == 0, thr_cmd == 1.0)
    const double ias_c = 83.0;
    auto step_climb_tick1 = [&](float pitch_init, float target_vs, float vsi_fpm) {
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.min_vs_fpm = -3000.0f;
        guid.max_vs_fpm = 3000.0f;
        guid.min_throttle = 0.99f;
        guid.max_throttle = 1.0f;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = static_cast<float>(ias_c);
        sensors.pitch_deg = pitch_init;
        guid.target_vs_fpm = target_vs;
        sensors.vsi_fpm = vsi_fpm;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    };
    // Target b_err_deg ~ +5.0 at pitch_init=12 -> {T,T,-,-}; and sweep d_vs for b_err_deg in [-0.04, 0) & (0, +0.04]
    step_climb_tick1(12.0f, 3000.0f, -3000.0f);  // {T, T, -, - = T} -> C1!
    for (int idx = 0; idx <= 70; ++idx) {
        const float vsi_v = -2200.0f - static_cast<float>(idx) * 5.0f;
        step_climb_tick1(12.0f, 2200.0f, vsi_v);  // hits b_err in [-0.04, 0) at pitch=12 -> {T, F, F, - = F} -> C2!
        step_climb_tick1(-8.0f, 2200.0f, vsi_v);  // hits b_err in (0, +0.04] at pitch=-8 -> {F, -, T, F = F} -> C4!
    }

    // 6. Lines 660 & 883 (overspeed idle branch): tick-1 exact!
    auto step_idle_tick1 = [&](float pitch_init, float target_vs, float vsi_fpm) {
        fcc_lanes_reset(&st);
        guid = make_auto_guidance();
        sensors = make_nominal_sensors();
        guid.min_vs_fpm = -3000.0f;
        guid.max_vs_fpm = 3000.0f;
        guid.min_throttle = 0.05f;
        guid.max_throttle = 0.05f;
        guid.min_pitch_deg = -8.0f;
        guid.max_pitch_deg = 12.0f;
        guid.has_target_vs = 1u;
        guid.target_ias_kt = 85.0f;
        sensors.ias_kt = 89.0f;
        sensors.pitch_deg = pitch_init;
        guid.target_vs_fpm = target_vs;
        sensors.vsi_fpm = vsi_fpm;
        fcc_lanes_step(&st, &sensors, &guid, &faults, 0.05f, lanes_out);
    };
    step_idle_tick1(-8.0f, -3000.0f, 3000.0f);  // {F, -, T, T = T} -> C3!
    for (int idx = 0; idx <= 100; ++idx) {
        const float vsi_v = 2400.0f + static_cast<float>(idx) * 5.0f;
        step_idle_tick1(12.0f, -2600.0f, vsi_v);   // hits b_err in [-0.04, 0) at pitch=12 -> {T, F, F, - = F} -> C2!
        step_idle_tick1(-8.0f, -2600.0f, vsi_v);   // hits b_err in (0, +0.04] at pitch=-8 -> {F, -, T, F = F} -> C4!
    }
    LS_CHECK(std::isfinite(lanes_out[0].elevator));
}

LS_TEST(fcc_dal_a_m5b_exhaustive_boundaries) {
    // 1. bus_helpers.c: wrap_360 edge inputs (< 0, >= 360, NaN, +/-large multiples) & squawk/flaps
    {
        CockpitActuatorBus_t bus{};
        cockpit_actuator_bus_cold_and_dark(&bus);
        bus.obs_deg = -10.0f;
        bus.dg_sync_heading_deg = -3600.0f;
        bus.squawk_code = 7789u;
        bus.flaps_detent_deg = 15u;
        cockpit_actuator_bus_clamp(&bus);
        LS_CHECK_NEAR(bus.obs_deg, 350.0f, 1e-3f);
        LS_CHECK_NEAR(bus.dg_sync_heading_deg, 0.0f, 1e-3f);

        bus.obs_deg = 725.0f;
        bus.dg_sync_heading_deg = 3600.0f;
        bus.squawk_code = 8888u;
        bus.flaps_detent_deg = 25u;
        cockpit_actuator_bus_clamp(&bus);
        LS_CHECK_NEAR(bus.obs_deg, 5.0f, 1e-3f);

        bus.obs_deg = kNaN;
        bus.dg_sync_heading_deg = kPosInf;
        bus.squawk_code = 1290u;
        bus.flaps_detent_deg = 35u;
        cockpit_actuator_bus_clamp(&bus);
        LS_CHECK_NEAR(bus.obs_deg, 0.0f, 1e-3f);
    }

    // 2. adahrs_voter.c: sig_ok pitch_deg +-95 with otherwise valid ch, gps_track NaN/wrap, duplex div checks
    {
        AdahrsVoterState_t voter{};
        AdahrsVoterOutput_t out{};
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);

        for (const float bad_pitch : {95.0f, -95.0f}) {
            adahrs_voter_reset(&voter);
            TriplexAdahrsBus_t bus = make_nominal_bus();
            bus.ch[0].pitch_deg.value = bad_pitch;
            bus.gps_track_deg.value = kNaN;
            adahrs_voter_step(&voter, &bus, &faults, &out);
            LS_CHECK_EQ(out.healthy_count, 2u);
            LS_CHECK_NEAR(out.gps_track_deg, 0.0f, 1e-4f);
        }

        // Duplex partial_panel pitch_deg > 6 vs <= 6 and roll_deg > 10 vs <= 10
        for (int k = 0; k < 4; ++k) {
            adahrs_voter_reset(&voter);
            TriplexAdahrsBus_t bus = make_nominal_bus();
            bus.ch[2].channel_healthy = 0u;
            bus.gps_track_deg.value = (k % 2 == 0) ? 725.0f : -15.0f;
            if (k == 1) { bus.ch[1].pitch_deg.value = 10.0f; }  // diff = 8.5 > 6
            if (k == 2) { bus.ch[1].roll_deg.value = 15.0f; }   // diff = 15 > 10
            if (k == 3) {
                bus.ch[0].roll_deg.value = 175.0f;
                bus.ch[1].roll_deg.value = -175.0f;  // wrapped diff = 10.0 <= 10!
            }
            adahrs_voter_step(&voter, &bus, &faults, &out);
            const uint8_t expect_pp = (k == 1 || k == 2) ? 1u : 0u;
            LS_CHECK_EQ(out.partial_panel, expect_pp);
        }

        // Duplex IAS divergence at idle RPM & -3000 fpm VSI (hits extra_sink > 900 in fcc_clampf -> L15:9)
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus_sink = make_nominal_bus();
        bus_sink.ch[2].channel_healthy = 0u;
        bus_sink.ch[0].ias_kt.value = 60.0f;
        bus_sink.ch[1].ias_kt.value = 110.0f;
        bus_sink.ch[0].vsi_fpm.value = -3000.0f;
        bus_sink.ch[1].vsi_fpm.value = -3000.0f;
        bus_sink.rpm.value = 500.0f;
        adahrs_voter_step(&voter, &bus_sink, &faults, &out);
        LS_CHECK_EQ(out.pitot_blocked, 1u);
    }

    // 3. fcc_lanes.c: target_hdg wrap/NaN, step_lane_a pp lo-sat (L449), climb/descent sat with pp=1 & pp=0
    {
        FccLanesState_t st{};
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        FccControlSurfaceTarget_t lanes_out[MAX_FCC_LANES]{};

        // Heading diff NaN, d < -180, d >= 180, multi-wrap
        for (const float hdg : {kNaN, -350.0f, 10.0f, 720.0f, -720.0f}) {
            fcc_lanes_reset(&st);
            AdahrsVoterOutput_t s = make_nominal_sensors();
            s.heading_true_deg = (hdg < 0.0f || hdg == 10.0f) ? 350.0f : 0.0f;
            FccGuidanceCmd_t g{};
            g.ap_engaged = 1u;
            g.lat_mode = static_cast<uint8_t>(GFC_LAT_HDG);
            g.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
            g.target_hdg_deg = hdg;
            g.target_ias_kt = kNaN;
            g.target_vs_fpm = kNaN;
            g.target_pitch_deg = kNaN;
            g.target_bank_deg = kNaN;
            g.min_vs_fpm = kNaN;
            g.max_vs_fpm = kNaN;
            g.max_bank_deg = kNaN;
            g.min_pitch_deg = -14.0f;
            g.max_pitch_deg = 16.0f;
            fcc_lanes_step(&st, &s, &g, &faults, 0.05f, lanes_out);
            LS_CHECK(std::isfinite(lanes_out[0].aileron));
        }

        // step_lane_a pp=1 at_p_lo where pitch_cmd <= min_pitch+0.05 with bdot_err < 0 then >= 0
        fcc_lanes_reset(&st);
        {
            AdahrsVoterOutput_t s = make_nominal_sensors();
            FccGuidanceCmd_t g{};
            g.ap_engaged = 1u;
            g.partial_panel = 1u;
            g.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
            g.has_target_alt = 1u;
            g.target_alt_ft = 1000.0f;
            g.target_ias_kt = 95.0f;
            g.min_pitch_deg = -8.0f;
            g.max_pitch_deg = 12.0f;
            g.min_throttle = 0.0f;
            g.max_throttle = 1.0f;
            s.pitch_deg = -8.0f;
            s.alt_msl_ft = 4000.0f;
            s.vsi_fpm = 800.0f;
            for (int i = 0; i < 8; ++i) {
                fcc_lanes_step(&st, &s, &g, &faults, 0.2f, lanes_out);
            }
            // Tiny positive bdot_err while integrator is latched at min_pitch = -8.0 (tick-1 exact sweep -> L439:58 F)
            for (int idx = 0; idx <= 20; ++idx) {
                fcc_lanes_reset(&st);
                AdahrsVoterOutput_t s2 = make_nominal_sensors();
                FccGuidanceCmd_t g2{};
                g2.ap_engaged = 1u;
                g2.partial_panel = 1u;
                g2.vert_mode = static_cast<uint8_t>(GFC_VERT_VS);
                g2.has_target_vs = 1u;
                g2.target_ias_kt = 95.0f;
                g2.min_pitch_deg = -8.0f;
                g2.max_pitch_deg = 12.0f;
                g2.min_throttle = 0.0f;
                g2.max_throttle = 1.0f;
                s2.pitch_deg = -8.0f;
                s2.ias_kt = 95.0f;
                s2.vsi_fpm = -10.0f;
                g2.target_vs_fpm = -10.0f + static_cast<float>(idx) * 0.25f;
                fcc_lanes_step(&st, &s2, &g2, &faults, 0.05f, lanes_out);
            }
        }

        // Climb & overspeed descent throttle-saturation branches in Lane B & C for BOTH pp=0 and pp=1
        for (const uint8_t pp : {uint8_t{0u}, uint8_t{1u}}) {
            auto run_climb = [&](float pitch_init, float target_vs, float vsi_fpm) {
                fcc_lanes_reset(&st);
                AdahrsVoterOutput_t s = make_nominal_sensors();
                FccGuidanceCmd_t g{};
                g.ap_engaged = 1u;
                g.partial_panel = pp;
                g.min_vs_fpm = -3000.0f;
                g.max_vs_fpm = 3000.0f;
                g.min_throttle = 0.99f;
                g.max_throttle = 1.0f;
                g.min_pitch_deg = -8.0f;
                g.max_pitch_deg = 12.0f;
                g.has_target_vs = 1u;
                g.target_ias_kt = 85.0f;
                s.ias_kt = 83.0f;
                s.pitch_deg = pitch_init;
                g.target_vs_fpm = target_vs;
                s.vsi_fpm = vsi_fpm;
                fcc_lanes_step(&st, &s, &g, &faults, 0.05f, lanes_out);
            };
            run_climb(12.0f, 3000.0f, -3000.0f);   // high sat {T,T}
            run_climb(-8.0f, -3000.0f, 3000.0f);   // lo sat {F,-,T,T}
            run_climb(2.0f, 500.0f, 100.0f);       // unsaturated mid-range
            for (int idx = 0; idx <= 70; ++idx) {
                const float vsi_v = -2200.0f - static_cast<float>(idx) * 5.0f;
                run_climb(12.0f, 2200.0f, vsi_v);
                run_climb(-8.0f, 2200.0f, vsi_v);
            }

            auto run_desc = [&](float pitch_init, float target_vs, float vsi_fpm) {
                fcc_lanes_reset(&st);
                AdahrsVoterOutput_t s = make_nominal_sensors();
                FccGuidanceCmd_t g{};
                g.ap_engaged = 1u;
                g.partial_panel = pp;
                g.min_vs_fpm = -3000.0f;
                g.max_vs_fpm = 3000.0f;
                g.min_throttle = 0.05f;
                g.max_throttle = 0.05f;
                g.min_pitch_deg = -8.0f;
                g.max_pitch_deg = 12.0f;
                g.has_target_vs = 1u;
                g.target_ias_kt = 85.0f;
                s.ias_kt = 89.0f;
                s.pitch_deg = pitch_init;
                g.target_vs_fpm = target_vs;
                s.vsi_fpm = vsi_fpm;
                fcc_lanes_step(&st, &s, &g, &faults, 0.05f, lanes_out);
            };
            run_desc(12.0f, 3000.0f, -3000.0f);    // hi sat {T,T}
            run_desc(-8.0f, -3000.0f, 3000.0f);    // lo sat {F,-,T,T}
            run_desc(2.0f, -500.0f, -400.0f);      // unsaturated mid-range
            for (int idx = 0; idx <= 150; ++idx) {
                const float vsi_v = 2200.0f + static_cast<float>(idx) * 2.0f;
                run_desc(12.0f, -1600.0f, vsi_v);
                run_desc(-8.0f, -1600.0f, vsi_v);
            }
        }
    }

    // 4. fcc_mvs_simplex.c: MON_SIMPLEX underspeed with engine_out=1 vs 0 (L132), extreme attitude, G-limits, max4f axes
    {
        FccMvsState_t mvs{};
        FccControlSurfaceTarget_t out{};
        FccControlSurfaceTarget_t lane_cmds[MAX_FCC_LANES]{};
        for (int i = 0; i < MAX_FCC_LANES; ++i) { lane_cmds[i].valid = 1u; }
        AdahrsVoterOutput_t s = make_nominal_sensors();
        FccGuidanceCmd_t g{};

        // MON_SIMPLEX underspeed + engine_out=1 & 0 + extremes (incl. NaN, < lo, > hi for mvs_finite_clamped)
        for (const float r_test : {kNaN, -200.0f, 200.0f}) {
            fcc_mvs_simplex_reset(&mvs);
            mvs.lane_healthy[0] = 0u;
            mvs.lane_healthy[1] = 0u;
            mvs.lane_healthy[2] = 0u;
            s = make_nominal_sensors();
            s.roll_deg = r_test;
            fcc_mvs_simplex_step(&mvs, lane_cmds, &s, &g, &out);
            LS_CHECK_EQ(mvs.active_lane, static_cast<uint8_t>(FCC_LANE_MON_SIMPLEX));
        }
        for (const uint8_t eo : {uint8_t{0u}, uint8_t{1u}}) {
            fcc_mvs_simplex_reset(&mvs);
            mvs.lane_healthy[0] = 0u;
            mvs.lane_healthy[1] = 0u;
            mvs.lane_healthy[2] = 0u;
            s = make_nominal_sensors();
            s.ias_kt = 42.0f;  // < v_safe!
            s.roll_deg = (eo == 0u) ? -45.0f : 45.0f;
            s.pitch_deg = (eo == 0u) ? -25.0f : 25.0f;
            s.normal_g = (eo == 0u) ? 4.0f : -2.0f;
            g.engine_out = eo;
            g.lat_mode = static_cast<uint8_t>(GFC_LAT_ROL);
            g.target_bank_deg = (eo == 0u) ? -20.0f : 20.0f;
            fcc_mvs_simplex_step(&mvs, lane_cmds, &s, &g, &out);
            LS_CHECK_EQ(mvs.active_lane, static_cast<uint8_t>(FCC_LANE_MON_SIMPLEX));
            LS_CHECK_NEAR(out.throttle, eo ? 0.0f : 1.0f, 1e-4f);
        }

        // Trigger unique max in each of 4 channels (ail, ele, rud, thr) in mvs_max4f
        for (int ch = 0; ch < 4; ++ch) {
            fcc_mvs_simplex_reset(&mvs);
            for (int i = 0; i < MAX_FCC_LANES; ++i) {
                lane_cmds[i] = FccControlSurfaceTarget_t{};
                lane_cmds[i].valid = 1u;
            }
            if (ch == 0) { lane_cmds[2].aileron = 0.8f; }
            if (ch == 1) { lane_cmds[2].elevator = 0.8f; }
            if (ch == 2) { lane_cmds[2].rudder = 0.8f; }
            if (ch == 3) { lane_cmds[2].throttle = 0.8f; }
            fcc_mvs_simplex_step(&mvs, lane_cmds, &s, &g, &out);
            LS_CHECK_EQ(out.valid, 1u);
        }
    }

    // 5. fcc_actuators.c: ESP boundary saturation & clamping (< lo & > hi) + rate limiter & G limiter
    {
        FccActuatorState_t act{};
        CockpitActuatorBus_t out{};
        AdahrsVoterOutput_t s = make_nominal_sensors();
        FccGuidanceCmd_t g{};
        FccControlSurfaceTarget_t auto_t{};
        auto_t.valid = 1u;

        // Manual ESP negative & positive extreme nudges
        fcc_actuators_reset(&act);
        g.control_mode_manual = 1u;
        g.esp_enabled = 1u;
        g.direct_aileron = -1.5f;
        g.direct_elevator = -1.5f;
        g.direct_rudder = -1.5f;
        g.direct_elevator_trim = -1.5f;
        g.direct_throttle = -0.5f;
        s.roll_deg = 70.0f;
        s.pitch_deg = 40.0f;
        s.ias_kt = 35.0f;
        fcc_actuators_apply(&act, &s, &g, &auto_t, 0.05f, &out);
        LS_CHECK(out.aileron >= -1.0f);

        s.roll_deg = -70.0f;
        s.pitch_deg = -35.0f;
        s.ias_kt = 165.0f;
        g.direct_aileron = 1.5f;
        g.direct_elevator = 1.5f;
        fcc_actuators_apply(&act, &s, &g, &auto_t, 0.05f, &out);
        LS_CHECK(out.aileron <= 1.0f);
    }
}

LS_TEST(mvs_dual_simultaneous_trip_to_simplex_mon) {
    FccMvsState_t mvs{};
    fcc_mvs_simplex_reset(&mvs);

    FccControlSurfaceTarget_t lane_cmds[MAX_FCC_LANES]{};
    lane_cmds[0] = make_lane_target(-1.0f, 0.0f, 0.0f, 0.5f);
    lane_cmds[1] = make_lane_target(0.0f, 0.0f, 0.0f, 0.5f);
    lane_cmds[2] = make_lane_target(1.0f, 0.0f, 0.0f, 0.5f);

    AdahrsVoterOutput_t sensors = make_nominal_sensors();
    sensors.ias_kt = 95.0f;
    sensors.roll_deg = 10.0f;
    sensors.pitch_deg = 2.0f;
    FccGuidanceCmd_t guid = make_auto_guidance();

    FccControlSurfaceTarget_t out{};
    for (int tick = 0; tick < static_cast<int>(FCC_MVS_TRIP_TICKS); ++tick) {
        fcc_mvs_simplex_step(&mvs, lane_cmds, &sensors, &guid, &out);
    }

    LS_CHECK_EQ(mvs.redundancy_mode, static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON));
    LS_CHECK_EQ(mvs.active_lane, static_cast<uint8_t>(FCC_LANE_MON_SIMPLEX));
    LS_CHECK_EQ(out.valid, 1u);
    LS_CHECK(std::isfinite(out.aileron));
    LS_CHECK(std::isfinite(out.elevator));
    LS_CHECK(std::isfinite(out.rudder));
    LS_CHECK(std::isfinite(out.throttle));
}

LS_TEST(adahrs_circular_roll_and_frechet_median) {
    AdahrsVoterState_t voter{};
    AdahrsVoterOutput_t out{};
    FccFaultInjectionBus_t faults{};
    fcc_fault_injection_bus_init(&faults);

    // 1. 2-channel inverted roll (-178, +178) -> circular average near +/-180, no false partial_panel
    {
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        bus.ch[2].channel_healthy = 0u;
        bus.ch[0].roll_deg.value = -178.0f;
        bus.ch[1].roll_deg.value = 178.0f;
        adahrs_voter_step(&voter, &bus, &faults, &out);
        LS_CHECK_EQ(out.healthy_count, 2u);
        LS_CHECK_EQ(out.partial_panel, 0u);
        LS_CHECK(std::fabs(out.roll_deg) >= 175.0f);
    }

    // 2. 3-channel inverted roll (-178, +178, +179) for 16 ticks -> no false miscompare latch
    {
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bus = make_nominal_bus();
        bus.ch[0].roll_deg.value = -178.0f;
        bus.ch[1].roll_deg.value = 178.0f;
        bus.ch[2].roll_deg.value = 179.0f;
        for (int tick = 0; tick < 16; ++tick) {
            adahrs_voter_step(&voter, &bus, &faults, &out);
        }
        LS_CHECK_EQ(out.healthy_count, 3u);
        LS_CHECK(std::fabs(out.roll_deg) >= 175.0f);
    }

    // 3. All 6 permutations of {359, 1, 179} -> 1.0f and {350, 10, 170} -> 10.0f
    const float set_a[3] = {359.0f, 1.0f, 179.0f};
    const float set_b[3] = {350.0f, 10.0f, 170.0f};
    const int perms[6][3] = {
        {0, 1, 2}, {0, 2, 1}, {1, 0, 2},
        {1, 2, 0}, {2, 0, 1}, {2, 1, 0},
    };
    for (int p = 0; p < 6; ++p) {
        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t ba = make_nominal_bus();
        for (int ch = 0; ch < 3; ++ch) {
            ba.ch[ch].heading_true_deg.value = set_a[perms[p][ch]];
        }
        adahrs_voter_step(&voter, &ba, &faults, &out);
        LS_CHECK_NEAR(out.heading_true_deg, 1.0f, 1e-3f);

        adahrs_voter_reset(&voter);
        TriplexAdahrsBus_t bb = make_nominal_bus();
        for (int ch = 0; ch < 3; ++ch) {
            bb.ch[ch].heading_true_deg.value = set_b[perms[p][ch]];
        }
        adahrs_voter_step(&voter, &bb, &faults, &out);
        LS_CHECK_NEAR(out.heading_true_deg, 10.0f, 1e-3f);
    }
}

LS_TEST(phase13_weather_envelope_mcdc_complete) {
    // 1. fcc_lanes.c: lanes_is_ice_active & lanes_is_turb_active (ADAHRS discrete vs guidance),
    //    Va turbulence speed cap (v_cmd_kt > va_kt vs <= va_kt), and GFC_VERT_ALT softened 4.5f gain
    {
        FccLanesState_t lanes{};
        fcc_lanes_reset(&lanes);
        FccFaultInjectionBus_t faults{};
        fcc_fault_injection_bus_init(&faults);
        FccControlSurfaceTarget_t outs[MAX_FCC_LANES]{};

        // (A) Ice active via ADAHRS_DISC_ICE_SUSPECTED vs guidance.icing_suspected
        AdahrsVoterOutput_t s = make_nominal_sensors();
        FccGuidanceCmd_t g = make_auto_guidance();
        g.target_ias_kt = 55.0f;
        s.discrete_flags |= ADAHRS_DISC_ICE_SUSPECTED;
        g.icing_suspected = 0u;
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        const float vmin_ice_disc = outs[0].effective_target_ias_kt;
        LS_CHECK(vmin_ice_disc >= 65.5f);

        s.discrete_flags &= ~ADAHRS_DISC_ICE_SUSPECTED;
        g.icing_suspected = 1u;
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        LS_CHECK_NEAR(outs[0].effective_target_ias_kt, vmin_ice_disc, 1e-4f);

        g.icing_suspected = 0u;
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        LS_CHECK(outs[0].effective_target_ias_kt < vmin_ice_disc - 7.0f);

        // (B) Turbulence active via ADAHRS_DISC_SEVERE_TURB vs guidance.turbulence_mode,
        //     covering v_cmd_kt > va_kt (115 > 88.5) AND v_cmd_kt <= va_kt (75 <= 88.5),
        //     plus GFC_VERT_ALT softened gain (4.5f vs 7.0f)
        s = make_nominal_sensors();
        s.alt_msl_ft = 3450.0f;
        g = make_auto_guidance();
        g.vert_mode = static_cast<uint8_t>(GFC_VERT_ALT);
        g.target_alt_ft = 3500.0f;
        g.target_ias_kt = 115.0f;

        s.discrete_flags |= ADAHRS_DISC_SEVERE_TURB;
        g.turbulence_mode = 0u;
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        LS_CHECK_NEAR(outs[0].effective_target_ias_kt, FCC_C172_VA_REF_KIAS, 1e-3f);
        const float vs_turb = outs[0].vs_cmd_fpm;

        s.discrete_flags &= ~ADAHRS_DISC_SEVERE_TURB;
        g.turbulence_mode = 1u;
        g.target_ias_kt = 75.0f;  // v_cmd_kt <= va_kt branch
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        LS_CHECK_NEAR(outs[0].effective_target_ias_kt, 75.0f, 1e-3f);

        g.turbulence_mode = 0u;
        g.target_ias_kt = 115.0f;
        fcc_lanes_step(&lanes, &s, &g, &faults, FCC_DT_NOMINAL_S, outs);
        LS_CHECK_NEAR(outs[0].effective_target_ias_kt, 115.0f, 1e-3f);
        LS_CHECK(outs[0].vs_cmd_fpm > vs_turb + 50.0f);
    }

    // 2. fcc_mvs_simplex.c: MON Simplex +8 kt icing stall margin (ADAHRS discrete vs guidance)
    {
        FccMvsState_t mvs{};
        FccControlSurfaceTarget_t bad[MAX_FCC_LANES]{};  // valid=0 -> immediate MON Simplex
        AdahrsVoterOutput_t s = make_nominal_sensors();
        s.ias_kt = 66.0f;  // > 62.4 kt clean floor, < 70.4 kt iced floor
        FccGuidanceCmd_t g = make_auto_guidance();
        FccControlSurfaceTarget_t out{};

        // Clean: 66 kt >= 62.4 kt -> underspeed_active == 0
        fcc_mvs_simplex_reset(&mvs);
        fcc_mvs_simplex_step(&mvs, bad, &s, &g, &out);
        LS_CHECK_EQ(out.underspeed_active, 0u);

        // Ice via ADAHRS_DISC_ICE_SUSPECTED: 66 kt < 70.4 kt -> underspeed_active == 1
        s.discrete_flags |= ADAHRS_DISC_ICE_SUSPECTED;
        fcc_mvs_simplex_reset(&mvs);
        fcc_mvs_simplex_step(&mvs, bad, &s, &g, &out);
        LS_CHECK_EQ(out.underspeed_active, 1u);

        // Ice via guidance.icing_suspected: 66 kt < 70.4 kt -> underspeed_active == 1
        s.discrete_flags &= ~ADAHRS_DISC_ICE_SUSPECTED;
        g.icing_suspected = 1u;
        fcc_mvs_simplex_reset(&mvs);
        fcc_mvs_simplex_step(&mvs, bad, &s, &g, &out);
        LS_CHECK_EQ(out.underspeed_active, 1u);
    }

    // 3. fcc_actuators.c: full MC/DC independence pairs for:
    //    - ice_active & turb_active via ADAHRS discrete vs guidance
    //    - manual ESP ice_active vmin boost & turb_active vmax cap (ias_safe > va_kt + 4)
    //    - (ice_active != 0u && flaps_req > FCC_ICE_MAX_FLAPS_DEG): (T,T), (F,T), (T,F)
    //    - (wow == 0u && crank == 0u) -> (ice_active != 0u && oat_c <= 4.0f): all independence pairs
    {
        FccActuatorState_t act{};
        CockpitActuatorBus_t out{};
        FccControlSurfaceTarget_t auto_t = make_lane_target(0.0f, 0.0f, 0.0f, 0.5f);

        // Manual ESP with ice_active (via discrete) & turb_active (via discrete vs guidance)
        AdahrsVoterOutput_t s = make_nominal_sensors();
        FccGuidanceCmd_t g = make_auto_guidance();
        g.control_mode_manual = 1u;
        g.esp_enabled = 1u;
        s.ias_kt = 60.0f;  // above clean esp_vmin (~55.2), below iced esp_vmin (~63.2)
        s.discrete_flags |= ADAHRS_DISC_ICE_SUSPECTED;
        fcc_actuators_reset(&act);
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.esp_currently_intervening, 1u);

        s.discrete_flags &= ~ADAHRS_DISC_ICE_SUSPECTED;
        s.discrete_flags |= ADAHRS_DISC_SEVERE_TURB;
        s.ias_kt = 98.0f;  // above va_kt + 4 (92.5), below normal ESP vmax (154)
        fcc_actuators_reset(&act);
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.esp_currently_intervening, 1u);

        s.discrete_flags &= ~ADAHRS_DISC_SEVERE_TURB;
        g.turbulence_mode = 1u;
        fcc_actuators_reset(&act);
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.esp_currently_intervening, 1u);

        // Flap lockout MC/DC pairs: (ice_active != 0u && flaps_req > 10u)
        s = make_nominal_sensors();
        s.ias_kt = 75.0f;  // <= Vfe_30 (85 kt)
        g = make_auto_guidance();
        g.icing_suspected = 1u;
        g.flaps_detent_deg = 30u;  // (T, T) -> clamped to 10
        fcc_actuators_reset(&act);
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.flaps_detent_deg, 10u);

        g.icing_suspected = 0u;
        g.flaps_detent_deg = 30u;  // (F, T) -> stays 30
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.flaps_detent_deg, 30u);

        g.icing_suspected = 1u;
        g.flaps_detent_deg = 10u;  // (T, F) -> stays 10
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.flaps_detent_deg, 10u);

        // Auto pitot_heat MC/DC pairs:
        // Outer (wow == 0u && crank == 0u): (T,T), (F,T), (T,F)
        // Inner (ice_active != 0u && oat_c <= 4.0f): (T,T), (F,T), (T,F)
        g.pitot_heat = 0u;
        g.icing_suspected = 1u;
        s.oat_c = 2.0f;
        s.discrete_flags &= ~ADAHRS_DISC_WOW;
        g.starter_crank = 0u;
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.pitot_heat, 1u);  // outer (T,T), inner (T,T)

        s.discrete_flags |= ADAHRS_DISC_WOW;
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.pitot_heat, 0u);  // outer (F,T)

        s.discrete_flags &= ~ADAHRS_DISC_WOW;
        g.starter_crank = 1u;
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.pitot_heat, 0u);  // outer (T,F)

        g.starter_crank = 0u;
        g.icing_suspected = 0u;
        s.oat_c = 2.0f;
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.pitot_heat, 0u);  // inner (F,T)

        g.icing_suspected = 1u;
        s.oat_c = 8.0f;
        fcc_actuators_apply(&act, &s, &g, &auto_t, FCC_DT_NOMINAL_S, &out);
        LS_CHECK_EQ(out.pitot_heat, 0u);  // inner (T,F)
    }
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_dal_a_mcdc_complete");
}
