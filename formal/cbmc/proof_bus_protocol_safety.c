#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "cbmc_math_contracts.h"
#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"

static uint32_t f32_bits(float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    return u;
}

static uint64_t f64_bits(double v) {
    uint64_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    return u;
}

static void check_null_safety(void) {
    uint8_t dummy[8] = {0};
    LsfbHeader_t lsfb;
    LscbCommand_t lscb;
    LsrbHeader_t lsrb;
    LswbHeader_t lswb;
    LsmnHeader_t lsmn;
    LsfbTlvHeader_t tlv;

    triplex_adahrs_bus_init(NULL);
    cockpit_actuator_bus_cold_and_dark(NULL);
    cockpit_actuator_bus_clamp(NULL);
    fcc_fault_injection_bus_init(NULL);

    lsfb_header_init(NULL);
    lsfb_header_pack(NULL, NULL);
    lsfb_header_pack(&lsfb, NULL);
    __CPROVER_assert(lsfb_header_unpack(NULL, NULL) == -1, "lsfb unpack NULL");
    __CPROVER_assert(lsfb_header_unpack(NULL, &lsfb) == -1, "lsfb unpack NULL in");

    lscb_command_init(NULL);
    lscb_command_pack(NULL, NULL);
    lscb_command_pack(&lscb, NULL);
    __CPROVER_assert(lscb_command_unpack(NULL, NULL) == -1, "lscb unpack NULL");
    __CPROVER_assert(lscb_command_unpack(NULL, &lscb) == -1, "lscb unpack NULL in");

    lsrb_header_init(NULL);
    lsrb_header_pack(NULL, NULL);
    lsrb_header_pack(&lsrb, NULL);
    __CPROVER_assert(lsrb_header_unpack(NULL, NULL) == -1, "lsrb unpack NULL");
    __CPROVER_assert(lsrb_header_unpack(NULL, &lsrb) == -1, "lsrb unpack NULL in");

    lswb_header_init(NULL);
    lswb_header_pack(NULL, NULL);
    lswb_header_pack(&lswb, NULL);
    __CPROVER_assert(lswb_header_unpack(NULL, NULL) == -1, "lswb unpack NULL");
    __CPROVER_assert(lswb_header_unpack(NULL, &lswb) == -1, "lswb unpack NULL in");

    lsmn_header_init(NULL);
    lsmn_header_pack(NULL, NULL);
    lsmn_header_pack(&lsmn, NULL);
    __CPROVER_assert(lsmn_header_unpack(NULL, NULL) == -1, "lsmn unpack NULL");
    __CPROVER_assert(lsmn_header_unpack(NULL, &lsmn) == -1, "lsmn unpack NULL in");

    lsfb_tlv_header_pack(NULL, NULL);
    lsfb_tlv_header_pack(&tlv, NULL);
    lsfb_tlv_header_unpack(NULL, NULL);
    lsfb_tlv_header_unpack(dummy, NULL);
}

static void check_untrusted_raw_buffers(void) {
    uint8_t raw544[LSFB_HEADER_BYTES];
    uint8_t raw64[64];
    uint8_t raw48[48];
    uint8_t raw32[32];
    uint8_t raw16[16];
    uint8_t raw8[8];
    LsfbHeader_t lsfb;
    LscbCommand_t lscb;
    LsrbHeader_t lsrb;
    LswbHeader_t lswb;
    LsmnHeader_t lsmn;
    LsfbTlvHeader_t tlv;
    int rc;

    /* Untrusted symbolic raw buffers */
    raw544[0] = nondet_u8(); raw544[1] = nondet_u8(); raw544[2] = nondet_u8(); raw544[3] = nondet_u8();
    rc = lsfb_header_unpack(raw544, &lsfb);
    if (raw544[0] != (uint8_t)LSFB_MAGIC_0 || raw544[1] != (uint8_t)LSFB_MAGIC_1 ||
        raw544[2] != (uint8_t)LSFB_MAGIC_2 || raw544[3] != (uint8_t)LSFB_MAGIC_3) {
        __CPROVER_assert(rc == -1, "LSFB bad magic rejected");
    } else {
        __CPROVER_assert(rc == 0, "LSFB valid magic accepted");
    }
    LEFTSEAT_CBMC_COVER_GOAL(rc == -1);
    LEFTSEAT_CBMC_COVER_GOAL(rc == 0);

    raw64[0] = nondet_u8(); raw64[1] = nondet_u8(); raw64[2] = nondet_u8(); raw64[3] = nondet_u8();
    rc = lscb_command_unpack(raw64, &lscb);
    if (raw64[0] != (uint8_t)LSCB_MAGIC_0 || raw64[1] != (uint8_t)LSCB_MAGIC_1 ||
        raw64[2] != (uint8_t)LSCB_MAGIC_2 || raw64[3] != (uint8_t)LSCB_MAGIC_3) {
        __CPROVER_assert(rc == -1, "LSCB bad magic rejected");
    } else {
        __CPROVER_assert(rc == 0, "LSCB valid magic accepted");
    }

    raw48[0] = nondet_u8(); raw48[1] = nondet_u8(); raw48[2] = nondet_u8(); raw48[3] = nondet_u8();
    rc = lsrb_header_unpack(raw48, &lsrb);
    if (raw48[0] != (uint8_t)LSRB_MAGIC_0 || raw48[1] != (uint8_t)LSRB_MAGIC_1 ||
        raw48[2] != (uint8_t)LSRB_MAGIC_2 || raw48[3] != (uint8_t)LSRB_MAGIC_3) {
        __CPROVER_assert(rc == -1, "LSRB bad magic rejected");
    } else {
        __CPROVER_assert(rc == 0, "LSRB valid magic accepted");
    }

    raw32[0] = nondet_u8(); raw32[1] = nondet_u8(); raw32[2] = nondet_u8(); raw32[3] = nondet_u8();
    rc = lswb_header_unpack(raw32, &lswb);
    if (raw32[0] != (uint8_t)LSWB_MAGIC_0 || raw32[1] != (uint8_t)LSWB_MAGIC_1 ||
        raw32[2] != (uint8_t)LSWB_MAGIC_2 || raw32[3] != (uint8_t)LSWB_MAGIC_3) {
        __CPROVER_assert(rc == -1, "LSWB bad magic rejected");
    } else {
        __CPROVER_assert(rc == 0, "LSWB valid magic accepted");
    }

    raw16[0] = nondet_u8(); raw16[1] = nondet_u8(); raw16[2] = nondet_u8(); raw16[3] = nondet_u8();
    rc = lsmn_header_unpack(raw16, &lsmn);
    if (raw16[0] != (uint8_t)LSMN_MAGIC_0 || raw16[1] != (uint8_t)LSMN_MAGIC_1 ||
        raw16[2] != (uint8_t)LSMN_MAGIC_2 || raw16[3] != (uint8_t)LSMN_MAGIC_3) {
        __CPROVER_assert(rc == -1, "LSMN bad magic rejected");
    } else {
        __CPROVER_assert(rc == 0, "LSMN valid magic accepted");
    }

    raw8[0] = nondet_u8(); raw8[1] = nondet_u8(); raw8[2] = nondet_u8(); raw8[3] = nondet_u8();
    raw8[4] = nondet_u8(); raw8[5] = nondet_u8(); raw8[6] = nondet_u8(); raw8[7] = nondet_u8();
    lsfb_tlv_header_unpack(raw8, &tlv);
    {
        uint8_t out8[8];
        lsfb_tlv_header_pack(&tlv, out8);
        __CPROVER_assert(out8[0] == raw8[0] && out8[1] == raw8[1] &&
                         out8[2] == raw8[2] && out8[3] == raw8[3] &&
                         out8[4] == raw8[4] && out8[5] == raw8[5] &&
                         out8[6] == raw8[6] && out8[7] == raw8[7],
                         "TLV header bijective");
    }
}

static void check_round_trip_bijection(void) {
    /* 1. LSFB 544 B v5 round-trip */
    {
        LsfbHeader_t a;
        LsfbHeader_t b;
        uint8_t buf[LSFB_HEADER_BYTES];
        lsfb_header_init(&a);
        a.flags = nondet_u16();
        a.sim_time_s = nondet_double();
        a.lat_deg = nondet_double();
        a.lon_deg = nondet_double();
        a.alt_msl_ft = nondet_float();
        a.ias_kt = nondet_float();
        a.load_factor_g = nondet_float();
        a.truth_flags = nondet_u32();
        a.inst_flags = nondet_u32();
        a.squawk_code = nondet_u16();
        a.flaps_detent_deg = nondet_u8();
        a.switch_bits = nondet_u32();
        a.pilot_flags_lo = nondet_u32();
        a.pilot_flags_hi = nondet_u32();
        a.fcc_redundancy_mode = nondet_u8();
        a.active_lane = nondet_u8();
        a.scenario_index = nondet_u16();
        a.dep_icao[0] = nondet_char();
        a.max_ias_kt = nondet_float();
        a.adsb_count = nondet_u16();
        a.violation_cnt = nondet_u8();
        a.precip_rate_norm = nondet_float();
        a.nexrad_dbz = nondet_float();
        a.turbulence_intensity = nondet_float();
        a.convective_vertical_fpm = nondet_float();
        a.lightning_intensity = nondet_float();
        a.gear_static_friction = nondet_float();
        a.density_altitude_ft = nondet_float();
        a.precip_type = nondet_u8();
        a.surface_contamination = nondet_u8();
        a.runway_rcc = nondet_u8();
        a.isa_delta_t_c = nondet_i8();

        lsfb_header_pack(&a, buf);
        __CPROVER_assert(lsfb_header_unpack(buf, &b) == 0, "LSFB pack->unpack returns 0");
        __CPROVER_assert(b.version == a.version && b.flags == a.flags &&
                         b.truth_flags == a.truth_flags && b.inst_flags == a.inst_flags &&
                         b.squawk_code == a.squawk_code && b.flaps_detent_deg == a.flaps_detent_deg &&
                         b.switch_bits == a.switch_bits && b.pilot_flags_lo == a.pilot_flags_lo &&
                         b.pilot_flags_hi == a.pilot_flags_hi && b.fcc_redundancy_mode == a.fcc_redundancy_mode &&
                         b.active_lane == a.active_lane && b.scenario_index == a.scenario_index &&
                         b.dep_icao[0] == a.dep_icao[0] && b.adsb_count == a.adsb_count &&
                         b.violation_cnt == a.violation_cnt &&
                         b.precip_type == a.precip_type &&
                         b.surface_contamination == a.surface_contamination &&
                         b.runway_rcc == a.runway_rcc &&
                         b.isa_delta_t_c == a.isa_delta_t_c,
                         "LSFB integer/char round-trip exact");
        __CPROVER_assert(f64_bits(b.sim_time_s) == f64_bits(a.sim_time_s) &&
                         f64_bits(b.lat_deg) == f64_bits(a.lat_deg) &&
                         f64_bits(b.lon_deg) == f64_bits(a.lon_deg) &&
                         f32_bits(b.alt_msl_ft) == f32_bits(a.alt_msl_ft) &&
                         f32_bits(b.ias_kt) == f32_bits(a.ias_kt) &&
                         f32_bits(b.load_factor_g) == f32_bits(a.load_factor_g) &&
                         f32_bits(b.max_ias_kt) == f32_bits(a.max_ias_kt) &&
                         f32_bits(b.precip_rate_norm) == f32_bits(a.precip_rate_norm) &&
                         f32_bits(b.nexrad_dbz) == f32_bits(a.nexrad_dbz) &&
                         f32_bits(b.turbulence_intensity) == f32_bits(a.turbulence_intensity) &&
                         f32_bits(b.convective_vertical_fpm) == f32_bits(a.convective_vertical_fpm) &&
                         f32_bits(b.lightning_intensity) == f32_bits(a.lightning_intensity) &&
                         f32_bits(b.gear_static_friction) == f32_bits(a.gear_static_friction) &&
                         f32_bits(b.density_altitude_ft) == f32_bits(a.density_altitude_ft),
                         "LSFB float/double bitwise round-trip exact");
        LEFTSEAT_CBMC_COVER_GOAL(a.isa_delta_t_c < 0 && b.isa_delta_t_c == a.isa_delta_t_c);
    }

    /* 2. LSCB 64 B round-trip (incl. negative int16_t & >=0x8000 uint16_t) */
    {
        LscbCommand_t a;
        LscbCommand_t b;
        uint8_t buf[64];
        lscb_command_init(&a);
        a.cmd_opcode = nondet_u8();
        a.control_mode = nondet_u8();
        a.paused = nondet_u8();
        a.esp_enabled = nondet_u8();
        a.time_warp = nondet_float();
        a.step_count = nondet_u16();
        a.scenario_index = nondet_u16();
        a.aileron_e4 = nondet_i16();
        a.elevator_e4 = nondet_i16();
        a.rudder_e4 = nondet_i16();
        a.elevator_trim_e4 = nondet_i16();
        a.left_brake_e4 = nondet_u16();
        a.right_brake_e4 = nondet_u16();
        a.throttle_e4 = nondet_u16();
        a.mixture_e4 = nondet_u16();
        a.kollsman_e2 = nondet_u16();
        a.com_khz_off = nondet_u16();
        a.nav_khz_off = nondet_u16();
        a.obs_e1 = nondet_u16();
        a.switch_mask = nondet_u32();
        a.switch_values = nondet_u32();
        a.flaps_detent_deg = nondet_u8();
        a.fuel_selector = nondet_u8();
        a.magneto_switch = nondet_u8();
        a.primer_stroke_count = nondet_u8();
        a.takeover_flag = nondet_u8();
        a.chaos_id = nondet_u8();
        a.fcc_fault_lane = nondet_u8();
        a.fcc_fault_mode = nondet_u8();
        a.fcc_fault_param = nondet_float();
        a.client_seq = nondet_u32();

        lscb_command_pack(&a, buf);
        __CPROVER_assert(lscb_command_unpack(buf, &b) == 0, "LSCB pack->unpack returns 0");
        __CPROVER_assert(b.cmd_opcode == a.cmd_opcode && b.control_mode == a.control_mode &&
                         b.paused == a.paused && b.esp_enabled == a.esp_enabled &&
                         f32_bits(b.time_warp) == f32_bits(a.time_warp) &&
                         b.step_count == a.step_count && b.scenario_index == a.scenario_index &&
                         b.aileron_e4 == a.aileron_e4 && b.elevator_e4 == a.elevator_e4 &&
                         b.rudder_e4 == a.rudder_e4 && b.elevator_trim_e4 == a.elevator_trim_e4 &&
                         b.left_brake_e4 == a.left_brake_e4 && b.right_brake_e4 == a.right_brake_e4 &&
                         b.throttle_e4 == a.throttle_e4 && b.mixture_e4 == a.mixture_e4 &&
                         b.kollsman_e2 == a.kollsman_e2 && b.com_khz_off == a.com_khz_off &&
                         b.nav_khz_off == a.nav_khz_off && b.obs_e1 == a.obs_e1 &&
                         b.switch_mask == a.switch_mask && b.switch_values == a.switch_values &&
                         b.flaps_detent_deg == a.flaps_detent_deg && b.fuel_selector == a.fuel_selector &&
                         b.magneto_switch == a.magneto_switch && b.primer_stroke_count == a.primer_stroke_count &&
                         b.takeover_flag == a.takeover_flag && b.chaos_id == a.chaos_id &&
                         b.fcc_fault_lane == a.fcc_fault_lane && b.fcc_fault_mode == a.fcc_fault_mode &&
                         f32_bits(b.fcc_fault_param) == f32_bits(a.fcc_fault_param) &&
                         b.client_seq == a.client_seq,
                         "LSCB bijective round-trip exact");
        LEFTSEAT_CBMC_COVER_GOAL(a.aileron_e4 < 0 && b.aileron_e4 == a.aileron_e4);
    }

    /* 3. LSRB 48 B round-trip */
    {
        LsrbHeader_t a;
        LsrbHeader_t b;
        uint8_t buf[48];
        lsrb_header_init(&a);
        a.flags = nondet_u16();
        a.duration_s = nondet_double();
        a.sample_hz = nondet_float();
        a.frame_count = nondet_u32();
        a.seed = nondet_u32();
        a.checkride_score = nondet_float();
        a.checkride_passed = nondet_u8();
        a.meta_bytes = nondet_u16();
        a.highlights_count = nondet_u16();
        a.world_bytes = nondet_u32();
        a.frames_bytes = nondet_u32();

        lsrb_header_pack(&a, buf);
        __CPROVER_assert(lsrb_header_unpack(buf, &b) == 0, "LSRB pack->unpack returns 0");
        __CPROVER_assert(b.version == a.version && b.flags == a.flags &&
                         f64_bits(b.duration_s) == f64_bits(a.duration_s) &&
                         f32_bits(b.sample_hz) == f32_bits(a.sample_hz) &&
                         b.frame_count == a.frame_count && b.seed == a.seed &&
                         f32_bits(b.checkride_score) == f32_bits(a.checkride_score) &&
                         b.checkride_passed == a.checkride_passed &&
                         b.meta_bytes == a.meta_bytes && b.highlights_count == a.highlights_count &&
                         b.world_bytes == a.world_bytes && b.frames_bytes == a.frames_bytes,
                         "LSRB bijective round-trip exact");
    }

    /* 4. LSWB 32 B round-trip */
    {
        LswbHeader_t a;
        LswbHeader_t b;
        uint8_t buf[32];
        lswb_header_init(&a);
        a.world_seq = nondet_u16();
        a.origin_lat_deg = nondet_double();
        a.origin_lon_deg = nondet_double();
        a.origin_elev_ft = nondet_float();
        a.origin_icao[0] = nondet_char();
        a.origin_icao[1] = nondet_char();
        a.origin_icao[2] = nondet_char();
        a.origin_icao[3] = nondet_char();

        lswb_header_pack(&a, buf);
        __CPROVER_assert(lswb_header_unpack(buf, &b) == 0, "LSWB pack->unpack returns 0");
        __CPROVER_assert(b.version == a.version && b.world_seq == a.world_seq &&
                         f64_bits(b.origin_lat_deg) == f64_bits(a.origin_lat_deg) &&
                         f64_bits(b.origin_lon_deg) == f64_bits(a.origin_lon_deg) &&
                         f32_bits(b.origin_elev_ft) == f32_bits(a.origin_elev_ft) &&
                         b.origin_icao[0] == a.origin_icao[0] && b.origin_icao[1] == a.origin_icao[1] &&
                         b.origin_icao[2] == a.origin_icao[2] && b.origin_icao[3] == a.origin_icao[3],
                         "LSWB bijective round-trip exact");
    }

    /* 5. LSMN 16 B round-trip */
    {
        LsmnHeader_t a;
        LsmnHeader_t b;
        uint8_t buf[16];
        lsmn_header_init(&a);
        a.count = nondet_u16();
        a.generated_epoch_s = ((uint64_t)nondet_u32() << 32) | (uint64_t)nondet_u32();

        lsmn_header_pack(&a, buf);
        __CPROVER_assert(lsmn_header_unpack(buf, &b) == 0, "LSMN pack->unpack returns 0");
        __CPROVER_assert(b.version == a.version && b.count == a.count &&
                         b.generated_epoch_s == a.generated_epoch_s,
                         "LSMN bijective round-trip exact");
    }
}

static void check_bus_clamping_and_inits(void) {
    CockpitActuatorBus_t bus;
    TriplexAdahrsBus_t adahrs;
    FccFaultInjectionBus_t faults;
    uint16_t raw_sq;
    uint8_t raw_flaps;
    uint8_t raw_fuel;
    uint8_t raw_mag;
    uint16_t sq;
    uint8_t i;

    cockpit_actuator_bus_cold_and_dark(&bus);
    __CPROVER_assert(bus.parking_brake == 1u && bus.flaps_detent_deg == 0u &&
                     bus.fuel_selector == (uint8_t)FUEL_SEL_BOTH &&
                     bus.magneto_switch == (uint8_t)MAG_OFF &&
                     bus.squawk_code == 1200u,
                     "cold_and_dark defaults valid");

    bus.aileron = nondet_float();
    bus.elevator = nondet_float();
    bus.rudder = nondet_float();
    bus.elevator_trim = nondet_float();
    bus.left_brake = nondet_float();
    bus.right_brake = nondet_float();
    bus.throttle = nondet_float();
    bus.mixture = nondet_float();
    bus.kollsman_inhg = nondet_float();
    bus.com_freq_mhz = nondet_float();
    bus.nav_freq_mhz = nondet_float();
    bus.obs_deg = nondet_float();
    bus.dg_sync_heading_deg = nondet_float();

    raw_sq = nondet_u16();
    raw_flaps = nondet_u8();
    raw_fuel = nondet_u8();
    raw_mag = nondet_u8();

    bus.squawk_code = raw_sq;
    bus.flaps_detent_deg = raw_flaps;
    bus.fuel_selector = raw_fuel;
    bus.magneto_switch = raw_mag;
    bus.primer_stroke_count = nondet_u8();
    bus.carb_heat = nondet_u8();
    bus.pitot_heat = nondet_u8();
    bus.avionics_master = nondet_u8();
    bus.master_bat = nondet_u8();
    bus.master_alt = nondet_u8();
    bus.parking_brake = nondet_u8();
    bus.beacon_light = nondet_u8();
    bus.nav_lights = nondet_u8();
    bus.strobe_lights = nondet_u8();
    bus.taxi_light = nondet_u8();
    bus.landing_light = nondet_u8();
    bus.primer_locked = nondet_u8();
    bus.starter_crank_lockout = nondet_u8();
    bus.esp_currently_intervening = nondet_u8();
    bus.dg_sync_requested = nondet_u8();

    cockpit_actuator_bus_clamp(&bus);

    /* All 13 float channels finite and within exact bounds */
    __CPROVER_assert(isfinite(bus.aileron) && bus.aileron >= -1.0f && bus.aileron <= 1.0f, "aileron bounded");
    __CPROVER_assert(isfinite(bus.elevator) && bus.elevator >= -1.0f && bus.elevator <= 1.0f, "elevator bounded");
    __CPROVER_assert(isfinite(bus.rudder) && bus.rudder >= -1.0f && bus.rudder <= 1.0f, "rudder bounded");
    __CPROVER_assert(isfinite(bus.elevator_trim) && bus.elevator_trim >= -1.0f && bus.elevator_trim <= 1.0f, "trim bounded");
    __CPROVER_assert(isfinite(bus.left_brake) && bus.left_brake >= 0.0f && bus.left_brake <= 1.0f, "left_brake bounded");
    __CPROVER_assert(isfinite(bus.right_brake) && bus.right_brake >= 0.0f && bus.right_brake <= 1.0f, "right_brake bounded");
    __CPROVER_assert(isfinite(bus.throttle) && bus.throttle >= 0.0f && bus.throttle <= 1.0f, "throttle bounded");
    __CPROVER_assert(isfinite(bus.mixture) && bus.mixture >= 0.0f && bus.mixture <= 1.0f, "mixture bounded");
    __CPROVER_assert(isfinite(bus.kollsman_inhg) && bus.kollsman_inhg >= 28.00f && bus.kollsman_inhg <= 31.00f, "kollsman bounded");
    __CPROVER_assert(isfinite(bus.com_freq_mhz) && bus.com_freq_mhz >= 118.00f && bus.com_freq_mhz <= 136.975f, "com_freq bounded");
    __CPROVER_assert(isfinite(bus.nav_freq_mhz) && bus.nav_freq_mhz >= 108.00f && bus.nav_freq_mhz <= 117.95f, "nav_freq bounded");
    __CPROVER_assert(isfinite(bus.obs_deg) && bus.obs_deg >= 0.0f && bus.obs_deg <= 360.0f, "obs_deg bounded");
    __CPROVER_assert(isfinite(bus.dg_sync_heading_deg) && bus.dg_sync_heading_deg >= 0.0f && bus.dg_sync_heading_deg <= 360.0f, "dg_sync bounded");

    /* Octal squawk postcondition */
    sq = bus.squawk_code;
    __CPROVER_assert(sq <= 7777u &&
                     (sq % 10u) <= 7u &&
                     ((sq / 10u) % 10u) <= 7u &&
                     ((sq / 100u) % 10u) <= 7u &&
                     ((sq / 1000u) % 10u) <= 7u,
                     "squawk octal digits <= 7");

    /* Detent & enum postconditions */
    __CPROVER_assert(bus.flaps_detent_deg == 0u || bus.flaps_detent_deg == 10u ||
                     bus.flaps_detent_deg == 20u || bus.flaps_detent_deg == 30u,
                     "flap detent in {0,10,20,30}");
    __CPROVER_assert(bus.fuel_selector <= (uint8_t)FUEL_SEL_RIGHT, "fuel_selector enum bounded");
    __CPROVER_assert(bus.magneto_switch <= (uint8_t)MAG_START, "magneto_switch enum bounded");

    /* 15 boolean fields normalized to {0, 1} */
    __CPROVER_assert(bus.carb_heat <= 1u && bus.pitot_heat <= 1u &&
                     bus.avionics_master <= 1u && bus.master_bat <= 1u &&
                     bus.master_alt <= 1u && bus.parking_brake <= 1u &&
                     bus.beacon_light <= 1u && bus.nav_lights <= 1u &&
                     bus.strobe_lights <= 1u && bus.taxi_light <= 1u &&
                     bus.landing_light <= 1u && bus.primer_locked <= 1u &&
                     bus.starter_crank_lockout <= 1u && bus.esp_currently_intervening <= 1u &&
                     bus.dg_sync_requested <= 1u,
                     "all 15 boolean fields in {0,1}");

    /* TriplexAdahrsBus_t & FccFaultInjectionBus_t init bounds */
    triplex_adahrs_bus_init(&adahrs);
    __CPROVER_assert(adahrs.weight_scale_factor == 1.0f && adahrs.bus_voltage_v.value == 28.0f, "adahrs init valid");
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        __CPROVER_assert(adahrs.ch[i].channel_healthy == 1u && adahrs.ch[i].normal_g.value == 1.0f, "adahrs ch init");
    }

    fcc_fault_injection_bus_init(&faults);
    for (i = 0u; i < (uint8_t)FCC_FAULT_MAX_LANES; ++i) {
        __CPROVER_assert(faults.lane_fault_mode[i] == (uint8_t)FCC_FAULT_NONE &&
                         faults.lane_fault_param[i] == 0.0f,
                         "fault lane init");
    }
    for (i = 0u; i < (uint8_t)MAX_ADAHRS_CHANNELS; ++i) {
        __CPROVER_assert(faults.adahrs_ssm_override[i] == 0xFFu &&
                         faults.adahrs_inject_nan[i] == 0u,
                         "fault adahrs init");
    }

    LEFTSEAT_CBMC_COVER_GOAL(raw_sq > 7777u);
    LEFTSEAT_CBMC_COVER_GOAL(raw_sq <= 7777u && (raw_sq % 10u) > 7u);
    LEFTSEAT_CBMC_COVER_GOAL(bus.flaps_detent_deg == 0u);
    LEFTSEAT_CBMC_COVER_GOAL(bus.flaps_detent_deg == 10u);
    LEFTSEAT_CBMC_COVER_GOAL(bus.flaps_detent_deg == 20u);
    LEFTSEAT_CBMC_COVER_GOAL(bus.flaps_detent_deg == 30u);
    LEFTSEAT_CBMC_COVER_GOAL(raw_fuel > (uint8_t)FUEL_SEL_RIGHT);
    LEFTSEAT_CBMC_COVER_GOAL(raw_mag > (uint8_t)MAG_START);
}

int main(void) {
    check_null_safety();
    check_untrusted_raw_buffers();
    check_round_trip_bijection();
    check_bus_clamping_and_inits();
    return 0;
}
