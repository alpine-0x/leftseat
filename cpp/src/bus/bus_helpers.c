#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static float bus_clamp_f32(float x, float lo, float hi) {
    if (!isfinite(x)) {
        return 0.0f;
    }
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

static float bus_wrap_360_f32(float deg) {
    float r;
    if (!isfinite(deg)) {
        return 0.0f;
    }
    r = fmodf(deg, 360.0f);
    if (r < 0.0f) {
        r += 360.0f;
    }
    return r;
}

void triplex_adahrs_bus_init(TriplexAdahrsBus_t *bus) {
    size_t i;
    if (bus == NULL) {
        return;
    }
    memset(bus, 0, sizeof(*bus));
    for (i = 0u; i < (size_t)MAX_ADAHRS_CHANNELS; ++i) {
        bus->ch[i].channel_healthy = 1u;
        bus->ch[i].oat_c.value = 15.0f;
        bus->ch[i].normal_g.value = 1.0f;
    }
    bus->bus_voltage_v.value = 28.0f;
    bus->weight_scale_factor = 1.0f;
}

void cockpit_actuator_bus_cold_and_dark(CockpitActuatorBus_t *bus) {
    if (bus == NULL) {
        return;
    }
    memset(bus, 0, sizeof(*bus));
    bus->parking_brake = 1u;
    bus->flaps_detent_deg = 0u;
    bus->fuel_selector = (uint8_t)FUEL_SEL_BOTH;
    bus->magneto_switch = (uint8_t)MAG_OFF;
    bus->primer_locked = 1u;
    bus->kollsman_inhg = 29.92f;
    bus->com_freq_mhz = 118.60f;
    bus->nav_freq_mhz = 114.10f;
    bus->obs_deg = 0.0f;
    bus->dg_sync_heading_deg = 0.0f;
    bus->dg_sync_requested = 0u;
    bus->squawk_code = 1200u;
}

void cockpit_actuator_bus_clamp(CockpitActuatorBus_t *bus) {
    uint16_t sq;
    uint8_t f;

    if (bus == NULL) {
        return;
    }

    bus->aileron = bus_clamp_f32(bus->aileron, -1.0f, 1.0f);
    bus->elevator = bus_clamp_f32(bus->elevator, -1.0f, 1.0f);
    bus->rudder = bus_clamp_f32(bus->rudder, -1.0f, 1.0f);
    bus->elevator_trim = bus_clamp_f32(bus->elevator_trim, -1.0f, 1.0f);

    bus->left_brake = bus_clamp_f32(bus->left_brake, 0.0f, 1.0f);
    bus->right_brake = bus_clamp_f32(bus->right_brake, 0.0f, 1.0f);
    bus->throttle = bus_clamp_f32(bus->throttle, 0.0f, 1.0f);
    bus->mixture = bus_clamp_f32(bus->mixture, 0.0f, 1.0f);

    if (!isfinite(bus->kollsman_inhg)) {
        bus->kollsman_inhg = 29.92f;
    } else {
        bus->kollsman_inhg = bus_clamp_f32(bus->kollsman_inhg, 28.00f, 31.00f);
    }

    if (!isfinite(bus->com_freq_mhz)) {
        bus->com_freq_mhz = 118.60f;
    } else {
        bus->com_freq_mhz = bus_clamp_f32(bus->com_freq_mhz, 118.00f, 136.975f);
    }

    if (!isfinite(bus->nav_freq_mhz)) {
        bus->nav_freq_mhz = 114.10f;
    } else {
        bus->nav_freq_mhz = bus_clamp_f32(bus->nav_freq_mhz, 108.00f, 117.95f);
    }

    bus->obs_deg = bus_wrap_360_f32(bus->obs_deg);
    bus->dg_sync_heading_deg = bus_wrap_360_f32(bus->dg_sync_heading_deg);

    sq = bus->squawk_code;
    if (sq > 7777u) {
        sq = 1200u;
    } else {
        uint16_t d0 = (uint16_t)(sq % 10u);
        uint16_t d1 = (uint16_t)((sq / 10u) % 10u);
        uint16_t d2 = (uint16_t)((sq / 100u) % 10u);
        uint16_t d3 = (uint16_t)((sq / 1000u) % 10u);
        if (d0 > 7u) { d0 = 7u; }
        if (d1 > 7u) { d1 = 7u; }
        if (d2 > 7u) { d2 = 7u; }
        sq = (uint16_t)(d3 * 1000u + d2 * 100u + d1 * 10u + d0);
    }
    bus->squawk_code = sq;

    /* Snap to nearest valid mechanical detent: {0, 10, 20, 30} */
    f = bus->flaps_detent_deg;
    if (f <= 5u) {
        bus->flaps_detent_deg = 0u;
    } else if (f <= 15u) {
        bus->flaps_detent_deg = 10u;
    } else if (f <= 25u) {
        bus->flaps_detent_deg = 20u;
    } else {
        bus->flaps_detent_deg = 30u;
    }

    if (bus->fuel_selector > (uint8_t)FUEL_SEL_RIGHT) {
        bus->fuel_selector = (uint8_t)FUEL_SEL_BOTH;
    }
    if (bus->magneto_switch > (uint8_t)MAG_START) {
        bus->magneto_switch = (uint8_t)MAG_OFF;
    }

    bus->carb_heat = bus->carb_heat ? 1u : 0u;
    bus->pitot_heat = bus->pitot_heat ? 1u : 0u;
    bus->avionics_master = bus->avionics_master ? 1u : 0u;
    bus->master_bat = bus->master_bat ? 1u : 0u;
    bus->master_alt = bus->master_alt ? 1u : 0u;
    bus->parking_brake = bus->parking_brake ? 1u : 0u;
    bus->beacon_light = bus->beacon_light ? 1u : 0u;
    bus->nav_lights = bus->nav_lights ? 1u : 0u;
    bus->strobe_lights = bus->strobe_lights ? 1u : 0u;
    bus->taxi_light = bus->taxi_light ? 1u : 0u;
    bus->landing_light = bus->landing_light ? 1u : 0u;
    bus->primer_locked = bus->primer_locked ? 1u : 0u;
    bus->starter_crank_lockout = bus->starter_crank_lockout ? 1u : 0u;
    bus->esp_currently_intervening = bus->esp_currently_intervening ? 1u : 0u;
    bus->dg_sync_requested = bus->dg_sync_requested ? 1u : 0u;
}

void fcc_fault_injection_bus_init(FccFaultInjectionBus_t *bus) {
    size_t i;
    if (bus == NULL) {
        return;
    }
    memset(bus, 0, sizeof(*bus));
    for (i = 0u; i < (size_t)FCC_FAULT_MAX_LANES; ++i) {
        bus->lane_fault_mode[i] = (uint8_t)FCC_FAULT_NONE;
        bus->lane_fault_param[i] = 0.0f;
    }
    for (i = 0u; i < (size_t)MAX_ADAHRS_CHANNELS; ++i) {
        bus->adahrs_ssm_override[i] = 0xFFu;
        bus->adahrs_inject_nan[i] = 0u;
    }
}

void lsfb_header_init(LsfbHeader_t *hdr) {
    if (hdr == NULL) {
        return;
    }
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic[0] = LSFB_MAGIC_0;
    hdr->magic[1] = LSFB_MAGIC_1;
    hdr->magic[2] = LSFB_MAGIC_2;
    hdr->magic[3] = LSFB_MAGIC_3;
    hdr->version = LSRB_PROTOCOL_VERSION;
    hdr->time_warp = 1.0f;
    hdr->checkride_score = 100.0f;
    hdr->act_kollsman_inhg = 29.92f;
    hdr->act_com_freq_mhz = 118.60f;
    hdr->act_nav_freq_mhz = 114.10f;
    hdr->squawk_code = 1200u;
    hdr->traffic_cpa_nm = -1.0f;
    hdr->traffic_cpa_time_s = -1.0f;
    hdr->vector_heading_mag_deg = -1.0f;
    hdr->vector_alt_msl_ft = -1.0f;
    hdr->min_load_factor_g = 1.0f;
    hdr->max_load_factor_g = 1.0f;
    hdr->min_airborne_traffic_sep_nm = -1.0f;
    hdr->min_ground_traffic_sep_m = -1.0f;
    hdr->lane_health_mask = 0x07u;
    hdr->adahrs_health_mask = 0x07u;
    hdr->gear_static_friction = 0.80f;
    hdr->runway_rcc = 6u;
}

void lsfb_header_pack(const LsfbHeader_t *h, uint8_t out[544]) {
    if (h == NULL || out == NULL) {
        return;
    }
    memcpy(out + 0x000, h->magic, 4u);
    lsrb_write_u16_le(out + 0x004, h->version);
    lsrb_write_u16_le(out + 0x006, h->flags);

    lsrb_write_f64_le(out + 0x008, h->sim_time_s);
    lsrb_write_f64_le(out + 0x010, h->lat_deg);
    lsrb_write_f64_le(out + 0x018, h->lon_deg);

    lsrb_write_f32_le(out + 0x020, h->alt_msl_ft);
    lsrb_write_f32_le(out + 0x024, h->alt_agl_ft);
    lsrb_write_f32_le(out + 0x028, h->heading_true_deg);
    lsrb_write_f32_le(out + 0x02C, h->pitch_deg);
    lsrb_write_f32_le(out + 0x030, h->roll_deg);
    lsrb_write_f32_le(out + 0x034, h->tas_kt);
    lsrb_write_f32_le(out + 0x038, h->ias_kt);
    lsrb_write_f32_le(out + 0x03C, h->groundspeed_kt);
    lsrb_write_f32_le(out + 0x040, h->vertical_speed_fpm);
    lsrb_write_f32_le(out + 0x044, h->load_factor_g);
    lsrb_write_f32_le(out + 0x048, h->alpha_deg);
    lsrb_write_f32_le(out + 0x04C, h->rpm);
    lsrb_write_f32_le(out + 0x050, h->oil_pressure_psi);
    lsrb_write_f32_le(out + 0x054, h->oil_temp_f);
    lsrb_write_f32_le(out + 0x058, h->cht_f);
    lsrb_write_f32_le(out + 0x05C, h->egt_f);

    lsrb_write_f32_le(out + 0x060, h->bus_voltage_v);
    lsrb_write_f32_le(out + 0x064, h->ammeter_a);
    lsrb_write_f32_le(out + 0x068, h->fuel_left_gal);
    lsrb_write_f32_le(out + 0x06C, h->fuel_right_gal);
    lsrb_write_f32_le(out + 0x070, h->wind_from_deg);
    lsrb_write_f32_le(out + 0x074, h->wind_speed_kt);
    lsrb_write_f32_le(out + 0x078, h->visibility_sm);
    lsrb_write_f32_le(out + 0x07C, h->ceiling_agl_ft);
    lsrb_write_f32_le(out + 0x080, h->gross_weight_lbs);
    lsrb_write_f32_le(out + 0x084, h->cg_x_in);
    lsrb_write_f32_le(out + 0x088, h->airframe_ice_fraction);
    lsrb_write_f32_le(out + 0x08C, h->orographic_vertical_fpm);

    lsrb_write_f32_le(out + 0x090, h->time_warp);
    lsrb_write_f32_le(out + 0x094, h->checkride_score);
    lsrb_write_f32_le(out + 0x098, h->fd_pitch_deg);
    lsrb_write_f32_le(out + 0x09C, h->fd_roll_deg);

    lsrb_write_u32_le(out + 0x0A0, h->truth_flags);
    lsrb_write_u32_le(out + 0x0A4, h->active_faults_mask);

    lsrb_write_f32_le(out + 0x0A8, h->inst_ias_kt);
    lsrb_write_f32_le(out + 0x0AC, h->inst_altimeter_ft);
    lsrb_write_f32_le(out + 0x0B0, h->inst_vsi_fpm);
    lsrb_write_f32_le(out + 0x0B4, h->inst_attitude_pitch_deg);
    lsrb_write_f32_le(out + 0x0B8, h->inst_attitude_roll_deg);
    lsrb_write_f32_le(out + 0x0BC, h->inst_dg_heading_deg);
    lsrb_write_f32_le(out + 0x0C0, h->inst_vacuum_inhg);
    lsrb_write_f32_le(out + 0x0C4, h->inst_turn_rate_dps);
    lsrb_write_f32_le(out + 0x0C8, h->inst_slip_ball_norm);
    lsrb_write_f32_le(out + 0x0CC, h->inst_mag_compass_deg);
    lsrb_write_f32_le(out + 0x0D0, h->inst_tach_rpm);
    lsrb_write_f32_le(out + 0x0D4, h->inst_oil_pressure_psi);
    lsrb_write_f32_le(out + 0x0D8, h->inst_oil_temp_f);
    lsrb_write_f32_le(out + 0x0DC, h->inst_cht_f);
    lsrb_write_f32_le(out + 0x0E0, h->inst_egt_f);
    lsrb_write_f32_le(out + 0x0E4, h->inst_fuel_left_gal);
    lsrb_write_f32_le(out + 0x0E8, h->inst_fuel_right_gal);
    lsrb_write_f32_le(out + 0x0EC, h->inst_fuel_flow_gph);
    lsrb_write_f32_le(out + 0x0F0, h->inst_engine_roughness_g);
    lsrb_write_f32_le(out + 0x0F4, h->inst_bus_voltage_v);
    lsrb_write_f32_le(out + 0x0F8, h->inst_ammeter_a);
    lsrb_write_f32_le(out + 0x0FC, h->inst_flaps_position_deg);
    lsrb_write_f32_le(out + 0x100, h->inst_oat_c);
    lsrb_write_f32_le(out + 0x104, h->inst_gps_groundspeed_kt);
    lsrb_write_f32_le(out + 0x108, h->inst_gps_track_deg);
    lsrb_write_f32_le(out + 0x10C, h->inst_radar_alt_agl_ft);
    lsrb_write_f32_le(out + 0x110, h->inst_ils_loc_dots);
    lsrb_write_f32_le(out + 0x114, h->inst_ils_gs_dots);
    lsrb_write_f32_le(out + 0x118, h->inst_vor_cdi_dots);
    lsrb_write_f32_le(out + 0x11C, h->inst_dme_nm);

    lsrb_write_u32_le(out + 0x120, h->inst_flags);
    lsrb_write_f32_le(out + 0x124, h->vor_radial_deg);
    memcpy(out + 0x128, h->ils_ident, 4u);
    memcpy(out + 0x12C, h->vor_ident, 4u);

    lsrb_write_f32_le(out + 0x130, h->act_aileron);
    lsrb_write_f32_le(out + 0x134, h->act_elevator);
    lsrb_write_f32_le(out + 0x138, h->act_rudder);
    lsrb_write_f32_le(out + 0x13C, h->act_elevator_trim);
    lsrb_write_f32_le(out + 0x140, h->act_left_brake);
    lsrb_write_f32_le(out + 0x144, h->act_right_brake);
    lsrb_write_f32_le(out + 0x148, h->act_throttle);
    lsrb_write_f32_le(out + 0x14C, h->act_mixture);
    lsrb_write_f32_le(out + 0x150, h->act_kollsman_inhg);
    lsrb_write_f32_le(out + 0x154, h->act_com_freq_mhz);
    lsrb_write_f32_le(out + 0x158, h->act_nav_freq_mhz);
    lsrb_write_f32_le(out + 0x15C, h->act_obs_deg);

    lsrb_write_u16_le(out + 0x160, h->squawk_code);
    out[0x162] = h->flaps_detent_deg;
    out[0x163] = h->primer_stroke_count;
    lsrb_write_u32_le(out + 0x164, h->switch_bits);

    lsrb_write_f32_le(out + 0x168, h->raw_pitot_ias_kt);
    lsrb_write_f32_le(out + 0x16C, h->aero_ias_kt);
    lsrb_write_f32_le(out + 0x170, h->gps_wind_ias_kt);
    lsrb_write_f32_le(out + 0x174, h->est_ias_kt);
    lsrb_write_f32_le(out + 0x178, h->est_pitch_deg);
    lsrb_write_f32_le(out + 0x17C, h->est_roll_deg);
    lsrb_write_f32_le(out + 0x180, h->est_heading_true_deg);
    lsrb_write_f32_le(out + 0x184, h->est_alt_msl_ft);
    lsrb_write_f32_le(out + 0x188, h->est_vsi_fpm);
    lsrb_write_f32_le(out + 0x18C, h->carb_ice_fraction);
    lsrb_write_f32_le(out + 0x190, h->nav_cdi_dots);
    lsrb_write_f32_le(out + 0x194, h->nav_gp_dots);
    lsrb_write_f32_le(out + 0x198, h->traffic_cpa_nm);
    lsrb_write_f32_le(out + 0x19C, h->traffic_cpa_time_s);
    lsrb_write_f32_le(out + 0x1A0, h->vector_heading_mag_deg);
    lsrb_write_f32_le(out + 0x1A4, h->vector_alt_msl_ft);

    lsrb_write_u32_le(out + 0x1A8, h->pilot_flags_lo);
    lsrb_write_u32_le(out + 0x1AC, h->pilot_flags_hi);

    out[0x1B0] = h->fcc_redundancy_mode;
    out[0x1B1] = h->active_lane;
    out[0x1B2] = h->lane_health_mask;
    out[0x1B3] = h->adahrs_health_mask;
    out[0x1B4] = h->gfc_lat_mode;
    out[0x1B5] = h->gfc_vert_mode;
    out[0x1B6] = h->gfc_lat_armed;
    out[0x1B7] = h->gfc_vert_armed;

    lsrb_write_u16_le(out + 0x1B8, h->scenario_index);
    lsrb_write_u16_le(out + 0x1BA, h->world_seq);
    lsrb_write_u16_le(out + 0x1BC, h->bt_seq);
    lsrb_write_u16_le(out + 0x1BE, h->taxi_seq);

    memcpy(out + 0x1C0, h->dep_icao, 4u);
    memcpy(out + 0x1C4, h->dst_icao, 4u);
    memcpy(out + 0x1C8, h->div_icao, 4u);
    memcpy(out + 0x1CC, h->dst_rwy, 4u);
    memcpy(out + 0x1D0, h->div_rwy, 4u);
    out[0x1D4] = h->tracon_sector_enum;
    out[0x1D5] = h->adahrs_ssm_packed;
    lsrb_write_u16_le(out + 0x1D6, h->tail_bytes);

    lsrb_write_f32_le(out + 0x1D8, h->max_ias_kt);
    lsrb_write_f32_le(out + 0x1DC, h->max_load_factor_g);
    lsrb_write_f32_le(out + 0x1E0, h->min_load_factor_g);
    lsrb_write_f32_le(out + 0x1E4, h->taxi_centerline_rms_m);
    lsrb_write_f32_le(out + 0x1E8, h->taxi_max_straight_kt);
    lsrb_write_f32_le(out + 0x1EC, h->taxi_max_turn_kt);
    lsrb_write_f32_le(out + 0x1F0, h->min_airborne_traffic_sep_nm);
    lsrb_write_f32_le(out + 0x1F4, h->min_ground_traffic_sep_m);

    lsrb_write_u16_le(out + 0x1F8, h->adsb_count);
    out[0x1FA] = h->glide_pts;
    out[0x1FB] = h->cloud_cnt;
    out[0x1FC] = h->event_cnt;
    out[0x1FD] = h->radio_cnt;
    out[0x1FE] = h->touchdown_cnt;
    out[0x1FF] = h->violation_cnt;

    lsrb_write_f32_le(out + 0x200, h->precip_rate_norm);
    lsrb_write_f32_le(out + 0x204, h->nexrad_dbz);
    lsrb_write_f32_le(out + 0x208, h->turbulence_intensity);
    lsrb_write_f32_le(out + 0x20C, h->convective_vertical_fpm);
    lsrb_write_f32_le(out + 0x210, h->lightning_intensity);
    lsrb_write_f32_le(out + 0x214, h->gear_static_friction);
    lsrb_write_f32_le(out + 0x218, h->density_altitude_ft);
    out[0x21C] = h->precip_type;
    out[0x21D] = h->surface_contamination;
    out[0x21E] = h->runway_rcc;
    lsrb_write_i8(out + 0x21F, h->isa_delta_t_c);
}

int lsfb_header_unpack(const uint8_t in[544], LsfbHeader_t *h) {
    if (in == NULL || h == NULL) {
        return -1;
    }
    if (in[0] != (uint8_t)LSFB_MAGIC_0 || in[1] != (uint8_t)LSFB_MAGIC_1 ||
        in[2] != (uint8_t)LSFB_MAGIC_2 || in[3] != (uint8_t)LSFB_MAGIC_3) {
        return -1;
    }

    memcpy(h->magic, in + 0x000, 4u);
    h->version = lsrb_read_u16_le(in + 0x004);
    h->flags = lsrb_read_u16_le(in + 0x006);

    h->sim_time_s = lsrb_read_f64_le(in + 0x008);
    h->lat_deg = lsrb_read_f64_le(in + 0x010);
    h->lon_deg = lsrb_read_f64_le(in + 0x018);

    h->alt_msl_ft = lsrb_read_f32_le(in + 0x020);
    h->alt_agl_ft = lsrb_read_f32_le(in + 0x024);
    h->heading_true_deg = lsrb_read_f32_le(in + 0x028);
    h->pitch_deg = lsrb_read_f32_le(in + 0x02C);
    h->roll_deg = lsrb_read_f32_le(in + 0x030);
    h->tas_kt = lsrb_read_f32_le(in + 0x034);
    h->ias_kt = lsrb_read_f32_le(in + 0x038);
    h->groundspeed_kt = lsrb_read_f32_le(in + 0x03C);
    h->vertical_speed_fpm = lsrb_read_f32_le(in + 0x040);
    h->load_factor_g = lsrb_read_f32_le(in + 0x044);
    h->alpha_deg = lsrb_read_f32_le(in + 0x048);
    h->rpm = lsrb_read_f32_le(in + 0x04C);
    h->oil_pressure_psi = lsrb_read_f32_le(in + 0x050);
    h->oil_temp_f = lsrb_read_f32_le(in + 0x054);
    h->cht_f = lsrb_read_f32_le(in + 0x058);
    h->egt_f = lsrb_read_f32_le(in + 0x05C);

    h->bus_voltage_v = lsrb_read_f32_le(in + 0x060);
    h->ammeter_a = lsrb_read_f32_le(in + 0x064);
    h->fuel_left_gal = lsrb_read_f32_le(in + 0x068);
    h->fuel_right_gal = lsrb_read_f32_le(in + 0x06C);
    h->wind_from_deg = lsrb_read_f32_le(in + 0x070);
    h->wind_speed_kt = lsrb_read_f32_le(in + 0x074);
    h->visibility_sm = lsrb_read_f32_le(in + 0x078);
    h->ceiling_agl_ft = lsrb_read_f32_le(in + 0x07C);
    h->gross_weight_lbs = lsrb_read_f32_le(in + 0x080);
    h->cg_x_in = lsrb_read_f32_le(in + 0x084);
    h->airframe_ice_fraction = lsrb_read_f32_le(in + 0x088);
    h->orographic_vertical_fpm = lsrb_read_f32_le(in + 0x08C);

    h->time_warp = lsrb_read_f32_le(in + 0x090);
    h->checkride_score = lsrb_read_f32_le(in + 0x094);
    h->fd_pitch_deg = lsrb_read_f32_le(in + 0x098);
    h->fd_roll_deg = lsrb_read_f32_le(in + 0x09C);

    h->truth_flags = lsrb_read_u32_le(in + 0x0A0);
    h->active_faults_mask = lsrb_read_u32_le(in + 0x0A4);

    h->inst_ias_kt = lsrb_read_f32_le(in + 0x0A8);
    h->inst_altimeter_ft = lsrb_read_f32_le(in + 0x0AC);
    h->inst_vsi_fpm = lsrb_read_f32_le(in + 0x0B0);
    h->inst_attitude_pitch_deg = lsrb_read_f32_le(in + 0x0B4);
    h->inst_attitude_roll_deg = lsrb_read_f32_le(in + 0x0B8);
    h->inst_dg_heading_deg = lsrb_read_f32_le(in + 0x0BC);
    h->inst_vacuum_inhg = lsrb_read_f32_le(in + 0x0C0);
    h->inst_turn_rate_dps = lsrb_read_f32_le(in + 0x0C4);
    h->inst_slip_ball_norm = lsrb_read_f32_le(in + 0x0C8);
    h->inst_mag_compass_deg = lsrb_read_f32_le(in + 0x0CC);
    h->inst_tach_rpm = lsrb_read_f32_le(in + 0x0D0);
    h->inst_oil_pressure_psi = lsrb_read_f32_le(in + 0x0D4);
    h->inst_oil_temp_f = lsrb_read_f32_le(in + 0x0D8);
    h->inst_cht_f = lsrb_read_f32_le(in + 0x0DC);
    h->inst_egt_f = lsrb_read_f32_le(in + 0x0E0);
    h->inst_fuel_left_gal = lsrb_read_f32_le(in + 0x0E4);
    h->inst_fuel_right_gal = lsrb_read_f32_le(in + 0x0E8);
    h->inst_fuel_flow_gph = lsrb_read_f32_le(in + 0x0EC);
    h->inst_engine_roughness_g = lsrb_read_f32_le(in + 0x0F0);
    h->inst_bus_voltage_v = lsrb_read_f32_le(in + 0x0F4);
    h->inst_ammeter_a = lsrb_read_f32_le(in + 0x0F8);
    h->inst_flaps_position_deg = lsrb_read_f32_le(in + 0x0FC);
    h->inst_oat_c = lsrb_read_f32_le(in + 0x100);
    h->inst_gps_groundspeed_kt = lsrb_read_f32_le(in + 0x104);
    h->inst_gps_track_deg = lsrb_read_f32_le(in + 0x108);
    h->inst_radar_alt_agl_ft = lsrb_read_f32_le(in + 0x10C);
    h->inst_ils_loc_dots = lsrb_read_f32_le(in + 0x110);
    h->inst_ils_gs_dots = lsrb_read_f32_le(in + 0x114);
    h->inst_vor_cdi_dots = lsrb_read_f32_le(in + 0x118);
    h->inst_dme_nm = lsrb_read_f32_le(in + 0x11C);

    h->inst_flags = lsrb_read_u32_le(in + 0x120);
    h->vor_radial_deg = lsrb_read_f32_le(in + 0x124);
    memcpy(h->ils_ident, in + 0x128, 4u);
    memcpy(h->vor_ident, in + 0x12C, 4u);

    h->act_aileron = lsrb_read_f32_le(in + 0x130);
    h->act_elevator = lsrb_read_f32_le(in + 0x134);
    h->act_rudder = lsrb_read_f32_le(in + 0x138);
    h->act_elevator_trim = lsrb_read_f32_le(in + 0x13C);
    h->act_left_brake = lsrb_read_f32_le(in + 0x140);
    h->act_right_brake = lsrb_read_f32_le(in + 0x144);
    h->act_throttle = lsrb_read_f32_le(in + 0x148);
    h->act_mixture = lsrb_read_f32_le(in + 0x14C);
    h->act_kollsman_inhg = lsrb_read_f32_le(in + 0x150);
    h->act_com_freq_mhz = lsrb_read_f32_le(in + 0x154);
    h->act_nav_freq_mhz = lsrb_read_f32_le(in + 0x158);
    h->act_obs_deg = lsrb_read_f32_le(in + 0x15C);

    h->squawk_code = lsrb_read_u16_le(in + 0x160);
    h->flaps_detent_deg = in[0x162];
    h->primer_stroke_count = in[0x163];
    h->switch_bits = lsrb_read_u32_le(in + 0x164);

    h->raw_pitot_ias_kt = lsrb_read_f32_le(in + 0x168);
    h->aero_ias_kt = lsrb_read_f32_le(in + 0x16C);
    h->gps_wind_ias_kt = lsrb_read_f32_le(in + 0x170);
    h->est_ias_kt = lsrb_read_f32_le(in + 0x174);
    h->est_pitch_deg = lsrb_read_f32_le(in + 0x178);
    h->est_roll_deg = lsrb_read_f32_le(in + 0x17C);
    h->est_heading_true_deg = lsrb_read_f32_le(in + 0x180);
    h->est_alt_msl_ft = lsrb_read_f32_le(in + 0x184);
    h->est_vsi_fpm = lsrb_read_f32_le(in + 0x188);
    h->carb_ice_fraction = lsrb_read_f32_le(in + 0x18C);
    h->nav_cdi_dots = lsrb_read_f32_le(in + 0x190);
    h->nav_gp_dots = lsrb_read_f32_le(in + 0x194);
    h->traffic_cpa_nm = lsrb_read_f32_le(in + 0x198);
    h->traffic_cpa_time_s = lsrb_read_f32_le(in + 0x19C);
    h->vector_heading_mag_deg = lsrb_read_f32_le(in + 0x1A0);
    h->vector_alt_msl_ft = lsrb_read_f32_le(in + 0x1A4);

    h->pilot_flags_lo = lsrb_read_u32_le(in + 0x1A8);
    h->pilot_flags_hi = lsrb_read_u32_le(in + 0x1AC);

    h->fcc_redundancy_mode = in[0x1B0];
    h->active_lane = in[0x1B1];
    h->lane_health_mask = in[0x1B2];
    h->adahrs_health_mask = in[0x1B3];
    h->gfc_lat_mode = in[0x1B4];
    h->gfc_vert_mode = in[0x1B5];
    h->gfc_lat_armed = in[0x1B6];
    h->gfc_vert_armed = in[0x1B7];

    h->scenario_index = lsrb_read_u16_le(in + 0x1B8);
    h->world_seq = lsrb_read_u16_le(in + 0x1BA);
    h->bt_seq = lsrb_read_u16_le(in + 0x1BC);
    h->taxi_seq = lsrb_read_u16_le(in + 0x1BE);

    memcpy(h->dep_icao, in + 0x1C0, 4u);
    memcpy(h->dst_icao, in + 0x1C4, 4u);
    memcpy(h->div_icao, in + 0x1C8, 4u);
    memcpy(h->dst_rwy, in + 0x1CC, 4u);
    memcpy(h->div_rwy, in + 0x1D0, 4u);
    h->tracon_sector_enum = in[0x1D4];
    h->adahrs_ssm_packed = in[0x1D5];
    h->tail_bytes = lsrb_read_u16_le(in + 0x1D6);

    h->max_ias_kt = lsrb_read_f32_le(in + 0x1D8);
    h->max_load_factor_g = lsrb_read_f32_le(in + 0x1DC);
    h->min_load_factor_g = lsrb_read_f32_le(in + 0x1E0);
    h->taxi_centerline_rms_m = lsrb_read_f32_le(in + 0x1E4);
    h->taxi_max_straight_kt = lsrb_read_f32_le(in + 0x1E8);
    h->taxi_max_turn_kt = lsrb_read_f32_le(in + 0x1EC);
    h->min_airborne_traffic_sep_nm = lsrb_read_f32_le(in + 0x1F0);
    h->min_ground_traffic_sep_m = lsrb_read_f32_le(in + 0x1F4);

    h->adsb_count = lsrb_read_u16_le(in + 0x1F8);
    h->glide_pts = in[0x1FA];
    h->cloud_cnt = in[0x1FB];
    h->event_cnt = in[0x1FC];
    h->radio_cnt = in[0x1FD];
    h->touchdown_cnt = in[0x1FE];
    h->violation_cnt = in[0x1FF];

    h->precip_rate_norm = lsrb_read_f32_le(in + 0x200);
    h->nexrad_dbz = lsrb_read_f32_le(in + 0x204);
    h->turbulence_intensity = lsrb_read_f32_le(in + 0x208);
    h->convective_vertical_fpm = lsrb_read_f32_le(in + 0x20C);
    h->lightning_intensity = lsrb_read_f32_le(in + 0x210);
    h->gear_static_friction = lsrb_read_f32_le(in + 0x214);
    h->density_altitude_ft = lsrb_read_f32_le(in + 0x218);
    h->precip_type = in[0x21C];
    h->surface_contamination = in[0x21D];
    h->runway_rcc = in[0x21E];
    h->isa_delta_t_c = lsrb_read_i8(in + 0x21F);
    return 0;
}

void lscb_command_init(LscbCommand_t *cmd) {
    if (cmd == NULL) {
        return;
    }
    memset(cmd, 0, sizeof(*cmd));
    cmd->magic[0] = LSCB_MAGIC_0;
    cmd->magic[1] = LSCB_MAGIC_1;
    cmd->magic[2] = LSCB_MAGIC_2;
    cmd->magic[3] = LSCB_MAGIC_3;
    cmd->control_mode = LSCB_U8_UNCHANGED;
    cmd->paused = LSCB_U8_UNCHANGED;
    cmd->esp_enabled = LSCB_U8_UNCHANGED;
    cmd->time_warp = -1.0f;
    cmd->scenario_index = LSCB_SCENARIO_UNCHANGED;
    cmd->aileron_e4 = LSCB_ANALOG_UNCHANGED_I16;
    cmd->elevator_e4 = LSCB_ANALOG_UNCHANGED_I16;
    cmd->rudder_e4 = LSCB_ANALOG_UNCHANGED_I16;
    cmd->elevator_trim_e4 = LSCB_ANALOG_UNCHANGED_I16;
    cmd->left_brake_e4 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->right_brake_e4 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->throttle_e4 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->mixture_e4 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->kollsman_e2 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->com_khz_off = LSCB_ANALOG_UNCHANGED_U16;
    cmd->nav_khz_off = LSCB_ANALOG_UNCHANGED_U16;
    cmd->obs_e1 = LSCB_ANALOG_UNCHANGED_U16;
    cmd->flaps_detent_deg = LSCB_U8_UNCHANGED;
    cmd->fuel_selector = LSCB_U8_UNCHANGED;
    cmd->magneto_switch = LSCB_U8_UNCHANGED;
    cmd->primer_stroke_count = LSCB_U8_UNCHANGED;
    cmd->chaos_id = LSCB_CHAOS_NONE;
    cmd->fcc_fault_lane = LSCB_U8_UNCHANGED;
    cmd->fcc_fault_mode = (uint8_t)FCC_FAULT_NONE;
}

void lscb_command_pack(const LscbCommand_t *c, uint8_t out[64]) {
    if (c == NULL || out == NULL) {
        return;
    }
    memcpy(out + 0x00, c->magic, 4u);
    out[0x04] = c->cmd_opcode;
    out[0x05] = c->control_mode;
    out[0x06] = c->paused;
    out[0x07] = c->esp_enabled;

    lsrb_write_f32_le(out + 0x08, c->time_warp);
    lsrb_write_u16_le(out + 0x0C, c->step_count);
    lsrb_write_u16_le(out + 0x0E, c->scenario_index);

    lsrb_write_i16_le(out + 0x10, c->aileron_e4);
    lsrb_write_i16_le(out + 0x12, c->elevator_e4);
    lsrb_write_i16_le(out + 0x14, c->rudder_e4);
    lsrb_write_i16_le(out + 0x16, c->elevator_trim_e4);
    lsrb_write_u16_le(out + 0x18, c->left_brake_e4);
    lsrb_write_u16_le(out + 0x1A, c->right_brake_e4);
    lsrb_write_u16_le(out + 0x1C, c->throttle_e4);
    lsrb_write_u16_le(out + 0x1E, c->mixture_e4);

    lsrb_write_u16_le(out + 0x20, c->kollsman_e2);
    lsrb_write_u16_le(out + 0x22, c->com_khz_off);
    lsrb_write_u16_le(out + 0x24, c->nav_khz_off);
    lsrb_write_u16_le(out + 0x26, c->obs_e1);
    lsrb_write_u32_le(out + 0x28, c->switch_mask);
    lsrb_write_u32_le(out + 0x2C, c->switch_values);

    out[0x30] = c->flaps_detent_deg;
    out[0x31] = c->fuel_selector;
    out[0x32] = c->magneto_switch;
    out[0x33] = c->primer_stroke_count;
    out[0x34] = c->takeover_flag;
    out[0x35] = c->chaos_id;
    out[0x36] = c->fcc_fault_lane;
    out[0x37] = c->fcc_fault_mode;
    lsrb_write_f32_le(out + 0x38, c->fcc_fault_param);
    lsrb_write_u32_le(out + 0x3C, c->client_seq);
}

int lscb_command_unpack(const uint8_t in[64], LscbCommand_t *c) {
    if (in == NULL || c == NULL) {
        return -1;
    }
    if (in[0] != (uint8_t)LSCB_MAGIC_0 || in[1] != (uint8_t)LSCB_MAGIC_1 ||
        in[2] != (uint8_t)LSCB_MAGIC_2 || in[3] != (uint8_t)LSCB_MAGIC_3) {
        return -1;
    }
    memcpy(c->magic, in + 0x00, 4u);
    c->cmd_opcode = in[0x04];
    c->control_mode = in[0x05];
    c->paused = in[0x06];
    c->esp_enabled = in[0x07];

    c->time_warp = lsrb_read_f32_le(in + 0x08);
    c->step_count = lsrb_read_u16_le(in + 0x0C);
    c->scenario_index = lsrb_read_u16_le(in + 0x0E);

    c->aileron_e4 = lsrb_read_i16_le(in + 0x10);
    c->elevator_e4 = lsrb_read_i16_le(in + 0x12);
    c->rudder_e4 = lsrb_read_i16_le(in + 0x14);
    c->elevator_trim_e4 = lsrb_read_i16_le(in + 0x16);
    c->left_brake_e4 = lsrb_read_u16_le(in + 0x18);
    c->right_brake_e4 = lsrb_read_u16_le(in + 0x1A);
    c->throttle_e4 = lsrb_read_u16_le(in + 0x1C);
    c->mixture_e4 = lsrb_read_u16_le(in + 0x1E);

    c->kollsman_e2 = lsrb_read_u16_le(in + 0x20);
    c->com_khz_off = lsrb_read_u16_le(in + 0x22);
    c->nav_khz_off = lsrb_read_u16_le(in + 0x24);
    c->obs_e1 = lsrb_read_u16_le(in + 0x26);
    c->switch_mask = lsrb_read_u32_le(in + 0x28);
    c->switch_values = lsrb_read_u32_le(in + 0x2C);

    c->flaps_detent_deg = in[0x30];
    c->fuel_selector = in[0x31];
    c->magneto_switch = in[0x32];
    c->primer_stroke_count = in[0x33];
    c->takeover_flag = in[0x34];
    c->chaos_id = in[0x35];
    c->fcc_fault_lane = in[0x36];
    c->fcc_fault_mode = in[0x37];
    c->fcc_fault_param = lsrb_read_f32_le(in + 0x38);
    c->client_seq = lsrb_read_u32_le(in + 0x3C);
    return 0;
}

void lsrb_header_init(LsrbHeader_t *hdr) {
    if (hdr == NULL) {
        return;
    }
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic[0] = LSRB_MAGIC_0;
    hdr->magic[1] = LSRB_MAGIC_1;
    hdr->magic[2] = LSRB_MAGIC_2;
    hdr->magic[3] = LSRB_MAGIC_3;
    hdr->version = LSRB_PROTOCOL_VERSION;
}

void lsrb_header_pack(const LsrbHeader_t *h, uint8_t out[48]) {
    if (h == NULL || out == NULL) {
        return;
    }
    memcpy(out + 0x00, h->magic, 4u);
    lsrb_write_u16_le(out + 0x04, h->version);
    lsrb_write_u16_le(out + 0x06, h->flags);
    lsrb_write_f64_le(out + 0x08, h->duration_s);
    lsrb_write_f32_le(out + 0x10, h->sample_hz);
    lsrb_write_u32_le(out + 0x14, h->frame_count);
    lsrb_write_u32_le(out + 0x18, h->seed);
    lsrb_write_f32_le(out + 0x1C, h->checkride_score);
    out[0x20] = h->checkride_passed;
    out[0x21] = h->_pad[0];
    out[0x22] = h->_pad[1];
    out[0x23] = h->_pad[2];
    lsrb_write_u16_le(out + 0x24, h->meta_bytes);
    lsrb_write_u16_le(out + 0x26, h->highlights_count);
    lsrb_write_u32_le(out + 0x28, h->world_bytes);
    lsrb_write_u32_le(out + 0x2C, h->frames_bytes);
}

int lsrb_header_unpack(const uint8_t in[48], LsrbHeader_t *h) {
    if (in == NULL || h == NULL) {
        return -1;
    }
    if (in[0] != (uint8_t)LSRB_MAGIC_0 || in[1] != (uint8_t)LSRB_MAGIC_1 ||
        in[2] != (uint8_t)LSRB_MAGIC_2 || in[3] != (uint8_t)LSRB_MAGIC_3) {
        return -1;
    }
    memcpy(h->magic, in + 0x00, 4u);
    h->version = lsrb_read_u16_le(in + 0x04);
    h->flags = lsrb_read_u16_le(in + 0x06);
    h->duration_s = lsrb_read_f64_le(in + 0x08);
    h->sample_hz = lsrb_read_f32_le(in + 0x10);
    h->frame_count = lsrb_read_u32_le(in + 0x14);
    h->seed = lsrb_read_u32_le(in + 0x18);
    h->checkride_score = lsrb_read_f32_le(in + 0x1C);
    h->checkride_passed = in[0x20];
    h->_pad[0] = in[0x21];
    h->_pad[1] = in[0x22];
    h->_pad[2] = in[0x23];
    h->meta_bytes = lsrb_read_u16_le(in + 0x24);
    h->highlights_count = lsrb_read_u16_le(in + 0x26);
    h->world_bytes = lsrb_read_u32_le(in + 0x28);
    h->frames_bytes = lsrb_read_u32_le(in + 0x2C);
    return 0;
}

void lswb_header_init(LswbHeader_t *hdr) {
    if (hdr == NULL) {
        return;
    }
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic[0] = LSWB_MAGIC_0;
    hdr->magic[1] = LSWB_MAGIC_1;
    hdr->magic[2] = LSWB_MAGIC_2;
    hdr->magic[3] = LSWB_MAGIC_3;
    hdr->version = LSRB_PROTOCOL_VERSION;
}

void lswb_header_pack(const LswbHeader_t *h, uint8_t out[32]) {
    if (h == NULL || out == NULL) {
        return;
    }
    memcpy(out + 0x00, h->magic, 4u);
    lsrb_write_u16_le(out + 0x04, h->version);
    lsrb_write_u16_le(out + 0x06, h->world_seq);
    lsrb_write_f64_le(out + 0x08, h->origin_lat_deg);
    lsrb_write_f64_le(out + 0x10, h->origin_lon_deg);
    lsrb_write_f32_le(out + 0x18, h->origin_elev_ft);
    memcpy(out + 0x1C, h->origin_icao, 4u);
}

int lswb_header_unpack(const uint8_t in[32], LswbHeader_t *h) {
    if (in == NULL || h == NULL) {
        return -1;
    }
    if (in[0] != (uint8_t)LSWB_MAGIC_0 || in[1] != (uint8_t)LSWB_MAGIC_1 ||
        in[2] != (uint8_t)LSWB_MAGIC_2 || in[3] != (uint8_t)LSWB_MAGIC_3) {
        return -1;
    }
    memcpy(h->magic, in + 0x00, 4u);
    h->version = lsrb_read_u16_le(in + 0x04);
    h->world_seq = lsrb_read_u16_le(in + 0x06);
    h->origin_lat_deg = lsrb_read_f64_le(in + 0x08);
    h->origin_lon_deg = lsrb_read_f64_le(in + 0x10);
    h->origin_elev_ft = lsrb_read_f32_le(in + 0x18);
    memcpy(h->origin_icao, in + 0x1C, 4u);
    return 0;
}

void lsmn_header_init(LsmnHeader_t *hdr) {
    if (hdr == NULL) {
        return;
    }
    memset(hdr, 0, sizeof(*hdr));
    hdr->magic[0] = LSMN_MAGIC_0;
    hdr->magic[1] = LSMN_MAGIC_1;
    hdr->magic[2] = LSMN_MAGIC_2;
    hdr->magic[3] = LSMN_MAGIC_3;
    hdr->version = LSRB_PROTOCOL_VERSION;
}

void lsmn_header_pack(const LsmnHeader_t *h, uint8_t out[16]) {
    if (h == NULL || out == NULL) {
        return;
    }
    memcpy(out + 0x00, h->magic, 4u);
    lsrb_write_u16_le(out + 0x04, h->version);
    lsrb_write_u16_le(out + 0x06, h->count);
    lsrb_write_u64_le(out + 0x08, h->generated_epoch_s);
}

int lsmn_header_unpack(const uint8_t in[16], LsmnHeader_t *h) {
    if (in == NULL || h == NULL) {
        return -1;
    }
    if (in[0] != (uint8_t)LSMN_MAGIC_0 || in[1] != (uint8_t)LSMN_MAGIC_1 ||
        in[2] != (uint8_t)LSMN_MAGIC_2 || in[3] != (uint8_t)LSMN_MAGIC_3) {
        return -1;
    }
    memcpy(h->magic, in + 0x00, 4u);
    h->version = lsrb_read_u16_le(in + 0x04);
    h->count = lsrb_read_u16_le(in + 0x06);
    h->generated_epoch_s = lsrb_read_u64_le(in + 0x08);
    return 0;
}

void lsfb_tlv_header_pack(const LsfbTlvHeader_t *h, uint8_t out[8]) {
    if (h == NULL || out == NULL) {
        return;
    }
    lsrb_write_u16_le(out + 0x00, h->tag);
    lsrb_write_u16_le(out + 0x02, h->count);
    lsrb_write_u32_le(out + 0x04, h->byte_len);
}

void lsfb_tlv_header_unpack(const uint8_t in[8], LsfbTlvHeader_t *h) {
    if (in == NULL || h == NULL) {
        return;
    }
    h->tag = lsrb_read_u16_le(in + 0x00);
    h->count = lsrb_read_u16_le(in + 0x02);
    h->byte_len = lsrb_read_u32_le(in + 0x04);
}
