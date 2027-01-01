#ifndef LEFTSEAT_FCC_ADAHRS_VOTER_H
#define LEFTSEAT_FCC_ADAHRS_VOTER_H

#include <stdint.h>

#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/fcc/fcc_spec_constants.h"

#ifdef __cplusplus
extern "C" {
#endif

#define ADAHRS_MISCOMPARE_TRIP_TICKS  FCC_ADAHRS_MISCOMPARE_TRIP_TICKS  /* 0.25 s at 60 Hz */
#define ADAHRS_MISCOMPARE_CLEAR_TICKS FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS /* H_clear = 0.5 * H_trip */

typedef struct {
    uint8_t channel_latched_failed[MAX_ADAHRS_CHANNELS];
    uint8_t miscompare_ticks[MAX_ADAHRS_CHANNELS];
    uint8_t clear_ticks[MAX_ADAHRS_CHANNELS];
    uint8_t initialized;
    uint8_t _pad[2];

    float   last_good_ias_kt;
    float   last_good_tas_kt;
    float   last_good_alt_msl_ft;
    float   last_good_vsi_fpm;
    float   last_good_pitch_deg;
    float   last_good_roll_deg;
    float   last_good_heading_deg;
    float   last_good_normal_g;
    float   last_good_alpha_deg;
    float   last_good_oat_c;
} AdahrsVoterState_t;

typedef struct {
    float    ias_kt;
    float    tas_kt;
    float    alt_msl_ft;
    float    vsi_fpm;
    float    pitch_deg;
    float    roll_deg;
    float    heading_true_deg;
    float    pitch_rate_dps;
    float    roll_rate_dps;
    float    yaw_rate_dps;
    float    normal_g;
    float    slip_ball_norm;
    float    alpha_deg;
    float    oat_c;

    float    gps_lat_deg;
    float    gps_lon_deg;
    float    gps_alt_msl_ft;
    float    gps_gs_kt;
    float    gps_track_deg;
    float    radar_alt_agl_ft;
    float    ils_loc_dots;
    float    ils_gs_dots;
    float    vor_cdi_dots;
    float    dme_nm;
    float    bus_voltage_v;
    float    flaps_pos_deg;
    float    rpm;
    float    weight_scale_factor;

    uint32_t discrete_flags;
    uint8_t  channel_healthy_mask; /* bits 0..2 */
    uint8_t  channel_ssm[MAX_ADAHRS_CHANNELS];
    uint8_t  healthy_count;
    uint8_t  partial_panel;
    uint8_t  pitot_blocked;
    uint8_t  static_port_blocked;
    uint8_t  voted_ssm;
    uint8_t  _pad[3];
} AdahrsVoterOutput_t;

void adahrs_voter_reset(AdahrsVoterState_t *voter);

void adahrs_voter_step(
    AdahrsVoterState_t *voter,
    const TriplexAdahrsBus_t *bus,
    const FccFaultInjectionBus_t *faults,
    AdahrsVoterOutput_t *out
);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_ADAHRS_VOTER_H */
