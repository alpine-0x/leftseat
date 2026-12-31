#ifndef LEFTSEAT_BUS_ARINC429_H
#define LEFTSEAT_BUS_ARINC429_H

#include <assert.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_ADAHRS_CHANNELS 3

/* ARINC-429 Sign/Status Matrix (SSM) */
typedef enum {
    ARINC_SSM_NO  = 0, /* Normal Operation */
    ARINC_SSM_NCD = 1, /* No Computed Data */
    ARINC_SSM_FT  = 2, /* Functional Test / Fault */
    ARINC_SSM_FW  = 3  /* Failure Warning */
} Arinc429Ssm_t;

/* 8-byte ARINC-429 signal word */
typedef struct {
    float    value;     /* 4 B */
    uint8_t  ssm;       /* 1 B: Arinc429Ssm_t */
    uint8_t  label;     /* 1 B: ARINC-429 octal label id */
    uint16_t age_ticks; /* 2 B: 60 Hz staleness counter */
} Arinc429Signal_t;

static_assert(sizeof(Arinc429Signal_t) == 8, "Arinc429Signal_t must be 8 bytes");

/* Single ADAHRS channel (14 primary air-data / AHRS signals) */
typedef struct {
    Arinc429Signal_t ias_kt;
    Arinc429Signal_t tas_kt;
    Arinc429Signal_t alt_msl_ft;
    Arinc429Signal_t vsi_fpm;
    Arinc429Signal_t pitch_deg;
    Arinc429Signal_t roll_deg;
    Arinc429Signal_t heading_true_deg;
    Arinc429Signal_t pitch_rate_dps;
    Arinc429Signal_t roll_rate_dps;
    Arinc429Signal_t yaw_rate_dps;
    Arinc429Signal_t normal_g;
    Arinc429Signal_t slip_ball_norm;
    Arinc429Signal_t alpha_deg;
    Arinc429Signal_t oat_c;
    uint8_t          channel_healthy;
    uint8_t          _pad[3];
} AdahrsChannel_t;

/* TriplexAdahrsBus_t.discrete_flags bit definitions (14 flags) */
#define ADAHRS_DISC_WOW              (1u << 0)
#define ADAHRS_DISC_STALL_HORN       (1u << 1)
#define ADAHRS_DISC_STARTER_CRANK    (1u << 2)
#define ADAHRS_DISC_AVIONICS_PWR     (1u << 3)
#define ADAHRS_DISC_GPS_VALID        (1u << 4)
#define ADAHRS_DISC_WAAS_LPV         (1u << 5)
#define ADAHRS_DISC_ILS_VALID        (1u << 6)
#define ADAHRS_DISC_ILS_GS_VALID     (1u << 7)
#define ADAHRS_DISC_VOR_VALID        (1u << 8)
#define ADAHRS_DISC_RADALT_VALID     (1u << 9)
#define ADAHRS_DISC_VAC_OK           (1u << 10)
#define ADAHRS_DISC_FLAPS_INOP       (1u << 11)
#define ADAHRS_DISC_PROP_WINDMILLING (1u << 12)
#define ADAHRS_DISC_ICE_SUSPECTED    (1u << 13)

/* Triplex ADAHRS + Avionics sensor bus crossing Sim -> FCC / Pilot */
typedef struct {
    AdahrsChannel_t  ch[MAX_ADAHRS_CHANNELS];
    Arinc429Signal_t gps_lat_deg;
    Arinc429Signal_t gps_lon_deg;
    Arinc429Signal_t gps_alt_msl_ft;
    Arinc429Signal_t gps_gs_kt;
    Arinc429Signal_t gps_track_deg;
    Arinc429Signal_t radar_alt_agl_ft;
    Arinc429Signal_t ils_loc_dots;
    Arinc429Signal_t ils_gs_dots;
    Arinc429Signal_t vor_cdi_dots;
    Arinc429Signal_t dme_nm;
    Arinc429Signal_t bus_voltage_v;
    Arinc429Signal_t flaps_pos_deg;
    Arinc429Signal_t rpm;
    uint32_t         discrete_flags;
    float            weight_scale_factor;
} TriplexAdahrsBus_t;

void triplex_adahrs_bus_init(TriplexAdahrsBus_t *bus);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_BUS_ARINC429_H */
