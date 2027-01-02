#ifndef LEFTSEAT_FCC_GFC_MODES_H
#define LEFTSEAT_FCC_GFC_MODES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAX_FCC_LANES 3

/* Garmin GFC-500 Lateral Modes */
typedef enum {
    GFC_LAT_NONE = 0,
    GFC_LAT_ROL  = 1,
    GFC_LAT_HDG  = 2,
    GFC_LAT_NAV  = 3,
    GFC_LAT_LOC  = 4,
    GFC_LAT_BC   = 5,
    GFC_LAT_TOGA = 6
} GfcLateralMode_t;

/* Garmin GFC-500 Vertical Modes */
typedef enum {
    GFC_VERT_NONE = 0,
    GFC_VERT_PIT  = 1,
    GFC_VERT_VS   = 2,
    GFC_VERT_ALT  = 3,
    GFC_VERT_ALTS = 4,
    GFC_VERT_GS   = 5,
    GFC_VERT_GP   = 6,
    GFC_VERT_IAS  = 7,
    GFC_VERT_TOGA = 8
} GfcVerticalMode_t;

/* Triplex FCC Redundancy State */
typedef enum {
    FCC_REDUNDANCY_TRIPLEX         = 0,
    FCC_REDUNDANCY_DEGRADED_DUPLEX = 1,
    FCC_REDUNDANCY_SIMPLEX_MON     = 2
} FccRedundancyMode_t;

/* Active / Controlling FCC Lane */
typedef enum {
    FCC_LANE_A           = 0,
    FCC_LANE_B           = 1,
    FCC_LANE_C           = 2,
    FCC_LANE_MON_SIMPLEX = 3
} FccActiveLane_t;

/* Per-lane or voted surface command output */
typedef struct {
    float   aileron;                 /* [-1.0f, +1.0f] */
    float   elevator;                /* [-1.0f, +1.0f] */
    float   rudder;                  /* [-1.0f, +1.0f] */
    float   elevator_trim;           /* [-1.0f, +1.0f] */
    float   throttle;                /* [0.0f, 1.0f] */
    float   pitch_cmd_deg;
    float   roll_cmd_deg;
    float   vs_cmd_fpm;
    float   effective_target_ias_kt;
    uint8_t underspeed_active;
    uint8_t w_h_zero;                /* 1 when TECS speed/engine-out priority dominates (w_h==0, w_v>0) */
    uint8_t valid;
    uint8_t _pad;
} FccControlSurfaceTarget_t;

/* Guidance & switch contract from C++20 leftseat_pilot -> Pure C11 leftseat_fcc_dal_a */
typedef struct {
    uint8_t  lat_mode;               /* GfcLateralMode_t */
    uint8_t  vert_mode;              /* GfcVerticalMode_t */
    uint8_t  lat_armed;
    uint8_t  vert_armed;
    uint8_t  ap_engaged;
    uint8_t  esp_enabled;
    uint8_t  engine_out;
    uint8_t  speed_priority;
    uint8_t  partial_panel;
    uint8_t  direct_surface_override;
    uint8_t  control_mode_manual;
    uint8_t  has_target_alt;
    uint8_t  has_target_vs;
    uint8_t  use_track;
    uint8_t  has_rudder_override;
    uint8_t  has_track_line;
    uint8_t  icing_suspected;
    uint8_t  turbulence_mode;

    /* Lateral outer-loop targets */
    float    target_hdg_deg;
    float    target_bank_deg;
    float    track_line_cross_m;
    float    track_line_eta_deg;
    float    max_bank_deg;
    float    direct_rudder_override;

    /* Vertical outer-loop targets */
    float    target_ias_kt;
    float    target_alt_ft;
    float    target_vs_fpm;
    float    target_pitch_deg;
    float    min_vs_fpm;
    float    max_vs_fpm;
    float    min_pitch_deg;
    float    max_pitch_deg;
    float    min_throttle;
    float    max_throttle;

    /* Discrete switches & secondary cockpit controls */
    uint8_t  flaps_detent_deg;
    uint8_t  fuel_selector;
    uint8_t  magneto_switch;
    uint8_t  primer_stroke_count;
    uint8_t  carb_heat;
    uint8_t  pitot_heat;
    uint8_t  avionics_master;
    uint8_t  master_bat;
    uint8_t  master_alt;
    uint8_t  starter_crank;
    uint8_t  parking_brake;
    uint8_t  primer_locked;
    uint8_t  beacon_light;
    uint8_t  nav_lights;
    uint8_t  strobe_lights;
    uint8_t  taxi_light;
    uint8_t  landing_light;
    uint8_t  dg_sync_requested;
    uint16_t squawk_code;

    float    mixture;
    float    left_brake;
    float    right_brake;
    float    kollsman_inhg;
    float    com_freq_mhz;
    float    nav_freq_mhz;
    float    obs_deg;
    float    dg_sync_heading_deg;

    /* Direct manual / ground-ops surface overrides */
    float    direct_aileron;
    float    direct_elevator;
    float    direct_rudder;
    float    direct_elevator_trim;
    float    direct_throttle;
} FccGuidanceCmd_t;

void fcc_guidance_cmd_init(FccGuidanceCmd_t *cmd);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_GFC_MODES_H */
