#ifndef LEFTSEAT_BUS_LSRB_PROTOCOL_H
#define LEFTSEAT_BUS_LSRB_PROTOCOL_H

#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LSRB_PROTOCOL_VERSION 5u
#define LSFB_HEADER_BYTES     544u
#define LSFB_CLOUD_ENTRY_BYTES 64u

/* Magic bytes */
#define LSFB_MAGIC_0 'L'
#define LSFB_MAGIC_1 'S'
#define LSFB_MAGIC_2 'F'
#define LSFB_MAGIC_3 'B'

#define LSCB_MAGIC_0 'L'
#define LSCB_MAGIC_1 'S'
#define LSCB_MAGIC_2 'C'
#define LSCB_MAGIC_3 'B'

#define LSRB_MAGIC_0 'L'
#define LSRB_MAGIC_1 'S'
#define LSRB_MAGIC_2 'R'
#define LSRB_MAGIC_3 'B'

#define LSWB_MAGIC_0 'L'
#define LSWB_MAGIC_1 'S'
#define LSWB_MAGIC_2 'W'
#define LSWB_MAGIC_3 'B'

#define LSMN_MAGIC_0 'L'
#define LSMN_MAGIC_1 'S'
#define LSMN_MAGIC_2 'M'
#define LSMN_MAGIC_3 'N'

/* LSFB frame header flags */
#define LSFB_FLAG_KEYFRAME_FULL_TLV (1u << 0)
#define LSFB_FLAG_REPLAY_MODE       (1u << 1)

/* LSFB TLV tags (1..7) */
typedef enum {
    LSFB_TAG_ADSB              = 1,
    LSFB_TAG_GLIDE_RING        = 2,
    LSFB_TAG_CLOUDS            = 3,
    LSFB_TAG_EVENTS            = 4,
    LSFB_TAG_RADIO             = 5,
    LSFB_TAG_PATHS_AND_STRINGS = 6,
    LSFB_TAG_CHECKRIDE_FULL    = 7
} LsfbTlvTag_t;

/* LSFB truth_flags bit positions (bit 2 reserved; LSRB v5 uses surface_contamination) */
#define LSFB_TRUTH_WOW                  (1u << 0)
#define LSFB_TRUTH_PAUSED               (1u << 1)
#define LSFB_TRUTH_PROP_WINDMILLING     (1u << 3)
#define LSFB_TRUTH_RWY_SURFACE_SHIFT    4u
#define LSFB_TRUTH_RWY_SURFACE_MASK     (0x7u << 4)
#define LSFB_TRUTH_CHECKRIDE_PASSED     (1u << 7)
#define LSFB_TRUTH_COLD_AND_DARK        (1u << 8)
#define LSFB_TRUTH_ENGINE_STARTED       (1u << 9)
#define LSFB_TRUTH_TOOK_OFF             (1u << 10)
#define LSFB_TRUTH_LANDED_ON_RWY        (1u << 11)
#define LSFB_TRUTH_EXITED_RWY           (1u << 12)
#define LSFB_TRUTH_RETURNED_PARKING     (1u << 13)
#define LSFB_TRUTH_SHUTDOWN_SECURED     (1u << 14)
#define LSFB_TRUTH_RUNUP_MAG_R          (1u << 15)
#define LSFB_TRUTH_RUNUP_MAG_L          (1u << 16)
#define LSFB_TRUTH_RUNUP_CARB_HEAT      (1u << 17)
#define LSFB_TRUTH_CARB_HEAT_APP        (1u << 18)
#define LSFB_TRUTH_HIGH_DA_LEANED       (1u << 19)
#define LSFB_TRUTH_FD_ACTIVE            (1u << 20)
#define LSFB_TRUTH_PHASE_SHIFT          21u
#define LSFB_TRUTH_PHASE_MASK           (0x3Fu << 21)

typedef enum {
    LSFB_SURF_ASPHALT  = 0,
    LSFB_SURF_CONCRETE = 1,
    LSFB_SURF_TURF     = 2,
    LSFB_SURF_GRAVEL   = 3,
    LSFB_SURF_DIRT     = 4,
    LSFB_SURF_HIGHWAY  = 5,
    LSFB_SURF_WATER    = 6
} LsfbRunwaySurface_t;

typedef enum {
    LSFB_PRECIP_NONE              = 0,
    LSFB_PRECIP_DRIZZLE           = 1,
    LSFB_PRECIP_RAIN              = 2,
    LSFB_PRECIP_HEAVY_RAIN        = 3,
    LSFB_PRECIP_SNOW              = 4,
    LSFB_PRECIP_SLEET             = 5,
    LSFB_PRECIP_FREEZING_RAIN     = 6,
    LSFB_PRECIP_THUNDERSTORM_HAIL = 7
} LsfbPrecipType_t;

typedef enum {
    LSFB_CONTAM_DRY            = 0, /* RCC 6 */
    LSFB_CONTAM_WET            = 1, /* RCC 5 */
    LSFB_CONTAM_STANDING_WATER = 2, /* RCC 2 - Hydroplaning hazard */
    LSFB_CONTAM_SLUSH          = 3, /* RCC 2 - High drag + low braking */
    LSFB_CONTAM_COMPACTED_SNOW = 4, /* RCC 3 */
    LSFB_CONTAM_DRY_SNOW       = 5, /* RCC 3 */
    LSFB_CONTAM_ICE            = 6, /* RCC 1 */
    LSFB_CONTAM_WET_ICE_NIL    = 7  /* RCC 0 - Nil braking */
} LsfbSurfaceContam_t;

/* LSFB inst_flags bit positions */
#define LSFB_INST_AVIONICS_PWR     (1u << 0)
#define LSFB_INST_TC_PWR           (1u << 1)
#define LSFB_INST_LOW_VOLTS        (1u << 2)
#define LSFB_INST_ENGINE_FIRING    (1u << 3)
#define LSFB_INST_GPS_VALID        (1u << 4)
#define LSFB_INST_WAAS_LPV         (1u << 5)
#define LSFB_INST_RWY_IN_SIGHT     (1u << 6)
#define LSFB_INST_RADALT_VALID     (1u << 7)
#define LSFB_INST_ILS_VALID        (1u << 8)
#define LSFB_INST_ILS_GS_VALID     (1u << 9)
#define LSFB_INST_VOR_VALID        (1u << 10)
#define LSFB_INST_STALL_HORN       (1u << 11)
#define LSFB_INST_WOW              (1u << 12)
#define LSFB_INST_VOR_TF_SHIFT     13u
#define LSFB_INST_VOR_TF_MASK      (0x3u << 13)

/* LSFB switch_bits bit positions */
#define LSFB_SW_PARKING_BRAKE      (1u << 0)
#define LSFB_SW_CARB_HEAT          (1u << 1)
#define LSFB_SW_PRIMER_LOCKED      (1u << 2)
#define LSFB_SW_MASTER_BAT         (1u << 3)
#define LSFB_SW_MASTER_ALT         (1u << 4)
#define LSFB_SW_AVIONICS_MASTER    (1u << 5)
#define LSFB_SW_PITOT_HEAT         (1u << 6)
#define LSFB_SW_BEACON_LIGHT       (1u << 7)
#define LSFB_SW_NAV_LIGHTS         (1u << 8)
#define LSFB_SW_STROBE_LIGHTS      (1u << 9)
#define LSFB_SW_TAXI_LIGHT         (1u << 10)
#define LSFB_SW_LANDING_LIGHT      (1u << 11)
#define LSFB_SW_ESP_ENABLED        (1u << 12)
#define LSFB_SW_CRANK_LOCKOUT      (1u << 13)
#define LSFB_SW_FUEL_SEL_SHIFT     14u
#define LSFB_SW_FUEL_SEL_MASK      (0x3u << 14)
#define LSFB_SW_MAGNETO_SHIFT      16u
#define LSFB_SW_MAGNETO_MASK       (0x7u << 16)

/* LSFB pilot_flags_lo bit positions */
#define LSFB_PILOT_LO_CONTROL_MANUAL     (1u << 0)
#define LSFB_PILOT_LO_UA_RECOVERY        (1u << 1)
#define LSFB_PILOT_LO_PITOT_DET          (1u << 2)
#define LSFB_PILOT_LO_VAC_DET            (1u << 3)
#define LSFB_PILOT_LO_PARTIAL_PANEL      (1u << 4)
#define LSFB_PILOT_LO_ALT_FAIL_DET       (1u << 5)
#define LSFB_PILOT_LO_ELEC_LOAD_SHED     (1u << 6)
#define LSFB_PILOT_LO_CARB_ICE_DET       (1u << 7)
#define LSFB_PILOT_LO_ENG_FAIL_DET       (1u << 8)
#define LSFB_PILOT_LO_ENG_RESTART_ATT    (1u << 9)
#define LSFB_PILOT_LO_ENG_RESTARTED      (1u << 10)
#define LSFB_PILOT_LO_EFATO_TRIG         (1u << 11)
#define LSFB_PILOT_LO_EFATO_TURN_REJ     (1u << 12)
#define LSFB_PILOT_LO_WX_DIV_ACTIVE      (1u << 13)
#define LSFB_PILOT_LO_ILS_APP_ACTIVE     (1u << 14)
#define LSFB_PILOT_LO_ILS_LOC_CAP        (1u << 15)
#define LSFB_PILOT_LO_ILS_GS_CAP         (1u << 16)
#define LSFB_PILOT_LO_CRUISE_MIX_LEANED  (1u << 17)
#define LSFB_PILOT_LO_STATIC_DET         (1u << 18)
#define LSFB_PILOT_LO_LOW_OIL_DET        (1u << 19)
#define LSFB_PILOT_LO_FLAPS_INOP_DET     (1u << 20)
#define LSFB_PILOT_LO_WATER_DITCH        (1u << 21)
#define LSFB_PILOT_LO_ELEC_BLACKOUT      (1u << 22)
#define LSFB_PILOT_LO_HOLDING_ACTIVE     (1u << 23)
#define LSFB_PILOT_LO_BRAVO_CLEARED      (1u << 24)
#define LSFB_PILOT_LO_AIRSPACE_REROUTE   (1u << 25)
#define LSFB_PILOT_LO_LPV_DOWNGRADED     (1u << 26)
#define LSFB_PILOT_LO_MISSED_HOLD        (1u << 27)
#define LSFB_PILOT_LO_AIRFRAME_ICE_DET   (1u << 28)
#define LSFB_PILOT_LO_ICING_ESCAPE       (1u << 29)
#define LSFB_PILOT_LO_MTN_WAVE_ESCAPE    (1u << 30)
#define LSFB_PILOT_LO_FUEL_BALANCE       (1u << 31)

/* LSFB pilot_flags_hi bit positions */
#define LSFB_PILOT_HI_WB_ENVELOPE        (1u << 0)
#define LSFB_PILOT_HI_RADAR_VECTORS      (1u << 1)
#define LSFB_PILOT_HI_TRAFFIC_AVOID      (1u << 2)
#define LSFB_PILOT_HI_GROUND_YIELD       (1u << 3)
#define LSFB_PILOT_HI_VOTER_PITOT_BLK    (1u << 4)
#define LSFB_PILOT_HI_VOTER_PITOT_REC    (1u << 5)
#define LSFB_PILOT_HI_VOTER_VAC_FAIL     (1u << 6)
#define LSFB_PILOT_HI_VOTER_STATIC_BLK   (1u << 7)
#define LSFB_PILOT_HI_FIELD_OPS_SHIFT    8u
#define LSFB_PILOT_HI_FIELD_OPS_MASK     (0x3u << 8)
#define LSFB_PILOT_HI_NAV_POS_SHIFT      10u
#define LSFB_PILOT_HI_NAV_POS_MASK       (0x3u << 10)
#define LSFB_PILOT_HI_NAV_CDI_SHIFT      12u
#define LSFB_PILOT_HI_NAV_CDI_MASK       (0x7u << 12)
#define LSFB_PILOT_HI_TRAFFIC_ALERT_SHIFT 15u
#define LSFB_PILOT_HI_TRAFFIC_ALERT_MASK  (0x3u << 15)
#define LSFB_PILOT_HI_ESP_INTERVENING    (1u << 17)
#define LSFB_PILOT_HI_STORM_AVOID        (1u << 18)
#define LSFB_PILOT_HI_TURB_VA_MODE       (1u << 19)
#define LSFB_PILOT_HI_COLD_ALT_CORR      (1u << 20)
#define LSFB_PILOT_HI_THERMAL_CLIMB      (1u << 21)
#define LSFB_PILOT_HI_ANTISKID_ACTIVE    (1u << 22)
#define LSFB_PILOT_HI_COLD_WARMUP_HOLD   (1u << 23)

/* LSCB command opcodes */
typedef enum {
    LSCB_OP_MANUAL_INPUT     = 1,
    LSCB_OP_LOAD_SCENARIO    = 2,
    LSCB_OP_SET_MODE         = 3,
    LSCB_OP_SET_TIME         = 4,
    LSCB_OP_INJECT_CHAOS     = 5,
    LSCB_OP_STEP_N           = 6,
    LSCB_OP_SET_ESP          = 7,
    LSCB_OP_INJECT_FCC_FAULT = 8
} LscbOpcode_t;

/* LSCB switch_mask / switch_values bit positions */
typedef enum {
    LSCB_SW_PARK_BRK      = 0,
    LSCB_SW_MASTER_BAT    = 1,
    LSCB_SW_MASTER_ALT    = 2,
    LSCB_SW_AVIONICS      = 3,
    LSCB_SW_PITOT_HEAT    = 4,
    LSCB_SW_CARB_HEAT     = 5,
    LSCB_SW_BEACON        = 6,
    LSCB_SW_NAV           = 7,
    LSCB_SW_STROBE        = 8,
    LSCB_SW_TAXI          = 9,
    LSCB_SW_LANDING       = 10,
    LSCB_SW_PRIMER_LOCKED = 11
} LscbSwitchBit_t;

#ifdef __cplusplus
#define LSCB_ANALOG_UNCHANGED_I16 (static_cast<int16_t>(-32768))
#define LSCB_ANALOG_UNCHANGED_U16 (static_cast<uint16_t>(0xFFFFu))
#define LSCB_U8_UNCHANGED         (static_cast<uint8_t>(0xFFu))
#define LSCB_SCENARIO_UNCHANGED   (static_cast<uint16_t>(0xFFFFu))
#define LSCB_CHAOS_NONE           (static_cast<uint8_t>(254u))
#define LSCB_CHAOS_CLEAR_FAULTS   (static_cast<uint8_t>(255u))
#else
#define LSCB_ANALOG_UNCHANGED_I16 ((int16_t)-32768)
#define LSCB_ANALOG_UNCHANGED_U16 ((uint16_t)0xFFFFu)
#define LSCB_U8_UNCHANGED         ((uint8_t)0xFFu)
#define LSCB_SCENARIO_UNCHANGED   ((uint16_t)0xFFFFu)
#define LSCB_CHAOS_NONE           ((uint8_t)254u)
#define LSCB_CHAOS_CLEAR_FAULTS   ((uint8_t)255u)
#endif

/* 544-byte exact fixed-stride LSFB v5 telemetry frame header */
typedef struct {
    /* 0x000..0x007 (8 B) */
    char     magic[4];
    uint16_t version;
    uint16_t flags;

    /* 0x008..0x01F (24 B) */
    double   sim_time_s;
    double   lat_deg;
    double   lon_deg;

    /* 0x020..0x05F (64 B = 16 f32: truth kinematics & engine) */
    float    alt_msl_ft;
    float    alt_agl_ft;
    float    heading_true_deg;
    float    pitch_deg;
    float    roll_deg;
    float    tas_kt;
    float    ias_kt;
    float    groundspeed_kt;
    float    vertical_speed_fpm;
    float    load_factor_g;
    float    alpha_deg;
    float    rpm;
    float    oil_pressure_psi;
    float    oil_temp_f;
    float    cht_f;
    float    egt_f;

    /* 0x060..0x08F (48 B = 12 f32: truth systems & environment) */
    float    bus_voltage_v;
    float    ammeter_a;
    float    fuel_left_gal;
    float    fuel_right_gal;
    float    wind_from_deg;
    float    wind_speed_kt;
    float    visibility_sm;
    float    ceiling_agl_ft;
    float    gross_weight_lbs;
    float    cg_x_in;
    float    airframe_ice_fraction;
    float    orographic_vertical_fpm;

    /* 0x090..0x09F (16 B = 4 f32) */
    float    time_warp;
    float    checkride_score;
    float    fd_pitch_deg;
    float    fd_roll_deg;

    /* 0x0A0..0x0A7 (8 B) */
    uint32_t truth_flags;
    uint32_t active_faults_mask;

    /* 0x0A8..0x11F (120 B = 30 f32: Instruments) */
    float    inst_ias_kt;
    float    inst_altimeter_ft;
    float    inst_vsi_fpm;
    float    inst_attitude_pitch_deg;
    float    inst_attitude_roll_deg;
    float    inst_dg_heading_deg;
    float    inst_vacuum_inhg;
    float    inst_turn_rate_dps;
    float    inst_slip_ball_norm;
    float    inst_mag_compass_deg;
    float    inst_tach_rpm;
    float    inst_oil_pressure_psi;
    float    inst_oil_temp_f;
    float    inst_cht_f;
    float    inst_egt_f;
    float    inst_fuel_left_gal;
    float    inst_fuel_right_gal;
    float    inst_fuel_flow_gph;
    float    inst_engine_roughness_g;
    float    inst_bus_voltage_v;
    float    inst_ammeter_a;
    float    inst_flaps_position_deg;
    float    inst_oat_c;
    float    inst_gps_groundspeed_kt;
    float    inst_gps_track_deg;
    float    inst_radar_alt_agl_ft;
    float    inst_ils_loc_dots;
    float    inst_ils_gs_dots;
    float    inst_vor_cdi_dots;
    float    inst_dme_nm;

    /* 0x120..0x12F (16 B) */
    uint32_t inst_flags;
    float    vor_radial_deg;
    char     ils_ident[4];
    char     vor_ident[4];

    /* 0x130..0x15F (48 B = 12 f32: Actuators) */
    float    act_aileron;
    float    act_elevator;
    float    act_rudder;
    float    act_elevator_trim;
    float    act_left_brake;
    float    act_right_brake;
    float    act_throttle;
    float    act_mixture;
    float    act_kollsman_inhg;
    float    act_com_freq_mhz;
    float    act_nav_freq_mhz;
    float    act_obs_deg;

    /* 0x160..0x167 (8 B) */
    uint16_t squawk_code;
    uint8_t  flaps_detent_deg;
    uint8_t  primer_stroke_count;
    uint32_t switch_bits;

    /* 0x168..0x1A7 (64 B = 16 f32: Voter / Pilot) */
    float    raw_pitot_ias_kt;
    float    aero_ias_kt;
    float    gps_wind_ias_kt;
    float    est_ias_kt;
    float    est_pitch_deg;
    float    est_roll_deg;
    float    est_heading_true_deg;
    float    est_alt_msl_ft;
    float    est_vsi_fpm;
    float    carb_ice_fraction;
    float    nav_cdi_dots;
    float    nav_gp_dots;
    float    traffic_cpa_nm;
    float    traffic_cpa_time_s;
    float    vector_heading_mag_deg;
    float    vector_alt_msl_ft;

    /* 0x1A8..0x1AF (8 B) */
    uint32_t pilot_flags_lo;
    uint32_t pilot_flags_hi;

    /* 0x1B0..0x1B7 (8 B) */
    uint8_t  fcc_redundancy_mode;
    uint8_t  active_lane;
    uint8_t  lane_health_mask;
    uint8_t  adahrs_health_mask;
    uint8_t  gfc_lat_mode;
    uint8_t  gfc_vert_mode;
    uint8_t  gfc_lat_armed;
    uint8_t  gfc_vert_armed;

    /* 0x1B8..0x1BF (8 B) */
    uint16_t scenario_index;
    uint16_t world_seq;
    uint16_t bt_seq;
    uint16_t taxi_seq;

    /* 0x1C0..0x1D7 (24 B) */
    char     dep_icao[4];
    char     dst_icao[4];
    char     div_icao[4];
    char     dst_rwy[4];
    char     div_rwy[4];
    uint8_t  tracon_sector_enum;
    uint8_t  adahrs_ssm_packed;
    uint16_t tail_bytes;

    /* 0x1D8..0x1F7 (32 B = 8 f32: Examiner metrics) */
    float    max_ias_kt;
    float    max_load_factor_g;
    float    min_load_factor_g;
    float    taxi_centerline_rms_m;
    float    taxi_max_straight_kt;
    float    taxi_max_turn_kt;
    float    min_airborne_traffic_sep_nm;
    float    min_ground_traffic_sep_m;

    /* 0x1F8..0x1FF (8 B) */
    uint16_t adsb_count;
    uint8_t  glide_pts;
    uint8_t  cloud_cnt;
    uint8_t  event_cnt;
    uint8_t  radio_cnt;
    uint8_t  touchdown_cnt;
    uint8_t  violation_cnt;

    /* 0x200..0x21F (32 B: LSRB v5 Weather, Surface & Thermal Telemetry) */
    float    precip_rate_norm;         /* [0.0, 1.0] */
    float    nexrad_dbz;               /* [0.0, 65.0] */
    float    turbulence_intensity;     /* [0.0, 1.0] */
    float    convective_vertical_fpm;  /* Storm/thermal vertical airmass fpm */
    float    lightning_intensity;      /* [0.0, 1.0] */
    float    gear_static_friction;     /* Effective tire mu (incl. hydroplaning/ice) */
    float    density_altitude_ft;      /* Live density altitude ft */
    uint8_t  precip_type;              /* LsfbPrecipType_t */
    uint8_t  surface_contamination;    /* LsfbSurfaceContam_t */
    uint8_t  runway_rcc;               /* FAA Runway Condition Code 0..6 */
    int8_t   isa_delta_t_c;            /* Clamped ISA temperature deviation C */
} LsfbHeader_t;

static_assert(sizeof(LsfbHeader_t) == 544, "LsfbHeader_t must be exactly 544 bytes");
static_assert(offsetof(LsfbHeader_t, sim_time_s) == 0x008, "LsfbHeader_t sim_time_s offset");
static_assert(offsetof(LsfbHeader_t, alt_msl_ft) == 0x020, "LsfbHeader_t alt_msl_ft offset");
static_assert(offsetof(LsfbHeader_t, bus_voltage_v) == 0x060, "LsfbHeader_t bus_voltage_v offset");
static_assert(offsetof(LsfbHeader_t, time_warp) == 0x090, "LsfbHeader_t time_warp offset");
static_assert(offsetof(LsfbHeader_t, truth_flags) == 0x0A0, "LsfbHeader_t truth_flags offset");
static_assert(offsetof(LsfbHeader_t, inst_ias_kt) == 0x0A8, "LsfbHeader_t inst_ias_kt offset");
static_assert(offsetof(LsfbHeader_t, inst_flags) == 0x120, "LsfbHeader_t inst_flags offset");
static_assert(offsetof(LsfbHeader_t, act_aileron) == 0x130, "LsfbHeader_t act_aileron offset");
static_assert(offsetof(LsfbHeader_t, squawk_code) == 0x160, "LsfbHeader_t squawk_code offset");
static_assert(offsetof(LsfbHeader_t, raw_pitot_ias_kt) == 0x168, "LsfbHeader_t raw_pitot_ias_kt offset");
static_assert(offsetof(LsfbHeader_t, pilot_flags_lo) == 0x1A8, "LsfbHeader_t pilot_flags_lo offset");
static_assert(offsetof(LsfbHeader_t, fcc_redundancy_mode) == 0x1B0, "LsfbHeader_t fcc_redundancy_mode offset");
static_assert(offsetof(LsfbHeader_t, scenario_index) == 0x1B8, "LsfbHeader_t scenario_index offset");
static_assert(offsetof(LsfbHeader_t, dep_icao) == 0x1C0, "LsfbHeader_t dep_icao offset");
static_assert(offsetof(LsfbHeader_t, max_ias_kt) == 0x1D8, "LsfbHeader_t max_ias_kt offset");
static_assert(offsetof(LsfbHeader_t, adsb_count) == 0x1F8, "LsfbHeader_t adsb_count offset");
static_assert(offsetof(LsfbHeader_t, precip_rate_norm) == 0x200, "LsfbHeader_t precip_rate_norm offset");
static_assert(offsetof(LsfbHeader_t, precip_type) == 0x21C, "LsfbHeader_t precip_type offset");

/* 64-byte exact LSCB client command frame */
typedef struct {
    /* 0x00..0x07 (8 B) */
    char     magic[4];
    uint8_t  cmd_opcode;
    uint8_t  control_mode;
    uint8_t  paused;
    uint8_t  esp_enabled;

    /* 0x08..0x0F (8 B) */
    float    time_warp;
    uint16_t step_count;
    uint16_t scenario_index;

    /* 0x10..0x1F (16 B) */
    int16_t  aileron_e4;
    int16_t  elevator_e4;
    int16_t  rudder_e4;
    int16_t  elevator_trim_e4;
    uint16_t left_brake_e4;
    uint16_t right_brake_e4;
    uint16_t throttle_e4;
    uint16_t mixture_e4;

    /* 0x20..0x2F (16 B) */
    uint16_t kollsman_e2;
    uint16_t com_khz_off;
    uint16_t nav_khz_off;
    uint16_t obs_e1;
    uint32_t switch_mask;
    uint32_t switch_values;

    /* 0x30..0x3F (16 B) */
    uint8_t  flaps_detent_deg;
    uint8_t  fuel_selector;
    uint8_t  magneto_switch;
    uint8_t  primer_stroke_count;
    uint8_t  takeover_flag;
    uint8_t  chaos_id;
    uint8_t  fcc_fault_lane;
    uint8_t  fcc_fault_mode;
    float    fcc_fault_param;
    uint32_t client_seq;
} LscbCommand_t;

static_assert(sizeof(LscbCommand_t) == 64, "LscbCommand_t must be exactly 64 bytes");
static_assert(offsetof(LscbCommand_t, time_warp) == 0x08, "LscbCommand_t time_warp offset");
static_assert(offsetof(LscbCommand_t, aileron_e4) == 0x10, "LscbCommand_t aileron_e4 offset");
static_assert(offsetof(LscbCommand_t, kollsman_e2) == 0x20, "LscbCommand_t kollsman_e2 offset");
static_assert(offsetof(LscbCommand_t, flaps_detent_deg) == 0x30, "LscbCommand_t flaps_detent_deg offset");
static_assert(offsetof(LscbCommand_t, fcc_fault_param) == 0x38, "LscbCommand_t fcc_fault_param offset");

/* TLV Record Header (8 B) */
typedef struct {
    uint16_t tag;
    uint16_t count;
    uint32_t byte_len;
} LsfbTlvHeader_t;

static_assert(sizeof(LsfbTlvHeader_t) == 8, "LsfbTlvHeader_t must be 8 bytes");

/* TLV Payload Entry: TAG_ADSB (48 B) */
typedef struct {
    double  lat_deg;
    double  lon_deg;
    float   alt_msl_ft;
    float   groundspeed_kt;
    float   track_deg;
    float   vertical_rate_fpm;
    char    icao_hex[6];
    uint8_t on_ground;
    uint8_t threat_level;
    char    callsign[8];
} LsfbAdsbEntry_t;

static_assert(sizeof(LsfbAdsbEntry_t) == 48, "LsfbAdsbEntry_t must be 48 bytes");

/* TLV Payload Entry: TAG_GLIDE_RING (8 B) */
typedef struct {
    float lat_deg;
    float lon_deg;
} LsfbGlidePoint_t;

static_assert(sizeof(LsfbGlidePoint_t) == 8, "LsfbGlidePoint_t must be 8 bytes");

/* TLV Payload Entry: TAG_CLOUDS (64 B) */
typedef struct {
    char     name[16];
    float    center_lat_deg;
    float    center_lon_deg;
    float    radius_nm;
    float    cloud_base_msl_ft;
    float    cloud_top_msl_ft;
    float    visibility_sm;
    float    precip_rate_norm;
    float    nexrad_dbz;
    float    drift_heading_deg;
    float    drift_speed_kt;
    float    lightning_intensity;
    uint8_t  precip_type;
    uint8_t  is_convective;
    uint8_t  hail_likely;
    uint8_t  _pad;
} LsfbCloudEntry_t;

static_assert(sizeof(LsfbCloudEntry_t) == 64, "LsfbCloudEntry_t must be 64 bytes");

/* TLV Payload Entry: TAG_CHECKRIDE_FULL Touchdown (32 B) */
typedef struct {
    double sim_time_s;
    float  along_m;
    float  cross_m;
    float  sink_rate_fpm;
    float  crab_deg;
    float  ias_kt;
    char   runway_end_id[4];
} LsfbTouchdownEntry_t;

static_assert(sizeof(LsfbTouchdownEntry_t) == 32, "LsfbTouchdownEntry_t must be 32 bytes");

/* LSWB Static World Payload Header (32 B) */
typedef struct {
    char     magic[4];
    uint16_t version;
    uint16_t world_seq;
    double   origin_lat_deg;
    double   origin_lon_deg;
    float    origin_elev_ft;
    char     origin_icao[4];
} LswbHeader_t;

static_assert(sizeof(LswbHeader_t) == 32, "LswbHeader_t must be 32 bytes");

/* LSWB Section Directory Entry (8 B, 9 entries follow LswbHeader_t) */
typedef struct {
    uint32_t offset;
    uint32_t count;
} LswbSectionDirEntry_t;

static_assert(sizeof(LswbSectionDirEntry_t) == 8, "LswbSectionDirEntry_t must be 8 bytes");

/* LSRB Binary Replay Archive Header (48 B) */
typedef struct {
    char     magic[4];
    uint16_t version;
    uint16_t flags;
    double   duration_s;
    float    sample_hz;
    uint32_t frame_count;
    uint32_t seed;
    float    checkride_score;
    uint8_t  checkride_passed;
    uint8_t  _pad[3];
    uint16_t meta_bytes;
    uint16_t highlights_count;
    uint32_t world_bytes;
    uint32_t frames_bytes;
} LsrbHeader_t;

static_assert(sizeof(LsrbHeader_t) == 48, "LsrbHeader_t must be 48 bytes");

/* LSRB Highlight Header (16 B) */
typedef struct {
    double   sim_time_s;
    uint8_t  kind;
    uint8_t  _pad0;
    uint16_t label_len;
    uint32_t _pad1;
} LsrbHighlightHeader_t;

static_assert(sizeof(LsrbHighlightHeader_t) == 16, "LsrbHighlightHeader_t must be 16 bytes");

/* LSMN Replay Manifest Header (16 B) */
typedef struct {
    char     magic[4];
    uint16_t version;
    uint16_t count;
    uint64_t generated_epoch_s;
} LsmnHeader_t;

static_assert(sizeof(LsmnHeader_t) == 16, "LsmnHeader_t must be 16 bytes");

/* Alignment-safe, endian-safe little-endian pack/unpack primitives */
#ifdef __cplusplus
static inline void lsrb_write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

static inline void lsrb_write_i16_le(uint8_t *dst, int16_t v) {
    uint16_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u16_le(dst, u);
}

static inline void lsrb_write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

static inline void lsrb_write_u64_le(uint8_t *dst, uint64_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
    dst[4] = static_cast<uint8_t>((v >> 32) & 0xFFu);
    dst[5] = static_cast<uint8_t>((v >> 40) & 0xFFu);
    dst[6] = static_cast<uint8_t>((v >> 48) & 0xFFu);
    dst[7] = static_cast<uint8_t>((v >> 56) & 0xFFu);
}

static inline void lsrb_write_f32_le(uint8_t *dst, float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u32_le(dst, u);
}

static inline void lsrb_write_f64_le(uint8_t *dst, double v) {
    uint64_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u64_le(dst, u);
}

static inline uint16_t lsrb_read_u16_le(const uint8_t *src) {
    return static_cast<uint16_t>(
        static_cast<uint16_t>(src[0]) |
        static_cast<uint16_t>(static_cast<uint16_t>(src[1]) << 8));
}

static inline int16_t lsrb_read_i16_le(const uint8_t *src) {
    uint16_t u = lsrb_read_u16_le(src);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline uint32_t lsrb_read_u32_le(const uint8_t *src) {
    return (static_cast<uint32_t>(src[0])) |
           (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) |
           (static_cast<uint32_t>(src[3]) << 24);
}

static inline uint64_t lsrb_read_u64_le(const uint8_t *src) {
    return (static_cast<uint64_t>(src[0])) |
           (static_cast<uint64_t>(src[1]) << 8) |
           (static_cast<uint64_t>(src[2]) << 16) |
           (static_cast<uint64_t>(src[3]) << 24) |
           (static_cast<uint64_t>(src[4]) << 32) |
           (static_cast<uint64_t>(src[5]) << 40) |
           (static_cast<uint64_t>(src[6]) << 48) |
           (static_cast<uint64_t>(src[7]) << 56);
}
#else
static inline void lsrb_write_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static inline void lsrb_write_i16_le(uint8_t *dst, int16_t v) {
    uint16_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u16_le(dst, u);
}

static inline void lsrb_write_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline void lsrb_write_u64_le(uint8_t *dst, uint64_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24) & 0xFFu);
    dst[4] = (uint8_t)((v >> 32) & 0xFFu);
    dst[5] = (uint8_t)((v >> 40) & 0xFFu);
    dst[6] = (uint8_t)((v >> 48) & 0xFFu);
    dst[7] = (uint8_t)((v >> 56) & 0xFFu);
}

static inline void lsrb_write_f32_le(uint8_t *dst, float v) {
    uint32_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u32_le(dst, u);
}

static inline void lsrb_write_f64_le(uint8_t *dst, double v) {
    uint64_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    lsrb_write_u64_le(dst, u);
}

static inline uint16_t lsrb_read_u16_le(const uint8_t *src) {
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8));
}

static inline int16_t lsrb_read_i16_le(const uint8_t *src) {
    uint16_t u = lsrb_read_u16_le(src);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline uint32_t lsrb_read_u32_le(const uint8_t *src) {
    return ((uint32_t)src[0]) |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static inline uint64_t lsrb_read_u64_le(const uint8_t *src) {
    return ((uint64_t)src[0]) |
           ((uint64_t)src[1] << 8) |
           ((uint64_t)src[2] << 16) |
           ((uint64_t)src[3] << 24) |
           ((uint64_t)src[4] << 32) |
           ((uint64_t)src[5] << 40) |
           ((uint64_t)src[6] << 48) |
           ((uint64_t)src[7] << 56);
}
#endif

static inline float lsrb_read_f32_le(const uint8_t *src) {
    uint32_t u = lsrb_read_u32_le(src);
    float v = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline double lsrb_read_f64_le(const uint8_t *src) {
    uint64_t u = lsrb_read_u64_le(src);
    double v = 0.0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

static inline void lsrb_write_i8(uint8_t *dst, int8_t v) {
    uint8_t u = 0u;
    memcpy(&u, &v, sizeof(u));
    dst[0] = u;
}

static inline int8_t lsrb_read_i8(const uint8_t *src) {
    int8_t v = 0;
    memcpy(&v, src, sizeof(v));
    return v;
}

/* Struct-level little-endian init/pack/unpack helpers (implemented in bus_helpers.c) */
void lsfb_header_init(LsfbHeader_t *hdr);
void lsfb_header_pack(const LsfbHeader_t *hdr, uint8_t out_544[544]);
int  lsfb_header_unpack(const uint8_t in_544[544], LsfbHeader_t *out_hdr);

void lscb_command_init(LscbCommand_t *cmd);
void lscb_command_pack(const LscbCommand_t *cmd, uint8_t out_64[64]);
int  lscb_command_unpack(const uint8_t in_64[64], LscbCommand_t *out_cmd);

void lsrb_header_init(LsrbHeader_t *hdr);
void lsrb_header_pack(const LsrbHeader_t *hdr, uint8_t out_48[48]);
int  lsrb_header_unpack(const uint8_t in_48[48], LsrbHeader_t *out_hdr);

void lswb_header_init(LswbHeader_t *hdr);
void lswb_header_pack(const LswbHeader_t *hdr, uint8_t out_32[32]);
int  lswb_header_unpack(const uint8_t in_32[32], LswbHeader_t *out_hdr);

void lsmn_header_init(LsmnHeader_t *hdr);
void lsmn_header_pack(const LsmnHeader_t *hdr, uint8_t out_16[16]);
int  lsmn_header_unpack(const uint8_t in_16[16], LsmnHeader_t *out_hdr);

void lsfb_tlv_header_pack(const LsfbTlvHeader_t *hdr, uint8_t out_8[8]);
void lsfb_tlv_header_unpack(const uint8_t in_8[8], LsfbTlvHeader_t *out_hdr);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_BUS_LSRB_PROTOCOL_H */
