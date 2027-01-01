#ifndef LEFTSEAT_FCC_SPEC_CONSTANTS_H
#define LEFTSEAT_FCC_SPEC_CONSTANTS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Redundancy / Bus Counts */
#define FCC_MAX_LANES                   3u
#define FCC_ADAHRS_CHANNELS             3u

/* ADAHRS Voter Hysteresis & Miscompare Thresholds */
#define FCC_ADAHRS_MISCOMPARE_TRIP_TICKS  15u
#define FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS 7u
#define ADAHRS_MIS_IAS_KT               8.0f
#define ADAHRS_MIS_ALT_FT               150.0f
#define ADAHRS_MIS_PITCH_DEG            4.0f
#define ADAHRS_MIS_ROLL_DEG             6.0f
#define ADAHRS_MIS_HDG_DEG              12.0f
#define ADAHRS_DUPLEX_PITCH_DIV_DEG     6.0f
#define ADAHRS_DUPLEX_ROLL_DIV_DEG      10.0f
#define ADAHRS_ANGLE_WRAP_FAST_STEPS    4

/* ADAHRS Signal Validity & Sanitization Envelopes */
#define ADAHRS_IAS_MIN_KT               (-5.0f)
#define ADAHRS_IAS_OUT_MIN_KT           0.0f
#define ADAHRS_IAS_MAX_KT               260.0f
#define ADAHRS_TAS_MIN_KT               (-5.0f)
#define ADAHRS_TAS_OUT_MIN_KT           0.0f
#define ADAHRS_TAS_MAX_KT               300.0f
#define ADAHRS_ALT_MIN_FT               (-1500.0f)
#define ADAHRS_ALT_MAX_FT               30000.0f
#define ADAHRS_VSI_ABS_MAX_FPM          10000.0f
#define ADAHRS_PITCH_ABS_MAX_DEG        90.0f
#define ADAHRS_ROLL_ABS_MAX_DEG         180.0f
#define ADAHRS_RATE_ABS_MAX_DPS         500.0f
#define ADAHRS_NORMAL_G_MIN             (-6.0f)
#define ADAHRS_NORMAL_G_MAX             10.0f
#define ADAHRS_ALPHA_MIN_DEG            (-45.0f)
#define ADAHRS_ALPHA_MAX_DEG            60.0f
#define ADAHRS_OAT_ABS_MAX_C            70.0f
#define ADAHRS_RADALT_MAX_FT            5000.0f
#define ADAHRS_WEIGHT_SCALE_MIN         0.8f
#define ADAHRS_WEIGHT_SCALE_MAX         1.35f
#define FCC_WEIGHT_SCALE_NORM_MIN       1.0f
#define FCC_WEIGHT_SCALE_NORM_MAX       1.25f

/* MVS & MON Simplex Constants */
#define FCC_MVS_TRIP_TICKS_SPEC         15u
#define FCC_MVS_EPS_CMP_SPEC            0.18f
#define FCC_MON_MAX_BANK_DEG            15.0f
#define FCC_PP_MAX_BANK_DEG             15.0f
#define FCC_MON_VS_SCALE                1.30f
#define FCC_NORMAL_VS_SCALE             1.25f
#define FCC_ESP_VS_SCALE                1.15f
#define FCC_C172_VS_CLEAN_KIAS          47.0f
#define FCC_C172_VS_FULL_FLAPS_KIAS     40.0f
#define FCC_C172_VS_FLAP_DELTA_KIAS     7.0f
#define FCC_MON_G_LIM_POS               3.20f
#define FCC_MON_G_LIM_NEG               (-1.00f)
#define FCC_MON_PITCH_HOLD_DEG          1.5f

/* Actuator Interlocks, Weather Envelope & Servo Limits */
#define FCC_G_LIM_POS                   3.50f
#define FCC_G_LIM_NEG                   (-1.20f)
#define FCC_VFE_10_KIAS                 110.0f
#define FCC_VFE_FULL_KIAS               85.0f
#define FCC_ICE_MARGIN_KIAS             8.0f
#define FCC_ICE_MAX_FLAPS_DEG           10u
#define FCC_C172_VA_REF_KIAS            88.5f
#define FCC_C172_VA_MAX_KIAS            99.0f
#define FCC_TURB_ALT_KP_FPM_PER_FT      4.5f
#define FCC_PITOT_HEAT_AUTO_OAT_C       4.0f
#define FCC_ESP_MAX_AUTHORITY           0.35f
#define FCC_ESP_MAX_BANK_DEG            45.0f
#define FCC_ESP_MAX_PITCH_DEG           20.0f
#define FCC_ESP_MIN_PITCH_DEG           (-15.0f)
#define FCC_ESP_VMAX_KIAS               145.0f
#define FCC_QBAR_REF_KIAS               66.563011f
#define FCC_QBAR_MIN_SCALE              0.35f
#define FCC_SERVO_MAX_RATE_PER_S        4.0f
#define FCC_DT_MIN_S                    1e-4f
#define FCC_DT_MAX_S                    0.1f
#define FCC_DT_NOMINAL_S                (1.0f / 60.0f)

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_FCC_SPEC_CONSTANTS_H */
