#pragma once

namespace leftseat::pilot::spec {

// EFATO & Glide Energy Constants
inline constexpr double EFATO_LOW_AGL_FT = 700.0;
inline constexpr double TURNBACK_RESERVE_FT = 150.0;
inline constexpr double TURNBACK_MIN_ANGLE_DEG = 110.0;
inline constexpr double TURNBACK_EXTRA_DEG = 55.0;
inline constexpr double TURNBACK_LAG_S = 3.5;
inline constexpr double FWD_ALIGN_LAG_S = 0.6;
inline constexpr double BASE_CLEAN_LD = 8.4;
inline constexpr double SEIZED_PROP_LD = 8.8;
inline constexpr double WINDMILL_LD = 7.7;
inline constexpr double BEST_GLIDE_IAS_KT = 65.0;
inline constexpr double ICING_LD_SCALE = 0.78;
inline constexpr double ICING_GLIDE_IAS_PENALTY_KT = 6.0;

// FAR 91.113 Geometry & Traffic Avoidance Constants
inline constexpr double HEAD_ON_TRACK_TOL_DEG = 28.0;
inline constexpr double HEAD_ON_BRG_TOL_DEG = 35.0;
inline constexpr double OVERTAKE_TRACK_TOL_DEG = 60.0;
inline constexpr double OVERTAKE_BRG_TOL_DEG = 45.0;
inline constexpr double OVERTAKE_GS_MARGIN_KT = 3.0;
inline constexpr double CROSS_MIN_BRG_DEG = 15.0;
inline constexpr double CROSS_MAX_BRG_DEG = 125.0;

inline constexpr double HEAD_ON_OFFSET_DEG = 38.0;
inline constexpr double HEAD_ON_ALT_OFFSET_FT = 0.0;
inline constexpr double OVERTAKING_OFFSET_DEG = 32.0;
inline constexpr double OVERTAKING_ALT_OFFSET_FT = 0.0;
inline constexpr double CROSSING_RIGHT_OFFSET_DEG = 42.0;
inline constexpr double CROSSING_RIGHT_ALT_OFFSET_FT = 200.0;
inline constexpr double BLUNDER_LEFT_OFFSET_DEG = 42.0;
inline constexpr double BLUNDER_LEFT_ALT_OFFSET_FT = 250.0;
inline constexpr double BLUNDER_GENERIC_OFFSET_DEG = 40.0;
inline constexpr double BLUNDER_GENERIC_ALT_OFFSET_FT = 250.0;

inline constexpr double HEAD_ON_TCPA_MAX_S = 60.0;
inline constexpr double HEAD_ON_CPA_NM = 0.85;
inline constexpr double HEAD_ON_DV_FT = 550.0;
inline constexpr double CROSS_R_TCPA_MAX_S = 65.0;
inline constexpr double CROSS_R_CPA_NM = 0.85;
inline constexpr double CROSS_R_DV_FT = 550.0;
inline constexpr double OVERTAKE_TCPA_MAX_S = 65.0;
inline constexpr double OVERTAKE_CPA_NM = 0.70;
inline constexpr double OVERTAKE_DV_FT = 500.0;
inline constexpr double BLUNDER_LEFT_TCPA_MAX_S = 32.0;
inline constexpr double BLUNDER_LEFT_CPA_NM = 0.55;
inline constexpr double BLUNDER_LEFT_DV_FT = 450.0;
inline constexpr double BLUNDER_RA_RANGE_NM = 0.65;
inline constexpr double BLUNDER_RA_VERT_FT = 400.0;

// Stall Margin & Envelope Hierarchy (shared with fcc_spec_constants.h)
inline constexpr double C172_VS_CLEAN_KIAS = 47.0;
inline constexpr double C172_VS_FULL_FLAPS_KIAS = 40.0;
inline constexpr double C172_ESP_VS_SCALE = 1.15;
inline constexpr double C172_FCC_VS_SCALE = 1.25;
inline constexpr double C172_MON_VS_SCALE = 1.30;
inline constexpr double C172_VFE_10_KIAS = 110.0;
inline constexpr double C172_VFE_FULL_KIAS = 85.0;

}  // namespace leftseat::pilot::spec
