#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <string>

namespace leftseat::pilot {

enum class AttitudeValidity : std::uint8_t {
    INVALID = 0,
    VALID = 1,
};

struct PolarFlightState {
    double rpm = 0.0;
    double flaps_deg = 0.0;
    double vs_mps = 0.0;
    double sigma = 1.0;
    double weight_scale_factor = 1.0;
};

struct AeroModelInput {
    double rpm = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double flaps_deg = 0.0;
    double vs_mps = 0.0;
    double sigma = 1.0;
    AttitudeValidity attitude_validity = AttitudeValidity::VALID;
    double ref_v_mps = 38.0;
    double weight_scale_factor = 1.0;
};

[[nodiscard]] double c172p_trim_alpha_deg(
    double ias_kt, double flaps_deg, double roll_deg = 0.0) noexcept;

[[nodiscard]] double c172p_clean_icing_polar_ias_kt(const PolarFlightState& state) noexcept;

[[nodiscard]] double c172p_power_polar_ias_kt(const PolarFlightState& state) noexcept;

[[nodiscard]] double c172p_aero_model_ias_kt(const AeroModelInput& input) noexcept;

struct EstimatedState {
    double sim_time_s = 0.0;
    bool valid_position = false;

    // Position & velocity in airport local ENU (meters) + geodetic
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double east_m = 0.0;
    double north_m = 0.0;
    double vel_east_mps = 0.0;
    double vel_north_mps = 0.0;
    double groundspeed_kt = 0.0;
    double groundspeed_mps = 0.0;
    double track_true_deg = 0.0;

    // Altitude & vertical speed
    double alt_msl_ft = 0.0;
    bool gps_alt_valid = false;
    double gps_alt_msl_ft = 0.0;
    double wheel_agl_ft = 0.0;
    bool radar_alt_valid = false;
    double vsi_fpm = 0.0;
    double vs_mps = 0.0;
    double flare_vs_fpm = 0.0;

    // Airspeed & acceleration
    double ias_kt = 0.0;
    double ias_mps = 0.0;
    double ias_dot_mps2 = 0.0;
    double raw_pitot_ias_kt = 0.0;
    double aero_ias_kt = 0.0;
    double gps_wind_ias_kt = 0.0;

    // Attitude & angular rates
    double heading_mag_deg = 0.0;
    double heading_true_deg = 0.0;
    double mag_compass_avg_deg = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double pitch_rate_dps = 0.0;
    double roll_rate_dps = 0.0;
    double yaw_rate_dps = 0.0;
    double slip_ball_norm = 0.0;

    // Airframe, engine & electrical cues
    bool weight_on_wheels = true;
    double flaps_deg = 0.0;
    double rpm = 0.0;
    double oil_pressure_psi = 0.0;
    double oil_temp_f = 59.0;
    double cht_f = 59.0;
    double egt_f = 59.0;
    double fuel_left_gal = 20.0;
    double fuel_right_gal = 20.0;
    double fuel_flow_gph = 0.0;
    double oat_c = 15.0;
    double engine_roughness_g = 0.0;
    bool engine_audible_firing = false;
    bool prop_windmilling = false;
    bool stall_warning = false;
    double vacuum_inhg = 0.0;
    double bus_voltage_v = 0.0;
    double ammeter_a = 0.0;
    bool low_volts_annunciator = false;
    bool avionics_powered = false;
    bool turn_coord_powered = false;

    // Radio nav cues
    bool ils_valid = false;
    bool ils_gs_valid = false;
    std::string ils_ident;
    double ils_loc_dots = 0.0;
    double ils_gs_dots = 0.0;
    bool vor_valid = false;
    std::string vor_ident;
    double vor_radial_deg = 0.0;
    double vor_cdi_dots = 0.0;
    chart::VorToFrom vor_to_from = chart::VorToFrom::OFF;
    double dme_nm = 0.0;
    bool gps_valid = false;
    bool gps_waas_lpv_valid = true;
    bool runway_in_sight = true;
    chart::NavPositionSource nav_position_source = chart::NavPositionSource::GPS;

    // Fault-isolation voter flags (inferred strictly from cockpit bus)
    bool pitot_blocked = false;
    bool pitot_heat_recommended = false;
    bool static_port_blocked = false;
    double raw_baro_alt_msl_ft = 0.0;
    bool vacuum_gyro_failed = false;
    bool partial_panel_active = false;
    bool flaps_inoperable = false;
    bool airframe_icing_suspected = false;
    double estimated_drag_penalty_kt = 0.0;
    bool mountain_downdraft_active = false;
    double normal_g = 1.0;
    double turbulence_g_rms = 0.0;
    bool severe_turbulence_detected = false;
    double weight_scale_factor = 1.0;

    // Wind estimate
    double wind_from_true_deg = 0.0;
    double wind_speed_kt = 0.0;
    double wind_east_mps = 0.0;
    double wind_north_mps = 0.0;
};

class StateEstimator {
public:
    static constexpr double DEFAULT_RESTING_RAD_ALT_FT = 4.39;
    static constexpr double PITOT_DISAGREE_KT = 10.0;
    static constexpr double PITOT_DETECT_S = 0.75;
    static constexpr double PITOT_RECOVER_KT = 3.5;
    static constexpr double PITOT_RECOVER_S = 3.0;
    static constexpr double VACUUM_LOW_INHG = 3.5;
    static constexpr double VACUUM_FAIL_DETECT_S = 0.40;
    static constexpr double VACUUM_RECOVER_INHG = 4.2;
    static constexpr double VACUUM_RECOVER_S = 10.0;

    explicit StateEstimator(
        const chart::Airport& airport,
        const chart::WeightAndBalanceConfig& weight_balance = chart::WeightAndBalanceConfig{});

    void set_reference_airport(const chart::Airport& airport);
    void reset();

    [[nodiscard]] const chart::Airport& airport() const noexcept { return airport_; }
    [[nodiscard]] const EstimatedState& state() const noexcept { return state_; }
    [[nodiscard]] EstimatedState& mutable_state() noexcept { return state_; }

    const EstimatedState& update(
        const AvionicsSensorInput& sensors,
        double dt,
        const AdahrsVoterOutput_t* voted_adahrs = nullptr);

private:
    [[nodiscard]] static double air_density_ratio(double alt_msl_ft, double oat_c) noexcept;

    chart::Airport airport_;
    chart::WeightAndBalanceConfig weight_balance_;
    EstimatedState state_;
    double resting_rad_alt_ft_ = DEFAULT_RESTING_RAD_ALT_FT;

    bool initialized_ = false;
    bool pos_initialized_ = false;
    double airborne_s_ = 0.0;
    double last_gps_lat_ = 0.0;
    double last_gps_lon_ = 0.0;
    double last_gps_gs_ = 0.0;
    double last_gps_trk_ = 0.0;
    double prev_gps_trk_ = 0.0;
    double gps_trk_rate_dps_ = 0.0;
    double gps_last_update_t_ = 0.0;

    double baro_alt_ft_ = 0.0;
    double baro_vs_fps_ = 0.0;
    double gps_alt_ft_ = 0.0;
    double gps_vs_fps_ = 0.0;
    bool gps_alt_initialized_ = false;
    double last_gps_alt_meas_ = 0.0;
    double gps_alt_last_t_ = 0.0;
    double baro_gps_bias_ft_ = 0.0;
    double rad_alt_ft_ = 0.0;
    double rad_vs_fps_ = 0.0;
    bool rad_initialized_ = false;

    double ias_filt_kt_ = 0.0;
    double prev_ias_mps_ = 0.0;
    double ias_dot_mps2_ = 0.0;
    double prev_pitch_deg_ = 0.0;
    double prev_roll_deg_ = 0.0;
    double pitch_rate_dps_ = 0.0;
    double roll_rate_dps_ = 0.0;
    double hdg_mag_filt_deg_ = 0.0;
    double prev_dg_mag_deg_ = 0.0;
    double dg_rate_dps_ = 0.0;
    double yaw_rate_filt_dps_ = 0.0;
    double compass_sin_ema_ = 0.0;
    double compass_cos_ema_ = 1.0;
    bool compass_initialized_ = false;

    bool static_port_blocked_ = false;
    double static_disagree_s_ = 0.0;
    double static_vsi_frozen_s_ = 0.0;
    double static_recover_s_ = 0.0;
    double static_blocked_baro_ft_ = 0.0;
    double static_rec_start_baro_ft_ = 0.0;
    double static_rec_start_gps_ft_ = 0.0;

    bool pitot_blocked_ = false;
    double pitot_disagree_s_ = 0.0;
    double pitot_extreme_s_ = 0.0;
    double pitot_recover_s_ = 0.0;
    double pitot_blocked_alt_ft_ = 0.0;
    double prev_raw_pitot_mps_ = 0.0;
    double raw_pitot_dot_mps2_ = 0.0;
    double prev_synth_ias_mps_ = 0.0;
    double synth_ias_dot_mps2_ = 0.0;
    double pitot_rec_start_kt_ = 0.0;
    double pitot_rec_start_synth_kt_ = 0.0;
    double aero_ias_ema_kt_ = 0.0;

    bool vacuum_gyro_failed_ = false;
    double vac_low_s_ = 0.0;
    double gyro_disagree_s_ = 0.0;
    double frozen_ai_s_ = 0.0;
    double vac_recover_s_ = 0.0;
    double pp_pitch_deg_ = 0.0;
    double pp_roll_deg_ = 0.0;
    double pp_hdg_true_deg_ = 0.0;
    bool pp_initialized_ = false;

    double wind_east_mps_ = 0.0;
    double wind_north_mps_ = 0.0;
    bool wind_initialized_ = false;

    bool airframe_icing_suspected_ = false;
    double airframe_ice_detect_s_ = 0.0;
    double airframe_ice_clear_s_ = 0.0;
    double drag_deficit_ema_kt_ = 0.0;
    bool mountain_downdraft_active_ = false;
    double downdraft_detect_s_ = 0.0;
    double downdraft_clear_s_ = 0.0;
    double turb_g_mean_ = 1.0;
    double turb_g_var_ = 0.0;
    bool severe_turb_detected_ = false;
    double severe_turb_hold_s_ = 0.0;
};

}  // namespace leftseat::pilot
