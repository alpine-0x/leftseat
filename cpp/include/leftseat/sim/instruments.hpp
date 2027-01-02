#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/sim/electrical.hpp"
#include "leftseat/sim/engine_o320.hpp"
#include "leftseat/sim/truth.hpp"

#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace leftseat::sim {

struct NavAidInputs {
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
    bool runway_in_sight = true;
};

struct InstrumentOutput {
    double sim_time_s = 0.0;
    double ias_kt = 0.0;
    double altimeter_ft = 0.0;
    double vsi_fpm = 0.0;
    double attitude_pitch_deg = 0.0;
    double attitude_roll_deg = 0.0;
    double dg_heading_deg = 0.0;
    double vacuum_inhg = 0.0;
    double turn_rate_dps = 0.0;
    double slip_ball_norm = 0.0;
    bool turn_coord_powered = false;
    double mag_compass_deg = 0.0;

    double tach_rpm = 0.0;
    double oil_pressure_psi = 0.0;
    double oil_temp_f = 0.0;
    double cht_f = 0.0;
    double egt_f = 0.0;
    double fuel_left_gal = 0.0;
    double fuel_right_gal = 0.0;
    double fuel_flow_gph = 0.0;
    double engine_roughness_g = 0.0;
    bool engine_audible_firing = false;

    double bus_voltage_v = 0.0;
    double ammeter_a = 0.0;
    bool low_volts_annunciator = false;
    double flaps_position_deg = 0.0;
    double oat_c = 15.0;

    bool avionics_powered = false;
    bool gps_valid = false;
    bool gps_waas_lpv_valid = false;
    double gps_lat_deg = 0.0;
    double gps_lon_deg = 0.0;
    double gps_alt_msl_ft = 0.0;
    double gps_groundspeed_kt = 0.0;
    double gps_track_deg = 0.0;

    bool radar_alt_valid = false;
    double radar_alt_agl_ft = 0.0;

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

    std::vector<LsfbAdsbEntry_t> adsb_targets;
    std::optional<FisbMetar> fisb_metar;
    std::vector<FisbMetar> fisb_regional_metars;
    std::vector<FisbNexradCell> fisb_nexrad_cells;
    std::vector<chart::RadioMessage> radio_rx;

    bool weight_on_wheels = true;
    bool stall_warning_horn = false;
    bool runway_in_sight = true;

    TriplexAdahrsBus_t adahrs_bus{};
};

class InstrumentSuite {
public:
    static constexpr double DG_PRECESSION_DEG_PER_S = 3.0 / 900.0;
    static constexpr double VSI_TAU_S = 6.0;

    explicit InstrumentSuite(std::uint64_t seed = 42, double noise_scale = 1.0);

    void reset(
        std::optional<std::uint64_t> seed = std::nullopt,
        std::optional<double> initial_heading_mag_deg = std::nullopt);

    void set_airborne_warm_state() noexcept;

    [[nodiscard]] double physical_slip_ball_norm() const noexcept { return slip_ball_; }
    [[nodiscard]] double vacuum_inhg() const noexcept { return vacuum_inhg_; }
    [[nodiscard]] double gyro_spin_fraction() const noexcept { return gyro_spin_fraction_; }
    [[nodiscard]] double pitot_ice_fraction() const noexcept { return pitot_ice_fraction_; }
    [[nodiscard]] double dg_precession_deg() const noexcept { return dg_precession_deg_; }

    InstrumentOutput step(
        double dt,
        SimTruthState& truth,
        const CockpitActuatorBus_t& actuators,
        const ElectricalOutput& elec,
        const EngineOutput& engine,
        const EnvironmentState& env,
        const FaultConfig& faults,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets = {},
        const std::optional<FisbMetar>& fisb_metar = std::nullopt,
        const NavAidInputs& nav = {},
        const std::vector<chart::RadioMessage>& radio_rx = {},
        double weight_scale_factor = 1.0,
        const std::vector<FisbNexradCell>& fisb_nexrad_cells = {},
        const std::vector<FisbMetar>& fisb_regional_metars = {});

private:
    double gauss(double sigma);

    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_{0.0, 1.0};
    double noise_scale_ = 1.0;

    double pitot_ice_fraction_ = 0.0;
    double static_port_ice_fraction_ = 0.0;
    std::array<double, MAX_ADAHRS_CHANNELS> adahrs_pitot_ice_{};
    std::array<std::optional<double>, MAX_ADAHRS_CHANNELS> adahrs_trapped_pitot_psf_{};
    double nz_lpf_ = 1.0;
    double nz_gust_var_ = 0.0;
    bool severe_turb_latched_ = false;
    std::optional<double> trapped_pitot_psf_;
    std::optional<double> trapped_static_psf_;
    std::optional<double> prev_pressure_alt_ft_;
    double vsi_fpm_ = 0.0;

    double vacuum_inhg_ = 0.0;
    double gyro_spin_fraction_ = 0.0;
    double dg_precession_deg_ = 0.0;
    double dg_sync_offset_deg_ = 0.0;
    double ai_tumble_pitch_deg_ = 0.0;
    double ai_tumble_roll_deg_ = 0.0;
    double dg_tumble_deg_ = 0.0;

    double tc_spin_fraction_ = 0.0;
    double slip_ball_ = 0.0;

    std::optional<double> compass_deg_;

    double gps_accum_s_ = 0.0;
    double gps_lat_ = 0.0;
    double gps_lon_ = 0.0;
    double gps_alt_ft_ = 0.0;
    double gps_gs_kt_ = 0.0;
    double gps_track_deg_ = 0.0;
    bool gps_initialized_ = false;
};

}  // namespace leftseat::sim
