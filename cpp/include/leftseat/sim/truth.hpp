#pragma once

#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/radio.hpp"

#include <cstdint>
#include <optional>
#include <string>

namespace leftseat::sim {

using PrecipType = chart::PrecipType;
using FisbNexradCell = chart::FisbNexradCell;

struct FisbMetar {
    std::string station_icao;
    double wind_dir_deg = 0.0;
    double wind_speed_kt = 0.0;
    double wind_gust_kt = 0.0;
    double visibility_sm = 10.0;
    double ceiling_agl_ft = 12000.0;
    double oat_c = 15.0;
    double dewpoint_c = 8.0;
    double altimeter_inhg = 29.92;
    PrecipType precip_type = PrecipType::NONE;
    double precip_rate_mm_hr = 0.0;
    std::uint8_t runway_rcc = 6;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    bool thunderstorm_vicinity = false;
};

using WeatherMetar = FisbMetar;

struct EnvironmentState {
    double oat_c = 15.0;
    double dewpoint_c = 8.0;
    double relative_humidity = 0.60;
    double static_pressure_inhg = 29.92;
    double field_elevation_ft = 4.0;
    double mag_variation_deg = 13.0;
    double wind_north_fps = 0.0;
    double wind_east_fps = 0.0;
    double wind_down_fps = 0.0;
    bool visible_moisture = false;
    PrecipType precip_type = PrecipType::NONE;
    double precip_rate_norm = 0.0;
    double nexrad_dbz = 0.0;
    double convective_vertical_fpm = 0.0;
    double turbulence_intensity = 0.0;
    double lightning_intensity = 0.0;
    std::optional<double> isa_delta_t_c;
    double visibility_sm = 10.0;
    double ceiling_agl_ft = 12000.0;
    double orographic_vertical_fpm = 0.0;
    chart::SurfaceType surface_type = chart::SurfaceType::ASPHALT;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    std::uint8_t runway_rcc = 6;
    double contaminant_depth_mm = 0.0;
};

struct FaultConfig {
    // Electrical faults
    bool alternator_failed = false;
    bool alternator_overvoltage = false;
    double battery_initial_soc = 0.95;

    // Engine / fuel faults
    bool oil_pump_failed = false;
    bool left_mag_dead = false;
    bool right_mag_dead = false;
    bool left_mag_partial_fault = false;
    bool right_mag_partial_fault = false;
    double initial_fouling_left = 0.0;
    double initial_fouling_right = 0.0;
    double initial_carb_ice = 0.0;
    double force_carb_icing_rate = 0.0;
    double initial_primer_fuel_g = 0.0;
    bool engine_seized = false;

    // Instrument & avionics faults
    bool pitot_blocked = false;
    bool static_port_blocked = false;
    bool vacuum_pump_failed = false;
    bool gps_failed = false;
    bool waas_lpv_degraded = false;

    // Airframe / flight-control faults
    bool flaps_inoperable = false;
    bool elevator_trim_stuck = false;
    std::optional<double> stuck_elevator_trim_value;

    // Phase 10 & 13: Structural icing, asymmetric fuel leak & runway contamination faults
    double initial_airframe_ice = 0.0;
    double force_airframe_icing_rate = 0.0;
    std::optional<chart::LateralDirection> fuel_leak_side;
    double fuel_leak_rate_gph = 0.0;
    std::optional<chart::SurfaceContamination> force_surface_contamination;

    // Phase 12: Hardware DAL-A FCC & Triplex ADAHRS fault-injection bus
    FccFaultInjectionBus_t fcc_faults{};

    FaultConfig();
    void clear_faults();
};

struct SimTruthState {
    double sim_time_s = 0.0;

    // 6-DOF kinematics (from JSBSim)
    double lat_deg = 37.4611;
    double lon_deg = -122.1150;
    double alt_msl_ft = 7.5;
    double alt_agl_ft = 3.5;
    double heading_true_deg = 310.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double tas_kt = 0.0;
    double ias_true_kt = 0.0;
    double groundspeed_kt = 0.0;
    double track_true_deg = 310.0;
    double vertical_speed_fpm = 0.0;
    double alpha_deg = 0.0;
    double beta_deg = 0.0;
    double p_rad_s = 0.0;
    double q_rad_s = 0.0;
    double r_rad_s = 0.0;
    double ax_body_fps2 = 0.0;
    double ay_body_fps2 = 0.0;
    double az_body_fps2 = -32.174;
    double load_factor_g = 1.0;
    bool weight_on_wheels = true;
    double static_pressure_psf = 2116.22;
    double dynamic_pressure_psf = 0.0;
    double air_density_slug_ft3 = 0.0023769;

    // Electrical ground truth
    double battery_soc = 0.95;
    double bus_voltage_v = 0.0;
    double alternator_current_a = 0.0;
    double total_load_a = 0.0;
    double battery_current_a = 0.0;
    bool starter_engaged = false;
    bool avionics_powered = false;
    int avionics_on_during_crank_events = 0;
    bool overvoltage_relay_tripped = false;
    bool low_volts_light = false;
    double flaps_deg = 0.0;

    // Engine & fuel ground truth
    bool engine_running = false;
    double rpm = 0.0;
    double bhp = 0.0;
    double thrust_lbs = 0.0;
    double fuel_left_gal = 20.0;
    double fuel_right_gal = 20.0;
    double fuel_flow_gph = 0.0;
    bool fuel_starved = false;
    double primer_fuel_mass_g = 0.0;
    bool cylinders_flooded = false;
    double carb_ice_fraction = 0.0;
    double carb_throat_temp_c = 15.0;
    double fouling_left = 0.0;
    double fouling_right = 0.0;
    double oil_pressure_psi = 0.0;
    double oil_temp_f = 59.0;
    double cht_f = 59.0;
    double egt_f = 59.0;
    double roughness = 0.0;

    // Instrument internal truth
    double pitot_ice_fraction = 0.0;
    double vacuum_inhg = 0.0;
    double gyro_spin_fraction = 0.0;
    double dg_precession_deg = 0.0;

    // Phase 10 ground-truth study physics
    double airframe_ice_fraction = 0.0;
    bool prop_windmilling = false;
    double prop_drag_lbs = 0.0;
    double gross_weight_lbs = 1920.0;
    double baggage_lbs = 0.0;
    double cg_x_in = 42.41;
    double cg_y_in = -1.31;
    double gear_rolling_friction = 0.020;
    double gear_static_friction = 0.80;

    EnvironmentState env;

    [[nodiscard]] chart::LatLon latlon() const noexcept { return {lat_deg, lon_deg}; }
    [[nodiscard]] chart::GeoPosition geo_pos() const noexcept {
        return {lat_deg, lon_deg, alt_msl_ft};
    }
};

}  // namespace leftseat::sim
