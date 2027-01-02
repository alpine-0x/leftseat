#include "leftseat/sim/instruments.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace leftseat::sim {

namespace {

constexpr double PSF_PER_INHG = 70.7262;
constexpr double RHO_SL_SLUG_FT3 = 0.0023769;
constexpr double FPS_TO_KT = 0.5924838;
constexpr double G_FPS2 = 32.17405;

double isa_pressure_altitude_ft(double pressure_inhg) noexcept {
    const double p = std::max(1.0, pressure_inhg);
    return 145366.45 * (1.0 - std::pow(p / 29.92126, 0.190284));
}

void set_sig(Arinc429Signal_t& sig, float val, uint8_t label, uint8_t ssm = ARINC_SSM_NO) noexcept {
    sig.value = val;
    sig.ssm = ssm;
    sig.label = label;
    sig.age_ticks = 0u;
}

}  // namespace

InstrumentSuite::InstrumentSuite(std::uint64_t seed, double noise_scale)
    : rng_(seed), noise_scale_(noise_scale) {}

void InstrumentSuite::reset(
    std::optional<std::uint64_t> seed,
    std::optional<double> initial_heading_mag_deg) {
    if (seed.has_value()) {
        rng_.seed(*seed);
    }
    pitot_ice_fraction_ = 0.0;
    static_port_ice_fraction_ = 0.0;
    adahrs_pitot_ice_.fill(0.0);
    for (auto& tp : adahrs_trapped_pitot_psf_) {
        tp.reset();
    }
    nz_lpf_ = 1.0;
    nz_gust_var_ = 0.0;
    severe_turb_latched_ = false;
    trapped_pitot_psf_.reset();
    trapped_static_psf_.reset();
    prev_pressure_alt_ft_.reset();
    vsi_fpm_ = 0.0;
    vacuum_inhg_ = 0.0;
    gyro_spin_fraction_ = 0.0;
    dg_precession_deg_ = 0.0;
    dg_sync_offset_deg_ = 0.0;
    ai_tumble_pitch_deg_ = 0.0;
    ai_tumble_roll_deg_ = 0.0;
    dg_tumble_deg_ = 0.0;
    tc_spin_fraction_ = 0.0;
    slip_ball_ = 0.0;
    compass_deg_ = initial_heading_mag_deg;
    gps_accum_s_ = 0.0;
    gps_initialized_ = false;
}

void InstrumentSuite::set_airborne_warm_state() noexcept {
    vacuum_inhg_ = 5.0;
    gyro_spin_fraction_ = 1.0;
    tc_spin_fraction_ = 1.0;
}

double InstrumentSuite::gauss(double sigma) {
    if (noise_scale_ <= 0.0 || sigma <= 0.0) {
        return 0.0;
    }
    return normal_(rng_) * (sigma * noise_scale_);
}

InstrumentOutput InstrumentSuite::step(
    double dt,
    SimTruthState& truth,
    const CockpitActuatorBus_t& actuators,
    const ElectricalOutput& elec,
    const EngineOutput& engine,
    const EnvironmentState& env,
    const FaultConfig& faults,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    const std::optional<FisbMetar>& fisb_metar,
    const NavAidInputs& nav,
    const std::vector<chart::RadioMessage>& radio_rx,
    double weight_scale_factor,
    const std::vector<FisbNexradCell>& fisb_nexrad_cells,
    const std::vector<FisbMetar>& fisb_regional_metars) {
    // 1. Pitot-Static system, asymmetric per-probe icing, heavy-rain noise & static glaze icing
    const double fzra_mult =
        (env.precip_type == PrecipType::FREEZING_RAIN && env.precip_rate_norm > 0.10) ? 1.85 : 1.0;
    if (elec.pitot_heat_active) {
        pitot_ice_fraction_ = std::max(0.0, pitot_ice_fraction_ - 0.12 * dt);
    } else if (env.visible_moisture && env.oat_c <= 0.0) {
        pitot_ice_fraction_ = std::min(1.0, pitot_ice_fraction_ + 0.035 * fzra_mult * dt);
    } else if (env.oat_c > 2.0) {
        pitot_ice_fraction_ = std::max(0.0, pitot_ice_fraction_ - 0.015 * env.oat_c * dt);
    }

    constexpr double kProbeIceRate[MAX_ADAHRS_CHANNELS] = {1.00, 0.84, 0.72};
    constexpr double kProbeHeatRate[MAX_ADAHRS_CHANNELS] = {1.00, 1.08, 1.16};
    for (std::size_t i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
        if (elec.pitot_heat_active) {
            adahrs_pitot_ice_[i] =
                std::max(0.0, adahrs_pitot_ice_[i] - 0.12 * kProbeHeatRate[i] * dt);
        } else if (env.visible_moisture && env.oat_c <= 0.0) {
            adahrs_pitot_ice_[i] =
                std::min(1.0, adahrs_pitot_ice_[i] + 0.035 * fzra_mult * kProbeIceRate[i] * dt);
        } else if (env.oat_c > 2.0) {
            adahrs_pitot_ice_[i] = std::max(0.0, adahrs_pitot_ice_[i] - 0.015 * env.oat_c * dt);
        }
    }

    if (!truth.weight_on_wheels && env.precip_type == PrecipType::FREEZING_RAIN &&
        env.precip_rate_norm >= 0.75 && env.oat_c <= -1.0) {
        static_port_ice_fraction_ =
            std::min(1.0, static_port_ice_fraction_ + 0.008 * env.precip_rate_norm * dt);
    } else if (env.oat_c > 0.5 && static_port_ice_fraction_ > 0.0) {
        static_port_ice_fraction_ =
            std::max(0.0, static_port_ice_fraction_ - 0.035 * (env.oat_c - 0.5) * dt);
    }

    const bool pitot_is_blocked = faults.pitot_blocked || (pitot_ice_fraction_ >= 0.85);
    const bool static_is_blocked = faults.static_port_blocked || (static_port_ice_fraction_ >= 0.92);
    const double true_static_psf = truth.static_pressure_psf;
    const double true_total_psf = truth.static_pressure_psf + std::max(0.0, truth.dynamic_pressure_psf);

    double sensed_total_psf = true_total_psf;
    if (pitot_is_blocked) {
        if (!trapped_pitot_psf_.has_value()) {
            trapped_pitot_psf_ = true_total_psf;
        }
        sensed_total_psf = *trapped_pitot_psf_;
    } else {
        trapped_pitot_psf_.reset();
    }

    double sensed_static_psf = true_static_psf;
    if (static_is_blocked) {
        if (!trapped_static_psf_.has_value()) {
            trapped_static_psf_ = true_static_psf;
        }
        sensed_static_psf = *trapped_static_psf_;
    } else {
        trapped_static_psf_.reset();
    }

    const bool liquid_heavy_precip =
        (env.precip_type == PrecipType::RAIN ||
         env.precip_type == PrecipType::HEAVY_RAIN ||
         env.precip_type == PrecipType::THUNDERSTORM_HAIL);
    const double rain_water_norm =
        (liquid_heavy_precip && env.precip_rate_norm > 0.25)
            ? std::clamp((env.precip_rate_norm - 0.25) / 0.75, 0.0, 1.0)
            : 0.0;

    const double qc_psf = std::max(0.0, sensed_total_psf - sensed_static_psf);
    const double ias_fps = std::sqrt(2.0 * qc_psf / RHO_SL_SLUG_FT3);
    const double rain_ias_sigma = 0.45 * rain_water_norm;
    const double rain_ias_droop = (ias_fps > 15.0) ? (-0.65 * rain_water_norm) : 0.0;
    const double ias_kt = std::max(
        0.0,
        ias_fps * FPS_TO_KT + rain_ias_droop +
            gauss(ias_fps > 5.0 ? (0.15 + rain_ias_sigma) : 0.0));

    const double sensed_static_inhg = sensed_static_psf / PSF_PER_INHG;
    const double pressure_alt_ft = isa_pressure_altitude_ft(sensed_static_inhg);
    const double kollsman_offset_ft = isa_pressure_altitude_ft(static_cast<double>(actuators.kollsman_inhg));
    const double altimeter_ft = (pressure_alt_ft - kollsman_offset_ft) + gauss(1.5);

    double raw_vs_fpm = 0.0;
    if (!prev_pressure_alt_ft_.has_value()) {
        prev_pressure_alt_ft_ = pressure_alt_ft;
    } else {
        raw_vs_fpm = ((pressure_alt_ft - *prev_pressure_alt_ft_) / std::max(dt, 1e-6)) * 60.0;
        prev_pressure_alt_ft_ = pressure_alt_ft;
    }
    const double alpha_vsi = dt / (VSI_TAU_S + dt);
    vsi_fpm_ += alpha_vsi * (raw_vs_fpm - vsi_fpm_);
    const double vsi_fpm = vsi_fpm_ + gauss(3.0);

    // 2. Vacuum Pump & Attitude Indicator / Directional Gyro
    double target_vac = 0.0;
    if (!faults.vacuum_pump_failed && engine.rpm >= 250.0) {
        if (engine.rpm < 550.0) {
            target_vac = 3.90 * ((engine.rpm - 250.0) / 300.0);
        } else if (engine.rpm < 1000.0) {
            target_vac = 3.90 + 0.75 * ((engine.rpm - 550.0) / 450.0);
        } else {
            target_vac = 4.65 + 0.40 * std::min(1.0, (engine.rpm - 1000.0) / 1000.0);
        }
    }
    vacuum_inhg_ += ((target_vac - vacuum_inhg_) / 0.8) * dt;

    if (vacuum_inhg_ >= 3.5) {
        gyro_spin_fraction_ = std::min(
            1.0, gyro_spin_fraction_ + (1.0 - gyro_spin_fraction_) * (dt / 7.0) + 0.04 * dt);
    } else {
        gyro_spin_fraction_ = std::max(
            0.0, gyro_spin_fraction_ - (gyro_spin_fraction_ * (dt / 16.0) + 0.015 * dt));
    }

    const double true_mag_hdg = chart::wrap_360(truth.heading_true_deg - env.mag_variation_deg);

    if (actuators.dg_sync_requested != 0) {
        dg_sync_offset_deg_ =
            chart::wrap_180(static_cast<double>(actuators.dg_sync_heading_deg) - true_mag_hdg);
        dg_precession_deg_ = 0.0;
        dg_tumble_deg_ = 0.0;
    }

    double ai_pitch_deg = 0.0;
    double ai_roll_deg = 0.0;
    double dg_heading_deg = 0.0;
    if (gyro_spin_fraction_ >= 0.70) {
        const double decay = std::exp(-dt / 1.5);
        ai_tumble_pitch_deg_ *= decay;
        ai_tumble_roll_deg_ *= decay;
        dg_tumble_deg_ *= decay;
        dg_precession_deg_ += DG_PRECESSION_DEG_PER_S * dt;
        ai_pitch_deg = truth.pitch_deg + ai_tumble_pitch_deg_ + gauss(0.08);
        ai_roll_deg = truth.roll_deg + ai_tumble_roll_deg_ + gauss(0.08);
        dg_heading_deg = chart::wrap_360(
            true_mag_hdg + dg_sync_offset_deg_ + dg_precession_deg_ + dg_tumble_deg_ + gauss(0.1));
    } else {
        const double instability = (0.70 - gyro_spin_fraction_) / 0.70;
        ai_tumble_roll_deg_ =
            std::clamp(ai_tumble_roll_deg_ + (14.0 * instability) * dt, -65.0, 65.0);
        ai_tumble_pitch_deg_ =
            std::clamp(ai_tumble_pitch_deg_ - (7.5 * instability) * dt, -35.0, 35.0);
        dg_tumble_deg_ += (18.0 * instability) * dt;
        ai_pitch_deg = std::clamp(truth.pitch_deg + ai_tumble_pitch_deg_, -85.0, 85.0);
        ai_roll_deg = std::clamp(truth.roll_deg + ai_tumble_roll_deg_, -180.0, 180.0);
        dg_heading_deg =
            chart::wrap_360(true_mag_hdg + dg_sync_offset_deg_ + dg_precession_deg_ + dg_tumble_deg_);
    }

    // 3. 28V DC Electric Turn Coordinator
    if (elec.turn_coord_powered) {
        tc_spin_fraction_ = std::min(1.0, tc_spin_fraction_ + dt / 4.0);
    } else {
        tc_spin_fraction_ = std::max(0.0, tc_spin_fraction_ - dt / 8.0);
    }

    const double raw_turn_rate_dps =
        truth.r_rad_s * chart::RAD_TO_DEG + 0.15 * (truth.p_rad_s * chart::RAD_TO_DEG);
    const double turn_rate_dps =
        raw_turn_rate_dps * tc_spin_fraction_ + gauss(elec.turn_coord_powered ? 0.05 : 0.0);

    const double raw_ball = std::clamp(-truth.ay_body_fps2 / (0.25 * G_FPS2), -1.0, 1.0);
    slip_ball_ += (dt / (0.25 + dt)) * (raw_ball - slip_ball_);
    const double slip_ball_sigma =
        (engine.rpm > 100.0 || !truth.weight_on_wheels || truth.groundspeed_kt > 1.0) ? 0.008 : 0.002;
    const double slip_ball_norm = std::clamp(slip_ball_ + gauss(slip_ball_sigma), -1.0, 1.0);

    // 4. Magnetic Compass (ANDS + UNOS)
    const double hdg_rad = true_mag_hdg * chart::DEG_TO_RAD;
    const double ax_horiz_fps2 =
        truth.ax_body_fps2 - G_FPS2 * std::sin(truth.pitch_deg * chart::DEG_TO_RAD);
    const double ands_err_deg = -25.0 * (ax_horiz_fps2 / G_FPS2) * std::sin(hdg_rad);
    const double unos_err_deg = -0.85 * truth.roll_deg * std::cos(hdg_rad);
    const double target_compass_deg = chart::wrap_360(true_mag_hdg + ands_err_deg + unos_err_deg);
    if (!compass_deg_.has_value()) {
        compass_deg_ = target_compass_deg;
    } else {
        const double diff = chart::wrap_180(target_compass_deg - *compass_deg_);
        compass_deg_ = chart::wrap_360(*compass_deg_ + (dt / (1.5 + dt)) * diff);
    }
    const double mag_compass_deg = chart::wrap_360(*compass_deg_ + gauss(0.25));

    // 5. Engine & Electrical Cockpit Gauges
    const double tach_rpm = std::max(0.0, engine.rpm + gauss(engine.rpm > 100.0 ? 4.0 : 0.0));
    const double oil_pressure_psi =
        std::max(0.0, engine.oil_pressure_psi + gauss(engine.oil_pressure_psi > 1.0 ? 0.4 : 0.0));
    const bool panel_powered = elec.bus_voltage_v >= 12.0;
    const double fuel_left_gal =
        panel_powered ? std::max(0.0, engine.fuel_left_gal + gauss(0.15)) : 0.0;
    const double fuel_right_gal =
        panel_powered ? std::max(0.0, engine.fuel_right_gal + gauss(0.15)) : 0.0;
    const double oil_temp_f = panel_powered ? (engine.oil_temp_f + gauss(0.5)) : 0.0;
    const double cht_f = panel_powered ? (engine.cht_f + gauss(1.0)) : 0.0;
    const double egt_f = panel_powered ? (engine.egt_f + gauss(2.0)) : 0.0;
    const double fuel_flow_gph =
        panel_powered ? std::max(0.0, engine.fuel_flow_gph + gauss(0.05)) : 0.0;
    const double engine_roughness_g =
        std::clamp(engine.roughness + gauss(engine.rpm > 100.0 ? 0.012 : 0.0), 0.0, 1.0);
    const bool bus_energized = elec.bus_voltage_v > 0.5;
    const double bus_voltage_v =
        std::max(0.0, elec.bus_voltage_v + gauss(bus_energized ? 0.05 : 0.0));
    const double ammeter_a = elec.battery_current_a + gauss(bus_energized ? 0.15 : 0.0);

    // 6. Retrofit Avionics Suite (10 Hz WAAS GPS, RadAlt, ILS, VOR/DME, ADS-B, FIS-B)
    const bool avionics_ok = elec.avionics_powered;
    gps_accum_s_ += dt;

    bool gps_valid = false;
    bool gps_waas_lpv_valid = false;
    bool rad_alt_valid = false;
    double rad_alt_ft = 0.0;
    bool out_ils_valid = false;
    bool out_ils_gs_valid = false;
    std::string out_ils_ident;
    double out_ils_loc = 0.0;
    double out_ils_gs = 0.0;
    bool out_vor_valid = false;
    std::string out_vor_ident;
    double out_vor_rad = 0.0;
    double out_vor_cdi = 0.0;
    chart::VorToFrom out_vor_tf = chart::VorToFrom::OFF;
    double out_dme_nm = 0.0;

    if (avionics_ok) {
        if (!faults.gps_failed) {
            if (!gps_initialized_ || gps_accum_s_ >= 0.10) {
                gps_accum_s_ = 0.0;
                gps_initialized_ = true;
                gps_lat_ = truth.lat_deg + gauss(1.35e-5);
                gps_lon_ = truth.lon_deg + gauss(1.6e-5);
                gps_alt_ft_ = truth.alt_msl_ft + gauss(2.5);
                gps_gs_kt_ = std::max(0.0, truth.groundspeed_kt + gauss(0.15));
                gps_track_deg_ = chart::wrap_360(truth.track_true_deg + gauss(0.4));
            }
            gps_valid = true;
            gps_waas_lpv_valid = !faults.waas_lpv_degraded;
        } else {
            gps_initialized_ = false;
        }
        rad_alt_valid = truth.alt_agl_ft <= 2500.0;
        rad_alt_ft = rad_alt_valid ? std::max(0.0, truth.alt_agl_ft + gauss(0.35)) : 0.0;
        out_ils_valid = nav.ils_valid;
        out_ils_gs_valid = nav.ils_valid && nav.ils_gs_valid;
        out_ils_ident = nav.ils_valid ? nav.ils_ident : "";
        out_ils_loc = nav.ils_valid ? std::clamp(nav.ils_loc_dots + gauss(0.02), -5.0, 5.0) : 0.0;
        out_ils_gs = out_ils_gs_valid ? std::clamp(nav.ils_gs_dots + gauss(0.02), -5.0, 5.0) : 0.0;
        out_vor_valid = nav.vor_valid;
        out_vor_ident = nav.vor_valid ? nav.vor_ident : "";
        out_vor_rad = nav.vor_valid ? chart::wrap_360(nav.vor_radial_deg + gauss(0.25)) : 0.0;
        out_vor_cdi = nav.vor_valid ? std::clamp(nav.vor_cdi_dots + gauss(0.04), -5.0, 5.0) : 0.0;
        out_vor_tf = nav.vor_valid ? nav.vor_to_from : chart::VorToFrom::OFF;
        out_dme_nm = nav.vor_valid ? std::max(0.0, nav.dme_nm + gauss(0.02)) : 0.0;
    } else {
        gps_initialized_ = false;
    }

    // Stall warning reed horn
    const double stall_horn_alpha_deg =
        12.5 - 3.0 * std::clamp(truth.airframe_ice_fraction, 0.0, 1.0);
    const bool stall_horn = (!truth.weight_on_wheels) && (truth.alpha_deg >= stall_horn_alpha_deg);

    // Sync instrument truth back for telemetry/examiner auditing
    truth.pitot_ice_fraction = pitot_ice_fraction_;
    truth.vacuum_inhg = vacuum_inhg_;
    truth.gyro_spin_fraction = gyro_spin_fraction_;
    truth.dg_precession_deg = dg_precession_deg_;

    InstrumentOutput out{};
    out.sim_time_s = truth.sim_time_s;
    out.ias_kt = ias_kt;
    out.altimeter_ft = altimeter_ft;
    out.vsi_fpm = vsi_fpm;
    out.attitude_pitch_deg = ai_pitch_deg;
    out.attitude_roll_deg = ai_roll_deg;
    out.dg_heading_deg = dg_heading_deg;
    out.vacuum_inhg = std::max(0.0, vacuum_inhg_ + gauss(0.03));
    out.turn_rate_dps = turn_rate_dps;
    out.slip_ball_norm = slip_ball_norm;
    out.turn_coord_powered = elec.turn_coord_powered;
    out.mag_compass_deg = mag_compass_deg;
    out.tach_rpm = tach_rpm;
    out.oil_pressure_psi = oil_pressure_psi;
    out.oil_temp_f = oil_temp_f;
    out.cht_f = cht_f;
    out.egt_f = egt_f;
    out.fuel_left_gal = fuel_left_gal;
    out.fuel_right_gal = fuel_right_gal;
    out.fuel_flow_gph = fuel_flow_gph;
    out.engine_roughness_g = engine_roughness_g;
    out.engine_audible_firing = engine.audible_firing;
    out.bus_voltage_v = bus_voltage_v;
    out.ammeter_a = ammeter_a;
    out.low_volts_annunciator = elec.low_volts_light;
    out.flaps_position_deg = elec.flaps_deg;
    out.oat_c = env.oat_c + gauss(0.1);
    out.avionics_powered = avionics_ok;
    out.gps_valid = gps_valid;
    out.gps_waas_lpv_valid = gps_waas_lpv_valid;
    out.gps_lat_deg = gps_valid ? gps_lat_ : 0.0;
    out.gps_lon_deg = gps_valid ? gps_lon_ : 0.0;
    out.gps_alt_msl_ft = gps_valid ? gps_alt_ft_ : 0.0;
    out.gps_groundspeed_kt = gps_valid ? gps_gs_kt_ : 0.0;
    out.gps_track_deg = gps_valid ? gps_track_deg_ : 0.0;
    out.radar_alt_valid = rad_alt_valid;
    out.radar_alt_agl_ft = rad_alt_ft;
    out.ils_valid = out_ils_valid;
    out.ils_gs_valid = out_ils_gs_valid;
    out.ils_ident = out_ils_ident;
    out.ils_loc_dots = out_ils_loc;
    out.ils_gs_dots = out_ils_gs;
    out.vor_valid = out_vor_valid;
    out.vor_ident = out_vor_ident;
    out.vor_radial_deg = out_vor_rad;
    out.vor_cdi_dots = out_vor_cdi;
    out.vor_to_from = out_vor_tf;
    out.dme_nm = out_dme_nm;
    if (avionics_ok) {
        out.adsb_targets = adsb_targets;
        out.fisb_metar = fisb_metar;
        out.fisb_regional_metars = fisb_regional_metars;
        out.fisb_nexrad_cells = fisb_nexrad_cells;
        out.radio_rx = radio_rx;
    }
    out.weight_on_wheels = truth.weight_on_wheels;
    out.stall_warning_horn = stall_horn;
    out.runway_in_sight = nav.runway_in_sight;

    // Populate TriplexAdahrsBus_t (3 independent solid-state ADAHRS channels)
    triplex_adahrs_bus_init(&out.adahrs_bus);
    const double rho_ratio = std::clamp(truth.air_density_slug_ft3 / RHO_SL_SLUG_FT3, 0.35, 1.25);
    const double base_tas_kt =
        pitot_is_blocked ? (ias_kt / std::sqrt(rho_ratio)) : truth.tas_kt;
    const double base_p_dps = truth.p_rad_s * chart::RAD_TO_DEG;
    const double base_q_dps = truth.q_rad_s * chart::RAD_TO_DEG;
    const double base_r_dps = truth.r_rad_s * chart::RAD_TO_DEG;

    constexpr double kProbeRainDroop[MAX_ADAHRS_CHANNELS] = {-0.80, -0.35, -0.15};
    for (std::size_t i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
        AdahrsChannel_t& ch = out.adahrs_bus.ch[i];
        const uint8_t ssm_ovr = faults.fcc_faults.adahrs_ssm_override[i];
        const uint8_t inj_nan = faults.fcc_faults.adahrs_inject_nan[i];
        const uint8_t ssm = (ssm_ovr <= ARINC_SSM_FW) ? ssm_ovr : static_cast<uint8_t>(ARINC_SSM_NO);

        const bool ch_blocked = faults.pitot_blocked || (adahrs_pitot_ice_[i] >= 0.85);
        double ch_total_psf = true_total_psf;
        if (ch_blocked) {
            if (!adahrs_trapped_pitot_psf_[i].has_value()) {
                adahrs_trapped_pitot_psf_[i] =
                    faults.pitot_blocked ? sensed_total_psf : true_total_psf;
            }
            ch_total_psf = adahrs_trapped_pitot_psf_[i].value_or(true_total_psf);
        } else {
            adahrs_trapped_pitot_psf_[i].reset();
        }
        const double ch_qc_psf = std::max(0.0, ch_total_psf - sensed_static_psf);
        const double ch_ias_fps = std::sqrt(2.0 * ch_qc_psf / RHO_SL_SLUG_FT3);
        const double ch_rain_droop =
            (ch_ias_fps > 15.0) ? (kProbeRainDroop[i] * rain_water_norm) : 0.0;
        const double ch_base_ias_kt =
            std::max(0.0, ch_ias_fps * FPS_TO_KT + ch_rain_droop);
        const double ch_base_tas_kt =
            ch_blocked ? (ch_base_ias_kt / std::sqrt(rho_ratio)) : base_tas_kt;

        const float ch_ias = (!ch_blocked && rain_water_norm <= 0.0)
                                 ? static_cast<float>(std::max(
                                       0.0, ias_kt + gauss(ias_fps > 5.0 ? 0.08 : 0.0)))
                                 : static_cast<float>(std::max(
                                       0.0,
                                       ch_base_ias_kt +
                                           gauss(ch_ias_fps > 5.0 ? (0.08 + 0.35 * rain_water_norm) : 0.0)));
        const float ch_tas = static_cast<float>(std::max(0.0, ch_base_tas_kt + gauss(0.10)));
        const float ch_alt = static_cast<float>(altimeter_ft + gauss(0.8));
        const float ch_vsi = static_cast<float>(vsi_fpm + gauss(1.5));
        const float ch_pit = static_cast<float>(std::clamp(truth.pitch_deg + gauss(0.05), -89.9, 89.9));
        const float ch_rol = static_cast<float>(chart::wrap_180(truth.roll_deg + gauss(0.05)));
        const float ch_hdg = static_cast<float>(chart::wrap_360(truth.heading_true_deg + gauss(0.08)));
        const float ch_q = static_cast<float>(base_q_dps + gauss(0.05));
        const float ch_p = static_cast<float>(base_p_dps + gauss(0.05));
        const float ch_r = static_cast<float>(base_r_dps + gauss(0.05));
        const float ch_nz = static_cast<float>(truth.load_factor_g + gauss(0.008));
        const float ch_ball = static_cast<float>(std::clamp(slip_ball_ + gauss(slip_ball_sigma), -1.0, 1.0));
        const float ch_alpha = static_cast<float>(truth.alpha_deg + gauss(0.05));
        const float ch_oat = static_cast<float>(env.oat_c + gauss(0.05));

        set_sig(ch.ias_kt, ch_ias, 0206u, ssm);
        set_sig(ch.tas_kt, ch_tas, 0210u, ssm);
        set_sig(ch.alt_msl_ft, ch_alt, 0203u, ssm);
        set_sig(ch.vsi_fpm, ch_vsi, 0212u, ssm);
        set_sig(ch.pitch_deg, ch_pit, 0324u, ssm);
        set_sig(ch.roll_deg, ch_rol, 0325u, ssm);
        set_sig(ch.heading_true_deg, ch_hdg, 0314u, ssm);
        set_sig(ch.pitch_rate_dps, ch_q, 0326u, ssm);
        set_sig(ch.roll_rate_dps, ch_p, 0327u, ssm);
        set_sig(ch.yaw_rate_dps, ch_r, 0330u, ssm);
        set_sig(ch.normal_g, ch_nz, 0333u, ssm);
        set_sig(ch.slip_ball_norm, ch_ball, 0334u, ssm);
        set_sig(ch.alpha_deg, ch_alpha, 0241u, ssm);
        set_sig(ch.oat_c, ch_oat, 0213u, ssm);
        ch.channel_healthy = (inj_nan == 0u && ssm == ARINC_SSM_NO) ? 1u : 0u;

        if (inj_nan != 0u) {
            const float qnan = std::numeric_limits<float>::quiet_NaN();
            ch.ias_kt.value = qnan;
            ch.alt_msl_ft.value = qnan;
            ch.pitch_deg.value = qnan;
            ch.roll_deg.value = qnan;
            ch.ias_kt.ssm = ARINC_SSM_FW;
            ch.alt_msl_ft.ssm = ARINC_SSM_FW;
            ch.pitch_deg.ssm = ARINC_SSM_FW;
            ch.roll_deg.ssm = ARINC_SSM_FW;
        }
    }

    set_sig(out.adahrs_bus.gps_lat_deg, static_cast<float>(out.gps_lat_deg), 0110u,
            gps_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.gps_lon_deg, static_cast<float>(out.gps_lon_deg), 0111u,
            gps_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.gps_alt_msl_ft, static_cast<float>(out.gps_alt_msl_ft), 0076u,
            gps_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.gps_gs_kt, static_cast<float>(out.gps_groundspeed_kt), 0112u,
            gps_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.gps_track_deg, static_cast<float>(out.gps_track_deg), 0113u,
            gps_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.radar_alt_agl_ft, static_cast<float>(out.radar_alt_agl_ft), 0164u,
            rad_alt_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.ils_loc_dots, static_cast<float>(out.ils_loc_dots), 0173u,
            out_ils_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.ils_gs_dots, static_cast<float>(out.ils_gs_dots), 0174u,
            out_ils_gs_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.vor_cdi_dots, static_cast<float>(out.vor_cdi_dots), 0222u,
            out_vor_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.dme_nm, static_cast<float>(out.dme_nm), 0202u,
            out_vor_valid ? ARINC_SSM_NO : ARINC_SSM_NCD);
    set_sig(out.adahrs_bus.bus_voltage_v, static_cast<float>(out.bus_voltage_v), 0270u, ARINC_SSM_NO);
    set_sig(out.adahrs_bus.flaps_pos_deg, static_cast<float>(out.flaps_position_deg), 0137u, ARINC_SSM_NO);
    set_sig(out.adahrs_bus.rpm, static_cast<float>(out.tach_rpm), 0271u, ARINC_SSM_NO);

    // Zero-cheat accelerometer-derived severe turbulence monitor (high-pass normal-G RMS)
    const double eff_dt = std::max(dt, 1e-4);
    nz_lpf_ += (eff_dt / (0.85 + eff_dt)) * (truth.load_factor_g - nz_lpf_);
    const double dg_exc = std::abs(truth.load_factor_g - nz_lpf_);
    const double dg2 = dg_exc * dg_exc;
    const double tau_var = (dg2 > nz_gust_var_) ? 1.2 : 3.5;
    nz_gust_var_ += (eff_dt / (tau_var + eff_dt)) * (dg2 - nz_gust_var_);
    const double nz_g_rms = std::sqrt(std::max(0.0, nz_gust_var_));
    if (truth.weight_on_wheels) {
        severe_turb_latched_ = false;
        nz_gust_var_ *= 0.85;
    } else if (!severe_turb_latched_) {
        if (nz_g_rms >= 0.34) {
            severe_turb_latched_ = true;
        }
    } else if (nz_g_rms < 0.20) {
        severe_turb_latched_ = false;
    }

    uint32_t disc = 0u;
    if (truth.weight_on_wheels) { disc |= ADAHRS_DISC_WOW; }
    if (stall_horn) { disc |= ADAHRS_DISC_STALL_HORN; }
    if (elec.starter_engaged) { disc |= ADAHRS_DISC_STARTER_CRANK; }
    if (avionics_ok) { disc |= ADAHRS_DISC_AVIONICS_PWR; }
    if (gps_valid) { disc |= ADAHRS_DISC_GPS_VALID; }
    if (gps_waas_lpv_valid) { disc |= ADAHRS_DISC_WAAS_LPV; }
    if (out_ils_valid) { disc |= ADAHRS_DISC_ILS_VALID; }
    if (out_ils_gs_valid) { disc |= ADAHRS_DISC_ILS_GS_VALID; }
    if (out_vor_valid) { disc |= ADAHRS_DISC_VOR_VALID; }
    if (rad_alt_valid) { disc |= ADAHRS_DISC_RADALT_VALID; }
    if (vacuum_inhg_ >= 3.5 && gyro_spin_fraction_ >= 0.70) { disc |= ADAHRS_DISC_VAC_OK; }
    if (faults.flaps_inoperable) { disc |= ADAHRS_DISC_FLAPS_INOP; }
    if (!engine.audible_firing && engine.rpm >= 350.0 && !truth.weight_on_wheels) {
        disc |= ADAHRS_DISC_PROP_WINDMILLING;
    }
    if (!truth.weight_on_wheels &&
        (truth.airframe_ice_fraction >= 0.10 ||
         (pitot_ice_fraction_ >= 0.35 && env.oat_c <= 2.0))) {
        disc |= ADAHRS_DISC_ICE_SUSPECTED;
    }
    if (severe_turb_latched_) {
        disc |= ADAHRS_DISC_SEVERE_TURB;
    }
    out.adahrs_bus.discrete_flags = disc;
    out.adahrs_bus.weight_scale_factor = static_cast<float>(weight_scale_factor);

    return out;
}

}  // namespace leftseat::sim
