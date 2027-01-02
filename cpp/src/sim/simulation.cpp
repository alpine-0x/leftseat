#include "leftseat/sim/simulation.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace leftseat::sim {

C172PSimulation::C172PSimulation(
    const EnvironmentState* env_in,
    const FaultConfig* faults_in,
    std::uint64_t seed,
    double noise_scale,
    bool warm_start,
    double fuel_left_gal,
    double fuel_right_gal,
    WorldModel* world,
    const std::string& parking_node_id,
    std::optional<double> lat_deg,
    std::optional<double> lon_deg,
    std::optional<double> heading_true_deg,
    AtcEngine* atc,
    TrafficManager* traffic,
    const chart::WeightAndBalanceConfig* weight_balance,
    const std::filesystem::path& aircraft_root_dir)
    : world_(world),
      atc_(atc),
      traffic_(atc ? &atc->traffic : traffic),
      weight_balance_(weight_balance ? *weight_balance : chart::WeightAndBalanceConfig{}),
      faults_(faults_in ? *faults_in : FaultConfig{}),
      jsb_(physics_dt_, aircraft_root_dir),
      electrical_(faults_.battery_initial_soc, 0.0, env_in ? env_in->oat_c : (world ? world->oat_c : 15.0)),
      engine_(fuel_left_gal, fuel_right_gal, env_in ? env_in->oat_c : (world ? world->oat_c : 15.0)),
      instruments_(seed, noise_scale) {
    if (env_in) {
        env_ = *env_in;
    } else if (world_) {
        env_ = world_->sample_env(0.0, 0.0);
    }
    cockpit_actuator_bus_cold_and_dark(&actuators_);
    truth_.env = env_;

    double init_lat = lat_deg.value_or(37.4611);
    double init_lon = lon_deg.value_or(-122.1150);
    double init_hdg = heading_true_deg.value_or(310.0);
    if (world_ && !parking_node_id.empty()) {
        const auto& nodes = world_->primary_airport().nodes;
        auto nit = nodes.find(parking_node_id);
        if (nit != nodes.end()) {
            init_lat = nit->second.lat_deg;
            init_lon = nit->second.lon_deg;
            if (const auto hdg_opt = nit->second.heading_deg; hdg_opt.has_value()) {
                init_hdg = *hdg_opt;
            }
        }
    }

    reset(
        &env_,
        &faults_,
        seed,
        warm_start,
        fuel_left_gal,
        fuel_right_gal,
        init_lat,
        init_lon,
        init_hdg,
        &weight_balance_);
}

void C172PSimulation::set_airframe_ice_fraction(double v) noexcept {
    airframe_ice_fraction_ = std::clamp(v, 0.0, 1.0);
    truth_.airframe_ice_fraction = airframe_ice_fraction_;
}

double C172PSimulation::weight_scale_factor() const noexcept {
    const auto rep = weight_balance_.evaluate(engine_.last_output().fuel_left_gal,
                                              engine_.last_output().fuel_right_gal);
    return rep.speed_scale_factor;
}

std::optional<FisbMetar> C172PSimulation::current_metar() {
    if (!world_) {
        return std::nullopt;
    }
    const double t = truth_.sim_time_s;
    if (!metar_cached_.has_value() || std::abs(t - metar_cache_t_) >= 1.0) {
        metar_cache_t_ = t;
        metar_cached_ = world_->metar(std::nullopt, truth_.lat_deg, truth_.lon_deg, t);
    }
    return metar_cached_;
}

const std::vector<FisbMetar>& C172PSimulation::current_regional_metars() {
    if (!world_) {
        regional_metars_cached_.clear();
        return regional_metars_cached_;
    }
    const double t = truth_.sim_time_s;
    if (regional_metars_cache_t_ < -10.0 || std::abs(t - regional_metars_cache_t_) >= 10.0) {
        regional_metars_cache_t_ = t;
        regional_metars_cached_.clear();
        constexpr double kFisbRangeM = 95.0 * chart::M_PER_NM;
        for (const auto& [icao, ap] : world_->airports()) {
            if (chart::distance_m(
                    truth_.lat_deg, truth_.lon_deg, ap.ref_lat_deg, ap.ref_lon_deg) <=
                kFisbRangeM) {
                regional_metars_cached_.push_back(
                    world_->metar(icao, truth_.lat_deg, truth_.lon_deg, t));
            }
        }
    }
    return regional_metars_cached_;
}

const std::vector<FisbNexradCell>& C172PSimulation::current_nexrad() {
    if (!world_) {
        nexrad_cached_.clear();
        return nexrad_cached_;
    }
    const double t = truth_.sim_time_s;
    if (nexrad_cache_t_ < -10.0 || std::abs(t - nexrad_cache_t_) >= 10.0) {
        nexrad_cache_t_ = t;
        nexrad_cached_ = world_->sample_fisb_nexrad(t);
    }
    return nexrad_cached_;
}

void C172PSimulation::step_atc_and_nav(
    double dt,
    bool avionics_powered,
    std::vector<LsfbAdsbEntry_t>& out_adsb,
    std::vector<chart::RadioMessage>& out_radio_rx,
    NavAidInputs& out_nav) {
    std::vector<LsfbAdsbEntry_t> traffic_targets;
    if (atc_) {
        auto [tgts, rx] = atc_->step(
            dt,
            truth_.sim_time_s,
            truth_,
            static_cast<double>(actuators_.com_freq_mhz),
            avionics_powered,
            pending_radio_tx_);
        traffic_targets = std::move(tgts);
        out_radio_rx = std::move(rx);
    } else if (traffic_) {
        const PlayerTrafficPos ppos{
            truth_.lat_deg,
            truth_.lon_deg,
            truth_.alt_msl_ft,
            truth_.heading_true_deg,
            truth_.weight_on_wheels,
        };
        auto [tgts, msgs] = traffic_->step(dt, truth_.sim_time_s, ppos);
        (void)msgs;
        traffic_targets = std::move(tgts);
    }
    pending_radio_tx_.reset();

    out_adsb = adsb_targets;
    out_adsb.insert(out_adsb.end(), traffic_targets.begin(), traffic_targets.end());
    last_radio_rx_ = out_radio_rx;

    if (world_) {
        out_nav.runway_in_sight = world_->compute_runway_in_sight(
            truth_.lat_deg,
            truth_.lon_deg,
            truth_.alt_msl_ft,
            truth_.heading_true_deg,
            env_,
            truth_.weight_on_wheels);
    }
    if (avionics_powered && world_) {
        const auto [ils_rd, vor_rd] = world_->sample_nav_aids(
            truth_.lat_deg,
            truth_.lon_deg,
            truth_.alt_msl_ft,
            static_cast<double>(actuators_.nav_freq_mhz),
            static_cast<double>(actuators_.obs_deg));
        out_nav.ils_valid = ils_rd.valid;
        out_nav.ils_gs_valid = ils_rd.gs_valid;
        out_nav.ils_ident = ils_rd.ident;
        out_nav.ils_loc_dots = ils_rd.loc_dots;
        out_nav.ils_gs_dots = ils_rd.gs_dots;
        out_nav.vor_valid = vor_rd.valid;
        out_nav.vor_ident = vor_rd.ident;
        out_nav.vor_radial_deg = vor_rd.radial_mag_deg;
        out_nav.vor_cdi_dots = vor_rd.cdi_dots;
        out_nav.vor_to_from = vor_rd.to_from;
        out_nav.dme_nm = vor_rd.dme_nm;
    }
}

std::optional<double> C172PSimulation::effective_trim_override() {
    if (!faults_.elevator_trim_stuck) {
        latched_stuck_trim_.reset();
        return std::nullopt;
    }
    if (faults_.stuck_elevator_trim_value.has_value()) {
        return faults_.stuck_elevator_trim_value;
    }
    if (!latched_stuck_trim_.has_value()) {
        latched_stuck_trim_ = static_cast<double>(actuators_.elevator_trim);
    }
    return latched_stuck_trim_;
}

void C172PSimulation::step_airframe_icing(double dt) noexcept {
    double accretion = 0.0;
    if (!truth_.weight_on_wheels && env_.visible_moisture &&
        (-20.0 <= env_.oat_c && env_.oat_c <= 0.5)) {
        if (env_.precip_type == PrecipType::FREEZING_RAIN) {
            const double z = (env_.oat_c + 2.5) / 5.5;
            const double f_glaze = std::max(0.45, std::exp(-0.5 * z * z));
            const double r = std::clamp(env_.precip_rate_norm, 0.25, 1.0);
            accretion += (2.6 * 0.0015) * r * f_glaze;
        } else if (env_.precip_type == PrecipType::SNOW || env_.precip_type == PrecipType::SLEET) {
            if (env_.oat_c >= -8.0) {
                const double z = (env_.oat_c + 1.5) / 3.2;
                const double f_wet_snow = std::exp(-0.5 * z * z);
                const double r = std::clamp(env_.precip_rate_norm, 0.20, 1.0);
                accretion += (0.8 * 0.0043) * r * f_wet_snow;
            }
        } else {
            const double z = (env_.oat_c + 6.0) / 5.5;
            const double f_slw = std::exp(-0.5 * z * z);
            const bool has_precip =
                (env_.precip_type != PrecipType::NONE && env_.precip_rate_norm > 0.05);
            const double lwc_rate =
                has_precip
                    ? (0.0018 + 0.0025 * std::clamp(env_.precip_rate_norm, 0.0, 1.0))
                    : 0.0012;
            accretion += lwc_rate * f_slw;
        }
    }
    if (faults_.force_airframe_icing_rate > 0.0 && !truth_.weight_on_wheels && env_.oat_c <= 0.5) {
        accretion += faults_.force_airframe_icing_rate;
    }
    double melt = 0.0;
    if (env_.oat_c > 1.0 && airframe_ice_fraction_ > 0.0) {
        melt = 0.0038 * (env_.oat_c - 1.0);
    }
    airframe_ice_fraction_ = std::clamp(airframe_ice_fraction_ + (accretion - melt) * dt, 0.0, 1.0);
}

void C172PSimulation::sync_subsystem_truth() {
    const auto& e = electrical_.last_output();
    const auto& g = engine_.last_output();
    auto& t = truth_;
    t.battery_soc = e.battery_soc;
    t.bus_voltage_v = e.bus_voltage_v;
    t.alternator_current_a = e.alternator_current_a;
    t.total_load_a = e.total_load_a;
    t.battery_current_a = e.battery_current_a;
    t.starter_engaged = e.starter_engaged;
    t.avionics_powered = e.avionics_powered;
    t.avionics_on_during_crank_events = e.avionics_on_during_crank_events;
    t.overvoltage_relay_tripped = e.overvoltage_relay_tripped;
    t.low_volts_light = e.low_volts_light;
    t.flaps_deg = e.flaps_deg;

    t.engine_running = g.running;
    t.rpm = g.rpm;
    t.bhp = g.bhp;
    t.thrust_lbs = g.thrust_lbs;
    t.fuel_left_gal = g.fuel_left_gal;
    t.fuel_right_gal = g.fuel_right_gal;
    t.fuel_flow_gph = g.fuel_flow_gph;
    t.fuel_starved = g.fuel_starved;
    t.primer_fuel_mass_g = g.primer_fuel_mass_g;
    t.cylinders_flooded = g.cylinders_flooded;
    t.carb_ice_fraction = g.carb_ice_fraction;
    t.carb_throat_temp_c = g.carb_throat_temp_c;
    t.fouling_left = g.fouling_left;
    t.fouling_right = g.fouling_right;
    t.oil_pressure_psi = g.oil_pressure_psi;
    t.oil_temp_f = g.oil_temp_f;
    t.cht_f = g.cht_f;
    t.egt_f = g.egt_f;
    t.roughness = g.roughness;
    t.prop_windmilling = g.prop_windmilling;
    t.prop_drag_lbs = g.prop_drag_lbs;
    t.airframe_ice_fraction = airframe_ice_fraction_;
    t.baggage_lbs = std::max(0.0, weight_balance_.baggage_lbs);
}

InstrumentOutput C172PSimulation::reset(
    const EnvironmentState* env_in,
    const FaultConfig* faults_in,
    std::optional<std::uint64_t> seed,
    bool warm_start,
    double fuel_left_gal,
    double fuel_right_gal,
    double lat_deg,
    double lon_deg,
    double heading_true_deg,
    const chart::WeightAndBalanceConfig* weight_balance) {
    if (weight_balance) {
        weight_balance_ = *weight_balance;
    }
    if (env_in) {
        env_ = *env_in;
    } else if (world_) {
        env_ = world_->sample_env(0.0, 0.0, lat_deg, lon_deg);
    }
    invalidate_metar_cache();
    latched_stuck_trim_.reset();
    pending_radio_tx_.reset();
    if (faults_in) {
        faults_ = *faults_in;
    }
    if (faults_.force_surface_contamination.has_value()) {
        env_.surface_contamination = *faults_.force_surface_contamination;
        env_.runway_rcc = chart::surface_contamination_rcc(env_.surface_contamination);
    }
    airframe_ice_fraction_ = std::clamp(faults_.initial_airframe_ice, 0.0, 1.0);

    cockpit_actuator_bus_cold_and_dark(&actuators_);
    electrical_.reset(faults_.battery_initial_soc, 0.0, env_.oat_c);
    engine_.reset(fuel_left_gal, fuel_right_gal, env_.oat_c, &faults_, warm_start);

    const bool has_wind =
        (std::abs(env_.wind_north_fps) > 1.0 || std::abs(env_.wind_east_fps) > 1.0);
    truth_ = jsb_.reset_parked(
        lat_deg,
        lon_deg,
        env_.field_elevation_ft,
        heading_true_deg,
        &env_,
        fuel_left_gal,
        fuel_right_gal,
        has_wind ? 1.5 : 0.5,
        &weight_balance_,
        airframe_ice_fraction_);
    const double mag_hdg = chart::wrap_360(truth_.heading_true_deg - env_.mag_variation_deg);
    instruments_.reset(seed, mag_hdg);

    sync_subsystem_truth();
    sensors_ = instruments_.step(
        physics_dt_,
        truth_,
        actuators_,
        electrical_.last_output(),
        engine_.last_output(),
        env_,
        faults_,
        adsb_targets,
        current_metar(),
        NavAidInputs{},
        {},
        weight_scale_factor(),
        current_nexrad(),
        current_regional_metars());
    return sensors_;
}

InstrumentOutput C172PSimulation::reset_airborne(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double ias_kt,
    double heading_true_deg,
    double pitch_deg,
    double roll_deg,
    double flaps_deg,
    double throttle,
    std::optional<std::uint64_t> seed,
    double fuel_left_gal,
    double fuel_right_gal,
    const chart::WeightAndBalanceConfig* weight_balance) {
    if (weight_balance) {
        weight_balance_ = *weight_balance;
    }
    if (world_) {
        const double terr_ft = world_->terrain_elevation_ft(lat_deg, lon_deg);
        env_ = world_->sample_env(
            0.0, std::max(0.0, alt_msl_ft - terr_ft), lat_deg, lon_deg, alt_msl_ft, ias_kt);
    }
    if (faults_.force_surface_contamination.has_value()) {
        env_.surface_contamination = *faults_.force_surface_contamination;
        env_.runway_rcc = chart::surface_contamination_rcc(env_.surface_contamination);
    }
    airframe_ice_fraction_ = std::clamp(faults_.initial_airframe_ice, 0.0, 1.0);
    invalidate_metar_cache();
    latched_stuck_trim_.reset();
    pending_radio_tx_.reset();

    cockpit_actuator_bus_cold_and_dark(&actuators_);
    actuators_.parking_brake = 0u;
    actuators_.flaps_detent_deg = static_cast<uint8_t>(std::llround(flaps_deg));
    actuators_.throttle = static_cast<float>(throttle);
    actuators_.mixture = 1.0f;
    actuators_.carb_heat = 0u;
    actuators_.fuel_selector = static_cast<uint8_t>(FUEL_SEL_BOTH);
    actuators_.magneto_switch = static_cast<uint8_t>(MAG_BOTH);
    actuators_.master_bat = 1u;
    actuators_.master_alt = 1u;
    actuators_.avionics_master = 1u;
    actuators_.beacon_light = 1u;
    actuators_.nav_lights = 1u;
    actuators_.strobe_lights = 1u;
    actuators_.kollsman_inhg = static_cast<float>(env_.static_pressure_inhg);

    electrical_.reset(faults_.battery_initial_soc, flaps_deg, env_.oat_c);
    engine_.reset(fuel_left_gal, fuel_right_gal, env_.oat_c, &faults_, true);
    engine_.set_airborne_warm_state(throttle);

    truth_ = jsb_.reset_airborne(
        lat_deg,
        lon_deg,
        alt_msl_ft,
        ias_kt,
        heading_true_deg,
        pitch_deg,
        roll_deg,
        flaps_deg,
        throttle,
        env_.field_elevation_ft,
        &env_,
        fuel_left_gal,
        fuel_right_gal,
        &weight_balance_,
        airframe_ice_fraction_);
    const double mag_hdg = chart::wrap_360(truth_.heading_true_deg - env_.mag_variation_deg);
    instruments_.reset(seed, mag_hdg);
    instruments_.set_airborne_warm_state();

    const auto elec_out = electrical_.step(physics_dt_, actuators_, engine_.rpm(), faults_, env_.oat_c);
    const auto eng_out = engine_.step(
        physics_dt_,
        actuators_,
        elec_out,
        env_,
        faults_,
        truth_.tas_kt,
        truth_.air_density_slug_ft3,
        0.0);
    sync_subsystem_truth();
    sensors_ = instruments_.step(
        physics_dt_,
        truth_,
        actuators_,
        elec_out,
        eng_out,
        env_,
        faults_,
        adsb_targets,
        current_metar(),
        NavAidInputs{},
        {},
        weight_scale_factor(),
        current_nexrad(),
        current_regional_metars());
    return sensors_;
}

InstrumentOutput C172PSimulation::step_physics(
    const CockpitActuatorBus_t* actuators_in,
    const std::optional<chart::RadioMessage>& radio_tx,
    bool update_world_wind,
    bool update_instruments,
    std::optional<double> instrument_dt,
    bool clamp_actuators,
    bool read_full_truth) {
    if (actuators_in) {
        actuators_ = *actuators_in;
    }
    if (radio_tx.has_value()) {
        pending_radio_tx_ = radio_tx;
    }
    if (clamp_actuators) {
        cockpit_actuator_bus_clamp(&actuators_);
    }

    if (update_world_wind && world_) {
        env_ = world_->sample_env(
            jsb_.sim_time_s(),
            truth_.alt_agl_ft,
            truth_.lat_deg,
            truth_.lon_deg,
            truth_.alt_msl_ft,
            truth_.tas_kt);
    }
    if (faults_.force_surface_contamination.has_value()) {
        env_.surface_contamination = *faults_.force_surface_contamination;
        env_.runway_rcc = chart::surface_contamination_rcc(env_.surface_contamination);
    }
    step_airframe_icing(physics_dt_);

    const auto elec_out = electrical_.step(physics_dt_, actuators_, engine_.rpm(), faults_, env_.oat_c);
    const auto eng_out = engine_.step(
        physics_dt_,
        actuators_,
        elec_out,
        env_,
        faults_,
        truth_.tas_kt,
        truth_.air_density_slug_ft3,
        instruments_.physical_slip_ball_norm());

    const auto new_truth = jsb_.step(
        actuators_,
        elec_out,
        eng_out,
        env_,
        read_full_truth,
        effective_trim_override(),
        airframe_ice_fraction_);
    if (new_truth.has_value()) {
        truth_ = *new_truth;
        sync_subsystem_truth();
    }
    if (update_instruments) {
        const double eff_dt = instrument_dt.value_or(physics_dt_);
        std::vector<LsfbAdsbEntry_t> all_adsb;
        std::vector<chart::RadioMessage> rx;
        NavAidInputs nav;
        step_atc_and_nav(eff_dt, elec_out.avionics_powered, all_adsb, rx, nav);
        sensors_ = instruments_.step(
            eff_dt,
            truth_,
            actuators_,
            elec_out,
            eng_out,
            env_,
            faults_,
            all_adsb,
            current_metar(),
            nav,
            rx,
            weight_scale_factor(),
            current_nexrad());
    }
    return sensors_;
}

InstrumentOutput C172PSimulation::step_pilot_tick(
    const CockpitActuatorBus_t& actuators_in,
    const std::optional<chart::RadioMessage>& radio_tx,
    CheckrideExaminer* examiner,
    const std::string& pilot_phase,
    const FccAuditSnapshot* fcc_audit) {
    actuators_ = actuators_in;
    cockpit_actuator_bus_clamp(&actuators_);
    if (radio_tx.has_value()) {
        pending_radio_tx_ = radio_tx;
    }

    if (world_) {
        env_ = world_->sample_env(
            jsb_.sim_time_s(),
            truth_.alt_agl_ft,
            truth_.lat_deg,
            truth_.lon_deg,
            truth_.alt_msl_ft,
            truth_.tas_kt);
    }
    if (faults_.force_surface_contamination.has_value()) {
        env_.surface_contamination = *faults_.force_surface_contamination;
        env_.runway_rcc = chart::surface_contamination_rcc(env_.surface_contamination);
    }
    step_airframe_icing(pilot_dt_);

    const auto elec_out = electrical_.step(pilot_dt_, actuators_, engine_.rpm(), faults_, env_.oat_c);
    const auto eng_out = engine_.step(
        pilot_dt_,
        actuators_,
        elec_out,
        env_,
        faults_,
        truth_.tas_kt,
        truth_.air_density_slug_ft3,
        instruments_.physical_slip_ball_norm());

    const auto trim_ovr = effective_trim_override();
    constexpr int last_idx = SUBSTEPS_PER_PILOT_TICK - 1;
    for (int substep = 0; substep < SUBSTEPS_PER_PILOT_TICK; ++substep) {
        const bool is_last = (substep == last_idx);
        const auto new_truth = jsb_.step(
            actuators_,
            elec_out,
            eng_out,
            env_,
            is_last,
            trim_ovr,
            airframe_ice_fraction_);
        if (new_truth.has_value()) {
            truth_ = *new_truth;
            sync_subsystem_truth();
        }
    }

    std::vector<LsfbAdsbEntry_t> all_adsb;
    std::vector<chart::RadioMessage> rx;
    NavAidInputs nav;
    step_atc_and_nav(pilot_dt_, elec_out.avionics_powered, all_adsb, rx, nav);
    sensors_ = instruments_.step(
        pilot_dt_,
        truth_,
        actuators_,
        elec_out,
        eng_out,
        env_,
        faults_,
        all_adsb,
        current_metar(),
        nav,
        rx,
        weight_scale_factor(),
        current_nexrad(),
        current_regional_metars());

    if (examiner) {
        examiner->update(
            truth_,
            actuators_,
            pilot_dt_,
            pilot_phase,
            fcc_audit,
            &faults_.fcc_faults);
    }
    return sensors_;
}

SimulationRunResult C172PSimulation::run_headless(
    const PilotStepFn& pilot_step_fn,
    double max_sim_seconds,
    CheckrideExaminer* examiner) {
    const auto t_wall_start = std::chrono::steady_clock::now();
    const double t_sim_start = truth_.sim_time_s;
    const int max_pilot_steps = static_cast<int>(std::llround(max_sim_seconds * PILOT_HZ));
    int steps_done = 0;

    if (examiner) {
        examiner->update(truth_, actuators_, 0.0, "");
    }

    for (int i = 0; i < max_pilot_steps; ++i) {
        const PilotStepResult res = pilot_step_fn(sensors_, faults_.fcc_faults, pilot_dt_);
        step_pilot_tick(
            res.actuators,
            res.radio_tx,
            examiner,
            res.pilot_phase,
            res.fcc_audit.available ? &res.fcc_audit : nullptr);
        ++steps_done;
        if (res.done) {
            break;
        }
    }

    const auto t_wall_end = std::chrono::steady_clock::now();
    const double wall_s = std::max(
        1e-6, std::chrono::duration<double>(t_wall_end - t_wall_start).count());
    const double sim_elapsed_s = truth_.sim_time_s - t_sim_start;

    return SimulationRunResult{
        sim_elapsed_s,
        wall_s,
        sim_elapsed_s / wall_s,
        steps_done,
        truth_,
        sensors_,
    };
}

}  // namespace leftseat::sim
