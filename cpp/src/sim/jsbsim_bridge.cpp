#include "leftseat/sim/jsbsim_bridge.hpp"

#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#endif
#include "FGFDMExec.h"
#include "input_output/FGPropertyManager.h"
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic pop
#endif

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace leftseat::sim {

namespace {

constexpr double FPS_TO_KT = 0.5924838;
constexpr double LBS_PER_GAL_AVGAS = 6.0;
constexpr double PSF_PER_INHG = 70.7262;

std::filesystem::path resolve_aircraft_root(const std::filesystem::path& requested) {
    namespace fs = std::filesystem;
    if (!requested.empty() && fs::exists(requested / "c172p" / "c172p.xml")) {
        return requested;
    }
    const std::array<fs::path, 5> candidates = {
        fs::path("data/aircraft"),
        fs::path("../data/aircraft"),
        fs::path("../../data/aircraft"),
        fs::path("../../../data/aircraft"),
        fs::path("/data/aircraft"),
    };
    for (const auto& cand : candidates) {
        if (fs::exists(cand / "c172p" / "c172p.xml")) {
            return cand;
        }
    }
    return requested.empty() ? fs::path("data/aircraft") : requested;
}

SGPropertyNode* require_node(JSBSim::FGPropertyManager* pm, const char* path) {
    SGPropertyNode* node = pm->GetNode(path, true);
    if (!node) {
        throw std::runtime_error(std::string("Missing JSBSim property node: ") + path);
    }
    return node;
}

double liquid_rain_aero_rate(const EnvironmentState& env) noexcept {
    const double r = std::clamp(env.precip_rate_norm, 0.0, 1.0);
    switch (env.precip_type) {
        case PrecipType::DRIZZLE:
            return 0.25 * r;
        case PrecipType::RAIN:
        case PrecipType::HEAVY_RAIN:
        case PrecipType::FREEZING_RAIN:
        case PrecipType::THUNDERSTORM_HAIL:
            return r;
        case PrecipType::NONE:
        case PrecipType::SNOW:
        case PrecipType::SLEET:
            return 0.0;
    }
    return 0.0;
}

}  // namespace

JSBSimBridge::JSBSimBridge(
    double dt, const std::filesystem::path& aircraft_root_dir)
    : dt_(dt) {
    const std::filesystem::path root = resolve_aircraft_root(aircraft_root_dir);
    const std::filesystem::path engine_dir = root / "engine";

    fdm_ = std::make_unique<JSBSim::FGFDMExec>();
    fdm_->SetDebugLevel(0);
    const SGPath ac_path(root.string());
    const SGPath eng_path(engine_dir.string());
    const SGPath sys_path(root.string());
    if (!fdm_->LoadModel(ac_path, eng_path, sys_path, "c172p", true)) {
        throw std::runtime_error(
            "Failed to load JSBSim 'c172p' aircraft model from " + root.string());
    }
    fdm_->Setdt(dt_);

    auto pm = fdm_->GetPropertyManager();
    n_ail_ = require_node(pm.get(), "fcs/aileron-cmd-norm");
    n_ele_ = require_node(pm.get(), "fcs/elevator-cmd-norm");
    n_trim_ = require_node(pm.get(), "fcs/pitch-trim-cmd-norm");
    n_rud_ = require_node(pm.get(), "fcs/rudder-cmd-norm");
    n_steer_ = require_node(pm.get(), "fcs/steer-cmd-norm");
    n_flap_ = require_node(pm.get(), "fcs/flap-cmd-norm");
    n_lbrk_ = require_node(pm.get(), "fcs/left-brake-cmd-norm");
    n_rbrk_ = require_node(pm.get(), "fcs/right-brake-cmd-norm");
    n_thr_ = require_node(pm.get(), "fcs/throttle-cmd-norm");
    n_mix_ = require_node(pm.get(), "fcs/mixture-cmd-norm");
    n_mag_ = require_node(pm.get(), "propulsion/magneto_cmd");
    n_set_run_all_ = require_node(pm.get(), "propulsion/set-running");
    n_set_run_0_ = require_node(pm.get(), "propulsion/engine/set-running");
    n_tank0_ = require_node(pm.get(), "propulsion/tank/contents-lbs");
    n_tank1_ = require_node(pm.get(), "propulsion/tank[1]/contents-lbs");

    n_terr_ = require_node(pm.get(), "position/terrain-elevation-asl-ft");
    n_psl_ = require_node(pm.get(), "atmosphere/P-sl-psf");
    n_dt_sl_ = require_node(pm.get(), "atmosphere/SL-graded-delta-T");
    n_wn_ = require_node(pm.get(), "atmosphere/wind-north-fps");
    n_we_ = require_node(pm.get(), "atmosphere/wind-east-fps");
    n_wd_ = require_node(pm.get(), "atmosphere/wind-down-fps");

    n_lat_ = require_node(pm.get(), "position/lat-geod-deg");
    n_lon_ = require_node(pm.get(), "position/long-gc-deg");
    n_hsl_ = require_node(pm.get(), "position/h-sl-ft");
    n_hagl_ = require_node(pm.get(), "position/h-agl-ft");
    n_psi_ = require_node(pm.get(), "attitude/psi-deg");
    n_theta_ = require_node(pm.get(), "attitude/theta-deg");
    n_phi_ = require_node(pm.get(), "attitude/phi-deg");
    n_vtrue_ = require_node(pm.get(), "velocities/vtrue-kts");
    n_vn_ = require_node(pm.get(), "velocities/v-north-fps");
    n_ve_ = require_node(pm.get(), "velocities/v-east-fps");
    n_hdot_ = require_node(pm.get(), "velocities/h-dot-fps");
    n_alpha_ = require_node(pm.get(), "aero/alpha-deg");
    n_beta_ = require_node(pm.get(), "aero/beta-deg");
    n_p_ = require_node(pm.get(), "velocities/p-rad_sec");
    n_q_ = require_node(pm.get(), "velocities/q-rad_sec");
    n_r_ = require_node(pm.get(), "velocities/r-rad_sec");
    n_ax_ = require_node(pm.get(), "accelerations/a-pilot-x-ft_sec2");
    n_ay_ = require_node(pm.get(), "accelerations/a-pilot-y-ft_sec2");
    n_az_ = require_node(pm.get(), "accelerations/a-pilot-z-ft_sec2");
    n_nz_ = require_node(pm.get(), "forces/load-factor");
    n_wow_ = require_node(pm.get(), "gear/wow");
    n_p_psf_ = require_node(pm.get(), "atmosphere/P-psf");
    n_qbar_ = require_node(pm.get(), "aero/qbar-psf");
    n_rho_ = require_node(pm.get(), "atmosphere/rho-slugs_ft3");

    n_ice_cl_ = require_node(pm.get(), "aero/ice-cl-factor");
    n_ice_cd_ = require_node(pm.get(), "aero/ice-cd-delta");
    n_extra_drag_ = require_node(pm.get(), "aero/extra-axial-drag-lbs");
    n_fbx_prop_ = require_node(pm.get(), "forces/fbx-prop-lbs");

    n_pm_wts_[0] = require_node(pm.get(), "inertia/pointmass-weight-lbs");
    n_pm_wts_[1] = require_node(pm.get(), "inertia/pointmass-weight-lbs[1]");
    n_pm_wts_[2] = require_node(pm.get(), "inertia/pointmass-weight-lbs[2]");
    n_pm_wts_[3] = require_node(pm.get(), "inertia/pointmass-weight-lbs[3]");
    n_pm_wts_[4] = require_node(pm.get(), "inertia/pointmass-weight-lbs[4]");
    n_pm_wts_[5] = require_node(pm.get(), "inertia/pointmass-weight-lbs[5]");

    n_weight_lbs_ = require_node(pm.get(), "inertia/weight-lbs");
    n_cg_x_ = require_node(pm.get(), "inertia/cg-x-in");
    n_cg_y_ = require_node(pm.get(), "inertia/cg-y-in");

    const char* prefixes[3] = {"gear/unit", "gear/unit[1]", "gear/unit[2]"};
    for (std::size_t i = 0; i < 3; ++i) {
        const std::string pfx(prefixes[i]);
        gear_nodes_[i].rolling = require_node(pm.get(), (pfx + "/rolling_friction_coeff").c_str());
        gear_nodes_[i].stat = require_node(pm.get(), (pfx + "/static_friction_coeff").c_str());
        gear_nodes_[i].dyn = require_node(pm.get(), (pfx + "/dynamic_friction_coeff").c_str());
        gear_nodes_[i].bump = require_node(pm.get(), (pfx + "/bumpiness").c_str());
    }
}

JSBSimBridge::~JSBSimBridge() = default;
JSBSimBridge::JSBSimBridge(JSBSimBridge&&) noexcept = default;
JSBSimBridge& JSBSimBridge::operator=(JSBSimBridge&&) noexcept = default;

void JSBSimBridge::apply_weight_balance(
    const chart::WeightAndBalanceConfig* weight_balance,
    double airframe_ice_fraction) {
    const chart::WeightAndBalanceConfig wb =
        weight_balance ? *weight_balance : chart::WeightAndBalanceConfig{};
    const auto wts = wb.pointmass_weights_lbs();
    for (std::size_t i = 0; i < 5; ++i) {
        n_pm_wts_[i]->setDoubleValue(wts[i]);
    }
    const double ice_lbs = 65.0 * std::clamp(airframe_ice_fraction, 0.0, 1.0);
    n_pm_wts_[5]->setDoubleValue(ice_lbs);
}

void JSBSimBridge::apply_surface_friction(
    const std::string& surface_type,
    chart::SurfaceContamination contam,
    double groundspeed_kt) {
    const bool dynamic_hydro =
        (contam == chart::SurfaceContamination::STANDING_WATER ||
         contam == chart::SurfaceContamination::SLUSH);
    if (has_surface_sig_ && last_surface_type_ == surface_type &&
        last_surface_contam_ == contam &&
        (!dynamic_hydro || std::abs(groundspeed_kt - last_surface_gs_kt_) < 0.25)) {
        return;
    }
    has_surface_sig_ = true;
    last_surface_type_ = surface_type;
    last_surface_contam_ = contam;
    last_surface_gs_kt_ = groundspeed_kt;

    const auto prof = chart::resolve_surface_friction(surface_type, contam, groundspeed_kt);
    cur_rolling_friction_ = prof.rolling_friction;
    cur_static_friction_ = prof.static_friction;
    for (const auto& gn : gear_nodes_) {
        gn.rolling->setDoubleValue(prof.rolling_friction);
        gn.stat->setDoubleValue(prof.static_friction);
        gn.dyn->setDoubleValue(prof.dynamic_friction);
        gn.bump->setDoubleValue(prof.bumpiness);
    }
}

void JSBSimBridge::apply_environment(const EnvironmentState& env) {
    double dt_sl_f = 0.0;
    if (env.isa_delta_t_c.has_value()) {
        dt_sl_f = (*env.isa_delta_t_c) * 1.8;
    } else {
        const double t_isa_field_c = 15.0 - 0.0019812 * env.field_elevation_ft;
        dt_sl_f = (env.oat_c - t_isa_field_c) * 1.8;
    }
    const double sig[6] = {
        env.field_elevation_ft,
        env.static_pressure_inhg,
        dt_sl_f,
        env.wind_north_fps,
        env.wind_east_fps,
        env.wind_down_fps,
    };
    if (has_env_sig_) {
        bool same = true;
        for (int i = 0; i < 6; ++i) {
            if (sig[i] != env_sig_[i]) {
                same = false;
                break;
            }
        }
        if (same) {
            return;
        }
    }
    has_env_sig_ = true;
    for (int i = 0; i < 6; ++i) {
        env_sig_[i] = sig[i];
    }

    n_terr_->setDoubleValue(env.field_elevation_ft);
    n_psl_->setDoubleValue(env.static_pressure_inhg * PSF_PER_INHG);
    n_dt_sl_->setDoubleValue(dt_sl_f);
    n_wn_->setDoubleValue(env.wind_north_fps);
    n_we_->setDoubleValue(env.wind_east_fps);
    n_wd_->setDoubleValue(env.wind_down_fps);
}

SimTruthState JSBSimBridge::reset_parked(
    double lat_deg,
    double lon_deg,
    double field_elevation_ft,
    double heading_true_deg,
    const EnvironmentState* env,
    double fuel_left_gal,
    double fuel_right_gal,
    double settle_seconds,
    const chart::WeightAndBalanceConfig* weight_balance,
    double airframe_ice_fraction) {
    sim_time_s_ = 0.0;
    jsb_engine_running_ = false;
    has_env_sig_ = false;
    has_surface_sig_ = false;

    fdm_->ResetToInitialConditions(0);
    fdm_->Setdt(dt_);
    fdm_->SetPropertyValue("ic/lat-geod-deg", lat_deg);
    fdm_->SetPropertyValue("ic/long-gc-deg", lon_deg);
    fdm_->SetPropertyValue("ic/terrain-elevation-ft", field_elevation_ft);
    fdm_->SetPropertyValue("ic/h-agl-ft", 4.36);
    fdm_->SetPropertyValue("ic/psi-true-deg", heading_true_deg);
    fdm_->SetPropertyValue("ic/theta-deg", 2.6);
    fdm_->SetPropertyValue("ic/phi-deg", 0.0);
    fdm_->SetPropertyValue("ic/vc-kts", 0.0);
    fdm_->SetPropertyValue("ic/u-fps", 0.0);
    fdm_->SetPropertyValue("ic/v-fps", 0.0);
    fdm_->SetPropertyValue("ic/w-fps", 0.0);
    fdm_->RunIC();

    fdm_->SetPropertyValue("propulsion/fuel_freeze", 1.0);
    n_tank0_->setDoubleValue(fuel_left_gal * LBS_PER_GAL_AVGAS);
    n_tank1_->setDoubleValue(fuel_right_gal * LBS_PER_GAL_AVGAS);
    apply_weight_balance(weight_balance, airframe_ice_fraction);

    const double ice_f = std::clamp(airframe_ice_fraction, 0.0, 1.0);
    const double r_rain = env ? liquid_rain_aero_rate(*env) : 0.0;
    n_ice_cl_->setDoubleValue(std::max(0.50, 1.0 - 0.28 * ice_f - 0.016 * r_rain));
    n_ice_cd_->setDoubleValue(0.023 * ice_f + 0.0020 * r_rain);
    n_extra_drag_->setDoubleValue(0.0);
    if (env) {
        apply_surface_friction(env->surface_type, env->surface_contamination, 0.0);
    } else {
        apply_surface_friction("ASPHALT", chart::SurfaceContamination::DRY, 0.0);
    }

    n_mag_->setDoubleValue(0.0);
    n_mix_->setDoubleValue(0.0);
    n_thr_->setDoubleValue(0.0);
    n_set_run_0_->setDoubleValue(0.0);
    n_lbrk_->setDoubleValue(1.0);
    n_rbrk_->setDoubleValue(1.0);
    n_flap_->setDoubleValue(0.0);

    if (env) {
        EnvironmentState calm_settle{};
        calm_settle.oat_c = env->oat_c;
        calm_settle.dewpoint_c = env->dewpoint_c;
        calm_settle.relative_humidity = env->relative_humidity;
        calm_settle.static_pressure_inhg = env->static_pressure_inhg;
        calm_settle.field_elevation_ft = env->field_elevation_ft;
        calm_settle.mag_variation_deg = env->mag_variation_deg;
        calm_settle.visible_moisture = env->visible_moisture;
        apply_environment(calm_settle);
    }

    const int settle_calm_steps = std::max(1, static_cast<int>(std::llround(0.4 / dt_)));
    for (int i = 0; i < settle_calm_steps; ++i) {
        fdm_->Run();
    }

    if (env) {
        apply_environment(*env);
    }

    const int steps = std::max(1, static_cast<int>(std::llround(settle_seconds / dt_)));
    for (int i = 0; i < steps; ++i) {
        fdm_->Run();
    }

    EnvironmentState fallback_env{};
    fallback_env.field_elevation_ft = field_elevation_ft;
    return read_truth(env ? *env : fallback_env);
}

SimTruthState JSBSimBridge::reset_airborne(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double ias_kt,
    double heading_true_deg,
    double pitch_deg,
    double roll_deg,
    double flaps_deg,
    double throttle,
    double field_elevation_ft,
    const EnvironmentState* env,
    double fuel_left_gal,
    double fuel_right_gal,
    const chart::WeightAndBalanceConfig* weight_balance,
    double airframe_ice_fraction) {
    sim_time_s_ = 0.0;
    jsb_engine_running_ = false;
    has_env_sig_ = false;
    has_surface_sig_ = false;

    fdm_->ResetToInitialConditions(0);
    fdm_->Setdt(dt_);
    fdm_->SetPropertyValue("ic/lat-geod-deg", lat_deg);
    fdm_->SetPropertyValue("ic/long-gc-deg", lon_deg);
    fdm_->SetPropertyValue("ic/terrain-elevation-ft", field_elevation_ft);
    fdm_->SetPropertyValue("ic/h-sl-ft", alt_msl_ft);
    fdm_->SetPropertyValue("ic/psi-true-deg", heading_true_deg);
    fdm_->SetPropertyValue("ic/theta-deg", pitch_deg);
    fdm_->SetPropertyValue("ic/phi-deg", roll_deg);
    fdm_->SetPropertyValue("ic/vc-kts", ias_kt);
    fdm_->RunIC();

    fdm_->SetPropertyValue("propulsion/fuel_freeze", 1.0);
    n_tank0_->setDoubleValue(fuel_left_gal * LBS_PER_GAL_AVGAS);
    n_tank1_->setDoubleValue(fuel_right_gal * LBS_PER_GAL_AVGAS);
    apply_weight_balance(weight_balance, airframe_ice_fraction);

    const double ice_f = std::clamp(airframe_ice_fraction, 0.0, 1.0);
    const double r_rain = env ? liquid_rain_aero_rate(*env) : 0.0;
    n_ice_cl_->setDoubleValue(std::max(0.50, 1.0 - 0.28 * ice_f - 0.016 * r_rain));
    n_ice_cd_->setDoubleValue(0.023 * ice_f + 0.0020 * r_rain);
    n_extra_drag_->setDoubleValue(0.0);
    if (env) {
        apply_surface_friction(env->surface_type, env->surface_contamination, ias_kt);
    } else {
        apply_surface_friction("ASPHALT", chart::SurfaceContamination::DRY, ias_kt);
    }

    n_lbrk_->setDoubleValue(0.0);
    n_rbrk_->setDoubleValue(0.0);
    n_flap_->setDoubleValue(std::clamp(flaps_deg / 30.0, 0.0, 1.0));
    n_mag_->setDoubleValue(3.0);
    n_mix_->setDoubleValue(0.90);
    n_thr_->setDoubleValue(std::clamp(throttle, 0.0, 1.0));
    n_set_run_all_->setDoubleValue(-1.0);
    jsb_engine_running_ = true;

    if (env) {
        apply_environment(*env);
    }

    EnvironmentState fallback_env{};
    fallback_env.field_elevation_ft = field_elevation_ft;
    return read_truth(env ? *env : fallback_env);
}

std::optional<SimTruthState> JSBSimBridge::step(
    const CockpitActuatorBus_t& actuators,
    const ElectricalOutput& elec,
    const EngineOutput& engine,
    const EnvironmentState& env,
    bool read_full_truth_flag,
    std::optional<double> trim_override,
    double airframe_ice_fraction) {
    apply_environment(env);
    const double cur_gs_kt =
        std::hypot(n_vn_->getDoubleValue(), n_ve_->getDoubleValue()) * FPS_TO_KT;
    apply_surface_friction(env.surface_type, env.surface_contamination, cur_gs_kt);

    const double ice_f = std::clamp(airframe_ice_fraction, 0.0, 1.0);
    const double r_rain = liquid_rain_aero_rate(env);
    n_ice_cl_->setDoubleValue(std::max(0.50, 1.0 - 0.28 * ice_f - 0.016 * r_rain));
    n_ice_cd_->setDoubleValue(0.023 * ice_f + 0.0020 * r_rain);
    n_pm_wts_[5]->setDoubleValue(65.0 * ice_f);

    double extra_drag = engine.prop_drag_lbs;
    if (!engine.running) {
        const double fbx_prop = n_fbx_prop_->getDoubleValue();
        if (fbx_prop > 0.0) {
            extra_drag += fbx_prop;
        }
    }
    n_extra_drag_->setDoubleValue(std::max(0.0, extra_drag));

    n_ail_->setDoubleValue(static_cast<double>(actuators.aileron));
    n_ele_->setDoubleValue(-static_cast<double>(actuators.elevator));
    const double eff_trim = trim_override.has_value()
                                ? std::clamp(*trim_override, -1.0, 1.0)
                                : static_cast<double>(actuators.elevator_trim);
    n_trim_->setDoubleValue(-eff_trim);
    n_rud_->setDoubleValue(-static_cast<double>(actuators.rudder));
    n_steer_->setDoubleValue(static_cast<double>(actuators.rudder));

    n_flap_->setDoubleValue(std::clamp(elec.flaps_deg / 30.0, 0.0, 1.0));

    if (actuators.parking_brake != 0) {
        n_lbrk_->setDoubleValue(1.0);
        n_rbrk_->setDoubleValue(1.0);
    } else {
        n_lbrk_->setDoubleValue(static_cast<double>(actuators.left_brake));
        n_rbrk_->setDoubleValue(static_cast<double>(actuators.right_brake));
    }

    n_tank0_->setDoubleValue(std::max(0.1, engine.fuel_left_gal * LBS_PER_GAL_AVGAS));
    n_tank1_->setDoubleValue(std::max(0.1, engine.fuel_right_gal * LBS_PER_GAL_AVGAS));

    if (engine.running && engine.bhp > 0.5) {
        const double sigma = std::clamp(n_rho_->getDoubleValue() / 0.0023769, 0.35, 1.25);
        const double jsb_mix = std::clamp(0.90 * sigma, 0.35, 1.0);
        const double bhp_sl_equiv = engine.bhp / sigma;
        const double frac = std::clamp((bhp_sl_equiv - 3.0) / 155.0, 0.0, 1.0);
        const double power_norm = (frac > 0.0) ? std::pow(frac, 0.55) : 0.0;
        if (!jsb_engine_running_) {
            n_mag_->setDoubleValue(3.0);
            n_mix_->setDoubleValue(jsb_mix);
            n_set_run_all_->setDoubleValue(-1.0);
            jsb_engine_running_ = true;
        }
        n_mag_->setDoubleValue(3.0);
        n_mix_->setDoubleValue(jsb_mix);
        n_thr_->setDoubleValue(power_norm);
    } else {
        if (jsb_engine_running_) {
            n_set_run_0_->setDoubleValue(0.0);
            jsb_engine_running_ = false;
        }
        n_mag_->setDoubleValue(0.0);
        n_mix_->setDoubleValue(0.0);
        n_thr_->setDoubleValue(0.0);
    }

    fdm_->Run();
    sim_time_s_ += dt_;
    if (!read_full_truth_flag) {
        return std::nullopt;
    }
    return read_truth(env);
}

SimTruthState JSBSimBridge::read_truth(const EnvironmentState& env) const {
    const double vn = n_vn_->getDoubleValue();
    const double ve = n_ve_->getDoubleValue();
    const double gs_fps = std::hypot(vn, ve);
    const double heading_deg = chart::wrap_360(n_psi_->getDoubleValue());
    const double track_deg =
        (gs_fps > 1.0) ? chart::wrap_360(std::atan2(ve, vn) * chart::RAD_TO_DEG) : heading_deg;

    const double qbar = std::max(0.0, n_qbar_->getDoubleValue());
    const double ias_true_kt = std::sqrt(2.0 * qbar / 0.0023769) * FPS_TO_KT;

    SimTruthState truth{};
    truth.sim_time_s = sim_time_s_;
    truth.lat_deg = n_lat_->getDoubleValue();
    truth.lon_deg = n_lon_->getDoubleValue();
    truth.alt_msl_ft = n_hsl_->getDoubleValue();
    truth.alt_agl_ft = std::max(0.0, n_hagl_->getDoubleValue());
    truth.heading_true_deg = heading_deg;
    truth.pitch_deg = n_theta_->getDoubleValue();
    truth.roll_deg = n_phi_->getDoubleValue();
    truth.tas_kt = n_vtrue_->getDoubleValue();
    truth.ias_true_kt = ias_true_kt;
    truth.groundspeed_kt = gs_fps * FPS_TO_KT;
    truth.track_true_deg = track_deg;
    truth.vertical_speed_fpm = n_hdot_->getDoubleValue() * 60.0;
    truth.alpha_deg = n_alpha_->getDoubleValue();
    truth.beta_deg = n_beta_->getDoubleValue();
    truth.p_rad_s = n_p_->getDoubleValue();
    truth.q_rad_s = n_q_->getDoubleValue();
    truth.r_rad_s = n_r_->getDoubleValue();
    truth.ax_body_fps2 = n_ax_->getDoubleValue();
    truth.ay_body_fps2 = n_ay_->getDoubleValue();
    truth.az_body_fps2 = n_az_->getDoubleValue();
    truth.load_factor_g = n_nz_->getDoubleValue();
    truth.weight_on_wheels = n_wow_->getDoubleValue() > 0.5;
    truth.static_pressure_psf = n_p_psf_->getDoubleValue();
    truth.dynamic_pressure_psf = qbar;
    truth.air_density_slug_ft3 = n_rho_->getDoubleValue();
    truth.gross_weight_lbs = n_weight_lbs_->getDoubleValue();
    truth.cg_x_in = n_cg_x_->getDoubleValue();
    truth.cg_y_in = n_cg_y_->getDoubleValue();
    truth.gear_rolling_friction = cur_rolling_friction_;
    truth.gear_static_friction = cur_static_friction_;
    truth.env = env;
    return truth;
}

double liquid_rain_aero_rate(const EnvironmentState& env) noexcept {
    const double r = std::clamp(env.precip_rate_norm, 0.0, 1.0);
    switch (env.precip_type) {
        case PrecipType::DRIZZLE:
            return 0.25 * r;
        case PrecipType::RAIN:
        case PrecipType::HEAVY_RAIN:
        case PrecipType::FREEZING_RAIN:
        case PrecipType::THUNDERSTORM_HAIL:
            return r;
        case PrecipType::NONE:
        case PrecipType::SNOW:
        case PrecipType::SLEET:
            return 0.0;
    }
    return 0.0;
}

}  // namespace leftseat::sim
