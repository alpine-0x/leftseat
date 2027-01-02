#pragma once

#include "pilot_session_adapter.hpp"

#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/executive/flight_mission.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/examiner.hpp"
#include "leftseat/sim/scenarios.hpp"
#include "leftseat/sim/simulation.hpp"
#include "leftseat/sim/world.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace leftseat::test {

inline std::filesystem::path checkride_data_dir() {
#ifdef LEFTSEAT_SOURCE_DIR
    return std::filesystem::path(LEFTSEAT_SOURCE_DIR) / "data";
#else
    return std::filesystem::path("data");
#endif
}

inline std::filesystem::path checkride_aircraft_dir() {
    return checkride_data_dir() / "aircraft";
}

struct CheckrideOutcome {
    std::string id;
    bool passed = false;
    double score = 0.0;
    chart::MissionOutcome outcome = chart::MissionOutcome::IN_PROGRESS;
    chart::FlightPhase phase = chart::FlightPhase::ColdAndDark;
    double sim_time_s = 0.0;
    std::vector<sim::CheckrideViolation> violations;
    std::uint8_t final_fcc_redundancy_mode = 0;
    std::uint8_t final_active_lane = 0;
    std::uint8_t final_adahrs_health_mask = 0x07u;
};

inline void assert_checkride_passed(
    const CheckrideOutcome& res,
    std::optional<chart::MissionOutcome> expected_outcome = std::nullopt) {
    std::ostringstream err;
    if (!res.passed || !res.violations.empty() || res.score < 95.0 ||
        (expected_outcome.has_value() && res.outcome != *expected_outcome)) {
        err << "Checkride '" << res.id << "' FAILED:"
            << " passed=" << (res.passed ? "true" : "false")
            << " score=" << std::fixed << std::setprecision(2) << res.score
            << " outcome='" << chart::to_string(res.outcome) << "'"
            << " expected_outcome='"
            << (expected_outcome.has_value() ? chart::to_string(*expected_outcome) : std::string_view{}) << "'"
            << " phase='" << chart::to_string(res.phase) << "'"
            << " sim_t=" << res.sim_time_s << "s"
            << " violations=" << res.violations.size();
        for (const auto& v : res.violations) {
            err << "\n  [" << chart::to_string(v.severity) << "] " << chart::to_string(v.code)
                << " @ t=" << v.sim_time_s << "s"
                << " measured=" << v.measured << " limit=" << v.limit
                << " msg=\"" << v.message << "\"";
        }
        throw std::runtime_error(err.str());
    }
    std::cout << "[PASS] checkride::" << res.id
              << " score=" << std::fixed << std::setprecision(1) << res.score
              << " outcome=" << chart::to_string(res.outcome)
              << " phase=" << chart::to_string(res.phase)
              << " t=" << std::setprecision(1) << res.sim_time_s << "s\n";
}

// Execute any of the 36 curated showcase checkrides matching cpp/apps/export/main.cpp parity
inline CheckrideOutcome run_curated_checkride(const std::string& replay_id) {
    const sim::CuratedReplaySpec* spec = sim::find_curated_replay(replay_id);
    if (!spec) {
        throw std::runtime_error("Unknown curated replay: " + replay_id);
    }
    const sim::ScenarioSpec* base_scen = sim::find_live_scenario(spec->base_scenario_id);
    if (!base_scen) {
        throw std::runtime_error("Missing base scenario: " + spec->base_scenario_id);
    }

    const std::string& sid = spec->id;
    const std::filesystem::path ddir = checkride_data_dir();
    const std::filesystem::path adir = checkride_aircraft_dir();

    std::string dep_icao = base_scen->departure_icao;
    std::string dst_icao = base_scen->destination_icao;
    std::string dep_rwy = base_scen->departure_runway;
    std::string dst_rwy = base_scen->destination_runway;
    bool start_airborne = base_scen->start_airborne;
    bool force_ils = base_scen->force_ils_approach;
    std::optional<double> cruise_alt = base_scen->cruise_alt_msl_ft;
    double cruise_ias = (dep_icao != dst_icao) ? 92.0 : 90.0;
    double oat_c = spec->oat_c;
    double dewpoint_c = std::min(oat_c - 3.0, 9.0);
    double altim_inhg = spec->altimeter_inhg.value_or(29.92);
    double turb = base_scen->turbulence_intensity;
    chart::SurfaceContamination surface_contam = base_scen->surface_contamination;
    bool emergency_mode = base_scen->emergency_mode;
    bool enforce_airspace = base_scen->enforce_airspace;
    bool deny_bravo = base_scen->deny_bravo_transition;
    bool radar_vectors = base_scen->radar_vectors_arrival;
    bool spawn_traffic = base_scen->spawn_pattern_traffic;
    bool require_gate_to_gate = spec->require_gate_to_gate;
    bool require_high_da = spec->require_high_da_leaning;
    double ignore_stall_s =
        base_scen->airborne_preset ? base_scen->airborne_preset->ignore_initial_stall_s : 0.0;
    double mission_timeout_s = spec->max_sim_seconds;
    int max_go_arounds = 2;

    if (sid == "nominal_kpao_khaf_xc") {
        cruise_alt = 4500.0;
        max_go_arounds = 3;
        mission_timeout_s = 2600.0;
    } else if (sid == "sierra_crossing_kpvf_to_ktvl") {
        dep_icao = "KPVF";
        dst_icao = "KTVL";
        dep_rwy = "23";
        dst_rwy = "18";
        start_airborne = false;
        cruise_alt = 10500.0;
        cruise_ias = 88.0;
        spawn_traffic = false;
        mission_timeout_s = 3600.0;
    } else if (sid == "carb_ice_fouled_mag_runbook") {
        dewpoint_c = 8.0;
        spawn_traffic = false;
        mission_timeout_s = 1500.0;
    } else if (sid == "double_diversion_fog_klvk") {
        cruise_alt = 3500.0;
    } else if (sid == "microburst_windshear_escape") {
        max_go_arounds = 3;
        mission_timeout_s = 1200.0;
    } else if (sid == "triple_fault_kmry_ils") {
        turb = 0.10;
    } else if (sid == "extreme_crosswind_15kt_kpao") {
        turb = 0.15;
    } else if (sid == "echo_summit_pass_right_teardrop") {
        cruise_alt = 9000.0;
        cruise_ias = 88.0;
        enforce_airspace = true;
    } else if (sid == "ktvl_rnav_lpv_to_lnav_downgrade") {
        enforce_airspace = true;
        mission_timeout_s = 1100.0;
    } else if (sid == "kccr_gps_denied_vor_dme_19r") {
        enforce_airspace = true;
        mission_timeout_s = 1000.0;
    } else if (sid == "khaf_rnav_missed_approach_hold") {
        enforce_airspace = true;
        mission_timeout_s = 1300.0;
    } else if (sid == "o22_columbia_soft_field_turf") {
        mission_timeout_s = 1950.0;
    } else if (sid == "far91113_enroute_cpa_collision_avoidance") {
        mission_timeout_s = 2400.0;
    }

    sim::WorldModel ref_world = sim::WorldModel::norcal(
        dep_icao,
        sim::WindModel::calm(),
        {},
        oat_c,
        dewpoint_c,
        altim_inhg,
        0.0,
        chart::SurfaceContamination::DRY,
        spec->seed,
        ddir);
    const auto* dep_ap_ref = ref_world.chart_world().get_airport(dep_icao);
    const auto* dst_ap_ref = ref_world.chart_world().get_airport(dst_icao);
    const auto dep_rwy_ref = dep_ap_ref->get_runway_by_end(dep_rwy);
    const auto dst_rwy_ref = dst_ap_ref->get_runway_by_end(dst_rwy);

    sim::WindModel wind = sim::WindModel::calm();
    if (sid == "gust_go_around_wind_diversion") {
        wind = sim::WindModel(82.0, 24.0, 2.0, 0.0, 0.0, spec->seed);
    } else if (sid == "tahoe_alpine_water_ditching") {
        wind = sim::WindModel(240.0, 9.0, 2.0, 0.0, 0.0, spec->seed);
    } else if (sid == "khaf_rnav_missed_approach_hold") {
        wind = sim::WindModel(240.0, 12.0, 2.0, 0.0, 0.0, spec->seed);
    } else if (sid == "sierra_lee_wave_and_ridge_lift") {
        wind = sim::WindModel(270.0, 26.0, 4.0, 0.0, 0.0, spec->seed);
    } else if (sid == "freezing_imc_structural_icing_escape") {
        wind = sim::WindModel(240.0, 6.0, 1.5, 0.0, 0.0, spec->seed);
    } else if (sid == "o22_columbia_soft_field_turf") {
        wind = sim::WindModel(180.0, 4.0, 1.0, 0.0, 0.0, spec->seed);
    } else if (sid == "ground_taxi_clearance_and_traffic_yield") {
        wind = sim::WindModel(310.0, 4.0, 1.0, 0.0, 0.0, spec->seed);
    } else if (sid == "tracon_multi_sector_vectors_ksjc_ils") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            320.0, 5.0, 1.5, chart::LateralDirection::RIGHT, 2.0, 6.0, 1.2, spec->seed});
    } else if (sid == "triple_fault_kmry_ils") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dst_rwy_ref.thr.heading_true_deg, 4.0, 1.0, chart::LateralDirection::RIGHT, 6.0, 6.0, 1.2, spec->seed});
    } else if (sid == "extreme_crosswind_15kt_kpao") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dep_rwy_ref.thr.heading_true_deg, 15.0, 0.0, chart::LateralDirection::RIGHT, 5.0, 6.0, 1.2, spec->seed});
    } else if (spec->crosswind_kt > 0.1) {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dep_rwy_ref.thr.heading_true_deg, spec->crosswind_kt, spec->gust_kt, chart::LateralDirection::RIGHT, 2.0, 6.0, 1.2, spec->seed});
    } else if (spec->wind_speed_kt > 0.1) {
        wind = sim::WindModel(310.0, spec->wind_speed_kt, spec->gust_kt, 0.0, 0.0, spec->seed);
    }

    std::vector<sim::WeatherCell> weather_cells;
    if (sid == "imc_vacuum_out_ksjc_ils") {
        sim::WeatherCell c;
        c.name = "SanJoseImcOvercast";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 18.0;
        c.oat_sl_c = 13.0;
        c.dewpoint_sl_c = 12.6;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 400.0;
        c.cloud_top_msl_ft = 5500.0;
        c.visibility_sm = 1.5;
        weather_cells.push_back(std::move(c));
    } else if (sid == "triple_fault_kmry_ils") {
        sim::WeatherCell c;
        c.name = "MontereyMarineLayer";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 20.0;
        c.wind = wind;
        c.oat_sl_c = 12.0;
        c.dewpoint_sl_c = 11.5;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 350.0;
        c.cloud_top_msl_ft = 4500.0;
        c.visibility_sm = 1.2;
        weather_cells.push_back(std::move(c));
    } else if (sid == "double_diversion_fog_klvk") {
        const auto* khaf_r = ref_world.chart_world().get_airport("KHAF");
        const auto* ksjc_r = ref_world.chart_world().get_airport("KSJC");
        sim::WeatherCell c1;
        c1.name = "CoastalMarineFogKHAF";
        c1.center_lat_deg = khaf_r->ref_lat_deg;
        c1.center_lon_deg = khaf_r->ref_lon_deg;
        c1.radius_nm = 10.0;
        c1.oat_sl_c = 12.0;
        c1.dewpoint_sl_c = 11.8;
        c1.cloud_base_msl_ft = khaf_r->elevation_ft + 200.0;
        c1.cloud_top_msl_ft = 2500.0;
        c1.visibility_sm = 0.5;
        weather_cells.push_back(std::move(c1));
        sim::WeatherCell c2;
        c2.name = "DenseFogKSJC";
        c2.center_lat_deg = ksjc_r->ref_lat_deg;
        c2.center_lon_deg = ksjc_r->ref_lon_deg;
        c2.radius_nm = 12.0;
        c2.oat_sl_c = 11.0;
        c2.dewpoint_sl_c = 10.9;
        c2.cloud_base_msl_ft = ksjc_r->elevation_ft + 100.0;
        c2.cloud_top_msl_ft = 2200.0;
        c2.visibility_sm = 0.25;
        weather_cells.push_back(std::move(c2));
    } else if (sid == "microburst_windshear_escape") {
        const auto en_mb = dst_rwy_ref.runway.enu_from_local(
            dst_rwy,
            chart::RunwayLocalCoord{-820.0, 0.0},
            chart::LatLonRef{chart::LatLon{dst_ap_ref->ref_lat_deg, dst_ap_ref->ref_lon_deg}});
        const auto ll_mb = dst_ap_ref->enu_to_latlon(en_mb);
        sim::WeatherCell c;
        c.name = "FinalMicroburstKPAO";
        c.center_lat_deg = ll_mb.lat_deg;
        c.center_lon_deg = ll_mb.lon_deg;
        c.radius_nm = 0.60;
        c.wind = sim::WindModel(
            chart::wrap_360(dst_rwy_ref.thr.heading_true_deg + 180.0), 16.0, 6.0, 0.0, 0.0, 708);
        c.oat_sl_c = 18.0;
        c.dewpoint_sl_c = 16.5;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 1200.0;
        c.cloud_top_msl_ft = dst_ap_ref->elevation_ft + 5000.0;
        c.visibility_sm = 3.0;
        c.turbulence_intensity = 0.70;
        c.precip_type = chart::PrecipType::HEAVY_RAIN;
        c.precip_rate_norm = 0.75;
        c.downdraft_fpm = 1150.0;
        weather_cells.push_back(std::move(c));
    } else if (sid == "ktvl_rnav_lpv_to_lnav_downgrade") {
        sim::WeatherCell c;
        c.name = "TahoeBasinStratus";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 20.0;
        c.oat_sl_c = 12.0;
        c.dewpoint_sl_c = 11.0;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 850.0;
        c.cloud_top_msl_ft = 11500.0;
        c.visibility_sm = 2.0;
        weather_cells.push_back(std::move(c));
    } else if (sid == "kccr_gps_denied_vor_dme_19r") {
        sim::WeatherCell c;
        c.name = "DiabloValleyMarine";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 18.0;
        c.oat_sl_c = 14.0;
        c.dewpoint_sl_c = 13.2;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 850.0;
        c.cloud_top_msl_ft = 4800.0;
        c.visibility_sm = 2.0;
        weather_cells.push_back(std::move(c));
    } else if (sid == "khaf_rnav_missed_approach_hold") {
        sim::WeatherCell c;
        c.name = "HalfMoonBayZeroZeroFog";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 22.0;
        c.oat_sl_c = 11.0;
        c.dewpoint_sl_c = 11.0;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 100.0;
        c.cloud_top_msl_ft = 2400.0;
        c.visibility_sm = 0.25;
        weather_cells.push_back(std::move(c));
    } else if (sid == "freezing_imc_structural_icing_escape") {
        sim::WeatherCell c;
        c.name = "SierraFreezingStratusIcing";
        c.center_lat_deg = dep_ap_ref->ref_lat_deg;
        c.center_lon_deg = dep_ap_ref->ref_lon_deg;
        c.radius_nm = 24.0;
        c.wind = wind;
        c.oat_sl_c = 9.5;
        c.dewpoint_sl_c = 9.1;
        c.cloud_base_msl_ft = 5200.0;
        c.cloud_top_msl_ft = 9600.0;
        c.visibility_sm = 1.4;
        c.precip_type = chart::PrecipType::DRIZZLE;
        c.precip_rate_norm = 0.35;
        weather_cells.push_back(std::move(c));
    } else if (force_ils || base_scen->weather_profile == sim::WeatherProfileId::SAN_JOSE_IMC) {
        sim::WeatherCell c;
        c.name = "SanJoseMarineLayer";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 22.0;
        c.wind = wind;
        c.oat_sl_c = oat_c;
        c.dewpoint_sl_c = oat_c - 0.5;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 450.0;
        c.cloud_top_msl_ft = dst_ap_ref->elevation_ft + 3400.0;
        c.visibility_sm = 1.5;
        weather_cells.push_back(std::move(c));
    } else if (base_scen->weather_profile == sim::WeatherProfileId::KMRY_IMC) {
        sim::WeatherCell c;
        c.name = "MontereyMarineLayer";
        c.center_lat_deg = dst_ap_ref->ref_lat_deg;
        c.center_lon_deg = dst_ap_ref->ref_lon_deg;
        c.radius_nm = 20.0;
        c.wind = wind;
        c.oat_sl_c = oat_c;
        c.dewpoint_sl_c = oat_c - 0.5;
        c.cloud_base_msl_ft = dst_ap_ref->elevation_ft + 350.0;
        c.cloud_top_msl_ft = 4500.0;
        c.visibility_sm = 1.2;
        weather_cells.push_back(std::move(c));
    }

    const bool used_custom_replay_wx = !weather_cells.empty();
    sim::WorldModel world = sim::WorldModel::norcal(
        dep_icao,
        wind,
        std::move(weather_cells),
        oat_c,
        dewpoint_c,
        altim_inhg,
        turb,
        surface_contam,
        spec->seed,
        ddir);
    if (!used_custom_replay_wx) {
        sim::apply_scenario_weather_profile(world, *base_scen, wind, *dep_ap_ref, *dst_ap_ref);
    }

    const auto* w_dep_ap = world.chart_world().get_airport(dep_icao);
    const auto* w_dst_ap = world.chart_world().get_airport(dst_icao);
    const auto w_dep_rwy = w_dep_ap->get_runway_by_end(dep_rwy);
    const auto w_dst_rwy = w_dst_ap->get_runway_by_end(dst_rwy);

    sim::TrafficManager traffic;
    if (sid == "nominal_kpao_khaf_xc") {
        traffic.add(sim::TrafficAircraft::on_pattern(
            "A44101", "N441HF", w_dst_ap, "30", sim::TrafficPatternStage::CROSSWIND, std::nullopt, std::nullopt, true));
    } else if (sid == "far91113_enroute_cpa_collision_avoidance") {
        traffic.add(sim::TrafficAircraft::enroute(
            "A11001", "N913HO",
            {{37.6700, -121.3503, 3500.0}, {37.6870, -121.4870, 3500.0}, {37.6955, -121.5554, 3500.0}},
            100.0, false));
        traffic.add(sim::TrafficAircraft::enroute(
            "A11002", "N913CR",
            {{37.5080, -121.2900, 3500.0}, {37.8200, -121.2900, 3500.0}},
            95.0, false));
    } else if (sid == "ground_taxi_clearance_and_traffic_yield") {
        const auto alpha_route = w_dep_ap->route_a_star(
            chart::RouteAStarOptions{"A_END", "A_RAMP_S", chart::RunwayAccess::EXCLUDE});
        traffic.add(sim::TrafficAircraft::on_ground_taxi(
            "A11010", "N412AL", w_dep_ap, alpha_route, 5.0, 1u, 160.0));
        const auto lead_route = w_dep_ap->route_a_star(
            chart::RouteAStarOptions{"D_2", "HOLD_" + dep_rwy, chart::RunwayAccess::EXCLUDE});
        const std::size_t hold_idx = lead_route.size() >= 2 ? lead_route.size() - 2 : 0;
        traffic.add(sim::TrafficAircraft::on_ground_taxi(
            "A11011", "N618LD", w_dep_ap, lead_route, 3.4, hold_idx, 45.0, dep_rwy));
    } else if (spawn_traffic) {
        const sim::TrafficPatternStage pat_stage =
            (start_airborne && w_dep_ap->icao == w_dst_ap->icao)
                ? sim::TrafficPatternStage::CROSSWIND
                : sim::TrafficPatternStage::DOWNWIND;
        const double pat_along = (pat_stage == sim::TrafficPatternStage::CROSSWIND) ? 0.0 : 400.0;
        traffic.add(sim::TrafficAircraft::on_pattern(
            "A17201", "N482SP", w_dst_ap, dst_rwy, pat_stage, pat_along, std::nullopt, true));
    }

    sim::AtcEngine atc(
        &world,
        std::move(traffic),
        "N172LS",
        deny_bravo,
        base_scen->hold_at_iaf_circuits,
        base_scen->assigned_departure_taxiways,
        base_scen->assigned_arrival_taxiways,
        "",
        radar_vectors,
        dst_icao,
        dst_rwy);

    sim::FaultConfig init_faults = base_scen->initial_faults.value_or(sim::FaultConfig{});
    if (sid == "carb_ice_fouled_mag_runbook") {
        init_faults.initial_carb_ice = 0.70;
        init_faults.initial_fouling_right = 0.80;
    } else if (sid == "imc_vacuum_out_ksjc_ils") {
        init_faults.vacuum_pump_failed = true;
    }

    const chart::WeightAndBalanceConfig wb_cfg =
        base_scen->weight_balance.value_or(chart::WeightAndBalanceConfig{});
    const double init_fuel_l =
        base_scen->initial_fuel ? base_scen->initial_fuel->left_gal : (start_airborne ? 18.0 : 20.0);
    const double init_fuel_r =
        base_scen->initial_fuel ? base_scen->initial_fuel->right_gal : (start_airborne ? 18.0 : 20.0);
    sim::SimulationConfig sim_cfg;
    sim_cfg.faults = &init_faults;
    sim_cfg.seed = spec->seed;
    sim_cfg.noise_scale = 1.0;
    sim_cfg.warm_start = false;
    sim_cfg.fuel = sim::FuelTankPair{init_fuel_l, init_fuel_r};
    sim_cfg.world = &world;
    sim_cfg.parking_node_id = "PARK_1";
    sim_cfg.atc = &atc;
    sim_cfg.weight_balance = &wb_cfg;
    sim_cfg.aircraft_root_dir = adir;
    sim::C172PSimulation sim_obj(sim_cfg);

    auto dest_pt = [](double lat, double lon, double brg_deg, double dist_m) {
        return chart::destination_point(chart::LatLon{lat, lon}, brg_deg, dist_m);
    };

    if (start_airborne) {
        double lat0 = w_dep_ap->ref_lat_deg;
        double lon0 = w_dep_ap->ref_lon_deg;
        double alt0 = cruise_alt.value_or(3500.0);
        double ias0 = 88.0;
        double hdg0 = w_dst_rwy.thr.heading_true_deg;
        double pitch0 = 1.0;
        double roll0 = 0.0;
        double flaps0 = 0.0;
        double thr0 = 0.68;

        if (sid == "imc_vacuum_out_ksjc_ils") {
            const auto en0 = w_dst_rwy.runway.enu_from_local(
                dst_rwy, chart::RunwayLocalCoord{-13500.0, 1400.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = 2100.0; ias0 = 88.0;
            hdg0 = chart::wrap_360(w_dst_rwy.thr.heading_true_deg - 20.0); thr0 = 0.62;
        } else if (sid == "triple_fault_kmry_ils") {
            const auto en0 = w_dst_rwy.runway.enu_from_local(
                dst_rwy, chart::RunwayLocalCoord{-13500.0, 600.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = 2500.0; ias0 = 88.0;
            hdg0 = w_dst_rwy.thr.heading_true_deg; thr0 = 0.65;
        } else if (sid == "double_diversion_fog_klvk") {
            lat0 = 37.45; lon0 = -122.28; alt0 = 3500.0; ias0 = 92.0; hdg0 = 290.0; thr0 = 0.68;
        } else if (sid == "static_port_blocked_recovery") {
            const auto en0 = w_dst_rwy.runway.enu_from_local(
                dst_rwy, chart::RunwayLocalCoord{-2000.0, -1150.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = 1400.0; ias0 = 86.0;
            hdg0 = chart::wrap_360(w_dst_rwy.thr.heading_true_deg + 180.0); thr0 = 0.65;
        } else if (sid == "inoperable_flaps_kpao" || sid == "microburst_windshear_escape" ||
                   sid == "gust_go_around_wind_diversion") {
            const auto en0 = w_dst_rwy.runway.enu_from_local(
                dst_rwy, chart::RunwayLocalCoord{250.0, -1150.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg;
            alt0 = w_dst_ap->elevation_ft + 1000.0; ias0 = 86.0;
            hdg0 = chart::wrap_360(w_dst_rwy.thr.heading_true_deg + 180.0); thr0 = 0.68;
        } else if (sid == "deep_stall_and_inverted_recovery") {
            lat0 = 37.46; lon0 = -122.15; alt0 = 3800.0; ias0 = 44.0; hdg0 = 250.0;
            pitch0 = 23.0; roll0 = 25.0; thr0 = 0.0; ignore_stall_s = 5.0;
        } else if (sid == "oil_loss_to_dead_stick_save") {
            const auto en0 = w_dep_rwy.runway.enu_from_local(
                dep_rwy, chart::RunwayLocalCoord{-8000.0, -400.0},
                chart::LatLonRef{chart::LatLon{w_dep_ap->ref_lat_deg, w_dep_ap->ref_lon_deg}});
            const auto ll0 = w_dep_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = 3400.0; ias0 = 90.0;
            hdg0 = w_dep_rwy.thr.heading_true_deg; thr0 = 0.65;
        } else if (sid == "echo_summit_pass_right_teardrop") {
            const auto ll0 = dest_pt(w_dep_ap->ref_lat_deg, w_dep_ap->ref_lon_deg, 82.0, 22000.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = 8200.0; ias0 = 86.0; hdg0 = 80.0; thr0 = 0.82;
        } else if (sid == "ktvl_rnav_lpv_to_lnav_downgrade") {
            const auto* proc = world.procedures().get("KTVL_RNAV_18");
            const auto& iaf = proc->iaf_fixes[0];
            const auto ll0 = dest_pt(
                iaf.lat_deg, iaf.lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 2200.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = iaf.min_alt_msl_ft; ias0 = 88.0;
            hdg0 = proc->final_course_true_deg; thr0 = 0.72;
        } else if (sid == "kccr_gps_denied_vor_dme_19r") {
            const auto* proc = world.procedures().get("KCCR_VOR_DME_19R");
            const auto& iaf = proc->iaf_fixes[0];
            const auto ll0 = dest_pt(
                iaf.lat_deg, iaf.lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 2000.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = iaf.min_alt_msl_ft; ias0 = 88.0;
            hdg0 = proc->final_course_true_deg; thr0 = 0.65;
        } else if (sid == "khaf_rnav_missed_approach_hold") {
            const auto* proc = world.procedures().get("KHAF_RNAV_30");
            const auto* if_fix = proc->fix_by_role(chart::ApproachFixRole::IF);
            const auto* faf = proc->fix_by_role(chart::ApproachFixRole::FAF);
            const auto ll0 = dest_pt(
                faf->lat_deg, faf->lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 4500.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = if_fix->min_alt_msl_ft; ias0 = 85.0;
            hdg0 = proc->final_course_true_deg; thr0 = 0.65;
        } else if (sid == "sierra_lee_wave_and_ridge_lift") {
            lat0 = 39.08; lon0 = -120.08; alt0 = 9500.0; ias0 = 88.0; hdg0 = 345.0; thr0 = 0.78;
        } else if (sid == "freezing_imc_structural_icing_escape") {
            lat0 = 38.72; lon0 = -120.78; alt0 = 7500.0; ias0 = 88.0; hdg0 = 255.0; thr0 = 0.75;
        } else if (base_scen->airborne_preset.has_value()) {
            const auto& ap = *base_scen->airborne_preset;
            if (!ap.airport_icao.empty() && !ap.runway_id.empty()) {
                const auto* p_ap = world.chart_world().get_airport(ap.airport_icao);
                const auto p_ref = p_ap->get_runway_by_end(ap.runway_id);
                const auto en0 = p_ref.runway.enu_from_local(
                    ap.runway_id,
                    chart::RunwayLocalCoord{ap.along_m.value_or(-5000.0), ap.cross_m.value_or(0.0)},
                    chart::LatLonRef{chart::LatLon{p_ap->ref_lat_deg, p_ap->ref_lon_deg}});
                const auto ll0 = p_ap->enu_to_latlon(en0);
                lat0 = ll0.lat_deg; lon0 = ll0.lon_deg;
                hdg0 = ap.heading_true_deg.value_or(p_ref.thr.heading_true_deg);
            } else {
                lat0 = ap.lat_deg.value_or(w_dep_ap->ref_lat_deg);
                lon0 = ap.lon_deg.value_or(w_dep_ap->ref_lon_deg);
                hdg0 = ap.heading_true_deg.value_or(250.0);
            }
            alt0 = ap.alt_msl_ft.value_or(cruise_alt.value_or(3500.0));
            ias0 = ap.ias_kt; pitch0 = ap.pitch_deg; roll0 = ap.roll_deg;
            flaps0 = ap.flaps_deg; thr0 = ap.throttle;
        } else {
            lat0 = w_dep_ap->ref_lat_deg - 0.004;
            lon0 = w_dep_ap->ref_lon_deg - 0.032;
            alt0 = cruise_alt.value_or(3500.0);
            hdg0 = 250.0;
            ias0 = 92.0;
        }

        sim::AirborneInitSpec ab;
        ab.pos = chart::GeoPosition{lat0, lon0, alt0};
        ab.ias_kt = ias0;
        ab.heading_true_deg = hdg0;
        ab.pitch_deg = pitch0;
        ab.roll_deg = roll0;
        ab.flaps_deg = flaps0;
        ab.throttle = thr0;
        ab.seed = spec->seed;
        ab.fuel = sim::FuelTankPair{init_fuel_l, init_fuel_r};
        ab.weight_balance = &wb_cfg;
        sim_obj.reset_airborne(ab);
    }

    pilot::executive::PilotConfig pcfg;
    pcfg.airport = *w_dep_ap;
    pcfg.destination_airport = *w_dst_ap;
    pcfg.runway_end_id = dep_rwy;
    pcfg.destination_runway_id = dst_rwy;
    pcfg.parking_node_id = "PARK_1";
    pcfg.destination_parking_id = "PARK_1";
    pcfg.cruise_alt_msl_ft = cruise_alt;
    pcfg.cruise_ias_kt = cruise_ias;
    pcfg.mission_timeout_s = mission_timeout_s;
    pcfg.max_go_arounds = max_go_arounds;
    pcfg.terrain = world.terrain_ptr();
    pcfg.obstacles = &world.obstacles();
    pcfg.use_atc = (sid != "static_port_blocked_recovery");
    pcfg.callsign = "N172LS";
    pcfg.airports_catalog = world.airports();
    pcfg.enable_emergencies = true;
    pcfg.start_airborne = start_airborne;
    pcfg.force_ils_approach = force_ils;
    pcfg.stop_after_diversion_landing = true;
    pcfg.airspace = world.airspace();
    pcfg.procedures = world.procedures();
    if (!base_scen->approach_procedure_id.empty()) {
        pcfg.approach_procedure_id = base_scen->approach_procedure_id;
    }
    pcfg.avoid_class_b = base_scen->avoid_class_b;
    pcfg.pattern_entry_mode = base_scen->pattern_entry_mode;
    pcfg.hold_at_iaf_circuits = base_scen->hold_at_iaf_circuits;
    pcfg.weight_balance = wb_cfg;
    pcfg.initial_fuel_left_gal = init_fuel_l;
    pcfg.initial_fuel_right_gal = init_fuel_r;
    pcfg.field_ops_mode = base_scen->field_ops_mode;
    pcfg.surface_contamination = surface_contam;
    if (sid == "sierra_lee_wave_and_ridge_lift") {
        const auto wind_ne = chart::wind_from_to_ne_fps(270.0, 26.0);
        pcfg.wind_east_mps = wind_ne.east_fps * chart::M_PER_FT;
        pcfg.wind_north_mps = wind_ne.north_fps * chart::M_PER_FT;
    }
    pcfg.scenario_id = sid;

    pilot::executive::GateToGatePilot pilot(std::move(pcfg));

    std::optional<double> ex_cruise_alt = cruise_alt;
    std::optional<double> ex_cruise_ias;
    std::optional<double> ex_cruise_hdg;
    if (sid == "nominal_kpao_khaf_xc") {
        ex_cruise_alt = 4500.0;
        ex_cruise_ias = 92.0;
    } else if (sid == "carb_ice_fouled_mag_runbook") {
        ex_cruise_alt = w_dep_ap->elevation_ft + 1000.0;
        ex_cruise_ias = 90.0;
        ex_cruise_hdg = chart::wrap_360(w_dep_rwy.thr.heading_true_deg + 180.0);
    } else if (sid == "sierra_crossing_kpvf_to_ktvl") {
        ex_cruise_alt = pilot.flight_plan().cruise_alt_msl_ft;
        ex_cruise_ias = 88.0;
    } else if (sid == "echo_summit_pass_right_teardrop") {
        ex_cruise_alt = pilot.flight_plan().cruise_alt_msl_ft;
        ex_cruise_ias = 88.0;
    }

    sim::CheckrideExaminer examiner(
        *w_dep_ap,
        dep_rwy,
        "PARK_1",
        ex_cruise_alt,
        ex_cruise_ias,
        ex_cruise_hdg,
        require_gate_to_gate,
        w_dst_ap,
        dst_rwy,
        "PARK_1",
        require_high_da,
        emergency_mode,
        &world.airports(),
        world.terrain_ptr(),
        &world.obstacles(),
        ignore_stall_s,
        &world.airspace(),
        &atc,
        enforce_airspace,
        base_scen->allow_fuel_imbalance);

    enum class InvertedStage : std::uint8_t { WAIT, ROLLING, DONE };
    bool hook_flag1 = false;
    bool hook_flag2 = false;
    InvertedStage inv_stage = InvertedStage::WAIT;
    bool timed_fired = false;

    examiner.update(sim_obj.truth(), sim_obj.actuators(), 0.0, pilot.blackboard().phase);
    const int max_cycles = static_cast<int>(std::llround(spec->max_sim_seconds / sim_obj.pilot_dt()));

    for (int cyc = 0; cyc < max_cycles; ++cyc) {
        if (sid == "efato_kpao_save") {
            if (!hook_flag1 && !sim_obj.truth().weight_on_wheels && sim_obj.truth().alt_agl_ft >= 350.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().engine_seized = true;
                examiner.emergency_mode = true;
            }
        } else if (sid == "dead_stick_ksjc_runway") {
            if (!hook_flag1 && sim_obj.truth().sim_time_s >= 3.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().engine_seized = true;
                examiner.emergency_mode = true;
            }
        } else if (sid == "static_port_blocked_recovery") {
            if (pilot.blackboard().static_port_fault_detected && sim_obj.faults().static_port_blocked &&
                sim_obj.truth().sim_time_s > 60.0 &&
                pilot.blackboard().phase == chart::FlightPhase::ApproachAndLanding) {
                sim_obj.faults_mut().static_port_blocked = false;
            }
        } else if (sid == "microburst_windshear_escape") {
            if (!hook_flag1 &&
                (pilot.blackboard().wind_shear_escape_triggered ||
                 (pilot.blackboard().go_around_count >= 1 && sim_obj.truth().alt_agl_ft >= 420.0))) {
                hook_flag1 = true;
                if (!world.weather_cells.empty()) {
                    world.weather_cells.clear();
                    sim_obj.invalidate_metar_cache();
                }
            }
        } else if (sid == "oil_loss_to_dead_stick_save") {
            if (!hook_flag1 && sim_obj.truth().sim_time_s >= 3.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().oil_pump_failed = true;
                examiner.emergency_mode = true;
            }
            if (pilot.blackboard().low_oil_pressure_inflight_detected && !hook_flag2 &&
                sim_obj.truth().sim_time_s >= 22.0) {
                hook_flag2 = true;
                sim_obj.faults_mut().engine_seized = true;
            }
        } else if (sid == "ktvl_rnav_lpv_to_lnav_downgrade") {
            const auto* proc = world.procedures().get("KTVL_RNAV_18");
            const auto* faf = proc ? proc->fix_by_role(chart::ApproachFixRole::FAF) : nullptr;
            const auto* map_fix = proc ? proc->fix_by_role(chart::ApproachFixRole::MAP) : nullptr;
            if (!hook_flag1 && faf && map_fix &&
                (pilot.blackboard().active_waypoint == faf->name ||
                 pilot.blackboard().active_waypoint == map_fix->name)) {
                hook_flag1 = true;
                sim_obj.faults_mut().waas_lpv_degraded = true;
            }
        } else if (!timed_fired && base_scen->timed_trigger.has_value()) {
            const auto& trig = *base_scen->timed_trigger;
            bool fired = false;
            if (trig.type == sim::TimedTriggerType::SIM_TIME_S) {
                fired = sim_obj.truth().sim_time_s >= trig.value;
            }
            if (fired) {
                timed_fired = true;
                auto apply_chaos_id = [&](sim::ChaosFaultId ch) {
                    if (ch == sim::ChaosFaultId::FAULT_FCC_LANE_A) {
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[0] =
                            static_cast<uint8_t>(FCC_FAULT_HARDOVER_POS);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[0] = 0.85f;
                    } else if (ch == sim::ChaosFaultId::FAULT_FCC_LANE_B) {
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[1] =
                            static_cast<uint8_t>(FCC_FAULT_HARDOVER_NEG);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[1] = -0.85f;
                    } else if (ch == sim::ChaosFaultId::FAULT_FCC_LANE_C) {
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[2] =
                            static_cast<uint8_t>(FCC_FAULT_FREEZE);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[2] = 0.0f;
                    }
                };
                if (trig.chaos.has_value()) apply_chaos_id(*trig.chaos);
                if (trig.secondary_chaos.has_value()) apply_chaos_id(*trig.secondary_chaos);
                if (trig.adahrs_inject_nan_channel.has_value()) {
                    const int ch = *trig.adahrs_inject_nan_channel;
                    if (ch >= 0 && ch < MAX_ADAHRS_CHANNELS) {
                        sim_obj.faults_mut().fcc_faults.adahrs_inject_nan[ch] = 1u;
                    }
                }
            }
        }

        bool done = false;
        if (sid == "deep_stall_and_inverted_recovery") {
            if (inv_stage == InvertedStage::WAIT && sim_obj.truth().sim_time_s >= 35.0 &&
                !pilot.unusual_attitude_recovery_active()) {
                inv_stage = InvertedStage::ROLLING;
            }
            if (inv_stage == InvertedStage::ROLLING) {
                CockpitActuatorBus_t upset = sim_obj.actuators();
                upset.aileron = 0.95f;
                upset.elevator = -0.05f;
                upset.rudder = 0.05f;
                upset.throttle = 0.25f;
                const auto av = to_pilot_sensors(sim_obj.sensors());
                (void)pilot.step_manual_shadow(
                    av, upset, sim_obj.pilot_dt(), &sim_obj.faults().fcc_faults, chart::EspPolicy::DISABLED);
                sim_obj.step_pilot_tick(upset, std::nullopt, &examiner, chart::FlightPhase::ManualTakeover);
                if (std::abs(sim_obj.truth().roll_deg) >= 160.0) {
                    (void)pilot.engage_from_manual(to_pilot_sensors(sim_obj.sensors()), upset);
                    inv_stage = InvertedStage::DONE;
                }
            } else {
                const auto av = to_pilot_sensors(sim_obj.sensors());
                const auto step_res = pilot.step(
                    av, sim_obj.pilot_dt(), &sim_obj.faults().fcc_faults,
                    chart::ControlMode::AUTONOMOUS, chart::EspPolicy::ENABLED);
                sim::FccAuditSnapshot audit;
                audit.available = true;
                audit.redundancy_mode = step_res.fcc_state.fcc_redundancy_mode;
                audit.active_lane = step_res.fcc_state.active_lane;
                audit.lane_health_mask = step_res.fcc_state.lane_health_mask;
                audit.adahrs_health_mask = step_res.fcc_state.adahrs_health_mask;
                sim_obj.step_pilot_tick(
                    step_res.actuators, step_res.radio_tx, &examiner, pilot.blackboard().phase, &audit);
                done = step_res.complete;
            }
        } else {
            const auto av = to_pilot_sensors(sim_obj.sensors());
            const auto step_res = pilot.step(
                av, sim_obj.pilot_dt(), &sim_obj.faults().fcc_faults,
                chart::ControlMode::AUTONOMOUS, chart::EspPolicy::ENABLED);
            sim::FccAuditSnapshot audit;
            audit.available = true;
            audit.redundancy_mode = step_res.fcc_state.fcc_redundancy_mode;
            audit.active_lane = step_res.fcc_state.active_lane;
            audit.lane_health_mask = step_res.fcc_state.lane_health_mask;
            audit.adahrs_health_mask = step_res.fcc_state.adahrs_health_mask;
            sim_obj.step_pilot_tick(
                step_res.actuators, step_res.radio_tx, &examiner, pilot.blackboard().phase, &audit);
            done = step_res.complete;
        }

        if (sid == "triplex_fcc_dual_fault_simplex_mon" &&
            pilot.fcc_state().mvs.redundancy_mode == static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON) &&
            sim_obj.truth().sim_time_s >= 35.0) {
            done = true;
        }
        if (done) {
            break;
        }
    }

    const sim::CheckrideReport rep = examiner.finalize();
    if (sid == "microburst_windshear_escape" &&
        !(pilot.blackboard().wind_shear_escape_triggered || pilot.blackboard().go_around_count >= 1)) {
        throw std::runtime_error("microburst_windshear_escape did not trigger go-around / wind-shear escape");
    }
    chart::MissionOutcome outcome = pilot.blackboard().outcome;
    if (sid == "triplex_fcc_dual_fault_simplex_mon" && rep.passed &&
        pilot.fcc_state().mvs.redundancy_mode == static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON)) {
        outcome = chart::MissionOutcome::SIMPLEX_SAFE_ENVELOPE_ACTIVE;
    }

    return CheckrideOutcome{
        sid,
        rep.passed,
        rep.score,
        outcome,
        pilot.blackboard().phase,
        sim_obj.truth().sim_time_s,
        rep.violations,
        pilot.fcc_state().mvs.redundancy_mode,
        pilot.fcc_state().mvs.active_lane,
        pilot.fcc_state().last_sensors.channel_healthy_mask,
    };
}

// Run a live ScenarioSpec checkride cleanly via SimSession + PilotSessionAdapter
inline CheckrideOutcome run_live_session_checkride(
    const std::string& scenario_id,
    double max_sim_seconds,
    const std::function<void(sim::SimSession&, int, bool&)>& per_tick_hook = {},
    const std::function<bool(const sim::SimSession&)>& early_done = {}) {
    auto handle = std::make_shared<PilotAdapterHandle>();
    sim::SimSession session(
        scenario_id,
        make_pilot_session_adapter(handle),
        checkride_data_dir(),
        checkride_aircraft_dir());

    const int max_steps = static_cast<int>(std::llround(max_sim_seconds / session.sim().pilot_dt()));
    for (int step = 0; step < max_steps; ++step) {
        bool stop_now = false;
        if (per_tick_hook) {
            per_tick_hook(session, step, stop_now);
        }
        if (stop_now) {
            break;
        }
        session.step_once(sim::StepPolicy::FORCE);
        if (session.last_pilot_telemetry().done) {
            break;
        }
        if (early_done && early_done(session)) {
            break;
        }
    }

    const sim::CheckrideReport rep = session.examiner_mut().finalize();
    const auto& pt = session.last_pilot_telemetry();
    return CheckrideOutcome{
        scenario_id,
        rep.passed,
        rep.score,
        pt.outcome,
        pt.phase,
        session.sim().truth().sim_time_s,
        rep.violations,
        pt.fcc_redundancy_mode,
        pt.active_lane,
        pt.adahrs_health_mask,
    };
}

}  // namespace leftseat::test
