#include "checkride_runner.hpp"

#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using namespace leftseat;

struct WeatherStressCase {
    std::string case_id;
    std::string base_live_scenario_id;
    double max_sim_seconds = 1200.0;
    chart::MissionOutcome expected_outcome = chart::MissionOutcome::FLIGHT_COMPLETE;
    std::function<void(sim::SimSession&)> configure_on_start;
    std::function<void(sim::SimSession&, double)> per_tick;
    std::function<void(const sim::SimSession&, const test::CheckrideOutcome&)> verify_post;
};

}  // namespace

int main() {
    int failures = 0;

    // -------------------------------------------------------------------------
    // 1. All 6 Curated Phase 13 All-Weather Showcase Checkrides (indices 30..35)
    // -------------------------------------------------------------------------
    const std::vector<std::string> phase13_curated_ids = {
        "squall_line_nexrad_reroute_xc",
        "freezing_rain_inversion_clear_ice_escape",
        "tahoe_blizzard_compacted_snow_rnav",
        "arctic_cold_soak_gate_to_gate_ktrk",
        "valley_extreme_heatwave_high_da_climb",
        "heavy_rain_hydroplaning_short_field_kpao",
    };

    for (const auto& replay_id : phase13_curated_ids) {
        try {
            const auto res = test::run_curated_checkride(replay_id);
            test::assert_checkride_passed(res, chart::MissionOutcome::FLIGHT_COMPLETE);
        } catch (const std::exception& ex) {
            ++failures;
            std::cerr << ex.what() << "\n";
        }
    }

    // -------------------------------------------------------------------------
    // 2. 12-Case Parameterized Multi-Weather Stress-Sweep Matrix
    // -------------------------------------------------------------------------
    const std::vector<WeatherStressCase> matrix = {
        // Case 01: KSJC ILS 30L in heavy downpour + RCC 2 standing water + gusty crosswind
        {
            "matrix_01_ksjc_ils_heavy_rain_standing_water_rcc2",
            "imc_ksjc_ils",
            650.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.surface_contamination = chart::SurfaceContamination::STANDING_WATER;
                w.airport_surface_overrides["KSJC"] = chart::SurfaceContamination::STANDING_WATER;
                w.contaminant_depth_mm = 6.0;
                for (auto& c : w.weather_cells) {
                    c.precip_type = chart::PrecipType::HEAVY_RAIN;
                    c.precip_rate_norm = 0.85;
                    c.turbulence_intensity = 0.28;
                }
                w.wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
                    318.0, 9.0, 2.5, chart::LateralDirection::RIGHT, 4.0, 6.0, 1.2, 13101});
                for (auto& c : w.weather_cells) {
                    c.wind = w.wind;
                }
                s.sim_mut().faults_mut().force_surface_contamination =
                    chart::SurfaceContamination::STANDING_WATER;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            [](const sim::SimSession& s, const test::CheckrideOutcome&) {
                if (s.examiner().metrics.min_surface_static_friction > 0.35) {
                    throw std::runtime_error("matrix_01 did not experience standing-water reduced friction");
                }
            },
        },
        // Case 02: KMRY ILS 10R in -4 C slush (RCC 2) + blocked pitot tube (synth IAS)
        {
            "matrix_02_kmry_ils_slush_rcc2_pitot_blocked",
            "triplex_adahrs_ssm_isolation",
            750.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.oat_c = -4.0;
                w.dewpoint_c = -5.0;
                w.surface_contamination = chart::SurfaceContamination::SLUSH;
                w.airport_surface_overrides["KMRY"] = chart::SurfaceContamination::SLUSH;
                for (auto& c : w.weather_cells) {
                    c.oat_sl_c = -3.0;
                    c.dewpoint_sl_c = -3.5;
                    c.precip_type = chart::PrecipType::SLEET;
                    c.precip_rate_norm = 0.55;
                }
                s.sim_mut().faults_mut().pitot_blocked = true;
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::SLUSH;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            {},
        },
        // Case 03: KSJC 30L landing on glare ICE (RCC 1, mu_static=0.12, mu_dynamic=0.08) in -10 C + crosswind
        {
            "matrix_03_ksjc_glare_ice_rcc1_antiskid_rollout",
            "imc_ksjc_ils",
            680.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.oat_c = -10.0;
                w.dewpoint_c = -14.0;
                w.surface_contamination = chart::SurfaceContamination::ICE;
                w.airport_surface_overrides["KSJC"] = chart::SurfaceContamination::ICE;
                for (auto& c : w.weather_cells) {
                    c.oat_sl_c = -10.0;
                    c.dewpoint_sl_c = -14.0;
                    c.cloud_base_msl_ft = 4500.0;
                    c.visibility_sm = 10.0;
                    c.precip_type = chart::PrecipType::NONE;
                    c.precip_rate_norm = 0.0;
                }
                w.wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
                    318.0, 4.0, 1.0, chart::LateralDirection::RIGHT, 5.0, 6.0, 0.8, 13103});
                for (auto& c : w.weather_cells) {
                    c.wind = w.wind;
                }
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::ICE;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            [](const sim::SimSession& s, const test::CheckrideOutcome&) {
                if (s.examiner().metrics.min_surface_static_friction > 0.15) {
                    throw std::runtime_error("matrix_03 did not roll out on RCC 1 glare ice (mu <= 0.12)");
                }
            },
        },
        // Case 04: KSJC ILS 30L with live freezing_rain inversion + DAL-A FCC Lane-A hardover
        {
            "matrix_04_ksjc_ils_freezing_rain_plus_fcc_lane_a_fault",
            "imc_ksjc_ils",
            650.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            {},
            [](sim::SimSession& s, double t) {
                if (t >= 3.0 && t < 3.05) {
                    (void)s.inject_chaos(sim::ChaosFaultId::FREEZING_RAIN);
                    (void)s.inject_chaos(sim::ChaosFaultId::FAULT_FCC_LANE_A);
                    // Keep ceiling at 450 ft AGL so Cat I ILS visual breakout succeeds
                    for (auto& c : s.world_mut().weather_cells) {
                        if (c.name == "ChaosFreezingRain") {
                            c.cloud_base_msl_ft = 520.0;
                        }
                    }
                }
            },
            [](const sim::SimSession&, const test::CheckrideOutcome& res) {
                if (res.final_fcc_redundancy_mode != static_cast<uint8_t>(FCC_REDUNDANCY_DEGRADED_DUPLEX)) {
                    throw std::runtime_error("matrix_04 did not isolate Lane-A into DEGRADED_DUPLEX");
                }
            },
        },
        // Case 05: Live mid-flight 54 dBZ thunderstorm_cell injection -> 4D NEXRAD reroute & 0 core penetration
        {
            "matrix_05_live_thunderstorm_cell_chaos_enroute_reroute",
            "squall_line_nexrad_reroute_xc",
            2850.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                s.world_mut().weather_cells.clear();
                s.sim_mut().invalidate_metar_cache();
            },
            [](sim::SimSession& s, double t) {
                if (t >= 6.0 && t < 6.05) {
                    (void)s.inject_chaos(sim::ChaosFaultId::THUNDERSTORM_CELL);
                }
            },
            [](const sim::SimSession& s, const test::CheckrideOutcome&) {
                if (s.examiner().metrics.max_nexrad_dbz_encountered >= 50.0) {
                    throw std::runtime_error("matrix_05 penetrated >= 50 dBZ convective storm core");
                }
            },
        },
        // Case 06: +43 C extreme_heatwave cold-and-dark gate-to-gate at KPAO (0-stroke hot start + CHT < 500 F)
        {
            "matrix_06_kpao_43c_hot_soak_gate_to_gate",
            "kpao_gate_to_gate",
            1500.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                (void)s.inject_chaos(sim::ChaosFaultId::EXTREME_HEATWAVE);
                s.world_mut().oat_c = 43.0;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            [](const sim::SimSession& s, const test::CheckrideOutcome&) {
                if (s.examiner().metrics.max_cht_f >= 500.0 || s.examiner().metrics.max_oil_temp_f >= 245.0) {
                    throw std::runtime_error("matrix_06 exceeded CHT or Oil Temp redline in +43 C heatwave");
                }
            },
        },
        // Case 07: Slush (RCC 2) + sleet cold-and-dark gate-to-gate at KPAO (soft-field slush takeoff + anti-skid)
        {
            "matrix_07_kpao_slush_sleet_gate_to_gate",
            "kpao_gate_to_gate",
            1600.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.oat_c = 2.2;
                w.dewpoint_c = 1.0;
                w.surface_contamination = chart::SurfaceContamination::SLUSH;
                w.airport_surface_overrides["KPAO"] = chart::SurfaceContamination::SLUSH;
                w.default_precip_type = chart::PrecipType::SLEET;
                w.default_precip_rate_norm = 0.45;
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::SLUSH;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            {},
        },
        // Case 08: -22 C Tahoe dry-snow blizzard RNAV 18 + live WAAS LPV -> LNAV downgrade
        {
            "matrix_08_ktvl_m22c_dry_snow_waas_lnav_downgrade",
            "tahoe_blizzard_compacted_snow_rnav",
            1150.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.oat_c = -22.0;
                w.dewpoint_c = -24.0;
                w.surface_contamination = chart::SurfaceContamination::DRY_SNOW;
                w.airport_surface_overrides["KTVL"] = chart::SurfaceContamination::DRY_SNOW;
                for (auto& c : w.weather_cells) {
                    c.oat_sl_c = -22.0 + 0.0019812 * 6268.0;
                    c.dewpoint_sl_c = c.oat_sl_c - 1.0;
                    c.cloud_base_msl_ft = 6268.0 + 900.0;
                    c.precip_rate_norm = 0.20;
                    c.visibility_sm = 3.0;
                }
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::DRY_SNOW;
                s.sim_mut().invalidate_metar_cache();
            },
            [](sim::SimSession& s, double t) {
                if (t >= 30.0 && t < 30.05) {
                    (void)s.inject_chaos(sim::ChaosFaultId::DEGRADE_WAAS);
                }
            },
            {},
        },
        // Case 09: GPS-denied KCCR VOR/DME 19R in heavy rain + wet runway + 10 kt gusty crosswind
        {
            "matrix_09_kccr_gps_denied_vor_heavy_rain_wet_crosswind",
            "kccr_vor_dme_19r_gps_denied",
            1050.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.surface_contamination = chart::SurfaceContamination::WET;
                w.airport_surface_overrides["KCCR"] = chart::SurfaceContamination::WET;
                for (auto& c : w.weather_cells) {
                    c.precip_type = chart::PrecipType::HEAVY_RAIN;
                    c.precip_rate_norm = 0.55;
                    c.visibility_sm = 2.6;
                }
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::WET;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            {},
        },
        // Case 10: Jammed flaps (0 deg) + moderate rain + wet runway + 8 kt gusting crosswind at KPAO
        {
            "matrix_10_kpao_no_flap_rain_wet_crosswind",
            "inoperable_flaps_kpao",
            600.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                auto& w = s.world_mut();
                w.surface_contamination = chart::SurfaceContamination::WET;
                w.default_precip_type = chart::PrecipType::RAIN;
                w.default_precip_rate_norm = 0.55;
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::WET;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            {},
        },
        // Case 11: KMRY ILS 10R with vacuum pump failure + alternator failure + -3 C snow & RCC 3 compacted snow
        {
            "matrix_11_kmry_ils_vacuum_alternator_fail_snow_rcc3",
            "triple_fault_kmry_ils",
            650.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                s.sim_mut().faults_mut().pitot_blocked = false;
                s.sim_mut().faults_mut().alternator_failed = false;
                (void)s.inject_chaos(sim::ChaosFaultId::BLIZZARD_SNOW_RUNWAY);
                auto& w = s.world_mut();
                w.wind = sim::WindModel::calm();
                for (auto& c : w.weather_cells) {
                    c.wind = w.wind;
                    c.turbulence_intensity = 0.05;
                    if (c.name == "ChaosBlizzardSnow") {
                        c.oat_sl_c = -3.0 + 0.0019812 * 257.0;
                        c.dewpoint_sl_c = c.oat_sl_c - 0.6;
                        c.precip_rate_norm = 0.42;
                        c.visibility_sm = 1.6;
                        c.turbulence_intensity = 0.05;
                    }
                }
                s.sim_mut().invalidate_metar_cache();
            },
            [](sim::SimSession& s, double t) {
                if (t >= 180.0 && t < 180.05) {
                    (void)s.inject_chaos(sim::ChaosFaultId::FAIL_ALTERNATOR);
                }
            },
            {},
        },
        // Case 12: Low-level wind shear (LLWS) vertical profile aloft (24 kt @ 2000 ft -> 8 kt @ surface) + wet runway
        {
            "matrix_12_kpao_llws_vertical_shear_wet_landing",
            "inoperable_flaps_kpao",
            600.0,
            chart::MissionOutcome::FLIGHT_COMPLETE,
            [](sim::SimSession& s) {
                s.sim_mut().faults_mut().flaps_inoperable = false;
                s.examiner_mut().emergency_mode = false;
                auto& w = s.world_mut();
                w.surface_contamination = chart::SurfaceContamination::WET;
                w.default_precip_type = chart::PrecipType::DRIZZLE;
                w.default_precip_rate_norm = 0.50;
                w.vertical_profile.layers = {
                    sim::AtmosphericLayer{0.0, 0.0, 345.0, 8.0},
                    sim::AtmosphericLayer{600.0, 1.5, 290.0, 15.0},
                    sim::AtmosphericLayer{1800.0, 4.0, 235.0, 24.0},
                };
                s.sim_mut().faults_mut().force_surface_contamination = chart::SurfaceContamination::WET;
                s.sim_mut().invalidate_metar_cache();
            },
            {},
            {},
        },
    };

    for (const auto& tc : matrix) {
        try {
            auto handle = std::make_shared<test::PilotAdapterHandle>();
            sim::SimSession session(
                tc.base_live_scenario_id,
                test::make_pilot_session_adapter(handle),
                test::checkride_data_dir(),
                test::checkride_aircraft_dir());
            if (tc.configure_on_start) {
                tc.configure_on_start(session);
                if (handle->pilot) {
                    handle->pilot->mutable_blackboard().surface_contamination =
                        session.world().surface_contamination;
                    handle->pilot->mutable_blackboard().runway_rcc =
                        chart::surface_contamination_rcc(session.world().surface_contamination);
                }
            }

            const int max_steps =
                static_cast<int>(std::llround(tc.max_sim_seconds / session.sim().pilot_dt()));
            for (int step = 0; step < max_steps; ++step) {
                if (tc.per_tick) {
                    tc.per_tick(session, session.sim().truth().sim_time_s);
                }
                session.step_once(sim::StepPolicy::FORCE);
                if (session.last_pilot_telemetry().done) {
                    break;
                }
            }

            const sim::CheckrideReport rep = session.examiner_mut().finalize();
            const auto& pt = session.last_pilot_telemetry();
            const test::CheckrideOutcome out{
                tc.case_id,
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
            test::assert_checkride_passed(out, tc.expected_outcome);
            if (tc.verify_post) {
                tc.verify_post(session, out);
            }
        } catch (const std::exception& ex) {
            ++failures;
            std::cerr << ex.what() << "\n";
        }
    }

    return failures == 0 ? 0 : 1;
}
