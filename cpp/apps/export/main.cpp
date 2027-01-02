#include "common/pilot_adapter.hpp"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/pilot/executive/flight_mission.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/examiner.hpp"
#include "leftseat/sim/scenarios.hpp"
#include "leftseat/sim/simulation.hpp"
#include "leftseat/sim/world.hpp"

#include <zlib.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_set>
#include <vector>

namespace {

namespace fs = std::filesystem;
using namespace leftseat;

void copy_ascii4(char dst[4], const std::string& src) noexcept {
    std::memset(dst, 0, 4);
    const std::size_t n = std::min<std::size_t>(4u, src.size());
    if (n > 0) {
        std::copy_n(src.data(), n, dst);
    }
}

std::string to_upper_copy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char ch) {
        return static_cast<char>(std::toupper(ch));
    });
    return s;
}

std::vector<std::uint8_t> gzip_compress(const std::vector<std::uint8_t>& raw) {
    z_stream zs{};
    if (deflateInit2(&zs, Z_DEFAULT_COMPRESSION, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
        throw std::runtime_error("deflateInit2 failed");
    }
    zs.next_in = const_cast<Bytef*>(reinterpret_cast<const Bytef*>(raw.data()));
    zs.avail_in = static_cast<uInt>(raw.size());

    std::vector<std::uint8_t> out;
    out.resize(compressBound(static_cast<uLong>(raw.size())) + 64u);
    zs.next_out = reinterpret_cast<Bytef*>(out.data());
    zs.avail_out = static_cast<uInt>(out.size());

    const int rc = deflate(&zs, Z_FINISH);
    if (rc != Z_STREAM_END) {
        deflateEnd(&zs);
        throw std::runtime_error("deflate(Z_FINISH) failed");
    }
    out.resize(zs.total_out);
    deflateEnd(&zs);
    return out;
}

std::uint32_t compute_faults_mask(
    const sim::C172PSimulation& sim,
    const sim::WorldModel& world,
    const sim::AtcEngine* atc) noexcept {
    const auto& f = sim.faults();
    std::uint32_t m = 0u;
    if (f.force_carb_icing_rate > 0.0 || sim.engine().carb_ice_fraction() > 0.08) m |= (1u << 0);
    if (f.pitot_blocked) m |= (1u << 1);
    if (f.vacuum_pump_failed) m |= (1u << 2);
    if (f.alternator_failed) m |= (1u << 3);
    if (f.engine_seized) m |= (1u << 4);
    if (std::any_of(world.weather_cells.begin(), world.weather_cells.end(), [&](const auto& c) {
            return c.visibility_sm <= 0.6 && c.cloud_base_msl_ft <= world.primary_airport().elevation_ft + 250.0;
        })) {
        m |= (1u << 5);
    }
    if (atc) {
        if (std::any_of(atc->traffic.aircraft.begin(), atc->traffic.aircraft.end(), [](const auto& ac) {
                return ac.active && ac.stage == sim::TrafficPatternStage::RUNWAY_INCURSION;
            })) {
            m |= (1u << 6);
        }
        if (atc->deny_bravo_transition) m |= (1u << 14);
        if (std::any_of(atc->traffic.aircraft.begin(), atc->traffic.aircraft.end(), [](const auto& ac) {
                return ac.active && ac.icao_hex == "A88888";
            })) {
            m |= (1u << 18);
        }
        if (atc->radar_vector_stage != sim::RadarVectorStage::NONE) m |= (1u << 19);
        if (std::any_of(atc->traffic.aircraft.begin(), atc->traffic.aircraft.end(), [](const auto& ac) {
                return ac.active && ac.icao_hex == "A77777";
            })) {
            m |= (1u << 20);
        }
    }
    if (f.static_port_blocked) m |= (1u << 7);
    if (f.oil_pump_failed) m |= (1u << 8);
    if (f.flaps_inoperable) m |= (1u << 9);
    if (std::any_of(world.weather_cells.begin(), world.weather_cells.end(), [](const auto& c) {
            return c.downdraft_fpm >= 500.0;
        })) {
        m |= (1u << 10);
    }
    if (f.gps_failed) m |= (1u << 12);
    if (f.waas_lpv_degraded) m |= (1u << 13);
    if (f.force_airframe_icing_rate > 0.0 || sim.airframe_ice_fraction() > 0.08) m |= (1u << 15);
    if (f.fuel_leak_side.has_value() && f.fuel_leak_rate_gph > 0.0) m |= (1u << 16);
    if (f.force_surface_contamination.value_or(world.surface_contamination) !=
        chart::SurfaceContamination::DRY) {
        m |= (1u << 17);
    }
    if (f.fcc_faults.lane_fault_mode[0] != FCC_FAULT_NONE) m |= (1u << 21);
    if (f.fcc_faults.lane_fault_mode[1] != FCC_FAULT_NONE) m |= (1u << 22);
    if (f.fcc_faults.lane_fault_mode[2] != FCC_FAULT_NONE) m |= (1u << 23);
    if (std::any_of(world.weather_cells.begin(), world.weather_cells.end(), [](const auto& c) {
            return c.is_convective && c.effective_nexrad_dbz() >= 48.0;
        })) {
        m |= (1u << 24);
    }
    if (sim.truth().env.precip_type == chart::PrecipType::FREEZING_RAIN) m |= (1u << 25);
    if (sim.truth().env.precip_type == chart::PrecipType::SNOW) m |= (1u << 26);
    if (world.oat_c >= 38.0) m |= (1u << 27);
    if (world.oat_c <= -12.0) m |= (1u << 28);
    return m;
}

struct RecordedStateSnapshot {
    double sim_time_s = 0.0;
    double alt_agl_ft = 0.0;
    double rpm = 0.0;
    double visibility_sm = 10.0;
    bool weight_on_wheels = true;
    bool engine_started = false;
    bool started_cold_and_dark = false;
    bool shutdown_secured = false;
    bool engine_seized = false;
    chart::FlightPhase phase = chart::FlightPhase::ColdAndDark;
    chart::MissionOutcome outcome = chart::MissionOutcome::IN_PROGRESS;
    chart::HoldingEntryType holding_entry_type = chart::HoldingEntryType::NONE;
    std::uint16_t squawk_code = 1200;
    std::uint8_t fcc_redundancy_mode = 0;
    std::uint8_t adahrs_health_mask = 0x07u;
    bool pitot_fault = false;
    bool static_fault = false;
    bool vac_fault = false;
    bool partial_panel = false;
    bool alt_failed = false;
    bool load_shed = false;
    bool elec_blackout = false;
    bool flaps_inop = false;
    bool low_oil = false;
    bool ua_active = false;
    bool efato_trig = false;
    bool efato_turn_rej = false;
    bool engine_fail_det = false;
    bool water_ditch = false;
    bool cruise_leaned = false;
    bool ils_loc = false;
    bool ils_gs = false;
    bool airspace_reroute = false;
    bool lpv_downgraded = false;
    bool missed_hold = false;
    bool airframe_ice = false;
    bool mtn_wave = false;
    bool fuel_balance = false;
    bool radar_vectors = false;
    bool storm_avoid = false;
    bool cold_warmup = false;
    bool thermal_cooling = false;
    bool cold_temp_corr = false;
    bool antiskid = false;
    bool has_assigned_taxi = false;
    std::vector<std::string> assigned_taxi_route;
    std::vector<std::string> events;
    std::vector<sim::TouchdownRecord> touchdowns;
};

std::vector<chart::LsrbHighlight> extract_highlights(
    const std::vector<RecordedStateSnapshot>& snaps,
    const std::vector<chart::LsrbHighlight>& custom_marks) {
    std::vector<chart::LsrbHighlight> marks = custom_marks;
    std::unordered_set<std::string> seen_keys;
    for (const auto& m : marks) {
        seen_keys.insert(m.label);
    }

    auto add_once = [&](const std::string& key, double sim_t, const std::string& label, chart::HighlightKind kind) {
        if (seen_keys.insert(key).second) {
            marks.push_back(chart::LsrbHighlight{std::round(sim_t * 10.0) / 10.0, kind, label});
        }
    };

    const bool has_custom_efato = std::any_of(marks.begin(), marks.end(), [](const auto& m) {
        return m.label.find("EFATO") != std::string::npos || m.label.find("Seized") != std::string::npos;
    });

    bool ever_on_ground = false;
    bool has_lifted_off = false;
    bool has_touched_down = false;
    bool prev_wow = true;
    std::size_t prev_td_count = 0;
    const bool started_cold = !snaps.empty() && snaps.front().started_cold_and_dark;
    int divert_count = 0;
    int ua_rec_count = 0;
    bool ua_episode_open = false;

    for (const auto& fr : snaps) {
        const double t = fr.sim_time_s;
        std::unordered_set<std::string> evs(fr.events.begin(), fr.events.end());

        if (fr.weight_on_wheels) ever_on_ground = true;
        if (started_cold && t > 0.5 && fr.engine_started && fr.rpm > 650.0) {
            add_once("engine_start", t, "Engine Start", chart::HighlightKind::MILESTONE);
        }
        if (evs.count("CARB_ICE_DETECTED_CLEARING") || evs.count("CRUISE_CARB_ICE_DETECTED_HEAT_ON")) {
            add_once("carb_ice", t, "Carb Ice Detected", chart::HighlightKind::WARNING);
        }
        if (evs.count("CARB_ICE_CLEARED_HEAT_OFF")) {
            add_once("carb_ice_clear", t, "Carb Ice Cleared", chart::HighlightKind::RECOVERY);
        }
        if (evs.count("PLUG_BURNOFF_STARTED") || fr.phase == chart::FlightPhase::PlugBurnoff) {
            add_once("plug_burnoff", t, "Fouled Plug Burnoff", chart::HighlightKind::WARNING);
        }
        if (evs.count("MAG_CHECK_PASSED") && seen_keys.count("plug_burnoff")) {
            add_once("mag_retest_pass", t, "Mag Re-Test Passed", chart::HighlightKind::RECOVERY);
        }
        if (evs.count("RUNUP_PASSED")) {
            add_once("runup_pass", t, "Run-Up Passed", chart::HighlightKind::MILESTONE);
        }
        if (fr.phase == chart::FlightPhase::TakeoffRoll) {
            add_once("takeoff_roll", t, "Takeoff Roll", chart::HighlightKind::MILESTONE);
        }
        if (ever_on_ground && !has_lifted_off && !fr.weight_on_wheels && fr.alt_agl_ft > 3.0) {
            has_lifted_off = true;
            add_once("liftoff", t, "Liftoff", chart::HighlightKind::MILESTONE);
        }
        if ((fr.vac_fault || fr.partial_panel) && !fr.efato_trig && !fr.engine_seized) {
            add_once("partial_panel", t,
                     fr.visibility_sm < 3.0 ? "Partial-Panel IMC" : "Vacuum Lost (Partial-Panel)",
                     chart::HighlightKind::EMERGENCY);
        }
        if (fr.pitot_fault) {
            add_once("pitot_fault", t, "Pitot Fault (Synth IAS)", chart::HighlightKind::WARNING);
        }
        if (fr.static_fault || evs.count("STATIC_PORT_BLOCKED_GPS_ALT_ACTIVE")) {
            add_once("static_port_fault", t, "Static Port Blocked (GPS Alt)", chart::HighlightKind::WARNING);
        }
        if (evs.count("STATIC_PORT_BLOCKED_RECOVERED")) {
            add_once("static_port_recovered", t, "Static Port Cleared", chart::HighlightKind::RECOVERY);
        }
        if (fr.alt_failed || evs.count("ALTERNATOR_LOW_VOLTS_RESET_ATTEMPT")) {
            add_once("alt_failed", t, "Alternator Failed (Reset)", chart::HighlightKind::WARNING);
        }
        if (fr.load_shed || evs.count("ALTERNATOR_FAILED_LOAD_SHED_ACTIVE")) {
            add_once("alt_load_shed", t, "Alternator Load Shed", chart::HighlightKind::EMERGENCY);
        }
        if (fr.elec_blackout || evs.count("ELECTRICAL_BLACKOUT_STEAM_GAUGES_ONLY")) {
            add_once("elec_blackout", t, "Electrical Blackout (Steam Gauges)", chart::HighlightKind::EMERGENCY);
        }
        if (fr.flaps_inop) {
            add_once("flaps_inop", t, "Flaps Inoperable (No-Flap Mode)", chart::HighlightKind::WARNING);
        }
        if (fr.low_oil || evs.count("INFLIGHT_LOW_OIL_PRESSURE_PRECAUTIONARY_DIVERSION")) {
            add_once("low_oil_diversion", t, "Low Oil Pressure Diversion", chart::HighlightKind::EMERGENCY);
        }
        if ((evs.count("AUTO_STALL_UPSET_RECOVERY_ENGAGED") || (fr.ua_active && !evs.count("ENGAGE_LEFTSEAT_UA_RECOVERY"))) &&
            !seen_keys.count("ua_engage")) {
            add_once("ua_engage", t, "Stall / UA Recovery Engaged", chart::HighlightKind::EMERGENCY);
            ua_episode_open = true;
        }
        if (evs.count("ENGAGE_LEFTSEAT_UA_RECOVERY") && !seen_keys.count("ua_inverted")) {
            add_once("ua_inverted", t, "Inverted Upset Recovery", chart::HighlightKind::EMERGENCY);
            ua_episode_open = true;
        }
        if (fr.ua_active) ua_episode_open = true;
        if (ua_episode_open && !fr.ua_active && evs.count("UNUSUAL_ATTITUDE_RECOVERED")) {
            ua_episode_open = false;
            ++ua_rec_count;
            add_once("ua_recovered_" + std::to_string(ua_rec_count), t,
                     ua_rec_count == 1 ? "Stall Recovered" : ("Upset Recovered (#" + std::to_string(ua_rec_count) + ")"),
                     chart::HighlightKind::RECOVERY);
        }
        if (fr.efato_trig && !has_custom_efato) {
            add_once("efato", t, "EFATO Engine Loss", chart::HighlightKind::EMERGENCY);
        }
        if (fr.engine_fail_det && !fr.efato_trig && !fr.water_ditch && !has_custom_efato) {
            add_once("engine_out", t, "Engine Failure (Dead-Stick Glide)", chart::HighlightKind::EMERGENCY);
        }
        if (evs.count("ENGINE_RESTART_FAILED_COMMITTING_DEAD_STICK")) {
            add_once("dead_stick_commit", t, "Restart Failed (Dead-Stick)", chart::HighlightKind::WARNING);
        }
        if (fr.water_ditch || fr.phase == chart::FlightPhase::WaterDitching) {
            add_once("water_ditching", t, "Water Ditching Initiated", chart::HighlightKind::EMERGENCY);
        }
        if (fr.efato_turn_rej) {
            add_once("turnback_rejected", t, "180° Turnback Rejected", chart::HighlightKind::RECOVERY);
        }

        std::vector<std::string> sorted_evs(evs.begin(), evs.end());
        std::sort(sorted_evs.begin(), sorted_evs.end());
        for (const auto& e : sorted_evs) {
            if (e.rfind("VFR_INTO_IMC_ABORTING_", 0) == 0) {
                add_once("vfr_imc_abort", t, "VFR-into-IMC Escape", chart::HighlightKind::EMERGENCY);
            } else if (e.rfind("DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_", 0) == 0) {
                add_once("alt_below_mins", t, "Alternate Below Minimums", chart::HighlightKind::WARNING);
            } else if (e.rfind("DIVERTING_TO_", 0) == 0 && divert_count < 2) {
                const std::string icao = e.substr(std::strlen("DIVERTING_TO_"), 4);
                if (!icao.empty() && seen_keys.count("divert_" + icao) == 0) {
                    ++divert_count;
                    add_once("divert_" + icao, t, "Diverting -> " + icao, chart::HighlightKind::MILESTONE);
                }
            } else if (e.rfind("WIND_DIVERSION_TO_", 0) == 0) {
                const std::string icao = e.substr(std::strlen("WIND_DIVERSION_TO_"), 4);
                add_once("wind_diversion", t, "Wind Diversion -> " + icao, chart::HighlightKind::RECOVERY);
            } else if (e.rfind("MISSED_APPROACH_HOLD_ESTABLISHED_", 0) == 0) {
                add_once("missed_hold_est", t, "Published Hold Established", chart::HighlightKind::MILESTONE);
            } else if (e.rfind("MISSED_HOLD_CIRCUIT_COMPLETE_", 0) == 0) {
                add_once("missed_hold_done", t, "Hold Circuit Complete", chart::HighlightKind::SUCCESS);
            } else if (e.find("PATTERN_RIGHT_DOWNWIND") != std::string::npos) {
                add_once("right_traffic", t, "Right Traffic Downwind", chart::HighlightKind::MILESTONE);
            } else if (e.rfind("FAR91113_AVOID_", 0) == 0) {
                add_once("far91113_" + e, t, "FAR 91.113 Avoid", chart::HighlightKind::WARNING);
            } else if (e.rfind("GROUND_TRAFFIC_REROUTE_AVOID_", 0) == 0) {
                add_once("ground_reroute", t, "Dynamic Parallel Taxiway Reroute", chart::HighlightKind::RECOVERY);
            } else if (e.rfind("GROUND_TRAFFIC_YIELD_", 0) == 0) {
                add_once("ground_yield", t, "Ground Traffic Yield Standoff", chart::HighlightKind::WARNING);
            }
        }

        if (evs.count("GO_AROUND_WIND_SHEAR_ESCAPE")) {
            add_once("windshear_escape", t, "Wind-Shear Escape", chart::HighlightKind::EMERGENCY);
        } else if (fr.phase == chart::FlightPhase::GoAround) {
            add_once("go_around", t, "Missed Approach Go-Around", chart::HighlightKind::WARNING);
        }
        if (fr.cruise_leaned) add_once("cruise_lean", t, "Peak-EGT Cruise Lean", chart::HighlightKind::MILESTONE);
        if (fr.ils_loc) add_once("ils_loc", t, "ILS Localizer Captured", chart::HighlightKind::MILESTONE);
        if (fr.ils_gs) add_once("ils_gs", t, "ILS Glideslope Captured", chart::HighlightKind::MILESTONE);
        if (fr.airspace_reroute) add_once("bravo_reroute", t, "Class B Denied -> 3D A* Reroute", chart::HighlightKind::WARNING);
        if (fr.lpv_downgraded) add_once("lpv_downgrade", t, "WAAS Degraded (LPV -> LNAV)", chart::HighlightKind::WARNING);
        if (fr.missed_hold && fr.holding_entry_type != chart::HoldingEntryType::NONE) {
            add_once("missed_hold_est", t, "Published Hold Established", chart::HighlightKind::MILESTONE);
        }
        if (fr.airframe_ice) add_once("airframe_ice_det", t, "Structural Wing Ice Detected", chart::HighlightKind::EMERGENCY);
        if (evs.count("AIRFRAME_ICING_ESCAPED_WARM_AIR")) add_once("airframe_ice_clear", t, "Warm-Air Escape (Ice Shed)", chart::HighlightKind::RECOVERY);
        if (fr.mtn_wave) add_once("mtn_wave_escape", t, "Mountain Lee-Wave Escape", chart::HighlightKind::WARNING);
        if (fr.fuel_balance) add_once("fuel_balance", t, "Active Fuel Tank Balancing", chart::HighlightKind::MILESTONE);
        if (evs.count("SOFT_FIELD_GROUND_EFFECT_ACCEL")) add_once("soft_field_ge", t, "Soft-Field Ground Effect", chart::HighlightKind::MILESTONE);
        if (fr.squawk_code != 1200) {
            char sqbuf[40];
            (void)std::snprintf(sqbuf, sizeof(sqbuf), "Radar Contact (Squawk %04u)", static_cast<unsigned>(fr.squawk_code));
            add_once("tracon_radar_contact", t, sqbuf, chart::HighlightKind::MILESTONE);
        }
        if (fr.phase == chart::FlightPhase::RadarVectors || fr.radar_vectors) {
            add_once("tracon_vectors", t, "TRACON MVA Radar Vectors", chart::HighlightKind::MILESTONE);
        }
        if (fr.fcc_redundancy_mode == 1u) {
            add_once("fcc_duplex", t, "FCC MVS Failover -> Degraded Duplex", chart::HighlightKind::WARNING);
        } else if (fr.fcc_redundancy_mode == 2u) {
            add_once("fcc_simplex", t, "FCC Dual-Fault -> MON Simplex", chart::HighlightKind::EMERGENCY);
        }
        if (fr.adahrs_health_mask != 0x07u) {
            add_once("adahrs_iso", t, "ADAHRS Channel Isolated", chart::HighlightKind::WARNING);
        }
        if (fr.storm_avoid || evs.count("ENROUTE_NEXRAD_CONVECTIVE_REROUTE")) {
            add_once("nexrad_reroute", t, "4D FIS-B NEXRAD Storm Reroute", chart::HighlightKind::WARNING);
        }
        if (fr.cold_warmup || evs.count("COLD_OIL_WARMUP_HOLD_STARTED")) {
            add_once("cold_oil_warmup", t, "1000 RPM Cold-Oil Warmup Hold", chart::HighlightKind::MILESTONE);
        }
        if (evs.count("COLD_OIL_WARMUP_COMPLETE")) {
            add_once("cold_oil_warm_ok", t, "Oil Warmed >= 75 F (Run-Up Ready)", chart::HighlightKind::RECOVERY);
        }
        if (fr.thermal_cooling || evs.count("THERMAL_COOLING_CLIMB_ENGAGED")) {
            add_once("thermal_cooling", t, "Thermal CHT/Oil Cooling Climb", chart::HighlightKind::WARNING);
        }
        if (fr.cold_temp_corr) {
            add_once("cold_temp_corr", t, "AIM 7-3-1 Cold-Temp Alt Correction", chart::HighlightKind::MILESTONE);
        }
        if (fr.antiskid && fr.weight_on_wheels && has_touched_down) {
            add_once("antiskid_rollout", t, "TALPA Anti-Skid Braking Active", chart::HighlightKind::RECOVERY);
        }

        if (fr.touchdowns.size() > prev_td_count) {
            const auto& td = fr.touchdowns.back();
            char tdbuf[96];
            if (td.kind == chart::TouchdownKind::WATER_DITCHING) {
                (void)std::snprintf(tdbuf, sizeof(tdbuf), "Water Ditching Touchdown (%.0f fpm)", td.sink_rate_fpm);
            } else if (td.kind == chart::TouchdownKind::OFF_FIELD) {
                (void)std::snprintf(tdbuf, sizeof(tdbuf), "Off-Field Touchdown (%.0f fpm)", td.sink_rate_fpm);
            } else {
                (void)std::snprintf(tdbuf, sizeof(tdbuf), "Touchdown RWY %s (%.0f fpm)", td.runway_end_id.c_str(), td.sink_rate_fpm);
            }
            add_once("td_" + std::to_string(fr.touchdowns.size()), td.sim_time_s, tdbuf, chart::HighlightKind::SUCCESS);
            has_touched_down = true;
        } else if (has_lifted_off && !has_touched_down && !prev_wow && fr.weight_on_wheels) {
            add_once("touchdown_generic", t, "Touchdown", chart::HighlightKind::SUCCESS);
            has_touched_down = true;
        }

        if (fr.shutdown_secured || evs.count("SHUTDOWN_COMPLETE")) {
            add_once("shutdown", t, "Shutdown & Secured", chart::HighlightKind::SUCCESS);
        }

        prev_wow = fr.weight_on_wheels;
        prev_td_count = fr.touchdowns.size();
    }

    std::sort(marks.begin(), marks.end(),
              [](const chart::LsrbHighlight& a, const chart::LsrbHighlight& b) {
                  return a.sim_time_s < b.sim_time_s;
              });
    return marks;
}

struct ExportJobResult {
    chart::LsmnEntry manifest_entry;
    bool passed = false;
    double score = 0.0;
    std::size_t violation_count = 0;
    std::vector<sim::CheckrideViolation> violations;
    chart::MissionOutcome outcome = chart::MissionOutcome::IN_PROGRESS;
    chart::FlightPhase phase = chart::FlightPhase::ColdAndDark;
    double wall_s = 0.0;
};

struct FrameBuildTracker {
    std::size_t last_event_count = 0;
    std::size_t last_radio_count = 0;
    std::size_t last_td_count = 0;
    std::size_t last_viol_count = 0;
    std::uint16_t last_bt_seq = 0;
    std::uint16_t last_taxi_seq = 0;
    chart::FlightPhase last_phase = chart::FlightPhase::ColdAndDark;
    std::size_t frames_since_keyframe = 0;
};

std::vector<std::uint8_t> build_replay_lsfb_frame(
    const sim::CuratedReplaySpec& spec,
    const sim::C172PSimulation& sim,
    const pilot::executive::GateToGatePilot& pilot,
    const sim::CheckrideExaminer& examiner,
    const sim::WorldModel& world,
    const sim::AtcEngine* atc,
    const std::vector<std::string>& server_events,
    chart::ControlMode control_mode,
    sim::FrameDetail frame_detail,
    const sim::CheckrideReport* final_report,
    FrameBuildTracker& tracker) {
    const auto& t = sim.truth();
    const auto& s = sim.sensors();
    const auto& a = sim.actuators();
    const bool control_mode_manual = (control_mode == chart::ControlMode::MANUAL);
    const auto mind = pilot.mind_telemetry(control_mode);
    const auto p = apps::build_session_telemetry(pilot, mind, pilot.last_status() != pilot::executive::Status::RUNNING);
    const sim::CheckrideReport rep = final_report ? *final_report : examiner.snapshot();
    const auto& m = rep.metrics;

    std::vector<std::string> merged_events = p.events;
    merged_events.insert(merged_events.end(), server_events.begin(), server_events.end());

    const bool seq_changed =
        (mind.bt_seq != tracker.last_bt_seq) ||
        (mind.taxi_seq != tracker.last_taxi_seq) ||
        (p.phase != tracker.last_phase);
    const bool is_keyframe =
        (frame_detail == sim::FrameDetail::FULL_TLV) || seq_changed || (tracker.frames_since_keyframe >= 10u);

    if (is_keyframe) {
        tracker.frames_since_keyframe = 0;
    } else {
        ++tracker.frames_since_keyframe;
    }

    const auto [w_dir, w_spd] = chart::wind_ne_fps_to_from_kt(
        chart::WindVectorNE{t.env.wind_north_fps, t.env.wind_east_fps});

    LsfbHeader_t hdr{};
    lsfb_header_init(&hdr);
    hdr.flags = static_cast<uint16_t>(
        LSFB_FLAG_REPLAY_MODE | (is_keyframe ? LSFB_FLAG_KEYFRAME_FULL_TLV : 0u));

    hdr.sim_time_s = t.sim_time_s;
    hdr.lat_deg = t.lat_deg;
    hdr.lon_deg = t.lon_deg;
    hdr.alt_msl_ft = static_cast<float>(t.alt_msl_ft);
    hdr.alt_agl_ft = static_cast<float>(t.alt_agl_ft);
    hdr.heading_true_deg = static_cast<float>(t.heading_true_deg);
    hdr.pitch_deg = static_cast<float>(t.pitch_deg);
    hdr.roll_deg = static_cast<float>(t.roll_deg);
    hdr.tas_kt = static_cast<float>(t.tas_kt);
    hdr.ias_kt = static_cast<float>(s.ias_kt);
    hdr.groundspeed_kt = static_cast<float>(t.groundspeed_kt);
    hdr.vertical_speed_fpm = static_cast<float>(t.vertical_speed_fpm);
    hdr.load_factor_g = static_cast<float>(t.load_factor_g);
    hdr.alpha_deg = static_cast<float>(t.alpha_deg);
    hdr.rpm = static_cast<float>(t.rpm);
    hdr.oil_pressure_psi = static_cast<float>(t.oil_pressure_psi);
    hdr.oil_temp_f = static_cast<float>(t.oil_temp_f);
    hdr.cht_f = static_cast<float>(t.cht_f);
    hdr.egt_f = static_cast<float>(t.egt_f);

    hdr.bus_voltage_v = static_cast<float>(t.bus_voltage_v);
    hdr.ammeter_a = static_cast<float>(t.battery_current_a);
    hdr.fuel_left_gal = static_cast<float>(t.fuel_left_gal);
    hdr.fuel_right_gal = static_cast<float>(t.fuel_right_gal);
    hdr.wind_from_deg = static_cast<float>(w_dir);
    hdr.wind_speed_kt = static_cast<float>(w_spd);
    hdr.visibility_sm = static_cast<float>(t.env.visibility_sm);
    hdr.ceiling_agl_ft = static_cast<float>(t.env.ceiling_agl_ft);
    hdr.gross_weight_lbs = static_cast<float>(t.gross_weight_lbs);
    hdr.cg_x_in = static_cast<float>(t.cg_x_in);
    hdr.airframe_ice_fraction = static_cast<float>(t.airframe_ice_fraction);
    hdr.orographic_vertical_fpm = static_cast<float>(t.env.orographic_vertical_fpm);

    hdr.time_warp = 1.0f;
    hdr.checkride_score = static_cast<float>(rep.score);
    hdr.fd_pitch_deg = p.fd_pitch_deg;
    hdr.fd_roll_deg = p.fd_roll_deg;

    uint32_t tf = 0u;
    if (t.weight_on_wheels) tf |= LSFB_TRUTH_WOW;
    if (t.prop_windmilling) tf |= LSFB_TRUTH_PROP_WINDMILLING;
    tf |= (static_cast<uint32_t>(chart::surface_to_lsfb(t.env.surface_type)) << LSFB_TRUTH_RWY_SURFACE_SHIFT) &
          LSFB_TRUTH_RWY_SURFACE_MASK;
    if (rep.passed) tf |= LSFB_TRUTH_CHECKRIDE_PASSED;
    if (m.started_cold_and_dark) tf |= LSFB_TRUTH_COLD_AND_DARK;
    if (m.engine_started) tf |= LSFB_TRUTH_ENGINE_STARTED;
    if (m.took_off) tf |= LSFB_TRUTH_TOOK_OFF;
    if (m.landed_on_runway) tf |= LSFB_TRUTH_LANDED_ON_RWY;
    if (m.exited_runway) tf |= LSFB_TRUTH_EXITED_RWY;
    if (m.returned_to_parking) tf |= LSFB_TRUTH_RETURNED_PARKING;
    if (m.shutdown_secured) tf |= LSFB_TRUTH_SHUTDOWN_SECURED;
    if (m.runup_mag_right_checked) tf |= LSFB_TRUTH_RUNUP_MAG_R;
    if (m.runup_mag_left_checked) tf |= LSFB_TRUTH_RUNUP_MAG_L;
    if (m.runup_carb_heat_checked) tf |= LSFB_TRUTH_RUNUP_CARB_HEAT;
    if (m.carb_heat_used_on_approach) tf |= LSFB_TRUTH_CARB_HEAT_APP;
    if (m.high_da_mixture_leaned) tf |= LSFB_TRUTH_HIGH_DA_LEANED;
    if (p.fd_active) tf |= LSFB_TRUTH_FD_ACTIVE;
    tf |= (static_cast<uint32_t>(chart::flight_phase_to_wire_u8(p.phase)) << LSFB_TRUTH_PHASE_SHIFT) &
          LSFB_TRUTH_PHASE_MASK;
    hdr.truth_flags = tf;
    hdr.active_faults_mask = compute_faults_mask(sim, world, atc);

    hdr.inst_ias_kt = static_cast<float>(s.ias_kt);
    hdr.inst_altimeter_ft = static_cast<float>(s.altimeter_ft);
    hdr.inst_vsi_fpm = static_cast<float>(s.vsi_fpm);
    hdr.inst_attitude_pitch_deg = static_cast<float>(s.attitude_pitch_deg);
    hdr.inst_attitude_roll_deg = static_cast<float>(s.attitude_roll_deg);
    hdr.inst_dg_heading_deg = static_cast<float>(s.dg_heading_deg);
    hdr.inst_vacuum_inhg = static_cast<float>(s.vacuum_inhg);
    hdr.inst_turn_rate_dps = static_cast<float>(s.turn_rate_dps);
    hdr.inst_slip_ball_norm = static_cast<float>(s.slip_ball_norm);
    hdr.inst_mag_compass_deg = static_cast<float>(s.mag_compass_deg);
    hdr.inst_tach_rpm = static_cast<float>(s.tach_rpm);
    hdr.inst_oil_pressure_psi = static_cast<float>(s.oil_pressure_psi);
    hdr.inst_oil_temp_f = static_cast<float>(s.oil_temp_f);
    hdr.inst_cht_f = static_cast<float>(s.cht_f);
    hdr.inst_egt_f = static_cast<float>(s.egt_f);
    hdr.inst_fuel_left_gal = static_cast<float>(s.fuel_left_gal);
    hdr.inst_fuel_right_gal = static_cast<float>(s.fuel_right_gal);
    hdr.inst_fuel_flow_gph = static_cast<float>(s.fuel_flow_gph);
    hdr.inst_engine_roughness_g = static_cast<float>(s.engine_roughness_g);
    hdr.inst_bus_voltage_v = static_cast<float>(s.bus_voltage_v);
    hdr.inst_ammeter_a = static_cast<float>(s.ammeter_a);
    hdr.inst_flaps_position_deg = static_cast<float>(s.flaps_position_deg);
    hdr.inst_oat_c = static_cast<float>(s.oat_c);
    hdr.inst_gps_groundspeed_kt = static_cast<float>(s.gps_groundspeed_kt);
    hdr.inst_gps_track_deg = static_cast<float>(s.gps_track_deg);
    hdr.inst_radar_alt_agl_ft = static_cast<float>(s.radar_alt_agl_ft);
    hdr.inst_ils_loc_dots = static_cast<float>(s.ils_loc_dots);
    hdr.inst_ils_gs_dots = static_cast<float>(s.ils_gs_dots);
    hdr.inst_vor_cdi_dots = static_cast<float>(s.vor_cdi_dots);
    hdr.inst_dme_nm = static_cast<float>(s.dme_nm);

    uint32_t iflags = 0u;
    if (s.avionics_powered) iflags |= LSFB_INST_AVIONICS_PWR;
    if (s.turn_coord_powered) iflags |= LSFB_INST_TC_PWR;
    if (s.low_volts_annunciator) iflags |= LSFB_INST_LOW_VOLTS;
    if (s.engine_audible_firing) iflags |= LSFB_INST_ENGINE_FIRING;
    if (s.gps_valid) iflags |= LSFB_INST_GPS_VALID;
    if (s.gps_waas_lpv_valid) iflags |= LSFB_INST_WAAS_LPV;
    if (s.runway_in_sight) iflags |= LSFB_INST_RWY_IN_SIGHT;
    if (s.radar_alt_valid) iflags |= LSFB_INST_RADALT_VALID;
    if (s.ils_valid) iflags |= LSFB_INST_ILS_VALID;
    if (s.ils_gs_valid) iflags |= LSFB_INST_ILS_GS_VALID;
    if (s.vor_valid) iflags |= LSFB_INST_VOR_VALID;
    if (s.stall_warning_horn) iflags |= LSFB_INST_STALL_HORN;
    if (s.weight_on_wheels) iflags |= LSFB_INST_WOW;
    const uint32_t vor_tf = static_cast<uint32_t>(s.vor_to_from);
    iflags |= (vor_tf << LSFB_INST_VOR_TF_SHIFT) & LSFB_INST_VOR_TF_MASK;
    hdr.inst_flags = iflags;
    hdr.vor_radial_deg = static_cast<float>(s.vor_radial_deg);
    copy_ascii4(hdr.ils_ident, s.ils_ident);
    copy_ascii4(hdr.vor_ident, s.vor_ident);

    hdr.act_aileron = a.aileron;
    hdr.act_elevator = a.elevator;
    hdr.act_rudder = a.rudder;
    hdr.act_elevator_trim = a.elevator_trim;
    hdr.act_left_brake = a.left_brake;
    hdr.act_right_brake = a.right_brake;
    hdr.act_throttle = a.throttle;
    hdr.act_mixture = a.mixture;
    hdr.act_kollsman_inhg = a.kollsman_inhg;
    hdr.act_com_freq_mhz = a.com_freq_mhz;
    hdr.act_nav_freq_mhz = a.nav_freq_mhz;
    hdr.act_obs_deg = a.obs_deg;
    hdr.squawk_code = a.squawk_code;
    hdr.flaps_detent_deg = a.flaps_detent_deg;
    hdr.primer_stroke_count = a.primer_stroke_count;

    uint32_t sw = 0u;
    if (a.parking_brake) sw |= LSFB_SW_PARKING_BRAKE;
    if (a.carb_heat) sw |= LSFB_SW_CARB_HEAT;
    if (a.primer_locked) sw |= LSFB_SW_PRIMER_LOCKED;
    if (a.master_bat) sw |= LSFB_SW_MASTER_BAT;
    if (a.master_alt) sw |= LSFB_SW_MASTER_ALT;
    if (a.avionics_master) sw |= LSFB_SW_AVIONICS_MASTER;
    if (a.pitot_heat) sw |= LSFB_SW_PITOT_HEAT;
    if (a.beacon_light) sw |= LSFB_SW_BEACON_LIGHT;
    if (a.nav_lights) sw |= LSFB_SW_NAV_LIGHTS;
    if (a.strobe_lights) sw |= LSFB_SW_STROBE_LIGHTS;
    if (a.taxi_light) sw |= LSFB_SW_TAXI_LIGHT;
    if (a.landing_light) sw |= LSFB_SW_LANDING_LIGHT;
    sw |= LSFB_SW_ESP_ENABLED;
    if (a.starter_crank_lockout) sw |= LSFB_SW_CRANK_LOCKOUT;
    sw |= (static_cast<uint32_t>(a.fuel_selector) << LSFB_SW_FUEL_SEL_SHIFT) & LSFB_SW_FUEL_SEL_MASK;
    sw |= (static_cast<uint32_t>(a.magneto_switch) << LSFB_SW_MAGNETO_SHIFT) & LSFB_SW_MAGNETO_MASK;
    hdr.switch_bits = sw;

    hdr.raw_pitot_ias_kt = p.raw_pitot_ias_kt;
    hdr.aero_ias_kt = p.aero_ias_kt;
    hdr.gps_wind_ias_kt = p.gps_wind_ias_kt;
    hdr.est_ias_kt = p.est_ias_kt;
    hdr.est_pitch_deg = p.est_pitch_deg;
    hdr.est_roll_deg = p.est_roll_deg;
    hdr.est_heading_true_deg = p.est_heading_true_deg;
    hdr.est_alt_msl_ft = p.est_alt_msl_ft;
    hdr.est_vsi_fpm = p.est_vsi_fpm;
    hdr.carb_ice_fraction = static_cast<float>(sim.engine().carb_ice_fraction());
    hdr.nav_cdi_dots = p.nav_cdi_dots;
    hdr.nav_gp_dots = p.nav_gp_dots;
    hdr.traffic_cpa_nm = p.traffic_cpa_nm;
    hdr.traffic_cpa_time_s = p.traffic_cpa_time_s;
    hdr.vector_heading_mag_deg = p.vector_heading_mag_deg;
    hdr.vector_alt_msl_ft = p.vector_alt_msl_ft;

    hdr.pilot_flags_lo = p.pilot_flags_lo;
    if (control_mode_manual) hdr.pilot_flags_lo |= LSFB_PILOT_LO_CONTROL_MANUAL;
    hdr.pilot_flags_hi = p.pilot_flags_hi;

    hdr.fcc_redundancy_mode = p.fcc_redundancy_mode;
    hdr.active_lane = p.active_lane;
    hdr.lane_health_mask = p.lane_health_mask;
    hdr.adahrs_health_mask = p.adahrs_health_mask;
    hdr.gfc_lat_mode = p.gfc_lat_mode;
    hdr.gfc_vert_mode = p.gfc_vert_mode;
    hdr.gfc_lat_armed = p.gfc_lat_armed;
    hdr.gfc_vert_armed = p.gfc_vert_armed;

    hdr.scenario_index = spec.index;
    hdr.world_seq = 1u;
    hdr.bt_seq = mind.bt_seq;
    hdr.taxi_seq = mind.taxi_seq;

    copy_ascii4(hdr.dep_icao, p.departure_icao);
    copy_ascii4(hdr.dst_icao, p.destination_icao);
    copy_ascii4(hdr.div_icao, p.diversion_airport_icao);
    copy_ascii4(hdr.dst_rwy, p.destination_runway_id);
    copy_ascii4(hdr.div_rwy, p.diversion_runway_id);
    hdr.tracon_sector_enum = mind.tracon_sector_enum;
    hdr.adahrs_ssm_packed = p.adahrs_ssm_packed;

    hdr.max_ias_kt = static_cast<float>(m.max_ias_kt);
    hdr.max_load_factor_g = static_cast<float>(m.max_load_factor_g);
    hdr.min_load_factor_g = static_cast<float>(m.min_load_factor_g);
    hdr.taxi_centerline_rms_m = static_cast<float>(m.taxi_centerline_rms_m);
    hdr.taxi_max_straight_kt = static_cast<float>(m.taxi_max_straight_kt);
    hdr.taxi_max_turn_kt = static_cast<float>(m.taxi_max_turn_kt);
    hdr.min_airborne_traffic_sep_nm = static_cast<float>(m.min_airborne_traffic_sep_nm);
    hdr.min_ground_traffic_sep_m = static_cast<float>(m.min_ground_traffic_sep_m);

    const double sigma_da = std::clamp(t.air_density_slug_ft3 / 0.0023769, 0.35, 1.25);
    const double da_ft = std::max(0.0, (1.0 - std::pow(sigma_da, 1.0 / 4.256)) / 6.8756e-6);
    hdr.precip_rate_norm = static_cast<float>(t.env.precip_rate_norm);
    hdr.nexrad_dbz = static_cast<float>(t.env.nexrad_dbz);
    hdr.turbulence_intensity = static_cast<float>(t.env.turbulence_intensity);
    hdr.convective_vertical_fpm = static_cast<float>(t.env.convective_vertical_fpm);
    hdr.lightning_intensity = static_cast<float>(t.env.lightning_intensity);
    hdr.gear_static_friction = static_cast<float>(t.gear_static_friction);
    hdr.density_altitude_ft = static_cast<float>(da_ft);
    hdr.precip_type = static_cast<uint8_t>(t.env.precip_type);
    hdr.surface_contamination = static_cast<uint8_t>(t.env.surface_contamination);
    hdr.runway_rcc = t.env.runway_rcc;
    hdr.isa_delta_t_c = static_cast<int8_t>(
        std::clamp(std::lround(t.env.isa_delta_t_c.value_or(0.0)), -120L, 120L));

    chart::BinaryWriter tail;

    // 1. ADS-B
    std::vector<LsfbAdsbEntry_t> adsb;
    if (atc) {
        adsb = atc->traffic.current_adsb_targets();
        const double own_trk = (t.groundspeed_kt >= 10.0) ? t.track_true_deg : t.heading_true_deg;
        const sim::OwnshipKinematics own_kin{t.geo_pos(), t.groundspeed_kt, own_trk, t.vertical_speed_fpm};
        for (auto& tgt : adsb) {
            tgt.threat_level = static_cast<uint8_t>(sim::compute_adsb_threat_level(own_kin, tgt));
        }
    }
    hdr.adsb_count = static_cast<uint16_t>(adsb.size());
    if (!adsb.empty()) {
        chart::append_tlv_record(tail, LSFB_TAG_ADSB, hdr.adsb_count, chart::pack_adsb_tlv(adsb));
    }

    // 2. Glide ring
    hdr.glide_pts = static_cast<uint8_t>(std::min<std::size_t>(255u, p.glide_footprint_ring.size()));
    if (!p.glide_footprint_ring.empty()) {
        chart::append_tlv_record(
            tail, LSFB_TAG_GLIDE_RING, hdr.glide_pts, chart::pack_glide_ring_tlv(p.glide_footprint_ring));
    }

    // 3. Clouds (advected spatio-temporal position + NEXRAD/hydrometeor state)
    std::vector<LsfbCloudEntry_t> clouds;
    for (const auto& c : world.weather_cells) {
        LsfbCloudEntry_t ce{};
        std::memset(ce.name, 0, sizeof(ce.name));
        std::memcpy(ce.name, c.name.data(), std::min(sizeof(ce.name), c.name.size()));
        const auto c_pos = c.position_at(t.sim_time_s);
        ce.center_lat_deg = static_cast<float>(c_pos.lat_deg);
        ce.center_lon_deg = static_cast<float>(c_pos.lon_deg);
        ce.radius_nm = static_cast<float>(c.radius_nm);
        ce.cloud_base_msl_ft = static_cast<float>(c.cloud_base_msl_ft);
        ce.cloud_top_msl_ft = static_cast<float>(c.cloud_top_msl_ft);
        ce.visibility_sm = static_cast<float>(c.visibility_sm);
        ce.drift_heading_deg = static_cast<float>(c.drift_heading_true_deg);
        ce.drift_speed_kt = static_cast<float>(c.drift_speed_kt);
        ce.nexrad_dbz = static_cast<float>(c.effective_nexrad_dbz());
        ce.precip_rate_norm = static_cast<float>(c.precip_rate_norm);
        ce.lightning_intensity = static_cast<float>(c.lightning_intensity);
        ce.precip_type = static_cast<uint8_t>(c.precip_type);
        ce.is_convective = c.is_convective ? 1u : 0u;
        ce.hail_likely =
            ((c.precip_type == chart::PrecipType::THUNDERSTORM_HAIL) ||
             (c.is_convective && ce.nexrad_dbz >= 52.0f))
                ? 1u
                : 0u;
        clouds.push_back(ce);
    }
    hdr.cloud_cnt = static_cast<uint8_t>(std::min<std::size_t>(255u, clouds.size()));
    if (!clouds.empty()) {
        chart::append_tlv_record(tail, LSFB_TAG_CLOUDS, hdr.cloud_cnt, chart::pack_clouds_tlv(clouds));
    }

    // 4. Events (full tail on keyframe, incremental new events on delta frames)
    std::vector<std::string> ev_slice;
    if (is_keyframe) {
        const std::size_t start = (merged_events.size() > 30u) ? (merged_events.size() - 30u) : 0u;
        ev_slice.assign(merged_events.begin() + static_cast<std::ptrdiff_t>(start), merged_events.end());
    } else if (merged_events.size() > tracker.last_event_count) {
        ev_slice.assign(merged_events.begin() + static_cast<std::ptrdiff_t>(tracker.last_event_count), merged_events.end());
        if (ev_slice.size() > 30u) {
            ev_slice.erase(ev_slice.begin(), ev_slice.end() - 30);
        }
    }
    tracker.last_event_count = merged_events.size();
    hdr.event_cnt = static_cast<uint8_t>(std::min<std::size_t>(255u, ev_slice.size()));
    if (!ev_slice.empty()) {
        chart::append_tlv_record(tail, LSFB_TAG_EVENTS, hdr.event_cnt, chart::pack_events_tlv(ev_slice));
    }

    // 5. Radio log (full tail on keyframe, incremental new entries on delta frames)
    std::vector<chart::RadioLogEntry> r_slice;
    if (is_keyframe) {
        const std::size_t start = (p.radio_log.size() > 200u) ? (p.radio_log.size() - 200u) : 0u;
        r_slice.assign(p.radio_log.begin() + static_cast<std::ptrdiff_t>(start), p.radio_log.end());
    } else if (p.radio_log.size() > tracker.last_radio_count) {
        r_slice.assign(p.radio_log.begin() + static_cast<std::ptrdiff_t>(tracker.last_radio_count), p.radio_log.end());
    }
    tracker.last_radio_count = p.radio_log.size();
    hdr.radio_cnt = static_cast<uint8_t>(std::min<std::size_t>(255u, r_slice.size()));
    if (!r_slice.empty()) {
        chart::append_tlv_record(tail, LSFB_TAG_RADIO, hdr.radio_cnt, chart::pack_radio_tlv(r_slice));
    }

    // 6. Paths & strings
    if (is_keyframe || seq_changed) {
        chart::LsfbPathsAndStrings paths = mind.paths_and_strings;
        paths.scenario_id = spec.id;
        if (control_mode_manual) {
            paths.active_checklist = chart::ChecklistRef{chart::ChecklistId::MANUAL_FLIGHT, {}};
            paths.active_node = "ManualControl";
            paths.bt_active_path = {"ManualTakeover"};
        }
        chart::append_tlv_record(
            tail, LSFB_TAG_PATHS_AND_STRINGS, 1u, chart::pack_paths_and_strings_tlv(paths));
    }

    // 7. Checkride touchdowns & violations
    const bool checkride_changed =
        (m.touchdowns.size() != tracker.last_td_count) ||
        (rep.violations.size() != tracker.last_viol_count);
    tracker.last_td_count = m.touchdowns.size();
    tracker.last_viol_count = rep.violations.size();
    if (is_keyframe || checkride_changed || final_report != nullptr) {
        std::vector<LsfbTouchdownEntry_t> tds;
        for (std::size_t i = 0; i < std::min<std::size_t>(5u, m.touchdowns.size()); ++i) {
            const auto& src = m.touchdowns[i];
            LsfbTouchdownEntry_t dst{};
            dst.sim_time_s = src.sim_time_s;
            dst.along_m = static_cast<float>(src.along_m);
            dst.cross_m = static_cast<float>(src.cross_m);
            dst.sink_rate_fpm = static_cast<float>(src.sink_rate_fpm);
            dst.crab_deg = static_cast<float>(src.crab_deg);
            dst.ias_kt = static_cast<float>(src.ias_kt);
            if (src.kind == chart::TouchdownKind::OFF_FIELD) {
                copy_ascii4(dst.runway_end_id, "OFF_");
            } else if (src.kind == chart::TouchdownKind::WATER_DITCHING) {
                copy_ascii4(dst.runway_end_id, "WATE");
            } else {
                copy_ascii4(dst.runway_end_id, src.runway_end_id);
            }
            tds.push_back(dst);
        }
        std::vector<chart::LsfbViolationEntry> vios;
        for (const auto& src : rep.violations) {
            chart::LsfbViolationEntry dst;
            dst.sim_time_s = src.sim_time_s;
            dst.measured = static_cast<float>(src.measured);
            dst.limit = static_cast<float>(src.limit);
            dst.severity = src.severity;
            dst.code = src.code;
            dst.message = src.message;
            vios.push_back(std::move(dst));
        }
        hdr.touchdown_cnt = static_cast<uint8_t>(tds.size());
        hdr.violation_cnt = static_cast<uint8_t>(vios.size());
        if (!tds.empty() || !vios.empty()) {
            chart::append_tlv_record(
                tail, LSFB_TAG_CHECKRIDE_FULL, 1u, chart::pack_checkride_full_tlv(tds, vios));
        }
    }

    tracker.last_bt_seq = mind.bt_seq;
    tracker.last_taxi_seq = mind.taxi_seq;
    tracker.last_phase = p.phase;

    return chart::pack_lsfb_frame(hdr, tail.data());
}

RecordedStateSnapshot capture_snapshot(
    const sim::C172PSimulation& sim,
    const pilot::executive::GateToGatePilot& pilot,
    const sim::CheckrideExaminer& examiner,
    const std::vector<std::string>& server_events,
    const sim::CheckrideReport* final_report) {
    const auto& t = sim.truth();
    const auto& bb = pilot.blackboard();
    const auto mind = pilot.mind_telemetry(chart::ControlMode::AUTONOMOUS);
    const sim::CheckrideReport rep = final_report ? *final_report : examiner.snapshot();
    RecordedStateSnapshot sn;
    sn.sim_time_s = t.sim_time_s;
    sn.alt_agl_ft = t.alt_agl_ft;
    sn.rpm = t.rpm;
    sn.visibility_sm = t.env.visibility_sm;
    sn.weight_on_wheels = t.weight_on_wheels;
    sn.engine_started = rep.metrics.engine_started;
    sn.started_cold_and_dark = rep.metrics.started_cold_and_dark;
    sn.shutdown_secured = rep.metrics.shutdown_secured;
    sn.engine_seized = sim.faults().engine_seized;
    sn.phase = bb.phase;
    sn.outcome = bb.outcome;
    sn.holding_entry_type = bb.holding_entry_type;
    sn.squawk_code = sim.actuators().squawk_code;
    sn.fcc_redundancy_mode = mind.fcc_telemetry.fcc_redundancy_mode;
    sn.adahrs_health_mask = mind.fcc_telemetry.adahrs_health_mask;
    sn.pitot_fault = bb.pitot_fault_detected;
    sn.static_fault = bb.static_port_fault_detected;
    sn.vac_fault = bb.vacuum_fault_detected;
    sn.partial_panel = bb.partial_panel_active;
    sn.alt_failed = bb.alternator_failed_detected;
    sn.load_shed = bb.electrical_load_shed_active;
    sn.elec_blackout = bb.electrical_blackout_detected;
    sn.flaps_inop = bb.flaps_inoperable_detected;
    sn.low_oil = bb.low_oil_pressure_inflight_detected;
    sn.ua_active = pilot.unusual_attitude_recovery_active();
    sn.efato_trig = bb.efato_triggered;
    sn.efato_turn_rej = bb.efato_turnback_rejected;
    sn.engine_fail_det = bb.engine_failure_detected;
    sn.water_ditch = bb.water_ditching_active;
    sn.cruise_leaned = bb.cruise_mixture_leaned;
    sn.ils_loc = bb.ils_loc_captured;
    sn.ils_gs = bb.ils_gs_captured;
    sn.airspace_reroute = bb.airspace_reroute_active;
    sn.lpv_downgraded = bb.lpv_downgraded_to_lnav;
    sn.missed_hold = bb.missed_approach_hold_active;
    sn.airframe_ice = bb.airframe_icing_detected;
    sn.mtn_wave = bb.mountain_wave_escape_active;
    sn.fuel_balance = bb.fuel_balance_active;
    sn.radar_vectors = bb.radar_vectors_active;
    sn.storm_avoid = bb.storm_avoidance_active;
    sn.cold_warmup = bb.cold_warmup_hold_active;
    sn.thermal_cooling = bb.thermal_climb_active;
    sn.cold_temp_corr = bb.cold_alt_correction_active;
    sn.antiskid = bb.antiskid_active;
    sn.assigned_taxi_route = bb.assigned_taxi_route;
    sn.events = bb.events;
    sn.events.insert(sn.events.end(), server_events.begin(), server_events.end());
    sn.touchdowns = rep.metrics.touchdowns;
    return sn;
}

ExportJobResult run_curated_replay_export(
    const sim::CuratedReplaySpec& spec,
    const fs::path& output_dir,
    const fs::path& data_dir,
    const std::optional<float>& sample_hz_override) {
    const auto t_wall0 = std::chrono::steady_clock::now();
    const float sample_hz = sample_hz_override.value_or(spec.sample_hz);
    const std::string& sid = spec.id;

    const sim::ScenarioSpec* base_scen = sim::find_live_scenario(spec.base_scenario_id);
    if (!base_scen) {
        throw std::runtime_error("Missing base scenario: " + spec.base_scenario_id);
    }

    // Build WorldModel matching scripts/export_replays.py & all_live_scenarios()
    std::string dep_icao = base_scen->departure_icao;
    std::string dst_icao = base_scen->destination_icao;
    std::string dep_rwy = base_scen->departure_runway;
    std::string dst_rwy = base_scen->destination_runway;
    bool start_airborne = base_scen->start_airborne;
    bool force_ils = base_scen->force_ils_approach;
    std::optional<double> cruise_alt = base_scen->cruise_alt_msl_ft;
    double cruise_ias = (dep_icao != dst_icao) ? 92.0 : 90.0;
    double oat_c = spec.oat_c;
    double dewpoint_c = std::min(oat_c - 3.0, 9.0);
    double altim_inhg = spec.altimeter_inhg.value_or(29.92);
    double turb = base_scen->turbulence_intensity;
    chart::SurfaceContamination surface_contam = base_scen->surface_contamination;
    bool emergency_mode = base_scen->emergency_mode;
    bool enforce_airspace = base_scen->enforce_airspace;
    bool deny_bravo = base_scen->deny_bravo_transition;
    bool radar_vectors = base_scen->radar_vectors_arrival;
    bool spawn_traffic = base_scen->spawn_pattern_traffic;
    bool require_gate_to_gate = spec.require_gate_to_gate;
    bool require_high_da = spec.require_high_da_leaning;
    double ignore_stall_s = base_scen->airborne_preset ? base_scen->airborne_preset->ignore_initial_stall_s : 0.0;
    double mission_timeout_s = spec.max_sim_seconds;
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
    } else if (sid == "microburst_windshear_escape") {
        max_go_arounds = 3;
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
        spec.seed,
        data_dir);
    const auto* dep_ap_ref = ref_world.chart_world().get_airport(dep_icao);
    const auto* dst_ap_ref = ref_world.chart_world().get_airport(dst_icao);
    const auto dep_rwy_ref = dep_ap_ref->get_runway_by_end(dep_rwy);
    const auto dst_rwy_ref = dst_ap_ref->get_runway_by_end(dst_rwy);

    sim::WindModel wind = sim::WindModel::calm();
    if (sid == "gust_go_around_wind_diversion") {
        wind = sim::WindModel(82.0, 24.0, 2.0, 0.0, 0.0, spec.seed);
    } else if (sid == "tahoe_alpine_water_ditching") {
        wind = sim::WindModel(240.0, 9.0, 2.0, 0.0, 0.0, spec.seed);
    } else if (sid == "khaf_rnav_missed_approach_hold") {
        wind = sim::WindModel(240.0, 12.0, 2.0, 0.0, 0.0, spec.seed);
    } else if (sid == "sierra_lee_wave_and_ridge_lift") {
        wind = sim::WindModel(270.0, 26.0, 4.0, 0.0, 0.0, spec.seed);
    } else if (sid == "freezing_imc_structural_icing_escape") {
        wind = sim::WindModel(240.0, 6.0, 1.5, 0.0, 0.0, spec.seed);
    } else if (sid == "o22_columbia_soft_field_turf") {
        wind = sim::WindModel(180.0, 4.0, 1.0, 0.0, 0.0, spec.seed);
    } else if (sid == "ground_taxi_clearance_and_traffic_yield") {
        wind = sim::WindModel(310.0, 4.0, 1.0, 0.0, 0.0, spec.seed);
    } else if (sid == "tracon_multi_sector_vectors_ksjc_ils") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            320.0, 5.0, 1.5, chart::LateralDirection::RIGHT, 2.0, 6.0, 1.2, spec.seed});
    } else if (sid == "triple_fault_kmry_ils") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dst_rwy_ref.thr.heading_true_deg, 4.0, 1.0, chart::LateralDirection::RIGHT, 6.0, 6.0, 1.2, spec.seed});
    } else if (sid == "extreme_crosswind_15kt_kpao") {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dep_rwy_ref.thr.heading_true_deg, 15.0, 0.0, chart::LateralDirection::RIGHT, 5.0, 6.0, 1.2, spec.seed});
    } else if (spec.crosswind_kt > 0.1) {
        wind = sim::WindModel::crosswind_for_runway(sim::CrosswindSpec{
            dep_rwy_ref.thr.heading_true_deg, spec.crosswind_kt, spec.gust_kt, chart::LateralDirection::RIGHT, 2.0, 6.0, 1.2, spec.seed});
    } else if (spec.wind_speed_kt > 0.1) {
        wind = sim::WindModel(310.0, spec.wind_speed_kt, spec.gust_kt, 0.0, 0.0, spec.seed);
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
        c.wind = sim::WindModel(chart::wrap_360(dst_rwy_ref.thr.heading_true_deg + 180.0), 16.0, 6.0, 0.0, 0.0, 708);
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
        spec.seed,
        data_dir);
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
    }

    const chart::WeightAndBalanceConfig wb_cfg =
        base_scen->weight_balance.value_or(chart::WeightAndBalanceConfig{});
    const double init_fuel_l =
        base_scen->initial_fuel ? base_scen->initial_fuel->left_gal : (start_airborne ? 18.0 : 20.0);
    const double init_fuel_r =
        base_scen->initial_fuel ? base_scen->initial_fuel->right_gal : (start_airborne ? 18.0 : 20.0);
    const fs::path aircraft_dir = data_dir.empty() ? fs::path{} : (data_dir / "aircraft");
    sim::SimulationConfig sim_cfg;
    sim_cfg.faults = &init_faults;
    sim_cfg.seed = spec.seed;
    sim_cfg.noise_scale = 1.0;
    sim_cfg.warm_start = false;
    sim_cfg.fuel = sim::FuelTankPair{init_fuel_l, init_fuel_r};
    sim_cfg.world = &world;
    sim_cfg.parking_node_id = "PARK_1";
    sim_cfg.atc = &atc;
    sim_cfg.weight_balance = &wb_cfg;
    sim_cfg.aircraft_root_dir = aircraft_dir;
    sim::C172PSimulation sim_obj(sim_cfg);

    auto dest_pt = [](double lat, double lon, double brg_deg, double dist_m) {
        return chart::destination_point(chart::LatLon{lat, lon}, brg_deg, dist_m);
    };

    if (start_airborne) {
        double lat0;
        double lon0;
        double alt0;
        double ias0 = 88.0;
        double hdg0;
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
        } else if (sid == "inoperable_flaps_kpao" || sid == "microburst_windshear_escape" || sid == "gust_go_around_wind_diversion") {
            const auto en0 = w_dst_rwy.runway.enu_from_local(
                dst_rwy, chart::RunwayLocalCoord{250.0, -1150.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = w_dst_ap->elevation_ft + 1000.0; ias0 = 86.0;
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
            const auto ll0 = dest_pt(iaf.lat_deg, iaf.lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 2200.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = iaf.min_alt_msl_ft; ias0 = 88.0;
            hdg0 = proc->final_course_true_deg; thr0 = 0.72;
        } else if (sid == "kccr_gps_denied_vor_dme_19r") {
            const auto* proc = world.procedures().get("KCCR_VOR_DME_19R");
            const auto& iaf = proc->iaf_fixes[0];
            const auto ll0 = dest_pt(iaf.lat_deg, iaf.lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 2000.0);
            lat0 = ll0.lat_deg; lon0 = ll0.lon_deg; alt0 = iaf.min_alt_msl_ft; ias0 = 88.0;
            hdg0 = proc->final_course_true_deg; thr0 = 0.65;
        } else if (sid == "khaf_rnav_missed_approach_hold") {
            const auto* proc = world.procedures().get("KHAF_RNAV_30");
            const auto* if_fix = proc->fix_by_role(chart::ApproachFixRole::IF);
            const auto* faf = proc->fix_by_role(chart::ApproachFixRole::FAF);
            const auto ll0 = dest_pt(faf->lat_deg, faf->lon_deg, chart::wrap_360(proc->final_course_true_deg + 180.0), 4500.0);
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
            ias0 = ap.ias_kt; pitch0 = ap.pitch_deg; roll0 = ap.roll_deg; flaps0 = ap.flaps_deg; thr0 = ap.throttle;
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
        ab.seed = spec.seed;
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
    } else if (sid == "sierra_crossing_kpvf_to_ktvl" || sid == "echo_summit_pass_right_teardrop") {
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

    std::vector<std::string> server_events = {"REPLAY_EXPORT_" + to_upper_copy(sid)};
    std::vector<chart::LsrbHighlight> custom_marks;
    if (sid == "tahoe_alpine_water_ditching") {
        custom_marks.push_back({0.0, chart::HighlightKind::EMERGENCY, "Engine Seized Over Lake Tahoe (7,600 ft)"});
    } else if (sid == "echo_summit_pass_right_teardrop") {
        custom_marks.push_back({0.0, chart::HighlightKind::MILESTONE, "3D A* Echo Summit Sierra Pass"});
    } else if (sid == "kccr_gps_denied_vor_dme_19r") {
        custom_marks.push_back({0.0, chart::HighlightKind::EMERGENCY, "GPS Failed - Raw VOR/DME Mode"});
    }

    // State for scenario-specific step hooks
    enum class InvertedStage : std::uint8_t { WAIT, ROLLING, DONE };
    bool hook_flag1 = false;
    bool hook_flag2 = false;
    InvertedStage inv_stage = InvertedStage::WAIT;
    double max_roll_deg = 0.0;
    bool timed_fired = false;

    FrameBuildTracker tracker;
    chart::BinaryWriter frames_writer;
    std::vector<RecordedStateSnapshot> snapshots;
    std::uint32_t frame_count = 0;

    auto record_frame = [&](sim::FrameDetail detail, chart::ControlMode mode, const sim::CheckrideReport* final_rep) {
        auto bytes = build_replay_lsfb_frame(
            spec, sim_obj, pilot, examiner, world, &atc, server_events,
            mode, detail, final_rep, tracker);
        frames_writer.write_bytes(bytes.data(), bytes.size());
        snapshots.push_back(capture_snapshot(sim_obj, pilot, examiner, server_events, final_rep));
        ++frame_count;
    };

    examiner.update(sim_obj.truth(), sim_obj.actuators(), 0.0, pilot.blackboard().phase);
    record_frame(sim::FrameDetail::FULL_TLV, chart::ControlMode::AUTONOMOUS, nullptr);

    double last_sample_t = sim_obj.truth().sim_time_s;
    chart::FlightPhase last_phase = pilot.blackboard().phase;
    std::size_t last_td_count = examiner.metrics.touchdowns.size();
    const int max_cycles = static_cast<int>(std::llround(spec.max_sim_seconds / sim_obj.pilot_dt()));

    for (int cyc = 0; cyc < max_cycles; ++cyc) {
        // 1. Replay-specific fault/event hooks
        if (sid == "efato_kpao_save") {
            if (!hook_flag1 && !sim_obj.truth().weight_on_wheels && sim_obj.truth().alt_agl_ft >= 350.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().engine_seized = true;
                examiner.emergency_mode = true;
                server_events.push_back("FAULT_INJECTED_ENGINE_SEIZURE_350FT_AGL");
                custom_marks.push_back({std::round(sim_obj.truth().sim_time_s * 10.0) / 10.0, chart::HighlightKind::EMERGENCY, "Engine Seized @ 350 ft AGL"});
            }
        } else if (sid == "dead_stick_ksjc_runway") {
            if (!hook_flag1 && sim_obj.truth().sim_time_s >= 3.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().engine_seized = true;
                examiner.emergency_mode = true;
                server_events.push_back("FAULT_INJECTED_ENGINE_SEIZURE_3200FT");
                custom_marks.push_back({std::round(sim_obj.truth().sim_time_s * 10.0) / 10.0, chart::HighlightKind::EMERGENCY, "Engine Seized @ 3,200 ft"});
            }
        } else if (sid == "static_port_blocked_recovery") {
            if (pilot.blackboard().static_port_fault_detected && sim_obj.faults().static_port_blocked &&
                sim_obj.truth().sim_time_s > 60.0 && pilot.blackboard().phase == chart::FlightPhase::ApproachAndLanding) {
                sim_obj.faults_mut().static_port_blocked = false;
                server_events.push_back("STATIC_PORT_ICE_CLEARED");
            }
        } else if (sid == "microburst_windshear_escape") {
            if (!world.weather_cells.empty() &&
                (pilot.blackboard().wind_shear_escape_triggered || pilot.blackboard().go_around_count >= 1) &&
                sim_obj.truth().alt_agl_ft >= 420.0) {
                world.weather_cells.clear();
                sim_obj.invalidate_metar_cache();
                server_events.push_back("MICROBURST_DISSIPATED");
            }
        } else if (sid == "oil_loss_to_dead_stick_save") {
            if (!hook_flag1 && sim_obj.truth().sim_time_s >= 3.0) {
                hook_flag1 = true;
                sim_obj.faults_mut().oil_pump_failed = true;
                examiner.emergency_mode = true;
                server_events.push_back("FAULT_INJECTED_OIL_PUMP_FAILED");
            }
            if (pilot.blackboard().low_oil_pressure_inflight_detected && !hook_flag2 && sim_obj.truth().sim_time_s >= 22.0) {
                hook_flag2 = true;
                sim_obj.faults_mut().engine_seized = true;
                server_events.push_back("FAULT_INJECTED_ENGINE_SEIZURE_OIL_STARVATION");
                custom_marks.push_back({std::round(sim_obj.truth().sim_time_s * 10.0) / 10.0, chart::HighlightKind::EMERGENCY, "Engine Seized (Oil Starvation)"});
            }
        } else if (sid == "ktvl_rnav_lpv_to_lnav_downgrade") {
            const auto* proc = world.procedures().get("KTVL_RNAV_18");
            const auto* faf = proc ? proc->fix_by_role(chart::ApproachFixRole::FAF) : nullptr;
            const auto* map_fix = proc ? proc->fix_by_role(chart::ApproachFixRole::MAP) : nullptr;
            if (!hook_flag1 && faf && map_fix &&
                (pilot.blackboard().active_waypoint == faf->name || pilot.blackboard().active_waypoint == map_fix->name)) {
                hook_flag1 = true;
                sim_obj.faults_mut().waas_lpv_degraded = true;
                server_events.push_back("CHAOS_WAAS_LPV_DEGRADED");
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
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[0] = static_cast<uint8_t>(FCC_FAULT_HARDOVER_POS);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[0] = 0.85f;
                        server_events.push_back("TIMED_TRIGGER_FAULT_FCC_LANE_A");
                    } else if (ch == sim::ChaosFaultId::FAULT_FCC_LANE_B) {
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[1] = static_cast<uint8_t>(FCC_FAULT_HARDOVER_NEG);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[1] = -0.85f;
                        server_events.push_back("TIMED_TRIGGER_FAULT_FCC_LANE_B");
                    } else if (ch == sim::ChaosFaultId::FAULT_FCC_LANE_C) {
                        sim_obj.faults_mut().fcc_faults.lane_fault_mode[2] = static_cast<uint8_t>(FCC_FAULT_FREEZE);
                        sim_obj.faults_mut().fcc_faults.lane_fault_param[2] = 0.0f;
                        server_events.push_back("TIMED_TRIGGER_FAULT_FCC_LANE_C");
                    }
                };
                if (trig.chaos.has_value()) apply_chaos_id(*trig.chaos);
                if (trig.secondary_chaos.has_value()) apply_chaos_id(*trig.secondary_chaos);
                if (trig.adahrs_inject_nan_channel.has_value()) {
                    const int ch = *trig.adahrs_inject_nan_channel;
                    if (ch >= 0 && ch < MAX_ADAHRS_CHANNELS) {
                        sim_obj.faults_mut().fcc_faults.adahrs_inject_nan[ch] = 1u;
                        server_events.push_back("TIMED_TRIGGER_ADAHRS_NAN_CH" + std::to_string(ch + 1));
                    }
                }
            }
        }

        // 2. Step pilot or manual inverted upset override
        bool done = false;
        chart::ControlMode mode_now = chart::ControlMode::AUTONOMOUS;
        if (sid == "deep_stall_and_inverted_recovery") {
            if (inv_stage == InvertedStage::WAIT && sim_obj.truth().sim_time_s >= 35.0 && !pilot.unusual_attitude_recovery_active()) {
                inv_stage = InvertedStage::ROLLING;
                server_events.push_back("MANUAL_INVERTED_UPSET_INJECTED");
            }
            if (inv_stage == InvertedStage::ROLLING) {
                mode_now = chart::ControlMode::MANUAL;
                CockpitActuatorBus_t upset = sim_obj.actuators();
                upset.aileron = 0.95f;
                upset.elevator = -0.05f;
                upset.rudder = 0.05f;
                upset.throttle = 0.25f;
                const auto av = apps::to_avionics_sensor_input(sim_obj.sensors());
                (void)pilot.step_manual_shadow(av, upset, sim_obj.pilot_dt(), &sim_obj.faults().fcc_faults, chart::EspPolicy::DISABLED);
                sim_obj.step_pilot_tick(upset, std::nullopt, &examiner, chart::FlightPhase::ManualTakeover);
                max_roll_deg = std::max(max_roll_deg, std::abs(sim_obj.truth().roll_deg));
                if (std::abs(sim_obj.truth().roll_deg) >= 160.0) {
                    (void)pilot.engage_from_manual(apps::to_avionics_sensor_input(sim_obj.sensors()), upset);
                    inv_stage = InvertedStage::DONE;
                    server_events.push_back("ENGAGE_LEFTSEAT_UA_RECOVERY");
                }
            } else {
                const auto av = apps::to_avionics_sensor_input(sim_obj.sensors());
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
            const auto av = apps::to_avionics_sensor_input(sim_obj.sensors());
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

        // For Phase 12 dual-fault MON Simplex replay: MON holds wings-level safe envelope cleanly;
        // end cleanly once MON Simplex has stabilized wings-level safe flight for ~25s post-fault
        if (sid == "triplex_fcc_dual_fault_simplex_mon" &&
            pilot.fcc_state().mvs.redundancy_mode == static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON) &&
            sim_obj.truth().sim_time_s >= 35.0) {
            done = true;
        }

        const double cur_t = sim_obj.truth().sim_time_s;
        float eff_hz = sample_hz;
        if ((sid == "efato_kpao_save" && !sim_obj.truth().weight_on_wheels) ||
            (sid == "deep_stall_and_inverted_recovery" &&
             (inv_stage == InvertedStage::ROLLING || pilot.unusual_attitude_recovery_active() || cur_t < 25.0))) {
            eff_hz = std::max(sample_hz, 4.0f);
        } else if (((sid == "dead_stick_ksjc_runway" || sid == "oil_loss_to_dead_stick_save") &&
                    !sim_obj.truth().weight_on_wheels) ||
                   (sid == "pacific_water_ditching" && sim_obj.truth().alt_agl_ft < 350.0) ||
                   (sid == "tahoe_alpine_water_ditching" && sim_obj.truth().alt_agl_ft < 300.0) ||
                   (sid == "microburst_windshear_escape" && pilot.blackboard().phase == chart::FlightPhase::GoAround)) {
            eff_hz = std::max(sample_hz, 3.0f);
        } else if (sid == "echo_summit_pass_right_teardrop" &&
                   (pilot.blackboard().phase == chart::FlightPhase::ApproachAndLanding ||
                    pilot.blackboard().phase == chart::FlightPhase::RolloutAndExit)) {
            eff_hz = std::max(sample_hz, 2.5f);
        }

        const double sample_dt = 1.0 / std::max(0.5, static_cast<double>(eff_hz));
        const bool phase_changed = (pilot.blackboard().phase != last_phase);
        const bool td_added = (examiner.metrics.touchdowns.size() > last_td_count);

        if (!done && (phase_changed || td_added || (cur_t - last_sample_t >= sample_dt - 1e-6))) {
            record_frame(sim::FrameDetail::DELTA, mode_now, nullptr);
            last_sample_t = cur_t;
            last_phase = pilot.blackboard().phase;
            last_td_count = examiner.metrics.touchdowns.size();
        }
        if (done) {
            break;
        }
    }

    const sim::CheckrideReport final_rep = examiner.finalize();
    record_frame(sim::FrameDetail::FULL_TLV, chart::ControlMode::AUTONOMOUS, &final_rep);

    const auto highlights = extract_highlights(snapshots, custom_marks);
    const chart::LswbFlightPlan lswb_fp = apps::to_lswb_flight_plan(pilot.flight_plan());
    const chart::InstrumentApproachProcedure* proc_ptr =
        pilot.approach_procedure.has_value() ? &(*pilot.approach_procedure) : nullptr;
    const auto lswb_bytes = chart::serialize_lswb(
        world.chart_world(), lswb_fp, dep_icao, 1u, proc_ptr, {});

    chart::MissionOutcome outcome = pilot.blackboard().outcome;
    if (sid == "triplex_fcc_dual_fault_simplex_mon" && final_rep.passed &&
        pilot.fcc_state().mvs.redundancy_mode == static_cast<uint8_t>(FCC_REDUNDANCY_SIMPLEX_MON)) {
        outcome = chart::MissionOutcome::SIMPLEX_SAFE_ENVELOPE_ACTIVE;
    }

    chart::LsrbMeta meta;
    meta.id = spec.id;
    meta.title = spec.title;
    meta.subtitle = spec.subtitle;
    meta.description = spec.description;
    meta.category = spec.category;
    meta.departure_icao = pilot.flight_plan().departure.icao;
    meta.destination_icao = pilot.flight_plan().destination.icao;
    meta.departure_runway = pilot.flight_plan().departure_runway_id;
    meta.destination_runway = pilot.flight_plan().destination_runway_id;
    meta.outcome = outcome;

    const double duration_s = std::round(sim_obj.truth().sim_time_s * 100.0) / 100.0;
    const float score_round = static_cast<float>(std::round(final_rep.score * 10.0) / 10.0);

    chart::LsrbArchiveInput lsrb_input;
    lsrb_input.meta = meta;
    lsrb_input.highlights = highlights;
    lsrb_input.lswb_bytes = lswb_bytes;
    lsrb_input.lsfb_frames_bytes = frames_writer.data();
    lsrb_input.duration_s = duration_s;
    lsrb_input.sample_hz = sample_hz;
    lsrb_input.frame_count = frame_count;
    lsrb_input.seed = static_cast<std::uint32_t>(spec.seed);
    lsrb_input.checkride_score = score_round;
    lsrb_input.checkride_passed = final_rep.passed;
    lsrb_input.flags = 0u;
    const auto lsrb_raw = chart::pack_lsrb_archive(lsrb_input);
    const auto gz_bytes = gzip_compress(lsrb_raw);

    const std::string filename = spec.id + ".flightreplay.bin.gz";
    const fs::path out_path = output_dir / filename;
    {
        std::ofstream ofs(out_path, std::ios::binary);
        if (!ofs) {
            throw std::runtime_error("Failed to open output file: " + out_path.string());
        }
        ofs.write(reinterpret_cast<const char*>(gz_bytes.data()), static_cast<std::streamsize>(gz_bytes.size()));
    }

    const double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_wall0).count();

    ExportJobResult res;
    res.manifest_entry = chart::LsmnEntry{
        meta.id,
        meta.title,
        meta.subtitle,
        meta.description,
        meta.category,
        filename,
        static_cast<std::uint32_t>(gz_bytes.size()),
        static_cast<float>(duration_s),
        frame_count,
        meta.departure_icao,
        meta.destination_icao,
        meta.outcome,
        static_cast<std::uint8_t>(final_rep.passed ? 1 : 0),
        score_round,
    };
    res.passed = final_rep.passed;
    res.score = final_rep.score;
    res.violation_count = final_rep.violations.size();
    res.violations = final_rep.violations;
    res.outcome = outcome;
    res.phase = pilot.blackboard().phase;
    res.wall_s = wall_s;
    return res;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        fs::path output_dir = "web/public/replays";
        fs::path data_dir;
        bool verify = false;
        unsigned int num_threads = std::min(8u, std::max(1u, std::thread::hardware_concurrency()));
        std::vector<std::string> only_ids;
        std::optional<float> sample_hz_override;

        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto need_val = [&](const char* flag) -> std::string {
                if (i + 1 >= argc) {
                    std::cerr << "Missing value for " << flag << "\n";
                    std::exit(2);
                }
                return argv[++i];
            };
            if (arg == "--output-dir") {
                output_dir = need_val("--output-dir");
            } else if (arg == "--data-dir") {
                data_dir = need_val("--data-dir");
            } else if (arg == "--verify") {
                verify = true;
            } else if (arg == "--threads") {
                num_threads = std::max(1u, static_cast<unsigned int>(std::stoul(need_val("--threads"))));
            } else if (arg == "--only") {
                only_ids.push_back(need_val("--only"));
            } else if (arg == "--sample-hz") {
                sample_hz_override = std::stof(need_val("--sample-hz"));
            } else if (arg == "--help" || arg == "-h") {
                std::cout << "Usage: leftseat_export [--output-dir web/public/replays] [--data-dir data] "
                          << "[--threads N] [--only <replay_id>] [--sample-hz <hz>] [--verify]\n";
                return 0;
            }
        }

        if (data_dir.empty()) {
            for (const auto& cand : {fs::path("data"), fs::path("../data"), fs::path("../../data")}) {
                if (fs::exists(cand / "airports" / "KPAO.json")) {
                    data_dir = cand;
                    break;
                }
            }
        }
        fs::create_directories(output_dir);

        const auto& all_replays = sim::all_curated_replays();
        std::vector<const sim::CuratedReplaySpec*> jobs;
        if (only_ids.empty()) {
            jobs.reserve(all_replays.size());
            std::transform(all_replays.begin(), all_replays.end(), std::back_inserter(jobs),
                           [](const auto& r) { return &r; });
        } else {
            for (const auto& id : only_ids) {
                const auto* r = sim::find_curated_replay(id);
                if (!r) {
                    std::cerr << "Unknown replay id: " << id << "\n";
                    return 2;
                }
                jobs.push_back(r);
            }
        }

        // Warm up shared ChartWorld cache once before spawning worker threads
        (void)sim::WorldModel::norcal(
            "KPAO",
            sim::WindModel::calm(),
            {},
            15.0,
            8.0,
            29.92,
            0.0,
            chart::SurfaceContamination::DRY,
            42,
            data_dir);

        std::vector<std::optional<ExportJobResult>> results(jobs.size());
        std::atomic<std::size_t> next_idx{0};
        std::mutex io_mu;
        std::atomic<bool> any_exception{false};

        const unsigned int workers = std::min<unsigned int>(num_threads, static_cast<unsigned int>(jobs.size()));
        std::vector<std::thread> pool;
        pool.reserve(workers);
        for (unsigned int w = 0; w < workers; ++w) {
            pool.emplace_back([&]() {
                while (true) {
                    const std::size_t idx = next_idx.fetch_add(1);
                    if (idx >= jobs.size()) break;
                    const auto* spec = jobs[idx];
                    try {
                        auto res = run_curated_replay_export(*spec, output_dir, data_dir, sample_hz_override);
                        {
                            std::lock_guard<std::mutex> lk(io_mu);
                            std::cout << "[leftseat_export] [" << (idx + 1) << "/" << jobs.size() << "] "
                                      << spec->id << ": " << res.manifest_entry.frame_count << " frames, "
                                      << std::fixed << std::setprecision(1) << res.manifest_entry.duration_s << "s sim, "
                                      << (static_cast<double>(res.manifest_entry.size_bytes) / 1024.0) << " KiB, "
                                      << "score=" << res.score << "/100 (" << (res.passed ? "PASS" : "FAIL")
                                      << ", viol=" << res.violation_count << ", out=" << chart::to_string(res.outcome) << ") in "
                                      << res.wall_s << "s\n" << std::flush;
                        }
                        results[idx] = std::move(res);
                    } catch (const std::exception& ex) {
                        std::lock_guard<std::mutex> lk(io_mu);
                        std::cerr << "[leftseat_export] ERROR in " << spec->id << ": " << ex.what() << "\n";
                        any_exception.store(true);
                    }
                }
            });
        }
        for (auto& t : pool) {
            t.join();
        }

        if (any_exception.load()) {
            return 1;
        }

        std::vector<chart::LsmnEntry> manifest_entries;
        manifest_entries.reserve(results.size());
        int failed_count = 0;
        for (std::size_t i = 0; i < results.size(); ++i) {
            const auto& opt = results[i];
            if (!opt.has_value()) {
                ++failed_count;
                continue;
            }
            const auto& r = *opt;
            manifest_entries.push_back(r.manifest_entry);
            const bool ok = r.passed && r.violation_count == 0u && r.score >= 95.0;
            if (!ok) {
                ++failed_count;
                std::cerr << "[leftseat_export] VERIFY FAIL: " << jobs[i]->id
                          << " passed=" << r.passed << " score=" << r.score
                          << " violations=" << r.violation_count << " outcome=" << chart::to_string(r.outcome)
                          << " phase=" << chart::to_string(r.phase) << "\n";
                for (const auto& v : r.violations) {
                    std::cerr << "  [" << chart::to_string(v.severity) << "] " << chart::to_string(v.code)
                              << " @ t=" << v.sim_time_s << "s: " << v.message << "\n";
                }
            }
        }

        const std::uint64_t epoch_s = static_cast<std::uint64_t>(std::time(nullptr));
        const auto manifest_bytes = chart::pack_lsmn_manifest(manifest_entries, epoch_s);
        const fs::path manifest_path = output_dir / "manifest.bin";
        {
            std::ofstream ofs(manifest_path, std::ios::binary);
            if (!ofs) {
                std::cerr << "Failed to write " << manifest_path << "\n";
                return 1;
            }
            ofs.write(reinterpret_cast<const char*>(manifest_bytes.data()),
                      static_cast<std::streamsize>(manifest_bytes.size()));
        }

        std::cout << "[leftseat_export] Wrote " << manifest_path.string() << " ("
                  << manifest_entries.size() << " entries, " << manifest_bytes.size() << " bytes)\n";

        if (verify && failed_count > 0) {
            std::cerr << "[leftseat_export] Verification FAILED: " << failed_count << "/"
                      << results.size() << " replays failed checkride criteria.\n";
            return 1;
        }
        return 0;
    } catch (const std::exception& exc) {
        std::cerr << "leftseat_export failed: " << exc.what() << "\n";
        return 1;
    }
}
