#include "leftseat/sim/scenarios.hpp"

#include "leftseat/bus/arinc429.h"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace leftseat::sim {

namespace {

std::string to_upper(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string to_lower(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

void copy_ascii4(char dst[4], const std::string& src) noexcept {
    std::memset(dst, 0, 4);
    const std::size_t n = std::min<std::size_t>(4u, src.size());
    if (n > 0) {
        std::copy_n(src.data(), n, dst);
    }
}

std::vector<ScenarioSpec> build_live_scenarios() {
    std::vector<ScenarioSpec> v;
    std::uint16_t idx = 0;
    auto push = [&](ScenarioSpec s) {
        s.index = idx++;
        v.push_back(std::move(s));
    };

    // 1..7: Phase 1-6
    {
        ScenarioSpec s;
        s.id = "airborne_bay_cruise";
        s.name = "Bay Area Cruise (KPAO -> KHAF)";
        s.description = "Airborne at 3,500 ft MSL crossing the Peninsula toward Half Moon Bay. Ideal for Chaos Injection & Manual Takeover.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = true;
        s.seed = 501;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "kpao_gate_to_gate";
        s.name = "Palo Alto Cold-and-Dark Gate-to-Gate";
        s.description = "Full autonomous ramp-to-ramp flight at KPAO: cold startup, 1700 RPM run-up, taxi, takeoff, traffic pattern, landing, and shutdown.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = false;
        s.spawn_pattern_traffic = true;
        s.seed = 42;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "kpao_crosswind";
        s.name = "Palo Alto 12 kt Gusty Crosswind";
        s.description = "Full gate-to-gate flight at KPAO in a 12 kt gusting crosswind testing crosswind taxi, crabbed final, and wing-low de-crab flare.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = false;
        s.crosswind_kt = 12.0;
        s.gust_kt = 4.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = false;
        s.seed = 108;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "airborne_kpao_pattern";
        s.name = "KPAO Traffic Pattern (Downwind)";
        s.description = "Airborne on KPAO RWY 31 left downwind at 1,004 ft MSL. Great for testing Runway Incursion Go-Arounds & Flare.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1004.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = true;
        s.seed = 502;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "imc_ksjc_ils";
        s.name = "San Jose IMC ILS 30L Approach";
        s.description = "Airborne in coastal IMC intercepting KSJC ILS 30L. Try failing the Vacuum Pump for partial-panel IMC autoland.";
        s.departure_icao = "KSJC";
        s.destination_icao = "KSJC";
        s.departure_runway = "30L";
        s.destination_runway = "30L";
        s.start_airborne = true;
        s.force_ils_approach = true;
        s.cruise_alt_msl_ft = 2500.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 1.5;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 503;
        s.category = "IMC / Partial-Panel";
        s.weather_profile = WeatherProfileId::SAN_JOSE_IMC;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "kpao_to_khaf_xc";
        s.name = "Cross-Country KPAO -> KHAF (Cold & Dark)";
        s.description = "Complete ramp-to-ramp NorCal cross-country over the Santa Cruz Mountains to non-towered Half Moon Bay.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = false;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = true;
        s.seed = 504;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "ktvl_high_da";
        s.name = "South Lake Tahoe High-DA (6,268 ft)";
        s.description = "Mountain departure & pattern at KTVL testing high-density-altitude takeoff & cruise mixture leaning.";
        s.departure_icao = "KTVL";
        s.destination_icao = "KTVL";
        s.departure_runway = "18";
        s.destination_runway = "18";
        s.start_airborne = false;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.5;
        s.oat_c = 22.0;
        s.spawn_pattern_traffic = false;
        s.seed = 505;
        s.category = "Mountain / High-DA";
        push(std::move(s));
    }

    // 8..20: Phase 7
    {
        ScenarioSpec s;
        s.id = "efato_kpao_350ft";
        s.name = "EFATO @ 350 ft AGL (KPAO RWY 31)";
        s.description = "Engine seizure automatically injected at 350 ft AGL after KPAO RWY 31 takeoff in an 8 kt crosswind; tests impossible-turn rejection and off-field forced landing.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = false;
        s.crosswind_kt = 8.0;
        s.gust_kt = 2.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 412;
        s.category = "Emergency";
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::ALT_AGL_FT, 350.0, std::nullopt, ChaosFaultId::KILL_ENGINE, std::nullopt, std::nullopt};
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "dead_stick_ksjc_glide";
        s.name = "Dead-Stick Glide to KSJC RWY 30L";
        s.description = "Engine failure at 3,200 ft MSL approaching KSJC; tests 2 Hz glide-footprint solver, S-turns, forward slip, and dead-stick runway touchdown.";
        s.departure_icao = "KSJC";
        s.destination_icao = "KSJC";
        s.departure_runway = "30L";
        s.destination_runway = "30L";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3200.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 420;
        s.category = "Emergency";
        AirbornePresetSpec ap;
        ap.airport_icao = "KSJC";
        ap.runway_id = "30L";
        ap.along_m = -6500.0;
        ap.cross_m = -350.0;
        ap.alt_msl_ft = 3200.0;
        ap.ias_kt = 90.0;
        s.airborne_preset = ap;
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 3.0, std::nullopt, ChaosFaultId::KILL_ENGINE, std::nullopt, std::nullopt};
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "pacific_water_ditching";
        s.name = "Pacific Ocean Water Ditching (Offshore KHAF)";
        s.description = "Engine failure offshore west of Half Moon Bay beyond land glide range; executes C172P POH into-wind water ditching checklist.";
        s.departure_icao = "KHAF";
        s.destination_icao = "KHAF";
        s.departure_runway = "30";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1800.0;
        s.crosswind_kt = 10.0;
        s.gust_kt = 2.0;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 701;
        s.category = "Emergency";
        FaultConfig f;
        f.engine_seized = true;
        s.initial_faults = f;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.5134;
        ap.lon_deg = -122.6512;
        ap.alt_msl_ft = 1800.0;
        ap.ias_kt = 85.0;
        ap.heading_true_deg = 270.0;
        ap.throttle = 0.0;
        s.airborne_preset = ap;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "triple_fault_kmry_ils";
        s.name = "KMRY Triple-Fault IMC ILS 10R";
        s.description = "Monterey ILS 10R approach in IMC & 10 kt crosswind with simultaneous Vacuum, Pitot, and Alternator failures.";
        s.departure_icao = "KMRY";
        s.destination_icao = "KMRY";
        s.departure_runway = "10R";
        s.destination_runway = "10R";
        s.start_airborne = true;
        s.force_ils_approach = true;
        s.cruise_alt_msl_ft = 2500.0;
        s.crosswind_kt = 10.0;
        s.gust_kt = 3.0;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 703;
        s.category = "IMC / Compound";
        s.turbulence_intensity = 0.30;
        FaultConfig f;
        f.vacuum_pump_failed = true;
        f.pitot_blocked = true;
        f.alternator_failed = true;
        s.initial_faults = f;
        s.weather_profile = WeatherProfileId::KMRY_IMC;
        AirbornePresetSpec ap;
        ap.airport_icao = "KMRY";
        ap.runway_id = "10R";
        ap.along_m = -14000.0;
        ap.cross_m = 600.0;
        ap.alt_msl_ft = 2500.0;
        ap.ias_kt = 88.0;
        s.airborne_preset = ap;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "double_diversion_fog_gauntlet";
        s.name = "Double Diversion Fog Gauntlet (KPAO -> KHAF -> KSJC -> KLVK)";
        s.description = "Coastal fog closes KHAF triggering ILS diversion to KSJC, followed by a short-final runway incursion forcing secondary diversion to KLVK.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 4500.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 1.5;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 719;
        s.category = "IMC / Diversion";
        s.weather_profile = WeatherProfileId::KHAF_COASTAL_FOG;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.495;
        ap.lon_deg = -122.34;
        ap.alt_msl_ft = 4500.0;
        ap.ias_kt = 92.0;
        ap.heading_true_deg = 275.0;
        s.airborne_preset = ap;
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::DIVERSION_FINAL_M, 3600.0, std::nullopt, ChaosFaultId::RUNWAY_INCURSION, std::nullopt, std::nullopt};
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "static_port_blocked_xc";
        s.name = "Blocked Static Port Cross-Country (KPAO -> KHAF)";
        s.description = "Airborne Peninsula cruise with a frozen static port; voter detects baro/GPS divergence and switches to WAAS GPS altitude & synthetic IAS.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 704;
        s.category = "Sensor Fault";
        FaultConfig f;
        f.static_port_blocked = true;
        s.initial_faults = f;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "inoperable_flaps_kpao";
        s.name = "No-Flap Crosswind Landing (KPAO RWY 31)";
        s.description = "Flap motor circuit breaker tripped in KPAO pattern with 8 kt crosswind; adapts final IAS (+7 kt), flatter flare, and firmer braking.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1004.0;
        s.crosswind_kt = 8.0;
        s.gust_kt = 2.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 705;
        s.category = "Mechanical Fault";
        FaultConfig f;
        f.flaps_inoperable = true;
        s.initial_faults = f;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "stuck_flaps_30_vfe_cap";
        s.name = "Jammed Flaps 30 deg Vfe Envelope Protection (KPAO)";
        s.description = "Flaps jammed full down at 30 deg in KPAO pattern; enforces strict < 85 KIAS Vfe envelope cap across climbs, go-arounds, and approaches.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1004.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 706;
        s.category = "Mechanical Fault";
        FaultConfig f;
        f.flaps_inoperable = true;
        s.initial_faults = f;
        AirbornePresetSpec ap;
        ap.airport_icao = "KPAO";
        ap.runway_id = "31";
        ap.along_m = 250.0;
        ap.cross_m = -1150.0;
        ap.alt_msl_ft = 1004.0;
        ap.ias_kt = 70.0;
        ap.flaps_deg = 30.0;
        s.airborne_preset = ap;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "microburst_final_kpao";
        s.name = "Microburst Wind Shear on Final (KPAO RWY 31)";
        s.description = "Severe 1,050 fpm downdraft & tailwind microburst cell on KPAO RWY 31 short final; triggers WIND_SHEAR_ESCAPE go-around and re-sequencing.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1004.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = 18.0;
        s.spawn_pattern_traffic = false;
        s.seed = 708;
        s.category = "Wind Shear";
        s.weather_profile = WeatherProfileId::KPAO_FINAL_MICROBURST;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "gust_go_around_wind_diversion";
        s.name = "22 kt Crosswind Gale -> Wind Diversion (KPAO -> KLVK)";
        s.description = "22 kt beam crosswind gale on KPAO RWY 31 exceeds C172P limit, forcing balked-landing go-around and diversion to wind-aligned KLVK RWY 07L.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 1004.0;
        s.crosswind_kt = 22.0;
        s.gust_kt = 5.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = false;
        s.seed = 710;
        s.category = "Wind Shear";
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "deep_stall_recovery_bay";
        s.name = "Deep Banked Stall Recovery (SF Bay)";
        s.description = "Aircraft initialized in a deep nose-high banked aerodynamic stall over SF Bay; autonomous upset recovery unloads, levels wings, and restores cruise.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3800.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 707;
        s.category = "Upset Recovery";
        AirbornePresetSpec ap;
        ap.lat_deg = 37.46;
        ap.lon_deg = -122.15;
        ap.alt_msl_ft = 3800.0;
        ap.ias_kt = 46.0;
        ap.heading_true_deg = 250.0;
        ap.pitch_deg = 18.0;
        ap.roll_deg = 20.0;
        ap.throttle = 0.0;
        ap.ignore_initial_stall_s = 5.0;
        s.airborne_preset = ap;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "extreme_15kt_crosswind_kpao";
        s.name = "POH Max 15 kt Crosswind + Heavy Turbulence (KPAO)";
        s.description = "Full cold-and-dark gate-to-gate flight at KPAO at the 15 kt POH demonstrated crosswind limit with 5 kt gusts and 0.65 Dryden turbulence.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = false;
        s.crosswind_kt = 15.0;
        s.gust_kt = 5.0;
        s.oat_c = 17.0;
        s.spawn_pattern_traffic = false;
        s.seed = 714;
        s.category = "Crosswind";
        s.turbulence_intensity = 0.65;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "oil_loss_precautionary_diversion";
        s.name = "In-Flight Oil Pressure Loss Diversion (KPAO -> KHAF)";
        s.description = "Oil pump failure drops oil pressure below 25 psi in cruise; triggers precautionary diversion to nearest paved runway with dead-stick handoff readiness.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.0;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 718;
        s.category = "Emergency";
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 3.0, std::nullopt, ChaosFaultId::FAIL_OIL_PUMP, std::nullopt, std::nullopt};
        s.emergency_mode = true;
        push(std::move(s));
    }

    // 21..24: Phase 8
    {
        ScenarioSpec s;
        s.id = "ksfo_to_ktvl_sierra_xc";
        s.name = "San Francisco (KSFO) -> Lake Tahoe (KTVL) Sierra Crossing";
        s.description = "Airborne Sierra Nevada cross-country from San Francisco Class B across the Central Valley and Desolation Crest into Lake Tahoe (6,268 ft MSL).";
        s.departure_icao = "KSFO";
        s.destination_icao = "KTVL";
        s.departure_runway = "28R";
        s.destination_runway = "18";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 10500.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = true;
        s.seed = 801;
        s.category = "Sierra / Theater";
        AirbornePresetSpec ap;
        ap.lat_deg = 37.72;
        ap.lon_deg = -122.15;
        ap.alt_msl_ft = 9500.0;
        ap.ias_kt = 92.0;
        ap.heading_true_deg = 55.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "ktvl_tahoe_offshore_ditch";
        s.name = "Lake Tahoe (6,225 ft MSL) Alpine Water Ditching";
        s.description = "Engine seizure offshore over Lake Tahoe at 7,600 ft MSL beyond shore glide range; executes high-altitude alpine lake water ditching using real DEM water mask.";
        s.departure_icao = "KTVL";
        s.destination_icao = "KTVL";
        s.departure_runway = "36";
        s.destination_runway = "36";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 7600.0;
        s.crosswind_kt = 8.0;
        s.gust_kt = 2.0;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 802;
        s.category = "Emergency";
        FaultConfig f;
        f.engine_seized = true;
        s.initial_faults = f;
        AirbornePresetSpec ap;
        ap.lat_deg = 39.09;
        ap.lon_deg = -120.04;
        ap.alt_msl_ft = 7600.0;
        ap.ias_kt = 80.0;
        ap.heading_true_deg = 10.0;
        ap.throttle = 0.0;
        s.airborne_preset = ap;
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "ridge_shadow_efato_kgoo";
        s.name = "Sierra Ridge-Shadowed Glide Solver (KGOO Grass Valley)";
        s.description = "Engine seizure near Grass Valley (KGOO 3,152 ft) foothills demonstrating ray-marched 3D mountain ridge occlusion in the 36-azimuth glide footprint solver.";
        s.departure_icao = "KGOO";
        s.destination_icao = "KGOO";
        s.departure_runway = "25";
        s.destination_runway = "25";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 5000.0;
        s.crosswind_kt = 2.0;
        s.gust_kt = 1.0;
        s.oat_c = 18.0;
        s.spawn_pattern_traffic = false;
        s.seed = 803;
        s.category = "Mountain / High-DA";
        AirbornePresetSpec ap;
        ap.airport_icao = "KGOO";
        ap.runway_id = "25";
        ap.along_m = -4200.0;
        ap.cross_m = 0.0;
        ap.alt_msl_ft = 5000.0;
        ap.ias_kt = 86.0;
        s.airborne_preset = ap;
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 0.5, std::nullopt, ChaosFaultId::KILL_ENGINE, std::nullopt, std::nullopt};
        s.emergency_mode = true;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "ksjc_downtown_skyline_ils";
        s.name = "San Jose ILS 30L Over Downtown Skyline & Obstacle Audit";
        s.description = "Stabilized ILS 30L approach over Downtown San Jose's 295 ft skyline corridor with live 3D obstacle clearance & CheckrideExaminer collision auditing.";
        s.departure_icao = "KSJC";
        s.destination_icao = "KSJC";
        s.departure_runway = "30L";
        s.destination_runway = "30L";
        s.start_airborne = true;
        s.force_ils_approach = true;
        s.cruise_alt_msl_ft = 2500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 804;
        s.category = "IMC / Partial-Panel";
        s.weather_profile = WeatherProfileId::SAN_JOSE_IMC;
        AirbornePresetSpec ap;
        ap.airport_icao = "KSJC";
        ap.runway_id = "30L";
        ap.along_m = -12500.0;
        ap.cross_m = 200.0;
        ap.alt_msl_ft = 2400.0;
        ap.ias_kt = 88.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }

    // 25..29: Phase 9
    {
        ScenarioSpec s;
        s.id = "echo_summit_pass_astar_xc";
        s.name = "Echo Summit 3D A* Pass & Right-Traffic Teardrop (KPVF -> KTVL 36)";
        s.description = "3D A* terrain-pass routing from Placerville through Echo Summit Pass (~7,415 ft) into South Lake Tahoe RWY 36 with +500 ft midfield overhead teardrop right-traffic entry.";
        s.departure_icao = "KPVF";
        s.destination_icao = "KTVL";
        s.departure_runway = "23";
        s.destination_runway = "36";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 9000.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 10.0;
        s.spawn_pattern_traffic = false;
        s.seed = 901;
        s.category = "Phase 9 / Nav & IFR";
        s.pattern_entry_mode = chart::PatternEntryMode::OVERHEAD_TEARDROP;
        AirbornePresetSpec ap;
        ap.lat_deg = 38.745;
        ap.lon_deg = -120.66;
        ap.alt_msl_ft = 8800.0;
        ap.ias_kt = 90.0;
        ap.heading_true_deg = 72.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "bravo_denied_and_restricted_astar";
        s.name = "SF Class B Denied & R-2531 3D A* Avoidance (KPAO -> KDVO)";
        s.description = "ATC denies San Francisco Class B transition; LeftSeat dynamically re-plans 3D A* legs around/under the KSFO wedding-cake shelves with zero airspace violations.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KDVO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 4500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 902;
        s.category = "Phase 9 / Nav & IFR";
        s.deny_bravo_transition = true;
        s.enforce_airspace = true;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.465;
        ap.lon_deg = -122.120;
        ap.alt_msl_ft = 2400.0;
        ap.ias_kt = 90.0;
        ap.heading_true_deg = 325.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "ktvl_rnav_lpv_18_mountain_imc";
        s.name = "Lake Tahoe RNAV (GPS) RWY 18 WAAS LPV (Mountain IMC)";
        s.description = "WAAS GPS LPV approach over Lake Tahoe into KTVL RWY 18 in 450 ft mountain IMC; click Degrade WAAS in Chaos Panel to trigger live LPV -> LNAV downgrade.";
        s.departure_icao = "KTVL";
        s.destination_icao = "KTVL";
        s.departure_runway = "18";
        s.destination_runway = "18";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 8800.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 10.0;
        s.spawn_pattern_traffic = false;
        s.seed = 903;
        s.category = "Phase 9 / Nav & IFR";
        s.weather_profile = WeatherProfileId::KTVL_MOUNTAIN_IMC;
        s.approach_procedure_id = "KTVL_RNAV_18";
        AirbornePresetSpec ap;
        ap.airport_icao = "KTVL";
        ap.runway_id = "18";
        ap.along_m = -14500.0;
        ap.cross_m = 200.0;
        ap.alt_msl_ft = 8700.0;
        ap.ias_kt = 86.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "kccr_vor_dme_19r_gps_denied";
        s.name = "GPS-Denied VOR/DME RWY 19R IMC (KCCR · CCR 117.00)";
        s.description = "Complete WAAS GPS failure in IMC approaching Concord; flies raw NAV1 CCR 117.00 radial, cone-of-confusion passage, and DME stepdowns to MDA and landing.";
        s.departure_icao = "KCCR";
        s.destination_icao = "KCCR";
        s.departure_runway = "19R";
        s.destination_runway = "19R";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 2400.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.0;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 904;
        s.category = "Phase 9 / Nav & IFR";
        FaultConfig f;
        f.gps_failed = true;
        s.initial_faults = f;
        s.weather_profile = WeatherProfileId::KCCR_VOR_IMC;
        s.approach_procedure_id = "KCCR_VOR_DME_19R";
        AirbornePresetSpec ap;
        ap.lat_deg = 38.128;
        ap.lon_deg = -122.032;
        ap.alt_msl_ft = 2100.0;
        ap.ias_kt = 84.0;
        ap.heading_true_deg = 187.4;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "khaf_rnav_missed_approach_hold";
        s.name = "Half Moon Bay RNAV 30 Below-Minimums Missed Approach -> Hold";
        s.description = "Dense 100 ft / 0.25 SM coastal fog at KHAF; reaches DA with runway not in sight, executes published missed approach climb, and enters wind-corrected AIM 5-3-8 hold.";
        s.departure_icao = "KHAF";
        s.destination_icao = "KHAF";
        s.departure_runway = "30";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 2400.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 1.5;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 905;
        s.category = "Phase 9 / Nav & IFR";
        s.weather_profile = WeatherProfileId::KHAF_BELOW_MINIMUMS_FOG;
        s.approach_procedure_id = "KHAF_RNAV_30";
        AirbornePresetSpec ap;
        ap.airport_icao = "KHAF";
        ap.runway_id = "30";
        ap.along_m = -12500.0;
        ap.cross_m = 150.0;
        ap.alt_msl_ft = 2100.0;
        ap.ias_kt = 85.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }

    // 30..34: Phase 10
    {
        ScenarioSpec s;
        s.id = "sierra_mountain_wave_escape_xc";
        s.name = "Sierra Lee-Wave & Ridge Lift Escape (KTVL -> KTRK 29)";
        s.description = "26 kt westerly cross-crest Sierra flow generating continuous DEM-gradient ridge lift, lee-wave downdrafts & rotor turbulence across Tahoe/Donner Pass into wind-aligned Truckee RWY 29.";
        s.departure_icao = "KTVL";
        s.destination_icao = "KTRK";
        s.departure_runway = "36";
        s.destination_runway = "29";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 9500.0;
        s.wind_from_true_deg = 270.0;
        s.wind_speed_kt = 26.0;
        s.gust_kt = 4.0;
        s.oat_c = 8.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1001;
        s.category = "Phase 10 / Study Physics";
        AirbornePresetSpec ap;
        ap.lat_deg = 39.00;
        ap.lon_deg = -120.06;
        ap.alt_msl_ft = 9500.0;
        ap.ias_kt = 88.0;
        ap.heading_true_deg = 345.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "freezing_imc_structural_icing_escape";
        s.name = "Supercooled IMC Structural Icing -> Warm-Valley Escape (KPVF -> KSAC)";
        s.description = "Foothills cruise in -5 C supercooled clouds accreting structural wing ice (immune to pitot/carb heat); zero-cheat performance-deficit detector caps flaps <= 10 deg and escapes to warm Sacramento Valley air.";
        s.departure_icao = "KPVF";
        s.destination_icao = "KSAC";
        s.departure_runway = "23";
        s.destination_runway = "20";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 7500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 9.5;
        s.spawn_pattern_traffic = false;
        s.seed = 1002;
        s.category = "Phase 10 / Study Physics";
        s.weather_profile = WeatherProfileId::SIERRA_FREEZING_IMC_ICING;
        s.emergency_mode = true;
        AirbornePresetSpec ap;
        ap.lat_deg = 38.72;
        ap.lon_deg = -120.78;
        ap.alt_msl_ft = 7500.0;
        ap.ias_kt = 88.0;
        ap.heading_true_deg = 255.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "o22_columbia_soft_field_turf_gate_to_gate";
        s.name = "Columbia (O22) Grass Runway 17G Soft-Field Gate-to-Gate";
        s.description = "Full ramp-to-ramp POH Soft-Field operations on Columbia Airport's real turf runway 17G (2,600x100 ft): aft-stick turf taxi, early nosewheel lift, ground-effect acceleration, and power-cushioned turf touchdown.";
        s.departure_icao = "O22";
        s.destination_icao = "O22";
        s.departure_runway = "17G";
        s.destination_runway = "17G";
        s.start_airborne = false;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1003;
        s.category = "Phase 10 / Study Physics";
        s.field_ops_mode = chart::FieldOpsMode::SOFT_FIELD;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "heavy_gross_weight_short_field_fuel_balance";
        s.name = "Max-Gross Short-Field & Active Fuel Balancing (KPAO -> KLVK)";
        s.description = "2,378 lb 4-occupant + baggage load with 17 L / 11 R gal asymmetric fuel; executes POH Short-Field static-power brake-release takeoff, weight-scaled speeds, and active LEFT/RIGHT tank balancing.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KLVK";
        s.departure_runway = "31";
        s.destination_runway = "25R";
        s.start_airborne = false;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 17.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1004;
        s.category = "Phase 10 / Study Physics";
        chart::WeightAndBalanceConfig wb;
        wb.pilot_lbs = 185.0;
        wb.copilot_lbs = 175.0;
        wb.rear_left_pax_lbs = 165.0;
        wb.rear_right_pax_lbs = 160.0;
        wb.baggage_lbs = 25.0;
        s.weight_balance = wb;
        s.initial_fuel = FuelTankPair{17.0, 11.0};
        s.field_ops_mode = chart::FieldOpsMode::SHORT_FIELD;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "windmilling_vs_seized_wet_runway_landing";
        s.name = "Windmilling Prop Glide & Wet Slick Runway Rollout (KPAO)";
        s.description = "Fuel exhaustion produces a windmilling propeller (~880 RPM, +23.5 lb drag, L/D ~ 7.7) forcing a steeper glide to wet KPAO RWY 31 (mu=0.42) with progressive slip-guarded wet braking.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 2900.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 13.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1005;
        s.category = "Phase 10 / Study Physics";
        s.initial_fuel = FuelTankPair{0.01, 0.01};
        s.surface_contamination = chart::SurfaceContamination::WET;
        s.emergency_mode = true;
        AirbornePresetSpec ap;
        ap.airport_icao = "KPAO";
        ap.runway_id = "31";
        ap.along_m = -4200.0;
        ap.cross_m = -120.0;
        ap.alt_msl_ft = 2900.0;
        ap.ias_kt = 84.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }

    // 35..39: Phase 11
    {
        ScenarioSpec s;
        s.id = "tracon_multi_sector_vectors_ils_ksjc";
        s.name = "Multi-Sector TRACON Handoffs & Vectors to KSJC ILS 30L";
        s.description = "Departs Concord (KCCR) under NCT East Bay (119.90/125.35) with discrete Mode C squawk, hands off across sector boundary to NCT South Bay (120.10), flies MVA-safe downwind/base/30 deg final radar vectors onto KSJC ILS 30L, and transfers to KSJC Tower (124.00).";
        s.departure_icao = "KCCR";
        s.destination_icao = "KSJC";
        s.departure_runway = "19R";
        s.destination_runway = "30L";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 4500.0;
        s.wind_from_true_deg = 320.0;
        s.wind_speed_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 15.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1101;
        s.category = "Phase 11 / TRACON & Traffic";
        s.radar_vectors_arrival = true;
        s.enforce_airspace = true;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.8200;
        ap.lon_deg = -121.9800;
        ap.alt_msl_ft = 4500.0;
        ap.ias_kt = 92.0;
        ap.heading_true_deg = 172.0;
        ap.throttle = 0.72;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "enroute_far91113_headon_and_crossing_xc";
        s.name = "FAR 91.113 Enroute CPA Gauntlet (KLVK -> KMOD)";
        s.description = "Cross-country cruise from Livermore to Modesto encountering a non-cooperative head-on intruder (91.113(e)) and a right-crossing converging aircraft (91.113(d)); executes zero-cheat 3D ADS-B CPA right-hand avoidance and clean route re-intercept.";
        s.departure_icao = "KLVK";
        s.destination_icao = "KMOD";
        s.departure_runway = "25R";
        s.destination_runway = "28R";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 17.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1102;
        s.category = "Phase 11 / TRACON & Traffic";
        s.traffic_profile = TrafficProfileId::FAR91113_GAUNTLET_KLVK_KMOD;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.6870;
        ap.lon_deg = -121.4870;
        ap.alt_msl_ft = 3500.0;
        ap.ias_kt = 92.0;
        ap.heading_true_deg = 105.0;
        ap.throttle = 0.72;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "explicit_taxi_clearance_and_ground_yield_ksjc";
        s.name = "Explicit Taxi Clearance (via Delta) & Ground Yield (KSJC)";
        s.description = "Cold-and-dark gate-to-gate at KSJC: Ground assigns outer Taxilane Delta ('via Delta, Alpha-1') with AIM 4-3-18 readback while lead surface traffic queues ahead at Hold Short 30L, verifying 24 m progressive braking standoff and zero route deviation.";
        s.departure_icao = "KSJC";
        s.destination_icao = "KSJC";
        s.departure_runway = "30L";
        s.destination_runway = "30L";
        s.start_airborne = false;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1103;
        s.category = "Phase 11 / TRACON & Traffic";
        s.assigned_departure_taxiways = {"D", "A1"};
        s.traffic_profile = TrafficProfileId::KSJC_GROUND_QUEUE_AND_ALPHA_BUSY;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "untowered_ctaf_overtake_and_ground_khaf";
        s.name = "FAR 91.113(f) Overtake & Untowered CTAF Sequencing (KSQL -> KHAF)";
        s.description = "Crosses from San Carlos to untowered Half Moon Bay: overtakes a slower 68 kt coastal aircraft on the right (91.113(f)), receives TRACON frequency change approved (squawk 1200), and sequences onto KHAF CTAF.";
        s.departure_icao = "KSQL";
        s.destination_icao = "KHAF";
        s.departure_runway = "30";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3000.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1104;
        s.category = "Phase 11 / TRACON & Traffic";
        s.traffic_profile = TrafficProfileId::COASTAL_OVERTAKE_KSQL_KHAF;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.5125;
        ap.lon_deg = -122.2650;
        ap.alt_msl_ft = 3000.0;
        ap.ias_kt = 94.0;
        ap.heading_true_deg = 270.0;
        ap.throttle = 0.74;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "sierra_zoa_center_handoff_to_reno_krno";
        s.name = "High-Sierra ZOA Center (127.95) -> Reno Approach (119.20) -> KRNO ILS 17R";
        s.description = "High-Sierra departure from Truckee (KTRK) under Oakland Center (127.95) with mountain MVA protection, handing off to Reno Approach (119.20) for terminal radar vectors onto KRNO Class C ILS 17R and Reno Tower (118.70).";
        s.departure_icao = "KTRK";
        s.destination_icao = "KRNO";
        s.departure_runway = "29";
        s.destination_runway = "17R";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 9500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1105;
        s.category = "Phase 11 / TRACON & Traffic";
        s.radar_vectors_arrival = true;
        s.enforce_airspace = true;
        AirbornePresetSpec ap;
        ap.lat_deg = 39.4600;
        ap.lon_deg = -120.1100;
        ap.alt_msl_ft = 9500.0;
        ap.ias_kt = 88.0;
        ap.heading_true_deg = 78.0;
        ap.throttle = 0.85;
        s.airborne_preset = ap;
        push(std::move(s));
    }

    // 40..42: Phase 12 Triplex-FCC / Simplex Scenarios
    {
        ScenarioSpec s;
        s.id = "triplex_fcc_single_lane_failover";
        s.name = "Phase 12: Triplex FCC Lane-A Hardover -> Degraded Duplex";
        s.description = "Airborne Peninsula cruise (KPAO -> KHAF @ 3,500 ft) injecting a Lane-A hardover at t=4.0 s; MVS isolates Lane A within 0.25 s (15 ticks) and continues smoothly in DEGRADED_DUPLEX.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KHAF";
        s.departure_runway = "31";
        s.destination_runway = "30";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 3500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1201;
        s.category = "Phase 12 / DAL-A FCC";
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 4.0, std::nullopt, ChaosFaultId::FAULT_FCC_LANE_A, std::nullopt, std::nullopt};
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "triplex_fcc_dual_fault_simplex";
        s.name = "Phase 12: Dual-Lane FCC Fault -> MON Simplex Safe-Envelope";
        s.description = "Airborne KSJC ILS 30L @ 2,500 ft with timed Lane-A + Lane-B faults at t=5.0 s; MVS promotes independent MON Simplex safe-envelope controller.";
        s.departure_icao = "KSJC";
        s.destination_icao = "KSJC";
        s.departure_runway = "30L";
        s.destination_runway = "30L";
        s.start_airborne = true;
        s.force_ils_approach = true;
        s.cruise_alt_msl_ft = 2500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 13.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1202;
        s.category = "Phase 12 / DAL-A FCC";
        s.weather_profile = WeatherProfileId::SAN_JOSE_IMC;
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 5.0, std::nullopt, ChaosFaultId::FAULT_FCC_LANE_A, ChaosFaultId::FAULT_FCC_LANE_B, std::nullopt};
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "triplex_adahrs_ssm_isolation";
        s.name = "Phase 12: Triplex ADAHRS SSM=FT + NaN 0-Tick Voter Isolation";
        s.description = "Airborne KMRY ILS 10R IMC @ 2,500 ft initialized with ADAHRS-1 SSM=FT and timed ADAHRS-2 NaN injection at t=4.0 s; 0-tick voter isolates both and locks ADAHRS-3.";
        s.departure_icao = "KMRY";
        s.destination_icao = "KMRY";
        s.departure_runway = "10R";
        s.destination_runway = "10R";
        s.start_airborne = true;
        s.force_ils_approach = true;
        s.cruise_alt_msl_ft = 2500.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 1.5;
        s.oat_c = 12.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1203;
        s.category = "Phase 12 / DAL-A FCC";
        s.weather_profile = WeatherProfileId::KMRY_IMC;
        FaultConfig f;
        f.fcc_faults.adahrs_ssm_override[0] = static_cast<uint8_t>(ARINC_SSM_FT);
        s.initial_faults = f;
        AirbornePresetSpec ap;
        ap.airport_icao = "KMRY";
        ap.runway_id = "10R";
        ap.along_m = -14000.0;
        ap.cross_m = 450.0;
        ap.alt_msl_ft = 2500.0;
        ap.ias_kt = 88.0;
        s.airborne_preset = ap;
        s.timed_trigger = TimedTriggerSpec{
            TimedTriggerType::SIM_TIME_S, 4.0, std::nullopt, std::nullopt, std::nullopt, 1};
        push(std::move(s));
    }

    // 43..48: Phase 13 All-Weather Modeling & Stress Verification Scenarios
    {
        ScenarioSpec s;
        s.id = "squall_line_nexrad_reroute_xc";
        s.name = "Phase 13: Moving 54 dBZ Squall Line -> 4D FIS-B NEXRAD Reroute (KLVK -> KSAC)";
        s.description = "Airborne Central Valley cross-country (KLVK -> KSAC @ 4,500 ft) confronting an eastward-advecting 54 dBZ convective thunderstorm squall line with hail, lightning, and outflow shear; executes zero-cheat 4D FIS-B NEXRAD A* lateral avoidance and Va turbulence mode.";
        s.departure_icao = "KLVK";
        s.destination_icao = "KSAC";
        s.departure_runway = "25R";
        s.destination_runway = "20";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 4500.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = 21.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1301;
        s.category = "Phase 13 / All-Weather";
        s.weather_profile = WeatherProfileId::SQUALL_LINE_VALLEY_NEXRAD;
        AirbornePresetSpec ap;
        ap.lat_deg = 37.8000;
        ap.lon_deg = -121.7700;
        ap.alt_msl_ft = 4500.0;
        ap.ias_kt = 92.0;
        ap.heading_true_deg = 20.0;
        ap.throttle = 0.72;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "freezing_rain_inversion_clear_ice_escape";
        s.name = "Phase 13: Warm-Nose Inversion Freezing Rain (FZRA) -> DAL-A Flap Lockout & Escape";
        s.description = "Sierra foothills cruise (KPVF -> KSAC @ 7,500 ft) beneath a +3.9 C warm-nose melting inversion into -4.3 C sub-freezing air generating rapid 2.6x glaze clear icing; DAL-A FCC enforces auto pitot heat, +8 kt ice stall margin, and <=10 deg tailplane-ice flap lockout during warm-valley escape.";
        s.departure_icao = "KPVF";
        s.destination_icao = "KSAC";
        s.departure_runway = "23";
        s.destination_runway = "20";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 7500.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 1.5;
        s.oat_c = 10.5;
        s.spawn_pattern_traffic = false;
        s.seed = 1302;
        s.category = "Phase 13 / All-Weather";
        s.weather_profile = WeatherProfileId::SIERRA_FREEZING_RAIN_INVERSION;
        s.emergency_mode = true;
        AirbornePresetSpec ap;
        ap.lat_deg = 38.7200;
        ap.lon_deg = -120.7800;
        ap.alt_msl_ft = 7500.0;
        ap.ias_kt = 88.0;
        ap.heading_true_deg = 255.0;
        ap.throttle = 0.72;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "tahoe_blizzard_compacted_snow_rnav";
        s.name = "Phase 13: -14 C Tahoe Blizzard RNAV 18 -> AIM 7-3-1 Cold-Temp & RCC 3 Anti-Skid";
        s.description = "Sub-zero (-14 C) Sierra snowstorm WAAS RNAV RWY 18 approach into Lake Tahoe (KTVL) applying FAA AIM 7-3-1 cold-temperature altitude correction and closed-loop TALPA anti-skid rollout on RCC 3 compacted snow (mu=0.28).";
        s.departure_icao = "KTVL";
        s.destination_icao = "KTVL";
        s.departure_runway = "18";
        s.destination_runway = "18";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 9000.0;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = -14.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1303;
        s.category = "Phase 13 / All-Weather";
        s.weather_profile = WeatherProfileId::KTVL_BLIZZARD_SNOW_IMC;
        s.approach_procedure_id = "KTVL_RNAV_18";
        s.surface_contamination = chart::SurfaceContamination::COMPACTED_SNOW;
        AirbornePresetSpec ap;
        ap.airport_icao = "KTVL";
        ap.runway_id = "18";
        ap.along_m = -14500.0;
        ap.cross_m = 200.0;
        ap.alt_msl_ft = 8950.0;
        ap.ias_kt = 86.0;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "arctic_cold_soak_gate_to_gate_ktrk";
        s.name = "Phase 13: -20 C Arctic Cold-Soak Gate-to-Gate (KTRK · RCC 3 Compacted Snow)";
        s.description = "Cold-and-dark -20 C ramp-to-ramp flight at Truckee-Tahoe (5,904 ft): 2.9x cold-battery cranking voltage sag, 6-stroke cold priming, slow oil-gallery prime, 1000 RPM Vernatherm cold-oil warmup hold (>=75 F before 1700 RPM run-up), and snow-contaminated rollout.";
        s.departure_icao = "KTRK";
        s.destination_icao = "KTRK";
        s.departure_runway = "29";
        s.destination_runway = "29";
        s.start_airborne = false;
        s.crosswind_kt = 4.0;
        s.gust_kt = 1.0;
        s.oat_c = -20.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1304;
        s.category = "Phase 13 / All-Weather";
        s.weather_profile = WeatherProfileId::KTRK_ARCTIC_COLD_SOAK;
        s.surface_contamination = chart::SurfaceContamination::COMPACTED_SNOW;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "valley_extreme_heatwave_high_da_climb";
        s.name = "Phase 13: +44 C Central Valley Heatwave -> Thermal CHT/Oil Cooling Climb (KMOD -> KPVF)";
        s.description = "+44 C (111 F) Central Valley heatwave climb from Modesto to foothills Placerville at 2,310 lb gross weight (DA > 8,800 ft) through +/-480 fpm PBL thermal plumes; ThermalManagementSupervisor holds CHT < 500 F and Oil < 245 F via rich shallow cooling climb before peak-EGT cruise leaning.";
        s.departure_icao = "KMOD";
        s.destination_icao = "KPVF";
        s.departure_runway = "28R";
        s.destination_runway = "23";
        s.start_airborne = true;
        s.cruise_alt_msl_ft = 5600.0;
        s.crosswind_kt = 5.0;
        s.gust_kt = 2.0;
        s.oat_c = 44.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1305;
        s.category = "Phase 13 / All-Weather";
        s.weather_profile = WeatherProfileId::VALLEY_EXTREME_HEATWAVE_PBL;
        chart::WeightAndBalanceConfig wb;
        wb.pilot_lbs = 185.0;
        wb.copilot_lbs = 175.0;
        wb.rear_left_pax_lbs = 155.0;
        wb.rear_right_pax_lbs = 145.0;
        wb.baggage_lbs = 20.0;
        s.weight_balance = wb;
        AirbornePresetSpec ap;
        ap.lat_deg = 38.2000;
        ap.lon_deg = -120.8550;
        ap.alt_msl_ft = 1500.0;
        ap.ias_kt = 76.0;
        ap.heading_true_deg = 12.0;
        ap.throttle = 0.98;
        s.airborne_preset = ap;
        push(std::move(s));
    }
    {
        ScenarioSpec s;
        s.id = "heavy_rain_hydroplaning_short_field_kpao";
        s.name = "Phase 13: Heavy Downpour & Standing-Water Hydroplaning Short-Field (KPAO RWY 31)";
        s.description = "Cold-and-dark short-field gate-to-gate on 2,443 ft KPAO RWY 31 in heavy downpour (~29 mm/hr) and RCC 2 standing water: water-film aerodynamic penalty, Horne dynamic tire hydroplaning above Vp=50.1 kt, aerodynamic aft-stick braking, and closed-loop anti-skid rollout.";
        s.departure_icao = "KPAO";
        s.destination_icao = "KPAO";
        s.departure_runway = "31";
        s.destination_runway = "31";
        s.start_airborne = false;
        s.crosswind_kt = 6.0;
        s.gust_kt = 2.0;
        s.oat_c = 16.0;
        s.spawn_pattern_traffic = false;
        s.seed = 1306;
        s.category = "Phase 13 / All-Weather";
        s.field_ops_mode = chart::FieldOpsMode::SHORT_FIELD;
        s.weather_profile = WeatherProfileId::KPAO_HEAVY_RAIN_DOWNPOUR;
        s.surface_contamination = chart::SurfaceContamination::STANDING_WATER;
        push(std::move(s));
    }

    return v;
}

std::vector<CuratedReplaySpec> build_curated_replays() {
    std::vector<CuratedReplaySpec> v;
    std::uint16_t idx = 0;
    auto push = [&](CuratedReplaySpec r) {
        r.index = idx++;
        v.push_back(std::move(r));
    };

    push({0, "nominal_kpao_khaf_xc",
          "Nominal Cross-Country (KPAO -> KHAF)",
          "Cold & Dark Ramp-to-Ramp · Santa Cruz Ridge · Peak-EGT Lean · CTAF + ADS-B Traffic",
          "Full ramp-to-ramp NorCal cross-country from Palo Alto to Half Moon Bay.",
          "Nominal", 1.5f, "kpao_to_khaf_xc", 2850.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, true, 0.0, 0.0, 0.0, 18.0, 29.96, 301});

    push({0, "efato_kpao_save",
          "EFATO Impossible-Turn Save (KPAO RWY 31)",
          "Engine Seizure @ 350 ft AGL · 8 kt Crosswind · Zero-Stall Off-Field Forced Landing",
          "Engine failure after takeoff at 350 ft AGL with zero-stall turnback rejection.",
          "Emergency", 2.0f, "efato_kpao_350ft", 450.0, chart::MissionOutcome::EFATO_LANDING_SAFE, false, false, 0.0, 8.0, 2.0, 15.0, std::nullopt, 412});

    push({0, "imc_vacuum_out_ksjc_ils",
          "IMC Vacuum-Out ILS Autoland (KSJC 30L)",
          "Failed Dry Vacuum Pump · Tumbling Gyros · 28V Electric Turn Coordinator Partial-Panel",
          "Partial-panel precision ILS 30L autoland into San Jose in 400 ft IMC overcast.",
          "IMC / Partial-Panel", 2.5f, "imc_ksjc_ils", 560.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 13.0, std::nullopt, 441});

    push({0, "carb_ice_fouled_mag_runbook",
          "Carb-Ice & Fouled-Mag Run-Up Runbook (KPAO)",
          "1700 RPM Diagnostics · Carb-Heat Melt · 2100 RPM Peak-EGT Plug Burnoff · Full Pattern",
          "Simultaneous carb ice clearing and leaned peak-EGT spark-plug burnoff runbook.",
          "Ground Runbook", 2.0f, "kpao_gate_to_gate", 1500.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, false, 0.0, 0.0, 0.0, 10.0, std::nullopt, 604});

    push({0, "dead_stick_ksjc_runway",
          "Dead-Stick Glide to Runway (KSJC 30L)",
          "3,200 ft Engine Seizure · 2 Hz Glide Solver · S-Turns & Forward Slip to Paved Runway",
          "High-altitude engine failure glided via S-turns and forward slip onto KSJC RWY 30L.",
          "Emergency", 2.0f, "dead_stick_ksjc_glide", 450.0, chart::MissionOutcome::DEAD_STICK_LANDING_SAFE, false, false, 0.0, 0.0, 0.0, 15.0, std::nullopt, 420});

    push({0, "pacific_water_ditching",
          "Pacific Ocean Water Ditching (Offshore KHAF)",
          "Engine Loss Beyond Land Glide · Into-Wind Alignment · POH Ditching Checklist",
          "Offshore engine failure beyond land reach executing POH into-wind water ditching.",
          "Emergency", 2.5f, "pacific_water_ditching", 360.0, chart::MissionOutcome::WATER_DITCHING_SAFE, false, false, 0.0, 10.0, 2.0, 14.0, std::nullopt, 701});

    push({0, "triple_fault_kmry_ils",
          "Triple-Fault IMC ILS Autoland (KMRY 10R)",
          "Vacuum + Pitot + Alternator Failures · Partial-Panel + Synth IAS + Load Shedding",
          "Monterey ILS 10R approach in IMC surviving simultaneous vacuum, pitot, and alternator failures.",
          "IMC / Compound", 2.5f, "triple_fault_kmry_ils", 600.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 4.0, 1.0, 12.0, std::nullopt, 703});

    push({0, "double_diversion_fog_klvk",
          "Double Diversion Fog Gauntlet (KHAF -> KSJC -> KLVK)",
          "VFR-into-IMC Escape · Primary Alternate Below Cat I Minimums · KLVK ILS 25R",
          "KHAF coastal fog escape to KSJC followed by below-minimums re-diversion to KLVK ILS 25R.",
          "IMC / Diversion", 1.5f, "double_diversion_fog_gauntlet", 2300.0, chart::MissionOutcome::DIVERSION_LANDING_SAFE, false, false, 0.0, 0.0, 0.0, 15.0, std::nullopt, 719});

    push({0, "static_port_blocked_recovery",
          "Blocked Static Port & Recovery (KPAO)",
          "Frozen Static Line · WAAS GPS Alt/VSI & Synth IAS Voter · Thaw & Clean Landing",
          "Static port blockage isolated via WAAS GPS altitude/VSI voter with clean thaw recovery.",
          "Sensor Fault", 2.0f, "static_port_blocked_xc", 800.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 15.0, std::nullopt, 704});

    push({0, "inoperable_flaps_kpao",
          "No-Flap Crosswind Landing (KPAO RWY 31)",
          "Tripped Flap Motor Breaker · 8 kt Gusting Crosswind · +7 kt Final & Flatter Flare",
          "Flaps jammed retracted at 0 deg in 8 kt crosswind with adapted +7 kt final and no-flap flare.",
          "Mechanical Fault", 2.0f, "inoperable_flaps_kpao", 500.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 8.0, 2.0, 15.0, std::nullopt, 705});

    push({0, "microburst_windshear_escape",
          "Microburst Wind-Shear Escape (KPAO 31)",
          "1,150 fpm Downdraft + 16 kt Tailwind Shear · Full-Power Escape & Re-Sequenced Landing",
          "Severe final microburst wind-shear escape go-around and re-sequenced KPAO landing.",
          "Wind Shear", 2.0f, "microburst_final_kpao", 800.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 6.0, 2.0, 18.0, std::nullopt, 708});

    push({0, "gust_go_around_wind_diversion",
          "24 kt Crosswind Go-Around & Wind Diversion (KPAO -> KLVK)",
          "18+ kt Crosswind Limit Exceeded · Balked Landing · Wind-Aligned KLVK RWY 07L",
          "Excessive crosswind go-around at KPAO followed by wind-aligned diversion to KLVK RWY 07L.",
          "Wind Shear", 1.5f, "gust_go_around_wind_diversion", 1800.0, chart::MissionOutcome::DIVERSION_LANDING_SAFE, false, false, 24.0, 0.0, 2.0, 16.0, std::nullopt, 710});

    push({0, "deep_stall_and_inverted_recovery",
          "Deep Stall & 160 deg Inverted Upset Recovery (KPAO -> KHAF)",
          "44 kt Banked Stall + 160 deg Inverted Roll Upset · Zero-G-Violation POH Recovery",
          "Autonomous deep-stall recovery followed by 160 deg inverted roll upset recovery and landing.",
          "Upset Recovery", 1.5f, "deep_stall_recovery_bay", 1650.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 15.0, std::nullopt, 707});

    push({0, "extreme_crosswind_15kt_kpao",
          "POH Limit 15 kt Crosswind Gate-to-Gate (KPAO)",
          "Cold & Dark Ramp-to-Ramp · 15 kt POH Max Demonstrated Crosswind + Turbulence",
          "Full ramp-to-ramp KPAO flight at the 15 kt POH demonstrated crosswind limit.",
          "Crosswind", 1.5f, "extreme_15kt_crosswind_kpao", 1200.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, false, 0.0, 15.0, 0.0, 17.0, std::nullopt, 714});

    push({0, "oil_loss_to_dead_stick_save",
          "Oil Pressure Loss -> Dead-Stick Save (KSJC 30L)",
          "In-Flight Oil Pump Failure · Precautionary Diversion · Seizure Cascade to Paved Runway",
          "In-flight oil pressure loss diversion escalating to engine seizure and dead-stick KSJC landing.",
          "Emergency", 2.0f, "oil_loss_precautionary_diversion", 600.0, chart::MissionOutcome::DEAD_STICK_LANDING_SAFE, false, false, 0.0, 0.0, 0.0, 15.0, std::nullopt, 718});

    push({0, "sierra_crossing_kpvf_to_ktvl",
          "Sierra Crest Cross-Country (KPVF -> KTVL)",
          "Real SRTM Sierra DEM · Vx Obstacle Departure · 10,500 ft Peak-EGT · Alpine Lake Tahoe",
          "Full ramp-to-ramp Sierra crossing from Placerville mesa over 9,500 ft crest to Lake Tahoe.",
          "Sierra / Theater", 1.0f, "ksfo_to_ktvl_sierra_xc", 3500.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, true, 0.0, 0.0, 0.0, 10.0, std::nullopt, 813});

    push({0, "tahoe_alpine_water_ditching",
          "Lake Tahoe (6,225 ft) Alpine Water Ditching",
          "Real DEM Alpine Water Mask · 36-Azimuth Ridge-Occluded Glide Ring · Into-Wind Ditch",
          "Engine seizure over 6,225 ft MSL Lake Tahoe demonstrating alpine water ditching & ridge-occluded glide ring.",
          "Emergency", 2.0f, "ktvl_tahoe_offshore_ditch", 360.0, chart::MissionOutcome::WATER_DITCHING_SAFE, false, false, 9.0, 0.0, 2.0, 12.0, std::nullopt, 814});

    push({0, "echo_summit_pass_right_teardrop",
          "Echo Summit 3D A* Pass & Right-Traffic Teardrop (KTVL 36)",
          "3D Terrain-Pass A* (Echo Summit 7,366 ft) · +500 ft Midfield Teardrop · Right Traffic RWY 36",
          "3D A* Sierra pass crossing into Lake Tahoe's Right-Traffic overhead teardrop pattern.",
          "IFR & Airspace", 1.2f, "echo_summit_pass_astar_xc", 2200.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 10.0, std::nullopt, 901});

    push({0, "ktvl_rnav_lpv_to_lnav_downgrade",
          "Lake Tahoe RNAV (GPS) RWY 18 — Live LPV -> LNAV Downgrade",
          "6,268 ft Mountain IMC · WAAS Vertical Integrity Loss · Stepdown MDA & Visual Handoff",
          "Lake Tahoe mountain IMC RNAV LPV approach surviving mid-approach WAAS downgrade to LNAV.",
          "IFR & Airspace", 2.0f, "ktvl_rnav_lpv_18_mountain_imc", 1000.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 8.0, std::nullopt, 904});

    push({0, "kccr_gps_denied_vor_dme_19r",
          "GPS-Denied Raw VOR/DME RWY 19R IMC (KCCR)",
          "Total GPS Outage · Raw CCR (117.00 MHz) Radial + Cone of Confusion · DME Stepdowns",
          "Total WAAS GPS failure IMC approach flown strictly on raw CCR VOR/DME radial & stepdowns.",
          "IFR & Airspace", 2.0f, "kccr_vor_dme_19r_gps_denied", 950.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 0.0, 0.0, 14.0, std::nullopt, 905});

    push({0, "khaf_rnav_missed_approach_hold",
          "Below-Minimums Missed Approach -> Published Hold (KHAF 30)",
          "100 ft / 0.25 SM Fog + 12 kt Wind · Zero-Cheat DA Missed Approach · AIM 5-3-8 Racetrack",
          "Zero-zero fog RNAV missed approach climbing to MAHAF for a wind-corrected AIM 5-3-8 hold.",
          "IFR & Airspace", 2.0f, "khaf_rnav_missed_approach_hold", 1200.0, chart::MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED, false, false, 12.0, 0.0, 2.0, 11.0, std::nullopt, 906});

    push({0, "sierra_lee_wave_and_ridge_lift",
          "Sierra Lee-Wave & Ridge Lift Crossing (KTVL -> KTRK 29)",
          "26 kt Cross-Sierra Wind · DEM Orographic Lift & 1.35x Lee Downdrafts · Wind-Aligned KTRK 29",
          "High-wind Sierra crossing experiencing real DEM-gradient ridge lift, lee-wave downdrafts & rotor turbulence.",
          "Study Physics", 1.0f, "sierra_mountain_wave_escape_xc", 2350.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 26.0, 0.0, 4.0, 8.0, std::nullopt, 1001});

    push({0, "freezing_imc_structural_icing_escape",
          "Supercooled IMC Structural Icing -> Warm-Valley Escape (KPVF -> KSAC)",
          "-5 C Supercooled Cloud · Zero-Cheat Performance-Deficit Detector · <=10 deg Flaps · Ice Shed",
          "Foothills cruise in -5 C supercooled stratus executing zero-cheat wing icing detection & warm-valley escape.",
          "Study Physics", 1.0f, "freezing_imc_structural_icing_escape", 2850.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 6.0, 0.0, 1.5, 9.5, std::nullopt, 1002});

    push({0, "o22_columbia_soft_field_turf",
          "Columbia (O22) Grass Runway 17G Soft-Field Gate-to-Gate",
          "Real Sierra Foothills Turf Strip (2,600 ft) · Aft-Stick Turf Taxi · Ground-Effect Liftoff",
          "Cold-and-dark gate-to-gate POH Soft-Field operations on Columbia Airport's real turf runway 17G.",
          "Study Physics", 1.2f, "o22_columbia_soft_field_turf_gate_to_gate", 1900.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, false, 4.0, 0.0, 1.0, 16.0, std::nullopt, 1003});

    push({0, "tracon_multi_sector_vectors_ksjc_ils",
          "Multi-Sector NorCal TRACON Handoffs & Vectors -> KSJC ILS 30L",
          "NCT East Bay -> NCT South Bay (120.10) · Discrete Squawk · MVA Vectors · KSJC Tower (124.00)",
          "Multi-sector NorCal TRACON flight with discrete squawk, sector handoffs & MVA-safe radar vectors onto KSJC ILS 30L.",
          "TRACON & Traffic", 1.0f, "tracon_multi_sector_vectors_ils_ksjc", 2400.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 5.0, 5.0, 1.5, 15.0, std::nullopt, 1101});

    push({0, "far91113_enroute_cpa_collision_avoidance",
          "FAR 91.113 Enroute 3D CPA Collision Avoidance Gauntlet (KLVK -> KMOD)",
          "Zero-Cheat ADS-B CPA · Head-On 91.113(e) + Right-Crossing 91.113(d) · Auto Re-Intercept",
          "Central Valley cruise executing zero-cheat 3D ADS-B CPA avoidance against head-on and right-crossing intruders.",
          "TRACON & Traffic", 1.2f, "enroute_far91113_headon_and_crossing_xc", 2200.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 4.0, 0.0, 1.0, 17.0, std::nullopt, 1102});

    push({0, "ground_taxi_clearance_and_traffic_yield",
          "Explicit Taxiway Clearance (Delta) & Ground Traffic Queue Yield (KSJC)",
          "AIM 4-3-18 Readback · Parallel Taxilane Delta · 24 m Progressive Braking Standoff · Ramp-to-Ramp",
          "KSJC ramp-to-ramp flight following explicit Taxilane Delta clearance while yielding behind queued surface traffic.",
          "TRACON & Traffic", 1.2f, "explicit_taxi_clearance_and_ground_yield_ksjc", 1600.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, false, 4.0, 0.0, 1.0, 16.0, std::nullopt, 1103});

    // 28..30: Phase 12 DAL-A FCC / Simplex Replays
    push({0, "triplex_fcc_lane_a_fault_failover",
          "Phase 12: FCC Lane-A Freeze -> Degraded Duplex",
          "DAL-A Triplex MVS · 0.25 s Comparator Isolation · Zero Attitude Upset",
          "LANE_A hardover/freeze injected mid-cruise; MVS isolates Lane A in <= 0.25 s and continues in DEGRADED_DUPLEX.",
          "DAL-A FCC", 2.0f, "triplex_fcc_single_lane_failover", 1500.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 5.0, 1.5, 14.0, std::nullopt, 1201});

    push({0, "triplex_fcc_dual_fault_simplex_mon",
          "Phase 12: Dual-Lane Fault -> MON Simplex",
          "LANE_A Drift + LANE_B Hardover -> MON SIMPLEX_SAFE_ENVELOPE Backup",
          "Dual FCC lane faults injected during IMC ILS approach; MVS promotes independent MON Simplex controller for safe recovery.",
          "DAL-A FCC", 2.0f, "triplex_fcc_dual_fault_simplex", 800.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 5.0, 1.5, 13.0, std::nullopt, 1202});

    push({0, "triplex_adahrs_ssm_voter_recovery",
          "Phase 12: ADAHRS SSM=FT + NaN Voter Isolation",
          "ADAHRS-1 SSM=FT + ADAHRS-2 NaN -> 0-Tick Isolation -> Precision ILS 10R",
          "ADAHRS-1 SSM=FT and ADAHRS-2 NaN faults in Monterey IMC; 0-tick voter isolates both and locks ADAHRS-3 onto ILS 10R.",
          "DAL-A FCC", 2.0f, "triplex_adahrs_ssm_isolation", 800.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 6.0, 1.5, 12.0, std::nullopt, 1203});

    // 31..36: Phase 13 All-Weather Modeling & Stress Verification Replays
    push({0, "squall_line_nexrad_reroute_xc",
          "Phase 13: 54 dBZ Squall Line -> 4D NEXRAD Reroute (KLVK -> KSAC)",
          "Moving Convective Storm + Hail + Lightning · Zero-Cheat 4D FIS-B NEXRAD A* · Va Mode",
          "Eastward-advecting 54 dBZ thunderstorm squall line avoided via zero-cheat 4D FIS-B NEXRAD A* lateral routing and DAL-A Va turbulence mode.",
          "All-Weather", 1.2f, "squall_line_nexrad_reroute_xc", 2850.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 6.0, 2.0, 21.0, std::nullopt, 1301});

    push({0, "freezing_rain_inversion_clear_ice_escape",
          "Phase 13: Warm-Nose Inversion Freezing Rain (FZRA) Escape",
          "+3.9 C Melting Layer Aloft / -4.3 C Below · 2.6x Clear Glaze Ice · DAL-A <=10 deg Flap Lockout",
          "Warm-nose temperature inversion generating rapid freezing-rain glaze icing; DAL-A FCC locks flaps <=10 deg while escaping to warm Sacramento Valley air.",
          "All-Weather", 1.0f, "freezing_rain_inversion_clear_ice_escape", 2850.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 5.0, 1.5, 10.5, std::nullopt, 1302});

    push({0, "tahoe_blizzard_compacted_snow_rnav",
          "Phase 13: -14 C Tahoe Blizzard RNAV 18 & Compacted-Snow Rollout",
          "FAA AIM 7-3-1 Cold-Temp Altitude Compensation · Heavy Snow · RCC 3 Anti-Skid Rollout",
          "Sub-zero (-14 C) snowstorm RNAV 18 approach into Lake Tahoe with AIM 7-3-1 cold-temperature altitude compensation and TALPA anti-skid compacted-snow braking.",
          "All-Weather", 2.0f, "tahoe_blizzard_compacted_snow_rnav", 1850.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, false, 0.0, 6.0, 2.0, -14.0, std::nullopt, 1303});

    push({0, "arctic_cold_soak_gate_to_gate_ktrk",
          "Phase 13: -20 C Arctic Cold-Soak Gate-to-Gate (KTRK)",
          "Cold Battery Sag · 6-Stroke Prime · 1000 RPM Cold-Oil Warmup Hold · RCC 3 Snow Circuit",
          "Cold-and-dark -20 C ramp-to-ramp flight at Truckee-Tahoe: cold-soaked battery sag, 6-stroke priming, Vernatherm cold-oil warmup hold before run-up, and snow rollout.",
          "All-Weather", 1.2f, "arctic_cold_soak_gate_to_gate_ktrk", 2200.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, true, 0.0, 4.0, 1.0, -20.0, std::nullopt, 1304});

    push({0, "valley_extreme_heatwave_high_da_climb",
          "Phase 13: +44 C Heatwave High-DA Cooling Climb (KMOD -> KPVF)",
          "+44 C (111 F) · DA > 8,800 ft · PBL Thermal Plumes · CHT/Oil Cooling Climb & Peak-EGT Lean",
          "Heavy-gross +44 C Central Valley heatwave climb through convective PBL thermals; ThermalManagementSupervisor holds CHT < 500 F and Oil < 245 F into Placerville.",
          "All-Weather", 1.2f, "valley_extreme_heatwave_high_da_climb", 2500.0, chart::MissionOutcome::FLIGHT_COMPLETE, false, true, 0.0, 5.0, 2.0, 44.0, std::nullopt, 1305});

    push({0, "heavy_rain_hydroplaning_short_field_kpao",
          "Phase 13: Heavy Rain & Standing-Water Hydroplaning Short-Field (KPAO)",
          "29 mm/hr Downpour · RCC 2 Standing Water · Horne Vp=50.1 kt Hydroplaning · Anti-Skid",
          "Short-field gate-to-gate on 2,443 ft KPAO RWY 31 in heavy downpour and RCC 2 standing water with Horne dynamic hydroplaning and anti-skid braking.",
          "All-Weather", 1.5f, "heavy_rain_hydroplaning_short_field_kpao", 1800.0, chart::MissionOutcome::FLIGHT_COMPLETE, true, false, 0.0, 6.0, 2.0, 16.0, std::nullopt, 1306});

    return v;
}

const std::vector<std::string>& build_chaos_names() {
    static const std::vector<std::string> names = {
        "carb_ice",
        "block_pitot",
        "fail_vacuum",
        "fail_alternator",
        "kill_engine",
        "coastal_fog",
        "runway_incursion",
        "block_static",
        "fail_oil_pump",
        "jam_flaps",
        "microburst",
        "crosswind_gale",
        "fail_gps",
        "degrade_waas",
        "deny_bravo",
        "airframe_ice",
        "fuel_leak_left",
        "wet_runway",
        "enroute_traffic_conflict",
        "atc_radar_vector",
        "ground_taxi_conflict",
        "fault_fcc_lane_a",
        "fault_fcc_lane_b",
        "fault_fcc_lane_c",
        "thunderstorm_cell",
        "freezing_rain",
        "blizzard_snow_runway",
        "extreme_heatwave",
        "arctic_deep_freeze",
    };
    return names;
}

}  // namespace

const std::vector<ScenarioSpec>& all_live_scenarios() {
    static const std::vector<ScenarioSpec> catalog = build_live_scenarios();
    return catalog;
}

const ScenarioSpec* find_live_scenario(const std::string& scenario_id) {
    for (const auto& s : all_live_scenarios()) {
        if (s.id == scenario_id) {
            return &s;
        }
    }
    return nullptr;
}

const ScenarioSpec* find_live_scenario_by_index(std::uint16_t idx) {
    const auto& all = all_live_scenarios();
    if (idx < all.size()) {
        return &all[idx];
    }
    return nullptr;
}

const std::vector<CuratedReplaySpec>& all_curated_replays() {
    static const std::vector<CuratedReplaySpec> catalog = build_curated_replays();
    return catalog;
}

const CuratedReplaySpec* find_curated_replay(const std::string& replay_id) {
    for (const auto& r : all_curated_replays()) {
        if (r.id == replay_id) {
            return &r;
        }
    }
    return nullptr;
}

const std::vector<std::string>& all_chaos_trigger_names() {
    return build_chaos_names();
}

std::optional<ChaosFaultId> chaos_id_from_name(const std::string& name) {
    const std::string key = to_lower(name);
    const auto& names = build_chaos_names();
    for (std::size_t i = 0; i < names.size(); ++i) {
        if (names[i] == key) {
            return static_cast<ChaosFaultId>(i);
        }
    }
    return std::nullopt;
}

const char* chaos_name_from_id(std::uint8_t chaos_id) noexcept {
    const auto& names = build_chaos_names();
    if (chaos_id < names.size()) {
        return names[chaos_id].c_str();
    }
    if (chaos_id == LSCB_CHAOS_CLEAR_FAULTS) {
        return "clear_faults";
    }
    return "";
}

void apply_scenario_weather_profile(
    WorldModel& world,
    const ScenarioSpec& spec,
    const WindModel& wind,
    const chart::Airport& dep_ap,
    const chart::Airport& dst_ap) {
    auto& weather_cells = world.weather_cells;
    switch (spec.weather_profile) {
        case WeatherProfileId::KMRY_IMC: {
            WeatherCell c;
            c.name = "MontereyMarineLayer";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 20.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c;
            c.dewpoint_sl_c = spec.oat_c - 0.5;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 350.0;
            c.cloud_top_msl_ft = 4500.0;
            c.visibility_sm = 1.2;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KHAF_COASTAL_FOG: {
            WeatherCell c;
            c.name = "CoastalMarineFogKHAF";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 8.0;
            c.oat_sl_c = 12.0;
            c.dewpoint_sl_c = 11.8;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 200.0;
            c.cloud_top_msl_ft = 2500.0;
            c.visibility_sm = 0.5;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KPAO_FINAL_MICROBURST: {
            const auto mb_ref = dst_ap.get_runway_by_end(spec.destination_runway);
            const auto en_mb = mb_ref.runway.enu_from_local(
                spec.destination_runway,
                chart::RunwayLocalCoord{-950.0, 0.0},
                chart::LatLonRef{chart::LatLon{dst_ap.ref_lat_deg, dst_ap.ref_lon_deg}});
            const auto ll_mb = dst_ap.enu_to_latlon(en_mb);
            WeatherCell c;
            c.name = "FinalMicroburstKPAO";
            c.center_lat_deg = ll_mb.lat_deg;
            c.center_lon_deg = ll_mb.lon_deg;
            c.radius_nm = 0.75;
            c.wind = WindModel(chart::wrap_360(mb_ref.thr.heading_true_deg + 180.0), 15.0, 6.0, 0.0, 0.0, spec.seed);
            c.oat_sl_c = spec.oat_c;
            c.dewpoint_sl_c = spec.oat_c - 1.5;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 1200.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 5000.0;
            c.visibility_sm = 3.0;
            c.turbulence_intensity = 0.70;
            c.precip_type = chart::PrecipType::HEAVY_RAIN;
            c.precip_rate_norm = 0.75;
            c.downdraft_fpm = 1050.0;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KTVL_MOUNTAIN_IMC: {
            WeatherCell c;
            c.name = "TahoeMountainImc";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 18.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c + 12.0;
            c.dewpoint_sl_c = spec.oat_c + 11.2;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 460.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 4200.0;
            c.visibility_sm = 1.6;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KCCR_VOR_IMC: {
            WeatherCell c;
            c.name = "ConcordStratusImc";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 18.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c;
            c.dewpoint_sl_c = spec.oat_c - 0.6;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 680.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 3800.0;
            c.visibility_sm = 1.8;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KHAF_BELOW_MINIMUMS_FOG: {
            WeatherCell c;
            c.name = "HalfMoonBayDenseFog";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 14.0;
            c.wind = wind;
            c.oat_sl_c = 12.0;
            c.dewpoint_sl_c = 11.9;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 100.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 2800.0;
            c.visibility_sm = 0.25;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::SIERRA_FREEZING_IMC_ICING: {
            WeatherCell c;
            c.name = "SierraFreezingStratusIcing";
            c.center_lat_deg = dep_ap.ref_lat_deg;
            c.center_lon_deg = dep_ap.ref_lon_deg;
            c.radius_nm = 24.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c;
            c.dewpoint_sl_c = spec.oat_c - 0.4;
            c.cloud_base_msl_ft = 5200.0;
            c.cloud_top_msl_ft = 9600.0;
            c.visibility_sm = 1.4;
            c.precip_type = chart::PrecipType::DRIZZLE;
            c.precip_rate_norm = 0.35;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::SQUALL_LINE_VALLEY_NEXRAD: {
            WeatherCell c;
            c.name = "ValleySquallLine54dBZ";
            c.center_lat_deg = 38.1200;
            c.center_lon_deg = -121.6350;
            c.radius_nm = 6.0;
            c.drift_heading_true_deg = 105.0;
            c.drift_speed_kt = 14.0;
            c.wind = WindModel(240.0, 20.0, 8.0, 0.0, 0.0, spec.seed);
            c.oat_sl_c = 19.0;
            c.dewpoint_sl_c = 17.8;
            c.cloud_base_msl_ft = 2800.0;
            c.cloud_top_msl_ft = 28000.0;
            c.visibility_sm = 0.8;
            c.turbulence_intensity = 0.82;
            c.precip_type = chart::PrecipType::THUNDERSTORM_HAIL;
            c.precip_rate_norm = 0.92;
            c.nexrad_dbz = 54.0;
            c.is_convective = true;
            c.updraft_core_fpm = 900.0;
            c.downdraft_fpm = 1100.0;
            c.outflow_gust_kt = 16.0;
            c.lightning_intensity = 0.85;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::SIERRA_FREEZING_RAIN_INVERSION: {
            world.vertical_profile.layers = {
                AtmosphericLayer{0.0, 0.0, std::nullopt, std::nullopt},
                AtmosphericLayer{3500.0, 0.0, std::nullopt, std::nullopt},
                AtmosphericLayer{7400.0, -5.2, std::nullopt, std::nullopt},
                AtmosphericLayer{9200.0, 6.8, std::nullopt, std::nullopt},
                AtmosphericLayer{12000.0, 0.0, std::nullopt, std::nullopt},
            };
            WeatherCell c;
            c.name = "FoothillsFreezingRainInversion";
            c.center_lat_deg = dep_ap.ref_lat_deg;
            c.center_lon_deg = dep_ap.ref_lon_deg;
            c.radius_nm = 19.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c + 5.1;
            c.dewpoint_sl_c = spec.oat_c + 4.7;
            c.cloud_base_msl_ft = 5200.0;
            c.cloud_top_msl_ft = 10800.0;
            c.visibility_sm = 1.4;
            c.precip_type = chart::PrecipType::FREEZING_RAIN;
            c.precip_rate_norm = 0.68;
            weather_cells.push_back(std::move(c));
            break;
        }
        case WeatherProfileId::KTVL_BLIZZARD_SNOW_IMC: {
            WeatherCell c;
            c.name = "TahoeBlizzardSnowImc";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 18.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c + 0.0019812 * dst_ap.elevation_ft;
            c.dewpoint_sl_c = c.oat_sl_c - 0.8;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 480.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 4800.0;
            c.visibility_sm = 1.5;
            c.turbulence_intensity = 0.22;
            c.precip_type = chart::PrecipType::SNOW;
            c.precip_rate_norm = 0.42;
            weather_cells.push_back(std::move(c));
            world.airport_surface_overrides[dst_ap.icao] = chart::SurfaceContamination::COMPACTED_SNOW;
            break;
        }
        case WeatherProfileId::KTRK_ARCTIC_COLD_SOAK: {
            world.airport_surface_overrides[dep_ap.icao] = chart::SurfaceContamination::COMPACTED_SNOW;
            world.contaminant_depth_mm = 8.0;
            break;
        }
        case WeatherProfileId::VALLEY_EXTREME_HEATWAVE_PBL: {
            world.dewpoint_c = 11.0;
            world.turbulence_intensity = std::max(world.turbulence_intensity, 0.24);
            break;
        }
        case WeatherProfileId::KPAO_HEAVY_RAIN_DOWNPOUR: {
            WeatherCell c;
            c.name = "PaloAltoHeavyDownpour";
            c.center_lat_deg = dst_ap.ref_lat_deg;
            c.center_lon_deg = dst_ap.ref_lon_deg;
            c.radius_nm = 12.0;
            c.wind = wind;
            c.oat_sl_c = spec.oat_c;
            c.dewpoint_sl_c = spec.oat_c - 0.6;
            c.cloud_base_msl_ft = dst_ap.elevation_ft + 2200.0;
            c.cloud_top_msl_ft = dst_ap.elevation_ft + 8500.0;
            c.visibility_sm = 3.6;
            c.turbulence_intensity = 0.20;
            c.precip_type = chart::PrecipType::HEAVY_RAIN;
            c.precip_rate_norm = 0.72;
            c.nexrad_dbz = 43.0;
            weather_cells.push_back(std::move(c));
            world.airport_surface_overrides[dst_ap.icao] = chart::SurfaceContamination::STANDING_WATER;
            world.contaminant_depth_mm = 5.5;
            break;
        }
        case WeatherProfileId::SAN_JOSE_IMC:
        case WeatherProfileId::NONE: {
            if (spec.force_ils_approach || spec.weather_profile == WeatherProfileId::SAN_JOSE_IMC) {
                WeatherCell c;
                c.name = "SanJoseMarineLayer";
                c.center_lat_deg = dst_ap.ref_lat_deg;
                c.center_lon_deg = dst_ap.ref_lon_deg;
                c.radius_nm = 22.0;
                c.wind = wind;
                c.oat_sl_c = spec.oat_c;
                c.dewpoint_sl_c = spec.oat_c - 0.5;
                c.cloud_base_msl_ft = dst_ap.elevation_ft + 450.0;
                c.cloud_top_msl_ft = dst_ap.elevation_ft + 3400.0;
                c.visibility_sm = 1.5;
                weather_cells.push_back(std::move(c));
            }
            break;
        }
    }
}

SimSession::SimSession(
    const std::string& initial_scenario,
    PilotSessionAdapter adapter,
    const std::filesystem::path& data_dir,
    const std::filesystem::path& aircraft_root_dir)
    : data_dir_(data_dir),
      aircraft_root_dir_(aircraft_root_dir),
      adapter_(std::move(adapter)),
      base_wind_(WindModel::calm()) {
    cockpit_actuator_bus_cold_and_dark(&manual_actuators_);
    if (!load_scenario(initial_scenario)) {
        load_scenario(all_live_scenarios().front().id);
    }
}

void SimSession::set_pilot_adapter(PilotSessionAdapter adapter) {
    std::lock_guard<std::mutex> lock(mutex_);
    adapter_ = std::move(adapter);
}

bool SimSession::load_scenario_by_index(std::uint16_t scenario_index) {
    const auto* spec = find_live_scenario_by_index(scenario_index);
    if (!spec) {
        return false;
    }
    return load_scenario(spec->id);
}

bool SimSession::load_scenario(const std::string& scenario_id) {
    const auto* spec = find_live_scenario(scenario_id);
    if (!spec) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    scenario_id_ = spec->id;
    scenario_index_ = spec->index;
    control_mode_ = chart::ControlMode::AUTONOMOUS;
    paused_ = false;
    server_events_.clear();
    chaos_fog_active_ = false;
    chaos_microburst_active_ = false;
    chaos_crosswind_gale_active_ = false;
    chaos_thunderstorm_active_ = false;
    chaos_freezing_rain_active_ = false;
    chaos_blizzard_active_ = false;
    chaos_heatwave_active_ = false;
    chaos_arctic_freeze_active_ = false;
    timed_trigger_fired_ = false;
    last_pilot_ = PilotSessionTelemetry{};
    cached_lswb_.clear();
    ++world_seq_;
    ++bt_seq_;
    ++taxi_seq_;

    WorldModel ref_world = WorldModel::norcal(
        spec->departure_icao,
        WindModel::calm(),
        {},
        15.0,
        8.0,
        29.92,
        0.0,
        chart::SurfaceContamination::DRY,
        spec->seed,
        data_dir_);
    const auto* dep_ap = ref_world.chart_world().get_airport(spec->departure_icao);
    const auto* dst_ap = ref_world.chart_world().get_airport(spec->destination_icao);
    if (!dep_ap || !dst_ap) {
        return false;
    }
    const auto dep_rwy_ref = dep_ap->get_runway_by_end(spec->departure_runway);
    const auto dst_rwy_ref = dst_ap->get_runway_by_end(spec->destination_runway);

    WindModel wind = WindModel::calm();
    if (spec->wind_from_true_deg.has_value() && spec->wind_speed_kt > 0.1) {
        wind = WindModel(*spec->wind_from_true_deg, spec->wind_speed_kt, spec->gust_kt, 0.0, 0.0, spec->seed);
    } else if (spec->crosswind_kt > 0.1) {
        wind = WindModel::crosswind_for_runway(CrosswindSpec{
            dep_rwy_ref.thr.heading_true_deg,
            spec->crosswind_kt,
            spec->gust_kt,
            chart::LateralDirection::RIGHT,
            2.0,
            6.0,
            1.2,
            spec->seed});
    }
    base_wind_ = wind;

    world_ = std::make_unique<WorldModel>(WorldModel::norcal(
        spec->departure_icao,
        wind,
        {},
        spec->oat_c,
        std::min(spec->oat_c - 3.0, 9.0),
        29.92,
        spec->turbulence_intensity,
        spec->surface_contamination,
        spec->seed,
        data_dir_));
    apply_scenario_weather_profile(*world_, *spec, wind, *dep_ap, *dst_ap);

    base_oat_c_ = world_->oat_c;
    base_dewpoint_c_ = world_->dewpoint_c;
    base_turbulence_ = world_->turbulence_intensity;
    base_surface_contam_ = world_->surface_contamination;
    base_vertical_profile_ = world_->vertical_profile;
    base_surface_overrides_ = world_->airport_surface_overrides;

    const auto* w_dep_ap = world_->chart_world().get_airport(spec->departure_icao);
    const auto* w_dst_ap = world_->chart_world().get_airport(spec->destination_icao);

    TrafficManager traffic;
    if (spec->spawn_pattern_traffic) {
        const TrafficPatternStage pat_stage =
            (spec->start_airborne && w_dep_ap->icao == w_dst_ap->icao)
                ? TrafficPatternStage::CROSSWIND
                : TrafficPatternStage::DOWNWIND;
        const double pat_along =
            (pat_stage == TrafficPatternStage::CROSSWIND) ? 0.0 : 400.0;
        traffic.add(TrafficAircraft::on_pattern(
            "A17201", "N482SP", w_dst_ap, spec->destination_runway, pat_stage, pat_along, std::nullopt, true));
        if (w_dep_ap->icao != w_dst_ap->icao) {
            traffic.add(TrafficAircraft::on_pattern(
                "A17202",
                "N731CA",
                w_dep_ap,
                spec->departure_runway,
                TrafficPatternStage::CROSSWIND,
                std::nullopt,
                std::nullopt,
                true));
        }
    }

    switch (spec->traffic_profile) {
        case TrafficProfileId::NONE:
            break;
        case TrafficProfileId::FAR91113_GAUNTLET_KLVK_KMOD:
            traffic.add(TrafficAircraft::enroute(
                "A11001", "N913HO",
                {{37.6700, -121.3503, 3500.0}, {37.6870, -121.4870, 3500.0}, {37.6955, -121.5554, 3500.0}},
                100.0, false));
            traffic.add(TrafficAircraft::enroute(
                "A11002", "N913CR",
                {{37.5080, -121.2900, 3500.0}, {37.8200, -121.2900, 3500.0}},
                95.0, false));
            break;
        case TrafficProfileId::KSJC_GROUND_QUEUE_AND_ALPHA_BUSY: {
            const auto alpha_route = w_dep_ap->route_a_star(chart::RouteAStarOptions{
                "A_END", "A_RAMP_S", chart::RunwayAccess::EXCLUDE});
            traffic.add(TrafficAircraft::on_ground_taxi(
                "A11010", "N412AL", w_dep_ap, alpha_route, 5.0, 1u, 160.0));
            const auto lead_route = w_dep_ap->route_a_star(chart::RouteAStarOptions{
                "D_2", "HOLD_" + spec->departure_runway, chart::RunwayAccess::EXCLUDE});
            const std::size_t hold_idx = lead_route.size() >= 2 ? lead_route.size() - 2 : 0;
            traffic.add(TrafficAircraft::on_ground_taxi(
                "A11011", "N618LD", w_dep_ap, lead_route, 3.4, hold_idx, 45.0, spec->departure_runway));
            break;
        }
        case TrafficProfileId::COASTAL_OVERTAKE_KSQL_KHAF:
            traffic.add(TrafficAircraft::enroute(
                "A11020", "N680SL",
                {{37.5128, -122.3050, 3000.0}, {37.5140, -122.5800, 3000.0}},
                68.0, false));
            break;
    }

    atc_ = std::make_unique<AtcEngine>(
        world_.get(),
        std::move(traffic),
        "N172LS",
        spec->deny_bravo_transition,
        spec->hold_at_iaf_circuits,
        spec->assigned_departure_taxiways,
        spec->assigned_arrival_taxiways,
        "",
        spec->radar_vectors_arrival,
        spec->destination_icao,
        spec->destination_runway);

    const FaultConfig init_faults = spec->initial_faults.value_or(FaultConfig{});
    const chart::WeightAndBalanceConfig wb_cfg =
        spec->weight_balance.value_or(chart::WeightAndBalanceConfig{});
    const FuelTankPair default_fuel = spec->start_airborne ? FuelTankPair{18.0, 18.0} : FuelTankPair{20.0, 20.0};
    const FuelTankPair init_fuel = spec->initial_fuel.value_or(default_fuel);

    SimulationConfig sim_cfg;
    sim_cfg.faults = &init_faults;
    sim_cfg.seed = spec->seed;
    sim_cfg.noise_scale = 1.0;
    sim_cfg.warm_start = false;
    sim_cfg.fuel = init_fuel;
    sim_cfg.world = world_.get();
    sim_cfg.parking_node_id = "PARK_1";
    sim_cfg.atc = atc_.get();
    sim_cfg.weight_balance = &wb_cfg;
    sim_cfg.aircraft_root_dir = aircraft_root_dir_;
    sim_ = std::make_unique<C172PSimulation>(sim_cfg);

    if (spec->start_airborne) {
        double init_lat;
        double init_lon;
        double init_alt;
        double init_hdg;
        double init_ias = 88.0;
        double init_pitch = 1.0;
        double init_roll = 0.0;
        double init_flaps = 0.0;
        double init_throttle = 0.68;

        if (spec->airborne_preset.has_value()) {
            const auto& preset = *spec->airborne_preset;
            if (!preset.airport_icao.empty() && !preset.runway_id.empty()) {
                const auto* p_ap = world_->chart_world().get_airport(preset.airport_icao);
                const auto p_ref = p_ap->get_runway_by_end(preset.runway_id);
                const auto en0 = p_ref.runway.enu_from_local(
                    preset.runway_id,
                    chart::RunwayLocalCoord{preset.along_m.value_or(-5000.0), preset.cross_m.value_or(0.0)},
                    chart::LatLonRef{chart::LatLon{p_ap->ref_lat_deg, p_ap->ref_lon_deg}});
                const auto ll0 = p_ap->enu_to_latlon(en0);
                init_lat = ll0.lat_deg;
                init_lon = ll0.lon_deg;
                init_hdg = preset.heading_true_deg.value_or(p_ref.thr.heading_true_deg);
            } else {
                init_lat = preset.lat_deg.value_or(w_dep_ap->ref_lat_deg);
                init_lon = preset.lon_deg.value_or(w_dep_ap->ref_lon_deg);
                init_hdg = preset.heading_true_deg.value_or(250.0);
            }
            init_alt = preset.alt_msl_ft.value_or(spec->cruise_alt_msl_ft.value_or(3500.0));
            init_ias = preset.ias_kt;
            init_pitch = preset.pitch_deg;
            init_roll = preset.roll_deg;
            init_flaps = preset.flaps_deg;
            init_throttle = preset.throttle;
        } else if (spec->force_ils_approach) {
            const auto en0 = dst_rwy_ref.runway.enu_from_local(
                spec->destination_runway,
                chart::RunwayLocalCoord{-15500.0, 450.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            init_lat = ll0.lat_deg;
            init_lon = ll0.lon_deg;
            init_alt = spec->cruise_alt_msl_ft.value_or(dst_rwy_ref.thr.elevation_ft + 2400.0);
            init_hdg = dst_rwy_ref.thr.heading_true_deg;
            init_ias = 88.0;
        } else if (w_dep_ap->icao == w_dst_ap->icao) {
            const auto en0 = dst_rwy_ref.runway.enu_from_local(
                spec->destination_runway,
                chart::RunwayLocalCoord{250.0, -1150.0},
                chart::LatLonRef{chart::LatLon{w_dst_ap->ref_lat_deg, w_dst_ap->ref_lon_deg}});
            const auto ll0 = w_dst_ap->enu_to_latlon(en0);
            init_lat = ll0.lat_deg;
            init_lon = ll0.lon_deg;
            init_alt = spec->cruise_alt_msl_ft.value_or(w_dst_ap->elevation_ft + 1000.0);
            init_hdg = chart::wrap_360(dst_rwy_ref.thr.heading_true_deg + 180.0);
            init_ias = 86.0;
        } else {
            init_lat = w_dep_ap->ref_lat_deg - 0.004;
            init_lon = w_dep_ap->ref_lon_deg - 0.032;
            init_alt = spec->cruise_alt_msl_ft.value_or(3500.0);
            init_hdg = 250.0;
            init_ias = 92.0;
        }

        AirborneInitSpec ab;
        ab.pos = chart::GeoPosition{init_lat, init_lon, init_alt};
        ab.ias_kt = init_ias;
        ab.heading_true_deg = init_hdg;
        ab.pitch_deg = init_pitch;
        ab.roll_deg = init_roll;
        ab.flaps_deg = init_flaps;
        ab.throttle = init_throttle;
        ab.seed = spec->seed;
        ab.fuel = init_fuel;
        ab.weight_balance = &wb_cfg;
        sim_->reset_airborne(ab);
    }

    manual_actuators_ = sim_->actuators();
    last_pilot_ = PilotSessionTelemetry{};
    const double default_cruise_alt =
        (w_dep_ap->icao == w_dst_ap->icao) ? (w_dep_ap->elevation_ft + 1000.0) : 3500.0;
    last_pilot_.cruise_alt_msl_ft = spec->cruise_alt_msl_ft.value_or(default_cruise_alt);
    if (adapter_.reset_fcc_latches) {
        adapter_.reset_fcc_latches();
    }
    if (adapter_.on_load_scenario) {
        adapter_.on_load_scenario(*spec, *world_, sim_->sensors());
    }
    if (spec->start_airborne && adapter_.step_manual) {
        auto out = adapter_.step_manual(
            sim_->sensors(), manual_actuators_, sim_->faults().fcc_faults, esp_policy_, sim_->pilot_dt());
        last_pilot_ = std::move(out.telemetry);
        if (last_pilot_.cruise_alt_msl_ft <= 0.0) {
            last_pilot_.cruise_alt_msl_ft = spec->cruise_alt_msl_ft.value_or(default_cruise_alt);
        }
    }

    const double ignore_stall_s =
        spec->airborne_preset.has_value() ? spec->airborne_preset->ignore_initial_stall_s : 0.0;
    const std::optional<double> ex_cruise_alt =
        spec->cruise_alt_msl_ft.has_value() ? spec->cruise_alt_msl_ft
                                            : std::optional<double>(last_pilot_.cruise_alt_msl_ft);

    examiner_ = std::make_unique<CheckrideExaminer>(
        *w_dep_ap,
        spec->departure_runway,
        "PARK_1",
        ex_cruise_alt,
        last_pilot_.cruise_ias_kt > 0.0 ? last_pilot_.cruise_ias_kt : 92.0,
        std::nullopt,
        !spec->start_airborne,
        w_dst_ap,
        spec->destination_runway,
        "PARK_1",
        true,
        spec->emergency_mode,
        &world_->airports(),
        world_->terrain_ptr(),
        &world_->obstacles(),
        ignore_stall_s,
        &world_->airspace(),
        atc_.get(),
        spec->enforce_airspace,
        spec->allow_fuel_imbalance);

    examiner_->update(sim_->truth(), sim_->actuators(), 0.0, last_pilot_.phase);
    server_events_.push_back("SCENARIO_LOADED_" + to_upper(spec->id));
    return true;
}

double SimSession::set_time_warp(double factor) {
    std::lock_guard<std::mutex> lock(mutex_);
    time_warp_ = std::clamp(factor, 0.25, 20.0);
    return time_warp_;
}

bool SimSession::set_paused(bool paused) {
    std::lock_guard<std::mutex> lock(mutex_);
    paused_ = paused;
    return paused_;
}

chart::EspPolicy SimSession::set_esp_policy(chart::EspPolicy policy) {
    std::lock_guard<std::mutex> lock(mutex_);
    esp_policy_ = policy;
    return esp_policy_;
}

bool SimSession::set_control_mode(chart::ControlMode mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    const chart::ControlMode prev = control_mode_;
    if (mode == chart::ControlMode::MANUAL) {
        if (prev != chart::ControlMode::MANUAL) {
            manual_actuators_ = sim_->actuators();
            control_mode_ = chart::ControlMode::MANUAL;
            server_events_.push_back("MANUAL_TAKEOVER_ENGAGED");
        }
        return true;
    }
    bool ua_armed = false;
    if (prev == chart::ControlMode::MANUAL && adapter_.engage_from_manual) {
        ua_armed = adapter_.engage_from_manual(sim_->sensors(), manual_actuators_);
    }
    control_mode_ = chart::ControlMode::AUTONOMOUS;
    if (prev == chart::ControlMode::MANUAL) {
        server_events_.push_back(ua_armed ? "ENGAGE_LEFTSEAT_UA_RECOVERY" : "ENGAGE_LEFTSEAT_RESUMED");
    }
    return true;
}

bool SimSession::inject_chaos_id(std::uint8_t chaos_id) {
    if (chaos_id == LSCB_CHAOS_CLEAR_FAULTS) {
        clear_faults();
        return true;
    }
    if (chaos_id >= all_chaos_trigger_names().size()) {
        return false;
    }
    return inject_chaos(static_cast<ChaosFaultId>(chaos_id));
}

void SimSession::inject_fcc_fault(std::uint8_t lane, std::uint8_t mode, float param) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (lane < MAX_ADAHRS_CHANNELS) {
        sim_->faults_mut().fcc_faults.lane_fault_mode[lane] = mode;
        sim_->faults_mut().fcc_faults.lane_fault_param[lane] = param;
        server_events_.push_back(
            "CHAOS_INJECTED_FCC_LANE_" + std::string(1, static_cast<char>('A' + lane)) +
            "_MODE_" + std::to_string(mode));
    }
}

bool SimSession::inject_chaos(ChaosFaultId fault_id) {
    std::lock_guard<std::mutex> lock(mutex_);
    return inject_chaos_locked(fault_id);
}

bool SimSession::inject_chaos_locked(ChaosFaultId fault_id) {
    auto& f = sim_->faults_mut();

    auto resolve_dst_ap = [&]() -> const chart::Airport* {
        std::string icao = !last_pilot_.diversion_airport_icao.empty()
                               ? last_pilot_.diversion_airport_icao
                               : last_pilot_.destination_icao;
        if (icao.empty()) {
            const auto* spec = find_live_scenario(scenario_id_);
            icao = spec ? spec->destination_icao : world_->primary_airport().icao;
        }
        const auto* ap = world_->chart_world().get_airport(icao);
        return ap ? ap : &world_->primary_airport();
    };
    auto resolve_dst_rwy = [&](const chart::Airport* ap) -> std::string {
        std::string rwy = !last_pilot_.diversion_runway_id.empty()
                              ? last_pilot_.diversion_runway_id
                              : last_pilot_.destination_runway_id;
        if (rwy.empty()) {
            const auto* spec = find_live_scenario(scenario_id_);
            rwy = spec ? spec->destination_runway : std::string("");
        }
        try {
            (void)ap->get_runway_by_end(rwy);
            return rwy;
        } catch (const std::exception&) {
            return ap->runways.empty() ? std::string("31") : ap->runways.begin()->second.end_a.id;
        }
    };

    switch (fault_id) {
        case ChaosFaultId::CARB_ICE:
            f.force_carb_icing_rate = 0.04;
            sim_->engine_mut().set_carb_ice_fraction(std::max(sim_->engine().carb_ice_fraction(), 0.48));
            server_events_.push_back("CHAOS_INJECTED_CARB_ICE");
            return true;
        case ChaosFaultId::BLOCK_PITOT:
            f.pitot_blocked = true;
            server_events_.push_back("CHAOS_INJECTED_PITOT_BLOCKED");
            return true;
        case ChaosFaultId::FAIL_VACUUM:
            f.vacuum_pump_failed = true;
            server_events_.push_back("CHAOS_INJECTED_VACUUM_FAILURE");
            return true;
        case ChaosFaultId::FAIL_ALTERNATOR:
            f.alternator_failed = true;
            server_events_.push_back("CHAOS_INJECTED_ALTERNATOR_FAILURE");
            return true;
        case ChaosFaultId::KILL_ENGINE:
            f.engine_seized = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_ENGINE_FAILURE");
            return true;
        case ChaosFaultId::COASTAL_FOG: {
            const auto* dst_ap = resolve_dst_ap();
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosCoastalFog"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosCoastalFog";
            c.center_lat_deg = dst_ap->ref_lat_deg;
            c.center_lon_deg = dst_ap->ref_lon_deg;
            c.radius_nm = 20.0;
            c.wind = WindModel(290.0, 8.0, 2.0, 0.0, 0.0, 77);
            c.oat_sl_c = 12.0;
            c.dewpoint_sl_c = 11.8;
            c.cloud_base_msl_ft = dst_ap->elevation_ft + 200.0;
            c.cloud_top_msl_ft = dst_ap->elevation_ft + 2600.0;
            c.visibility_sm = 0.5;
            cells.push_back(std::move(c));
            sim_->invalidate_metar_cache();
            chaos_fog_active_ = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_200FT_COASTAL_FOG_" + dst_ap->icao);
            return true;
        }
        case ChaosFaultId::RUNWAY_INCURSION: {
            const auto* dst_ap = resolve_dst_ap();
            const std::string dst_rwy = resolve_dst_rwy(dst_ap);
            auto& acs = atc_->traffic.aircraft;
            acs.erase(
                std::remove_if(acs.begin(), acs.end(), [](const TrafficAircraft& ac) {
                    return ac.stage == TrafficPatternStage::RUNWAY_INCURSION || ac.icao_hex == "A99999";
                }),
                acs.end());
            atc_->traffic.add(TrafficAircraft::runway_intruder(
                "A99999", "N911RW", dst_ap, dst_rwy, 140.0, 35.0));
            server_events_.push_back("CHAOS_INJECTED_RUNWAY_INCURSION_" + dst_ap->icao + "_RWY" + dst_rwy);
            return true;
        }
        case ChaosFaultId::BLOCK_STATIC:
            f.static_port_blocked = true;
            server_events_.push_back("CHAOS_INJECTED_STATIC_PORT_BLOCKED");
            return true;
        case ChaosFaultId::FAIL_OIL_PUMP:
            f.oil_pump_failed = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_OIL_PUMP_FAILED");
            return true;
        case ChaosFaultId::JAM_FLAPS:
            f.flaps_inoperable = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_FLAPS_INOPERABLE");
            return true;
        case ChaosFaultId::MICROBURST: {
            const auto* dst_ap = resolve_dst_ap();
            const std::string dst_rwy = resolve_dst_rwy(dst_ap);
            const auto ref = dst_ap->get_runway_by_end(dst_rwy);
            const double d_to_dst = chart::distance_m(
                sim_->truth().latlon(), chart::LatLon{ref.thr.lat_deg, ref.thr.lon_deg});
            const double mb_lat = (d_to_dst <= 5500.0) ? ref.thr.lat_deg : sim_->truth().lat_deg;
            const double mb_lon = (d_to_dst <= 5500.0) ? ref.thr.lon_deg : sim_->truth().lon_deg;
            const double mb_radius_nm = (d_to_dst <= 5500.0) ? 3.5 : 3.0;
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosMicroburst"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosMicroburst";
            c.center_lat_deg = mb_lat;
            c.center_lon_deg = mb_lon;
            c.radius_nm = mb_radius_nm;
            c.wind = WindModel(chart::wrap_360(ref.thr.heading_true_deg + 180.0), 14.0, 6.0, 0.0, 0.0, 88);
            c.oat_sl_c = 18.0;
            c.dewpoint_sl_c = 15.0;
            c.cloud_base_msl_ft = dst_ap->elevation_ft + 1200.0;
            c.cloud_top_msl_ft = dst_ap->elevation_ft + 5200.0;
            c.visibility_sm = 3.0;
            c.turbulence_intensity = 0.75;
            c.precip_type = chart::PrecipType::HEAVY_RAIN;
            c.precip_rate_norm = 0.80;
            c.downdraft_fpm = 1050.0;
            cells.push_back(std::move(c));
            sim_->invalidate_metar_cache();
            chaos_microburst_active_ = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_MICROBURST_" + dst_ap->icao);
            return true;
        }
        case ChaosFaultId::CROSSWIND_GALE: {
            const auto* dst_ap = resolve_dst_ap();
            const std::string dst_rwy = resolve_dst_rwy(dst_ap);
            const auto ref = dst_ap->get_runway_by_end(dst_rwy);
            world_->wind = WindModel::crosswind_for_runway(CrosswindSpec{
                ref.thr.heading_true_deg, 22.0, 5.0, chart::LateralDirection::RIGHT, 2.0, 6.0, 1.2, 99});
            sim_->invalidate_metar_cache();
            chaos_crosswind_gale_active_ = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_CROSSWIND_GALE_" + dst_ap->icao + "_RWY" + dst_rwy);
            return true;
        }
        case ChaosFaultId::FAIL_GPS:
            f.gps_failed = true;
            server_events_.push_back("CHAOS_INJECTED_GPS_FAILED");
            return true;
        case ChaosFaultId::DEGRADE_WAAS:
            f.waas_lpv_degraded = true;
            server_events_.push_back("CHAOS_INJECTED_WAAS_LPV_DEGRADED");
            return true;
        case ChaosFaultId::DENY_BRAVO:
            atc_->deny_bravo_transition = true;
            atc_->bravo_cleared_icaos.erase("KSFO");
            if (adapter_.on_bravo_denied) {
                adapter_.on_bravo_denied("KSFO");
            }
            server_events_.push_back("CHAOS_INJECTED_DENY_BRAVO_TRANSITION");
            return true;
        case ChaosFaultId::AIRFRAME_ICE: {
            f.force_airframe_icing_rate = 0.0015;
            sim_->set_airframe_ice_fraction(std::max(sim_->airframe_ice_fraction(), 0.20));
            const double alt_k = sim_->truth().alt_msl_ft / 1000.0;
            const double sl_oat = std::max(6.5, alt_k * 1.98 - 2.5);
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosFreezingCloud"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosFreezingCloud";
            c.center_lat_deg = sim_->truth().lat_deg;
            c.center_lon_deg = sim_->truth().lon_deg;
            c.radius_nm = 18.0;
            c.wind = world_->wind;
            c.oat_sl_c = sl_oat;
            c.dewpoint_sl_c = sl_oat - 0.3;
            c.cloud_base_msl_ft = std::max(1200.0, sim_->truth().alt_msl_ft - 1200.0);
            c.cloud_top_msl_ft = sim_->truth().alt_msl_ft + 3000.0;
            c.visibility_sm = 1.5;
            c.precip_type = chart::PrecipType::DRIZZLE;
            c.precip_rate_norm = 0.35;
            cells.push_back(std::move(c));
            sim_->invalidate_metar_cache();
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_AIRFRAME_ICE");
            return true;
        }
        case ChaosFaultId::FUEL_LEAK_LEFT:
            f.fuel_leak_side = chart::LateralDirection::LEFT;
            f.fuel_leak_rate_gph = 18.0;
            examiner_->allow_fuel_imbalance = true;
            server_events_.push_back("CHAOS_INJECTED_FUEL_LEAK_LEFT");
            return true;
        case ChaosFaultId::WET_RUNWAY:
            f.force_surface_contamination = chart::SurfaceContamination::WET;
            world_->surface_contamination = chart::SurfaceContamination::WET;
            if (adapter_.on_surface_contamination) {
                adapter_.on_surface_contamination(chart::SurfaceContamination::WET);
            }
            server_events_.push_back("CHAOS_INJECTED_WET_RUNWAY");
            return true;
        case ChaosFaultId::ENROUTE_TRAFFIC_CONFLICT: {
            const auto& t = sim_->truth();
            const double hdg = (t.groundspeed_kt >= 15.0) ? t.track_true_deg : t.heading_true_deg;
            const auto u = chart::heading_to_unit_en(hdg);
            const double spawn_m = 2.8 * chart::M_PER_NM;
            const chart::LatLonRef origin{t.latlon()};
            const auto i_ll = chart::enu_to_latlon(
                chart::EnuCoord{spawn_m * u.east_m, spawn_m * u.north_m}, origin);
            const auto e_ll = chart::enu_to_latlon(
                chart::EnuCoord{-2.5 * chart::M_PER_NM * u.east_m, -2.5 * chart::M_PER_NM * u.north_m}, origin);
            const double alt_ft = std::max(1500.0, t.alt_msl_ft);
            auto& acs = atc_->traffic.aircraft;
            acs.erase(
                std::remove_if(acs.begin(), acs.end(),
                               [](const TrafficAircraft& ac) { return ac.icao_hex == "A88888"; }),
                acs.end());
            atc_->traffic.add(TrafficAircraft::enroute(
                "A88888", "N888TR",
                {{i_ll.lat_deg, i_ll.lon_deg, alt_ft}, {e_ll.lat_deg, e_ll.lon_deg, alt_ft}},
                105.0, false));
            server_events_.push_back("CHAOS_INJECTED_ENROUTE_TRAFFIC_CONFLICT");
            return true;
        }
        case ChaosFaultId::ATC_RADAR_VECTOR:
            atc_->issue_custom_vector(
                sim_->truth().sim_time_s,
                sim_->truth(),
                35.0,
                45.0,
                static_cast<double>(sim_->actuators().com_freq_mhz));
            server_events_.push_back("CHAOS_INJECTED_ATC_RADAR_VECTOR");
            return true;
        case ChaosFaultId::GROUND_TAXI_CONFLICT: {
            const auto& near_ap = world_->nearest_airport(sim_->truth().latlon());
            auto& acs = atc_->traffic.aircraft;
            acs.erase(
                std::remove_if(acs.begin(), acs.end(),
                               [](const TrafficAircraft& ac) { return ac.icao_hex == "A77777"; }),
                acs.end());
            std::vector<chart::AirportNode> blk_route;
            try {
                blk_route = near_ap.route_a_star(chart::RouteAStarOptions{
                    "A_1_N", "A_RAMP_N", chart::RunwayAccess::EXCLUDE});
            } catch (const std::exception&) {
                for (const auto& [nid, node] : near_ap.nodes) {
                    blk_route.push_back(node);
                    if (blk_route.size() >= 2) break;
                }
            }
            if (!blk_route.empty()) {
                atc_->traffic.add(TrafficAircraft::on_ground_taxi(
                    "A77777", "N777TX", &near_ap, std::move(blk_route), 4.5, std::nullopt, 0.0, "", true));
            }
            server_events_.push_back("CHAOS_INJECTED_GROUND_TAXI_CONFLICT_" + near_ap.icao);
            return true;
        }
        case ChaosFaultId::FAULT_FCC_LANE_A:
            f.fcc_faults.lane_fault_mode[0] = static_cast<uint8_t>(FCC_FAULT_HARDOVER_POS);
            f.fcc_faults.lane_fault_param[0] = 0.85f;
            server_events_.push_back("CHAOS_INJECTED_FAULT_FCC_LANE_A");
            return true;
        case ChaosFaultId::FAULT_FCC_LANE_B:
            f.fcc_faults.lane_fault_mode[1] = static_cast<uint8_t>(FCC_FAULT_HARDOVER_NEG);
            f.fcc_faults.lane_fault_param[1] = -0.85f;
            server_events_.push_back("CHAOS_INJECTED_FAULT_FCC_LANE_B");
            return true;
        case ChaosFaultId::FAULT_FCC_LANE_C:
            f.fcc_faults.lane_fault_mode[2] = static_cast<uint8_t>(FCC_FAULT_FREEZE);
            f.fcc_faults.lane_fault_param[2] = 0.0f;
            server_events_.push_back("CHAOS_INJECTED_FAULT_FCC_LANE_C");
            return true;
        case ChaosFaultId::THUNDERSTORM_CELL: {
            const auto& t = sim_->truth();
            const double hdg = (t.groundspeed_kt >= 15.0) ? t.track_true_deg : t.heading_true_deg;
            const auto u = chart::heading_to_unit_en(hdg);
            const double spawn_m = 9.0 * chart::M_PER_NM;
            const auto ts_ll = chart::enu_to_latlon(
                chart::EnuCoord{spawn_m * u.east_m, spawn_m * u.north_m}, chart::LatLonRef{t.latlon()});
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosThunderstormCell"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosThunderstormCell";
            c.center_lat_deg = ts_ll.lat_deg;
            c.center_lon_deg = ts_ll.lon_deg;
            c.radius_nm = 4.5;
            c.spawn_sim_time_s = t.sim_time_s;
            c.drift_heading_true_deg = chart::wrap_360(hdg + 90.0);
            c.drift_speed_kt = 16.0;
            c.wind = WindModel(chart::wrap_360(hdg + 180.0), 22.0, 9.0, 0.0, 0.0, 1301);
            c.oat_sl_c = 18.0;
            c.dewpoint_sl_c = 16.8;
            c.cloud_base_msl_ft = 2400.0;
            c.cloud_top_msl_ft = 28000.0;
            c.visibility_sm = 0.75;
            c.turbulence_intensity = 0.84;
            c.precip_type = chart::PrecipType::THUNDERSTORM_HAIL;
            c.precip_rate_norm = 0.92;
            c.nexrad_dbz = 54.0;
            c.is_convective = true;
            c.updraft_core_fpm = 950.0;
            c.downdraft_fpm = 1150.0;
            c.outflow_gust_kt = 18.0;
            c.lightning_intensity = 0.90;
            cells.push_back(std::move(c));
            sim_->invalidate_metar_cache();
            chaos_thunderstorm_active_ = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_THUNDERSTORM_CELL_54DBZ");
            return true;
        }
        case ChaosFaultId::FREEZING_RAIN: {
            const auto& t = sim_->truth();
            const double h_cur = std::max(2500.0, t.alt_msl_ft);
            world_->vertical_profile.layers = {
                AtmosphericLayer{0.0, 0.0, std::nullopt, std::nullopt},
                AtmosphericLayer{std::max(1000.0, h_cur - 1500.0), -6.5, std::nullopt, std::nullopt},
                AtmosphericLayer{h_cur, -7.0, std::nullopt, std::nullopt},
                AtmosphericLayer{h_cur + 1800.0, 8.5, std::nullopt, std::nullopt},
                AtmosphericLayer{h_cur + 4800.0, 0.0, std::nullopt, std::nullopt},
            };
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosFreezingRain"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosFreezingRain";
            c.center_lat_deg = t.lat_deg;
            c.center_lon_deg = t.lon_deg;
            c.radius_nm = 16.0;
            c.wind = world_->wind;
            c.oat_sl_c = std::max(4.0, (h_cur / 1000.0) * 1.98 + 1.5);
            c.dewpoint_sl_c = c.oat_sl_c - 0.3;
            c.cloud_base_msl_ft = std::max(1000.0, h_cur - 1400.0);
            c.cloud_top_msl_ft = h_cur + 3600.0;
            c.visibility_sm = 1.4;
            c.turbulence_intensity = 0.25;
            c.precip_type = chart::PrecipType::FREEZING_RAIN;
            c.precip_rate_norm = 0.72;
            cells.push_back(std::move(c));
            sim_->set_airframe_ice_fraction(std::max(sim_->airframe_ice_fraction(), 0.16));
            sim_->invalidate_metar_cache();
            chaos_freezing_rain_active_ = true;
            examiner_->emergency_mode = true;
            server_events_.push_back("CHAOS_INJECTED_FREEZING_RAIN_INVERSION");
            return true;
        }
        case ChaosFaultId::BLIZZARD_SNOW_RUNWAY: {
            const auto* dst_ap = resolve_dst_ap();
            auto& cells = world_->weather_cells;
            cells.erase(
                std::remove_if(cells.begin(), cells.end(),
                               [](const WeatherCell& c) { return c.name == "ChaosBlizzardSnow"; }),
                cells.end());
            WeatherCell c;
            c.name = "ChaosBlizzardSnow";
            c.center_lat_deg = dst_ap->ref_lat_deg;
            c.center_lon_deg = dst_ap->ref_lon_deg;
            c.radius_nm = 18.0;
            c.wind = world_->wind;
            c.oat_sl_c = -8.0 + 0.0019812 * dst_ap->elevation_ft;
            c.dewpoint_sl_c = c.oat_sl_c - 0.6;
            c.cloud_base_msl_ft = dst_ap->elevation_ft + 520.0;
            c.cloud_top_msl_ft = dst_ap->elevation_ft + 5200.0;
            c.visibility_sm = 1.2;
            c.turbulence_intensity = 0.30;
            c.precip_type = chart::PrecipType::SNOW;
            c.precip_rate_norm = 0.65;
            cells.push_back(std::move(c));
            world_->surface_contamination = chart::SurfaceContamination::COMPACTED_SNOW;
            world_->airport_surface_overrides[dst_ap->icao] = chart::SurfaceContamination::COMPACTED_SNOW;
            f.force_surface_contamination = chart::SurfaceContamination::COMPACTED_SNOW;
            if (adapter_.on_surface_contamination) {
                adapter_.on_surface_contamination(chart::SurfaceContamination::COMPACTED_SNOW);
            }
            sim_->invalidate_metar_cache();
            chaos_blizzard_active_ = true;
            server_events_.push_back("CHAOS_INJECTED_BLIZZARD_SNOW_" + dst_ap->icao);
            return true;
        }
        case ChaosFaultId::EXTREME_HEATWAVE:
            world_->oat_c = 44.0;
            world_->dewpoint_c = 11.0;
            world_->turbulence_intensity = std::max(world_->turbulence_intensity, 0.30);
            sim_->invalidate_metar_cache();
            chaos_heatwave_active_ = true;
            server_events_.push_back("CHAOS_INJECTED_EXTREME_HEATWAVE_44C");
            return true;
        case ChaosFaultId::ARCTIC_DEEP_FREEZE:
            world_->oat_c = -20.0;
            world_->dewpoint_c = -24.0;
            world_->surface_contamination = chart::SurfaceContamination::ICE;
            f.force_surface_contamination = chart::SurfaceContamination::ICE;
            if (adapter_.on_surface_contamination) {
                adapter_.on_surface_contamination(chart::SurfaceContamination::ICE);
            }
            sim_->invalidate_metar_cache();
            chaos_arctic_freeze_active_ = true;
            server_events_.push_back("CHAOS_INJECTED_ARCTIC_DEEP_FREEZE_M20C");
            return true;
    }
    return false;
}

void SimSession::clear_faults() {
    std::lock_guard<std::mutex> lock(mutex_);
    clear_faults_locked();
}

void SimSession::clear_faults_locked() {
    auto& f = sim_->faults_mut();
    f.clear_faults();
    world_->oat_c = base_oat_c_;
    world_->dewpoint_c = base_dewpoint_c_;
    world_->turbulence_intensity = base_turbulence_;
    world_->surface_contamination = base_surface_contam_;
    world_->vertical_profile = base_vertical_profile_;
    world_->airport_surface_overrides = base_surface_overrides_;
    if (adapter_.on_surface_contamination) {
        adapter_.on_surface_contamination(base_surface_contam_);
    }
    sim_->set_airframe_ice_fraction(0.0);
    atc_->deny_bravo_transition = false;
    if (adapter_.on_bravo_cleared) {
        adapter_.on_bravo_cleared();
    }
    sim_->engine_mut().set_carb_ice_fraction(0.0);
    auto& cells = world_->weather_cells;
    cells.erase(
        std::remove_if(cells.begin(), cells.end(), [](const WeatherCell& c) {
            return c.name == "ChaosCoastalFog" || c.name == "ChaosMicroburst" ||
                   c.name == "ChaosFreezingCloud" || c.name == "ChaosThunderstormCell" ||
                   c.name == "ChaosFreezingRain" || c.name == "ChaosBlizzardSnow";
        }),
        cells.end());
    world_->wind = base_wind_;
    sim_->invalidate_metar_cache();
    chaos_fog_active_ = false;
    chaos_microburst_active_ = false;
    chaos_crosswind_gale_active_ = false;
    chaos_thunderstorm_active_ = false;
    chaos_freezing_rain_active_ = false;
    chaos_blizzard_active_ = false;
    chaos_heatwave_active_ = false;
    chaos_arctic_freeze_active_ = false;
    auto& acs = atc_->traffic.aircraft;
    acs.erase(
        std::remove_if(acs.begin(), acs.end(), [](const TrafficAircraft& ac) {
            return ac.stage == TrafficPatternStage::RUNWAY_INCURSION || ac.icao_hex == "A99999" ||
                   ac.icao_hex == "A88888" || ac.icao_hex == "A77777";
        }),
        acs.end());
    if (atc_->radar_vector_stage == RadarVectorStage::CUSTOM) {
        atc_->radar_vector_stage = RadarVectorStage::NONE;
        atc_->radar_vector_heading_mag_deg.reset();
        atc_->radar_vector_alt_msl_ft.reset();
        atc_->custom_vector_release_t.reset();
    }
    if (adapter_.on_clear_radar_vector) {
        adapter_.on_clear_radar_vector();
    }
    if (adapter_.reset_fcc_latches) {
        adapter_.reset_fcc_latches();
    }
    server_events_.push_back("CHAOS_FAULTS_CLEARED");
}

bool SimSession::apply_lscb(const std::uint8_t raw_64[64]) {
    LscbCommand_t cmd{};
    if (lscb_command_unpack(raw_64, &cmd) != 0) {
        return false;
    }
    return apply_lscb(cmd);
}

bool SimSession::apply_lscb(const LscbCommand_t& cmd) {
    if (cmd.magic[0] != LSCB_MAGIC_0 || cmd.magic[1] != LSCB_MAGIC_1 ||
        cmd.magic[2] != LSCB_MAGIC_2 || cmd.magic[3] != LSCB_MAGIC_3) {
        return false;
    }

    switch (cmd.cmd_opcode) {
        case LSCB_OP_LOAD_SCENARIO:
            if (cmd.scenario_index != LSCB_SCENARIO_UNCHANGED) {
                return load_scenario_by_index(cmd.scenario_index);
            }
            return true;

        case LSCB_OP_SET_MODE:
            return set_control_mode(cmd.control_mode ? chart::ControlMode::MANUAL : chart::ControlMode::AUTONOMOUS);

        case LSCB_OP_SET_TIME: {
            std::lock_guard<std::mutex> lock(mutex_);
            paused_ = (cmd.paused != 0u);
            if (std::isfinite(cmd.time_warp) && cmd.time_warp > 0.0f) {
                time_warp_ = std::clamp(static_cast<double>(cmd.time_warp), 0.25, 20.0);
            }
            return true;
        }

        case LSCB_OP_INJECT_CHAOS:
            return inject_chaos_id(cmd.chaos_id);

        case LSCB_OP_STEP_N:
            step_n(static_cast<int>(cmd.step_count), StepPolicy::FORCE);
            return true;

        case LSCB_OP_SET_ESP:
            set_esp_policy(cmd.esp_enabled != 0u ? chart::EspPolicy::ENABLED : chart::EspPolicy::DISABLED);
            return true;

        case LSCB_OP_INJECT_FCC_FAULT:
            inject_fcc_fault(cmd.fcc_fault_lane, cmd.fcc_fault_mode, cmd.fcc_fault_param);
            return true;

        case LSCB_OP_MANUAL_INPUT: {
            std::lock_guard<std::mutex> lock(mutex_);
            if (cmd.takeover_flag != 0u && control_mode_ != chart::ControlMode::MANUAL) {
                manual_actuators_ = sim_->actuators();
                control_mode_ = chart::ControlMode::MANUAL;
                server_events_.push_back("MANUAL_TAKEOVER_ENGAGED");
            } else if (control_mode_ != chart::ControlMode::MANUAL) {
                manual_actuators_ = sim_->actuators();
            }

            auto& act = manual_actuators_;
            if (cmd.aileron_e4 != LSCB_ANALOG_UNCHANGED_I16) {
                act.aileron = static_cast<float>(cmd.aileron_e4) / 10000.0f;
            }
            if (cmd.elevator_e4 != LSCB_ANALOG_UNCHANGED_I16) {
                act.elevator = static_cast<float>(cmd.elevator_e4) / 10000.0f;
            }
            if (cmd.rudder_e4 != LSCB_ANALOG_UNCHANGED_I16) {
                act.rudder = static_cast<float>(cmd.rudder_e4) / 10000.0f;
            }
            if (cmd.elevator_trim_e4 != LSCB_ANALOG_UNCHANGED_I16) {
                act.elevator_trim = static_cast<float>(cmd.elevator_trim_e4) / 10000.0f;
            }
            if (cmd.left_brake_e4 != LSCB_ANALOG_UNCHANGED_U16) {
                act.left_brake = static_cast<float>(cmd.left_brake_e4) / 10000.0f;
            }
            if (cmd.right_brake_e4 != LSCB_ANALOG_UNCHANGED_U16) {
                act.right_brake = static_cast<float>(cmd.right_brake_e4) / 10000.0f;
            }
            if (cmd.throttle_e4 != LSCB_ANALOG_UNCHANGED_U16) {
                act.throttle = static_cast<float>(cmd.throttle_e4) / 10000.0f;
            }
            if (cmd.mixture_e4 != LSCB_ANALOG_UNCHANGED_U16) {
                act.mixture = static_cast<float>(cmd.mixture_e4) / 10000.0f;
            }
            if (cmd.kollsman_e2 != LSCB_ANALOG_UNCHANGED_U16) {
                act.kollsman_inhg = static_cast<float>(cmd.kollsman_e2) / 100.0f;
            }
            if (cmd.com_khz_off != LSCB_ANALOG_UNCHANGED_U16) {
                act.com_freq_mhz = 108.0f + static_cast<float>(cmd.com_khz_off) / 1000.0f;
            }
            if (cmd.nav_khz_off != LSCB_ANALOG_UNCHANGED_U16) {
                act.nav_freq_mhz = 108.0f + static_cast<float>(cmd.nav_khz_off) / 1000.0f;
            }
            if (cmd.obs_e1 != LSCB_ANALOG_UNCHANGED_U16) {
                act.obs_deg = static_cast<float>(cmd.obs_e1) / 10.0f;
            }

            auto apply_sw = [&](LscbSwitchBit_t bit, uint8_t& field) {
                const uint32_t m = 1u << static_cast<uint32_t>(bit);
                if ((cmd.switch_mask & m) != 0u) {
                    field = ((cmd.switch_values & m) != 0u) ? 1u : 0u;
                }
            };
            apply_sw(LSCB_SW_PARK_BRK, act.parking_brake);
            apply_sw(LSCB_SW_MASTER_BAT, act.master_bat);
            apply_sw(LSCB_SW_MASTER_ALT, act.master_alt);
            apply_sw(LSCB_SW_AVIONICS, act.avionics_master);
            apply_sw(LSCB_SW_PITOT_HEAT, act.pitot_heat);
            apply_sw(LSCB_SW_CARB_HEAT, act.carb_heat);
            apply_sw(LSCB_SW_BEACON, act.beacon_light);
            apply_sw(LSCB_SW_NAV, act.nav_lights);
            apply_sw(LSCB_SW_STROBE, act.strobe_lights);
            apply_sw(LSCB_SW_TAXI, act.taxi_light);
            apply_sw(LSCB_SW_LANDING, act.landing_light);
            apply_sw(LSCB_SW_PRIMER_LOCKED, act.primer_locked);

            if (cmd.flaps_detent_deg != LSCB_U8_UNCHANGED) {
                act.flaps_detent_deg = cmd.flaps_detent_deg;
            }
            if (cmd.fuel_selector != LSCB_U8_UNCHANGED) {
                act.fuel_selector = cmd.fuel_selector;
            }
            if (cmd.magneto_switch != LSCB_U8_UNCHANGED) {
                act.magneto_switch = cmd.magneto_switch;
            }
            if (cmd.primer_stroke_count != LSCB_U8_UNCHANGED &&
                cmd.primer_stroke_count > act.primer_stroke_count) {
                act.primer_locked = 0u;
                act.primer_stroke_count = cmd.primer_stroke_count;
            }

            cockpit_actuator_bus_clamp(&act);
            return true;
        }

        default:
            return false;
    }
}

void SimSession::evaluate_timed_trigger() {
    if (timed_trigger_fired_) {
        return;
    }
    const auto* spec = find_live_scenario(scenario_id_);
    if (!spec || !spec->timed_trigger.has_value()) {
        return;
    }
    const auto& trig = *spec->timed_trigger;
    const auto& t = sim_->truth();
    bool fired = false;

    switch (trig.type) {
        case TimedTriggerType::SIM_TIME_S:
            fired = (t.sim_time_s >= trig.value);
            break;
        case TimedTriggerType::ALT_AGL_FT:
            fired = (!t.weight_on_wheels) && (t.alt_agl_ft >= trig.value);
            break;
        case TimedTriggerType::PHASE:
            fired = trig.target_phase.has_value() && (last_pilot_.phase == *trig.target_phase);
            break;
        case TimedTriggerType::DIST_TO_DEST_M: {
            const std::string dst_icao =
                !last_pilot_.diversion_airport_icao.empty() ? last_pilot_.diversion_airport_icao
                                                            : last_pilot_.destination_icao;
            if (const auto* dst_ap = world_->chart_world().get_airport(dst_icao)) {
                fired = chart::distance_m(t.latlon(), chart::LatLon{dst_ap->ref_lat_deg, dst_ap->ref_lon_deg}) <=
                        trig.value;
            }
            break;
        }
        case TimedTriggerType::DIVERSION_FINAL_M:
            if (!last_pilot_.diversion_airport_icao.empty()) {
                if (const auto* div_ap =
                        world_->chart_world().get_airport(last_pilot_.diversion_airport_icao)) {
                    fired = chart::distance_m(t.latlon(), chart::LatLon{div_ap->ref_lat_deg, div_ap->ref_lon_deg}) <=
                            trig.value;
                }
            }
            break;
    }

    if (fired) {
        timed_trigger_fired_ = true;
        if (trig.chaos.has_value()) {
            inject_chaos_locked(*trig.chaos);
            if (trig.secondary_chaos.has_value()) {
                inject_chaos_locked(*trig.secondary_chaos);
            }
        }
        if (trig.adahrs_inject_nan_channel.has_value()) {
            const int ch = *trig.adahrs_inject_nan_channel;
            if (ch >= 0 && ch < MAX_ADAHRS_CHANNELS) {
                sim_->faults_mut().fcc_faults.adahrs_inject_nan[ch] = 1u;
                server_events_.push_back("TIMED_TRIGGER_ADAHRS_NAN_CH" + std::to_string(ch + 1));
            }
        }
        if (trig.chaos.has_value()) {
            server_events_.push_back(
                "TIMED_TRIGGER_" +
                to_upper(chaos_name_from_id(static_cast<std::uint8_t>(*trig.chaos))));
        }
    }
}

void SimSession::update_sequences() {
    if (last_pilot_.bt_active_path != prev_bt_path_ ||
        last_pilot_.phase != prev_phase_ ||
        last_pilot_.outcome != prev_outcome_) {
        ++bt_seq_;
        prev_bt_path_ = last_pilot_.bt_active_path;
        prev_phase_ = last_pilot_.phase;
        prev_outcome_ = last_pilot_.outcome;
    }
    if (last_pilot_.assigned_taxi_route != prev_assigned_taxi_ ||
        last_pilot_.active_taxi_route != prev_active_taxi_) {
        ++taxi_seq_;
        prev_assigned_taxi_ = last_pilot_.assigned_taxi_route;
        prev_active_taxi_ = last_pilot_.active_taxi_route;
    }
}

void SimSession::step_once(StepPolicy policy) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (paused_ && policy != StepPolicy::FORCE) {
        return;
    }
    evaluate_timed_trigger();
    const double dt = sim_->pilot_dt();
    if (control_mode_ == chart::ControlMode::MANUAL) {
        PilotStepOutput pout;
        if (adapter_.step_manual) {
            pout = adapter_.step_manual(
                sim_->sensors(), manual_actuators_, sim_->faults().fcc_faults, esp_policy_, dt);
        } else {
            pout.actuators = manual_actuators_;
            pout.telemetry.phase = chart::FlightPhase::ManualTakeover;
        }
        last_pilot_ = std::move(pout.telemetry);
        FccAuditSnapshot audit;
        audit.available = true;
        audit.redundancy_mode = last_pilot_.fcc_redundancy_mode;
        audit.active_lane = last_pilot_.active_lane;
        audit.lane_health_mask = last_pilot_.lane_health_mask;
        audit.adahrs_health_mask = last_pilot_.adahrs_health_mask;
        sim_->step_pilot_tick(
            pout.actuators, pout.radio_tx, examiner_.get(), chart::FlightPhase::ManualTakeover, &audit);
    } else {
        PilotStepOutput pout;
        if (adapter_.step_autonomous) {
            pout = adapter_.step_autonomous(sim_->sensors(), sim_->faults().fcc_faults, dt);
        } else {
            pout.actuators = sim_->actuators();
        }
        last_pilot_ = std::move(pout.telemetry);
        FccAuditSnapshot audit;
        audit.available = true;
        audit.redundancy_mode = last_pilot_.fcc_redundancy_mode;
        audit.active_lane = last_pilot_.active_lane;
        audit.lane_health_mask = last_pilot_.lane_health_mask;
        audit.adahrs_health_mask = last_pilot_.adahrs_health_mask;
        sim_->step_pilot_tick(pout.actuators, pout.radio_tx, examiner_.get(), last_pilot_.phase, &audit);
    }
    update_sequences();
}

void SimSession::step_n(int count, StepPolicy policy) {
    for (int i = 0; i < std::max(0, count); ++i) {
        step_once(policy);
    }
}

std::uint32_t SimSession::active_faults_mask() const noexcept {
    const auto& f = sim_->faults();
    std::uint32_t m = 0u;
    if (f.force_carb_icing_rate > 0.0 || sim_->engine().carb_ice_fraction() > 0.08) m |= (1u << 0);
    if (f.pitot_blocked) m |= (1u << 1);
    if (f.vacuum_pump_failed) m |= (1u << 2);
    if (f.alternator_failed) m |= (1u << 3);
    if (f.engine_seized) m |= (1u << 4);
    if (chaos_fog_active_) m |= (1u << 5);
    for (const auto& ac : atc_->traffic.aircraft) {
        if (ac.active && ac.stage == TrafficPatternStage::RUNWAY_INCURSION) { m |= (1u << 6); break; }
    }
    if (f.static_port_blocked) m |= (1u << 7);
    if (f.oil_pump_failed) m |= (1u << 8);
    if (f.flaps_inoperable) m |= (1u << 9);
    bool has_mb = chaos_microburst_active_;
    if (!has_mb) {
        for (const auto& c : world_->weather_cells) {
            if (c.downdraft_fpm >= 500.0) { has_mb = true; break; }
        }
    }
    if (has_mb) m |= (1u << 10);
    if (chaos_crosswind_gale_active_) m |= (1u << 11);
    if (f.gps_failed) m |= (1u << 12);
    if (f.waas_lpv_degraded) m |= (1u << 13);
    if (atc_->deny_bravo_transition) m |= (1u << 14);
    if (f.force_airframe_icing_rate > 0.0 || sim_->airframe_ice_fraction() > 0.08) m |= (1u << 15);
    if (f.fuel_leak_side.has_value() && f.fuel_leak_rate_gph > 0.0) m |= (1u << 16);
    if (f.force_surface_contamination.value_or(world_->surface_contamination) !=
        chart::SurfaceContamination::DRY) {
        m |= (1u << 17);
    }
    for (const auto& ac : atc_->traffic.aircraft) {
        if (ac.active && ac.icao_hex == "A88888") { m |= (1u << 18); break; }
    }
    if (atc_->radar_vector_stage != RadarVectorStage::NONE) m |= (1u << 19);
    for (const auto& ac : atc_->traffic.aircraft) {
        if (ac.active && ac.icao_hex == "A77777") { m |= (1u << 20); break; }
    }
    if (f.fcc_faults.lane_fault_mode[0] != FCC_FAULT_NONE) m |= (1u << 21);
    if (f.fcc_faults.lane_fault_mode[1] != FCC_FAULT_NONE) m |= (1u << 22);
    if (f.fcc_faults.lane_fault_mode[2] != FCC_FAULT_NONE) m |= (1u << 23);
    bool has_ts = chaos_thunderstorm_active_;
    if (!has_ts) {
        for (const auto& c : world_->weather_cells) {
            if (c.is_convective && c.effective_nexrad_dbz() >= 48.0) { has_ts = true; break; }
        }
    }
    if (has_ts) m |= (1u << 24);
    if (chaos_freezing_rain_active_ || sim_->truth().env.precip_type == chart::PrecipType::FREEZING_RAIN) {
        m |= (1u << 25);
    }
    if (chaos_blizzard_active_ || sim_->truth().env.precip_type == chart::PrecipType::SNOW) {
        m |= (1u << 26);
    }
    if (chaos_heatwave_active_ || world_->oat_c >= 38.0) m |= (1u << 27);
    if (chaos_arctic_freeze_active_ || world_->oat_c <= -12.0) m |= (1u << 28);
    return m;
}

std::vector<std::uint8_t> SimSession::build_lsfb_frame(
    FrameDetail detail, StreamMode stream_mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool force_full_tlv = (detail == FrameDetail::FULL_TLV);
    const bool replay_mode = (stream_mode == StreamMode::REPLAY);
    const auto& t = sim_->truth();
    const auto& s = sim_->sensors();
    const auto& a = sim_->actuators();
    const auto& p = last_pilot_;
    const auto rep = examiner_->snapshot();
    const auto& m = rep.metrics;

    const auto [w_dir, w_spd] = chart::wind_ne_fps_to_from_kt(
        chart::WindVectorNE{t.env.wind_north_fps, t.env.wind_east_fps});

    LsfbHeader_t hdr{};
    lsfb_header_init(&hdr);
    hdr.flags = static_cast<uint16_t>(
        (force_full_tlv ? LSFB_FLAG_KEYFRAME_FULL_TLV : 0u) |
        (replay_mode ? LSFB_FLAG_REPLAY_MODE : 0u));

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

    hdr.time_warp = static_cast<float>(time_warp_);
    hdr.checkride_score = static_cast<float>(rep.score);
    hdr.fd_pitch_deg = p.fd_pitch_deg;
    hdr.fd_roll_deg = p.fd_roll_deg;

    uint32_t tf = 0u;
    if (t.weight_on_wheels) tf |= LSFB_TRUTH_WOW;
    if (paused_) tf |= LSFB_TRUTH_PAUSED;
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
    hdr.active_faults_mask = active_faults_mask();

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
    if (esp_policy_ == chart::EspPolicy::ENABLED) sw |= LSFB_SW_ESP_ENABLED;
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
    hdr.carb_ice_fraction = static_cast<float>(sim_->engine().carb_ice_fraction());
    hdr.nav_cdi_dots = p.nav_cdi_dots;
    hdr.nav_gp_dots = p.nav_gp_dots;
    hdr.traffic_cpa_nm = p.traffic_cpa_nm;
    hdr.traffic_cpa_time_s = p.traffic_cpa_time_s;
    hdr.vector_heading_mag_deg = p.vector_heading_mag_deg;
    hdr.vector_alt_msl_ft = p.vector_alt_msl_ft;

    hdr.pilot_flags_lo = p.pilot_flags_lo;
    if (control_mode_ == chart::ControlMode::MANUAL) hdr.pilot_flags_lo |= LSFB_PILOT_LO_CONTROL_MANUAL;
    hdr.pilot_flags_hi = p.pilot_flags_hi;
    if (a.esp_currently_intervening || p.esp_currently_intervening) {
        hdr.pilot_flags_hi |= LSFB_PILOT_HI_ESP_INTERVENING;
    }

    hdr.fcc_redundancy_mode = p.fcc_redundancy_mode;
    hdr.active_lane = p.active_lane;
    hdr.lane_health_mask = p.lane_health_mask;
    hdr.adahrs_health_mask = p.adahrs_health_mask;
    hdr.gfc_lat_mode = p.gfc_lat_mode;
    hdr.gfc_vert_mode = p.gfc_vert_mode;
    hdr.gfc_lat_armed = p.gfc_lat_armed;
    hdr.gfc_vert_armed = p.gfc_vert_armed;

    hdr.scenario_index = scenario_index_;
    hdr.world_seq = world_seq_;
    hdr.bt_seq = bt_seq_;
    hdr.taxi_seq = taxi_seq_;

    const auto* spec = find_live_scenario(scenario_id_);
    const std::string dep_s = !p.departure_icao.empty() ? p.departure_icao
                                                        : (spec ? spec->departure_icao : "KPAO");
    const std::string dst_s = !p.destination_icao.empty() ? p.destination_icao
                                                          : (spec ? spec->destination_icao : "KPAO");
    const std::string dst_r = !p.destination_runway_id.empty()
                                  ? p.destination_runway_id
                                  : (spec ? spec->destination_runway : "31");
    copy_ascii4(hdr.dep_icao, dep_s);
    copy_ascii4(hdr.dst_icao, dst_s);
    copy_ascii4(hdr.div_icao, p.diversion_airport_icao);
    copy_ascii4(hdr.dst_rwy, dst_r);
    copy_ascii4(hdr.div_rwy, p.diversion_runway_id);
    hdr.tracon_sector_enum = world_->tracon().sector_enum(p.active_tracon_sector);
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

    // Build TLV tail
    chart::BinaryWriter tail;

    // 1. ADS-B targets with CPA threat level
    auto adsb = atc_->traffic.current_adsb_targets();
    const double own_trk = (t.groundspeed_kt >= 10.0) ? t.track_true_deg : t.heading_true_deg;
    const OwnshipKinematics own_kin{t.geo_pos(), t.groundspeed_kt, own_trk, t.vertical_speed_fpm};
    for (auto& tgt : adsb) {
        tgt.threat_level = static_cast<uint8_t>(compute_adsb_threat_level(own_kin, tgt));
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
    clouds.reserve(world_->weather_cells.size());
    for (const auto& c : world_->weather_cells) {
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

    // 4. Events (last 24 pilot + 12 server, capped at 30)
    std::vector<std::string> merged_events;
    if (p.events.size() > 24u) {
        merged_events.insert(merged_events.end(), p.events.end() - 24, p.events.end());
    } else {
        merged_events.insert(merged_events.end(), p.events.begin(), p.events.end());
    }
    if (server_events_.size() > 12u) {
        merged_events.insert(merged_events.end(), server_events_.end() - 12, server_events_.end());
    } else {
        merged_events.insert(merged_events.end(), server_events_.begin(), server_events_.end());
    }
    if (merged_events.size() > 30u) {
        merged_events.erase(merged_events.begin(), merged_events.end() - 30);
    }
    hdr.event_cnt = static_cast<uint8_t>(std::min<std::size_t>(255u, merged_events.size()));
    if (!merged_events.empty()) {
        chart::append_tlv_record(
            tail, LSFB_TAG_EVENTS, hdr.event_cnt, chart::pack_events_tlv(merged_events));
    }

    // 5. Radio log (last 30 entries)
    std::vector<chart::RadioLogEntry> radio_tail;
    if (p.radio_log.size() > 30u) {
        radio_tail.assign(p.radio_log.end() - 30, p.radio_log.end());
    } else {
        radio_tail = p.radio_log;
    }
    hdr.radio_cnt = static_cast<uint8_t>(std::min<std::size_t>(255u, radio_tail.size()));
    if (!radio_tail.empty()) {
        chart::append_tlv_record(tail, LSFB_TAG_RADIO, hdr.radio_cnt, chart::pack_radio_tlv(radio_tail));
    }

    // 6. Paths & Strings (on keyframe / replay / sequence change)
    if (force_full_tlv || replay_mode || true) {
        chart::LsfbPathsAndStrings paths;
        paths.scenario_id = scenario_id_;
        paths.active_waypoint = p.active_waypoint;
        paths.active_checklist = (control_mode_ == chart::ControlMode::MANUAL)
                                     ? chart::ChecklistRef{chart::ChecklistId::MANUAL_FLIGHT, {}}
                                     : p.active_checklist;
        paths.active_node =
            (control_mode_ == chart::ControlMode::MANUAL) ? std::string("ManualControl") : p.active_node;
        paths.outcome = p.outcome;
        paths.abort_reason = p.abort_reason;
        paths.active_procedure_id = p.active_procedure_id;
        paths.holding_fix = p.holding_fix;
        paths.holding_entry_type = p.holding_entry_type;
        paths.emergency_site_id = p.emergency_landing_site_id;
        paths.traffic_threat_callsign = p.traffic_threat_callsign;
        paths.bt_active_path = (control_mode_ == chart::ControlMode::MANUAL)
                                   ? std::vector<std::string>{"ManualTakeover"}
                                   : p.bt_active_path;
        paths.assigned_taxi_route = p.assigned_taxi_route;
        paths.active_taxi_route = p.active_taxi_route;
        chart::append_tlv_record(
            tail, LSFB_TAG_PATHS_AND_STRINGS, 1u, chart::pack_paths_and_strings_tlv(paths));
    }

    // 7. Checkride touchdowns & violations
    std::vector<LsfbTouchdownEntry_t> tds;
    const std::size_t td_n = std::min<std::size_t>(5u, m.touchdowns.size());
    tds.reserve(td_n);
    for (std::size_t i = 0; i < td_n; ++i) {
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
    const std::size_t vio_start = (rep.violations.size() > 20u) ? (rep.violations.size() - 20u) : 0u;
    for (std::size_t i = vio_start; i < rep.violations.size(); ++i) {
        const auto& src = rep.violations[i];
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

    return chart::pack_lsfb_frame(hdr, tail.data());
}

std::vector<std::uint8_t> SimSession::build_lswb_world(WorldCatalogMode catalog_mode) {
    std::lock_guard<std::mutex> lock(mutex_);
    const bool include_scenarios = (catalog_mode == WorldCatalogMode::INCLUDE_SCENARIOS);
    if (!include_scenarios && !cached_lswb_.empty()) {
        return cached_lswb_;
    }

    const auto* spec = find_live_scenario(scenario_id_);
    chart::LswbFlightPlan fp = last_pilot_.flight_plan;
    if (fp.departure_icao.empty() && spec) {
        fp.departure_icao = spec->departure_icao;
        fp.destination_icao = spec->destination_icao;
        fp.departure_runway_id = spec->departure_runway;
        fp.destination_runway_id = spec->destination_runway;
        fp.cruise_alt_msl_ft = spec->cruise_alt_msl_ft.value_or(3500.0);
    }

    std::vector<chart::LswbScenarioSummary> catalog;
    if (include_scenarios) {
        for (const auto& s : all_live_scenarios()) {
            catalog.push_back(chart::LswbScenarioSummary{
                s.index,
                s.id,
                s.name,
                s.category,
                s.departure_icao,
                s.destination_icao,
                s.description,
            });
        }
    }

    auto bytes = chart::serialize_lswb(
        world_->chart_world(),
        fp,
        world_->primary_airport().icao,
        world_seq_,
        last_pilot_.approach_procedure,
        catalog);
    if (!include_scenarios) {
        cached_lswb_ = bytes;
    }
    return bytes;
}

}  // namespace leftseat::sim
