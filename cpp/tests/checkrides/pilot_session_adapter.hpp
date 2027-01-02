#pragma once

#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/executive/flight_mission.hpp"
#include "leftseat/pilot/sensor_input.hpp"
#include "leftseat/sim/scenarios.hpp"

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

namespace leftseat::test {

struct PilotAdapterOptions {
    std::optional<bool> use_atc_override;
    std::optional<double> cruise_alt_override_ft;
    std::optional<double> cruise_ias_override_kt;
    std::optional<double> mission_timeout_override_s;
    std::optional<int> max_go_arounds_override;
};

struct PilotAdapterHandle {
    std::shared_ptr<pilot::executive::GateToGatePilot> pilot;
    PilotAdapterOptions options{};
};

inline std::uint8_t phase_to_enum(const std::string& phase) {
    static const std::unordered_map<std::string, std::uint8_t> kMap = {
        {"ColdAndDark", 0},
        {"EngineStart", 1},
        {"FloodedStartRecovery", 2},
        {"PostStartCheck", 3},
        {"TaxiToRunup", 4},
        {"RunupDiagnostics", 5},
        {"PlugBurnoff", 6},
        {"HoldShort", 7},
        {"Lineup", 8},
        {"TakeoffRoll", 9},
        {"Climb", 10},
        {"CruiseNavigation", 11},
        {"ApproachAndLanding", 12},
        {"InstrumentApproach", 13},
        {"HoldingPattern", 14},
        {"MissedApproach", 15},
        {"GoAround", 16},
        {"RolloutAndExit", 17},
        {"TaxiToParking", 18},
        {"ShutdownAndSecure", 19},
        {"AbortedTakeoff", 20},
        {"EFATOForcedLanding", 21},
        {"EngineOutGlide", 22},
        {"WaterDitching", 23},
        {"WeatherDiversion", 24},
        {"AirframeIcingEscape", 25},
        {"TrafficAvoidance", 26},
        {"RadarVectors", 27},
        {"UnusualAttitudeRecovery", 28},
        {"MissedApproachDiversion", 29},
        {"TaxiAbortToRamp", 30},
        {"EmergencyShutdown", 31},
        {"ConvectiveStormEscape", 32},
        {"ColdOilWarmup", 33},
    };
    const auto it = kMap.find(phase);
    return (it != kMap.end()) ? it->second : 0u;
}

inline pilot::AvionicsSensorInput to_pilot_sensors(const sim::InstrumentOutput& s) {
    pilot::AvionicsSensorInput in{};
    in.sim_time_s = s.sim_time_s;
    in.adahrs = s.adahrs_bus;
    in.has_adahrs = true;

    in.ias_kt = s.ias_kt;
    in.altimeter_ft = s.altimeter_ft;
    in.vsi_fpm = s.vsi_fpm;
    in.attitude_pitch_deg = s.attitude_pitch_deg;
    in.attitude_roll_deg = s.attitude_roll_deg;
    in.dg_heading_deg = s.dg_heading_deg;
    in.vacuum_inhg = s.vacuum_inhg;
    in.turn_rate_dps = s.turn_rate_dps;
    in.slip_ball_norm = s.slip_ball_norm;
    in.turn_coord_powered = s.turn_coord_powered;
    in.mag_compass_deg = s.mag_compass_deg;

    in.tach_rpm = s.tach_rpm;
    in.oil_pressure_psi = s.oil_pressure_psi;
    in.oil_temp_f = s.oil_temp_f;
    in.cht_f = s.cht_f;
    in.egt_f = s.egt_f;
    in.fuel_left_gal = s.fuel_left_gal;
    in.fuel_right_gal = s.fuel_right_gal;
    in.fuel_flow_gph = s.fuel_flow_gph;
    in.engine_roughness_g = s.engine_roughness_g;
    in.engine_audible_firing = s.engine_audible_firing;

    in.bus_voltage_v = s.bus_voltage_v;
    in.ammeter_a = s.ammeter_a;
    in.low_volts_annunciator = s.low_volts_annunciator;
    in.flaps_position_deg = s.flaps_position_deg;
    in.oat_c = s.oat_c;

    in.avionics_powered = s.avionics_powered;
    in.gps_valid = s.gps_valid;
    in.gps_waas_lpv_valid = s.gps_waas_lpv_valid;
    in.gps_lat_deg = s.gps_lat_deg;
    in.gps_lon_deg = s.gps_lon_deg;
    in.gps_alt_msl_ft = s.gps_alt_msl_ft;
    in.gps_groundspeed_kt = s.gps_groundspeed_kt;
    in.gps_track_deg = s.gps_track_deg;
    in.radar_alt_valid = s.radar_alt_valid;
    in.radar_alt_agl_ft = s.radar_alt_agl_ft;
    in.ils_valid = s.ils_valid;
    in.ils_gs_valid = s.ils_gs_valid;
    in.ils_ident = s.ils_ident;
    in.ils_loc_dots = s.ils_loc_dots;
    in.ils_gs_dots = s.ils_gs_dots;
    in.vor_valid = s.vor_valid;
    in.vor_ident = s.vor_ident;
    in.vor_radial_deg = s.vor_radial_deg;
    in.vor_cdi_dots = s.vor_cdi_dots;
    in.vor_to_from = s.vor_to_from;
    in.dme_nm = s.dme_nm;
    in.adsb_targets = s.adsb_targets;
    auto convert_metar = [](const sim::FisbMetar& src) {
        pilot::FisbMetar fm;
        fm.station_icao = src.station_icao;
        fm.wind_dir_deg = src.wind_dir_deg;
        fm.wind_speed_kt = src.wind_speed_kt;
        fm.wind_gust_kt = src.wind_gust_kt;
        fm.visibility_sm = src.visibility_sm;
        fm.ceiling_agl_ft = src.ceiling_agl_ft;
        fm.oat_c = src.oat_c;
        fm.dewpoint_c = src.dewpoint_c;
        fm.altimeter_inhg = src.altimeter_inhg;
        fm.precip_type = src.precip_type;
        fm.precip_rate_mm_hr = src.precip_rate_mm_hr;
        fm.runway_rcc = src.runway_rcc;
        fm.surface_contamination = src.surface_contamination;
        fm.thunderstorm_vicinity = src.thunderstorm_vicinity;
        return fm;
    };
    if (s.fisb_metar.has_value()) {
        in.fisb_metar = convert_metar(*s.fisb_metar);
    }
    in.fisb_regional_metars.reserve(s.fisb_regional_metars.size());
    for (const auto& rm : s.fisb_regional_metars) {
        in.fisb_regional_metars.push_back(convert_metar(rm));
    }
    in.fisb_nexrad_cells = s.fisb_nexrad_cells;
    in.radio_rx = s.radio_rx;

    in.weight_on_wheels = s.weight_on_wheels;
    in.stall_warning_horn = s.stall_warning_horn;
    in.runway_in_sight = s.runway_in_sight;
    return in;
}

inline chart::LswbFlightPlan to_lswb_flight_plan(const pilot::FlightPlan& fp) {
    chart::LswbFlightPlan out;
    out.departure_icao = fp.departure.icao;
    out.destination_icao = fp.destination.icao;
    out.departure_runway_id = fp.departure_runway_id;
    out.destination_runway_id = fp.destination_runway_id;
    out.cruise_alt_msl_ft = fp.cruise_alt_msl_ft;
    out.waypoints.reserve(fp.waypoints.size());
    for (const auto& wp : fp.waypoints) {
        out.waypoints.push_back(chart::LswbWaypoint{
            wp.name,
            wp.lat_deg,
            wp.lon_deg,
            wp.target_alt_msl_ft,
        });
    }
    return out;
}

inline sim::PilotSessionTelemetry to_session_telemetry(
    const pilot::executive::GateToGatePilot& pilot,
    const pilot::executive::PilotMindTelemetry& mind,
    bool complete) {
    const auto& bb = pilot.blackboard();
    const auto& est = mind.estimated_state;
    const auto& fcc = mind.fcc_telemetry;

    sim::PilotSessionTelemetry t;
    t.phase = mind.phase;
    t.phase_enum = phase_to_enum(mind.phase);
    t.active_checklist = mind.active_checklist;
    t.active_node = mind.active_node;
    t.bt_active_path = mind.bt_active_path;
    t.outcome = mind.outcome;
    t.abort_reason = mind.abort_reason.value_or("");
    t.active_waypoint = mind.paths_and_strings.active_waypoint;
    t.departure_icao = mind.departure_icao;
    t.destination_icao = mind.destination_icao;
    t.destination_runway_id = mind.destination_runway_id;
    t.diversion_airport_icao = mind.diversion_icao;
    t.diversion_runway_id = mind.diversion_runway_id;
    t.emergency_landing_site_id = mind.paths_and_strings.emergency_site_id;
    t.active_procedure_id = mind.paths_and_strings.active_procedure_id;
    t.holding_fix = mind.paths_and_strings.holding_fix;
    t.holding_entry_type = mind.paths_and_strings.holding_entry_type;
    t.active_tracon_sector = bb.active_tracon_sector;
    t.traffic_threat_callsign = mind.paths_and_strings.traffic_threat_callsign;
    t.assigned_taxi_route = mind.paths_and_strings.assigned_taxi_route;
    t.active_taxi_route = mind.paths_and_strings.active_taxi_route;
    t.glide_footprint_ring = bb.glide_footprint_ring;
    t.radio_log = pilot.radio().log();
    t.events = bb.events;

    t.cruise_alt_msl_ft = pilot.flight_plan().cruise_alt_msl_ft;
    t.cruise_ias_kt = bb.cruise_ias_kt;
    t.flight_plan = to_lswb_flight_plan(pilot.flight_plan());
    t.approach_procedure =
        pilot.approach_procedure.has_value() ? &(*pilot.approach_procedure) : nullptr;

    t.raw_pitot_ias_kt = static_cast<float>(est.raw_pitot_ias_kt);
    t.aero_ias_kt = static_cast<float>(est.aero_ias_kt);
    t.gps_wind_ias_kt = static_cast<float>(est.gps_wind_ias_kt);
    t.est_ias_kt = static_cast<float>(est.ias_kt);
    t.est_pitch_deg = static_cast<float>(est.pitch_deg);
    t.est_roll_deg = static_cast<float>(est.roll_deg);
    t.est_heading_true_deg = static_cast<float>(est.heading_true_deg);
    t.est_alt_msl_ft = static_cast<float>(est.alt_msl_ft);
    t.est_vsi_fpm = static_cast<float>(est.vsi_fpm);
    t.nav_cdi_dots = static_cast<float>(bb.nav_cdi_dots);
    t.nav_gp_dots = static_cast<float>(bb.nav_gp_dots);
    t.traffic_cpa_nm = bb.traffic_cpa_nm.has_value() ? static_cast<float>(*bb.traffic_cpa_nm) : -1.0f;
    t.traffic_cpa_time_s =
        bb.traffic_cpa_time_s.has_value() ? static_cast<float>(*bb.traffic_cpa_time_s) : -1.0f;
    t.vector_heading_mag_deg =
        bb.vector_heading_mag_deg.has_value() ? static_cast<float>(*bb.vector_heading_mag_deg) : -1.0f;
    t.vector_alt_msl_ft =
        bb.vector_alt_msl_ft.has_value() ? static_cast<float>(*bb.vector_alt_msl_ft) : -1.0f;

    t.pilot_flags_lo = mind.pilot_flags_lo;
    t.pilot_flags_hi = mind.pilot_flags_hi;

    t.fcc_redundancy_mode = fcc.fcc_redundancy_mode;
    t.active_lane = fcc.active_lane;
    t.lane_health_mask = fcc.lane_health_mask;
    t.adahrs_health_mask = fcc.adahrs_health_mask;
    t.adahrs_ssm_packed = fcc.adahrs_ssm_packed;
    t.gfc_lat_mode = fcc.gfc_lat_mode;
    t.gfc_vert_mode = fcc.gfc_vert_mode;
    t.gfc_lat_armed = fcc.gfc_lat_armed;
    t.gfc_vert_armed = fcc.gfc_vert_armed;
    t.fd_pitch_deg = fcc.fd_pitch_deg;
    t.fd_roll_deg = fcc.fd_roll_deg;
    t.fd_active = fcc.fd_active != 0u;
    t.esp_currently_intervening = fcc.esp_currently_intervening;
    t.done = complete;
    return t;
}

inline sim::PilotSessionAdapter make_pilot_session_adapter(
    std::shared_ptr<PilotAdapterHandle> handle = std::make_shared<PilotAdapterHandle>()) {
    sim::PilotSessionAdapter adapter;

    adapter.on_load_scenario = [handle](
                                   const sim::ScenarioSpec& spec,
                                   const sim::WorldModel& world,
                                   const sim::InstrumentOutput& /*initial_sensors*/) {
        const auto* dep_ap = world.chart_world().get_airport(spec.departure_icao);
        const auto* dst_ap = world.chart_world().get_airport(spec.destination_icao);
        if (!dep_ap) {
            dep_ap = &world.primary_airport();
        }
        if (!dst_ap) {
            dst_ap = dep_ap;
        }

        pilot::executive::PilotConfig cfg;
        cfg.airport = *dep_ap;
        cfg.destination_airport = *dst_ap;
        cfg.runway_end_id = spec.departure_runway;
        cfg.destination_runway_id = spec.destination_runway;
        cfg.parking_node_id = "PARK_1";
        cfg.destination_parking_id = "PARK_1";
        cfg.cruise_alt_msl_ft = handle->options.cruise_alt_override_ft.has_value()
                                    ? handle->options.cruise_alt_override_ft
                                    : spec.cruise_alt_msl_ft;
        cfg.cruise_ias_kt = handle->options.cruise_ias_override_kt.value_or(
            (dep_ap->icao != dst_ap->icao) ? 92.0 : 90.0);
        if (handle->options.mission_timeout_override_s.has_value()) {
            cfg.mission_timeout_s = *handle->options.mission_timeout_override_s;
        }
        if (handle->options.max_go_arounds_override.has_value()) {
            cfg.max_go_arounds = *handle->options.max_go_arounds_override;
        }
        cfg.terrain = world.terrain_ptr();
        cfg.obstacles = &world.obstacles();
        cfg.use_atc = handle->options.use_atc_override.value_or(true);
        cfg.callsign = "N172LS";
        cfg.airports_catalog = world.airports();
        cfg.enable_emergencies = true;
        cfg.start_airborne = spec.start_airborne;
        cfg.force_ils_approach = spec.force_ils_approach;
        cfg.stop_after_diversion_landing = true;
        cfg.airspace = world.airspace();
        cfg.procedures = world.procedures();
        if (!spec.approach_procedure_id.empty()) {
            cfg.approach_procedure_id = spec.approach_procedure_id;
        }
        cfg.avoid_class_b = spec.avoid_class_b;
        cfg.pattern_entry_mode = spec.pattern_entry_mode;
        cfg.hold_at_iaf_circuits = spec.hold_at_iaf_circuits;
        if (spec.weight_balance.has_value()) {
            cfg.weight_balance = *spec.weight_balance;
        }
        if (spec.initial_fuel_left_gal.has_value()) {
            cfg.initial_fuel_left_gal = *spec.initial_fuel_left_gal;
        } else if (spec.start_airborne) {
            cfg.initial_fuel_left_gal = 18.0;
        }
        if (spec.initial_fuel_right_gal.has_value()) {
            cfg.initial_fuel_right_gal = *spec.initial_fuel_right_gal;
        } else if (spec.start_airborne) {
            cfg.initial_fuel_right_gal = 18.0;
        }
        cfg.field_ops_mode = spec.field_ops_mode;
        cfg.surface_contamination = spec.surface_contamination;
        if (spec.wind_from_true_deg.has_value() && spec.wind_speed_kt > 0.1) {
            const auto [vn_fps, ve_fps] =
                chart::wind_from_to_ne_fps(*spec.wind_from_true_deg, spec.wind_speed_kt);
            cfg.wind_east_mps = ve_fps * chart::M_PER_FT;
            cfg.wind_north_mps = vn_fps * chart::M_PER_FT;
        }
        cfg.scenario_id = spec.id;

        handle->pilot = std::make_shared<pilot::executive::GateToGatePilot>(std::move(cfg));
    };

    adapter.step_autonomous = [handle](
                                  const sim::InstrumentOutput& sensors,
                                  const FccFaultInjectionBus_t& fcc_faults,
                                  double dt) -> sim::PilotStepOutput {
        sim::PilotStepOutput out;
        auto pilot = handle->pilot;
        if (!pilot) {
            return out;
        }
        const auto av = to_pilot_sensors(sensors);
        auto step_res = pilot->step(av, dt, &fcc_faults, false, true);
        out.actuators = step_res.actuators;
        out.radio_tx = step_res.radio_tx;
        out.telemetry = to_session_telemetry(*pilot, step_res.telemetry, step_res.complete);
        return out;
    };

    adapter.step_manual = [handle](
                              const sim::InstrumentOutput& sensors,
                              const CockpitActuatorBus_t& manual_input,
                              const FccFaultInjectionBus_t& fcc_faults,
                              bool esp_enabled,
                              double dt) -> sim::PilotStepOutput {
        sim::PilotStepOutput out;
        auto pilot = handle->pilot;
        if (!pilot) {
            out.actuators = manual_input;
            return out;
        }
        const auto av = to_pilot_sensors(sensors);
        (void)pilot->step_manual_shadow(av, manual_input, dt, &fcc_faults, esp_enabled);
        out.actuators = pilot->blackboard().actuators.bus;
        auto mind = pilot->mind_telemetry(true);
        out.telemetry = to_session_telemetry(*pilot, mind, false);
        out.telemetry.phase = "ManualTakeover";
        return out;
    };

    adapter.engage_from_manual = [handle](
                                     const sim::InstrumentOutput& sensors,
                                     const CockpitActuatorBus_t& last_manual) -> bool {
        auto pilot = handle->pilot;
        if (!pilot) {
            return false;
        }
        const auto av = to_pilot_sensors(sensors);
        return pilot->engage_from_manual(av, last_manual);
    };

    adapter.reset_fcc_latches = [handle]() {
        auto pilot = handle->pilot;
        if (pilot) {
            pilot->reset_fcc_faults();
        }
    };

    adapter.on_bravo_denied = [handle](const std::string& icao) {
        auto pilot = handle->pilot;
        if (!pilot) return;
        const_cast<pilot::RadioClient&>(pilot->radio()).mutable_state().bravo_cleared_icaos.erase(icao);
        const_cast<pilot::RadioClient&>(pilot->radio()).mutable_state().bravo_denied_icaos.insert(icao);
        pilot->mutable_blackboard().bravo_cleared = false;
        pilot->mutable_blackboard().log_event("ATC_BRAVO_DENIED_" + icao);
    };

    adapter.on_bravo_cleared = [handle]() {
        auto pilot = handle->pilot;
        if (!pilot) return;
        const_cast<pilot::RadioClient&>(pilot->radio()).mutable_state().bravo_denied_icaos.clear();
    };

    adapter.on_surface_contamination = [handle](chart::SurfaceContamination contam) {
        auto pilot = handle->pilot;
        if (!pilot) return;
        pilot->mutable_blackboard().surface_contamination = contam;
        pilot->mutable_blackboard().runway_rcc = chart::surface_contamination_rcc(contam);
    };

    adapter.on_clear_radar_vector = [handle]() {
        auto pilot = handle->pilot;
        if (!pilot) return;
        auto& rs = const_cast<pilot::RadioClient&>(pilot->radio()).mutable_state();
        rs.radar_vector_active = false;
        rs.vector_heading_mag_deg.reset();
        rs.vector_alt_msl_ft.reset();
        rs.vector_cleared_approach = false;
        auto& bb = pilot->mutable_blackboard();
        bb.radar_vectors_active = false;
        bb.vector_heading_mag_deg.reset();
        bb.vector_alt_msl_ft.reset();
    };

    return adapter;
}

}  // namespace leftseat::test
