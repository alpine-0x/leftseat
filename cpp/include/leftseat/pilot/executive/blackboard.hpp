#pragma once

#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::executive {

struct PilotBlackboard {
    AvionicsSensorInput sensors;
    PilotControlState actuators;
    double dt = 1.0 / 60.0;

    // Executive phase & telemetry
    chart::FlightPhase phase = chart::FlightPhase::ColdAndDark;
    chart::ChecklistRef active_checklist{chart::ChecklistId::COLD_AND_DARK_STARTUP, {}};
    chart::MissionOutcome outcome = chart::MissionOutcome::IN_PROGRESS;
    chart::AbortReason abort_reason = chart::AbortReason::NONE;
    std::vector<std::string> events;

    // Mission directive for Phase 1 ground operations
    bool shutdown_after_runup = false;

    // Startup diagnostics
    int start_attempts = 0;
    int priming_strokes_done = 0;
    bool flooded_recovery_used = false;
    bool oil_pressure_ok = false;

    // Run-up diagnostics
    double baseline_runup_rpm = 0.0;
    double carb_heat_pre_rpm = 0.0;
    double carb_heat_min_rpm = 0.0;
    double carb_heat_post_rpm = 0.0;
    bool carb_ice_detected = false;
    double left_mag_drop_rpm = 0.0;
    double right_mag_drop_rpm = 0.0;
    bool left_mag_dead_detected = false;
    bool right_mag_dead_detected = false;
    bool engine_stall_detected = false;
    int burnoff_attempts = 0;
    bool runup_passed = false;
    double idle_check_rpm = 0.0;

    // Phase 2 Flight mission state & diagnostics
    std::string runway_end_id = "31";
    std::string parking_node_id = "PARK_1";
    double pattern_alt_msl_ft = 1004.0;
    double cruise_ias_kt = 90.0;
    int go_around_count = 0;
    int max_go_arounds = 2;
    std::optional<control::GoAroundReason> last_go_around_reason;
    std::vector<std::string> active_taxi_route;
    std::optional<std::string> selected_exit_node;
    bool flight_completed = false;

    // Phase 3 Cross-Country, Mixture Leaning & ATC state
    std::string departure_icao = "KPAO";
    std::string destination_icao = "KPAO";
    std::string destination_runway_id = "31";
    bool is_cross_country = false;
    double cruise_alt_msl_ft = 1004.0;
    double takeoff_mixture = 1.0;
    bool cruise_mixture_leaned = false;
    bool takeoff_mixture_leaned = false;
    bool atc_hold_short_waited = false;
    bool pattern_downwind_extended = false;
    std::string active_waypoint;

    // Phase 4 Emergency, Sensor-Fault, Glide & Diversion diagnostics
    bool pitot_fault_detected = false;
    bool vacuum_fault_detected = false;
    bool partial_panel_active = false;
    bool alternator_failed_detected = false;
    bool electrical_load_shed_active = false;
    bool inflight_carb_ice_detected = false;
    bool engine_failure_detected = false;
    bool engine_restart_attempted = false;
    bool engine_restarted = false;
    bool efato_triggered = false;
    bool efato_turnback_rejected = false;
    std::optional<std::string> emergency_landing_site_id;
    bool forward_slip_used = false;
    bool weather_diversion_active = false;
    std::optional<std::string> diversion_airport_icao;
    std::optional<std::string> diversion_runway_id;
    bool ils_approach_active = false;
    bool ils_loc_captured = false;
    bool ils_gs_captured = false;
    std::vector<chart::LatLon> glide_footprint_ring;

    // Phase 7 Extreme Edge-Case & Torture diagnostics
    bool static_port_fault_detected = false;
    bool low_oil_pressure_inflight_detected = false;
    bool flaps_inoperable_detected = false;
    std::optional<double> flaps_stuck_deg;
    bool water_ditching_active = false;
    bool wind_shear_escape_triggered = false;
    bool electrical_blackout_detected = false;

    // Phase 9 Complex Navigation, 3D Airspace & IFR Procedure diagnostics
    std::optional<std::string> active_procedure_id;
    chart::NavCdiSource nav_cdi_source = chart::NavCdiSource::GPS;
    double nav_cdi_dots = 0.0;
    double nav_gp_dots = 0.0;
    bool holding_active = false;
    std::string holding_fix;
    chart::HoldingEntryType holding_entry_type = chart::HoldingEntryType::NONE;
    bool bravo_cleared = false;
    bool airspace_reroute_active = false;
    bool lpv_downgraded_to_lnav = false;
    bool missed_approach_hold_active = false;

    // Phase 10 Study Physics, Mountain Winds, Airframe Icing, W&B & Runway Surface diagnostics
    bool airframe_icing_detected = false;
    bool icing_escape_active = false;
    std::optional<double> icing_ceiling_msl_ft;
    bool mountain_wave_escape_active = false;
    bool fuel_balance_active = false;
    chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::NORMAL;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    std::uint8_t runway_rcc = 6;
    bool wb_within_envelope = true;
    double gross_weight_lbs = 1920.0;
    double cg_x_in = 42.41;

    // Phase 13 All-Weather Modeling & Stress diagnostics
    bool storm_avoidance_active = false;
    bool turbulence_va_mode_active = false;
    bool cold_alt_correction_active = false;
    bool thermal_climb_active = false;
    bool antiskid_active = false;
    bool cold_warmup_hold_active = false;

    // Phase 11 Multi-Sector TRACON ATC, Radar Vectors, Explicit Taxi & FAR 91.113 Traffic
    std::string active_tracon_sector;
    bool radar_vectors_active = false;
    std::optional<double> vector_heading_mag_deg;
    std::optional<double> vector_alt_msl_ft;
    std::vector<std::string> assigned_taxi_route;
    chart::TrafficAlertLevel traffic_alert_level = chart::TrafficAlertLevel::NONE;
    std::string traffic_threat_callsign;
    std::optional<double> traffic_cpa_nm;
    std::optional<double> traffic_cpa_time_s;
    bool traffic_avoidance_active = false;
    bool ground_traffic_yield_active = false;

    void log_event(const std::string& event) {
        if (events.empty() || events.back() != event) {
            events.push_back(event);
        }
    }
};

}  // namespace leftseat::pilot::executive
