#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/truth.hpp"

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <unordered_set>
#include <vector>

namespace leftseat::sim {

struct CheckrideViolation {
    chart::ViolationCode code = chart::ViolationCode::VNE_EXCEEDED;
    chart::ViolationSeverity severity = chart::ViolationSeverity::FAIL;
    double sim_time_s = 0.0;
    std::string message;
    double measured = 0.0;
    double limit = 0.0;
};

struct TouchdownRecord {
    double sim_time_s = 0.0;
    chart::TouchdownKind kind = chart::TouchdownKind::RUNWAY;
    std::string runway_end_id;
    double along_m = 0.0;
    double cross_m = 0.0;
    double sink_rate_fpm = 0.0;
    double crab_deg = 0.0;
    double ias_kt = 0.0;
    double groundspeed_kt = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
};

struct CheckrideMetrics {
    double duration_s = 0.0;
    double max_ias_kt = 0.0;
    double max_flaps10_ias_kt = 0.0;
    double max_flaps30_ias_kt = 0.0;
    double max_load_factor_g = 1.0;
    double min_load_factor_g = 1.0;
    double max_alpha_airborne_deg = 0.0;
    double max_alt_agl_ft = 0.0;

    int avionics_on_during_crank_events = 0;
    std::optional<double> oil_pressure_time_s;
    bool runup_mag_right_checked = false;
    bool runup_mag_left_checked = false;
    bool runup_carb_heat_checked = false;
    bool carb_heat_used_on_approach = false;
    double max_density_alt_ft = 0.0;
    bool high_da_mixture_leaned = false;
    double min_flight_mixture = 1.0;
    double min_enroute_agl_ft = 99999.0;
    double min_obstacle_clearance_ft = 99999.0;
    int airspace_bust_count = 0;
    double min_restricted_clearance_m = 999999.0;
    double max_airframe_ice_fraction = 0.0;
    double max_gross_weight_lbs = 1920.0;
    double final_fuel_imbalance_gal = 0.0;
    bool wb_within_envelope = true;

    double min_airborne_traffic_sep_nm = 999.0;
    double min_ground_traffic_sep_m = 9999.0;
    int atc_handoffs_completed = 0;

    double taxi_max_straight_kt = 0.0;
    double taxi_max_turn_kt = 0.0;
    double taxi_centerline_rms_m = 0.0;
    double taxi_centerline_max_m = 0.0;
    int taxi_samples = 0;

    double cruise_max_alt_err_ft = 0.0;
    double cruise_max_ias_err_kt = 0.0;
    double cruise_max_hdg_err_deg = 0.0;
    int cruise_samples = 0;

    std::vector<TouchdownRecord> touchdowns;
    double max_rollout_cross_m = 0.0;

    bool started_cold_and_dark = false;
    bool engine_started = false;
    bool took_off = false;
    bool landed_on_runway = false;
    bool exited_runway = false;
    bool returned_to_parking = false;
    bool shutdown_secured = false;

    // Phase 12 FCC telemetry audit counters
    int fcc_failover_events = 0;
    bool fcc_simplex_engaged = false;
    int fcc_non_finite_actuator_events = 0;

    // Phase 13 all-weather & thermal envelope audit metrics
    double max_cht_f = 0.0;
    double max_oil_temp_f = 0.0;
    double min_oat_c = 99.0;
    double max_oat_c = -99.0;
    double max_nexrad_dbz_encountered = 0.0;
    double min_surface_static_friction = 1.0;
};

struct CheckrideReport {
    bool passed = true;
    double score = 100.0;
    std::vector<CheckrideViolation> violations;
    CheckrideMetrics metrics;

    [[nodiscard]] std::string summary() const;
};

struct FccAuditSnapshot {
    bool available = false;
    std::uint8_t redundancy_mode = 0;  // 0=TRIPLEX, 1=DUPLEX, 2=SIMPLEX_MON
    std::uint8_t active_lane = 0;      // 0=A, 1=B, 2=C, 3=MON
    std::uint8_t lane_health_mask = 0x0Fu;
    std::uint8_t adahrs_health_mask = 0x07u;
};

class CheckrideExaminer {
public:
    static constexpr double VNE_KIAS = 158.0;
    static constexpr double VFE_10_KIAS = 110.0;
    static constexpr double VFE_30_KIAS = 85.0;
    static constexpr double MAX_LOAD_G = 3.80;
    static constexpr double MIN_LOAD_G = -1.52;
    static constexpr double STALL_ALPHA_DEG = 16.0;

    static constexpr double MAX_TAXI_STRAIGHT_KT = 12.0;
    static constexpr double MAX_TAXI_TURN_KT = 6.0;
    static constexpr double MAX_TAXI_CENTERLINE_RMS_M = 1.5;
    static constexpr double MAX_CRUISE_ALT_ERR_FT = 100.0;
    static constexpr double MAX_CRUISE_IAS_ERR_KT = 10.0;
    static constexpr double MAX_CRUISE_HDG_ERR_DEG = 10.0;
    static constexpr double MAX_TOUCHDOWN_SINK_FPM = 250.0;
    static constexpr double MAX_TOUCHDOWN_CROSS_M = 3.0;
    static constexpr double MAX_TOUCHDOWN_CRAB_DEG = 3.0;
    static constexpr double OIL_PRESS_TIMEOUT_S = 30.0;
    static constexpr double CHT_REDLINE_F = 500.0;
    static constexpr double OIL_TEMP_REDLINE_F = 245.0;
    static constexpr double COLD_OIL_MIN_TEMP_F = 52.0;
    static constexpr double COLD_OIL_MAX_RPM = 1500.0;
    static constexpr double COLD_OIL_MAX_PSI = 100.0;
    static constexpr double CONVECTIVE_CORE_DBZ = 50.0;

    explicit CheckrideExaminer(
        const chart::Airport& airport,
        const std::string& target_runway_id = "31",
        const std::string& parking_node_id = "PARK_1",
        std::optional<double> cruise_alt_msl_ft = std::nullopt,
        std::optional<double> cruise_ias_kt = std::nullopt,
        std::optional<double> cruise_heading_true_deg = std::nullopt,
        bool require_gate_to_gate = true,
        const chart::Airport* destination_airport = nullptr,
        const std::string& destination_runway_id = "",
        const std::string& destination_parking_id = "",
        bool require_high_da_leaning = true,
        bool emergency_mode = false,
        const std::map<std::string, chart::Airport>* alternate_airports = nullptr,
        const chart::TerrainGrid* terrain = nullptr,
        const chart::ObstacleCatalog* obstacles = nullptr,
        double ignore_initial_stall_s = 0.0,
        const chart::AirspaceCatalog* airspace = nullptr,
        const AtcEngine* atc = nullptr,
        bool enforce_airspace = false,
        bool allow_fuel_imbalance = false);

    void update(
        const SimTruthState& truth,
        const CockpitActuatorBus_t& actuators,
        double dt,
        std::optional<chart::FlightPhase> pilot_phase = std::nullopt,
        const FccAuditSnapshot* fcc_audit = nullptr,
        const FccFaultInjectionBus_t* fcc_faults = nullptr);

    [[nodiscard]] CheckrideReport snapshot() const;
    [[nodiscard]] CheckrideReport finalize();

    bool emergency_mode = false;
    bool allow_fuel_imbalance = false;
    CheckrideMetrics metrics;

private:
    [[nodiscard]] bool is_on_any_airport_surface(chart::LatLon pos) const;
    [[nodiscard]] bool is_on_emergency_field(chart::LatLon pos) const;
    void add_violation(
        chart::ViolationCode code,
        chart::ViolationSeverity severity,
        double sim_time_s,
        const std::string& message,
        double measured = 0.0,
        double limit = 0.0,
        bool once = true);

    chart::Airport airport_;
    chart::Airport dest_airport_;
    std::string target_runway_id_;
    std::string parking_node_id_;
    chart::Runway runway_;
    chart::RunwayThreshold rwy_thr_;
    chart::RunwayThreshold rwy_opp_;

    std::optional<double> cruise_alt_msl_ft_;
    std::optional<double> cruise_ias_kt_;
    std::optional<double> cruise_heading_true_deg_;
    bool require_gate_to_gate_ = true;
    bool require_high_da_leaning_ = true;
    const std::map<std::string, chart::Airport>* alternate_airports_ = nullptr;
    const chart::TerrainGrid* terrain_ = nullptr;
    const chart::ObstacleCatalog* obstacle_catalog_ = nullptr;
    double ignore_initial_stall_s_ = 0.0;
    const chart::AirspaceCatalog* airspace_ = nullptr;
    const AtcEngine* atc_ = nullptr;
    bool enforce_airspace_ = false;

    double severe_ice_s_ = 0.0;
    double taxi_route_dev_s_ = 0.0;
    std::vector<CheckrideViolation> violations_;
    std::unordered_set<chart::ViolationCode> recorded_codes_;

    bool initialized_ = false;
    bool prev_wow_ = true;
    double prev_vs_fpm_ = 0.0;
    double airborne_time_s_ = 0.0;
    std::optional<double> engine_first_run_t_;
    double taxi_sq_err_sum_ = 0.0;
    double turn_sustained_s_ = 0.0;
    std::optional<double> cruise_entered_t_;
    double stall_sustained_s_ = 0.0;
    double high_da_duration_s_ = 0.0;
    std::optional<SimTruthState> last_truth_;
    std::optional<CockpitActuatorBus_t> last_actuators_;

    double thr_e_ = 0.0;
    double thr_n_ = 0.0;
    double rwy_ue_ = 0.0;
    double rwy_un_ = 1.0;
    double rwy_re_ = 1.0;
    double rwy_rn_ = 0.0;

    std::uint8_t prev_fcc_redundancy_ = 0;
    double lane_fault_persist_s_[3]{0.0, 0.0, 0.0};
    double cht_redline_s_ = 0.0;
    double oil_temp_redline_s_ = 0.0;
    double cold_oil_abuse_s_ = 0.0;
    double convective_core_s_ = 0.0;
    double turb_va_exceed_s_ = 0.0;
};

}  // namespace leftseat::sim
