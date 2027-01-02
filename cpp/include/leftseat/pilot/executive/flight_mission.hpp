#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/tracon.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/fcc/fcc.h"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/control/ifr_procedures.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/mixture.hpp"
#include "leftseat/pilot/control/takeoff.hpp"
#include "leftseat/pilot/control/taxi.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/control/traffic_avoidance.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/executive/blackboard.hpp"
#include "leftseat/pilot/executive/bt.hpp"
#include "leftseat/pilot/executive/checklists.hpp"
#include "leftseat/pilot/executive/emergencies.hpp"
#include "leftseat/pilot/planner.hpp"
#include "leftseat/pilot/radio.hpp"

#include <cstdint>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <vector>

namespace leftseat::pilot::executive {

enum class HighDaLeanStage : std::uint8_t {
    INIT = 0,
    SPOOL_UP = 1,
    LEANING = 2,
    IDLE_RETURN = 3,
};

enum class PatternStage : std::uint8_t {
    INIT = 0,
    CROSSWIND = 1,
    DOWNWIND_CRUISE = 2,
    DOWNWIND_DESCENT = 3,
    BASE = 4,
    FINAL_AND_ROLLOUT = 5,
};

enum class XcStage : std::uint8_t {
    INIT = 0,
    CLIMB = 1,
    CRUISE = 2,
    DESCENT = 3,
};

enum class RunwayExitStage : std::uint8_t {
    INIT = 0,
    ROLL_TO_EXIT = 1,
    TAXI_TO_PARKING = 2,
    BLACKOUT_STOP = 3,
};

enum class TaxiLightsMode : std::uint8_t {
    TAXI = 0,
    LINEUP = 1,
    TAKEOFF = 2,
    OFF = 3,
};

enum class EngageOutcome : std::uint8_t {
    NOT_ENGAGED = 0,
    NOMINAL = 1,
    UPSET_RECOVERY_ARMED = 2,
};

// ---------------------------------------------------------------------------
// Standalone BT Nodes for Gate-to-Gate, Cross-Country & IFR Execution
// ---------------------------------------------------------------------------

class SyncAvionicsAndInstrumentsNode : public BTNode {
public:
    explicit SyncAvionicsAndInstrumentsNode(
        std::string name = "SyncAvionicsAndInstruments",
        StateEstimator* estimator = nullptr);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    StateEstimator* estimator_ = nullptr;
    std::optional<double> t0_;
};

class AtcTaxiClearanceNode : public BTNode {
public:
    AtcTaxiClearanceNode(
        std::string name,
        const chart::Airport& airport,
        std::string runway_end_id,
        RadioClient* radio,
        bool use_atc = false,
        double timeout_s = 12.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    const chart::Airport& airport_;
    std::string runway_end_id_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    double timeout_s_ = 12.0;
    std::optional<double> t0_;
};

class HighAltitudeTakeoffLeanNode : public BTNode {
public:
    explicit HighAltitudeTakeoffLeanNode(std::string name = "HighAltitudeTakeoffLean");

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    control::MixtureLeaningController ctrl_;
    HighDaLeanStage stage_ = HighDaLeanStage::INIT;
    std::optional<double> t0_;
};

class HoldShortClearanceNode : public BTNode {
public:
    HoldShortClearanceNode(
        std::string name,
        const chart::Airport& airport,
        std::string runway_end_id,
        RadioClient* radio,
        bool use_atc = false,
        double min_pause_s = 2.0,
        double max_wait_s = 180.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    const chart::Airport& airport_;
    std::string runway_end_id_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    double min_pause_s_ = 2.0;
    double max_wait_s_ = 180.0;
    std::optional<double> t0_;
    bool tx_sent_ = false;
    bool logged_wait_ = false;
};

enum class AssignedRoutePolicy : std::uint8_t {
    IGNORE_ASSIGNED = 0,
    HONOR_ASSIGNED = 1,
};

struct TaxiRouteEndpoints {
    std::string start_node_id;
    std::string goal_node_id;
};

class TaxiRouteNode : public BTNode {
public:
    TaxiRouteNode(
        std::string name,
        const chart::Airport& airport,
        StateEstimator& estimator,
        TaxiRouteEndpoints endpoints,
        chart::FlightPhase phase,
        chart::ChecklistRef checklist,
        std::optional<double> stop_before_m = std::nullopt,
        control::TaxiStopPolicy stop_policy = control::TaxiStopPolicy::STOP_AT_END,
        double straight_speed_kt = 7.2,
        double turn_speed_kt = 2.8,
        chart::RunwayAccess allow_runway = chart::RunwayAccess::EXCLUDE,
        TaxiLightsMode lights_mode = TaxiLightsMode::TAXI,
        RadioClient* radio = nullptr,
        AtcUsagePolicy atc_policy = AtcUsagePolicy::NONE,
        AssignedRoutePolicy assigned_route_policy = AssignedRoutePolicy::HONOR_ASSIGNED);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    std::unique_ptr<control::StanleyTaxiController> build_controller(
        const std::string& start_id,
        PilotBlackboard& bb,
        const std::vector<std::string>& pref_twys) const;

    const chart::Airport& airport_;
    StateEstimator& estimator_;
    std::string start_node_id_;
    std::string goal_node_id_;
    chart::FlightPhase phase_;
    chart::ChecklistRef checklist_;
    std::optional<double> stop_before_m_;
    control::TaxiStopPolicy stop_policy_ = control::TaxiStopPolicy::STOP_AT_END;
    double straight_speed_kt_ = 7.2;
    double turn_speed_kt_ = 2.8;
    chart::RunwayAccess allow_runway_ = chart::RunwayAccess::EXCLUDE;
    TaxiLightsMode lights_mode_ = TaxiLightsMode::TAXI;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    bool honor_assigned_route_ = true;

    std::unique_ptr<control::StanleyTaxiController> ctrl_;
    control::GroundTrafficYieldAdvisor yield_advisor_;
    std::unordered_set<std::string> blocked_taxiways_;
    bool yield_logged_ = false;
};

class TakeoffAndClimbNode : public BTNode {
public:
    TakeoffAndClimbNode(
        std::string name,
        const chart::Airport& airport,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        std::string runway_end_id = "31",
        double handoff_agl_ft = 450.0,
        double obstacle_clearance_agl_ft = 50.0);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    const chart::Airport& airport_;
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    std::string runway_end_id_ = "31";
    double handoff_agl_ft_ = 450.0;
    double obstacle_clearance_agl_ft_ = 50.0;

    std::unique_ptr<control::TakeoffController> ctrl_;
    std::optional<control::TakeoffSubphase> last_sub_;
};

class CrossCountryEnrouteNode : public BTNode {
public:
    CrossCountryEnrouteNode(
        std::string name,
        FlightPlan flight_plan,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        RadioClient* radio = nullptr,
        bool use_atc = false,
        const chart::TerrainGrid* terrain = nullptr,
        const chart::AirspaceCatalog* airspace = nullptr,
        const std::map<std::string, chart::Airport>* airports_catalog = nullptr,
        bool avoid_class_b = false);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    [[nodiscard]] std::pair<double, double> current_latlon() const noexcept;

    FlightPlan plan_;
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    const chart::TerrainGrid* terrain_ = nullptr;
    const chart::AirspaceCatalog* airspace_ = nullptr;
    std::map<std::string, chart::Airport> airports_catalog_;
    bool avoid_class_b_ = false;

    std::vector<RouteWaypoint> waypoints_;
    control::MixtureLeaningController mixture_ctrl_;
    XcStage stage_ = XcStage::INIT;
    std::size_t wp_idx_ = 0;
    double leg_start_lat_ = 0.0;
    double leg_start_lon_ = 0.0;
    bool switched_ref_ = false;
    bool inbound_called_ = false;
    bool ils_tuned_ = false;
    bool dest_baro_synced_ = false;
    bool lean_logged_ = false;
    double cruise_stable_s_ = 0.0;
    double carb_heat_timer_s_ = 0.0;
    double carb_heat_cooldown_s_ = 0.0;
    double last_dg_sync_t_ = -1000.0;
    double level_unaccel_s_ = 0.0;
    double last_taws_t_ = -1000.0;
    double cached_terr_ahead_ft_ = -9999.0;
    double last_vec_taws_t_ = -1000.0;
    double cached_vec_terr_ft_ = -9999.0;
    std::unordered_set<std::string> requested_airspace_icaos_;
    std::unordered_set<std::string> rerouted_bravo_icaos_;
    double last_airspace_check_t_ = -10.0;
    double last_airspace_cap_t_ = -1000.0;
    double cached_airspace_cap_ft_ = 1e9;
    std::optional<std::pair<bool, std::size_t>> cached_airspace_cap_key_;
    control::Far91113TrafficSupervisor traffic_supervisor_;
    bool avoid_was_active_ = false;
    std::string avoid_logged_callsign_;
    bool vector_logged_ = false;
    double last_nexrad_check_t_ = -1000.0;
    double last_nexrad_reroute_t_ = -1000.0;
};

class PatternAndLandingNode : public BTNode {
public:
    static constexpr double DOWNWIND_CROSS_M = -1150.0;
    static constexpr double BASE_ALONG_M = -2550.0;
    static constexpr double MAX_EXTEND_ALONG_M = -4600.0;
    static constexpr double BASE_ALT_AGL_FT = 465.0;

    PatternAndLandingNode(
        std::string name,
        const chart::Airport& airport,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        std::string runway_end_id = "31",
        bool start_on_downwind = false,
        RadioClient* radio = nullptr,
        bool use_atc = false);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    [[nodiscard]] std::pair<double, double> rwy_local() const noexcept;
    [[nodiscard]] chart::EnuCoord enu(double along_m, double cross_m) const noexcept;
    [[nodiscard]] double pattern_mixture(const PilotBlackboard& bb) const noexcept;

    const chart::Airport& airport_;
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    std::string runway_end_id_;
    bool start_on_downwind_ = false;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    const chart::Runway& runway_;
    const chart::RunwayThreshold& thr_;
    const chart::RunwayThreshold& opp_;
    double pat_side_ = -1.0;
    double downwind_cross_m_ = DOWNWIND_CROSS_M;
    chart::LateralDirection pat_dir_ = chart::LateralDirection::LEFT;

    PatternStage stage_ = PatternStage::INIT;
    double xwind_along_m_ = 1300.0;
    double base_along_m_ = BASE_ALONG_M;
    std::unique_ptr<control::ApproachAndLandingController> approach_;
    double cruise_stable_s_ = 0.0;
    double level_unaccel_s_ = 0.0;
    bool downwind_dg_synced_ = false;
    bool downwind_reported_ = false;
    bool final_reported_ = false;
    bool spacing_extended_ = false;
};

class RunwayExitAndTaxiToParkingNode : public BTNode {
public:
    RunwayExitAndTaxiToParkingNode(
        std::string name,
        const chart::Airport& airport,
        StateEstimator& estimator,
        std::string runway_end_id = "31",
        std::string parking_node_id = "PARK_1",
        RadioClient* radio = nullptr,
        bool use_atc = false);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    [[nodiscard]] std::string select_runway_exit(double along_m) const;
    void start_taxi_to_parking(PilotBlackboard& bb);

    const chart::Airport& airport_;
    StateEstimator& estimator_;
    std::string runway_end_id_;
    std::string parking_node_id_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    const chart::Runway& runway_;
    const chart::RunwayThreshold& thr_;

    RunwayExitStage stage_ = RunwayExitStage::INIT;
    std::unique_ptr<control::StanleyTaxiController> runway_ctrl_;
    std::unique_ptr<control::StanleyTaxiController> taxi_ctrl_;
    std::string exit_node_id_ = "RWY_EXIT_MID";
    bool clear_reported_ = false;
    double blackout_stop_s_ = 0.0;
    control::GroundTrafficYieldAdvisor yield_advisor_;
    bool arrival_route_applied_ = false;
    std::unordered_set<std::string> blocked_taxiways_;
};

class VectoredIlsApproachNode : public BTNode {
public:
    VectoredIlsApproachNode(
        std::string name,
        const chart::Airport& airport,
        std::string runway_end_id,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        RadioClient* radio = nullptr,
        bool use_atc = false);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    const chart::Airport& airport_;
    std::string runway_end_id_;
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;

    std::unique_ptr<control::IlsApproachController> ctrl_;
    bool final_called_ = false;
};

class InstrumentApproachAndHoldNode : public BTNode {
public:
    InstrumentApproachAndHoldNode(
        std::string name,
        const chart::Airport& airport,
        const chart::InstrumentApproachProcedure& procedure,
        StateEstimator& estimator,
        control::TECSController& tecs,
        control::L1LateralController& lateral,
        RadioClient* radio = nullptr,
        bool use_atc = false,
        int hold_at_iaf_circuits = 0,
        int missed_hold_circuits = 1);

    Status tick(PilotBlackboard& bb) override;
    void reset() override;

private:
    const chart::Airport& airport_;
    chart::InstrumentApproachProcedure procedure_;
    StateEstimator& estimator_;
    control::TECSController& tecs_;
    control::L1LateralController& lateral_;
    RadioClient* radio_ = nullptr;
    bool use_atc_ = false;
    int hold_at_iaf_circuits_ = 0;
    int missed_hold_circuits_ = 1;

    std::unique_ptr<control::InstrumentProcedureController> ctrl_;
    bool approach_requested_ = false;
    bool missed_reported_ = false;
    bool gps_lost_logged_ = false;
    bool downgrade_logged_ = false;
    int hold_reported_circuits_ = 0;
    bool baro_synced_ = false;
    bool cold_corr_logged_ = false;
};

struct GateToGateEndpoints {
    std::string parking_node_id = "PARK_1";
    std::string runup_node_id = "RUNUP_31";
    std::string hold_short_node_id = "HOLD_31";
    std::string lineup_node_id = "RWY_31_LINEUP";
    std::string runway_end_id = "31";
};

[[nodiscard]] BTNodePtr build_phase2_flight_mission_tree(
    const chart::Airport& airport,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const GateToGateEndpoints& endpoints = {},
    double mission_timeout_s = 1200.0,
    const FlightPlan* flight_plan = nullptr,
    RadioClient* radio = nullptr,
    bool use_atc = false,
    double obstacle_clearance_agl_ft = 50.0,
    const chart::TerrainGrid* terrain = nullptr,
    const chart::AirspaceCatalog* airspace = nullptr,
    const std::map<std::string, chart::Airport>* airports_catalog = nullptr,
    bool avoid_class_b = false,
    const chart::InstrumentApproachProcedure* approach_procedure = nullptr,
    int hold_at_iaf_circuits = 0);

// ---------------------------------------------------------------------------
// FCC & Pilot Telemetry Contracts (Pilot -> LSFB Binary Frame / UI / Replay)
// ---------------------------------------------------------------------------

struct FccTelemetryState_t {
    std::uint8_t fcc_redundancy_mode = 0;   // 0=TRIPLEX, 1=DUPLEX, 2=SIMPLEX_MON
    std::uint8_t active_lane = 0;           // 0=A, 1=B, 2=C, 3=MON
    std::uint8_t lane_health_mask = 0x0Fu;  // bits 0..2=A/B/C, bit3=MON
    std::uint8_t adahrs_health_mask = 0x07u;
    std::uint8_t adahrs_ssm_packed = 0u;
    std::uint8_t gfc_lat_mode = 0;
    std::uint8_t gfc_vert_mode = 0;
    std::uint8_t gfc_lat_armed = 0;
    std::uint8_t gfc_vert_armed = 0;
    float fd_pitch_deg = 0.0f;
    float fd_roll_deg = 0.0f;
    std::uint8_t fd_active = 0;
    bool esp_currently_intervening = false;
};

struct PilotMindTelemetry {
    chart::FlightPhase phase = chart::FlightPhase::ColdAndDark;
    chart::ChecklistRef active_checklist{chart::ChecklistId::COLD_AND_DARK_STARTUP, {}};
    std::string active_node;
    chart::MissionOutcome outcome = chart::MissionOutcome::IN_PROGRESS;
    chart::AbortReason abort_reason = chart::AbortReason::NONE;
    std::vector<std::string> bt_active_path;
    std::uint16_t bt_seq = 1;
    std::uint16_t taxi_seq = 1;
    std::uint32_t pilot_flags_lo = 0;
    std::uint32_t pilot_flags_hi = 0;
    std::uint8_t tracon_sector_enum = 0;
    std::string departure_icao;
    std::string destination_icao;
    std::string diversion_icao;
    std::string destination_runway_id;
    std::string diversion_runway_id;
    chart::LsfbPathsAndStrings paths_and_strings;
    EstimatedState estimated_state;
    FccTelemetryState_t fcc_telemetry;
};

struct PilotStepOutput {
    CockpitActuatorBus_t actuators{};
    bool complete = false;
    std::optional<chart::RadioMessage> radio_tx;
    std::vector<chart::RadioMessage> outgoing_radio_messages;
    FccTelemetryState_t fcc_state;
    PilotMindTelemetry telemetry;
};

// ---------------------------------------------------------------------------
// Top-Level Zero-Cheat 60 Hz GateToGatePilot
// ---------------------------------------------------------------------------

struct PilotConfig {
    chart::Airport airport;
    std::string parking_node_id = "PARK_1";
    std::optional<std::string> runup_node_id;
    std::optional<std::string> hold_short_node_id;
    std::optional<std::string> lineup_node_id;
    std::optional<std::string> runway_end_id;
    double pattern_alt_agl_ft = 1000.0;
    double cruise_ias_kt = 90.0;
    double mission_timeout_s = 1200.0;
    int max_go_arounds = 2;
    std::optional<chart::Airport> destination_airport;
    std::optional<std::string> destination_runway_id;
    std::string destination_parking_id = "PARK_1";
    std::optional<double> cruise_alt_msl_ft;
    const chart::TerrainGrid* terrain = nullptr;
    const chart::ObstacleCatalog* obstacles = nullptr;
    bool use_atc = false;
    std::string callsign = "N172LS";
    std::optional<std::map<std::string, chart::Airport>> airports_catalog;
    bool enable_emergencies = true;
    bool start_airborne = false;
    bool force_ils_approach = false;
    bool stop_after_diversion_landing = true;
    std::optional<chart::AirspaceCatalog> airspace;
    std::optional<chart::ProcedureCatalog> procedures;
    std::optional<std::string> approach_procedure_id;
    bool avoid_class_b = false;
    chart::PatternEntryMode pattern_entry_mode = chart::PatternEntryMode::AUTO;
    int hold_at_iaf_circuits = 0;
    chart::WeightAndBalanceConfig weight_balance{};
    double initial_fuel_left_gal = 20.0;
    double initial_fuel_right_gal = 20.0;
    chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::AUTO;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    bool enforce_wb_gate = true;
    double wind_east_mps = 0.0;
    double wind_north_mps = 0.0;
    std::string scenario_id;
};

class GateToGatePilot {
public:
    explicit GateToGatePilot(PilotConfig config);

    [[nodiscard]] PilotStepOutput step(
        const AvionicsSensorInput& sensors,
        double dt,
        const FccFaultInjectionBus_t* fcc_faults = nullptr,
        chart::ControlMode control_mode = chart::ControlMode::AUTONOMOUS,
        chart::EspPolicy esp_policy = chart::EspPolicy::ENABLED);

    EstimatedState step_manual_shadow(
        const AvionicsSensorInput& sensors,
        const CockpitActuatorBus_t& manual_actuators,
        double dt,
        const FccFaultInjectionBus_t* fcc_faults = nullptr,
        chart::EspPolicy esp_policy = chart::EspPolicy::ENABLED);

    EngageOutcome engage_from_manual(
        const AvionicsSensorInput& sensors,
        const CockpitActuatorBus_t& current_actuators);

    void reset_fcc_faults() noexcept;

    [[nodiscard]] bool unusual_attitude_recovery_active() const noexcept {
        return ua_recovery_active_;
    }
    [[nodiscard]] std::vector<std::string> active_bt_path() const;
    [[nodiscard]] FccTelemetryState_t fcc_telemetry(
        chart::ControlMode control_mode = chart::ControlMode::AUTONOMOUS) const noexcept;
    [[nodiscard]] PilotMindTelemetry mind_telemetry(
        chart::ControlMode control_mode = chart::ControlMode::AUTONOMOUS) const;

    [[nodiscard]] const PilotBlackboard& blackboard() const noexcept { return bb_; }
    [[nodiscard]] PilotBlackboard& mutable_blackboard() noexcept { return bb_; }
    [[nodiscard]] const StateEstimator& estimator() const noexcept { return estimator_; }
    [[nodiscard]] const RadioClient& radio() const noexcept { return radio_; }
    [[nodiscard]] const FlightPlan& flight_plan() const noexcept { return flight_plan_; }
    [[nodiscard]] const FccState_t& fcc_state() const noexcept { return fcc_; }
    [[nodiscard]] Status last_status() const noexcept { return last_status_; }
    [[nodiscard]] std::uint16_t bt_seq() const noexcept { return bt_seq_; }
    [[nodiscard]] std::uint16_t taxi_seq() const noexcept { return taxi_seq_; }

    // Public catalogs / supervisors matching Python attributes
    chart::Airport airport;
    chart::Airport destination_airport;
    const chart::TerrainGrid* terrain = nullptr;
    const chart::ObstacleCatalog* obstacles = nullptr;
    std::map<std::string, chart::Airport> airports_catalog;
    std::optional<chart::AirspaceCatalog> airspace;
    std::optional<chart::ProcedureCatalog> procedures;
    std::optional<chart::InstrumentApproachProcedure> approach_procedure;
    chart::TraconSectorCatalog tracon;
    chart::WeightAndBalanceConfig weight_balance;
    bool enable_emergencies = true;
    bool start_airborne = false;
    bool stop_after_diversion_landing = true;
    bool avoid_class_b = false;
    chart::PatternEntryMode pattern_entry_mode = chart::PatternEntryMode::AUTO;
    int hold_at_iaf_circuits = 0;
    bool use_atc = false;
    chart::FieldOpsMode field_ops_mode = chart::FieldOpsMode::NORMAL;
    double departure_obstacle_clearance_agl_ft = 50.0;
    std::string scenario_id;

private:
    void trigger_weather_diversion(
        const EstimatedState& est,
        chart::DiversionReason reason,
        bool exclude_dest,
        const std::unordered_set<std::string>& extra_exclude = {});

    void trigger_nearest_runway_diversion(
        const EstimatedState& est, chart::DiversionReason reason);

    void trigger_warm_valley_diversion(
        const EstimatedState& est, const chart::Airport& warm_ap);

    void trigger_wind_diversion(
        const EstimatedState& est,
        const AvionicsSensorInput& sensors,
        chart::DiversionReason reason);

    void update_emergency_monitors(
        const AvionicsSensorInput& sensors, EstimatedState& est, double dt);

    [[nodiscard]] BTNodePtr build_airborne_mission_tree();

    bool step_unusual_attitude_recovery(
        const EstimatedState& est, PilotControlState& act, double dt);

    void step_tracon_comms(
        const EstimatedState& est, const AvionicsSensorInput& sensors);

    void update_sequence_counters(const std::vector<std::string>& path);

    std::string dst_rwy_id_;
    std::string destination_parking_id_;
    double effective_timeout_s_ = 1200.0;
    double initial_fuel_left_gal_ = 20.0;
    double initial_fuel_right_gal_ = 20.0;
    bool enforce_wb_gate_ = true;
    bool wb_preflight_checked_ = false;
    double last_wb_sync_t_ = -10.0;
    chart::WeightAndBalanceReport wb_report_{};
    double diversion_heading_true_deg_ = 0.0;

    FlightPlan flight_plan_;
    StateEstimator estimator_;
    control::TECSController tecs_;
    control::L1LateralController lateral_;
    RadioClient radio_;
    GlideFootprintSolver glide_solver_;

    FccState_t fcc_{};
    AdahrsVoterState_t shadow_voter_{};

    AlternatorFailureSupervisor alt_supervisor_;
    AirborneCarbIceSupervisor carb_ice_supervisor_;
    FuelBalanceSupervisor fuel_balance_supervisor_;
    AirframeIcingSupervisor airframe_icing_supervisor_;
    MountainDowndraftSupervisor mountain_downdraft_supervisor_;
    ThermalManagementSupervisor thermal_supervisor_;
    ConvectiveWeatherSupervisor convective_supervisor_;
    std::map<std::string, FisbMetar> observed_metars_;

    BTNodePtr active_emergency_node_;
    BTNodePtr suspended_emergency_node_;
    std::optional<chart::Airport> pre_engine_out_airport_;
    std::unordered_set<std::string> excluded_diversion_icaos_;
    double alt_below_min_s_ = 0.0;
    bool has_been_airborne_ = false;
    bool force_ils_approach_ = false;
    double engine_fail_s_ = 0.0;
    double imc_detect_s_ = 0.0;
    bool auto_pitot_heat_ = false;
    bool pitot_fault_logged_ = false;
    bool static_fault_logged_ = false;
    bool vac_fault_logged_ = false;
    double low_oil_s_ = 0.0;
    double flaps_stuck_s_ = 0.0;
    double flaps_track_ok_s_ = 0.0;
    std::optional<double> prev_flaps_pos_deg_;
    double blackout_s_ = 0.0;
    double auto_stall_s_ = 0.0;
    double dg_steady_s_ = 0.0;
    double dg_sync_cooldown_s_ = 0.0;
    bool dg_sync_pulse_active_ = false;

    bool ff_requested_ = false;
    std::uint16_t squawk_readback_code_ = 1200;
    std::pair<std::optional<double>, std::optional<double>> last_vector_readback_key_{};

    bool ua_recovery_active_ = false;
    double ua_stable_s_ = 0.0;
    double ua_elapsed_s_ = 0.0;
    std::optional<chart::FlightPhase> ua_pre_phase_;

    PilotBlackboard bb_;
    BTNodePtr tree_;
    Status last_status_ = Status::RUNNING;

    std::uint16_t bt_seq_ = 1;
    std::uint16_t taxi_seq_ = 1;
    std::string prev_bt_signature_;
    std::vector<std::string> prev_active_taxi_;
    std::vector<std::string> prev_assigned_taxi_;
};

}  // namespace leftseat::pilot::executive
