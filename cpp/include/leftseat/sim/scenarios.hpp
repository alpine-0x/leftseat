#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/examiner.hpp"
#include "leftseat/sim/simulation.hpp"
#include "leftseat/sim/truth.hpp"
#include "leftseat/sim/world.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::sim {

struct AirbornePresetSpec {
    std::string airport_icao;
    std::string runway_id;
    std::optional<double> along_m;
    std::optional<double> cross_m;
    std::optional<double> lat_deg;
    std::optional<double> lon_deg;
    std::optional<double> alt_msl_ft;
    double ias_kt = 88.0;
    std::optional<double> heading_true_deg;
    double pitch_deg = 1.0;
    double roll_deg = 0.0;
    double flaps_deg = 0.0;
    double throttle = 0.68;
    double ignore_initial_stall_s = 0.0;
};

struct TimedTriggerSpec {
    std::string type;  // "sim_time_s", "alt_agl_ft", "phase", "dist_to_dest_m", "diversion_final_m"
    double value = 0.0;
    std::string phase_value;
    std::string chaos;
    std::string secondary_chaos;
    std::optional<int> adahrs_inject_nan_channel;
};

struct ScenarioSpec {
    std::uint16_t index = 0;
    std::string id;
    std::string name;
    std::string description;
    std::string departure_icao;
    std::string destination_icao;
    std::string departure_runway;
    std::string destination_runway;
    bool start_airborne = false;
    bool force_ils_approach = false;
    std::optional<double> cruise_alt_msl_ft;
    double crosswind_kt = 0.0;
    double gust_kt = 0.0;
    double oat_c = 15.0;
    bool spawn_pattern_traffic = true;
    std::uint64_t seed = 42;
    std::string category = "Nominal";
    double turbulence_intensity = 0.0;
    std::optional<FaultConfig> initial_faults;
    std::string weather_profile;
    std::optional<AirbornePresetSpec> airborne_preset;
    std::optional<TimedTriggerSpec> timed_trigger;
    bool emergency_mode = false;
    std::string approach_procedure_id;
    bool avoid_class_b = false;
    bool deny_bravo_transition = false;
    std::string pattern_entry_mode = "AUTO";
    int hold_at_iaf_circuits = 0;
    bool enforce_airspace = false;
    std::optional<chart::WeightAndBalanceConfig> weight_balance;
    std::optional<double> initial_fuel_left_gal;
    std::optional<double> initial_fuel_right_gal;
    std::string field_ops_mode = "AUTO";
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    std::optional<double> wind_from_true_deg;
    double wind_speed_kt = 0.0;
    bool allow_fuel_imbalance = false;
    std::vector<std::string> assigned_departure_taxiways;
    std::vector<std::string> assigned_arrival_taxiways;
    bool radar_vectors_arrival = false;
    std::string traffic_profile;
};

struct CuratedReplaySpec {
    std::uint16_t index = 0;
    std::string id;
    std::string title;
    std::string subtitle;
    std::string description;
    std::string category;
    float sample_hz = 2.0f;
    std::string base_scenario_id;
    double max_sim_seconds = 1200.0;
    std::string expected_outcome;
    bool require_gate_to_gate = false;
    bool require_high_da_leaning = false;
    double wind_speed_kt = 0.0;
    double crosswind_kt = 0.0;
    double gust_kt = 0.0;
    double oat_c = 15.0;
    std::optional<double> altimeter_inhg;
    std::uint64_t seed = 42;
};

enum class ChaosFaultId : std::uint8_t {
    CARB_ICE                 = 0,
    BLOCK_PITOT              = 1,
    FAIL_VACUUM              = 2,
    FAIL_ALTERNATOR          = 3,
    KILL_ENGINE              = 4,
    COASTAL_FOG              = 5,
    RUNWAY_INCURSION         = 6,
    BLOCK_STATIC             = 7,
    FAIL_OIL_PUMP            = 8,
    JAM_FLAPS                = 9,
    MICROBURST               = 10,
    CROSSWIND_GALE           = 11,
    FAIL_GPS                 = 12,
    DEGRADE_WAAS             = 13,
    DENY_BRAVO               = 14,
    AIRFRAME_ICE             = 15,
    FUEL_LEAK_LEFT           = 16,
    WET_RUNWAY               = 17,
    ENROUTE_TRAFFIC_CONFLICT = 18,
    ATC_RADAR_VECTOR         = 19,
    GROUND_TAXI_CONFLICT     = 20,
    FAULT_FCC_LANE_A         = 21,
    FAULT_FCC_LANE_B         = 22,
    FAULT_FCC_LANE_C         = 23,
    THUNDERSTORM_CELL        = 24,
    FREEZING_RAIN            = 25,
    BLIZZARD_SNOW_RUNWAY     = 26,
    EXTREME_HEATWAVE         = 27,
    ARCTIC_DEEP_FREEZE       = 28,
};

void apply_scenario_weather_profile(
    WorldModel& world,
    const ScenarioSpec& spec,
    const WindModel& wind,
    const chart::Airport& dep_ap,
    const chart::Airport& dst_ap);

[[nodiscard]] const std::vector<ScenarioSpec>& all_live_scenarios();
[[nodiscard]] const ScenarioSpec* find_live_scenario(const std::string& scenario_id);
[[nodiscard]] const ScenarioSpec* find_live_scenario_by_index(std::uint16_t idx);

[[nodiscard]] const std::vector<CuratedReplaySpec>& all_curated_replays();
[[nodiscard]] const CuratedReplaySpec* find_curated_replay(const std::string& replay_id);

[[nodiscard]] const std::vector<std::string>& all_chaos_trigger_names();
[[nodiscard]] std::optional<ChaosFaultId> chaos_id_from_name(const std::string& name);
[[nodiscard]] const char* chaos_name_from_id(std::uint8_t chaos_id) noexcept;

// Zero-Cheat Pilot/FCC Telemetry Snapshot returned by generic pilot callback to SimSession
struct PilotSessionTelemetry {
    std::string phase = "ColdAndDark";
    std::uint8_t phase_enum = 0;
    std::string active_checklist;
    std::string active_node;
    std::vector<std::string> bt_active_path;
    std::string outcome;
    std::string abort_reason;
    std::string active_waypoint;
    std::string departure_icao;
    std::string destination_icao;
    std::string destination_runway_id;
    std::string diversion_airport_icao;
    std::string diversion_runway_id;
    std::string emergency_landing_site_id;
    std::string active_procedure_id;
    std::string holding_fix;
    std::string holding_entry_type;
    std::string active_tracon_sector;
    std::string traffic_threat_callsign;
    std::vector<std::string> assigned_taxi_route;
    std::vector<std::string> active_taxi_route;
    std::vector<chart::LatLon> glide_footprint_ring;
    std::vector<chart::RadioLogEntry> radio_log;
    std::vector<std::string> events;

    double cruise_alt_msl_ft = 3500.0;
    double cruise_ias_kt = 92.0;
    chart::LswbFlightPlan flight_plan{};
    const chart::InstrumentApproachProcedure* approach_procedure = nullptr;

    // Voter & estimator outputs
    float raw_pitot_ias_kt = 0.0f;
    float aero_ias_kt = 0.0f;
    float gps_wind_ias_kt = 0.0f;
    float est_ias_kt = 0.0f;
    float est_pitch_deg = 0.0f;
    float est_roll_deg = 0.0f;
    float est_heading_true_deg = 0.0f;
    float est_alt_msl_ft = 0.0f;
    float est_vsi_fpm = 0.0f;
    float nav_cdi_dots = 0.0f;
    float nav_gp_dots = 0.0f;
    float traffic_cpa_nm = -1.0f;
    float traffic_cpa_time_s = -1.0f;
    float vector_heading_mag_deg = -1.0f;
    float vector_alt_msl_ft = -1.0f;

    std::uint32_t pilot_flags_lo = 0u;
    std::uint32_t pilot_flags_hi = 0u;

    // FCC & ADAHRS DAL-A hardware status
    std::uint8_t fcc_redundancy_mode = 0u;
    std::uint8_t active_lane = 0u;
    std::uint8_t lane_health_mask = 0x0Fu;
    std::uint8_t adahrs_health_mask = 0x07u;
    std::uint8_t adahrs_ssm_packed = 0u;
    std::uint8_t gfc_lat_mode = 0u;
    std::uint8_t gfc_vert_mode = 0u;
    std::uint8_t gfc_lat_armed = 0u;
    std::uint8_t gfc_vert_armed = 0u;
    float fd_pitch_deg = 0.0f;
    float fd_roll_deg = 0.0f;
    bool fd_active = false;
    bool esp_currently_intervening = false;
    bool done = false;
};

struct PilotStepOutput {
    CockpitActuatorBus_t actuators{};
    std::optional<chart::RadioMessage> radio_tx;
    PilotSessionTelemetry telemetry{};
};

struct PilotSessionAdapter {
    // Called when scenario loads or resets
    std::function<void(
        const ScenarioSpec& spec,
        const WorldModel& world,
        const InstrumentOutput& initial_sensors)>
        on_load_scenario;

    // Called each 60 Hz autonomous pilot cycle (strict zero-cheat boundary)
    std::function<PilotStepOutput(
        const InstrumentOutput& sensors,
        const FccFaultInjectionBus_t& fcc_faults,
        double dt)>
        step_autonomous;

    // Called each 60 Hz manual cycle (for estimator shadow + DAL-A actuator safety interlocks + ESP)
    std::function<PilotStepOutput(
        const InstrumentOutput& sensors,
        const CockpitActuatorBus_t& manual_input,
        const FccFaultInjectionBus_t& fcc_faults,
        bool esp_enabled,
        double dt)>
        step_manual;

    // Called on MANUAL -> AUTONOMOUS transition (returns true if UA recovery armed)
    std::function<bool(
        const InstrumentOutput& sensors,
        const CockpitActuatorBus_t& last_manual)>
        engage_from_manual;

    // Called on clear_faults / scenario reset to clear FCC latches & voter
    std::function<void()> reset_fcc_latches;

    // Optional notifications for pilot state sync on chaos events
    std::function<void(const std::string& icao)> on_bravo_denied;
    std::function<void()> on_bravo_cleared;
    std::function<void(chart::SurfaceContamination contam)> on_surface_contamination;
    std::function<void()> on_clear_radar_vector;
};

class SimSession {
public:
    explicit SimSession(
        const std::string& initial_scenario = "airborne_bay_cruise",
        PilotSessionAdapter adapter = {},
        const std::filesystem::path& data_dir = {},
        const std::filesystem::path& aircraft_root_dir = {});

    void set_pilot_adapter(PilotSessionAdapter adapter);

    bool load_scenario(const std::string& scenario_id);
    bool load_scenario_by_index(std::uint16_t scenario_index);

    double set_time_warp(double factor);
    bool set_paused(bool paused);
    bool set_esp_enabled(bool enabled);
    bool set_control_mode(const std::string& mode);

    bool inject_chaos(const std::string& chaos_type);
    bool inject_chaos_id(std::uint8_t chaos_id);
    void inject_fcc_fault(std::uint8_t lane, std::uint8_t mode, float param = 0.0f);
    void clear_faults();

    bool apply_lscb(const std::uint8_t raw_64[64]);
    bool apply_lscb(const LscbCommand_t& cmd);

    void step_once(bool force = false);
    void step_n(int count, bool force = false);

    [[nodiscard]] std::vector<std::uint8_t> build_lsfb_frame(
        bool force_full_tlv = false, bool replay_mode = false);

    [[nodiscard]] std::vector<std::uint8_t> build_lswb_world(
        bool include_scenarios = false);

    [[nodiscard]] const std::string& scenario_id() const noexcept { return scenario_id_; }
    [[nodiscard]] std::uint16_t scenario_index() const noexcept { return scenario_index_; }
    [[nodiscard]] const std::string& control_mode() const noexcept { return control_mode_; }
    [[nodiscard]] double time_warp() const noexcept { return time_warp_; }
    [[nodiscard]] bool paused() const noexcept { return paused_; }
    [[nodiscard]] bool esp_enabled() const noexcept { return esp_enabled_; }
    [[nodiscard]] std::uint32_t active_faults_mask() const noexcept;

    [[nodiscard]] const WorldModel& world() const noexcept { return *world_; }
    [[nodiscard]] WorldModel& world_mut() noexcept { return *world_; }
    [[nodiscard]] const AtcEngine& atc() const noexcept { return *atc_; }
    [[nodiscard]] const C172PSimulation& sim() const noexcept { return *sim_; }
    [[nodiscard]] C172PSimulation& sim_mut() noexcept { return *sim_; }
    [[nodiscard]] const CheckrideExaminer& examiner() const noexcept { return *examiner_; }
    [[nodiscard]] CheckrideExaminer& examiner_mut() noexcept { return *examiner_; }
    [[nodiscard]] const PilotSessionTelemetry& last_pilot_telemetry() const noexcept {
        return last_pilot_;
    }

private:
    bool inject_chaos_locked(const std::string& chaos_type);
    void clear_faults_locked();
    void evaluate_timed_trigger();
    void update_sequences();

    mutable std::mutex mutex_;
    std::filesystem::path data_dir_;
    std::filesystem::path aircraft_root_dir_;
    PilotSessionAdapter adapter_;

    std::string scenario_id_ = "airborne_bay_cruise";
    std::uint16_t scenario_index_ = 0;
    std::string control_mode_ = "AUTONOMOUS";
    double time_warp_ = 1.0;
    bool paused_ = false;
    bool esp_enabled_ = true;

    std::vector<std::string> server_events_;
    bool chaos_fog_active_ = false;
    bool chaos_microburst_active_ = false;
    bool chaos_crosswind_gale_active_ = false;
    bool chaos_thunderstorm_active_ = false;
    bool chaos_freezing_rain_active_ = false;
    bool chaos_blizzard_active_ = false;
    bool chaos_heatwave_active_ = false;
    bool chaos_arctic_freeze_active_ = false;
    bool timed_trigger_fired_ = false;
    WindModel base_wind_;
    double base_oat_c_ = 15.0;
    double base_dewpoint_c_ = 8.0;
    double base_turbulence_ = 0.0;
    chart::SurfaceContamination base_surface_contam_ = chart::SurfaceContamination::DRY;
    VerticalAtmosphereProfile base_vertical_profile_;
    std::unordered_map<std::string, chart::SurfaceContamination> base_surface_overrides_;

    std::unique_ptr<WorldModel> world_;
    std::unique_ptr<AtcEngine> atc_;
    std::unique_ptr<C172PSimulation> sim_;
    std::unique_ptr<CheckrideExaminer> examiner_;

    CockpitActuatorBus_t manual_actuators_{};
    PilotSessionTelemetry last_pilot_{};
    std::vector<std::uint8_t> cached_lswb_;

    std::uint16_t world_seq_ = 1;
    std::uint16_t bt_seq_ = 1;
    std::uint16_t taxi_seq_ = 1;
    std::vector<std::string> prev_bt_path_;
    std::vector<std::string> prev_assigned_taxi_;
    std::vector<std::string> prev_active_taxi_;
    std::string prev_phase_;
    std::string prev_outcome_;
};

}  // namespace leftseat::sim
