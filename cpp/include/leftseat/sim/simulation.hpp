#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/fcc_fault_bus.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/electrical.hpp"
#include "leftseat/sim/engine_o320.hpp"
#include "leftseat/sim/examiner.hpp"
#include "leftseat/sim/instruments.hpp"
#include "leftseat/sim/jsbsim_bridge.hpp"
#include "leftseat/sim/truth.hpp"
#include "leftseat/sim/world.hpp"

#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::sim {

struct SimulationRunResult {
    double sim_time_s = 0.0;
    double wall_time_s = 0.0;
    double realtime_factor = 0.0;
    int steps = 0;
    SimTruthState truth;
    InstrumentOutput sensors;
};

struct PilotStepResult {
    CockpitActuatorBus_t actuators{};
    std::optional<chart::RadioMessage> radio_tx;
    chart::FlightPhase pilot_phase = chart::FlightPhase::ColdAndDark;
    FccAuditSnapshot fcc_audit{};
    bool done = false;
};

struct SimulationConfig {
    const EnvironmentState* env = nullptr;
    const FaultConfig* faults = nullptr;
    std::uint64_t seed = 42;
    double noise_scale = 1.0;
    bool warm_start = false;
    FuelTankPair fuel{20.0, 20.0};
    WorldModel* world = nullptr;
    std::string parking_node_id{};
    std::optional<chart::LatLon> pos = std::nullopt;
    std::optional<double> heading_true_deg = std::nullopt;
    AtcEngine* atc = nullptr;
    TrafficManager* traffic = nullptr;
    const chart::WeightAndBalanceConfig* weight_balance = nullptr;
    std::filesystem::path aircraft_root_dir{};
};

struct PhysicsStepOptions {
    bool update_world_wind = true;
    bool update_instruments = true;
    std::optional<double> instrument_dt = std::nullopt;
    bool clamp_actuators = true;
    bool read_full_truth = true;
};

class C172PSimulation {
public:
    static constexpr int PHYSICS_HZ = 120;
    static constexpr int PILOT_HZ = 60;
    static constexpr int SUBSTEPS_PER_PILOT_TICK = PHYSICS_HZ / PILOT_HZ;  // 2

    using PilotStepFn = std::function<PilotStepResult(
        const InstrumentOutput& sensors,
        const FccFaultInjectionBus_t& fcc_faults,
        double dt)>;

    explicit C172PSimulation(const SimulationConfig& cfg = {});

    InstrumentOutput reset(const ParkedInitSpec& spec = {});
    InstrumentOutput reset_parked(const ParkedInitSpec& spec = {}) { return reset(spec); }

    InstrumentOutput reset_airborne(const AirborneInitSpec& spec = {});

    InstrumentOutput step_physics(
        const CockpitActuatorBus_t* actuators = nullptr,
        const std::optional<chart::RadioMessage>& radio_tx = std::nullopt,
        const PhysicsStepOptions& opts = {});

    InstrumentOutput step_pilot_tick(
        const CockpitActuatorBus_t& actuators,
        const std::optional<chart::RadioMessage>& radio_tx = std::nullopt,
        CheckrideExaminer* examiner = nullptr,
        std::optional<chart::FlightPhase> pilot_phase = std::nullopt,
        const FccAuditSnapshot* fcc_audit = nullptr);

    SimulationRunResult run_headless(
        const PilotStepFn& pilot_step_fn,
        double max_sim_seconds = 240.0,
        CheckrideExaminer* examiner = nullptr);

    void invalidate_metar_cache() {
        metar_cached_.reset();
        metar_cache_t_ = -10.0;
        regional_metars_cached_.clear();
        regional_metars_cache_t_ = -20.0;
        nexrad_cached_.clear();
        nexrad_cache_t_ = -20.0;
        if (sensors_.avionics_powered) {
            sensors_.fisb_metar = current_metar();
            sensors_.fisb_regional_metars = current_regional_metars();
            sensors_.fisb_nexrad_cells = current_nexrad();
        }
    }

    [[nodiscard]] double physics_dt() const noexcept { return physics_dt_; }
    [[nodiscard]] double pilot_dt() const noexcept { return pilot_dt_; }
    [[nodiscard]] const SimTruthState& truth() const noexcept { return truth_; }
    [[nodiscard]] SimTruthState& truth_mut() noexcept { return truth_; }
    [[nodiscard]] const InstrumentOutput& sensors() const noexcept { return sensors_; }
    [[nodiscard]] const CockpitActuatorBus_t& actuators() const noexcept { return actuators_; }
    [[nodiscard]] const EnvironmentState& env() const noexcept { return env_; }
    [[nodiscard]] EnvironmentState& env_mut() noexcept { return env_; }
    [[nodiscard]] const FaultConfig& faults() const noexcept { return faults_; }
    [[nodiscard]] FaultConfig& faults_mut() noexcept { return faults_; }
    [[nodiscard]] double airframe_ice_fraction() const noexcept { return airframe_ice_fraction_; }
    void set_airframe_ice_fraction(double v) noexcept;
    [[nodiscard]] const LycomingO320Engine& engine() const noexcept { return engine_; }
    [[nodiscard]] LycomingO320Engine& engine_mut() noexcept { return engine_; }
    [[nodiscard]] const ElectricalSystem& electrical() const noexcept { return electrical_; }
    [[nodiscard]] const chart::WeightAndBalanceConfig& weight_balance() const noexcept {
        return weight_balance_;
    }

    std::vector<LsfbAdsbEntry_t> adsb_targets;

private:
    std::optional<FisbMetar> current_metar();
    const std::vector<FisbMetar>& current_regional_metars();
    const std::vector<FisbNexradCell>& current_nexrad();
    void step_atc_and_nav(
        double dt,
        bool avionics_powered,
        std::vector<LsfbAdsbEntry_t>& out_adsb,
        std::vector<chart::RadioMessage>& out_radio_rx,
        NavAidInputs& out_nav);
    [[nodiscard]] std::optional<double> effective_trim_override();
    void step_airframe_icing(double dt) noexcept;
    void sync_subsystem_truth();
    [[nodiscard]] double weight_scale_factor() const noexcept;

    double physics_dt_ = 1.0 / PHYSICS_HZ;
    double pilot_dt_ = 1.0 / PILOT_HZ;
    WorldModel* world_ = nullptr;
    AtcEngine* atc_ = nullptr;
    TrafficManager* traffic_ = nullptr;
    chart::WeightAndBalanceConfig weight_balance_{};
    double airframe_ice_fraction_ = 0.0;

    std::vector<chart::RadioMessage> last_radio_rx_;
    std::optional<chart::RadioMessage> pending_radio_tx_;
    double metar_cache_t_ = -10.0;
    std::optional<FisbMetar> metar_cached_;
    double regional_metars_cache_t_ = -20.0;
    std::vector<FisbMetar> regional_metars_cached_;
    double nexrad_cache_t_ = -20.0;
    std::vector<FisbNexradCell> nexrad_cached_;

    EnvironmentState env_{};
    FaultConfig faults_{};
    JSBSimBridge jsb_;
    ElectricalSystem electrical_;
    LycomingO320Engine engine_;
    InstrumentSuite instruments_;
    CockpitActuatorBus_t actuators_{};
    SimTruthState truth_{};
    InstrumentOutput sensors_{};
    std::optional<double> latched_stuck_trim_;
};

}  // namespace leftseat::sim
