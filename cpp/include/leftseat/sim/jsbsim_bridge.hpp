#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/sim/electrical.hpp"
#include "leftseat/sim/engine_o320.hpp"
#include "leftseat/sim/truth.hpp"

#include <array>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>

namespace JSBSim {
class FGFDMExec;
}
class SGPropertyNode;

namespace leftseat::sim {

struct ParkedInitSpec {
    chart::LatLon pos{37.4611, -122.1150};
    double field_elevation_ft = 4.0;
    double heading_true_deg = 310.0;
    const EnvironmentState* env = nullptr;
    const FaultConfig* faults = nullptr;
    std::optional<std::uint64_t> seed = std::nullopt;
    bool warm_start = false;
    FuelTankPair fuel{20.0, 20.0};
    double settle_seconds = 1.0;
    const chart::WeightAndBalanceConfig* weight_balance = nullptr;
    double airframe_ice_fraction = 0.0;
};

struct AirborneInitSpec {
    chart::GeoPosition pos{37.4611, -122.1150, 1000.0};
    double ias_kt = 85.0;
    double heading_true_deg = 324.0;
    double pitch_deg = 1.0;
    double roll_deg = 0.0;
    double flaps_deg = 0.0;
    double throttle = 0.65;
    double field_elevation_ft = 4.0;
    const EnvironmentState* env = nullptr;
    std::optional<std::uint64_t> seed = std::nullopt;
    FuelTankPair fuel{20.0, 20.0};
    const chart::WeightAndBalanceConfig* weight_balance = nullptr;
    double airframe_ice_fraction = 0.0;
};

enum class TruthReadPolicy : std::uint8_t {
    SKIP = 0,
    READ_FULL = 1,
};

class JSBSimBridge {
public:
    static constexpr double DEFAULT_DT = 1.0 / 120.0;

    explicit JSBSimBridge(
        double dt = DEFAULT_DT,
        const std::filesystem::path& aircraft_root_dir = {});
    ~JSBSimBridge();

    JSBSimBridge(const JSBSimBridge&) = delete;
    JSBSimBridge& operator=(const JSBSimBridge&) = delete;
    JSBSimBridge(JSBSimBridge&&) noexcept;
    JSBSimBridge& operator=(JSBSimBridge&&) noexcept;

    void apply_weight_balance(
        const chart::WeightAndBalanceConfig* weight_balance,
        double airframe_ice_fraction = 0.0);

    SimTruthState reset_parked(const ParkedInitSpec& spec = {});

    SimTruthState reset_airborne(const AirborneInitSpec& spec = {});

    std::optional<SimTruthState> step(
        const CockpitActuatorBus_t& actuators,
        const ElectricalOutput& elec,
        const EngineOutput& engine,
        const EnvironmentState& env,
        TruthReadPolicy truth_policy = TruthReadPolicy::READ_FULL,
        std::optional<double> trim_override = std::nullopt,
        double airframe_ice_fraction = 0.0);

    [[nodiscard]] SimTruthState read_truth(const EnvironmentState& env) const;
    [[nodiscard]] double sim_time_s() const noexcept { return sim_time_s_; }
    [[nodiscard]] double dt() const noexcept { return dt_; }

private:
    void apply_surface_friction(
        chart::SurfaceType surface_type,
        chart::SurfaceContamination contam,
        double groundspeed_kt = 0.0);
    void apply_environment(const EnvironmentState& env);

    double dt_ = DEFAULT_DT;
    double sim_time_s_ = 0.0;
    bool jsb_engine_running_ = false;
    bool has_env_sig_ = false;
    double env_sig_[6]{};
    bool has_surface_sig_ = false;
    chart::SurfaceType last_surface_type_ = chart::SurfaceType::ASPHALT;
    chart::SurfaceContamination last_surface_contam_ = chart::SurfaceContamination::DRY;
    double last_surface_gs_kt_ = -10.0;
    double cur_rolling_friction_ = 0.020;
    double cur_static_friction_ = 0.80;

    std::unique_ptr<JSBSim::FGFDMExec> fdm_;

    // Cached SGPropertyNode handles
    SGPropertyNode* n_ail_ = nullptr;
    SGPropertyNode* n_ele_ = nullptr;
    SGPropertyNode* n_trim_ = nullptr;
    SGPropertyNode* n_rud_ = nullptr;
    SGPropertyNode* n_steer_ = nullptr;
    SGPropertyNode* n_flap_ = nullptr;
    SGPropertyNode* n_lbrk_ = nullptr;
    SGPropertyNode* n_rbrk_ = nullptr;
    SGPropertyNode* n_thr_ = nullptr;
    SGPropertyNode* n_mix_ = nullptr;
    SGPropertyNode* n_mag_ = nullptr;
    SGPropertyNode* n_set_run_all_ = nullptr;
    SGPropertyNode* n_set_run_0_ = nullptr;
    SGPropertyNode* n_tank0_ = nullptr;
    SGPropertyNode* n_tank1_ = nullptr;

    SGPropertyNode* n_terr_ = nullptr;
    SGPropertyNode* n_psl_ = nullptr;
    SGPropertyNode* n_dt_sl_ = nullptr;
    SGPropertyNode* n_wn_ = nullptr;
    SGPropertyNode* n_we_ = nullptr;
    SGPropertyNode* n_wd_ = nullptr;

    SGPropertyNode* n_lat_ = nullptr;
    SGPropertyNode* n_lon_ = nullptr;
    SGPropertyNode* n_hsl_ = nullptr;
    SGPropertyNode* n_hagl_ = nullptr;
    SGPropertyNode* n_psi_ = nullptr;
    SGPropertyNode* n_theta_ = nullptr;
    SGPropertyNode* n_phi_ = nullptr;
    SGPropertyNode* n_vtrue_ = nullptr;
    SGPropertyNode* n_vn_ = nullptr;
    SGPropertyNode* n_ve_ = nullptr;
    SGPropertyNode* n_hdot_ = nullptr;
    SGPropertyNode* n_alpha_ = nullptr;
    SGPropertyNode* n_beta_ = nullptr;
    SGPropertyNode* n_p_ = nullptr;
    SGPropertyNode* n_q_ = nullptr;
    SGPropertyNode* n_r_ = nullptr;
    SGPropertyNode* n_ax_ = nullptr;
    SGPropertyNode* n_ay_ = nullptr;
    SGPropertyNode* n_az_ = nullptr;
    SGPropertyNode* n_nz_ = nullptr;
    SGPropertyNode* n_wow_ = nullptr;
    SGPropertyNode* n_p_psf_ = nullptr;
    SGPropertyNode* n_qbar_ = nullptr;
    SGPropertyNode* n_rho_ = nullptr;

    SGPropertyNode* n_ice_cl_ = nullptr;
    SGPropertyNode* n_ice_cd_ = nullptr;
    SGPropertyNode* n_extra_drag_ = nullptr;
    SGPropertyNode* n_fbx_prop_ = nullptr;
    std::array<SGPropertyNode*, 6> n_pm_wts_{};
    SGPropertyNode* n_weight_lbs_ = nullptr;
    SGPropertyNode* n_cg_x_ = nullptr;
    SGPropertyNode* n_cg_y_ = nullptr;

    struct GearNodes {
        SGPropertyNode* rolling = nullptr;
        SGPropertyNode* stat = nullptr;
        SGPropertyNode* dyn = nullptr;
        SGPropertyNode* bump = nullptr;
    };
    std::array<GearNodes, 3> gear_nodes_{};
};

}  // namespace leftseat::sim
