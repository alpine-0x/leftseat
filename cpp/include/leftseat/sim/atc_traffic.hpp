#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/tracon.hpp"
#include "leftseat/sim/truth.hpp"
#include "leftseat/sim/world.hpp"

#include <cstdint>
#include <functional>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace leftseat::sim {

enum class TrafficMode : std::uint8_t {
    PATTERN = 0,
    ENROUTE = 1,
    GROUND_TAXI = 2,
};

enum class TrafficPatternStage : std::uint8_t {
    PARKED = 0,
    HOLD_SHORT = 1,
    TAKEOFF_ROLL = 2,
    UPWIND = 3,
    CROSSWIND = 4,
    DOWNWIND = 5,
    BASE = 6,
    FINAL = 7,
    LANDING_ROLLOUT = 8,
    EXITING = 9,
    RUNWAY_INCURSION = 10,
    ENROUTE = 11,
    GROUND_TAXI = 12,
};

enum class RadarVectorStage : std::uint8_t {
    NONE = 0,
    DOWNWIND = 1,
    BASE = 2,
    FINAL_INTERCEPT = 3,
    CLEARED = 4,
    CUSTOM = 5,
};

struct OwnshipKinematics {
    chart::GeoPosition pos{};
    double groundspeed_kt = 0.0;
    double track_deg = 0.0;
    double vs_fpm = 0.0;
};

struct EnrouteWaypoint {
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    double alt_msl_ft = 3500.0;
};

struct PlayerTrafficPos {
    chart::GeoPosition pos{};
    double heading_true_deg = 0.0;
    bool weight_on_wheels = true;
};

[[nodiscard]] chart::TrafficAlertLevel compute_adsb_threat_level(
    const OwnshipKinematics& own,
    const LsfbAdsbEntry_t& target) noexcept;

class TrafficAircraft {
public:
    TrafficAircraft() = default;

    static TrafficAircraft on_pattern(
        const std::string& icao_hex,
        const std::string& callsign,
        const chart::Airport* airport,
        const std::string& runway_end_id,
        TrafficPatternStage stage = TrafficPatternStage::DOWNWIND,
        std::optional<double> along_m = std::nullopt,
        std::optional<double> cross_m = std::nullopt,
        bool touch_and_go = true,
        chart::LateralDirection pattern_side = chart::LateralDirection::LEFT);

    static TrafficAircraft runway_intruder(
        const std::string& icao_hex,
        const std::string& callsign,
        const chart::Airport* airport,
        const std::string& runway_end_id,
        double along_m = 140.0,
        double hold_duration_s = 25.0);

    static TrafficAircraft enroute(
        const std::string& icao_hex,
        const std::string& callsign,
        std::vector<EnrouteWaypoint> waypoints,
        double speed_kt = 105.0,
        bool cooperative_far91113 = false,
        bool loop = false,
        const chart::Airport* airport = nullptr);

    static TrafficAircraft on_ground_taxi(
        const std::string& icao_hex,
        const std::string& callsign,
        const chart::Airport* airport,
        std::vector<chart::AirportNode> route_nodes,
        double speed_kt = 6.2,
        std::optional<std::size_t> hold_at_index = std::nullopt,
        double hold_duration_s = 0.0,
        const std::string& depart_runway_id = "",
        bool yield_to_others = true);

    std::optional<chart::RadioMessage> step(
        double dt,
        double sim_time_s,
        const std::function<std::uint32_t()>& msg_id_fn,
        const std::optional<PlayerTrafficPos>& player_pos = std::nullopt,
        const std::vector<TrafficAircraft>* other_aircraft = nullptr);

    [[nodiscard]] const LsfbAdsbEntry_t& cached_adsb_target() const;
    [[nodiscard]] LsfbAdsbEntry_t to_adsb_target() const;

    std::string icao_hex;
    std::string callsign;
    const chart::Airport* airport = nullptr;
    std::string runway_end_id;
    TrafficPatternStage stage = TrafficPatternStage::DOWNWIND;
    double along_m = 0.0;
    double cross_m = -1150.0;
    double alt_agl_ft = 1000.0;
    double speed_kt = 85.0;
    double heading_true_deg = 0.0;
    double vs_fpm = 0.0;
    bool on_ground = false;
    bool touch_and_go = true;
    chart::LateralDirection pattern_side = chart::LateralDirection::LEFT;
    double downwind_offset_m = 1150.0;
    double base_along_m = -2400.0;
    double crosswind_along_m = 1300.0;
    double pattern_alt_agl_ft = 1000.0;
    double incursion_hold_s = 0.0;
    bool active = true;

    TrafficMode mode = TrafficMode::PATTERN;
    double lat_deg = 37.4611;
    double lon_deg = -122.1150;
    double alt_msl_ft = 1004.0;
    bool cooperative_far91113 = false;
    bool enroute_loop = false;
    std::string depart_runway_id;
    bool yield_to_others = true;
    std::string current_taxiway_name;

private:
    [[nodiscard]] double pattern_side_sign() const noexcept {
        return (pattern_side == chart::LateralDirection::LEFT) ? -1.0 : 1.0;
    }
    void sync_heading_for_stage(double rwy_hdg) noexcept;
    double move_toward(double target_along, double target_cross, double spd_kt, double dt) noexcept;
    void step_enroute(double dt, const std::optional<PlayerTrafficPos>& player_pos);
    void step_ground_taxi(
        double dt,
        const std::optional<PlayerTrafficPos>& player_pos,
        const std::vector<TrafficAircraft>* other_aircraft);

    double incursion_elapsed_s_ = 0.0;
    std::optional<TrafficPatternStage> stage_announced_;
    std::vector<EnrouteWaypoint> enroute_waypoints_;
    std::size_t enroute_wp_idx_ = 0;
    std::vector<chart::AirportNode> taxi_route_;
    std::size_t taxi_idx_ = 0;
    double taxi_nominal_speed_kt_ = 6.2;
    std::optional<std::size_t> taxi_hold_index_;
    double taxi_hold_duration_s_ = 0.0;
    double taxi_hold_elapsed_s_ = 0.0;

    mutable std::optional<LsfbAdsbEntry_t> cached_adsb_;
    mutable const chart::Runway* cached_rwy_ = nullptr;
    mutable std::string cached_rwy_id_;
};

struct RunwayOccupancySnapshot {
    std::vector<std::string> on_runway;
    std::vector<std::string> short_final;
    std::vector<std::string> base_or_final;
};

class TrafficManager {
public:
    TrafficManager() = default;
    explicit TrafficManager(std::vector<TrafficAircraft> initial)
        : aircraft(std::move(initial)) {}

    void add(TrafficAircraft ac) { aircraft.push_back(std::move(ac)); }
    void clear() { aircraft.clear(); }

    std::pair<std::vector<LsfbAdsbEntry_t>, std::vector<chart::RadioMessage>> step(
        double dt,
        double sim_time_s,
        const std::optional<PlayerTrafficPos>& player_pos = std::nullopt);

    [[nodiscard]] std::unordered_set<std::string> occupied_taxiways(
        const chart::Airport& airport) const;

    [[nodiscard]] std::vector<LsfbAdsbEntry_t> current_adsb_targets() const;

    [[nodiscard]] RunwayOccupancySnapshot runway_occupancy(
        const chart::Airport& airport, const std::string& runway_end_id) const;

    std::vector<TrafficAircraft> aircraft;

private:
    std::uint32_t next_msg_id() noexcept { return ++msg_seq_; }
    std::uint32_t msg_seq_ = 10000;
};

class AtcEngine {
public:
    explicit AtcEngine(
        WorldModel* world,
        TrafficManager traffic = TrafficManager(),
        std::string player_callsign = "N172LS",
        bool deny_bravo_transition = false,
        int hold_next_arrival_circuits = 0,
        std::vector<std::string> assigned_departure_taxiways = {},
        std::vector<std::string> assigned_arrival_taxiways = {},
        std::string ground_hold_short_node = "",
        bool radar_vectors_arrival = false,
        std::string destination_icao = "",
        std::string destination_runway_id = "");

    chart::RadioMessage issue_custom_vector(
        double sim_time_s,
        const SimTruthState& truth,
        double heading_delta_deg = 35.0,
        double duration_s = 45.0,
        std::optional<double> freq_mhz = std::nullopt,
        std::optional<double> altitude_msl_ft = std::nullopt);

    [[nodiscard]] bool has_bravo_clearance(const std::string& icao) const;
    [[nodiscard]] bool has_charlie_comms(const std::string& icao) const;

    std::pair<std::vector<LsfbAdsbEntry_t>, std::vector<chart::RadioMessage>> step(
        double dt,
        double sim_time_s,
        const SimTruthState& truth,
        double com_freq_mhz,
        bool avionics_powered,
        const std::optional<chart::RadioMessage>& player_tx);

    // Public state accessed by Examiner & SimSession
    WorldModel* world = nullptr;
    TrafficManager traffic;
    std::string player_callsign = "N172LS";
    bool deny_bravo_transition = false;
    int hold_next_arrival_circuits = 0;
    std::vector<std::string> assigned_departure_taxiways;
    std::vector<std::string> assigned_arrival_taxiways;
    std::string ground_hold_short_node;
    bool radar_vectors_arrival = false;
    std::string destination_icao;
    std::string destination_runway_id;

    std::vector<chart::RadioMessage> transcript;
    std::unordered_set<std::string> bravo_cleared_icaos;
    std::unordered_set<std::string> charlie_comms_icaos;

    std::uint16_t assigned_squawk = 1200;
    bool flight_following_active = false;
    std::string active_sector_id;
    double active_sector_freq_mhz = 0.0;
    std::optional<double> pending_handoff_freq_mhz;
    std::optional<double> pending_handoff_issued_t;
    std::string pending_handoff_sector_id;
    std::string pending_handoff_facility;
    int atc_handoffs_completed = 0;

    RadarVectorStage radar_vector_stage = RadarVectorStage::NONE;
    std::optional<double> radar_vector_heading_mag_deg;
    std::optional<double> radar_vector_alt_msl_ft;
    std::optional<double> custom_vector_release_t;

    std::unordered_map<std::string, std::vector<std::string>> active_taxi_clearances;
    std::string active_ground_hold_short_node;
    std::string active_ground_hold_airport;
    std::optional<std::string> holding_short_airport;
    std::string holding_short_rwy;

private:
    std::uint32_t next_id() noexcept { return ++msg_seq_; }
    void emit(std::vector<chart::RadioMessage>& out, const chart::RadioMessage& msg);

    [[nodiscard]] double compute_terminal_mva_ft(
        const chart::TraconSector& sector,
        double lat_deg,
        double lon_deg,
        const chart::Airport* dest_ap = nullptr) const noexcept;

    void credit_sector_charlie_comms(const chart::TraconSector& sector);

    [[nodiscard]] std::pair<chart::RadioFacility, std::string> sector_facility_enum(
        const chart::TraconSector& sector, double freq_mhz) const;

    [[nodiscard]] std::optional<std::pair<const chart::Airport*, chart::RadioFacility>>
    match_airport_facility(double freq_mhz, double lat_deg, double lon_deg) const;

    [[nodiscard]] std::string choose_active_runway(
        const chart::Airport& airport, const std::string& requested_rwy = "") const;

    void step_tracon_supervision(
        double sim_time_s,
        const SimTruthState& truth,
        double com_freq_mhz,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets,
        std::vector<chart::RadioMessage>& emitted);

    void handle_player_tx(
        const chart::RadioMessage& tx,
        double sim_time_s,
        const SimTruthState& truth,
        std::vector<chart::RadioMessage>& emitted);

    std::uint32_t msg_seq_ = 1;
    std::int64_t last_tx_msg_id_ = -1;

    double holding_short_freq_ = 0.0;
    std::set<std::pair<std::string, std::string>> takeoff_cleared_keys_;

    std::optional<std::string> extending_downwind_airport_;
    std::string extending_downwind_rwy_;
    double extending_downwind_freq_ = 0.0;
    std::set<std::pair<std::string, std::string>> landing_cleared_keys_;
    double last_go_around_t_ = -100.0;

    int pending_hold_circuits_ = 0;
    std::string pending_hold_proc_id_;
    std::string pending_hold_fix_;
    std::string pending_hold_airport_;
    std::string pending_hold_rwy_;

    double last_vector_issue_t_ = -100.0;
    std::unordered_set<std::string> tower_handoff_issued_icaos_;
    std::unordered_set<std::string> subsector_handoff_issued_icaos_;
    std::unordered_map<std::string, double> last_traffic_advisory_t_;
    double active_ground_hold_freq_ = 0.0;
    std::optional<double> ground_hold_clear_since_;
    std::vector<chart::RadioMessage> pending_direct_rx_;
    double last_tracon_step_t_ = -10.0;
};

}  // namespace leftseat::sim
