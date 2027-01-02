#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace leftseat::pilot {

[[nodiscard]] std::string format_default_phraseology(const chart::RadioMessage& msg);
[[nodiscard]] std::optional<chart::RadioIntent> parse_phraseology_intent(const std::string& text);

struct AtcClearanceState {
    std::unordered_set<std::string> taxi_cleared_airports;
    std::set<std::pair<std::string, std::string>> takeoff_cleared_keys;
    bool hold_short_active = false;
    std::unordered_set<std::string> pattern_entry_airports;
    bool extend_downwind_active = false;
    std::set<std::pair<std::string, std::string>> landing_cleared_keys;
    std::unordered_set<std::string> taxi_to_parking_airports;
    bool go_around_directed = false;
    std::optional<double> last_altimeter_inhg;
    std::optional<chart::RadioIntent> last_rx_intent;
    std::unordered_set<std::string> bravo_cleared_icaos;
    std::unordered_set<std::string> bravo_denied_icaos;
    std::unordered_set<std::string> charlie_comms_icaos;
    bool hold_active = false;
    std::string hold_fix;
    std::unordered_set<std::string> approach_cleared_ids;

    // Phase 11: Multi-sector TRACON, discrete squawk, radar vectors & explicit taxi routes
    std::map<std::string, std::vector<std::string>> assigned_taxi_routes;
    std::map<std::string, std::string> assigned_hold_short;
    bool continue_taxi_received = false;
    std::uint16_t assigned_squawk = 1200;
    bool radar_contact_active = false;
    std::string active_sector_id;
    double active_sector_freq_mhz = 0.0;
    std::optional<double> pending_handoff_freq_mhz;
    std::string pending_handoff_facility;
    std::string pending_handoff_sector_id;
    std::string pending_handoff_airport_icao;
    bool freq_change_approved = false;
    bool radar_vector_active = false;
    std::optional<double> vector_heading_mag_deg;
    std::optional<double> vector_alt_msl_ft;
    bool vector_cleared_approach = false;
};

enum class TxQueuePolicy : std::uint8_t {
    DROP_IF_BUSY = 0,
    ENQUEUE_IF_BUSY = 1,
};

struct RadioTransmitRequest {
    double sim_time_s = 0.0;
    const chart::Airport* airport = nullptr;
    chart::RadioFacility facility = chart::RadioFacility::TOWER;
    chart::RadioIntent intent = chart::RadioIntent::CTAF_ADVISORY;
    std::string runway_id;
    std::string phraseology;
    double min_repeat_s = 8.0;
    std::string fix_name;
    std::string procedure_id;
};

struct RadioFreqTransmitRequest {
    double sim_time_s = 0.0;
    double freq_mhz = 0.0;
    std::string recipient;
    chart::RadioIntent intent = chart::RadioIntent::CTAF_ADVISORY;
    std::string airport_icao;
    std::string runway_id;
    std::string phraseology;
    std::optional<double> altitude_ft = std::nullopt;
    std::string sector_id;
    std::optional<std::uint16_t> squawk_code = std::nullopt;
    double min_repeat_s = 4.0;
    TxQueuePolicy queue_policy = TxQueuePolicy::DROP_IF_BUSY;
};

class RadioClient {
public:
    explicit RadioClient(std::string callsign = "N172LS");

    void reset();

    [[nodiscard]] const std::string& callsign() const noexcept { return callsign_; }
    [[nodiscard]] const AtcClearanceState& state() const noexcept { return state_; }
    [[nodiscard]] AtcClearanceState& mutable_state() noexcept { return state_; }
    [[nodiscard]] const std::vector<chart::RadioLogEntry>& log() const noexcept { return log_; }

    void tune(PilotControlState& actuators, double freq_mhz) const;
    double tune_facility(
        PilotControlState& actuators,
        const chart::Airport& airport,
        chart::RadioFacility facility) const;

    std::optional<chart::RadioMessage> transmit(
        PilotControlState& actuators,
        const RadioTransmitRequest& req);

    std::optional<chart::RadioMessage> transmit_on_freq(
        PilotControlState& actuators,
        const RadioFreqTransmitRequest& req);

    std::optional<chart::RadioMessage> flush_pending_tx(
        PilotControlState& actuators,
        double sim_time_s,
        double min_gap_s = 0.25);

    std::vector<chart::RadioMessage> update(const AvionicsSensorInput& sensors);

    bool consume_go_around_directive();

private:
    std::string callsign_;
    AtcClearanceState state_;
    std::vector<chart::RadioLogEntry> log_;
    std::uint32_t msg_seq_ = 1;
    std::unordered_set<std::uint32_t> seen_rx_ids_;
    bool has_last_tx_ = false;
    std::string last_tx_a_;
    std::string last_tx_b_;
    std::string last_tx_c_;
    double last_tx_time_s_ = -100.0;
    std::deque<std::pair<double, chart::RadioMessage>> pending_tx_queue_;
    double last_queue_flush_t_ = -100.0;
};

}  // namespace leftseat::pilot
