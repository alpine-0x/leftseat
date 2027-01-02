#include "leftseat/pilot/radio.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>

namespace leftseat::pilot {
namespace {

std::string upper_str(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string lower_str(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string title_str(std::string s) {
    bool new_word = true;
    for (char& ch : s) {
        const unsigned char u = static_cast<unsigned char>(ch);
        if (std::isspace(u)) {
            new_word = true;
        } else if (new_word) {
            ch = static_cast<char>(std::toupper(u));
            new_word = false;
        } else {
            ch = static_cast<char>(std::tolower(u));
        }
    }
    return s;
}

double round_3(double v) noexcept {
    return std::round(v * 1000.0) / 1000.0;
}

}  // namespace

std::string format_default_phraseology(const chart::RadioMessage& msg) {
    if (!msg.phraseology.empty()) {
        return msg.phraseology;
    }
    const std::string rwy = !msg.runway_id.empty() ? ("Runway " + msg.runway_id) : "active runway";
    switch (msg.intent) {
    case chart::RadioIntent::REQ_TAXI:
        return msg.airport_icao + " Ground, " + msg.sender + ", at GA ramp, ready to taxi " + rwy + ".";
    case chart::RadioIntent::REQ_TAKEOFF:
        return msg.airport_icao + " Tower, " + msg.sender + ", holding short " + rwy + ", ready for departure.";
    case chart::RadioIntent::REQ_FLIGHT_FOLLOWING: {
        const std::string dest_txt = !msg.airport_icao.empty() ? (" to " + msg.airport_icao) : "";
        std::string alt_txt;
        if (msg.altitude_ft.has_value() && *msg.altitude_ft != 0.0) {
            char buf[32];
            (void)std::snprintf(buf, sizeof(buf), " at %.0f", *msg.altitude_ft);
            alt_txt = buf;
        }
        return "NorCal Approach, " + msg.sender + ", Cessna 172" + alt_txt +
               ", request VFR flight following" + dest_txt + ".";
    }
    case chart::RadioIntent::SECTOR_CHECK_IN: {
        std::string alt_txt;
        if (msg.altitude_ft.has_value() && *msg.altitude_ft != 0.0) {
            char buf[32];
            (void)std::snprintf(buf, sizeof(buf), " level %.0f", *msg.altitude_ft);
            alt_txt = buf;
        }
        return title_str(msg.recipient) + ", " + msg.sender + alt_txt + ".";
    }
    case chart::RadioIntent::UNABLE_VECTOR:
        return title_str(msg.recipient) + ", " + msg.sender + ", unable assigned altitude due to terrain.";
    case chart::RadioIntent::READBACK:
        return msg.sender + ", roger.";
    case chart::RadioIntent::REQ_AIRSPACE_TRANSITION:
        return "NorCal Approach, " + msg.sender + ", request " + msg.airport_icao + " airspace transition.";
    case chart::RadioIntent::REQ_APPROACH: {
        const std::string proc_lbl = !msg.procedure_id.empty() ? msg.procedure_id : ("approach " + rwy);
        return "NorCal Approach, " + msg.sender + ", request " + proc_lbl + " into " + msg.airport_icao + ".";
    }
    case chart::RadioIntent::REPORT_ESTABLISHED_HOLD:
        return "NorCal Approach, " + msg.sender + ", established in the hold at " +
               (!msg.fix_name.empty() ? msg.fix_name : "fix") + ".";
    case chart::RadioIntent::REPORT_MISSED_APPROACH:
        return "NorCal Approach, " + msg.sender + ", executing missed approach " + rwy +
               ", climbing to " + (!msg.fix_name.empty() ? msg.fix_name : "holding fix") + ".";
    case chart::RadioIntent::REPORT_INBOUND:
        return msg.airport_icao + " Tower, " + msg.sender + ", 10 miles out, inbound full stop " + rwy + ".";
    case chart::RadioIntent::REPORT_DOWNWIND:
        return msg.airport_icao + " Tower, " + msg.sender + ", midfield left downwind " + rwy + ".";
    case chart::RadioIntent::REPORT_FINAL:
        return msg.airport_icao + " Tower, " + msg.sender + ", turning final " + rwy + ".";
    case chart::RadioIntent::REPORT_GO_AROUND:
        return msg.airport_icao + " Tower, " + msg.sender + ", going around " + rwy + ".";
    case chart::RadioIntent::REPORT_CLEAR_RUNWAY:
        return msg.airport_icao + " Ground, " + msg.sender + ", clear of " + rwy + ", request taxi to parking.";
    case chart::RadioIntent::CTAF_ADVISORY:
        return msg.airport_icao + " traffic, " + msg.sender + ", " + rwy + ".";
    default:
        return msg.sender + " -> " + msg.recipient + ": " +
               chart::radio_intent_to_string(msg.intent) + " (" + rwy + ")";
    }
}

std::optional<chart::RadioIntent> parse_phraseology_intent(const std::string& text) {
    const std::string t = lower_str(text);
    auto has = [&](const char* s) { return t.find(s) != std::string::npos; };
    if (has("go around") || has("going around")) return chart::RadioIntent::GO_AROUND;
    if (has("cleared for takeoff")) return chart::RadioIntent::CLEARED_FOR_TAKEOFF;
    if (has("hold short") && !has("taxi")) return chart::RadioIntent::HOLD_SHORT;
    if (has("extend downwind")) return chart::RadioIntent::EXTEND_DOWNWIND;
    if (has("cleared to land")) return chart::RadioIntent::CLEARED_TO_LAND;
    if (has("cleared ils")) return chart::RadioIntent::CLEARED_ILS;
    if (has("unable") && has("bravo")) return chart::RadioIntent::BRAVO_TRANSITION_DENIED;
    if (has("cleared through") && has("bravo")) return chart::RadioIntent::CLEARED_BRAVO_TRANSITION;
    if (has("charlie") && has("transition")) return chart::RadioIntent::AIRSPACE_TRANSITION_ACK;
    if (has("hold as published") || has("continue holding")) return chart::RadioIntent::HOLD_AT_FIX;
    if (has("cleared") && has("approach")) return chart::RadioIntent::CLEARED_APPROACH;
    if (has("enter left downwind") || has("enter right downwind") || has("enter pattern")) {
        return chart::RadioIntent::ENTER_PATTERN;
    }
    if (has("taxi to parking")) return chart::RadioIntent::TAXI_TO_PARKING;
    if (has("continue taxi")) return chart::RadioIntent::CONTINUE_TAXI;
    if (has("taxi via")) return chart::RadioIntent::TAXI_CLEARANCE;
    if (has("resume own navigation")) return chart::RadioIntent::RESUME_OWN_NAVIGATION;
    if (has("fly heading") || has("turn heading")) return chart::RadioIntent::RADAR_VECTOR;
    if (has("frequency change") && has("approved")) return chart::RadioIntent::FREQ_CHANGE_APPROVED;
    if (has("contact ") && has(" on ")) return chart::RadioIntent::CONTACT_FREQUENCY;
    if (has("radar contact") || has("squawk ")) return chart::RadioIntent::RADAR_CONTACT;
    return std::nullopt;
}

RadioClient::RadioClient(std::string callsign)
    : callsign_(std::move(callsign)) {}

void RadioClient::reset() {
    state_ = AtcClearanceState{};
    log_.clear();
    seen_rx_ids_.clear();
    has_last_tx_ = false;
    last_tx_a_.clear();
    last_tx_b_.clear();
    last_tx_c_.clear();
    last_tx_time_s_ = -100.0;
    pending_tx_queue_.clear();
    last_queue_flush_t_ = -100.0;
}

void RadioClient::tune(PilotControlState& actuators, double freq_mhz) const {
    actuators.bus.com_freq_mhz = static_cast<float>(round_3(freq_mhz));
}

double RadioClient::tune_facility(
    PilotControlState& actuators,
    const chart::Airport& airport,
    chart::RadioFacility facility) const {
    const auto& f = airport.frequencies;
    double freq = 0.0;
    switch (facility) {
    case chart::RadioFacility::GROUND:
        freq = f.primary_ground_freq();
        break;
    case chart::RadioFacility::APPROACH:
        freq = f.approach_mhz.has_value() ? *f.approach_mhz : f.primary_tower_freq();
        break;
    case chart::RadioFacility::CTAF:
        freq = f.ctaf_mhz.value_or(f.primary_tower_freq());
        break;
    case chart::RadioFacility::AIRCRAFT:
    case chart::RadioFacility::TOWER:
    case chart::RadioFacility::CENTER:
    case chart::RadioFacility::TRAFFIC:
        freq = f.primary_tower_freq();
        break;
    }
    tune(actuators, freq);
    return freq;
}

std::optional<chart::RadioMessage> RadioClient::transmit(
    PilotControlState& actuators,
    const RadioTransmitRequest& req) {
    if (req.airport == nullptr) {
        return std::nullopt;
    }
    const auto& airport = *req.airport;
    const double freq = tune_facility(actuators, airport, req.facility);
    const std::string key_b = chart::radio_intent_to_string(req.intent);
    const std::string& key_c =
        !req.runway_id.empty()
            ? req.runway_id
            : (!req.procedure_id.empty() ? req.procedure_id : req.fix_name);
    if (has_last_tx_ &&
        last_tx_a_ == airport.icao &&
        last_tx_b_ == key_b &&
        last_tx_c_ == key_c &&
        (req.sim_time_s - last_tx_time_s_) < req.min_repeat_s) {
        return std::nullopt;
    }

    has_last_tx_ = true;
    last_tx_a_ = airport.icao;
    last_tx_b_ = key_b;
    last_tx_c_ = key_c;
    last_tx_time_s_ = req.sim_time_s;
    ++msg_seq_;

    const std::string fac_u = chart::radio_facility_to_string(req.facility);
    const std::string recipient =
        (!airport.frequencies.towered && req.facility != chart::RadioFacility::APPROACH)
            ? (airport.icao + " TRAFFIC")
            : (airport.icao + " " + fac_u);

    chart::RadioMessage msg;
    msg.sim_time_s = req.sim_time_s;
    msg.freq_mhz = freq;
    msg.sender = callsign_;
    msg.recipient = recipient;
    msg.facility = chart::RadioFacility::AIRCRAFT;
    msg.intent = req.intent;
    msg.airport_icao = airport.icao;
    msg.runway_id = req.runway_id;
    msg.msg_id = msg_seq_;
    msg.fix_name = req.fix_name;
    msg.procedure_id = req.procedure_id;
    msg.phraseology = req.phraseology.empty() ? format_default_phraseology(msg) : req.phraseology;

    actuators.radio_tx = msg;
    log_.push_back(chart::RadioLogEntry{
        req.sim_time_s,
        chart::RadioDirection::TX,
        freq,
        msg.sender,
        msg.recipient,
        msg.intent,
        msg.phraseology});
    return msg;
}

std::optional<chart::RadioMessage> RadioClient::transmit_on_freq(
    PilotControlState& actuators,
    const RadioFreqTransmitRequest& req) {
    const double freq = round_3(req.freq_mhz);
    char freq_buf[24];
    (void)std::snprintf(freq_buf, sizeof(freq_buf), "%.3f", freq);
    const std::string key_a = freq_buf;
    const std::string key_b = chart::radio_intent_to_string(req.intent);
    const std::string& key_c =
        !req.airport_icao.empty()
            ? req.airport_icao
            : (!req.sector_id.empty() ? req.sector_id : req.recipient);
    if (req.min_repeat_s > 0.0 &&
        has_last_tx_ &&
        last_tx_a_ == key_a &&
        last_tx_b_ == key_b &&
        last_tx_c_ == key_c &&
        (req.sim_time_s - last_tx_time_s_) < req.min_repeat_s) {
        return std::nullopt;
    }

    ++msg_seq_;
    chart::RadioMessage msg;
    msg.sim_time_s = req.sim_time_s;
    msg.freq_mhz = freq;
    msg.sender = callsign_;
    msg.recipient = req.recipient;
    msg.facility = chart::RadioFacility::AIRCRAFT;
    msg.intent = req.intent;
    msg.airport_icao = req.airport_icao;
    msg.runway_id = req.runway_id;
    msg.altitude_ft = req.altitude_ft;
    msg.msg_id = msg_seq_;
    msg.sector_id = req.sector_id;
    msg.squawk_code = req.squawk_code;
    msg.phraseology = req.phraseology.empty() ? format_default_phraseology(msg) : req.phraseology;

    if (req.queue_policy == TxQueuePolicy::ENQUEUE_IF_BUSY) {
        pending_tx_queue_.emplace_back(freq, msg);
        return msg;
    }

    has_last_tx_ = true;
    last_tx_a_ = key_a;
    last_tx_b_ = key_b;
    last_tx_c_ = key_c;
    last_tx_time_s_ = req.sim_time_s;
    tune(actuators, freq);
    actuators.radio_tx = msg;
    log_.push_back(chart::RadioLogEntry{
        req.sim_time_s,
        chart::RadioDirection::TX,
        freq,
        msg.sender,
        msg.recipient,
        msg.intent,
        msg.phraseology});
    return msg;
}

std::optional<chart::RadioMessage> RadioClient::flush_pending_tx(
    PilotControlState& actuators,
    double sim_time_s,
    double min_gap_s) {
    if (pending_tx_queue_.empty()) {
        return std::nullopt;
    }
    if ((sim_time_s - last_queue_flush_t_) < min_gap_s) {
        return std::nullopt;
    }
    auto [freq, msg] = pending_tx_queue_.front();
    pending_tx_queue_.pop_front();
    last_queue_flush_t_ = sim_time_s;
    last_tx_time_s_ = sim_time_s;
    tune(actuators, freq);
    msg.sim_time_s = sim_time_s;
    msg.freq_mhz = freq;
    actuators.radio_tx = msg;
    log_.push_back(chart::RadioLogEntry{
        sim_time_s,
        chart::RadioDirection::TX,
        freq,
        msg.sender,
        msg.recipient,
        msg.intent,
        msg.phraseology});
    return msg;
}

std::vector<chart::RadioMessage> RadioClient::update(const AvionicsSensorInput& sensors) {
    std::vector<chart::RadioMessage> received;
    const std::string call_u = upper_str(callsign_);

    for (const auto& msg : sensors.radio_rx) {
        if (seen_rx_ids_.count(msg.msg_id) > 0) {
            continue;
        }
        seen_rx_ids_.insert(msg.msg_id);
        received.push_back(msg);

        log_.push_back(chart::RadioLogEntry{
            msg.sim_time_s,
            chart::RadioDirection::RX,
            msg.freq_mhz,
            msg.sender,
            msg.recipient,
            msg.intent,
            format_default_phraseology(msg)});

        if (upper_str(msg.recipient) != call_u) {
            continue;
        }

        state_.last_rx_intent = msg.intent;
        if (msg.altimeter_inhg.has_value()) {
            state_.last_altimeter_inhg = msg.altimeter_inhg;
        }

        const std::string icao = upper_str(msg.airport_icao);
        const std::string rwy = upper_str(msg.runway_id);

        switch (msg.intent) {
        case chart::RadioIntent::TAXI_CLEARANCE:
            state_.taxi_cleared_airports.insert(icao);
            if (!msg.taxi_route.empty()) {
                state_.assigned_taxi_routes[icao] = msg.taxi_route;
            }
            if (!msg.hold_short_of.empty()) {
                state_.assigned_hold_short[icao] = msg.hold_short_of;
            }
            state_.continue_taxi_received = false;
            break;
        case chart::RadioIntent::CONTINUE_TAXI:
            state_.continue_taxi_received = true;
            state_.assigned_hold_short.erase(icao);
            break;
        case chart::RadioIntent::HOLD_SHORT:
            state_.hold_short_active = true;
            break;
        case chart::RadioIntent::CLEARED_FOR_TAKEOFF:
            state_.hold_short_active = false;
            state_.takeoff_cleared_keys.insert({icao, rwy});
            break;
        case chart::RadioIntent::ENTER_PATTERN:
        case chart::RadioIntent::CLEARED_ILS:
            state_.pattern_entry_airports.insert(icao);
            if (msg.intent == chart::RadioIntent::CLEARED_ILS && msg.heading_deg.has_value()) {
                state_.radar_vector_active = true;
                state_.vector_heading_mag_deg = msg.heading_deg;
                state_.vector_alt_msl_ft = msg.altitude_ft;
                state_.vector_cleared_approach = true;
            }
            break;
        case chart::RadioIntent::EXTEND_DOWNWIND:
            state_.extend_downwind_active = true;
            break;
        case chart::RadioIntent::CLEARED_TO_LAND:
            state_.extend_downwind_active = false;
            state_.go_around_directed = false;
            state_.landing_cleared_keys.insert({icao, rwy});
            break;
        case chart::RadioIntent::GO_AROUND:
            state_.go_around_directed = true;
            state_.landing_cleared_keys.erase({icao, rwy});
            break;
        case chart::RadioIntent::TAXI_TO_PARKING:
            state_.taxi_to_parking_airports.insert(icao);
            if (!msg.taxi_route.empty()) {
                state_.assigned_taxi_routes[icao] = msg.taxi_route;
            }
            break;
        case chart::RadioIntent::CLEARED_BRAVO_TRANSITION:
            state_.bravo_cleared_icaos.insert(icao);
            state_.bravo_denied_icaos.erase(icao);
            break;
        case chart::RadioIntent::BRAVO_TRANSITION_DENIED:
            state_.bravo_denied_icaos.insert(icao);
            state_.bravo_cleared_icaos.erase(icao);
            break;
        case chart::RadioIntent::AIRSPACE_TRANSITION_ACK:
            state_.charlie_comms_icaos.insert(icao);
            break;
        case chart::RadioIntent::HOLD_AT_FIX:
            state_.hold_active = true;
            if (!msg.fix_name.empty()) {
                state_.hold_fix = msg.fix_name;
            }
            break;
        case chart::RadioIntent::CLEARED_APPROACH:
            state_.hold_active = false;
            if (!msg.procedure_id.empty()) {
                state_.approach_cleared_ids.insert(upper_str(msg.procedure_id));
            }
            state_.pattern_entry_airports.insert(icao);
            if (msg.heading_deg.has_value()) {
                state_.radar_vector_active = true;
                state_.vector_heading_mag_deg = msg.heading_deg;
                state_.vector_alt_msl_ft = msg.altitude_ft;
                state_.vector_cleared_approach = true;
            }
            break;
        case chart::RadioIntent::RADAR_CONTACT:
            state_.radar_contact_active = true;
            state_.freq_change_approved = false;
            if (!msg.sector_id.empty()) {
                state_.active_sector_id = msg.sector_id;
            }
            state_.active_sector_freq_mhz = msg.freq_mhz;
            if (msg.squawk_code.has_value()) {
                state_.assigned_squawk = *msg.squawk_code;
            }
            break;
        case chart::RadioIntent::CONTACT_FREQUENCY:
            if (msg.handoff_freq_mhz.has_value()) {
                state_.pending_handoff_freq_mhz = msg.handoff_freq_mhz;
                state_.pending_handoff_facility =
                    !msg.handoff_facility.empty() ? msg.handoff_facility : msg.sender;
                state_.pending_handoff_sector_id = msg.sector_id;
                state_.pending_handoff_airport_icao = icao;
            }
            break;
        case chart::RadioIntent::FREQ_CHANGE_APPROVED:
            state_.freq_change_approved = true;
            state_.radar_contact_active = false;
            state_.radar_vector_active = false;
            state_.vector_heading_mag_deg = std::nullopt;
            state_.vector_alt_msl_ft = std::nullopt;
            state_.vector_cleared_approach = false;
            state_.assigned_squawk = msg.squawk_code.value_or(1200u);
            if (msg.handoff_freq_mhz.has_value()) {
                state_.pending_handoff_freq_mhz = msg.handoff_freq_mhz;
                state_.pending_handoff_facility =
                    !msg.handoff_facility.empty() ? msg.handoff_facility : "CTAF";
                state_.pending_handoff_sector_id.clear();
                state_.pending_handoff_airport_icao = icao;
            }
            break;
        case chart::RadioIntent::RADAR_VECTOR:
            state_.radar_vector_active = true;
            if (msg.heading_deg.has_value()) {
                state_.vector_heading_mag_deg = msg.heading_deg;
            }
            if (msg.altitude_ft.has_value()) {
                state_.vector_alt_msl_ft = msg.altitude_ft;
            }
            if (!msg.sector_id.empty()) {
                state_.active_sector_id = msg.sector_id;
            }
            break;
        case chart::RadioIntent::RESUME_OWN_NAVIGATION:
            state_.radar_vector_active = false;
            state_.vector_heading_mag_deg = std::nullopt;
            state_.vector_alt_msl_ft = std::nullopt;
            state_.vector_cleared_approach = false;
            break;
        default:
            break;
        }
    }

    return received;
}

bool RadioClient::consume_go_around_directive() {
    if (state_.go_around_directed) {
        state_.go_around_directed = false;
        return true;
    }
    return false;
}

}  // namespace leftseat::pilot
