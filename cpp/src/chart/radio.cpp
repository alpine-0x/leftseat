#include "leftseat/chart/radio.hpp"

namespace leftseat::chart {

const char* radio_facility_to_string(RadioFacility f) noexcept {
    switch (f) {
        case RadioFacility::AIRCRAFT: return "AIRCRAFT";
        case RadioFacility::GROUND: return "GROUND";
        case RadioFacility::TOWER: return "TOWER";
        case RadioFacility::APPROACH: return "APPROACH";
        case RadioFacility::CENTER: return "CENTER";
        case RadioFacility::CTAF: return "CTAF";
        case RadioFacility::TRAFFIC: return "TRAFFIC";
    }
    return "AIRCRAFT";
}

const char* radio_intent_to_string(RadioIntent intent) noexcept {
    switch (intent) {
        case RadioIntent::REQ_TAXI: return "REQ_TAXI";
        case RadioIntent::REQ_TAKEOFF: return "REQ_TAKEOFF";
        case RadioIntent::REQ_FLIGHT_FOLLOWING: return "REQ_FLIGHT_FOLLOWING";
        case RadioIntent::SECTOR_CHECK_IN: return "SECTOR_CHECK_IN";
        case RadioIntent::UNABLE_VECTOR: return "UNABLE_VECTOR";
        case RadioIntent::REQ_AIRSPACE_TRANSITION: return "REQ_AIRSPACE_TRANSITION";
        case RadioIntent::REQ_APPROACH: return "REQ_APPROACH";
        case RadioIntent::REPORT_INBOUND: return "REPORT_INBOUND";
        case RadioIntent::REPORT_DOWNWIND: return "REPORT_DOWNWIND";
        case RadioIntent::REPORT_BASE: return "REPORT_BASE";
        case RadioIntent::REPORT_FINAL: return "REPORT_FINAL";
        case RadioIntent::REPORT_GO_AROUND: return "REPORT_GO_AROUND";
        case RadioIntent::REPORT_ESTABLISHED_HOLD: return "REPORT_ESTABLISHED_HOLD";
        case RadioIntent::REPORT_MISSED_APPROACH: return "REPORT_MISSED_APPROACH";
        case RadioIntent::REPORT_CLEAR_RUNWAY: return "REPORT_CLEAR_RUNWAY";
        case RadioIntent::CTAF_ADVISORY: return "CTAF_ADVISORY";
        case RadioIntent::READBACK: return "READBACK";
        case RadioIntent::TAXI_CLEARANCE: return "TAXI_CLEARANCE";
        case RadioIntent::CONTINUE_TAXI: return "CONTINUE_TAXI";
        case RadioIntent::HOLD_SHORT: return "HOLD_SHORT";
        case RadioIntent::LINE_UP_AND_WAIT: return "LINE_UP_AND_WAIT";
        case RadioIntent::CLEARED_FOR_TAKEOFF: return "CLEARED_FOR_TAKEOFF";
        case RadioIntent::RADAR_CONTACT: return "RADAR_CONTACT";
        case RadioIntent::CONTACT_FREQUENCY: return "CONTACT_FREQUENCY";
        case RadioIntent::FREQ_CHANGE_APPROVED: return "FREQ_CHANGE_APPROVED";
        case RadioIntent::RADAR_VECTOR: return "RADAR_VECTOR";
        case RadioIntent::RESUME_OWN_NAVIGATION: return "RESUME_OWN_NAVIGATION";
        case RadioIntent::CLEARED_BRAVO_TRANSITION: return "CLEARED_BRAVO_TRANSITION";
        case RadioIntent::BRAVO_TRANSITION_DENIED: return "BRAVO_TRANSITION_DENIED";
        case RadioIntent::AIRSPACE_TRANSITION_ACK: return "AIRSPACE_TRANSITION_ACK";
        case RadioIntent::HOLD_AT_FIX: return "HOLD_AT_FIX";
        case RadioIntent::CLEARED_APPROACH: return "CLEARED_APPROACH";
        case RadioIntent::ENTER_PATTERN: return "ENTER_PATTERN";
        case RadioIntent::CLEARED_ILS: return "CLEARED_ILS";
        case RadioIntent::EXTEND_DOWNWIND: return "EXTEND_DOWNWIND";
        case RadioIntent::CLEARED_TO_LAND: return "CLEARED_TO_LAND";
        case RadioIntent::GO_AROUND: return "GO_AROUND";
        case RadioIntent::TAXI_TO_PARKING: return "TAXI_TO_PARKING";
        case RadioIntent::TRAFFIC_ADVISORY: return "TRAFFIC_ADVISORY";
    }
    return "CTAF_ADVISORY";
}

RadioIntent radio_intent_from_string(const std::string& s) noexcept {
    for (int i = 0; i <= static_cast<int>(RadioIntent::TRAFFIC_ADVISORY); ++i) {
        const auto intent = static_cast<RadioIntent>(i);
        if (s == radio_intent_to_string(intent)) {
            return intent;
        }
    }
    return RadioIntent::CTAF_ADVISORY;
}

}  // namespace leftseat::chart
