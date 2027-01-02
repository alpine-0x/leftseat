#pragma once

#include "leftseat/chart/domain_types.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::chart {

enum class RadioFacility : std::uint8_t {
    AIRCRAFT = 0,
    GROUND = 1,
    TOWER = 2,
    APPROACH = 3,
    CENTER = 4,
    CTAF = 5,
    TRAFFIC = 6,
};

enum class RadioIntent : std::uint8_t {
    // Pilot -> ATC / CTAF requests & reports
    REQ_TAXI = 0,
    REQ_TAKEOFF = 1,
    REQ_FLIGHT_FOLLOWING = 2,
    SECTOR_CHECK_IN = 3,
    UNABLE_VECTOR = 4,
    REQ_AIRSPACE_TRANSITION = 5,
    REQ_APPROACH = 6,
    REPORT_INBOUND = 7,
    REPORT_DOWNWIND = 8,
    REPORT_BASE = 9,
    REPORT_FINAL = 10,
    REPORT_GO_AROUND = 11,
    REPORT_ESTABLISHED_HOLD = 12,
    REPORT_MISSED_APPROACH = 13,
    REPORT_CLEAR_RUNWAY = 14,
    CTAF_ADVISORY = 15,
    READBACK = 16,

    // ATC -> Pilot clearances & directives
    TAXI_CLEARANCE = 17,
    CONTINUE_TAXI = 18,
    HOLD_SHORT = 19,
    LINE_UP_AND_WAIT = 20,
    CLEARED_FOR_TAKEOFF = 21,
    RADAR_CONTACT = 22,
    CONTACT_FREQUENCY = 23,
    FREQ_CHANGE_APPROVED = 24,
    RADAR_VECTOR = 25,
    RESUME_OWN_NAVIGATION = 26,
    CLEARED_BRAVO_TRANSITION = 27,
    BRAVO_TRANSITION_DENIED = 28,
    AIRSPACE_TRANSITION_ACK = 29,
    HOLD_AT_FIX = 30,
    CLEARED_APPROACH = 31,
    ENTER_PATTERN = 32,
    CLEARED_ILS = 33,
    EXTEND_DOWNWIND = 34,
    CLEARED_TO_LAND = 35,
    GO_AROUND = 36,
    TAXI_TO_PARKING = 37,
    TRAFFIC_ADVISORY = 38,
};

struct RadioMessage {
    double sim_time_s = 0.0;
    double freq_mhz = 0.0;
    std::string sender;
    std::string recipient;
    RadioFacility facility = RadioFacility::AIRCRAFT;
    RadioIntent intent = RadioIntent::CTAF_ADVISORY;
    std::string airport_icao;
    std::string runway_id;
    std::optional<double> altimeter_inhg;
    std::optional<double> heading_deg;
    std::optional<double> altitude_ft;
    std::string phraseology;
    std::uint32_t msg_id = 0;
    std::string fix_name;
    std::string procedure_id;
    std::vector<std::string> taxi_route;
    std::string hold_short_of;
    std::optional<double> handoff_freq_mhz;
    std::string handoff_facility;
    std::string sector_id;
    std::optional<std::uint16_t> squawk_code;
};

struct RadioLogEntry {
    double sim_time_s = 0.0;
    RadioDirection direction = RadioDirection::TX;
    double freq_mhz = 0.0;
    std::string sender;
    std::string recipient;
    RadioIntent intent = RadioIntent::CTAF_ADVISORY;
    std::string phraseology;
};

struct FisbNexradCell {
    double center_lat_deg = 0.0;
    double center_lon_deg = 0.0;
    double radius_nm = 10.0;
    double drift_heading_true_deg = 0.0;
    double drift_speed_kt = 0.0;
    double max_dbz = 0.0;
    double top_msl_ft = 20000.0;
    bool convective = false;
    bool hail_likely = false;
};

[[nodiscard]] const char* radio_facility_to_string(RadioFacility f) noexcept;
[[nodiscard]] const char* radio_intent_to_string(RadioIntent intent) noexcept;
[[nodiscard]] RadioIntent radio_intent_from_string(const std::string& s) noexcept;

}  // namespace leftseat::chart
