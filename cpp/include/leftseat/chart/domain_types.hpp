#pragma once

#include "leftseat/bus/lsrb_protocol.h"

#include <array>
#include <cctype>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace leftseat::chart {

namespace detail {

[[nodiscard]] constexpr bool ascii_iequals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        auto ca = static_cast<unsigned char>(a[i]);
        auto cb = static_cast<unsigned char>(b[i]);
        if (ca >= 'a' && ca <= 'z') ca = static_cast<unsigned char>(ca - 'a' + 'A');
        if (cb >= 'a' && cb <= 'z') cb = static_cast<unsigned char>(cb - 'a' + 'A');
        if (ca != cb) {
            return false;
        }
    }
    return true;
}

template <typename EnumT, std::size_t N>
struct EnumNameEntry {
    EnumT value;
    std::string_view name;
};

template <typename EnumT, std::size_t N>
[[nodiscard]] constexpr std::string_view lookup_enum_name(
    const std::array<EnumNameEntry<EnumT, N>, N>& table,
    EnumT val,
    std::string_view fallback) noexcept {
    for (const auto& entry : table) {
        if (entry.value == val) {
            return entry.name;
        }
    }
    return fallback;
}

template <typename EnumT, std::size_t N>
[[nodiscard]] constexpr std::optional<EnumT> lookup_enum_value(
    const std::array<EnumNameEntry<EnumT, N>, N>& table,
    std::string_view s) noexcept {
    for (const auto& entry : table) {
        if (entry.name == s) {
            return entry.value;
        }
    }
    return std::nullopt;
}

template <typename EnumT, std::size_t N>
[[nodiscard]] constexpr std::optional<EnumT> lookup_enum_value_icase(
    const std::array<EnumNameEntry<EnumT, N>, N>& table,
    std::string_view s) noexcept {
    while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n')) {
        s.remove_prefix(1);
    }
    while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n')) {
        s.remove_suffix(1);
    }
    for (const auto& entry : table) {
        if (ascii_iequals(entry.name, s)) {
            return entry.value;
        }
    }
    return std::nullopt;
}

}  // namespace detail

// ---------------------------------------------------------------------------
// 1. FlightPhase & Validated State Machine (wire parity 0..33 + 34, 35)
// ---------------------------------------------------------------------------

enum class FlightPhase : std::uint8_t {
    ColdAndDark = 0,
    EngineStart = 1,
    FloodedStartRecovery = 2,
    PostStartCheck = 3,
    TaxiToRunup = 4,
    RunupDiagnostics = 5,
    PlugBurnoff = 6,
    HoldShort = 7,
    Lineup = 8,
    TakeoffRoll = 9,
    Climb = 10,
    CruiseNavigation = 11,
    ApproachAndLanding = 12,
    InstrumentApproach = 13,
    HoldingPattern = 14,
    MissedApproach = 15,
    GoAround = 16,
    RolloutAndExit = 17,
    TaxiToParking = 18,
    ShutdownAndSecure = 19,
    AbortedTakeoff = 20,
    EFATOForcedLanding = 21,
    EngineOutGlide = 22,
    WaterDitching = 23,
    WeatherDiversion = 24,
    AirframeIcingEscape = 25,
    TrafficAvoidance = 26,
    RadarVectors = 27,
    UnusualAttitudeRecovery = 28,
    MissedApproachDiversion = 29,
    TaxiAbortToRamp = 30,
    EmergencyShutdown = 31,
    ConvectiveStormEscape = 32,
    ColdOilWarmup = 33,
    PreflightRejected = 34,
    ManualTakeover = 35,
};

inline constexpr std::array<detail::EnumNameEntry<FlightPhase, 36>, 36> kFlightPhaseTable = {{
    {FlightPhase::ColdAndDark, "ColdAndDark"},
    {FlightPhase::EngineStart, "EngineStart"},
    {FlightPhase::FloodedStartRecovery, "FloodedStartRecovery"},
    {FlightPhase::PostStartCheck, "PostStartCheck"},
    {FlightPhase::TaxiToRunup, "TaxiToRunup"},
    {FlightPhase::RunupDiagnostics, "RunupDiagnostics"},
    {FlightPhase::PlugBurnoff, "PlugBurnoff"},
    {FlightPhase::HoldShort, "HoldShort"},
    {FlightPhase::Lineup, "Lineup"},
    {FlightPhase::TakeoffRoll, "TakeoffRoll"},
    {FlightPhase::Climb, "Climb"},
    {FlightPhase::CruiseNavigation, "CruiseNavigation"},
    {FlightPhase::ApproachAndLanding, "ApproachAndLanding"},
    {FlightPhase::InstrumentApproach, "InstrumentApproach"},
    {FlightPhase::HoldingPattern, "HoldingPattern"},
    {FlightPhase::MissedApproach, "MissedApproach"},
    {FlightPhase::GoAround, "GoAround"},
    {FlightPhase::RolloutAndExit, "RolloutAndExit"},
    {FlightPhase::TaxiToParking, "TaxiToParking"},
    {FlightPhase::ShutdownAndSecure, "ShutdownAndSecure"},
    {FlightPhase::AbortedTakeoff, "AbortedTakeoff"},
    {FlightPhase::EFATOForcedLanding, "EFATOForcedLanding"},
    {FlightPhase::EngineOutGlide, "EngineOutGlide"},
    {FlightPhase::WaterDitching, "WaterDitching"},
    {FlightPhase::WeatherDiversion, "WeatherDiversion"},
    {FlightPhase::AirframeIcingEscape, "AirframeIcingEscape"},
    {FlightPhase::TrafficAvoidance, "TrafficAvoidance"},
    {FlightPhase::RadarVectors, "RadarVectors"},
    {FlightPhase::UnusualAttitudeRecovery, "UnusualAttitudeRecovery"},
    {FlightPhase::MissedApproachDiversion, "MissedApproachDiversion"},
    {FlightPhase::TaxiAbortToRamp, "TaxiAbortToRamp"},
    {FlightPhase::EmergencyShutdown, "EmergencyShutdown"},
    {FlightPhase::ConvectiveStormEscape, "ConvectiveStormEscape"},
    {FlightPhase::ColdOilWarmup, "ColdOilWarmup"},
    {FlightPhase::PreflightRejected, "PreflightRejected"},
    {FlightPhase::ManualTakeover, "ManualTakeover"},
}};

[[nodiscard]] constexpr std::string_view to_string(FlightPhase p) noexcept {
    return detail::lookup_enum_name(kFlightPhaseTable, p, "ColdAndDark");
}

[[nodiscard]] constexpr std::optional<FlightPhase> flight_phase_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kFlightPhaseTable, s);
}

[[nodiscard]] constexpr std::uint8_t flight_phase_to_wire_u8(FlightPhase p) noexcept {
    return static_cast<std::uint8_t>(p);
}

[[nodiscard]] constexpr FlightPhase flight_phase_from_wire_u8(std::uint8_t code) noexcept {
    if (code <= static_cast<std::uint8_t>(FlightPhase::ManualTakeover)) {
        return static_cast<FlightPhase>(code);
    }
    return FlightPhase::ColdAndDark;
}

[[nodiscard]] constexpr bool is_ground_phase(FlightPhase p) noexcept {
    switch (p) {
        case FlightPhase::ColdAndDark:
        case FlightPhase::EngineStart:
        case FlightPhase::FloodedStartRecovery:
        case FlightPhase::PostStartCheck:
        case FlightPhase::ColdOilWarmup:
        case FlightPhase::TaxiToRunup:
        case FlightPhase::RunupDiagnostics:
        case FlightPhase::PlugBurnoff:
        case FlightPhase::HoldShort:
        case FlightPhase::Lineup:
        case FlightPhase::RolloutAndExit:
        case FlightPhase::TaxiToParking:
        case FlightPhase::ShutdownAndSecure:
        case FlightPhase::AbortedTakeoff:
        case FlightPhase::TaxiAbortToRamp:
        case FlightPhase::EmergencyShutdown:
        case FlightPhase::PreflightRejected:
            return true;
        default:
            return false;
    }
}

[[nodiscard]] constexpr bool can_transition(FlightPhase from, FlightPhase to) noexcept {
    if (from == to) {
        return true;
    }
    if (to == FlightPhase::ColdAndDark) {
        return true;
    }
    if (from == FlightPhase::ManualTakeover || to == FlightPhase::ManualTakeover) {
        return true;
    }
    if (from == FlightPhase::UnusualAttitudeRecovery) {
        return to != FlightPhase::PreflightRejected;
    }

    switch (from) {
        case FlightPhase::ColdAndDark:
            return to == FlightPhase::EngineStart ||
                   to == FlightPhase::FloodedStartRecovery ||
                   to == FlightPhase::PreflightRejected ||
                   to == FlightPhase::CruiseNavigation ||
                   to == FlightPhase::InstrumentApproach ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::UnusualAttitudeRecovery;

        case FlightPhase::EngineStart:
            return to == FlightPhase::FloodedStartRecovery ||
                   to == FlightPhase::PostStartCheck ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::TaxiToRunup ||
                   to == FlightPhase::RunupDiagnostics ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::TaxiAbortToRamp;

        case FlightPhase::FloodedStartRecovery:
            return to == FlightPhase::EngineStart ||
                   to == FlightPhase::PostStartCheck ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::TaxiAbortToRamp;

        case FlightPhase::PostStartCheck:
        case FlightPhase::ColdOilWarmup:
            return to == FlightPhase::PostStartCheck ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::TaxiToRunup ||
                   to == FlightPhase::RunupDiagnostics ||
                   to == FlightPhase::HoldShort ||
                   to == FlightPhase::ShutdownAndSecure ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::UnusualAttitudeRecovery;

        case FlightPhase::TaxiToRunup:
            return to == FlightPhase::RunupDiagnostics ||
                   to == FlightPhase::PlugBurnoff ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::HoldShort ||
                   to == FlightPhase::Lineup ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure;

        case FlightPhase::RunupDiagnostics:
            return to == FlightPhase::PlugBurnoff ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::HoldShort ||
                   to == FlightPhase::Lineup ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure;

        case FlightPhase::PlugBurnoff:
            return to == FlightPhase::RunupDiagnostics ||
                   to == FlightPhase::ColdOilWarmup ||
                   to == FlightPhase::HoldShort ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure;

        case FlightPhase::HoldShort:
            return to == FlightPhase::RunupDiagnostics ||
                   to == FlightPhase::Lineup ||
                   to == FlightPhase::TakeoffRoll ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown;

        case FlightPhase::Lineup:
            return to == FlightPhase::TakeoffRoll ||
                   to == FlightPhase::HoldShort ||
                   to == FlightPhase::AbortedTakeoff ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::UnusualAttitudeRecovery;

        case FlightPhase::TakeoffRoll:
            return to == FlightPhase::Climb ||
                   to == FlightPhase::AbortedTakeoff ||
                   to == FlightPhase::EFATOForcedLanding ||
                   to == FlightPhase::EngineOutGlide ||
                   to == FlightPhase::WaterDitching ||
                   to == FlightPhase::UnusualAttitudeRecovery ||
                   to == FlightPhase::EmergencyShutdown;

        case FlightPhase::Climb:
        case FlightPhase::CruiseNavigation:
        case FlightPhase::ApproachAndLanding:
        case FlightPhase::InstrumentApproach:
        case FlightPhase::HoldingPattern:
        case FlightPhase::MissedApproach:
        case FlightPhase::GoAround:
        case FlightPhase::WeatherDiversion:
        case FlightPhase::MissedApproachDiversion:
        case FlightPhase::AirframeIcingEscape:
        case FlightPhase::ConvectiveStormEscape:
        case FlightPhase::TrafficAvoidance:
        case FlightPhase::RadarVectors:
            return to == FlightPhase::Climb ||
                   to == FlightPhase::CruiseNavigation ||
                   to == FlightPhase::ApproachAndLanding ||
                   to == FlightPhase::InstrumentApproach ||
                   to == FlightPhase::HoldingPattern ||
                   to == FlightPhase::MissedApproach ||
                   to == FlightPhase::GoAround ||
                   to == FlightPhase::RolloutAndExit ||
                   to == FlightPhase::TaxiToParking ||
                   to == FlightPhase::WeatherDiversion ||
                   to == FlightPhase::MissedApproachDiversion ||
                   to == FlightPhase::AirframeIcingEscape ||
                   to == FlightPhase::ConvectiveStormEscape ||
                   to == FlightPhase::TrafficAvoidance ||
                   to == FlightPhase::RadarVectors ||
                   to == FlightPhase::UnusualAttitudeRecovery ||
                   to == FlightPhase::EFATOForcedLanding ||
                   to == FlightPhase::EngineOutGlide ||
                   to == FlightPhase::WaterDitching;

        case FlightPhase::RolloutAndExit:
            return to == FlightPhase::TaxiToParking ||
                   to == FlightPhase::ShutdownAndSecure ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::GoAround ||
                   to == FlightPhase::ApproachAndLanding ||
                   to == FlightPhase::MissedApproachDiversion;

        case FlightPhase::TaxiToParking:
            return to == FlightPhase::RolloutAndExit ||
                   to == FlightPhase::ShutdownAndSecure ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::TaxiAbortToRamp;

        case FlightPhase::AbortedTakeoff:
            return to == FlightPhase::RolloutAndExit ||
                   to == FlightPhase::TaxiToParking ||
                   to == FlightPhase::TaxiAbortToRamp ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure;

        case FlightPhase::TaxiAbortToRamp:
            return to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure;

        case FlightPhase::EFATOForcedLanding:
        case FlightPhase::EngineOutGlide:
            return to == FlightPhase::EFATOForcedLanding ||
                   to == FlightPhase::EngineOutGlide ||
                   to == FlightPhase::WaterDitching ||
                   to == FlightPhase::Climb ||
                   to == FlightPhase::WeatherDiversion ||
                   to == FlightPhase::RolloutAndExit ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure ||
                   to == FlightPhase::UnusualAttitudeRecovery;

        case FlightPhase::WaterDitching:
            return to == FlightPhase::EFATOForcedLanding ||
                   to == FlightPhase::EngineOutGlide ||
                   to == FlightPhase::Climb ||
                   to == FlightPhase::WeatherDiversion ||
                   to == FlightPhase::EmergencyShutdown ||
                   to == FlightPhase::ShutdownAndSecure ||
                   to == FlightPhase::UnusualAttitudeRecovery;

        case FlightPhase::ShutdownAndSecure:
        case FlightPhase::EmergencyShutdown:
        case FlightPhase::PreflightRejected:
        case FlightPhase::UnusualAttitudeRecovery:
        case FlightPhase::ManualTakeover:
            return false;
    }
    return false;
}

inline constexpr bool transition_phase(FlightPhase& cur, FlightPhase next) noexcept {
    if (!can_transition(cur, next)) {
        return false;
    }
    cur = next;
    return true;
}

// ---------------------------------------------------------------------------
// 2. MissionOutcome & Validated State Machine
// ---------------------------------------------------------------------------

enum class MissionOutcome : std::uint8_t {
    IN_PROGRESS = 0,
    FLIGHT_COMPLETE = 1,
    DIVERSION_LANDING_SAFE = 2,
    EFATO_LANDING_SAFE = 3,
    DEAD_STICK_LANDING_SAFE = 4,
    WATER_DITCHING_SAFE = 5,
    DIVERTED_MAX_GO_AROUNDS = 6,
    MISSED_APPROACH_HOLD_ESTABLISHED = 7,
    PREFLIGHT_WB_REJECTED = 8,
    READY_FOR_TAKEOFF = 9,
    SHUTDOWN_COMPLETE = 10,
    ABORTED_TAKEOFF = 11,
    ABORTED_ENGINE_STALL = 12,
    ABORTED_LOW_OIL_PRESSURE = 13,
    ABORTED_PREFLIGHT = 14,
    ABORTED_START_FAILURE = 15,
    ABORTED_MAG_FAULT = 16,
    ABORTED_SYSTEM_FAULT = 17,
    SIMPLEX_SAFE_ENVELOPE_ACTIVE = 18,
};

inline constexpr std::array<detail::EnumNameEntry<MissionOutcome, 19>, 19> kMissionOutcomeTable = {{
    {MissionOutcome::IN_PROGRESS, "IN_PROGRESS"},
    {MissionOutcome::FLIGHT_COMPLETE, "FLIGHT_COMPLETE"},
    {MissionOutcome::DIVERSION_LANDING_SAFE, "DIVERSION_LANDING_SAFE"},
    {MissionOutcome::EFATO_LANDING_SAFE, "EFATO_LANDING_SAFE"},
    {MissionOutcome::DEAD_STICK_LANDING_SAFE, "DEAD_STICK_LANDING_SAFE"},
    {MissionOutcome::WATER_DITCHING_SAFE, "WATER_DITCHING_SAFE"},
    {MissionOutcome::DIVERTED_MAX_GO_AROUNDS, "DIVERTED_MAX_GO_AROUNDS"},
    {MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED, "MISSED_APPROACH_HOLD_ESTABLISHED"},
    {MissionOutcome::PREFLIGHT_WB_REJECTED, "PREFLIGHT_WB_REJECTED"},
    {MissionOutcome::READY_FOR_TAKEOFF, "READY_FOR_TAKEOFF"},
    {MissionOutcome::SHUTDOWN_COMPLETE, "SHUTDOWN_COMPLETE"},
    {MissionOutcome::ABORTED_TAKEOFF, "ABORTED_TAKEOFF"},
    {MissionOutcome::ABORTED_ENGINE_STALL, "ABORTED_ENGINE_STALL"},
    {MissionOutcome::ABORTED_LOW_OIL_PRESSURE, "ABORTED_LOW_OIL_PRESSURE"},
    {MissionOutcome::ABORTED_PREFLIGHT, "ABORTED_PREFLIGHT"},
    {MissionOutcome::ABORTED_START_FAILURE, "ABORTED_START_FAILURE"},
    {MissionOutcome::ABORTED_MAG_FAULT, "ABORTED_MAG_FAULT"},
    {MissionOutcome::ABORTED_SYSTEM_FAULT, "ABORTED_SYSTEM_FAULT"},
    {MissionOutcome::SIMPLEX_SAFE_ENVELOPE_ACTIVE, "SIMPLEX_SAFE_ENVELOPE_ACTIVE"},
}};

[[nodiscard]] constexpr std::string_view to_string(MissionOutcome o) noexcept {
    return detail::lookup_enum_name(kMissionOutcomeTable, o, "IN_PROGRESS");
}

[[nodiscard]] constexpr std::optional<MissionOutcome> mission_outcome_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kMissionOutcomeTable, s);
}

[[nodiscard]] constexpr bool is_terminal(MissionOutcome o) noexcept {
    switch (o) {
        case MissionOutcome::FLIGHT_COMPLETE:
        case MissionOutcome::DIVERSION_LANDING_SAFE:
        case MissionOutcome::EFATO_LANDING_SAFE:
        case MissionOutcome::DEAD_STICK_LANDING_SAFE:
        case MissionOutcome::WATER_DITCHING_SAFE:
        case MissionOutcome::PREFLIGHT_WB_REJECTED:
        case MissionOutcome::SHUTDOWN_COMPLETE:
        case MissionOutcome::ABORTED_TAKEOFF:
        case MissionOutcome::ABORTED_ENGINE_STALL:
        case MissionOutcome::ABORTED_LOW_OIL_PRESSURE:
        case MissionOutcome::ABORTED_PREFLIGHT:
        case MissionOutcome::ABORTED_START_FAILURE:
        case MissionOutcome::ABORTED_MAG_FAULT:
        case MissionOutcome::ABORTED_SYSTEM_FAULT:
        case MissionOutcome::SIMPLEX_SAFE_ENVELOPE_ACTIVE:
            return true;
        case MissionOutcome::IN_PROGRESS:
        case MissionOutcome::READY_FOR_TAKEOFF:
        case MissionOutcome::DIVERTED_MAX_GO_AROUNDS:
        case MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED:
            return false;
    }
    return true;
}

inline constexpr bool transition_outcome(MissionOutcome& cur, MissionOutcome next) noexcept {
    if (cur == next) {
        return true;
    }
    if (cur == MissionOutcome::SHUTDOWN_COMPLETE && next == MissionOutcome::FLIGHT_COMPLETE) {
        cur = next;
        return true;
    }
    if (is_terminal(cur)) {
        return false;
    }
    cur = next;
    return true;
}

inline constexpr void reset_outcome(MissionOutcome& cur) noexcept {
    cur = MissionOutcome::IN_PROGRESS;
}

// ---------------------------------------------------------------------------
// 3. ChecklistId & ChecklistRef
// ---------------------------------------------------------------------------

enum class ChecklistId : std::uint8_t {
    COLD_AND_DARK_STARTUP = 0,
    ENGINE_START = 1,
    COLD_OIL_WARMUP = 2,
    POST_START_CHECK = 3,
    TAXI_TO_RUNUP = 4,
    RUNUP_DIAGNOSTICS = 5,
    HIGH_ALTITUDE_TAKEOFF_LEAN = 6,
    BEFORE_TAKEOFF = 7,
    HOLD_SHORT = 8,
    LINEUP = 9,
    TAKEOFF_AND_CLIMB = 10,
    ABORTED_TAKEOFF = 11,
    CROSS_COUNTRY_CLIMB = 12,
    CRUISE_NAVIGATION = 13,
    CROSS_COUNTRY_DESCENT = 14,
    TERMINAL_RADAR_VECTORS = 15,
    TRAFFIC_PATTERN = 16,
    BEFORE_LANDING = 17,
    AFTER_LANDING = 18,
    MISSED_APPROACH_DIVERSION = 19,
    TAXI_TO_PARKING = 20,
    SHUTDOWN_AND_SECURE = 21,
    HOLDING_PATTERN = 22,
    MISSED_APPROACH = 23,
    MISSED_APPROACH_HOLD = 24,
    AIRBORNE_MISSION = 25,
    UNUSUAL_ATTITUDE_RECOVERY = 26,
    PREFLIGHT_WEIGHT_AND_BALANCE = 27,
    EFATO_EMERGENCY = 28,
    ENGINE_OUT_EMERGENCY = 29,
    WATER_DITCHING_EMERGENCY = 30,
    WEATHER_DIVERSION_ILS = 31,
    AIRFRAME_ICING_ESCAPE = 32,
    CONVECTIVE_STORM_ESCAPE = 33,
    MANUAL_FLIGHT = 34,
    FAR91113 = 35,
    IFR = 36,
    ILS = 37,
};

inline constexpr std::array<detail::EnumNameEntry<ChecklistId, 38>, 38> kChecklistIdTable = {{
    {ChecklistId::COLD_AND_DARK_STARTUP, "ColdAndDarkStartup"},
    {ChecklistId::ENGINE_START, "EngineStart"},
    {ChecklistId::COLD_OIL_WARMUP, "ColdOilWarmup"},
    {ChecklistId::POST_START_CHECK, "PostStartCheck"},
    {ChecklistId::TAXI_TO_RUNUP, "TaxiToRunup"},
    {ChecklistId::RUNUP_DIAGNOSTICS, "RunupDiagnostics"},
    {ChecklistId::HIGH_ALTITUDE_TAKEOFF_LEAN, "HighAltitudeTakeoffLean"},
    {ChecklistId::BEFORE_TAKEOFF, "BeforeTakeoff"},
    {ChecklistId::HOLD_SHORT, "HoldShort"},
    {ChecklistId::LINEUP, "Lineup"},
    {ChecklistId::TAKEOFF_AND_CLIMB, "TakeoffAndClimb"},
    {ChecklistId::ABORTED_TAKEOFF, "AbortedTakeoff"},
    {ChecklistId::CROSS_COUNTRY_CLIMB, "CrossCountryClimb"},
    {ChecklistId::CRUISE_NAVIGATION, "CruiseNavigation"},
    {ChecklistId::CROSS_COUNTRY_DESCENT, "CrossCountryDescent"},
    {ChecklistId::TERMINAL_RADAR_VECTORS, "TerminalRadarVectors"},
    {ChecklistId::TRAFFIC_PATTERN, "TrafficPattern"},
    {ChecklistId::BEFORE_LANDING, "BeforeLanding"},
    {ChecklistId::AFTER_LANDING, "AfterLanding"},
    {ChecklistId::MISSED_APPROACH_DIVERSION, "MissedApproachDiversion"},
    {ChecklistId::TAXI_TO_PARKING, "TaxiToParking"},
    {ChecklistId::SHUTDOWN_AND_SECURE, "ShutdownAndSecure"},
    {ChecklistId::HOLDING_PATTERN, "HoldingPattern"},
    {ChecklistId::MISSED_APPROACH, "MissedApproach"},
    {ChecklistId::MISSED_APPROACH_HOLD, "MissedApproachHold"},
    {ChecklistId::AIRBORNE_MISSION, "AirborneMission"},
    {ChecklistId::UNUSUAL_ATTITUDE_RECOVERY, "UnusualAttitudeRecovery"},
    {ChecklistId::PREFLIGHT_WEIGHT_AND_BALANCE, "PreflightWeightAndBalance"},
    {ChecklistId::EFATO_EMERGENCY, "EFATOEmergency"},
    {ChecklistId::ENGINE_OUT_EMERGENCY, "EngineOutEmergency"},
    {ChecklistId::WATER_DITCHING_EMERGENCY, "WaterDitchingEmergency"},
    {ChecklistId::WEATHER_DIVERSION_ILS, "WeatherDiversionILS"},
    {ChecklistId::AIRFRAME_ICING_ESCAPE, "AirframeIcingEscape"},
    {ChecklistId::CONVECTIVE_STORM_ESCAPE, "ConvectiveStormEscape"},
    {ChecklistId::MANUAL_FLIGHT, "ManualFlight"},
    {ChecklistId::FAR91113, "FAR91113"},
    {ChecklistId::IFR, "IFR"},
    {ChecklistId::ILS, "ILS"},
}};

[[nodiscard]] constexpr std::string_view to_string(ChecklistId c) noexcept {
    return detail::lookup_enum_name(kChecklistIdTable, c, "ColdAndDarkStartup");
}

[[nodiscard]] constexpr std::optional<ChecklistId> checklist_id_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kChecklistIdTable, s);
}

struct ChecklistRef {
    ChecklistId id = ChecklistId::COLD_AND_DARK_STARTUP;
    std::string detail;

    [[nodiscard]] bool operator==(const ChecklistRef& o) const noexcept = default;
};

[[nodiscard]] inline std::string to_wire_string(const ChecklistRef& ref) {
    std::string out(to_string(ref.id));
    if (!ref.detail.empty()) {
        out.push_back('_');
        out += ref.detail;
    }
    return out;
}

[[nodiscard]] inline std::optional<ChecklistRef> checklist_ref_from_string(std::string_view s) {
    if (const auto exact = checklist_id_from_string(s); exact.has_value()) {
        return ChecklistRef{*exact, {}};
    }
    auto has_non_ws = [](std::string_view sv) noexcept -> bool {
        for (const char ch : sv) {
            if (ch != ' ' && ch != '\t' && ch != '\r' && ch != '\n') {
                return true;
            }
        }
        return false;
    };
    if (s.starts_with("FAR91113_")) {
        const std::string_view detail = s.substr(9u);
        if (has_non_ws(detail)) {
            return ChecklistRef{ChecklistId::FAR91113, std::string(detail)};
        }
        return std::nullopt;
    }
    if (s.starts_with("IFR_")) {
        const std::string_view detail = s.substr(4u);
        if (has_non_ws(detail)) {
            return ChecklistRef{ChecklistId::IFR, std::string(detail)};
        }
        return std::nullopt;
    }
    if (s.starts_with("ILS_")) {
        const std::string_view detail = s.substr(4u);
        if (has_non_ws(detail)) {
            return ChecklistRef{ChecklistId::ILS, std::string(detail)};
        }
        return std::nullopt;
    }
    constexpr std::string_view kWbPrefix = "PreflightWeightAndBalance_";
    if (s.starts_with(kWbPrefix)) {
        const std::string_view detail = s.substr(kWbPrefix.size());
        if (has_non_ws(detail)) {
            return ChecklistRef{ChecklistId::PREFLIGHT_WEIGHT_AND_BALANCE, std::string(detail)};
        }
        return std::nullopt;
    }
    return std::nullopt;
}

// ---------------------------------------------------------------------------
// 4. AbortReason, ControlMode, EspPolicy, FieldOpsMode, Nav & Traffic Enums
// ---------------------------------------------------------------------------

enum class AbortReason : std::uint8_t {
    NONE = 0,
    ENGINE_START_FAILED = 1,
    LOW_OIL_PRESSURE = 2,
    PERSISTENT_MAG_FAULT = 3,
    POST_START_ENGINE_STALL = 4,
    PREFLIGHT_BUS_OR_FUEL_FAIL = 5,
    RUNUP_ENGINE_STALL = 6,
    RUNUP_SYSTEM_FAULT = 7,
    TAKEOFF_ROLL_ANOMALY = 8,
    MAX_GO_AROUNDS_EXCEEDED = 9,
    PREFLIGHT_WB_REJECTED = 10,
};

inline constexpr std::array<detail::EnumNameEntry<AbortReason, 11>, 11> kAbortReasonTable = {{
    {AbortReason::NONE, "NONE"},
    {AbortReason::ENGINE_START_FAILED, "ENGINE_START_FAILED"},
    {AbortReason::LOW_OIL_PRESSURE, "LOW_OIL_PRESSURE"},
    {AbortReason::PERSISTENT_MAG_FAULT, "PERSISTENT_MAG_FAULT"},
    {AbortReason::POST_START_ENGINE_STALL, "POST_START_ENGINE_STALL"},
    {AbortReason::PREFLIGHT_BUS_OR_FUEL_FAIL, "PREFLIGHT_BUS_OR_FUEL_FAIL"},
    {AbortReason::RUNUP_ENGINE_STALL, "RUNUP_ENGINE_STALL"},
    {AbortReason::RUNUP_SYSTEM_FAULT, "RUNUP_SYSTEM_FAULT"},
    {AbortReason::TAKEOFF_ROLL_ANOMALY, "TAKEOFF_ROLL_ANOMALY"},
    {AbortReason::MAX_GO_AROUNDS_EXCEEDED, "MAX_GO_AROUNDS_EXCEEDED"},
    {AbortReason::PREFLIGHT_WB_REJECTED, "PREFLIGHT_WB_REJECTED"},
}};

[[nodiscard]] constexpr std::string_view to_string(AbortReason r) noexcept {
    return detail::lookup_enum_name(kAbortReasonTable, r, "NONE");
}

[[nodiscard]] constexpr std::string_view to_wire_string(AbortReason r) noexcept {
    if (r == AbortReason::NONE) {
        return "";
    }
    return to_string(r);
}

[[nodiscard]] constexpr std::optional<AbortReason> abort_reason_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kAbortReasonTable, s);
}

struct AbortInfo {
    AbortReason reason = AbortReason::NONE;
    std::string detail;

    [[nodiscard]] bool has_reason() const noexcept { return reason != AbortReason::NONE; }
    [[nodiscard]] bool operator==(const AbortInfo& o) const noexcept = default;
};

enum class ControlMode : std::uint8_t {
    AUTONOMOUS = 0,
    MANUAL = 1,
};

inline constexpr std::array<detail::EnumNameEntry<ControlMode, 2>, 2> kControlModeTable = {{
    {ControlMode::AUTONOMOUS, "AUTONOMOUS"},
    {ControlMode::MANUAL, "MANUAL"},
}};

[[nodiscard]] constexpr std::string_view to_string(ControlMode m) noexcept {
    return detail::lookup_enum_name(kControlModeTable, m, "AUTONOMOUS");
}

[[nodiscard]] constexpr std::optional<ControlMode> control_mode_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kControlModeTable, s);
}

enum class EspPolicy : std::uint8_t {
    DISABLED = 0,
    ENABLED = 1,
};

inline constexpr std::array<detail::EnumNameEntry<EspPolicy, 2>, 2> kEspPolicyTable = {{
    {EspPolicy::DISABLED, "DISABLED"},
    {EspPolicy::ENABLED, "ENABLED"},
}};

[[nodiscard]] constexpr std::string_view to_string(EspPolicy p) noexcept {
    return detail::lookup_enum_name(kEspPolicyTable, p, "ENABLED");
}

[[nodiscard]] constexpr std::optional<EspPolicy> esp_policy_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kEspPolicyTable, s);
}

enum class FieldOpsMode : std::uint8_t {
    NORMAL = 0,
    SHORT_FIELD = 1,
    SOFT_FIELD = 2,
    AUTO = 3,
};

inline constexpr std::array<detail::EnumNameEntry<FieldOpsMode, 4>, 4> kFieldOpsModeTable = {{
    {FieldOpsMode::NORMAL, "NORMAL"},
    {FieldOpsMode::SHORT_FIELD, "SHORT_FIELD"},
    {FieldOpsMode::SOFT_FIELD, "SOFT_FIELD"},
    {FieldOpsMode::AUTO, "AUTO"},
}};

[[nodiscard]] constexpr std::string_view to_string(FieldOpsMode m) noexcept {
    return detail::lookup_enum_name(kFieldOpsModeTable, m, "NORMAL");
}

[[nodiscard]] constexpr std::optional<FieldOpsMode> field_ops_mode_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kFieldOpsModeTable, s);
}

[[nodiscard]] constexpr std::uint8_t field_ops_mode_to_wire_u8(FieldOpsMode m) noexcept {
    switch (m) {
        case FieldOpsMode::SHORT_FIELD: return 1u;
        case FieldOpsMode::SOFT_FIELD: return 2u;
        case FieldOpsMode::NORMAL:
        case FieldOpsMode::AUTO:
            return 0u;
    }
    return 0u;
}

enum class NavCdiSource : std::uint8_t {
    GPS = 0,
    ILS = 1,
    VOR = 2,
    LPV = 3,
    LNAV = 4,
};

inline constexpr std::array<detail::EnumNameEntry<NavCdiSource, 5>, 5> kNavCdiSourceTable = {{
    {NavCdiSource::GPS, "GPS"},
    {NavCdiSource::ILS, "ILS"},
    {NavCdiSource::VOR, "VOR"},
    {NavCdiSource::LPV, "LPV"},
    {NavCdiSource::LNAV, "LNAV"},
}};

[[nodiscard]] constexpr std::string_view to_string(NavCdiSource s) noexcept {
    return detail::lookup_enum_name(kNavCdiSourceTable, s, "GPS");
}

[[nodiscard]] constexpr std::optional<NavCdiSource> nav_cdi_source_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kNavCdiSourceTable, s);
}

enum class NavPositionSource : std::uint8_t {
    GPS = 0,
    VOR_DME = 1,
    DR = 2,
};

inline constexpr std::array<detail::EnumNameEntry<NavPositionSource, 3>, 3>
    kNavPositionSourceTable = {{
        {NavPositionSource::GPS, "GPS"},
        {NavPositionSource::VOR_DME, "VOR_DME"},
        {NavPositionSource::DR, "DR"},
    }};

[[nodiscard]] constexpr std::string_view to_string(NavPositionSource s) noexcept {
    return detail::lookup_enum_name(kNavPositionSourceTable, s, "GPS");
}

[[nodiscard]] constexpr std::optional<NavPositionSource> nav_position_source_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kNavPositionSourceTable, s);
}

enum class TrafficAlertLevel : std::uint8_t {
    NONE = 0,
    PROXIMITY = 1,
    TA = 2,
    RA = 3,
};

inline constexpr std::array<detail::EnumNameEntry<TrafficAlertLevel, 4>, 4>
    kTrafficAlertLevelTable = {{
        {TrafficAlertLevel::NONE, "NONE"},
        {TrafficAlertLevel::PROXIMITY, "PROXIMITY"},
        {TrafficAlertLevel::TA, "TA"},
        {TrafficAlertLevel::RA, "RA"},
    }};

[[nodiscard]] constexpr std::string_view to_string(TrafficAlertLevel l) noexcept {
    return detail::lookup_enum_name(kTrafficAlertLevelTable, l, "NONE");
}

[[nodiscard]] constexpr std::optional<TrafficAlertLevel> traffic_alert_level_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kTrafficAlertLevelTable, s);
}

enum class VorToFrom : std::uint8_t {
    OFF = 0,
    TO = 1,
    FROM = 2,
};

inline constexpr std::array<detail::EnumNameEntry<VorToFrom, 3>, 3> kVorToFromTable = {{
    {VorToFrom::OFF, "OFF"},
    {VorToFrom::TO, "TO"},
    {VorToFrom::FROM, "FROM"},
}};

[[nodiscard]] constexpr std::string_view to_string(VorToFrom v) noexcept {
    return detail::lookup_enum_name(kVorToFromTable, v, "OFF");
}

[[nodiscard]] constexpr std::optional<VorToFrom> vor_to_from_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kVorToFromTable, s);
}

enum class LateralDirection : std::uint8_t {
    LEFT = 0,
    RIGHT = 1,
};

inline constexpr std::array<detail::EnumNameEntry<LateralDirection, 2>, 2>
    kLateralDirectionTable = {{
        {LateralDirection::LEFT, "LEFT"},
        {LateralDirection::RIGHT, "RIGHT"},
    }};

[[nodiscard]] constexpr std::string_view to_string(LateralDirection d) noexcept {
    return detail::lookup_enum_name(kLateralDirectionTable, d, "LEFT");
}

[[nodiscard]] constexpr std::optional<LateralDirection> lateral_direction_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kLateralDirectionTable, s);
}

// ---------------------------------------------------------------------------
// 5. SurfaceType, ObstacleKind, AirspaceClass, Procedures, Terrain, Radio
// ---------------------------------------------------------------------------

enum class SurfaceType : std::uint8_t {
    ASPHALT = 0,
    CONCRETE = 1,
    TURF = 2,
    GRASS = 3,
    GRAVEL = 4,
    DIRT = 5,
    DIRT_LEVEE = 6,
    HIGHWAY = 7,
    WATER = 8,
    MEADOW = 9,
    PASTURE = 10,
    AG_FIELD = 11,
};

inline constexpr std::array<detail::EnumNameEntry<SurfaceType, 12>, 12> kSurfaceTypeTable = {{
    {SurfaceType::ASPHALT, "ASPHALT"},
    {SurfaceType::CONCRETE, "CONCRETE"},
    {SurfaceType::TURF, "TURF"},
    {SurfaceType::GRASS, "GRASS"},
    {SurfaceType::GRAVEL, "GRAVEL"},
    {SurfaceType::DIRT, "DIRT"},
    {SurfaceType::DIRT_LEVEE, "DIRT_LEVEE"},
    {SurfaceType::HIGHWAY, "HIGHWAY"},
    {SurfaceType::WATER, "WATER"},
    {SurfaceType::MEADOW, "MEADOW"},
    {SurfaceType::PASTURE, "PASTURE"},
    {SurfaceType::AG_FIELD, "AG_FIELD"},
}};

[[nodiscard]] constexpr std::string_view to_string(SurfaceType s) noexcept {
    return detail::lookup_enum_name(kSurfaceTypeTable, s, "ASPHALT");
}

[[nodiscard]] constexpr std::optional<SurfaceType> surface_type_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kSurfaceTypeTable, s);
}

[[nodiscard]] constexpr LsfbRunwaySurface_t surface_to_lsfb(SurfaceType s) noexcept {
    switch (s) {
        case SurfaceType::ASPHALT: return LSFB_SURF_ASPHALT;
        case SurfaceType::CONCRETE: return LSFB_SURF_CONCRETE;
        case SurfaceType::TURF:
        case SurfaceType::GRASS:
        case SurfaceType::MEADOW:
        case SurfaceType::PASTURE:
        case SurfaceType::AG_FIELD:
            return LSFB_SURF_TURF;
        case SurfaceType::GRAVEL: return LSFB_SURF_GRAVEL;
        case SurfaceType::DIRT:
        case SurfaceType::DIRT_LEVEE:
            return LSFB_SURF_DIRT;
        case SurfaceType::HIGHWAY: return LSFB_SURF_HIGHWAY;
        case SurfaceType::WATER: return LSFB_SURF_WATER;
    }
    return LSFB_SURF_ASPHALT;
}

enum class ObstacleKind : std::uint8_t {
    TOWER = 0,
    HANGAR = 1,
    TERMINAL = 2,
    SKYSCRAPER = 3,
    BRIDGE = 4,
    MAST = 5,
    TREES = 6,
};

inline constexpr std::array<detail::EnumNameEntry<ObstacleKind, 7>, 7> kObstacleKindTable = {{
    {ObstacleKind::TOWER, "TOWER"},
    {ObstacleKind::HANGAR, "HANGAR"},
    {ObstacleKind::TERMINAL, "TERMINAL"},
    {ObstacleKind::SKYSCRAPER, "SKYSCRAPER"},
    {ObstacleKind::BRIDGE, "BRIDGE"},
    {ObstacleKind::MAST, "MAST"},
    {ObstacleKind::TREES, "TREES"},
}};

[[nodiscard]] constexpr std::string_view to_string(ObstacleKind k) noexcept {
    return detail::lookup_enum_name(kObstacleKindTable, k, "TOWER");
}

[[nodiscard]] constexpr std::optional<ObstacleKind> obstacle_kind_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kObstacleKindTable, s);
}

enum class AirspaceClass : std::uint8_t {
    B = 0,
    C = 1,
    D = 2,
    RESTRICTED = 3,
    E = 4,
    G = 5,
};

inline constexpr std::array<detail::EnumNameEntry<AirspaceClass, 6>, 6> kAirspaceClassTable = {{
    {AirspaceClass::B, "B"},
    {AirspaceClass::C, "C"},
    {AirspaceClass::D, "D"},
    {AirspaceClass::RESTRICTED, "RESTRICTED"},
    {AirspaceClass::E, "E"},
    {AirspaceClass::G, "G"},
}};

[[nodiscard]] constexpr std::string_view to_string(AirspaceClass c) noexcept {
    return detail::lookup_enum_name(kAirspaceClassTable, c, "B");
}

[[nodiscard]] constexpr std::optional<AirspaceClass> airspace_class_opt_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kAirspaceClassTable, s);
}

enum class ApproachFixRole : std::uint8_t {
    IAF = 0,
    IF = 1,
    FAF = 2,
    STEPDOWN = 3,
    MAP = 4,
    MAHP = 5,
    FINAL = 6,
};

inline constexpr std::array<detail::EnumNameEntry<ApproachFixRole, 7>, 7>
    kApproachFixRoleTable = {{
        {ApproachFixRole::IAF, "IAF"},
        {ApproachFixRole::IF, "IF"},
        {ApproachFixRole::FAF, "FAF"},
        {ApproachFixRole::STEPDOWN, "STEPDOWN"},
        {ApproachFixRole::MAP, "MAP"},
        {ApproachFixRole::MAHP, "MAHP"},
        {ApproachFixRole::FINAL, "FINAL"},
    }};

[[nodiscard]] constexpr std::string_view to_string(ApproachFixRole r) noexcept {
    return detail::lookup_enum_name(kApproachFixRoleTable, r, "IAF");
}

[[nodiscard]] constexpr std::optional<ApproachFixRole> approach_fix_role_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kApproachFixRoleTable, s);
}

enum class HoldingNavSource : std::uint8_t {
    GPS = 0,
    VOR = 1,
    VOR_DME = 2,
};

inline constexpr std::array<detail::EnumNameEntry<HoldingNavSource, 3>, 3>
    kHoldingNavSourceTable = {{
        {HoldingNavSource::GPS, "GPS"},
        {HoldingNavSource::VOR, "VOR"},
        {HoldingNavSource::VOR_DME, "VOR_DME"},
    }};

[[nodiscard]] constexpr std::string_view to_string(HoldingNavSource s) noexcept {
    return detail::lookup_enum_name(kHoldingNavSourceTable, s, "GPS");
}

[[nodiscard]] constexpr std::optional<HoldingNavSource> holding_nav_source_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kHoldingNavSourceTable, s);
}

enum class RnavGuidanceMode : std::uint8_t {
    TERM = 0,
    LNAV = 1,
    LPV = 2,
};

inline constexpr std::array<detail::EnumNameEntry<RnavGuidanceMode, 3>, 3>
    kRnavGuidanceModeTable = {{
        {RnavGuidanceMode::TERM, "TERM"},
        {RnavGuidanceMode::LNAV, "LNAV"},
        {RnavGuidanceMode::LPV, "LPV"},
    }};

[[nodiscard]] constexpr std::string_view to_string(RnavGuidanceMode m) noexcept {
    return detail::lookup_enum_name(kRnavGuidanceModeTable, m, "TERM");
}

[[nodiscard]] constexpr std::optional<RnavGuidanceMode> rnav_guidance_mode_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kRnavGuidanceModeTable, s);
}

enum class EmergencySiteType : std::uint8_t {
    RUNWAY = 0,
    EMERGENCY_FIELD = 1,
    FORWARD_CORRIDOR = 2,
    WATER_DITCHING = 3,
};

inline constexpr std::array<detail::EnumNameEntry<EmergencySiteType, 4>, 4>
    kEmergencySiteTypeTable = {{
        {EmergencySiteType::RUNWAY, "RUNWAY"},
        {EmergencySiteType::EMERGENCY_FIELD, "EMERGENCY_FIELD"},
        {EmergencySiteType::FORWARD_CORRIDOR, "FORWARD_CORRIDOR"},
        {EmergencySiteType::WATER_DITCHING, "WATER_DITCHING"},
    }};

[[nodiscard]] constexpr std::string_view to_string(EmergencySiteType t) noexcept {
    return detail::lookup_enum_name(kEmergencySiteTypeTable, t, "RUNWAY");
}

[[nodiscard]] constexpr std::optional<EmergencySiteType> emergency_site_type_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kEmergencySiteTypeTable, s);
}

enum class TerrainLod : std::uint8_t {
    REGIONAL = 0,
    LOCAL = 1,
};

inline constexpr std::array<detail::EnumNameEntry<TerrainLod, 2>, 2> kTerrainLodTable = {{
    {TerrainLod::REGIONAL, "regional"},
    {TerrainLod::LOCAL, "local"},
}};

[[nodiscard]] constexpr std::string_view to_string(TerrainLod lod) noexcept {
    return detail::lookup_enum_name(kTerrainLodTable, lod, "regional");
}

[[nodiscard]] constexpr std::optional<TerrainLod> terrain_lod_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kTerrainLodTable, s);
}

// ---------------------------------------------------------------------------
// 6. Checkride, Replay, Radio, Pattern, Holding & Diversion Enums
// ---------------------------------------------------------------------------

enum class ViolationSeverity : std::uint8_t {
    WARNING = 0,
    FAIL = 1,
};

inline constexpr std::array<detail::EnumNameEntry<ViolationSeverity, 2>, 2>
    kViolationSeverityTable = {{
        {ViolationSeverity::WARNING, "WARNING"},
        {ViolationSeverity::FAIL, "FAIL"},
    }};

[[nodiscard]] constexpr std::string_view to_string(ViolationSeverity s) noexcept {
    return detail::lookup_enum_name(kViolationSeverityTable, s, "FAIL");
}

[[nodiscard]] constexpr std::optional<ViolationSeverity> violation_severity_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kViolationSeverityTable, s);
}

enum class ViolationCode : std::uint8_t {
    FCC_NON_FINITE_ACTUATOR = 0,
    FCC_FAULT_ISOLATION_TIMEOUT = 1,
    VNE_EXCEEDED = 2,
    VFE_30_EXCEEDED = 3,
    VFE_10_EXCEEDED = 4,
    MAX_G_EXCEEDED = 5,
    MIN_G_EXCEEDED = 6,
    AERODYNAMIC_STALL = 7,
    SEVERE_AIRFRAME_ICING_UNMITIGATED = 8,
    ENGINE_CHT_REDLINE_EXCEEDED = 9,
    ENGINE_OIL_TEMP_REDLINE_EXCEEDED = 10,
    COLD_OIL_RPM_ABUSE = 11,
    CONVECTIVE_CORE_PENETRATION = 12,
    TURBULENCE_VA_EXCEEDED = 13,
    WEIGHT_BALANCE_ENVELOPE_EXCEEDED = 14,
    AVIONICS_ON_DURING_START = 15,
    OIL_PRESSURE_TIMEOUT = 16,
    OBSTACLE_COLLISION = 17,
    TERRAIN_CFIT_IMPACT = 18,
    RESTRICTED_AIRSPACE_BUST = 19,
    CLASS_B_AIRSPACE_BUST = 20,
    CLASS_C_AIRSPACE_BUST = 21,
    ATC_HANDOFF_MISSED = 22,
    GROUND_TRAFFIC_COLLISION = 23,
    NEAR_MIDAIR_COLLISION = 24,
    HOLD_SHORT_BUST = 25,
    TOUCHDOWN_ZONE_MISSED = 26,
    TOUCHDOWN_CENTERLINE_OFFSET = 27,
    TOUCHDOWN_CRAB_EXCESSIVE = 28,
    HARD_LANDING = 29,
    FUEL_IMBALANCE_EXCESSIVE = 30,
    RUNWAY_EXCURSION = 31,
    TAXI_TURN_OVERSPEED = 32,
    TAXI_STRAIGHT_OVERSPEED = 33,
    TAXI_ROUTE_DEVIATION = 34,
    CRUISE_ALTITUDE_DEVIATION = 35,
    CRUISE_AIRSPEED_DEVIATION = 36,
    CRUISE_HEADING_DEVIATION = 37,
    TAXI_CENTERLINE_DEVIATION = 38,
    HIGH_DA_MIXTURE_NOT_LEANED = 39,
    NOT_COLD_AND_DARK = 40,
    RUNUP_INCOMPLETE = 41,
    NO_TAKEOFF = 42,
    NO_RUNWAY_LANDING = 43,
    CARB_HEAT_NOT_USED_APPROACH = 44,
    NO_RUNWAY_EXIT = 45,
    NOT_RETURNED_TO_PARKING = 46,
    NOT_SHUTDOWN_SECURED = 47,
};

inline constexpr std::array<detail::EnumNameEntry<ViolationCode, 48>, 48> kViolationCodeTable = {{
    {ViolationCode::FCC_NON_FINITE_ACTUATOR, "FCC_NON_FINITE_ACTUATOR"},
    {ViolationCode::FCC_FAULT_ISOLATION_TIMEOUT, "FCC_FAULT_ISOLATION_TIMEOUT"},
    {ViolationCode::VNE_EXCEEDED, "VNE_EXCEEDED"},
    {ViolationCode::VFE_30_EXCEEDED, "VFE_30_EXCEEDED"},
    {ViolationCode::VFE_10_EXCEEDED, "VFE_10_EXCEEDED"},
    {ViolationCode::MAX_G_EXCEEDED, "MAX_G_EXCEEDED"},
    {ViolationCode::MIN_G_EXCEEDED, "MIN_G_EXCEEDED"},
    {ViolationCode::AERODYNAMIC_STALL, "AERODYNAMIC_STALL"},
    {ViolationCode::SEVERE_AIRFRAME_ICING_UNMITIGATED, "SEVERE_AIRFRAME_ICING_UNMITIGATED"},
    {ViolationCode::ENGINE_CHT_REDLINE_EXCEEDED, "ENGINE_CHT_REDLINE_EXCEEDED"},
    {ViolationCode::ENGINE_OIL_TEMP_REDLINE_EXCEEDED, "ENGINE_OIL_TEMP_REDLINE_EXCEEDED"},
    {ViolationCode::COLD_OIL_RPM_ABUSE, "COLD_OIL_RPM_ABUSE"},
    {ViolationCode::CONVECTIVE_CORE_PENETRATION, "CONVECTIVE_CORE_PENETRATION"},
    {ViolationCode::TURBULENCE_VA_EXCEEDED, "TURBULENCE_VA_EXCEEDED"},
    {ViolationCode::WEIGHT_BALANCE_ENVELOPE_EXCEEDED, "WEIGHT_BALANCE_ENVELOPE_EXCEEDED"},
    {ViolationCode::AVIONICS_ON_DURING_START, "AVIONICS_ON_DURING_START"},
    {ViolationCode::OIL_PRESSURE_TIMEOUT, "OIL_PRESSURE_TIMEOUT"},
    {ViolationCode::OBSTACLE_COLLISION, "OBSTACLE_COLLISION"},
    {ViolationCode::TERRAIN_CFIT_IMPACT, "TERRAIN_CFIT_IMPACT"},
    {ViolationCode::RESTRICTED_AIRSPACE_BUST, "RESTRICTED_AIRSPACE_BUST"},
    {ViolationCode::CLASS_B_AIRSPACE_BUST, "CLASS_B_AIRSPACE_BUST"},
    {ViolationCode::CLASS_C_AIRSPACE_BUST, "CLASS_C_AIRSPACE_BUST"},
    {ViolationCode::ATC_HANDOFF_MISSED, "ATC_HANDOFF_MISSED"},
    {ViolationCode::GROUND_TRAFFIC_COLLISION, "GROUND_TRAFFIC_COLLISION"},
    {ViolationCode::NEAR_MIDAIR_COLLISION, "NEAR_MIDAIR_COLLISION"},
    {ViolationCode::HOLD_SHORT_BUST, "HOLD_SHORT_BUST"},
    {ViolationCode::TOUCHDOWN_ZONE_MISSED, "TOUCHDOWN_ZONE_MISSED"},
    {ViolationCode::TOUCHDOWN_CENTERLINE_OFFSET, "TOUCHDOWN_CENTERLINE_OFFSET"},
    {ViolationCode::TOUCHDOWN_CRAB_EXCESSIVE, "TOUCHDOWN_CRAB_EXCESSIVE"},
    {ViolationCode::HARD_LANDING, "HARD_LANDING"},
    {ViolationCode::FUEL_IMBALANCE_EXCESSIVE, "FUEL_IMBALANCE_EXCESSIVE"},
    {ViolationCode::RUNWAY_EXCURSION, "RUNWAY_EXCURSION"},
    {ViolationCode::TAXI_TURN_OVERSPEED, "TAXI_TURN_OVERSPEED"},
    {ViolationCode::TAXI_STRAIGHT_OVERSPEED, "TAXI_STRAIGHT_OVERSPEED"},
    {ViolationCode::TAXI_ROUTE_DEVIATION, "TAXI_ROUTE_DEVIATION"},
    {ViolationCode::CRUISE_ALTITUDE_DEVIATION, "CRUISE_ALTITUDE_DEVIATION"},
    {ViolationCode::CRUISE_AIRSPEED_DEVIATION, "CRUISE_AIRSPEED_DEVIATION"},
    {ViolationCode::CRUISE_HEADING_DEVIATION, "CRUISE_HEADING_DEVIATION"},
    {ViolationCode::TAXI_CENTERLINE_DEVIATION, "TAXI_CENTERLINE_DEVIATION"},
    {ViolationCode::HIGH_DA_MIXTURE_NOT_LEANED, "HIGH_DA_MIXTURE_NOT_LEANED"},
    {ViolationCode::NOT_COLD_AND_DARK, "NOT_COLD_AND_DARK"},
    {ViolationCode::RUNUP_INCOMPLETE, "RUNUP_INCOMPLETE"},
    {ViolationCode::NO_TAKEOFF, "NO_TAKEOFF"},
    {ViolationCode::NO_RUNWAY_LANDING, "NO_RUNWAY_LANDING"},
    {ViolationCode::CARB_HEAT_NOT_USED_APPROACH, "CARB_HEAT_NOT_USED_APPROACH"},
    {ViolationCode::NO_RUNWAY_EXIT, "NO_RUNWAY_EXIT"},
    {ViolationCode::NOT_RETURNED_TO_PARKING, "NOT_RETURNED_TO_PARKING"},
    {ViolationCode::NOT_SHUTDOWN_SECURED, "NOT_SHUTDOWN_SECURED"},
}};

[[nodiscard]] constexpr std::string_view to_string(ViolationCode c) noexcept {
    return detail::lookup_enum_name(kViolationCodeTable, c, "VNE_EXCEEDED");
}

[[nodiscard]] constexpr std::optional<ViolationCode> violation_code_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kViolationCodeTable, s);
}

enum class TouchdownKind : std::uint8_t {
    RUNWAY = 0,
    OFF_FIELD = 1,
    WATER_DITCHING = 2,
};

inline constexpr std::array<detail::EnumNameEntry<TouchdownKind, 3>, 3> kTouchdownKindTable = {{
    {TouchdownKind::RUNWAY, "RUNWAY"},
    {TouchdownKind::OFF_FIELD, "OFF_FIELD"},
    {TouchdownKind::WATER_DITCHING, "WATER_DITCHING"},
}};

[[nodiscard]] constexpr std::string_view to_string(TouchdownKind k) noexcept {
    return detail::lookup_enum_name(kTouchdownKindTable, k, "RUNWAY");
}

[[nodiscard]] constexpr std::optional<TouchdownKind> touchdown_kind_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kTouchdownKindTable, s);
}

enum class HighlightKind : std::uint8_t {
    MILESTONE = 0,
    WARNING = 1,
    EMERGENCY = 2,
    RECOVERY = 3,
    SUCCESS = 4,
};

inline constexpr std::array<detail::EnumNameEntry<HighlightKind, 5>, 5> kHighlightKindTable = {{
    {HighlightKind::MILESTONE, "milestone"},
    {HighlightKind::WARNING, "warning"},
    {HighlightKind::EMERGENCY, "emergency"},
    {HighlightKind::RECOVERY, "recovery"},
    {HighlightKind::SUCCESS, "success"},
}};

[[nodiscard]] constexpr std::string_view to_string(HighlightKind k) noexcept {
    return detail::lookup_enum_name(kHighlightKindTable, k, "milestone");
}

[[nodiscard]] constexpr std::optional<HighlightKind> highlight_kind_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kHighlightKindTable, s);
}

enum class RadioDirection : std::uint8_t {
    TX = 0,
    RX = 1,
};

inline constexpr std::array<detail::EnumNameEntry<RadioDirection, 2>, 2> kRadioDirectionTable = {{
    {RadioDirection::TX, "TX"},
    {RadioDirection::RX, "RX"},
}};

[[nodiscard]] constexpr std::string_view to_string(RadioDirection d) noexcept {
    return detail::lookup_enum_name(kRadioDirectionTable, d, "TX");
}

[[nodiscard]] constexpr std::optional<RadioDirection> radio_direction_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kRadioDirectionTable, s);
}

enum class PatternEntryMode : std::uint8_t {
    AUTO = 0,
    DIRECT = 1,
    ENTRY_45_DOWNWIND = 2,
    OVERHEAD_TEARDROP = 3,
};

inline constexpr std::array<detail::EnumNameEntry<PatternEntryMode, 4>, 4>
    kPatternEntryModeTable = {{
        {PatternEntryMode::AUTO, "AUTO"},
        {PatternEntryMode::DIRECT, "DIRECT"},
        {PatternEntryMode::ENTRY_45_DOWNWIND, "45_DOWNWIND"},
        {PatternEntryMode::OVERHEAD_TEARDROP, "OVERHEAD_TEARDROP"},
    }};

[[nodiscard]] constexpr std::string_view to_string(PatternEntryMode m) noexcept {
    return detail::lookup_enum_name(kPatternEntryModeTable, m, "AUTO");
}

[[nodiscard]] constexpr std::optional<PatternEntryMode> pattern_entry_mode_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kPatternEntryModeTable, s);
}

enum class HoldingEntryType : std::uint8_t {
    NONE = 0,
    DIRECT = 1,
    PARALLEL = 2,
    TEARDROP = 3,
};

inline constexpr std::array<detail::EnumNameEntry<HoldingEntryType, 4>, 4>
    kHoldingEntryTypeTable = {{
        {HoldingEntryType::NONE, "NONE"},
        {HoldingEntryType::DIRECT, "DIRECT"},
        {HoldingEntryType::PARALLEL, "PARALLEL"},
        {HoldingEntryType::TEARDROP, "TEARDROP"},
    }};

[[nodiscard]] constexpr std::string_view to_string(HoldingEntryType e) noexcept {
    return detail::lookup_enum_name(kHoldingEntryTypeTable, e, "NONE");
}

[[nodiscard]] constexpr std::string_view to_wire_string(HoldingEntryType e) noexcept {
    if (e == HoldingEntryType::NONE) {
        return "";
    }
    return to_string(e);
}

[[nodiscard]] constexpr std::optional<HoldingEntryType> holding_entry_type_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value_icase(kHoldingEntryTypeTable, s);
}

enum class DiversionReason : std::uint8_t {
    VFR_INTO_IMC = 0,
    IMC_DESTINATION_ILS = 1,
    IMC_ILS_APPROACH = 2,
    EXCESSIVE_CROSSWIND = 3,
    EXCESSIVE_CROSSWIND_LIMIT = 4,
    BALKED_LANDING_GUST = 5,
    WIND_SHEAR_ESCAPE = 6,
    LOW_OIL_PRESSURE = 7,
    AIRFRAME_ICING_WARM_VALLEY_DIVERSION = 8,
    ALTERNATE_BELOW_ILS_MINIMUMS = 9,
    DESTINATION_CONVECTIVE_STORM = 10,
    MAX_GO_AROUNDS = 11,
    CONVECTIVE_WEATHER = 12,
};

inline constexpr std::array<detail::EnumNameEntry<DiversionReason, 13>, 13>
    kDiversionReasonTable = {{
        {DiversionReason::VFR_INTO_IMC, "VFR_INTO_IMC"},
        {DiversionReason::IMC_DESTINATION_ILS, "IMC_DESTINATION_ILS"},
        {DiversionReason::IMC_ILS_APPROACH, "IMC_ILS_APPROACH"},
        {DiversionReason::EXCESSIVE_CROSSWIND, "EXCESSIVE_CROSSWIND"},
        {DiversionReason::EXCESSIVE_CROSSWIND_LIMIT, "EXCESSIVE_CROSSWIND_LIMIT"},
        {DiversionReason::BALKED_LANDING_GUST, "BALKED_LANDING_GUST"},
        {DiversionReason::WIND_SHEAR_ESCAPE, "WIND_SHEAR_ESCAPE"},
        {DiversionReason::LOW_OIL_PRESSURE, "LOW_OIL_PRESSURE"},
        {DiversionReason::AIRFRAME_ICING_WARM_VALLEY_DIVERSION,
         "AIRFRAME_ICING_WARM_VALLEY_DIVERSION"},
        {DiversionReason::ALTERNATE_BELOW_ILS_MINIMUMS, "ALTERNATE_BELOW_ILS_MINIMUMS"},
        {DiversionReason::DESTINATION_CONVECTIVE_STORM, "DESTINATION_CONVECTIVE_STORM"},
        {DiversionReason::MAX_GO_AROUNDS, "MAX_GO_AROUNDS"},
        {DiversionReason::CONVECTIVE_WEATHER, "CONVECTIVE_WEATHER"},
    }};

[[nodiscard]] constexpr std::string_view to_string(DiversionReason r) noexcept {
    return detail::lookup_enum_name(kDiversionReasonTable, r, "VFR_INTO_IMC");
}

[[nodiscard]] constexpr std::optional<DiversionReason> diversion_reason_from_string(
    std::string_view s) noexcept {
    return detail::lookup_enum_value(kDiversionReasonTable, s);
}

// ---------------------------------------------------------------------------
// 7. Generic template from_string<E>(std::string_view) specializations
// ---------------------------------------------------------------------------

template <typename EnumT>
[[nodiscard]] constexpr std::optional<EnumT> from_string(std::string_view s) noexcept = delete;

template <>
[[nodiscard]] constexpr std::optional<FlightPhase> from_string<FlightPhase>(
    std::string_view s) noexcept {
    return flight_phase_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<MissionOutcome> from_string<MissionOutcome>(
    std::string_view s) noexcept {
    return mission_outcome_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ChecklistId> from_string<ChecklistId>(
    std::string_view s) noexcept {
    return checklist_id_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<AbortReason> from_string<AbortReason>(
    std::string_view s) noexcept {
    return abort_reason_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ControlMode> from_string<ControlMode>(
    std::string_view s) noexcept {
    return control_mode_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<EspPolicy> from_string<EspPolicy>(
    std::string_view s) noexcept {
    return esp_policy_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<FieldOpsMode> from_string<FieldOpsMode>(
    std::string_view s) noexcept {
    return field_ops_mode_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<NavCdiSource> from_string<NavCdiSource>(
    std::string_view s) noexcept {
    return nav_cdi_source_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<NavPositionSource> from_string<NavPositionSource>(
    std::string_view s) noexcept {
    return nav_position_source_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<TrafficAlertLevel> from_string<TrafficAlertLevel>(
    std::string_view s) noexcept {
    return traffic_alert_level_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<VorToFrom> from_string<VorToFrom>(
    std::string_view s) noexcept {
    return vor_to_from_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<LateralDirection> from_string<LateralDirection>(
    std::string_view s) noexcept {
    return lateral_direction_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<SurfaceType> from_string<SurfaceType>(
    std::string_view s) noexcept {
    return surface_type_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ObstacleKind> from_string<ObstacleKind>(
    std::string_view s) noexcept {
    return obstacle_kind_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<AirspaceClass> from_string<AirspaceClass>(
    std::string_view s) noexcept {
    return airspace_class_opt_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ApproachFixRole> from_string<ApproachFixRole>(
    std::string_view s) noexcept {
    return approach_fix_role_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<HoldingNavSource> from_string<HoldingNavSource>(
    std::string_view s) noexcept {
    return holding_nav_source_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<RnavGuidanceMode> from_string<RnavGuidanceMode>(
    std::string_view s) noexcept {
    return rnav_guidance_mode_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<EmergencySiteType> from_string<EmergencySiteType>(
    std::string_view s) noexcept {
    return emergency_site_type_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<TerrainLod> from_string<TerrainLod>(
    std::string_view s) noexcept {
    return terrain_lod_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ViolationSeverity> from_string<ViolationSeverity>(
    std::string_view s) noexcept {
    return violation_severity_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<ViolationCode> from_string<ViolationCode>(
    std::string_view s) noexcept {
    return violation_code_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<TouchdownKind> from_string<TouchdownKind>(
    std::string_view s) noexcept {
    return touchdown_kind_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<HighlightKind> from_string<HighlightKind>(
    std::string_view s) noexcept {
    return highlight_kind_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<RadioDirection> from_string<RadioDirection>(
    std::string_view s) noexcept {
    return radio_direction_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<PatternEntryMode> from_string<PatternEntryMode>(
    std::string_view s) noexcept {
    return pattern_entry_mode_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<HoldingEntryType> from_string<HoldingEntryType>(
    std::string_view s) noexcept {
    return holding_entry_type_from_string(s);
}

template <>
[[nodiscard]] constexpr std::optional<DiversionReason> from_string<DiversionReason>(
    std::string_view s) noexcept {
    return diversion_reason_from_string(s);
}

}  // namespace leftseat::chart
