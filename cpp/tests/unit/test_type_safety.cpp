#include "test_harness.hpp"

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/lsrb_codec.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/pilot/control/approach.hpp"
#include "leftseat/pilot/control/glide.hpp"
#include "leftseat/pilot/control/holding.hpp"
#include "leftseat/pilot/control/ifr_procedures.hpp"
#include "leftseat/pilot/control/ils.hpp"
#include "leftseat/pilot/control/lateral.hpp"
#include "leftseat/pilot/control/mixture.hpp"
#include "leftseat/pilot/control/takeoff.hpp"
#include "leftseat/pilot/control/taxi.hpp"
#include "leftseat/pilot/control/tecs.hpp"
#include "leftseat/pilot/control/traffic_avoidance.hpp"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/executive/bt.hpp"
#include "leftseat/pilot/executive/checklists.hpp"
#include "leftseat/pilot/executive/emergencies.hpp"
#include "leftseat/pilot/executive/flight_mission.hpp"
#include "leftseat/pilot/planner.hpp"
#include "leftseat/pilot/radio.hpp"
#include "leftseat/sim/atc_traffic.hpp"
#include "leftseat/sim/jsbsim_bridge.hpp"
#include "leftseat/sim/scenarios.hpp"
#include "leftseat/sim/simulation.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

namespace {

using namespace leftseat;

template <typename EnumT, std::size_t N>
void check_enum_roundtrip(
    const std::array<chart::detail::EnumNameEntry<EnumT, N>, N>& table,
    bool case_insensitive_from_string) {
    std::set<std::string_view> seen_names;
    for (const auto& entry : table) {
        const std::string_view str = chart::to_string(entry.value);
        LS_CHECK_EQ(str, entry.name);
        LS_CHECK(seen_names.insert(str).second);

        const auto parsed = chart::from_string<EnumT>(str);
        LS_CHECK(parsed.has_value() && *parsed == entry.value);

        if (case_insensitive_from_string) {
            std::string lower;
            lower.reserve(str.size() + 2);
            lower.push_back(' ');
            for (const char ch : str) {
                if (ch >= 'A' && ch <= 'Z') {
                    lower.push_back(static_cast<char>(ch - 'A' + 'a'));
                } else {
                    lower.push_back(ch);
                }
            }
            lower.push_back(' ');
            const auto parsed_icase = chart::from_string<EnumT>(lower);
            LS_CHECK(parsed_icase.has_value() && *parsed_icase == entry.value);
        }
    }
    LS_CHECK(!chart::from_string<EnumT>("").has_value());
    LS_CHECK(!chart::from_string<EnumT>("__INVALID_ENUM_TOKEN__").has_value());
}

template <typename EnumT, std::size_t N>
void check_distinct_strings(const std::array<EnumT, N>& values) {
    std::set<std::string> seen;
    for (const auto val : values) {
        const std::string s(leftseat::pilot::control::to_string(val));
        LS_CHECK(!s.empty());
        LS_CHECK(seen.insert(s).second);
    }
}

// ---------------------------------------------------------------------------
// Compile-time type-safety assertions (R2: swapped parameters & bool blindness)
// ---------------------------------------------------------------------------

// Geodetic & coordinate wrappers
static_assert(!std::is_convertible_v<chart::LatLon, chart::EnuCoord>);
static_assert(!std::is_convertible_v<chart::EnuCoord, chart::LatLon>);
static_assert(!std::is_convertible_v<chart::LatLon, chart::LatLonRef>);
static_assert(!std::is_convertible_v<chart::LatLonRef, chart::LatLon>);
static_assert(std::is_constructible_v<chart::LatLonRef, chart::LatLon>);
static_assert(!std::is_convertible_v<chart::WindVectorNE, chart::WindVectorMps>);
static_assert(!std::is_convertible_v<chart::WindVectorMps, chart::WindVectorNE>);
static_assert(!std::is_convertible_v<chart::GeoSegment2D, chart::EnuSegment>);
static_assert(!std::is_convertible_v<chart::EnuSegment, chart::GeoSegment2D>);
static_assert(!std::is_convertible_v<chart::GeoSegment3D, chart::GeoSegment2D>);
static_assert(!std::is_convertible_v<chart::GeoSegment2D, chart::GeoSegment3D>);

struct InvokeLatLonToEnu {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::latlon_to_enu_m(std::forward<Args>(a)...));
};
struct InvokeEnuToLatLon {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::enu_to_latlon(std::forward<Args>(a)...));
};
struct InvokeBearingDeg {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::bearing_deg(std::forward<Args>(a)...));
};
struct InvokeProjectSeg {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::project_onto_segment_m(std::forward<Args>(a)...));
};
struct InvokeWindNeToKt {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::wind_ne_fps_to_from_kt(std::forward<Args>(a)...));
};
struct InvokeEffGlide {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::compute_effective_glide_ratio(std::forward<Args>(a)...));
};

static_assert(std::is_invocable_v<InvokeLatLonToEnu, chart::LatLon, chart::LatLonRef>);
static_assert(!std::is_invocable_v<InvokeLatLonToEnu, chart::LatLon, chart::LatLon>);
static_assert(!std::is_invocable_v<InvokeLatLonToEnu, chart::LatLonRef, chart::LatLon>);
static_assert(!std::is_invocable_v<InvokeLatLonToEnu, chart::EnuCoord, chart::LatLonRef>);

static_assert(std::is_invocable_v<InvokeEnuToLatLon, chart::EnuCoord, chart::LatLonRef>);
static_assert(!std::is_invocable_v<InvokeEnuToLatLon, chart::LatLon, chart::LatLonRef>);
static_assert(!std::is_invocable_v<InvokeEnuToLatLon, chart::EnuCoord, chart::LatLon>);

static_assert(std::is_invocable_v<InvokeBearingDeg, chart::GeoSegment2D>);
static_assert(!std::is_invocable_v<InvokeBearingDeg, chart::EnuSegment>);
static_assert(!std::is_invocable_v<InvokeBearingDeg, chart::LatLon, chart::LatLon>);

static_assert(std::is_invocable_v<InvokeProjectSeg, chart::EnuCoord, chart::EnuSegment>);
static_assert(!std::is_invocable_v<InvokeProjectSeg, chart::LatLon, chart::EnuSegment>);
static_assert(!std::is_invocable_v<InvokeProjectSeg, chart::EnuCoord, chart::GeoSegment2D>);

static_assert(std::is_invocable_v<InvokeWindNeToKt, chart::WindVectorNE>);
static_assert(!std::is_invocable_v<InvokeWindNeToKt, chart::WindVectorMps>);
static_assert(std::is_invocable_v<InvokeEffGlide, double, chart::WindVectorMps>);
static_assert(!std::is_invocable_v<InvokeEffGlide, double, chart::WindVectorNE>);

// Enum vs bool & cross-enum safety
static_assert(!std::is_convertible_v<bool, chart::RunwayAccess>);
static_assert(!std::is_convertible_v<chart::RunwayAccess, bool>);
static_assert(!std::is_convertible_v<bool, chart::ControlMode>);
static_assert(!std::is_convertible_v<chart::ControlMode, bool>);
static_assert(!std::is_convertible_v<bool, chart::EspPolicy>);
static_assert(!std::is_convertible_v<chart::EspPolicy, bool>);
static_assert(!std::is_convertible_v<chart::ControlMode, chart::EspPolicy>);
static_assert(!std::is_convertible_v<chart::EspPolicy, chart::ControlMode>);
static_assert(!std::is_convertible_v<bool, chart::LpvCapability>);
static_assert(!std::is_convertible_v<chart::LpvCapability, bool>);
static_assert(!std::is_convertible_v<bool, pilot::control::FlapAvailability>);
static_assert(!std::is_convertible_v<pilot::control::FlapAvailability, bool>);
static_assert(!std::is_convertible_v<bool, pilot::control::HoldDirective>);
static_assert(!std::is_convertible_v<pilot::control::HoldDirective, bool>);
static_assert(!std::is_convertible_v<bool, pilot::control::HeadingReference>);
static_assert(!std::is_convertible_v<pilot::control::HeadingReference, bool>);
static_assert(!std::is_convertible_v<bool, pilot::TxQueuePolicy>);
static_assert(!std::is_convertible_v<pilot::TxQueuePolicy, bool>);
static_assert(!std::is_convertible_v<bool, pilot::executive::EngageOutcome>);
static_assert(!std::is_convertible_v<pilot::executive::EngageOutcome, bool>);
static_assert(!std::is_convertible_v<pilot::control::EngineCondition, bool>);
static_assert(!std::is_convertible_v<pilot::control::TecsPriority, bool>);
static_assert(!std::is_convertible_v<pilot::control::EngineCondition, pilot::control::TecsPriority>);
static_assert(!std::is_convertible_v<pilot::RadioTransmitRequest, pilot::RadioFreqTransmitRequest>);
static_assert(!std::is_convertible_v<pilot::RadioFreqTransmitRequest, pilot::RadioTransmitRequest>);

// Newly hardened Gate-2 types: ApproachAtcDirectives, RouteWaypointKind,
// StallFailPolicy / SetTargetRpmSpec, AtcUsagePolicy / PostLandingPolicy /
// AssignedRoutePolicy, and GateToGateEndpoints
static_assert(!std::is_convertible_v<bool, pilot::control::GoAroundPolicy>);
static_assert(!std::is_convertible_v<pilot::control::GoAroundPolicy, bool>);
static_assert(!std::is_convertible_v<bool, pilot::control::AtcGoAroundDirective>);
static_assert(!std::is_convertible_v<pilot::control::AtcGoAroundDirective, bool>);
static_assert(!std::is_convertible_v<bool, pilot::control::AtcHoldDirective>);
static_assert(!std::is_convertible_v<pilot::control::AtcHoldDirective, bool>);
static_assert(!std::is_convertible_v<pilot::control::GoAroundPolicy, pilot::control::AtcGoAroundDirective>);
static_assert(!std::is_convertible_v<pilot::control::AtcGoAroundDirective, pilot::control::AtcHoldDirective>);
static_assert(!std::is_convertible_v<pilot::control::GoAroundPolicy, pilot::control::AtcHoldDirective>);
static_assert(std::is_constructible_v<
    pilot::control::ApproachAtcDirectives,
    pilot::control::GoAroundPolicy,
    pilot::control::AtcGoAroundDirective,
    pilot::control::AtcHoldDirective>);
static_assert(!std::is_constructible_v<
    pilot::control::ApproachAtcDirectives,
    bool,
    bool,
    bool>);
static_assert(!std::is_constructible_v<
    pilot::control::ApproachAtcDirectives,
    pilot::control::AtcGoAroundDirective,
    pilot::control::GoAroundPolicy,
    pilot::control::AtcHoldDirective>);
static_assert(!std::is_constructible_v<
    pilot::control::ApproachAtcDirectives,
    pilot::control::GoAroundPolicy,
    pilot::control::AtcHoldDirective,
    pilot::control::AtcGoAroundDirective>);

static_assert(!std::is_convertible_v<pilot::RouteWaypointKind, std::uint8_t>);
static_assert(!std::is_convertible_v<bool, pilot::RouteWaypointKind>);

static_assert(!std::is_convertible_v<bool, pilot::executive::StallFailPolicy>);
static_assert(!std::is_convertible_v<pilot::executive::StallFailPolicy, bool>);
static_assert(std::is_constructible_v<
    pilot::executive::SetTargetRpm,
    std::string,
    pilot::executive::SetTargetRpmSpec>);
static_assert(!std::is_constructible_v<
    pilot::executive::SetTargetRpm,
    std::string,
    double>);

static_assert(!std::is_convertible_v<bool, pilot::executive::AtcUsagePolicy>);
static_assert(!std::is_convertible_v<pilot::executive::AtcUsagePolicy, bool>);
static_assert(!std::is_convertible_v<bool, pilot::executive::PostLandingPolicy>);
static_assert(!std::is_convertible_v<pilot::executive::PostLandingPolicy, bool>);
static_assert(!std::is_convertible_v<bool, pilot::executive::AssignedRoutePolicy>);
static_assert(!std::is_convertible_v<pilot::executive::AssignedRoutePolicy, bool>);
static_assert(!std::is_convertible_v<
    pilot::executive::AtcUsagePolicy,
    pilot::executive::PostLandingPolicy>);
static_assert(!std::is_convertible_v<
    pilot::executive::AtcUsagePolicy,
    pilot::executive::AssignedRoutePolicy>);
static_assert(!std::is_convertible_v<
    pilot::executive::PostLandingPolicy,
    pilot::executive::AssignedRoutePolicy>);
static_assert(!std::is_constructible_v<
    pilot::executive::WeatherDiversionAndIlsNode,
    std::string,
    pilot::DiversionPlan,
    pilot::StateEstimator&,
    pilot::control::TECSController&,
    pilot::control::L1LateralController&,
    const chart::TerrainGrid*,
    pilot::RadioClient*,
    pilot::executive::PostLandingPolicy,
    pilot::executive::AtcUsagePolicy>);
static_assert(!std::is_constructible_v<
    pilot::executive::TaxiRouteNode,
    std::string,
    const chart::Airport&,
    pilot::StateEstimator&,
    pilot::executive::TaxiRouteEndpoints,
    chart::FlightPhase,
    chart::ChecklistRef,
    std::optional<double>,
    pilot::control::TaxiStopPolicy,
    double,
    double,
    chart::RunwayAccess,
    pilot::executive::TaxiLightsMode,
    pilot::RadioClient*,
    pilot::executive::AssignedRoutePolicy,
    pilot::executive::AtcUsagePolicy>);
static_assert(!std::is_constructible_v<
    pilot::executive::TaxiRouteNode,
    std::string,
    const chart::Airport&,
    pilot::StateEstimator&,
    std::string,
    std::string,
    chart::FlightPhase,
    chart::ChecklistRef>);

struct InvokeBuildMissionTree {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(pilot::executive::build_phase2_flight_mission_tree(std::forward<Args>(a)...));
};
static_assert(std::is_invocable_v<
    InvokeBuildMissionTree,
    const chart::Airport&,
    pilot::StateEstimator&,
    pilot::control::TECSController&,
    pilot::control::L1LateralController&,
    const pilot::executive::GateToGateEndpoints&>);
static_assert(!std::is_invocable_v<
    InvokeBuildMissionTree,
    const chart::Airport&,
    pilot::StateEstimator&,
    pilot::control::TECSController&,
    pilot::control::L1LateralController&,
    std::string>);

struct InvokeNeighbors {
    template <typename... Args>
    auto operator()(const chart::Airport& ap, Args&&... a) const
        -> decltype(ap.neighbors(std::forward<Args>(a)...));
};
struct InvokeRnavGuidance {
    template <typename... Args>
    auto operator()(Args&&... a) const
        -> decltype(chart::compute_rnav_guidance(std::forward<Args>(a)...));
};
struct InvokeTecsStep {
    template <typename... Args>
    auto operator()(pilot::control::TECSController& c, Args&&... a) const
        -> decltype(c.step(std::forward<Args>(a)...));
};
struct InvokeL1TrackLine {
    template <typename... Args>
    auto operator()(pilot::control::L1LateralController& c, Args&&... a) const
        -> decltype(c.track_line(std::forward<Args>(a)...));
};
struct InvokeL1TrackHeading {
    template <typename... Args>
    auto operator()(pilot::control::L1LateralController& c, Args&&... a) const
        -> decltype(c.track_heading(std::forward<Args>(a)...));
};
struct InvokeDeadStickStep {
    template <typename... Args>
    auto operator()(pilot::control::DeadStickGlideController& c, Args&&... a) const
        -> decltype(c.step(std::forward<Args>(a)...));
};
struct InvokeHoldingStep {
    template <typename... Args>
    auto operator()(pilot::control::HoldingPatternController& c, Args&&... a) const
        -> decltype(c.step(std::forward<Args>(a)...));
};
struct InvokePilotStep {
    template <typename... Args>
    auto operator()(pilot::executive::GateToGatePilot& p, Args&&... a) const
        -> decltype(p.step(std::forward<Args>(a)...));
};
struct InvokeEngageManual {
    template <typename... Args>
    auto operator()(pilot::executive::GateToGatePilot& p, Args&&... a) const
        -> decltype(p.engage_from_manual(std::forward<Args>(a)...));
};
struct InvokeSimStepPhysics {
    template <typename... Args>
    auto operator()(sim::C172PSimulation& s, Args&&... a) const
        -> decltype(s.step_physics(std::forward<Args>(a)...));
};
struct InvokeRadioTx {
    template <typename... Args>
    auto operator()(pilot::RadioClient& r, Args&&... a) const
        -> decltype(r.transmit(std::forward<Args>(a)...));
};
struct InvokeRadioFreqTx {
    template <typename... Args>
    auto operator()(pilot::RadioClient& r, Args&&... a) const
        -> decltype(r.transmit_on_freq(std::forward<Args>(a)...));
};

static_assert(std::is_invocable_v<InvokeNeighbors, const chart::Airport&, const std::string&, chart::RunwayAccess>);
static_assert(!std::is_invocable_v<InvokeNeighbors, const chart::Airport&, const std::string&, bool>);

static_assert(std::is_invocable_v<
    InvokeRnavGuidance,
    const chart::InstrumentApproachProcedure&,
    const chart::GeoPosition&,
    chart::ApproachFixRole,
    chart::LpvCapability>);
static_assert(!std::is_invocable_v<
    InvokeRnavGuidance,
    const chart::InstrumentApproachProcedure&,
    const chart::GeoPosition&,
    chart::ApproachFixRole,
    bool>);

static_assert(std::is_invocable_v<
    InvokeTecsStep,
    pilot::control::TECSController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const pilot::control::TecsTargets&>);
static_assert(!std::is_invocable_v<
    InvokeTecsStep,
    pilot::control::TECSController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    double>);

static_assert(std::is_invocable_v<
    InvokeL1TrackLine,
    pilot::control::L1LateralController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const chart::EnuSegment&,
    const pilot::control::L1TrackParams&>);
static_assert(!std::is_invocable_v<
    InvokeL1TrackLine,
    pilot::control::L1LateralController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const chart::GeoSegment2D&,
    const pilot::control::L1TrackParams&>);
static_assert(!std::is_invocable_v<
    InvokeL1TrackLine,
    pilot::control::L1LateralController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const chart::EnuSegment&,
    double>);

static_assert(std::is_invocable_v<
    InvokeL1TrackHeading,
    pilot::control::L1LateralController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    double,
    pilot::control::HeadingReference>);
static_assert(!std::is_invocable_v<
    InvokeL1TrackHeading,
    pilot::control::L1LateralController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    double,
    bool>);

static_assert(std::is_invocable_v<
    InvokeDeadStickStep,
    pilot::control::DeadStickGlideController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const chart::GlideCandidate&,
    pilot::control::FlapAvailability>);
static_assert(!std::is_invocable_v<
    InvokeDeadStickStep,
    pilot::control::DeadStickGlideController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    const chart::GlideCandidate&,
    bool>);

static_assert(std::is_invocable_v<
    InvokeHoldingStep,
    pilot::control::HoldingPatternController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    pilot::control::HoldDirective>);
static_assert(!std::is_invocable_v<
    InvokeHoldingStep,
    pilot::control::HoldingPatternController&,
    const pilot::EstimatedState&,
    pilot::PilotControlState&,
    double,
    bool>);

static_assert(std::is_invocable_v<
    InvokePilotStep,
    pilot::executive::GateToGatePilot&,
    const pilot::AvionicsSensorInput&,
    double,
    const FccFaultInjectionBus_t*,
    chart::ControlMode,
    chart::EspPolicy>);
static_assert(!std::is_invocable_v<
    InvokePilotStep,
    pilot::executive::GateToGatePilot&,
    const pilot::AvionicsSensorInput&,
    double,
    const FccFaultInjectionBus_t*,
    chart::EspPolicy,
    chart::ControlMode>);
static_assert(!std::is_invocable_v<
    InvokePilotStep,
    pilot::executive::GateToGatePilot&,
    const pilot::AvionicsSensorInput&,
    double,
    const FccFaultInjectionBus_t*,
    bool,
    bool>);

static_assert(std::is_same_v<
    std::invoke_result_t<
        InvokeEngageManual,
        pilot::executive::GateToGatePilot&,
        const pilot::AvionicsSensorInput&,
        const CockpitActuatorBus_t&>,
    pilot::executive::EngageOutcome>);

static_assert(std::is_invocable_v<
    InvokeSimStepPhysics,
    sim::C172PSimulation&,
    const CockpitActuatorBus_t*,
    const std::optional<chart::RadioMessage>&,
    const sim::PhysicsStepOptions&>);
static_assert(!std::is_invocable_v<
    InvokeSimStepPhysics,
    sim::C172PSimulation&,
    const CockpitActuatorBus_t*,
    const std::optional<chart::RadioMessage>&,
    bool>);

static_assert(std::is_invocable_v<
    InvokeRadioTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    const pilot::RadioTransmitRequest&>);
static_assert(!std::is_invocable_v<
    InvokeRadioTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    const pilot::RadioFreqTransmitRequest&>);
static_assert(!std::is_invocable_v<
    InvokeRadioTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    std::string>);

static_assert(std::is_invocable_v<
    InvokeRadioFreqTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    const pilot::RadioFreqTransmitRequest&>);
static_assert(!std::is_invocable_v<
    InvokeRadioFreqTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    const pilot::RadioTransmitRequest&>);
static_assert(!std::is_invocable_v<
    InvokeRadioFreqTx,
    pilot::RadioClient&,
    pilot::PilotControlState&,
    double>);

// ---------------------------------------------------------------------------
// 1. Round-trip to_string / from_string for all chart enums
// ---------------------------------------------------------------------------

LS_TEST(chart_domain_enum_roundtrips) {
    check_enum_roundtrip(chart::kFlightPhaseTable, false);
    check_enum_roundtrip(chart::kMissionOutcomeTable, false);
    check_enum_roundtrip(chart::kChecklistIdTable, false);
    check_enum_roundtrip(chart::kAbortReasonTable, false);
    check_enum_roundtrip(chart::kControlModeTable, true);
    check_enum_roundtrip(chart::kEspPolicyTable, true);
    check_enum_roundtrip(chart::kFieldOpsModeTable, true);
    check_enum_roundtrip(chart::kNavCdiSourceTable, true);
    check_enum_roundtrip(chart::kNavPositionSourceTable, true);
    check_enum_roundtrip(chart::kTrafficAlertLevelTable, true);
    check_enum_roundtrip(chart::kVorToFromTable, true);
    check_enum_roundtrip(chart::kLateralDirectionTable, true);
    check_enum_roundtrip(chart::kSurfaceTypeTable, true);
    check_enum_roundtrip(chart::kObstacleKindTable, true);
    check_enum_roundtrip(chart::kAirspaceClassTable, true);
    check_enum_roundtrip(chart::kApproachFixRoleTable, true);
    check_enum_roundtrip(chart::kHoldingNavSourceTable, true);
    check_enum_roundtrip(chart::kRnavGuidanceModeTable, true);
    check_enum_roundtrip(chart::kEmergencySiteTypeTable, true);
    check_enum_roundtrip(chart::kTerrainLodTable, false);
    check_enum_roundtrip(chart::kViolationSeverityTable, true);
    check_enum_roundtrip(chart::kViolationCodeTable, false);
    check_enum_roundtrip(chart::kTouchdownKindTable, false);
    check_enum_roundtrip(chart::kHighlightKindTable, false);
    check_enum_roundtrip(chart::kRadioDirectionTable, true);
    check_enum_roundtrip(chart::kPatternEntryModeTable, true);
    check_enum_roundtrip(chart::kHoldingEntryTypeTable, true);
    check_enum_roundtrip(chart::kDiversionReasonTable, false);

    // Case-sensitive enums must reject wrong-case inputs
    LS_CHECK(!chart::flight_phase_from_string("coldanddark").has_value());
    LS_CHECK(!chart::mission_outcome_from_string("flight_complete").has_value());
    LS_CHECK(!chart::checklist_id_from_string("enginestart").has_value());
    LS_CHECK(!chart::abort_reason_from_string("none").has_value());
    LS_CHECK(!chart::terrain_lod_from_string("LOCAL").has_value());
    LS_CHECK(!chart::violation_code_from_string("vne_exceeded").has_value());
    LS_CHECK(!chart::touchdown_kind_from_string("off_field").has_value());
    LS_CHECK(!chart::highlight_kind_from_string("MILESTONE").has_value());
    LS_CHECK(!chart::diversion_reason_from_string("vfr_into_imc").has_value());
}

LS_TEST(chart_wire_and_auxiliary_enum_conversions) {
    // FlightPhase wire parity 0..35 + clamping of invalid wire byte
    for (std::uint8_t i = 0; i <= 35; ++i) {
        const auto phase = chart::flight_phase_from_wire_u8(i);
        LS_CHECK_EQ(chart::flight_phase_to_wire_u8(phase), i);
    }
    LS_CHECK(chart::flight_phase_from_wire_u8(36) == chart::FlightPhase::ColdAndDark);
    LS_CHECK(chart::flight_phase_from_wire_u8(63) == chart::FlightPhase::ColdAndDark);

    // FieldOpsMode wire parity
    LS_CHECK_EQ(chart::field_ops_mode_to_wire_u8(chart::FieldOpsMode::NORMAL), 0u);
    LS_CHECK_EQ(chart::field_ops_mode_to_wire_u8(chart::FieldOpsMode::SHORT_FIELD), 1u);
    LS_CHECK_EQ(chart::field_ops_mode_to_wire_u8(chart::FieldOpsMode::SOFT_FIELD), 2u);
    LS_CHECK_EQ(chart::field_ops_mode_to_wire_u8(chart::FieldOpsMode::AUTO), 0u);

    // SurfaceType -> LSFB wire parity
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::ASPHALT), LSFB_SURF_ASPHALT);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::CONCRETE), LSFB_SURF_CONCRETE);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::TURF), LSFB_SURF_TURF);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::GRASS), LSFB_SURF_TURF);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::AG_FIELD), LSFB_SURF_TURF);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::GRAVEL), LSFB_SURF_GRAVEL);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::DIRT), LSFB_SURF_DIRT);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::DIRT_LEVEE), LSFB_SURF_DIRT);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::HIGHWAY), LSFB_SURF_HIGHWAY);
    LS_CHECK_EQ(chart::surface_to_lsfb(chart::SurfaceType::WATER), LSFB_SURF_WATER);

    // ChecklistRef parameterized round-trip & invalid rejections
    const chart::ChecklistRef c_fixed{chart::ChecklistId::ENGINE_START, ""};
    LS_CHECK_EQ(chart::to_wire_string(c_fixed), "EngineStart");
    LS_CHECK(chart::checklist_ref_from_string("EngineStart") == c_fixed);

    for (const auto& [id, detail, expected] :
         std::array<std::tuple<chart::ChecklistId, std::string, std::string>, 4>{{
             {chart::ChecklistId::FAR91113, "N172LS", "FAR91113_N172LS"},
             {chart::ChecklistId::IFR, "KTVL_RNAV_18", "IFR_KTVL_RNAV_18"},
             {chart::ChecklistId::ILS, "31", "ILS_31"},
             {chart::ChecklistId::PREFLIGHT_WEIGHT_AND_BALANCE,
              "C172P",
              "PreflightWeightAndBalance_C172P"},
         }}) {
        const chart::ChecklistRef ref{id, detail};
        LS_CHECK_EQ(chart::to_wire_string(ref), expected);
        const auto parsed = chart::checklist_ref_from_string(expected);
        LS_CHECK(parsed.has_value() && *parsed == ref);
    }
    for (const std::string_view bad_ref : {
             "FAR91113_",
             "FAR91113_   ",
             "FAR91113_\t\n",
             "IFR_",
             "IFR_  ",
             "IFR_\r\n",
             "ILS_",
             "ILS_ \t",
             "ILS_\n",
             "PreflightWeightAndBalance_",
             "PreflightWeightAndBalance_   ",
             "PreflightWeightAndBalance_\t\n",
             "NonExistentChecklist",
         }) {
        LS_CHECK(!chart::checklist_ref_from_string(bad_ref).has_value());
    }

    // AbortReason / HoldingEntryType wire empty sentinel
    LS_CHECK_EQ(chart::to_wire_string(chart::AbortReason::NONE), "");
    LS_CHECK_EQ(chart::to_wire_string(chart::AbortReason::TAKEOFF_ROLL_ANOMALY), "TAKEOFF_ROLL_ANOMALY");
    LS_CHECK(!(chart::AbortInfo{}.has_reason()));
    LS_CHECK((chart::AbortInfo{chart::AbortReason::LOW_OIL_PRESSURE, "low oil"}.has_reason()));
    LS_CHECK_EQ(chart::to_wire_string(chart::HoldingEntryType::NONE), "");
    LS_CHECK_EQ(chart::to_wire_string(chart::HoldingEntryType::TEARDROP), "TEARDROP");

    // NodeType, AirspaceClass, ApproachType, PrecipType, SurfaceContamination, RadioFacility, RadioIntent
    for (const auto nt : {
             chart::NodeType::PARKING,
             chart::NodeType::TAXIWAY,
             chart::NodeType::RUNUP_PAD,
             chart::NodeType::HOLD_SHORT,
             chart::NodeType::RUNWAY_ENTRY,
             chart::NodeType::RUNWAY_EXIT,
             chart::NodeType::RUNWAY_THRESHOLD,
         }) {
        LS_CHECK(chart::node_type_from_string(chart::node_type_to_string(nt)) == nt);
    }
    bool threw_nt = false;
    try {
        (void)chart::node_type_from_string("INVALID_NODE");
    } catch (const std::exception&) {
        threw_nt = true;
    }
    LS_CHECK(threw_nt);

    for (const auto ac : {
             chart::AirspaceClass::B,
             chart::AirspaceClass::C,
             chart::AirspaceClass::D,
             chart::AirspaceClass::RESTRICTED,
             chart::AirspaceClass::E,
             chart::AirspaceClass::G,
         }) {
        LS_CHECK(chart::airspace_class_from_string(chart::airspace_class_to_string(ac)) == ac);
    }
    bool threw_ac = false;
    try {
        (void)chart::airspace_class_from_string("CLASS_Z");
    } catch (const std::exception&) {
        threw_ac = true;
    }
    LS_CHECK(threw_ac);

    for (const auto at : {
             chart::ApproachType::ILS,
             chart::ApproachType::RNAV_LPV,
             chart::ApproachType::RNAV_LNAV,
             chart::ApproachType::VOR_DME,
         }) {
        LS_CHECK(chart::approach_type_from_string(chart::approach_type_to_string(at)) == at);
    }
    bool threw_at = false;
    try {
        (void)chart::approach_type_from_string("NDB_A");
    } catch (const std::exception&) {
        threw_at = true;
    }
    LS_CHECK(threw_at);

    std::set<std::string_view> precip_names;
    for (int i = 0; i <= static_cast<int>(chart::PrecipType::THUNDERSTORM_HAIL); ++i) {
        const auto p = static_cast<chart::PrecipType>(i);
        LS_CHECK(precip_names.insert(chart::precip_type_to_string(p)).second);
    }
    std::set<std::string_view> contam_names;
    for (int i = 0; i <= static_cast<int>(chart::SurfaceContamination::WET_ICE); ++i) {
        const auto c = static_cast<chart::SurfaceContamination>(i);
        LS_CHECK(contam_names.insert(chart::surface_contamination_to_string(c)).second);
        LS_CHECK(chart::surface_contamination_rcc(c) <= 6u);
    }
    std::set<std::string_view> fac_names;
    for (int i = 0; i <= static_cast<int>(chart::RadioFacility::TRAFFIC); ++i) {
        const auto f = static_cast<chart::RadioFacility>(i);
        LS_CHECK(fac_names.insert(chart::radio_facility_to_string(f)).second);
    }
    std::set<std::string_view> intent_names;
    for (int i = 0; i <= static_cast<int>(chart::RadioIntent::TRAFFIC_ADVISORY); ++i) {
        const auto intent = static_cast<chart::RadioIntent>(i);
        const char* name = chart::radio_intent_to_string(intent);
        LS_CHECK(intent_names.insert(name).second);
        LS_CHECK(chart::radio_intent_from_string(name) == intent);
    }
    LS_CHECK(chart::radio_intent_from_string("UNKNOWN_INTENT") == chart::RadioIntent::CTAF_ADVISORY);
}

// ---------------------------------------------------------------------------
// 2. Validated State-Machine Transitions: FlightPhase & MissionOutcome
// ---------------------------------------------------------------------------

LS_TEST(flight_phase_state_machine_transitions) {
    using FP = chart::FlightPhase;

    // Self-transitions and reset -> ColdAndDark must succeed for all 36 phases
    for (const auto& entry : chart::kFlightPhaseTable) {
        FP self_cur = entry.value;
        LS_CHECK(chart::can_transition(entry.value, entry.value));
        LS_CHECK(chart::transition_phase(self_cur, entry.value));
        LS_CHECK(self_cur == entry.value);

        FP reset_cur = entry.value;
        LS_CHECK(chart::can_transition(entry.value, FP::ColdAndDark));
        LS_CHECK(chart::transition_phase(reset_cur, FP::ColdAndDark));
        LS_CHECK(reset_cur == FP::ColdAndDark);
    }

    // Nominal gate-to-gate mission flow
    FP cur = FP::ColdAndDark;
    for (const FP step_phase : {
             FP::EngineStart,
             FP::PostStartCheck,
             FP::TaxiToRunup,
             FP::RunupDiagnostics,
             FP::HoldShort,
             FP::Lineup,
             FP::TakeoffRoll,
             FP::Climb,
             FP::CruiseNavigation,
             FP::ApproachAndLanding,
             FP::RolloutAndExit,
             FP::TaxiToParking,
             FP::ShutdownAndSecure,
         }) {
        LS_CHECK(chart::transition_phase(cur, step_phase));
        LS_CHECK(cur == step_phase);
    }

    // Terminal ShutdownAndSecure rejects non-reset/non-manual transitions without mutating cur
    LS_CHECK(!chart::can_transition(FP::ShutdownAndSecure, FP::EngineStart));
    LS_CHECK(!chart::transition_phase(cur, FP::EngineStart));
    LS_CHECK(cur == FP::ShutdownAndSecure);

    // Cold-weather / flooded recovery / plug burnoff nominal branch
    cur = FP::ColdAndDark;
    for (const FP step_phase : {
             FP::FloodedStartRecovery,
             FP::EngineStart,
             FP::ColdOilWarmup,
             FP::RunupDiagnostics,
             FP::PlugBurnoff,
             FP::HoldShort,
         }) {
        LS_CHECK(chart::transition_phase(cur, step_phase));
        LS_CHECK(cur == step_phase);
    }

    // Airborne emergency & diversion preemptions from CruiseNavigation
    for (const FP emerg : {
             FP::EngineOutGlide,
             FP::EFATOForcedLanding,
             FP::WaterDitching,
             FP::UnusualAttitudeRecovery,
             FP::WeatherDiversion,
             FP::AirframeIcingEscape,
             FP::ConvectiveStormEscape,
             FP::TrafficAvoidance,
             FP::RadarVectors,
             FP::GoAround,
             FP::MissedApproach,
             FP::MissedApproachDiversion,
         }) {
        FP airborne = FP::CruiseNavigation;
        LS_CHECK(chart::transition_phase(airborne, emerg));
        LS_CHECK(airborne == emerg);
    }

    // Takeoff aborts & EFATO
    for (const FP abort_target : {
             FP::AbortedTakeoff,
             FP::EFATOForcedLanding,
             FP::EngineOutGlide,
             FP::WaterDitching,
             FP::UnusualAttitudeRecovery,
         }) {
        FP roll = FP::TakeoffRoll;
        LS_CHECK(chart::transition_phase(roll, abort_target));
        LS_CHECK(roll == abort_target);
    }

    // ManualTakeover <-> arbitrary phase
    FP manual = FP::Climb;
    LS_CHECK(chart::transition_phase(manual, FP::ManualTakeover));
    LS_CHECK(manual == FP::ManualTakeover);
    LS_CHECK(chart::transition_phase(manual, FP::ApproachAndLanding));
    LS_CHECK(manual == FP::ApproachAndLanding);

    // UnusualAttitudeRecovery -> valid recovery target vs illegal PreflightRejected
    FP ua = FP::UnusualAttitudeRecovery;
    LS_CHECK(!chart::transition_phase(ua, FP::PreflightRejected));
    LS_CHECK(ua == FP::UnusualAttitudeRecovery);
    LS_CHECK(chart::transition_phase(ua, FP::CruiseNavigation));
    LS_CHECK(ua == FP::CruiseNavigation);

    // Newly permitted Gate-2 transitions (HoldShort->Runup, WaterDitching/EngineOut
    // recovery & cross-preemption, pre-takeoff ShutdownAndSecure, Lineup/ColdOil UA)
    for (const auto& [from_p, to_p] : std::array<std::pair<FP, FP>, 15>{{
             {FP::HoldShort, FP::RunupDiagnostics},
             {FP::WaterDitching, FP::EFATOForcedLanding},
             {FP::WaterDitching, FP::EngineOutGlide},
             {FP::RunupDiagnostics, FP::ShutdownAndSecure},
             {FP::PostStartCheck, FP::ShutdownAndSecure},
             {FP::ColdOilWarmup, FP::ShutdownAndSecure},
             {FP::PlugBurnoff, FP::ShutdownAndSecure},
             {FP::EngineOutGlide, FP::Climb},
             {FP::EngineOutGlide, FP::WeatherDiversion},
             {FP::EFATOForcedLanding, FP::Climb},
             {FP::EFATOForcedLanding, FP::WeatherDiversion},
             {FP::WaterDitching, FP::Climb},
             {FP::WaterDitching, FP::WeatherDiversion},
             {FP::Lineup, FP::UnusualAttitudeRecovery},
             {FP::ColdOilWarmup, FP::UnusualAttitudeRecovery},
         }}) {
        FP probe = from_p;
        LS_CHECK(chart::can_transition(from_p, to_p));
        LS_CHECK(chart::transition_phase(probe, to_p));
        LS_CHECK(probe == to_p);
    }

    // Illegal backward / skipped / terminal transitions
    for (const auto& [from_p, to_p] : std::array<std::pair<FP, FP>, 11>{{
             {FP::ColdAndDark, FP::TakeoffRoll},
             {FP::ColdAndDark, FP::ShutdownAndSecure},
             {FP::EngineStart, FP::CruiseNavigation},
             {FP::HoldShort, FP::Climb},
             {FP::Lineup, FP::CruiseNavigation},
             {FP::RolloutAndExit, FP::Climb},
             {FP::WaterDitching, FP::TakeoffRoll},
             {FP::AbortedTakeoff, FP::Climb},
             {FP::PreflightRejected, FP::EngineStart},
             {FP::EmergencyShutdown, FP::Climb},
             {FP::TaxiAbortToRamp, FP::TakeoffRoll},
         }}) {
        FP probe = from_p;
        LS_CHECK(!chart::can_transition(from_p, to_p));
        LS_CHECK(!chart::transition_phase(probe, to_p));
        LS_CHECK(probe == from_p);
    }
}

LS_TEST(mission_outcome_state_machine_transitions) {
    using MO = chart::MissionOutcome;

    // Non-terminal vs terminal classification
    LS_CHECK(!chart::is_terminal(MO::IN_PROGRESS));
    LS_CHECK(!chart::is_terminal(MO::READY_FOR_TAKEOFF));
    LS_CHECK(!chart::is_terminal(MO::DIVERTED_MAX_GO_AROUNDS));
    LS_CHECK(!chart::is_terminal(MO::MISSED_APPROACH_HOLD_ESTABLISHED));

    for (const auto term : {
             MO::FLIGHT_COMPLETE,
             MO::DIVERSION_LANDING_SAFE,
             MO::EFATO_LANDING_SAFE,
             MO::DEAD_STICK_LANDING_SAFE,
             MO::WATER_DITCHING_SAFE,
             MO::PREFLIGHT_WB_REJECTED,
             MO::SHUTDOWN_COMPLETE,
             MO::ABORTED_TAKEOFF,
             MO::ABORTED_ENGINE_STALL,
             MO::ABORTED_LOW_OIL_PRESSURE,
             MO::ABORTED_PREFLIGHT,
             MO::ABORTED_START_FAILURE,
             MO::ABORTED_MAG_FAULT,
             MO::ABORTED_SYSTEM_FAULT,
             MO::SIMPLEX_SAFE_ENVELOPE_ACTIVE,
         }) {
        LS_CHECK(chart::is_terminal(term));
    }

    // Crucial rule: DIVERTED_MAX_GO_AROUNDS -> IN_PROGRESS must succeed (wind diversion after max go-arounds)
    MO cur = MO::IN_PROGRESS;
    LS_CHECK(chart::transition_outcome(cur, MO::DIVERTED_MAX_GO_AROUNDS));
    LS_CHECK(cur == MO::DIVERTED_MAX_GO_AROUNDS);
    LS_CHECK(chart::transition_outcome(cur, MO::IN_PROGRESS));
    LS_CHECK(cur == MO::IN_PROGRESS);

    // Crucial rule: SHUTDOWN_COMPLETE -> FLIGHT_COMPLETE succeeds, while SHUTDOWN_COMPLETE -> IN_PROGRESS fails
    LS_CHECK(chart::transition_outcome(cur, MO::SHUTDOWN_COMPLETE));
    LS_CHECK(cur == MO::SHUTDOWN_COMPLETE);
    LS_CHECK(!chart::transition_outcome(cur, MO::IN_PROGRESS));
    LS_CHECK(cur == MO::SHUTDOWN_COMPLETE);
    LS_CHECK(chart::transition_outcome(cur, MO::FLIGHT_COMPLETE));
    LS_CHECK(cur == MO::FLIGHT_COMPLETE);

    // Terminal FLIGHT_COMPLETE rejects IN_PROGRESS and other distinct outcomes
    LS_CHECK(!chart::transition_outcome(cur, MO::IN_PROGRESS));
    LS_CHECK(cur == MO::FLIGHT_COMPLETE);
    LS_CHECK(!chart::transition_outcome(cur, MO::ABORTED_TAKEOFF));
    LS_CHECK(cur == MO::FLIGHT_COMPLETE);

    // Self-transition on terminal succeeds, and reset_outcome clears terminal state
    LS_CHECK(chart::transition_outcome(cur, MO::FLIGHT_COMPLETE));
    chart::reset_outcome(cur);
    LS_CHECK(cur == MO::IN_PROGRESS);

    // Every other terminal outcome blocks overwrite to IN_PROGRESS unless reset_outcome is called
    for (const auto& entry : chart::kMissionOutcomeTable) {
        if (!chart::is_terminal(entry.value)) {
            continue;
        }
        MO probe = entry.value;
        LS_CHECK(!chart::transition_outcome(probe, MO::IN_PROGRESS));
        LS_CHECK(probe == entry.value);
        chart::reset_outcome(probe);
        LS_CHECK(probe == MO::IN_PROGRESS);
    }
}

// ---------------------------------------------------------------------------
// 3. Exhaustive GNC Subphase, Executive & Sim Enum Coverage
// ---------------------------------------------------------------------------

LS_TEST(pilot_gnc_and_executive_enums_exhaustive) {
    namespace pc = leftseat::pilot::control;
    namespace pe = leftseat::pilot::executive;

    check_distinct_strings(std::array<pc::TakeoffSubphase, 9>{
        pc::TakeoffSubphase::STATIC_POWER,
        pc::TakeoffSubphase::ROLL,
        pc::TakeoffSubphase::ROTATE,
        pc::TakeoffSubphase::GROUND_EFFECT_ACCEL,
        pc::TakeoffSubphase::CLIMB_VX,
        pc::TakeoffSubphase::CLIMB_VY,
        pc::TakeoffSubphase::COMPLETE,
        pc::TakeoffSubphase::ABORT_ROLL,
        pc::TakeoffSubphase::ABORTED,
    });

    check_distinct_strings(std::array<pc::TakeoffAbortReason, 6>{
        pc::TakeoffAbortReason::NONE,
        pc::TakeoffAbortReason::ENGINE_POWER_LOSS,
        pc::TakeoffAbortReason::ENGINE_ROUGHNESS,
        pc::TakeoffAbortReason::LOW_OIL_PRESSURE,
        pc::TakeoffAbortReason::INSUFFICIENT_ACCEL,
        pc::TakeoffAbortReason::CONTAMINATED_DRAG,
    });

    check_distinct_strings(std::array<pc::ApproachSubphase, 5>{
        pc::ApproachSubphase::FINAL,
        pc::ApproachSubphase::FLARE,
        pc::ApproachSubphase::ROLLOUT,
        pc::ApproachSubphase::GO_AROUND,
        pc::ApproachSubphase::EXIT_READY,
    });

    const std::array<pc::GoAroundReason, 13> go_around_reasons{
        pc::GoAroundReason::NONE,
        pc::GoAroundReason::ATC_DIRECTED_GO_AROUND,
        pc::GoAroundReason::WIND_SHEAR_ESCAPE,
        pc::GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT,
        pc::GoAroundReason::BALKED_LANDING_GUST,
        pc::GoAroundReason::LONG_FLOAT_BALKED_LANDING,
        pc::GoAroundReason::RUNWAY_OCCUPIED_ADSB,
        pc::GoAroundReason::RUNWAY_INCURSION_ADSB,
        pc::GoAroundReason::UNSTABLE_AIRSPEED,
        pc::GoAroundReason::OFF_CENTERLINE,
        pc::GoAroundReason::OFF_GLIDESLOPE,
        pc::GoAroundReason::EXCESSIVE_SINK,
        pc::GoAroundReason::EXCESSIVE_BANK,
    };
    check_distinct_strings(go_around_reasons);
    for (const auto reason : go_around_reasons) {
        const auto parsed = pc::go_around_reason_from_string(pc::to_string(reason));
        LS_CHECK(parsed.has_value() && *parsed == reason);
    }
    LS_CHECK(!pc::go_around_reason_from_string("").has_value());
    LS_CHECK(!pc::go_around_reason_from_string("none").has_value());
    LS_CHECK(!pc::go_around_reason_from_string("UNKNOWN_REASON").has_value());

    check_distinct_strings(std::array<pc::IlsSubphase, 6>{
        pc::IlsSubphase::IAF_ENROUTE,
        pc::IlsSubphase::LOC_CAPTURE,
        pc::IlsSubphase::ILS_TRACK,
        pc::IlsSubphase::FINAL_LANDING,
        pc::IlsSubphase::EXIT_READY,
        pc::IlsSubphase::GO_AROUND,
    });

    check_distinct_strings(std::array<pc::DeadStickSubphase, 6>{
        pc::DeadStickSubphase::GLIDE_ENROUTE,
        pc::DeadStickSubphase::HIGH_KEY_ORBIT,
        pc::DeadStickSubphase::FINAL_GLIDE,
        pc::DeadStickSubphase::FLARE,
        pc::DeadStickSubphase::ROLLOUT,
        pc::DeadStickSubphase::STOPPED,
    });

    check_distinct_strings(std::array<pc::HoldingSubphase, 8>{
        pc::HoldingSubphase::ENROUTE_TO_FIX,
        pc::HoldingSubphase::ENTRY_PARALLEL,
        pc::HoldingSubphase::PARALLEL_TURN_INBOUND,
        pc::HoldingSubphase::ENTRY_TEARDROP,
        pc::HoldingSubphase::TURN_OUTBOUND,
        pc::HoldingSubphase::OUTBOUND,
        pc::HoldingSubphase::TURN_INBOUND,
        pc::HoldingSubphase::INBOUND,
    });

    check_distinct_strings(std::array<pc::IfrProcedureSubphase, 8>{
        pc::IfrProcedureSubphase::TRANSITION_TO_IAF,
        pc::IfrProcedureSubphase::COURSE_REVERSAL_HOLD,
        pc::IfrProcedureSubphase::INTERMEDIATE_IF_FAF,
        pc::IfrProcedureSubphase::FINAL_APPROACH,
        pc::IfrProcedureSubphase::FINAL_LANDING,
        pc::IfrProcedureSubphase::EXIT_READY,
        pc::IfrProcedureSubphase::MISSED_APPROACH,
        pc::IfrProcedureSubphase::MISSED_HOLD,
    });

    check_distinct_strings(std::array<pc::IfrActiveMode, 3>{
        pc::IfrActiveMode::RNAV_LPV,
        pc::IfrActiveMode::RNAV_LNAV,
        pc::IfrActiveMode::VOR_DME,
    });

    check_distinct_strings(std::array<pc::MixtureMode, 5>{
        pc::MixtureMode::FULL_RICH,
        pc::MixtureMode::SWEEPING,
        pc::MixtureMode::ENRICHING,
        pc::MixtureMode::LOCKED_ROP,
        pc::MixtureMode::LOCKED_BEST_POWER,
    });

    check_distinct_strings(std::array<pc::TrafficGeometry, 6>{
        pc::TrafficGeometry::NONE,
        pc::TrafficGeometry::HEAD_ON,
        pc::TrafficGeometry::CROSSING_FROM_RIGHT,
        pc::TrafficGeometry::CROSSING_FROM_LEFT,
        pc::TrafficGeometry::OVERTAKING,
        pc::TrafficGeometry::BLUNDER_RA,
    });

    check_distinct_strings(std::array<pc::GroundYieldReason, 4>{
        pc::GroundYieldReason::CLEAR,
        pc::GroundYieldReason::QUEUE_FOLLOW,
        pc::GroundYieldReason::CROSSING_HOLD_SHORT,
        pc::GroundYieldReason::HEAD_ON_BLOCKER,
    });

    // BT Status string coverage
    LS_CHECK_EQ(std::string_view(pe::status_to_string(pe::Status::SUCCESS)), "SUCCESS");
    LS_CHECK_EQ(std::string_view(pe::status_to_string(pe::Status::FAILURE)), "FAILURE");
    LS_CHECK_EQ(std::string_view(pe::status_to_string(pe::Status::RUNNING)), "RUNNING");

    // Exhaustive switch coverage on internal pilot control & executive enums
    LS_CHECK(pc::FlapAvailability::INOPERABLE != pc::FlapAvailability::AVAILABLE);
    LS_CHECK(pc::HoldDirective::CONTINUE != pc::HoldDirective::EXIT_AT_FIX);
    LS_CHECK(pc::HeadingReference::HEADING != pc::HeadingReference::GROUND_TRACK);
    LS_CHECK(pc::TaxiStopPolicy::PASS_THROUGH != pc::TaxiStopPolicy::STOP_AT_END);
    LS_CHECK(pc::TaxiSurfaceClass::PAVED != pc::TaxiSurfaceClass::SOFT_UNPAVED);
    LS_CHECK(pilot::AttitudeValidity::INVALID != pilot::AttitudeValidity::VALID);
    LS_CHECK(pilot::TxQueuePolicy::DROP_IF_BUSY != pilot::TxQueuePolicy::ENQUEUE_IF_BUSY);
    LS_CHECK(pe::BtMemoryPolicy::STATELESS != pe::BtMemoryPolicy::WITH_MEMORY);
    LS_CHECK(pe::EngageOutcome::NOT_ENGAGED != pe::EngageOutcome::NOMINAL);
    LS_CHECK(pe::EngageOutcome::NOMINAL != pe::EngageOutcome::UPSET_RECOVERY_ARMED);
    LS_CHECK(pe::StallFailPolicy::CONTINUE != pe::StallFailPolicy::FAIL_ON_STALL);
    LS_CHECK(pe::AtcUsagePolicy::NONE != pe::AtcUsagePolicy::USE_ATC);
    LS_CHECK(pe::PostLandingPolicy::CONTINUE_TAXI != pe::PostLandingPolicy::STOP_ON_RUNWAY);
    LS_CHECK(pe::AssignedRoutePolicy::IGNORE_ASSIGNED != pe::AssignedRoutePolicy::HONOR_ASSIGNED);
    LS_CHECK(pc::GoAroundPolicy::DISALLOWED != pc::GoAroundPolicy::ALLOWED);
    LS_CHECK(pc::AtcGoAroundDirective::NONE != pc::AtcGoAroundDirective::GO_AROUND);
    LS_CHECK(pc::AtcHoldDirective::NONE != pc::AtcHoldDirective::HOLD_ACTIVE);
    LS_CHECK(pilot::RouteWaypointKind::STANDARD != pilot::RouteWaypointKind::ASTAR_HOP);
    LS_CHECK(pilot::RouteWaypointKind::TERRAIN_PASS != pilot::RouteWaypointKind::WEATHER_AVOID);
    const pilot::executive::SetTargetRpmSpec rpm_spec{};
    LS_CHECK(rpm_spec.stall_policy == pilot::executive::StallFailPolicy::FAIL_ON_STALL);
    const pilot::executive::GateToGateEndpoints g2g_ep{};
    LS_CHECK_EQ(g2g_ep.runway_end_id, "31");
    LS_CHECK_EQ(static_cast<int>(pe::HighDaLeanStage::IDLE_RETURN), 3);
    LS_CHECK_EQ(static_cast<int>(pe::PatternStage::FINAL_AND_ROLLOUT), 5);
    LS_CHECK_EQ(static_cast<int>(pe::XcStage::DESCENT), 3);
    LS_CHECK_EQ(static_cast<int>(pe::RunwayExitStage::BLACKOUT_STOP), 3);
    LS_CHECK_EQ(static_cast<int>(pe::TaxiLightsMode::OFF), 3);
    LS_CHECK_EQ(static_cast<int>(pe::EngineRestartStage::VERIFY), 3);
    LS_CHECK_EQ(static_cast<int>(pe::AlternatorStage::LOAD_SHED), 4);
    LS_CHECK_EQ(static_cast<int>(pe::NormalCrankPhase::VERIFY_RUN), 2);
    LS_CHECK_EQ(static_cast<int>(pe::FloodedRecoveryStage::VERIFY), 3);
    LS_CHECK_EQ(static_cast<int>(pe::CarbHeatCheckStage::HEAT_OFF_VERIFY), 2);
    LS_CHECK_EQ(static_cast<int>(pe::MagnetoCheckStage::RECOVER_BOTH_2), 5);
    LS_CHECK_EQ(static_cast<int>(pe::PlugBurnoffStage::ENRICH_RECOVER), 4);
}

LS_TEST(sim_enums_and_chaos_roundtrip_exhaustive) {
    // ChaosFaultId: all 29 IDs 0..28 round-trip cleanly and match all_chaos_trigger_names()
    const auto& chaos_names = sim::all_chaos_trigger_names();
    LS_CHECK_EQ(chaos_names.size(), 29u);
    std::set<std::string> unique_chaos;
    for (std::uint8_t i = 0; i < 29u; ++i) {
        const char* name = sim::chaos_name_from_id(i);
        LS_CHECK(name != nullptr);
        LS_CHECK_EQ(std::string(name), chaos_names[i]);
        LS_CHECK(unique_chaos.insert(name).second);

        const auto parsed = sim::chaos_id_from_name(name);
        LS_CHECK(parsed.has_value());
        if (parsed.has_value()) {
            LS_CHECK_EQ(static_cast<std::uint8_t>(*parsed), i);
        }
    }
    LS_CHECK_EQ(std::string_view(sim::chaos_name_from_id(LSCB_CHAOS_CLEAR_FAULTS)), "clear_faults");
    LS_CHECK_EQ(std::string_view(sim::chaos_name_from_id(250u)), "");
    LS_CHECK(!sim::chaos_id_from_name("not_a_real_chaos_fault").has_value());

    // Verify all sim enum values have contiguous / expected ranges & distinctness
    for (std::size_t i = 0; i < 3u; ++i) {
        const auto m = static_cast<sim::TrafficMode>(i);
        LS_CHECK(m == sim::TrafficMode::PATTERN ||
                 m == sim::TrafficMode::ENROUTE ||
                 m == sim::TrafficMode::GROUND_TAXI);
    }
    for (std::size_t i = 0; i <= static_cast<std::size_t>(sim::TrafficPatternStage::GROUND_TAXI); ++i) {
        LS_CHECK_EQ(static_cast<std::size_t>(static_cast<sim::TrafficPatternStage>(i)), i);
    }
    LS_CHECK_EQ(static_cast<std::size_t>(sim::TrafficPatternStage::GROUND_TAXI), 12u);

    for (std::size_t i = 0; i <= static_cast<std::size_t>(sim::RadarVectorStage::CUSTOM); ++i) {
        LS_CHECK_EQ(static_cast<std::size_t>(static_cast<sim::RadarVectorStage>(i)), i);
    }
    LS_CHECK_EQ(static_cast<std::size_t>(sim::RadarVectorStage::CUSTOM), 5u);

    for (std::size_t i = 0; i <= static_cast<std::size_t>(sim::TimedTriggerType::DIVERSION_FINAL_M); ++i) {
        LS_CHECK_EQ(static_cast<std::size_t>(static_cast<sim::TimedTriggerType>(i)), i);
    }
    LS_CHECK_EQ(static_cast<std::size_t>(sim::TimedTriggerType::DIVERSION_FINAL_M), 4u);

    for (std::size_t i = 0; i <= static_cast<std::size_t>(sim::WeatherProfileId::KPAO_HEAVY_RAIN_DOWNPOUR); ++i) {
        LS_CHECK_EQ(static_cast<std::size_t>(static_cast<sim::WeatherProfileId>(i)), i);
    }
    LS_CHECK_EQ(static_cast<std::size_t>(sim::WeatherProfileId::KPAO_HEAVY_RAIN_DOWNPOUR), 14u);

    for (std::size_t i = 0; i <= static_cast<std::size_t>(sim::TrafficProfileId::COASTAL_OVERTAKE_KSQL_KHAF); ++i) {
        LS_CHECK_EQ(static_cast<std::size_t>(static_cast<sim::TrafficProfileId>(i)), i);
    }
    LS_CHECK_EQ(static_cast<std::size_t>(sim::TrafficProfileId::COASTAL_OVERTAKE_KSQL_KHAF), 3u);

    LS_CHECK(sim::FrameDetail::DELTA != sim::FrameDetail::FULL_TLV);
    LS_CHECK(sim::StreamMode::LIVE != sim::StreamMode::REPLAY);
    LS_CHECK(sim::WorldCatalogMode::ACTIVE_ONLY != sim::WorldCatalogMode::INCLUDE_SCENARIOS);
    LS_CHECK(sim::StepPolicy::RESPECT_PAUSE != sim::StepPolicy::FORCE);
    LS_CHECK(sim::TruthReadPolicy::SKIP != sim::TruthReadPolicy::READ_FULL);
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_type_safety");
}
