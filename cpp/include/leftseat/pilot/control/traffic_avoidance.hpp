#pragma once

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/pilot/estimator.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot::control {

enum class TrafficGeometry : std::uint8_t {
    NONE = 0,
    HEAD_ON = 1,
    CROSSING_FROM_RIGHT = 2,
    CROSSING_FROM_LEFT = 3,
    OVERTAKING = 4,
    BLUNDER_RA = 5,
};

enum class GroundYieldReason : std::uint8_t {
    CLEAR = 0,
    QUEUE_FOLLOW = 1,
    CROSSING_HOLD_SHORT = 2,
    HEAD_ON_BLOCKER = 3,
};

[[nodiscard]] inline const char* to_string(TrafficGeometry geom) noexcept {
    switch (geom) {
    case TrafficGeometry::NONE:
        return "NONE";
    case TrafficGeometry::HEAD_ON:
        return "HEAD_ON";
    case TrafficGeometry::CROSSING_FROM_RIGHT:
        return "CROSSING_FROM_RIGHT";
    case TrafficGeometry::CROSSING_FROM_LEFT:
        return "CROSSING_FROM_LEFT";
    case TrafficGeometry::OVERTAKING:
        return "OVERTAKING";
    case TrafficGeometry::BLUNDER_RA:
        return "BLUNDER_RA";
    }
    return "NONE";
}

[[nodiscard]] inline const char* to_string(GroundYieldReason reason) noexcept {
    switch (reason) {
    case GroundYieldReason::CLEAR:
        return "CLEAR";
    case GroundYieldReason::QUEUE_FOLLOW:
        return "QUEUE_FOLLOW";
    case GroundYieldReason::CROSSING_HOLD_SHORT:
        return "CROSSING_HOLD_SHORT";
    case GroundYieldReason::HEAD_ON_BLOCKER:
        return "HEAD_ON_BLOCKER";
    }
    return "CLEAR";
}

struct OwnshipKinematics {
    chart::GeoPosition pos{};
    double groundspeed_kt = 0.0;
    double track_deg = 0.0;
    double vs_fpm = 0.0;
};

struct TrafficCpaAssessment {
    std::string icao_hex;
    std::string callsign;
    double range_nm = 0.0;
    double vert_sep_ft = 0.0;
    double t_cpa_s = 0.0;
    double d_h_cpa_nm = 0.0;
    double d_v_cpa_ft = 0.0;
    double rel_bearing_deg = 0.0;
    double track_diff_deg = 0.0;
    double range_rate_mps = 0.0;
    TrafficGeometry geometry = TrafficGeometry::NONE;
    chart::TrafficAlertLevel threat_level = chart::TrafficAlertLevel::NONE;
};

[[nodiscard]] TrafficCpaAssessment compute_traffic_cpa(
    const OwnshipKinematics& own,
    const LsfbAdsbEntry_t& target);

struct Far91113AvoidanceCommand {
    bool active = false;
    chart::TrafficAlertLevel alert_level = chart::TrafficAlertLevel::NONE;
    std::string threat_callsign;
    TrafficGeometry geometry = TrafficGeometry::NONE;
    std::optional<double> cpa_nm;
    std::optional<double> cpa_time_s;
    std::optional<double> avoid_heading_true_deg;
    double avoid_alt_offset_ft = 0.0;
};

class Far91113TrafficSupervisor {
public:
    static constexpr double CLEAR_HYSTERESIS_S = 3.0;

    Far91113TrafficSupervisor() = default;

    void reset() noexcept;

    [[nodiscard]] bool active() const noexcept { return active_; }

    [[nodiscard]] Far91113AvoidanceCommand step(
        const EstimatedState& est,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets,
        std::optional<double> nominal_track_deg = std::nullopt,
        double min_agl_ft = 450.0);

private:
    bool active_ = false;
    std::string threat_icao_;
    std::string threat_callsign_;
    TrafficGeometry geometry_ = TrafficGeometry::NONE;
    std::optional<double> avoid_heading_true_deg_;
    double avoid_alt_offset_ft_ = 0.0;
    std::optional<double> clear_since_s_;
};

struct GroundTrafficYieldAdvice {
    bool yield_active = false;
    std::optional<double> speed_cap_kt;  // nullopt = unconstrained, 0.0 = full hold stop
    GroundYieldReason reason = GroundYieldReason::CLEAR;
    std::string threat_callsign;
    std::optional<double> separation_m;
    std::string head_on_blocked_edge;
};

class GroundTrafficYieldAdvisor {
public:
    static constexpr double QUEUE_STOP_M = 24.0;
    static constexpr double QUEUE_RESUME_M = 29.0;
    static constexpr double QUEUE_SLOW_M = 52.0;
    static constexpr double CROSSING_HOLD_M = 18.0;
    static constexpr double CROSSING_RESUME_M = 25.0;
    static constexpr double LOOKAHEAD_M = 250.0;

    GroundTrafficYieldAdvisor() = default;

    void reset() noexcept;

    [[nodiscard]] GroundTrafficYieldAdvice step(
        const chart::Airport& airport,
        const EstimatedState& est,
        const std::vector<chart::AirportNode>& route_nodes,
        int active_seg_idx,
        const std::vector<LsfbAdsbEntry_t>& adsb_targets);

private:
    bool holding_queue_ = false;
    bool holding_crossing_ = false;
};

}  // namespace leftseat::pilot::control
