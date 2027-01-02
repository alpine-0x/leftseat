#include "leftseat/pilot/control/traffic_avoidance.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <tuple>

namespace leftseat::pilot::control {

namespace {

template <std::size_t N>
std::string fixed_cstr_to_string(const char (&arr)[N]) {
    const std::size_t len = ::strnlen(arr, N);
    std::string s(arr, len);
    while (!s.empty() && s.back() == ' ') {
        s.pop_back();
    }
    return s;
}

int threat_rank(chart::TrafficAlertLevel level) noexcept {
    switch (level) {
    case chart::TrafficAlertLevel::RA:
        return 3;
    case chart::TrafficAlertLevel::TA:
        return 2;
    case chart::TrafficAlertLevel::PROXIMITY:
        return 1;
    case chart::TrafficAlertLevel::NONE:
        return 0;
    }
    return 0;
}

std::string upper_trim(std::string s) {
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) {
        s.erase(s.begin());
    }
    while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) {
        s.pop_back();
    }
    for (auto& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

}  // namespace

TrafficCpaAssessment compute_traffic_cpa(
    const OwnshipKinematics& own,
    const LsfbAdsbEntry_t& target) {
    auto [re, rn] = chart::latlon_to_enu_m(
        chart::LatLon{target.lat_deg, target.lon_deg},
        chart::LatLonRef{chart::LatLon{own.pos.lat_deg, own.pos.lon_deg}});
    const double range_m = std::hypot(re, rn);
    const double range_nm = range_m / chart::M_PER_NM;
    const double rz_ft = static_cast<double>(target.alt_msl_ft) - own.pos.alt_msl_ft;
    const double vert_sep_ft = std::abs(rz_ft);

    auto [own_ue, own_un] = chart::heading_to_unit_en(own.track_deg);
    const double own_ve = own.groundspeed_kt * chart::KT_TO_MPS * own_ue;
    const double own_vn = own.groundspeed_kt * chart::KT_TO_MPS * own_un;

    auto [tgt_ue, tgt_un] = chart::heading_to_unit_en(target.track_deg);
    const double tgt_ve = static_cast<double>(target.groundspeed_kt) * chart::KT_TO_MPS * tgt_ue;
    const double tgt_vn = static_cast<double>(target.groundspeed_kt) * chart::KT_TO_MPS * tgt_un;

    const double v_re = tgt_ve - own_ve;
    const double v_rn = tgt_vn - own_vn;
    const double v_rel2 = v_re * v_re + v_rn * v_rn;

    const double t_cpa_s = std::max(0.0, std::min(120.0, -(re * v_re + rn * v_rn) / (v_rel2 + 1e-6)));
    const double cpa_e = re + t_cpa_s * v_re;
    const double cpa_n = rn + t_cpa_s * v_rn;
    const double d_h_cpa_nm = std::hypot(cpa_e, cpa_n) / chart::M_PER_NM;

    const double v_rz_fps = (static_cast<double>(target.vertical_rate_fpm) - own.vs_fpm) / 60.0;
    const double d_v_cpa_ft = std::abs(rz_ft + t_cpa_s * v_rz_fps);
    const double range_rate_mps = (re * v_re + rn * v_rn) / std::max(range_m, 1.0);

    const double brg_to_tgt =
        (range_m > 1.0) ? chart::wrap_360(std::atan2(re, rn) * chart::RAD_TO_DEG) : own.track_deg;
    const double rel_bearing_deg = chart::heading_diff_deg(brg_to_tgt, own.track_deg);
    const double track_diff_deg = chart::heading_diff_deg(target.track_deg, own.track_deg);

    TrafficGeometry geometry = TrafficGeometry::NONE;
    if (std::abs(std::abs(track_diff_deg) - 180.0) <= spec::HEAD_ON_TRACK_TOL_DEG &&
        std::abs(rel_bearing_deg) <= spec::HEAD_ON_BRG_TOL_DEG) {
        geometry = TrafficGeometry::HEAD_ON;
    } else if (std::abs(track_diff_deg) <= spec::OVERTAKE_TRACK_TOL_DEG &&
               std::abs(rel_bearing_deg) <= spec::OVERTAKE_BRG_TOL_DEG &&
               own.groundspeed_kt >
                   (static_cast<double>(target.groundspeed_kt) + spec::OVERTAKE_GS_MARGIN_KT)) {
        geometry = TrafficGeometry::OVERTAKING;
    } else if (rel_bearing_deg > spec::CROSS_MIN_BRG_DEG && rel_bearing_deg <= spec::CROSS_MAX_BRG_DEG) {
        geometry = TrafficGeometry::CROSSING_FROM_RIGHT;
    } else if (rel_bearing_deg >= -spec::CROSS_MAX_BRG_DEG && rel_bearing_deg < -spec::CROSS_MIN_BRG_DEG) {
        geometry = TrafficGeometry::CROSSING_FROM_LEFT;
    }

    chart::TrafficAlertLevel threat_level = chart::TrafficAlertLevel::NONE;
    if (target.on_ground != 0) {
        if (range_m < 35.0) {
            threat_level = chart::TrafficAlertLevel::RA;
        } else if (range_m < 85.0) {
            threat_level = chart::TrafficAlertLevel::TA;
        } else if (range_m < 250.0) {
            threat_level = chart::TrafficAlertLevel::PROXIMITY;
        }
    } else {
        if ((t_cpa_s <= 48.0 && d_h_cpa_nm < 0.65 && d_v_cpa_ft < 450.0 && range_nm < 4.5) ||
            (range_nm < 0.60 && vert_sep_ft < 400.0)) {
            threat_level = chart::TrafficAlertLevel::RA;
        } else if ((t_cpa_s <= 85.0 && d_h_cpa_nm < 1.10 && d_v_cpa_ft < 700.0 && range_nm < 6.5) ||
                   (range_nm < 1.25 && vert_sep_ft < 650.0)) {
            threat_level = chart::TrafficAlertLevel::TA;
        } else if (range_nm < 4.0 && vert_sep_ft < 1200.0) {
            threat_level = chart::TrafficAlertLevel::PROXIMITY;
        }
    }

    return TrafficCpaAssessment{
        fixed_cstr_to_string(target.icao_hex),
        fixed_cstr_to_string(target.callsign),
        range_nm,
        vert_sep_ft,
        t_cpa_s,
        d_h_cpa_nm,
        d_v_cpa_ft,
        rel_bearing_deg,
        track_diff_deg,
        range_rate_mps,
        geometry,
        threat_level,
    };
}

void Far91113TrafficSupervisor::reset() noexcept {
    active_ = false;
    threat_icao_.clear();
    threat_callsign_.clear();
    geometry_ = TrafficGeometry::NONE;
    avoid_heading_true_deg_.reset();
    avoid_alt_offset_ft_ = 0.0;
    clear_since_s_.reset();
}

Far91113AvoidanceCommand Far91113TrafficSupervisor::step(
    const EstimatedState& est,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    std::optional<double> nominal_track_deg,
    double min_agl_ft) {
    if (est.weight_on_wheels || est.wheel_agl_ft < min_agl_ft || adsb_targets.empty()) {
        reset();
        return Far91113AvoidanceCommand{};
    }

    const double own_track = (est.groundspeed_kt >= 15.0) ? est.track_true_deg : est.heading_true_deg;
    const double ref_track = nominal_track_deg.value_or(own_track);

    std::vector<TrafficCpaAssessment> assessments;
    assessments.reserve(adsb_targets.size());
    const double own_lat = est.lat_deg;
    const double own_lon = est.lon_deg;
    const OwnshipKinematics own_kin{
        chart::GeoPosition{own_lat, own_lon, est.alt_msl_ft},
        est.groundspeed_kt,
        own_track,
        est.vsi_fpm};

    for (const auto& tgt : adsb_targets) {
        if (tgt.on_ground != 0) {
            continue;
        }
        if (std::abs(tgt.lat_deg - own_lat) > 0.16 || std::abs(tgt.lon_deg - own_lon) > 0.20) {
            continue;
        }
        auto a = compute_traffic_cpa(own_kin, tgt);
        if (a.range_nm <= 8.0) {
            assessments.push_back(std::move(a));
        }
    }

    if (assessments.empty()) {
        reset();
        return Far91113AvoidanceCommand{};
    }

    std::sort(
        assessments.begin(),
        assessments.end(),
        [](const TrafficCpaAssessment& lhs, const TrafficCpaAssessment& rhs) {
            const int rl = threat_rank(lhs.threat_level);
            const int rr = threat_rank(rhs.threat_level);
            if (rl != rr) return rl > rr;
            if (lhs.t_cpa_s != rhs.t_cpa_s) return lhs.t_cpa_s < rhs.t_cpa_s;
            if (lhs.d_h_cpa_nm != rhs.d_h_cpa_nm) return lhs.d_h_cpa_nm < rhs.d_h_cpa_nm;
            return lhs.range_nm < rhs.range_nm;
        });
    const auto& worst = assessments.front();

    struct TriggerCand {
        const TrafficCpaAssessment* a = nullptr;
        double offset_deg = 0.0;
        double alt_off = 0.0;
        TrafficGeometry geom = TrafficGeometry::NONE;
    };
    std::optional<TriggerCand> trigger_cand;

    for (const auto& a : assessments) {
        if (a.range_rate_mps > 2.0 && a.range_nm >= 0.70) {
            continue;
        }
        if (a.geometry == TrafficGeometry::HEAD_ON && a.t_cpa_s <= spec::HEAD_ON_TCPA_MAX_S &&
            a.d_h_cpa_nm < spec::HEAD_ON_CPA_NM && a.d_v_cpa_ft < spec::HEAD_ON_DV_FT) {
            trigger_cand = TriggerCand{
                &a, spec::HEAD_ON_OFFSET_DEG, spec::HEAD_ON_ALT_OFFSET_FT, TrafficGeometry::HEAD_ON};
            break;
        }
        if (a.geometry == TrafficGeometry::CROSSING_FROM_RIGHT &&
            a.t_cpa_s <= spec::CROSS_R_TCPA_MAX_S &&
            a.d_h_cpa_nm < spec::CROSS_R_CPA_NM && a.d_v_cpa_ft < spec::CROSS_R_DV_FT) {
            trigger_cand = TriggerCand{
                &a,
                spec::CROSSING_RIGHT_OFFSET_DEG,
                spec::CROSSING_RIGHT_ALT_OFFSET_FT,
                TrafficGeometry::CROSSING_FROM_RIGHT};
            break;
        }
        if (a.geometry == TrafficGeometry::OVERTAKING && a.t_cpa_s <= spec::OVERTAKE_TCPA_MAX_S &&
            a.d_h_cpa_nm < spec::OVERTAKE_CPA_NM && a.d_v_cpa_ft < spec::OVERTAKE_DV_FT) {
            trigger_cand = TriggerCand{
                &a, spec::OVERTAKING_OFFSET_DEG, spec::OVERTAKING_ALT_OFFSET_FT, TrafficGeometry::OVERTAKING};
            break;
        }
        if (a.geometry == TrafficGeometry::CROSSING_FROM_LEFT &&
            a.t_cpa_s <= spec::BLUNDER_LEFT_TCPA_MAX_S &&
            a.d_h_cpa_nm < spec::BLUNDER_LEFT_CPA_NM && a.d_v_cpa_ft < spec::BLUNDER_LEFT_DV_FT) {
            trigger_cand = TriggerCand{
                &a,
                spec::BLUNDER_LEFT_OFFSET_DEG,
                spec::BLUNDER_LEFT_ALT_OFFSET_FT,
                TrafficGeometry::BLUNDER_RA};
            break;
        }
        if (a.threat_level == chart::TrafficAlertLevel::RA &&
            a.range_nm < spec::BLUNDER_RA_RANGE_NM &&
            a.vert_sep_ft < spec::BLUNDER_RA_VERT_FT) {
            trigger_cand = TriggerCand{
                &a,
                spec::BLUNDER_GENERIC_OFFSET_DEG,
                spec::BLUNDER_GENERIC_ALT_OFFSET_FT,
                TrafficGeometry::BLUNDER_RA};
            break;
        }
    }

    if (!active_) {
        if (trigger_cand.has_value()) {
            const auto& a = *trigger_cand->a;
            active_ = true;
            threat_icao_ = a.icao_hex;
            threat_callsign_ = a.callsign;
            geometry_ = trigger_cand->geom;
            avoid_heading_true_deg_ = chart::wrap_360(ref_track + trigger_cand->offset_deg);
            avoid_alt_offset_ft_ = trigger_cand->alt_off;
            clear_since_s_.reset();
        }
    } else {
        const TrafficCpaAssessment* tracked = nullptr;
        for (const auto& a : assessments) {
            if (a.icao_hex == threat_icao_) {
                tracked = &a;
                break;
            }
        }
        if (trigger_cand.has_value() && trigger_cand->a->icao_hex != threat_icao_ &&
            trigger_cand->a->threat_level == chart::TrafficAlertLevel::RA &&
            (tracked == nullptr ||
             threat_rank(trigger_cand->a->threat_level) > threat_rank(tracked->threat_level) ||
             trigger_cand->a->t_cpa_s + 3.0 < tracked->t_cpa_s ||
             trigger_cand->a->range_nm < tracked->range_nm)) {
            const auto& a = *trigger_cand->a;
            threat_icao_ = a.icao_hex;
            threat_callsign_ = a.callsign;
            geometry_ = trigger_cand->geom;
            avoid_heading_true_deg_ = chart::wrap_360(ref_track + trigger_cand->offset_deg);
            avoid_alt_offset_ft_ = trigger_cand->alt_off;
            clear_since_s_.reset();
            tracked = &a;
        }

        bool is_clear = false;
        if (tracked == nullptr) {
            is_clear = true;
        } else if (geometry_ == TrafficGeometry::OVERTAKING) {
            is_clear = (std::abs(tracked->rel_bearing_deg) > 105.0 && tracked->range_nm >= 0.35) ||
                       (tracked->range_rate_mps > 0.5 && tracked->range_nm >= 0.85) ||
                       tracked->vert_sep_ft >= 650.0;
        } else {
            is_clear =
                (tracked->range_rate_mps > 0.5 && (tracked->range_nm >= 0.75 || tracked->vert_sep_ft >= 600.0)) ||
                (std::abs(tracked->rel_bearing_deg) > 100.0 && tracked->range_nm >= 0.65) ||
                tracked->vert_sep_ft >= 650.0 ||
                (tracked->range_rate_mps >= -1.0 && tracked->range_nm >= 1.60) ||
                tracked->range_nm >= 4.8;
        }

        if (is_clear) {
            if (!clear_since_s_.has_value()) {
                clear_since_s_ = est.sim_time_s;
            } else if ((est.sim_time_s - *clear_since_s_) >= CLEAR_HYSTERESIS_S) {
                reset();
            }
        } else {
            clear_since_s_.reset();
            if (tracked != nullptr && tracked->range_nm < 0.65 && tracked->d_h_cpa_nm < 0.45) {
                avoid_heading_true_deg_ = chart::wrap_360(ref_track + 48.0);
                if (avoid_alt_offset_ft_ < 200.0) {
                    avoid_alt_offset_ft_ = 200.0;
                }
            }
        }
    }

    chart::TrafficAlertLevel active_alert = worst.threat_level;
    if (active_ && threat_rank(active_alert) < threat_rank(chart::TrafficAlertLevel::TA)) {
        active_alert = chart::TrafficAlertLevel::TA;
    }

    return Far91113AvoidanceCommand{
        active_,
        active_alert,
        active_ ? threat_callsign_
                : (worst.threat_level != chart::TrafficAlertLevel::NONE ? worst.callsign : ""),
        active_ ? geometry_ : worst.geometry,
        (worst.threat_level != chart::TrafficAlertLevel::NONE) ? std::optional<double>(worst.d_h_cpa_nm) : std::nullopt,
        (worst.threat_level != chart::TrafficAlertLevel::NONE) ? std::optional<double>(worst.t_cpa_s) : std::nullopt,
        active_ ? avoid_heading_true_deg_ : std::nullopt,
        active_ ? avoid_alt_offset_ft_ : 0.0,
    };
}

void GroundTrafficYieldAdvisor::reset() noexcept {
    holding_queue_ = false;
    holding_crossing_ = false;
}

GroundTrafficYieldAdvice GroundTrafficYieldAdvisor::step(
    const chart::Airport& airport,
    const EstimatedState& est,
    const std::vector<chart::AirportNode>& route_nodes,
    int active_seg_idx,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets) {
    if (adsb_targets.empty() || route_nodes.size() < 2) {
        reset();
        return GroundTrafficYieldAdvice{};
    }

    std::vector<chart::EnuCoord> pts;
    pts.reserve(route_nodes.size());
    for (const auto& n : route_nodes) {
        if (airport.nodes.find(n.id) != airport.nodes.end()) {
            pts.push_back(airport.node_enu(n.id));
        } else {
            pts.push_back(airport.latlon_to_enu(chart::LatLon{n.lat_deg, n.lon_deg}));
        }
    }

    const int max_seg = static_cast<int>(pts.size()) - 2;
    const int seg_idx = std::max(0, std::min(active_seg_idx, max_seg));
    const auto own_enu = airport.latlon_to_enu(chart::LatLon{est.lat_deg, est.lon_deg});
    const double own_e = own_enu.east_m;
    const double own_n = own_enu.north_m;
    const auto seg_u = static_cast<std::size_t>(seg_idx);
    const double e1 = pts[seg_u].east_m;
    const double n1 = pts[seg_u].north_m;
    const double e2 = pts[seg_u + 1u].east_m;
    const double n2 = pts[seg_u + 1u].north_m;
    const auto cur_proj = chart::project_onto_segment_m(
        own_enu, chart::EnuSegment{pts[seg_u], pts[seg_u + 1u]});
    const double own_along_cur = cur_proj.along_m;
    const double cur_seg_len = cur_proj.seg_len_m;
    const double cur_seg_hdg = cur_proj.seg_heading_deg;

    struct LookaheadSeg {
        double e1;
        double n1;
        double e2;
        double n2;
        double cum_start_m;
        double seg_len;
        std::string edge_name;
    };
    std::vector<LookaheadSeg> lookahead_segs;
    const double rem_cur = std::max(0.0, cur_seg_len - own_along_cur);
    const auto* cur_edge = airport.edge_between(
        route_nodes[seg_u].id,
        route_nodes[seg_u + 1u].id);
    const std::string cur_ename = (cur_edge != nullptr) ? upper_trim(cur_edge->name) : "";

    double se = own_e;
    double sn = own_n;
    if (cur_seg_len > 1e-3) {
        const double frac0 = std::max(0.0, std::min(1.0, own_along_cur / cur_seg_len));
        se = e1 + frac0 * (e2 - e1);
        sn = n1 + frac0 * (n2 - n1);
    }
    lookahead_segs.push_back({se, sn, e2, n2, 0.0, rem_cur, cur_ename});
    double cum = rem_cur;
    for (std::size_t i = static_cast<std::size_t>(seg_idx) + 1; i + 1 < pts.size(); ++i) {
        if (cum >= LOOKAHEAD_M) {
            break;
        }
        const double pe1 = pts[i].east_m;
        const double pn1 = pts[i].north_m;
        const double pe2 = pts[i + 1].east_m;
        const double pn2 = pts[i + 1].north_m;
        const double slen = std::hypot(pe2 - pe1, pn2 - pn1);
        const auto* edge = airport.edge_between(route_nodes[i].id, route_nodes[i + 1].id);
        const std::string ename = (edge != nullptr) ? upper_trim(edge->name) : "";
        lookahead_segs.push_back({pe1, pn1, pe2, pn2, cum, slen, ename});
        cum += slen;
    }

    std::optional<double> best_cap;
    GroundYieldReason best_reason = GroundYieldReason::CLEAR;
    std::string best_callsign;
    std::optional<double> best_sep;
    std::string blocked_edge;
    bool any_queue_hold = false;
    bool any_cross_hold = false;

    auto [own_ue, own_un] = chart::heading_to_unit_en(est.heading_true_deg);
    const double own_ve = est.groundspeed_kt * chart::KT_TO_MPS * own_ue;
    const double own_vn = est.groundspeed_kt * chart::KT_TO_MPS * own_un;

    for (const auto& tgt : adsb_targets) {
        if ((tgt.on_ground == 0) && (static_cast<double>(tgt.alt_msl_ft) - airport.elevation_ft) >= 45.0) {
            continue;
        }
        const auto t_enu = airport.latlon_to_enu(chart::LatLon{tgt.lat_deg, tgt.lon_deg});
        const double te = t_enu.east_m;
        const double tn = t_enu.north_m;
        const double direct_d = std::hypot(te - own_e, tn - own_n);
        if (direct_d > 270.0) {
            continue;
        }

        double min_lat_off = std::numeric_limits<double>::infinity();
        double proj_ahead_m = -1.0;
        double proj_seg_hdg = cur_seg_hdg;
        std::string proj_edge_name;

        for (const auto& ls : lookahead_segs) {
            if (ls.seg_len < 0.5) {
                continue;
            }
            const auto p = chart::project_onto_segment_m(
                t_enu, chart::EnuSegment{{ls.e1, ls.n1}, {ls.e2, ls.n2}});
            if (p.along_m >= -4.0 && p.along_m <= ls.seg_len + 4.0) {
                const double abs_cr = std::abs(p.cross_m);
                if (abs_cr < min_lat_off) {
                    min_lat_off = abs_cr;
                    proj_ahead_m = ls.cum_start_m + std::max(0.0, std::min(ls.seg_len, p.along_m));
                    proj_seg_hdg = p.seg_heading_deg;
                    proj_edge_name = ls.edge_name;
                }
            }
        }

        if (proj_ahead_m < 0.0) {
            continue;
        }

        const double rel_hdg = std::abs(chart::heading_diff_deg(tgt.track_deg, proj_seg_hdg));
        const std::string tgt_callsign = fixed_cstr_to_string(tgt.callsign);

        if (min_lat_off <= 14.0 && proj_ahead_m >= 0.5 && proj_ahead_m <= LOOKAHEAD_M) {
            if (rel_hdg >= 120.0) {
                auto [d_ne, ne] = airport.nearest_taxiway_distance_m(
                    chart::LatLon{tgt.lat_deg, tgt.lon_deg}, chart::RunwayAccess::EXCLUDE);
                std::string cand_edge =
                    (ne != nullptr && d_ne <= 14.0) ? upper_trim(ne->name) : proj_edge_name;
                if (cand_edge.empty() || cand_edge == "RAMP") {
                    cand_edge = proj_edge_name;
                }
                if (!cand_edge.empty() && cand_edge != "RAMP" && cand_edge.rfind("RWY", 0) != 0) {
                    blocked_edge = cand_edge;
                } else {
                    blocked_edge.clear();
                }
                best_cap = (direct_d <= 65.0) ? 0.0 : 3.0;
                best_reason = GroundYieldReason::HEAD_ON_BLOCKER;
                best_callsign = tgt_callsign;
                best_sep = direct_d;
                break;
            }

            if (rel_hdg <= 70.0) {
                const double stop_thresh = holding_queue_ ? QUEUE_RESUME_M : QUEUE_STOP_M;
                std::optional<double> cap;
                if (direct_d <= stop_thresh || proj_ahead_m <= stop_thresh) {
                    any_queue_hold = true;
                    cap = 0.0;
                } else if (direct_d <= QUEUE_SLOW_M) {
                    cap = std::max(1.5, std::min(6.2, (direct_d - QUEUE_STOP_M) * 0.24));
                }
                if (cap.has_value() && (!best_cap.has_value() || *cap < *best_cap)) {
                    best_cap = cap;
                    best_reason = GroundYieldReason::QUEUE_FOLLOW;
                    best_callsign = tgt_callsign;
                    best_sep = direct_d;
                }
                continue;
            }
        }

        if (min_lat_off > 10.0 && min_lat_off <= 48.0 && rel_hdg > 50.0 && rel_hdg < 135.0 &&
            tgt.groundspeed_kt >= 0.8f) {
            auto [t_ue, t_un] = chart::heading_to_unit_en(tgt.track_deg);
            const double t_ve = static_cast<double>(tgt.groundspeed_kt) * chart::KT_TO_MPS * t_ue;
            const double t_vn = static_cast<double>(tgt.groundspeed_kt) * chart::KT_TO_MPS * t_un;
            const double de = te - own_e;
            const double dn = tn - own_n;
            const double vre = t_ve - own_ve;
            const double vrn = t_vn - own_vn;
            const double v2 = vre * vre + vrn * vrn;
            const double t_cpa = std::max(0.0, std::min(18.0, -(de * vre + dn * vrn) / (v2 + 1e-6)));
            const double d_cpa = std::hypot(de + t_cpa * vre, dn + t_cpa * vrn);
            if (d_cpa < 22.0 || (min_lat_off <= 30.0 && proj_ahead_m <= 32.0)) {
                const double hold_thresh =
                    holding_crossing_ ? CROSSING_RESUME_M : (CROSSING_HOLD_M + 4.0);
                std::optional<double> cap;
                if (proj_ahead_m <= hold_thresh) {
                    any_cross_hold = true;
                    cap = 0.0;
                } else if (proj_ahead_m <= 45.0) {
                    cap = std::max(1.6, (proj_ahead_m - CROSSING_HOLD_M) * 0.22);
                }
                if (cap.has_value() && (!best_cap.has_value() || *cap < *best_cap)) {
                    best_cap = cap;
                    best_reason = GroundYieldReason::CROSSING_HOLD_SHORT;
                    best_callsign = tgt_callsign;
                    best_sep = direct_d;
                }
            }
        }
    }

    holding_queue_ = any_queue_hold;
    holding_crossing_ = any_cross_hold;
    return GroundTrafficYieldAdvice{
        best_cap.has_value(),
        best_cap,
        best_reason,
        best_callsign,
        best_sep,
        blocked_edge,
    };
}

}  // namespace leftseat::pilot::control
