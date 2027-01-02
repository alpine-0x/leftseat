#include "leftseat/sim/atc_traffic.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace leftseat::sim {

namespace {

std::string to_upper(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string to_title(std::string s) {
    bool new_word = true;
    for (char& ch : s) {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalpha(uch)) {
            ch = new_word ? static_cast<char>(std::toupper(uch))
                          : static_cast<char>(std::tolower(uch));
            new_word = false;
        } else {
            new_word = true;
        }
    }
    return s;
}

void copy_ascii(char* dst, std::size_t width, const std::string& src) noexcept {
    std::memset(dst, 0, width);
    const std::size_t n = std::min(width, src.size());
    if (n > 0) {
        std::copy_n(src.data(), n, dst);
    }
}

const chart::Runway& find_runway_by_end(
    const chart::Airport& airport, const std::string& runway_end_id) {
    for (const auto& entry : airport.runways) {
        if (entry.second.end_a.id == runway_end_id ||
            entry.second.end_b.id == runway_end_id) {
            return entry.second;
        }
    }
    throw std::out_of_range(
        "Airport " + airport.icao + " has no runway end '" + runway_end_id + "'");
}

std::string phonetic_twy(const std::string& s) {
    const std::string u = to_upper(s);
    if (u == "A") return "Alpha";
    if (u == "A1") return "Alpha-1";
    if (u == "B") return "Bravo";
    if (u == "C") return "Charlie";
    if (u == "D") return "Delta";
    if (u == "P") return "Papa";
    if (u == "P1") return "Papa-1";
    if (u == "P2") return "Papa-2";
    if (u == "P3") return "Papa-3";
    return u;
}

std::string format_taxiway_phrase(const std::vector<std::string>& seq) {
    if (seq.empty()) {
        return "Alpha";
    }
    std::string out;
    for (std::size_t i = 0; i < seq.size(); ++i) {
        if (i > 0) {
            out += ", ";
        }
        out += phonetic_twy(seq[i]);
    }
    return out;
}

std::string fmt_hdg3(double hdg_deg) {
    int h = static_cast<int>(std::llround(hdg_deg)) % 360;
    if (h <= 0) {
        h += 360;
    }
    char buf[8];
    (void)std::snprintf(buf, sizeof(buf), "%03d", h);
    return std::string(buf);
}

std::string fmt_f0(double v) {
    char buf[32];
    (void)std::snprintf(buf, sizeof(buf), "%.0f", v);
    return std::string(buf);
}

std::string fmt_f1(double v) {
    char buf[32];
    (void)std::snprintf(buf, sizeof(buf), "%.1f", v);
    return std::string(buf);
}

std::string fmt_f2(double v) {
    char buf[32];
    (void)std::snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
}

std::string fmt_squawk(std::uint16_t sq) {
    char buf[16];
    (void)std::snprintf(buf, sizeof(buf), "%04u", static_cast<unsigned>(sq));
    return std::string(buf);
}

}  // namespace

chart::TrafficAlertLevel compute_adsb_threat_level(
    const OwnshipKinematics& own,
    const LsfbAdsbEntry_t& target) noexcept {
    const auto [re, rn] = chart::latlon_to_enu_m(
        chart::LatLon{target.lat_deg, target.lon_deg},
        chart::LatLonRef{own.pos.latlon()});
    const double range_m = std::hypot(re, rn);
    const double range_nm = range_m / chart::M_PER_NM;
    const double rz_ft = static_cast<double>(target.alt_msl_ft) - own.pos.alt_msl_ft;
    const double vert_sep_ft = std::abs(rz_ft);

    if (target.on_ground != 0u) {
        if (range_m < 35.0) return chart::TrafficAlertLevel::RA;
        if (range_m < 85.0) return chart::TrafficAlertLevel::TA;
        if (range_m < 250.0) return chart::TrafficAlertLevel::PROXIMITY;
        return chart::TrafficAlertLevel::NONE;
    }

    const auto [own_ue, own_un] = chart::heading_to_unit_en(own.track_deg);
    const double own_ve = own.groundspeed_kt * chart::KT_TO_MPS * own_ue;
    const double own_vn = own.groundspeed_kt * chart::KT_TO_MPS * own_un;

    const auto [tgt_ue, tgt_un] =
        chart::heading_to_unit_en(static_cast<double>(target.track_deg));
    const double tgt_ve = static_cast<double>(target.groundspeed_kt) * chart::KT_TO_MPS * tgt_ue;
    const double tgt_vn = static_cast<double>(target.groundspeed_kt) * chart::KT_TO_MPS * tgt_un;

    const double v_re = tgt_ve - own_ve;
    const double v_rn = tgt_vn - own_vn;
    const double v_rel2 = v_re * v_re + v_rn * v_rn;

    const double t_cpa_s = std::clamp(-(re * v_re + rn * v_rn) / (v_rel2 + 1e-6), 0.0, 120.0);
    const double cpa_e = re + t_cpa_s * v_re;
    const double cpa_n = rn + t_cpa_s * v_rn;
    const double d_h_cpa_nm = std::hypot(cpa_e, cpa_n) / chart::M_PER_NM;

    const double v_rz_fps = (static_cast<double>(target.vertical_rate_fpm) - own.vs_fpm) / 60.0;
    const double d_v_cpa_ft = std::abs(rz_ft + t_cpa_s * v_rz_fps);

    if ((t_cpa_s <= 48.0 && d_h_cpa_nm < 0.65 && d_v_cpa_ft < 450.0 && range_nm < 4.5) ||
        (range_nm < 0.60 && vert_sep_ft < 400.0)) {
        return chart::TrafficAlertLevel::RA;
    }
    if ((t_cpa_s <= 85.0 && d_h_cpa_nm < 1.10 && d_v_cpa_ft < 700.0 && range_nm < 6.5) ||
        (range_nm < 1.25 && vert_sep_ft < 650.0)) {
        return chart::TrafficAlertLevel::TA;
    }
    if (range_nm < 4.0 && vert_sep_ft < 1200.0) {
        return chart::TrafficAlertLevel::PROXIMITY;
    }
    return chart::TrafficAlertLevel::NONE;
}

TrafficAircraft TrafficAircraft::on_pattern(
    const std::string& icao_hex,
    const std::string& callsign,
    const chart::Airport* airport,
    const std::string& runway_end_id,
    TrafficPatternStage stage,
    std::optional<double> along_m_opt,
    std::optional<double> cross_m_opt,
    bool touch_and_go,
    chart::LateralDirection pattern_side) {
    TrafficAircraft ac;
    const double s = (pattern_side == chart::LateralDirection::LEFT) ? -1.0 : 1.0;
    const double dw_cross = s * 1150.0;
    const double pat_alt = airport ? airport->pattern_altitude_agl_ft : 1000.0;

    double a = 0.0;
    double c = 0.0;
    double alt = 4.0;
    double spd = 0.0;
    bool gnd = true;
    switch (stage) {
        case TrafficPatternStage::UPWIND:
            a = along_m_opt.value_or(600.0);
            c = cross_m_opt.value_or(0.0);
            alt = 400.0;
            spd = 76.0;
            gnd = false;
            break;
        case TrafficPatternStage::CROSSWIND:
            a = along_m_opt.value_or(1300.0);
            c = cross_m_opt.value_or(s * 500.0);
            alt = 850.0;
            spd = 80.0;
            gnd = false;
            break;
        case TrafficPatternStage::DOWNWIND:
            a = along_m_opt.value_or(200.0);
            c = cross_m_opt.value_or(dw_cross);
            alt = pat_alt;
            spd = 85.0;
            gnd = false;
            break;
        case TrafficPatternStage::BASE:
            a = along_m_opt.value_or(-2400.0);
            c = cross_m_opt.value_or(s * 650.0);
            alt = 600.0;
            spd = 72.0;
            gnd = false;
            break;
        case TrafficPatternStage::FINAL:
            a = along_m_opt.value_or(-1800.0);
            c = cross_m_opt.value_or(0.0);
            alt = std::max(40.0, (-a + 80.0) * std::tan(3.0 * chart::DEG_TO_RAD) * chart::FT_PER_M);
            spd = 66.0;
            gnd = false;
            break;
        case TrafficPatternStage::TAKEOFF_ROLL:
            a = along_m_opt.value_or(40.0);
            c = cross_m_opt.value_or(0.0);
            alt = 4.0;
            spd = 15.0;
            gnd = true;
            break;
        default:
            a = along_m_opt.value_or(0.0);
            c = cross_m_opt.value_or(s * 40.0);
            break;
    }

    ac.icao_hex = icao_hex;
    ac.callsign = callsign;
    ac.airport = airport;
    ac.runway_end_id = runway_end_id;
    ac.stage = stage;
    ac.along_m = a;
    ac.cross_m = c;
    ac.alt_agl_ft = alt;
    ac.speed_kt = spd;
    ac.on_ground = gnd;
    ac.touch_and_go = touch_and_go;
    ac.pattern_side = pattern_side;
    ac.pattern_alt_agl_ft = pat_alt;
    ac.mode = TrafficMode::PATTERN;

    if (airport && !runway_end_id.empty()) {
        const auto ref = airport->get_runway_by_end(runway_end_id);
        ac.sync_heading_for_stage(ref.thr.heading_true_deg);
    }
    return ac;
}

TrafficAircraft TrafficAircraft::runway_intruder(
    const std::string& icao_hex,
    const std::string& callsign,
    const chart::Airport* airport,
    const std::string& runway_end_id,
    double along_m,
    double hold_duration_s) {
    TrafficAircraft ac;
    ac.icao_hex = icao_hex;
    ac.callsign = callsign;
    ac.airport = airport;
    ac.runway_end_id = runway_end_id;
    ac.stage = TrafficPatternStage::RUNWAY_INCURSION;
    ac.along_m = along_m;
    ac.cross_m = 0.0;
    ac.alt_agl_ft = 4.0;
    ac.speed_kt = 3.0;
    ac.on_ground = true;
    ac.touch_and_go = false;
    ac.incursion_hold_s = hold_duration_s;
    ac.mode = TrafficMode::PATTERN;
    if (airport && !runway_end_id.empty()) {
        const auto ref = airport->get_runway_by_end(runway_end_id);
        ac.sync_heading_for_stage(ref.thr.heading_true_deg);
    }
    return ac;
}

TrafficAircraft TrafficAircraft::enroute(
    const std::string& icao_hex,
    const std::string& callsign,
    std::vector<EnrouteWaypoint> waypoints,
    double speed_kt,
    bool cooperative_far91113,
    bool loop,
    const chart::Airport* airport) {
    if (waypoints.empty()) {
        throw std::invalid_argument("Enroute traffic requires at least 1 waypoint");
    }
    TrafficAircraft ac;
    ac.icao_hex = icao_hex;
    ac.callsign = callsign;
    ac.airport = airport;
    ac.stage = TrafficPatternStage::ENROUTE;
    ac.speed_kt = speed_kt;
    ac.on_ground = false;
    ac.touch_and_go = false;
    ac.mode = TrafficMode::ENROUTE;
    ac.lat_deg = waypoints[0].lat_deg;
    ac.lon_deg = waypoints[0].lon_deg;
    ac.alt_msl_ft = waypoints[0].alt_msl_ft;
    ac.enroute_waypoints_ = std::move(waypoints);
    ac.cooperative_far91113 = cooperative_far91113;
    ac.enroute_loop = loop;
    if (ac.enroute_waypoints_.size() >= 2) {
        ac.heading_true_deg = chart::bearing_deg(chart::GeoSegment2D{
            {ac.lat_deg, ac.lon_deg},
            {ac.enroute_waypoints_[1].lat_deg, ac.enroute_waypoints_[1].lon_deg}});
        ac.enroute_wp_idx_ = 1;
    }
    return ac;
}

TrafficAircraft TrafficAircraft::on_ground_taxi(
    const std::string& icao_hex,
    const std::string& callsign,
    const chart::Airport* airport,
    std::vector<chart::AirportNode> route_nodes,
    double speed_kt,
    std::optional<std::size_t> hold_at_index,
    double hold_duration_s,
    const std::string& depart_runway_id,
    bool yield_to_others) {
    if (route_nodes.empty() || !airport) {
        throw std::invalid_argument("Ground taxi traffic requires airport and at least 1 AirportNode");
    }
    TrafficAircraft ac;
    const auto& n0 = route_nodes[0];
    double hdg0 = n0.heading_deg.value_or(0.0);
    std::string twy_name;
    if (route_nodes.size() >= 2) {
        hdg0 = chart::bearing_deg(chart::GeoSegment2D{
            {n0.lat_deg, n0.lon_deg},
            {route_nodes[1].lat_deg, route_nodes[1].lon_deg}});
        if (const auto* edge = airport->edge_between(n0.id, route_nodes[1].id)) {
            twy_name = to_upper(edge->name);
        }
    }
    ac.icao_hex = icao_hex;
    ac.callsign = callsign;
    ac.airport = airport;
    ac.runway_end_id =
        !depart_runway_id.empty()
            ? depart_runway_id
            : (airport->runways.empty() ? std::string("") : airport->runways.begin()->second.end_a.id);
    ac.stage = TrafficPatternStage::GROUND_TAXI;
    ac.speed_kt = (route_nodes.size() < 2) ? 0.0 : speed_kt;
    ac.heading_true_deg = hdg0;
    ac.on_ground = true;
    ac.touch_and_go = false;
    ac.mode = TrafficMode::GROUND_TAXI;
    ac.lat_deg = n0.lat_deg;
    ac.lon_deg = n0.lon_deg;
    ac.alt_msl_ft = airport->elevation_ft + 4.0;
    ac.taxi_route_ = std::move(route_nodes);
    ac.taxi_idx_ = 0;
    ac.taxi_nominal_speed_kt_ = speed_kt;
    ac.taxi_hold_index_ = hold_at_index;
    ac.taxi_hold_duration_s_ = std::max(0.0, hold_duration_s);
    ac.depart_runway_id = depart_runway_id;
    ac.yield_to_others = yield_to_others;
    ac.current_taxiway_name = twy_name;
    return ac;
}

void TrafficAircraft::sync_heading_for_stage(double rwy_hdg) noexcept {
    const double s = pattern_side_sign();
    switch (stage) {
        case TrafficPatternStage::TAKEOFF_ROLL:
        case TrafficPatternStage::UPWIND:
        case TrafficPatternStage::FINAL:
        case TrafficPatternStage::LANDING_ROLLOUT:
        case TrafficPatternStage::RUNWAY_INCURSION:
            heading_true_deg = rwy_hdg;
            break;
        case TrafficPatternStage::CROSSWIND:
        case TrafficPatternStage::EXITING:
        case TrafficPatternStage::HOLD_SHORT:
        case TrafficPatternStage::PARKED:
            heading_true_deg = chart::wrap_360(rwy_hdg + (s > 0.0 ? 90.0 : -90.0));
            break;
        case TrafficPatternStage::DOWNWIND:
            heading_true_deg = chart::wrap_360(rwy_hdg + 180.0);
            break;
        case TrafficPatternStage::BASE:
            heading_true_deg = chart::wrap_360(rwy_hdg + (s > 0.0 ? -90.0 : 90.0));
            break;
        case TrafficPatternStage::ENROUTE:
        case TrafficPatternStage::GROUND_TAXI:
            break;
    }
}

double TrafficAircraft::move_toward(
    double target_along, double target_cross, double spd_kt, double dt) noexcept {
    const double da = target_along - along_m;
    const double dc = target_cross - cross_m;
    const double dist = std::hypot(da, dc);
    const double step_m = std::max(0.0, spd_kt) * chart::KT_TO_MPS * dt;
    if (dist > 1e-3) {
        const double frac = std::min(1.0, step_m / dist);
        along_m += da * frac;
        cross_m += dc * frac;
    }
    return std::max(0.0, dist - step_m);
}

void TrafficAircraft::step_enroute(
    double dt, const std::optional<PlayerTrafficPos>& player_pos) {
    on_ground = false;
    stage = TrafficPatternStage::ENROUTE;
    if (enroute_waypoints_.empty()) {
        return;
    }
    std::size_t idx = std::min(enroute_wp_idx_, enroute_waypoints_.size() - 1);
    double w_lat = enroute_waypoints_[idx].lat_deg;
    double w_lon = enroute_waypoints_[idx].lon_deg;
    double w_alt = enroute_waypoints_[idx].alt_msl_ft;
    double dist_m = chart::distance_m(chart::LatLon{lat_deg, lon_deg}, chart::LatLon{w_lat, w_lon});

    if (dist_m <= std::max(140.0, 2.2 * speed_kt * chart::KT_TO_MPS)) {
        if (enroute_wp_idx_ + 1 < enroute_waypoints_.size()) {
            ++enroute_wp_idx_;
            w_lat = enroute_waypoints_[enroute_wp_idx_].lat_deg;
            w_lon = enroute_waypoints_[enroute_wp_idx_].lon_deg;
            w_alt = enroute_waypoints_[enroute_wp_idx_].alt_msl_ft;
            dist_m = chart::distance_m(chart::LatLon{lat_deg, lon_deg}, chart::LatLon{w_lat, w_lon});
        } else if (enroute_loop && enroute_waypoints_.size() >= 2) {
            enroute_wp_idx_ = 0;
            w_lat = enroute_waypoints_[0].lat_deg;
            w_lon = enroute_waypoints_[0].lon_deg;
            w_alt = enroute_waypoints_[0].alt_msl_ft;
            dist_m = chart::distance_m(chart::LatLon{lat_deg, lon_deg}, chart::LatLon{w_lat, w_lon});
        }
    }

    double desired_hdg =
        (dist_m > 30.0)
            ? chart::bearing_deg(chart::GeoSegment2D{{lat_deg, lon_deg}, {w_lat, w_lon}})
            : heading_true_deg;

    if (cooperative_far91113 && player_pos.has_value() && !player_pos->weight_on_wheels) {
        const double d_p_nm =
            chart::distance_m(chart::LatLon{lat_deg, lon_deg}, player_pos->pos.latlon()) /
            chart::M_PER_NM;
        if (d_p_nm <= 2.2 && std::abs(player_pos->pos.alt_msl_ft - alt_msl_ft) <= 500.0) {
            const double rel_brg = chart::heading_diff_deg(
                chart::bearing_deg(chart::GeoSegment2D{{lat_deg, lon_deg}, player_pos->pos.latlon()}),
                heading_true_deg);
            const double hdg_opp = std::abs(chart::heading_diff_deg(
                heading_true_deg, chart::wrap_360(player_pos->heading_true_deg + 180.0)));
            if (std::abs(rel_brg) <= 35.0 && hdg_opp <= 30.0) {
                desired_hdg = chart::wrap_360(desired_hdg + 25.0);
            }
        }
    }

    const double hdg_err = chart::heading_diff_deg(desired_hdg, heading_true_deg);
    const double max_turn = 3.0 * dt;
    heading_true_deg = chart::wrap_360(heading_true_deg + std::clamp(hdg_err, -max_turn, max_turn));

    const double alt_err = w_alt - alt_msl_ft;
    vs_fpm = std::clamp(alt_err * 2.0, -700.0, 700.0);
    alt_msl_ft += (vs_fpm / 60.0) * dt;

    const double step_m = std::max(0.0, speed_kt) * chart::KT_TO_MPS * dt;
    const auto [ue, un] = chart::heading_to_unit_en(heading_true_deg);
    const auto next_ll = chart::enu_to_latlon(
        chart::EnuCoord{step_m * ue, step_m * un},
        chart::LatLonRef{chart::LatLon{lat_deg, lon_deg}});
    lat_deg = next_ll.lat_deg;
    lon_deg = next_ll.lon_deg;
}

void TrafficAircraft::step_ground_taxi(
    double dt,
    const std::optional<PlayerTrafficPos>& player_pos,
    const std::vector<TrafficAircraft>* other_aircraft) {
    on_ground = true;
    vs_fpm = 0.0;
    if (airport) {
        alt_msl_ft = airport->elevation_ft + 4.0;
    }
    if (taxi_route_.size() < 2 || taxi_idx_ >= taxi_route_.size() - 1) {
        speed_kt = 0.0;
        stage = TrafficPatternStage::PARKED;
        return;
    }

    if (taxi_hold_index_.has_value() && taxi_idx_ == *taxi_hold_index_ &&
        taxi_hold_elapsed_s_ < taxi_hold_duration_s_) {
        taxi_hold_elapsed_s_ += dt;
        speed_kt = 0.0;
        stage = TrafficPatternStage::HOLD_SHORT;
        return;
    }

    const auto& u_node = taxi_route_[taxi_idx_];
    const auto& v_node = taxi_route_[taxi_idx_ + 1];
    if (airport) {
        if (const auto* edge = airport->edge_between(u_node.id, v_node.id)) {
            current_taxiway_name = to_upper(edge->name);
        }
    }

    const double dist_to_v = chart::distance_m(
        chart::LatLon{lat_deg, lon_deg}, chart::LatLon{v_node.lat_deg, v_node.lon_deg});
    const double seg_hdg =
        (dist_to_v > 0.5)
            ? chart::bearing_deg(chart::GeoSegment2D{{lat_deg, lon_deg}, {v_node.lat_deg, v_node.lon_deg}})
            : heading_true_deg;
    heading_true_deg = seg_hdg;

    bool blocked_ahead = false;
    if (yield_to_others) {
        if (player_pos.has_value() && player_pos->weight_on_wheels) {
            const double d_p =
                chart::distance_m(chart::LatLon{lat_deg, lon_deg}, player_pos->pos.latlon());
            if (d_p < 22.0) {
                const double brg_p =
                    chart::bearing_deg(chart::GeoSegment2D{{lat_deg, lon_deg}, player_pos->pos.latlon()});
                if (std::abs(chart::heading_diff_deg(brg_p, seg_hdg)) <= 45.0) {
                    blocked_ahead = true;
                }
            }
        }
        if (!blocked_ahead && other_aircraft) {
            for (const auto& other : *other_aircraft) {
                if (&other == this || !other.active || !other.on_ground) {
                    continue;
                }
                const auto& ot = other.cached_adsb_target();
                const double d_o = chart::distance_m(
                    chart::LatLon{lat_deg, lon_deg}, chart::LatLon{ot.lat_deg, ot.lon_deg});
                if (d_o < 22.0) {
                    const double brg_o = chart::bearing_deg(
                        chart::GeoSegment2D{{lat_deg, lon_deg}, {ot.lat_deg, ot.lon_deg}});
                    if (std::abs(chart::heading_diff_deg(brg_o, seg_hdg)) <= 45.0) {
                        blocked_ahead = true;
                        break;
                    }
                }
            }
        }
    }

    if (blocked_ahead) {
        speed_kt = 0.0;
        stage = TrafficPatternStage::HOLD_SHORT;
        return;
    }

    double target_spd = taxi_nominal_speed_kt_;
    if (taxi_idx_ + 2 < taxi_route_.size() && dist_to_v <= 14.0) {
        const auto& nxt_node = taxi_route_[taxi_idx_ + 2];
        const double nxt_hdg = chart::bearing_deg(chart::GeoSegment2D{
            {v_node.lat_deg, v_node.lon_deg}, {nxt_node.lat_deg, nxt_node.lon_deg}});
        if (std::abs(chart::heading_diff_deg(nxt_hdg, seg_hdg)) >= 18.0) {
            target_spd = std::min(target_spd, 2.8);
        }
    }
    speed_kt = target_spd;
    stage = TrafficPatternStage::GROUND_TAXI;

    const double step_m = std::max(0.0, speed_kt) * chart::KT_TO_MPS * dt;
    if (step_m >= dist_to_v) {
        lat_deg = v_node.lat_deg;
        lon_deg = v_node.lon_deg;
        ++taxi_idx_;
        if (taxi_idx_ >= taxi_route_.size() - 1) {
            if (!depart_runway_id.empty() && airport) {
                mode = TrafficMode::PATTERN;
                runway_end_id = depart_runway_id;
                stage = TrafficPatternStage::TAKEOFF_ROLL;
                along_m = 36.0;
                cross_m = 0.0;
                alt_agl_ft = 4.0;
                speed_kt = 12.0;
                current_taxiway_name.clear();
                const auto ref = airport->get_runway_by_end(depart_runway_id);
                sync_heading_for_stage(ref.thr.heading_true_deg);
            } else {
                speed_kt = 0.0;
                stage = TrafficPatternStage::PARKED;
            }
        }
    } else {
        const auto [ue, un] = chart::heading_to_unit_en(seg_hdg);
        const auto next_ll = chart::enu_to_latlon(
            chart::EnuCoord{step_m * ue, step_m * un},
            chart::LatLonRef{chart::LatLon{lat_deg, lon_deg}});
        lat_deg = next_ll.lat_deg;
        lon_deg = next_ll.lon_deg;
    }
}

std::optional<chart::RadioMessage> TrafficAircraft::step(
    double dt,
    double sim_time_s,
    const std::function<std::uint32_t()>& msg_id_fn,
    const std::optional<PlayerTrafficPos>& player_pos,
    const std::vector<TrafficAircraft>* other_aircraft) {
    if (!active) {
        return std::nullopt;
    }
    cached_adsb_.reset();

    if (mode == TrafficMode::ENROUTE) {
        step_enroute(dt, player_pos);
        return std::nullopt;
    }
    if (mode == TrafficMode::GROUND_TAXI) {
        step_ground_taxi(dt, player_pos, other_aircraft);
        return std::nullopt;
    }
    if (!airport) {
        return std::nullopt;
    }

    const auto ref = airport->get_runway_by_end(runway_end_id);
    const auto& rwy = ref.runway;
    const double rwy_hdg = ref.thr.heading_true_deg;
    const double s = pattern_side_sign();
    const double dw_cross = s * downwind_offset_m;

    if (stage == TrafficPatternStage::RUNWAY_INCURSION) {
        on_ground = true;
        alt_agl_ft = 4.0;
        vs_fpm = 0.0;
        incursion_elapsed_s_ += dt;
        speed_kt = (incursion_elapsed_s_ < incursion_hold_s) ? 4.0 : 8.0;
        along_m = std::min(rwy.length_m() - 60.0, along_m + speed_kt * chart::KT_TO_MPS * dt * 0.2);
        sync_heading_for_stage(rwy_hdg);
        if (incursion_hold_s > 0.0 && incursion_elapsed_s_ >= incursion_hold_s) {
            stage = TrafficPatternStage::EXITING;
        }
    } else if (stage == TrafficPatternStage::TAKEOFF_ROLL) {
        on_ground = true;
        alt_agl_ft = 4.0;
        vs_fpm = 0.0;
        speed_kt = std::min(60.0, speed_kt + 4.5 * dt);
        along_m += speed_kt * chart::KT_TO_MPS * dt;
        cross_m *= std::max(0.0, 1.0 - 0.5 * dt);
        sync_heading_for_stage(rwy_hdg);
        if (speed_kt >= 56.0) {
            stage = TrafficPatternStage::UPWIND;
            on_ground = false;
        }
    } else if (stage == TrafficPatternStage::UPWIND) {
        on_ground = false;
        speed_kt = 76.0;
        vs_fpm = 650.0;
        alt_agl_ft = std::min(pattern_alt_agl_ft, alt_agl_ft + (vs_fpm / 60.0) * dt);
        along_m += speed_kt * chart::KT_TO_MPS * dt;
        sync_heading_for_stage(rwy_hdg);
        if (along_m >= crosswind_along_m && alt_agl_ft >= 550.0) {
            stage = TrafficPatternStage::CROSSWIND;
        }
    } else if (stage == TrafficPatternStage::CROSSWIND) {
        on_ground = false;
        speed_kt = 80.0;
        const double climb_need = pattern_alt_agl_ft - alt_agl_ft;
        vs_fpm = std::clamp(climb_need * 2.5, -300.0, 600.0);
        alt_agl_ft += (vs_fpm / 60.0) * dt;
        const double rem = move_toward(crosswind_along_m, dw_cross, speed_kt, dt);
        sync_heading_for_stage(rwy_hdg);
        if (rem < 40.0) {
            stage = TrafficPatternStage::DOWNWIND;
        }
    } else if (stage == TrafficPatternStage::DOWNWIND) {
        on_ground = false;
        speed_kt = 85.0;
        const double alt_target =
            (along_m > 0.0) ? pattern_alt_agl_ft : std::max(700.0, pattern_alt_agl_ft - 0.12 * (-along_m));
        vs_fpm = std::clamp((alt_target - alt_agl_ft) * 2.0, -450.0, 400.0);
        alt_agl_ft += (vs_fpm / 60.0) * dt;
        const double rem = move_toward(base_along_m, dw_cross, speed_kt, dt);
        sync_heading_for_stage(rwy_hdg);
        if (rem < 40.0) {
            stage = TrafficPatternStage::BASE;
        }
    } else if (stage == TrafficPatternStage::BASE) {
        on_ground = false;
        speed_kt = 72.0;
        const double gs_alt =
            std::max(420.0, (-base_along_m + 80.0) * std::tan(3.0 * chart::DEG_TO_RAD) * chart::FT_PER_M);
        vs_fpm = std::clamp((gs_alt - alt_agl_ft) * 2.0, -550.0, 200.0);
        alt_agl_ft += (vs_fpm / 60.0) * dt;
        const double rem = move_toward(base_along_m, 0.0, speed_kt, dt);
        sync_heading_for_stage(rwy_hdg);
        if (rem < 40.0) {
            stage = TrafficPatternStage::FINAL;
        }
    } else if (stage == TrafficPatternStage::FINAL) {
        on_ground = false;
        speed_kt = 66.0;
        along_m += speed_kt * chart::KT_TO_MPS * dt;
        cross_m *= std::max(0.0, 1.0 - 0.6 * dt);
        const double dist_to_aim = std::max(0.0, 80.0 - along_m);
        const double target_alt =
            4.0 + dist_to_aim * std::tan(3.0 * chart::DEG_TO_RAD) * chart::FT_PER_M;
        const double prev_alt = alt_agl_ft;
        alt_agl_ft = std::max(
            4.0,
            alt_agl_ft + std::clamp((target_alt - alt_agl_ft) * 1.5, -550.0 / 60.0, 100.0 / 60.0) * dt);
        vs_fpm = ((alt_agl_ft - prev_alt) / std::max(dt, 1e-4)) * 60.0;
        sync_heading_for_stage(rwy_hdg);
        if (along_m >= 80.0 && alt_agl_ft <= 6.5) {
            alt_agl_ft = 4.0;
            vs_fpm = 0.0;
            on_ground = true;
            stage = touch_and_go ? TrafficPatternStage::TAKEOFF_ROLL
                                 : TrafficPatternStage::LANDING_ROLLOUT;
        }
    } else if (stage == TrafficPatternStage::LANDING_ROLLOUT) {
        on_ground = true;
        alt_agl_ft = 4.0;
        vs_fpm = 0.0;
        speed_kt = std::max(8.0, speed_kt - 6.0 * dt);
        along_m += speed_kt * chart::KT_TO_MPS * dt;
        sync_heading_for_stage(rwy_hdg);
        if (speed_kt <= 10.0 || along_m >= rwy.length_m() - 120.0) {
            stage = TrafficPatternStage::EXITING;
        }
    } else if (stage == TrafficPatternStage::EXITING) {
        on_ground = true;
        alt_agl_ft = 4.0;
        vs_fpm = 0.0;
        speed_kt = 8.0;
        const double exit_cross = s * 80.0;
        const double rem = move_toward(along_m, exit_cross, speed_kt, dt);
        sync_heading_for_stage(rwy_hdg);
        if (rem < 3.0) {
            stage = TrafficPatternStage::PARKED;
            speed_kt = 0.0;
        }
    } else {
        on_ground = true;
        alt_agl_ft = 4.0;
        vs_fpm = 0.0;
        speed_kt = 0.0;
        sync_heading_for_stage(rwy_hdg);
    }

    if (!airport->frequencies.towered && stage != stage_announced_ &&
        (stage == TrafficPatternStage::TAKEOFF_ROLL || stage == TrafficPatternStage::DOWNWIND ||
         stage == TrafficPatternStage::BASE || stage == TrafficPatternStage::FINAL ||
         stage == TrafficPatternStage::EXITING)) {
        stage_announced_ = stage;
        const double ctaf_freq = airport->frequencies.primary_tower_freq();
        std::string phrase;
        if (stage == TrafficPatternStage::TAKEOFF_ROLL) {
            phrase = airport->icao + " traffic, " + callsign + " departing Runway " + runway_end_id + ".";
        } else if (stage == TrafficPatternStage::DOWNWIND) {
            phrase = airport->icao + " traffic, " + callsign + " downwind Runway " + runway_end_id + ".";
        } else if (stage == TrafficPatternStage::BASE) {
            phrase = airport->icao + " traffic, " + callsign + " turning base Runway " + runway_end_id + ".";
        } else if (stage == TrafficPatternStage::FINAL) {
            phrase = airport->icao + " traffic, " + callsign + " turning final Runway " + runway_end_id + ".";
        } else {
            phrase = airport->icao + " traffic, " + callsign + " clear of Runway " + runway_end_id + ".";
        }
        chart::RadioMessage msg;
        msg.sim_time_s = sim_time_s;
        msg.freq_mhz = ctaf_freq;
        msg.sender = callsign;
        msg.recipient = airport->icao + " TRAFFIC";
        msg.facility = chart::RadioFacility::TRAFFIC;
        msg.intent = chart::RadioIntent::CTAF_ADVISORY;
        msg.airport_icao = airport->icao;
        msg.runway_id = runway_end_id;
        msg.phraseology = std::move(phrase);
        msg.msg_id = msg_id_fn();
        return msg;
    }
    return std::nullopt;
}

const LsfbAdsbEntry_t& TrafficAircraft::cached_adsb_target() const {
    if (!cached_adsb_.has_value()) {
        cached_adsb_ = to_adsb_target();
    }
    return *cached_adsb_;
}

LsfbAdsbEntry_t TrafficAircraft::to_adsb_target() const {
    LsfbAdsbEntry_t tgt{};
    copy_ascii(tgt.icao_hex, sizeof(tgt.icao_hex), icao_hex);
    copy_ascii(tgt.callsign, sizeof(tgt.callsign), callsign);
    tgt.on_ground = on_ground ? 1u : 0u;
    tgt.threat_level = 0u;

    if (mode == TrafficMode::ENROUTE || mode == TrafficMode::GROUND_TAXI || !airport) {
        tgt.lat_deg = lat_deg;
        tgt.lon_deg = lon_deg;
        tgt.alt_msl_ft = static_cast<float>(alt_msl_ft);
        tgt.groundspeed_kt = static_cast<float>(speed_kt);
        tgt.track_deg = static_cast<float>(heading_true_deg);
        tgt.vertical_rate_fpm = static_cast<float>(vs_fpm);
        cached_adsb_ = tgt;
        return tgt;
    }

    if (!cached_rwy_ || cached_rwy_id_ != runway_end_id) {
        cached_rwy_ = &find_runway_by_end(*airport, runway_end_id);
        cached_rwy_id_ = runway_end_id;
    }
    const auto en = cached_rwy_->enu_from_local(
        runway_end_id,
        chart::RunwayLocalCoord{along_m, cross_m},
        chart::LatLonRef{chart::LatLon{airport->ref_lat_deg, airport->ref_lon_deg}});
    const auto ll = airport->enu_to_latlon(en);
    tgt.lat_deg = ll.lat_deg;
    tgt.lon_deg = ll.lon_deg;
    tgt.alt_msl_ft = static_cast<float>(airport->elevation_ft + alt_agl_ft);
    tgt.groundspeed_kt = static_cast<float>(speed_kt);
    tgt.track_deg = static_cast<float>(heading_true_deg);
    tgt.vertical_rate_fpm = static_cast<float>(vs_fpm);
    cached_adsb_ = tgt;
    return tgt;
}

std::pair<std::vector<LsfbAdsbEntry_t>, std::vector<chart::RadioMessage>> TrafficManager::step(
    double dt,
    double sim_time_s,
    const std::optional<PlayerTrafficPos>& player_pos) {
    std::vector<LsfbAdsbEntry_t> targets;
    std::vector<chart::RadioMessage> msgs;
    targets.reserve(aircraft.size());
    auto id_fn = [this]() -> std::uint32_t { return next_msg_id(); };
    for (auto& ac : aircraft) {
        if (!ac.active) {
            continue;
        }
        auto msg = ac.step(dt, sim_time_s, id_fn, player_pos, &aircraft);
        if (msg.has_value()) {
            msgs.push_back(std::move(*msg));
        }
        targets.push_back(ac.to_adsb_target());
    }
    return {std::move(targets), std::move(msgs)};
}

std::unordered_set<std::string> TrafficManager::occupied_taxiways(
    const chart::Airport& airport) const {
    std::unordered_set<std::string> occ;
    for (const auto& ac : aircraft) {
        if (!ac.active || !ac.on_ground) {
            continue;
        }
        const auto tgt = ac.to_adsb_target();
        if (chart::distance_m(
                chart::LatLon{tgt.lat_deg, tgt.lon_deg},
                chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}) > 4500.0) {
            continue;
        }
        if (ac.mode == TrafficMode::GROUND_TAXI && !ac.current_taxiway_name.empty()) {
            const std::string name = to_upper(ac.current_taxiway_name);
            if (!name.empty() && name != "RAMP" && name.rfind("RWY", 0) != 0) {
                occ.insert(name);
                continue;
            }
        }
        const auto [d_m, edge] = airport.nearest_taxiway_distance_m(
            chart::LatLon{tgt.lat_deg, tgt.lon_deg}, chart::RunwayAccess::EXCLUDE);
        if (edge && d_m <= 16.0) {
            const std::string name = to_upper(edge->name);
            if (!name.empty() && name != "RAMP" && name.rfind("RWY", 0) != 0) {
                occ.insert(name);
            }
        }
    }
    return occ;
}

std::vector<LsfbAdsbEntry_t> TrafficManager::current_adsb_targets() const {
    std::vector<LsfbAdsbEntry_t> out;
    out.reserve(aircraft.size());
    for (const auto& ac : aircraft) {
        if (ac.active) {
            out.push_back(ac.cached_adsb_target());
        }
    }
    return out;
}

RunwayOccupancySnapshot TrafficManager::runway_occupancy(
    const chart::Airport& airport, const std::string& runway_end_id) const {
    RunwayOccupancySnapshot snap;
    const auto ref = airport.get_runway_by_end(runway_end_id);
    const auto& rwy = ref.runway;
    const auto& thr = ref.thr;
    for (const auto& ac : aircraft) {
        if (!ac.active) {
            continue;
        }
        const auto tgt = ac.to_adsb_target();
        if (chart::distance_m(
                chart::LatLon{tgt.lat_deg, tgt.lon_deg},
                chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}) > 12000.0) {
            continue;
        }
        const auto [along_m, cross_m] = rwy.local_frame(chart::LocalFrameQuery{
            runway_end_id,
            chart::LatLon{tgt.lat_deg, tgt.lon_deg},
            chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}}});
        const double agl_ft = static_cast<double>(tgt.alt_msl_ft) - thr.elevation_ft;
        if (-120.0 <= along_m && along_m <= (rwy.length_m() + 60.0) &&
            std::abs(cross_m) <= 32.0 && agl_ft <= 200.0) {
            snap.on_runway.push_back(ac.callsign);
        } else if (-2200.0 <= along_m && along_m < -120.0 &&
                   std::abs(cross_m) <= 250.0 && agl_ft <= 650.0) {
            snap.short_final.push_back(ac.callsign);
            snap.base_or_final.push_back(ac.callsign);
        } else if (-3500.0 <= along_m && along_m < -120.0 &&
                   std::abs(cross_m) <= 1350.0 && agl_ft <= 1250.0) {
            if (ac.stage == TrafficPatternStage::BASE || ac.stage == TrafficPatternStage::FINAL) {
                snap.base_or_final.push_back(ac.callsign);
            }
        }
    }
    return snap;
}

AtcEngine::AtcEngine(
    WorldModel* world_in,
    TrafficManager traffic_in,
    std::string player_callsign_in,
    bool deny_bravo_in,
    int hold_circuits_in,
    std::vector<std::string> dep_twys,
    std::vector<std::string> arr_twys,
    std::string ground_hs_node,
    bool radar_vectors_in,
    std::string dest_icao_in,
    std::string dest_rwy_in)
    : world(world_in),
      traffic(std::move(traffic_in)),
      player_callsign(std::move(player_callsign_in)),
      deny_bravo_transition(deny_bravo_in),
      hold_next_arrival_circuits(std::max(0, hold_circuits_in)),
      ground_hold_short_node(std::move(ground_hs_node)),
      radar_vectors_arrival(radar_vectors_in),
      destination_icao(to_upper(std::move(dest_icao_in))),
      destination_runway_id(to_upper(std::move(dest_rwy_in))) {
    for (const auto& s : dep_twys) {
        const auto u = to_upper(s);
        if (!u.empty()) assigned_departure_taxiways.push_back(u);
    }
    for (const auto& s : arr_twys) {
        const auto u = to_upper(s);
        if (!u.empty()) assigned_arrival_taxiways.push_back(u);
    }
}

double AtcEngine::compute_terminal_mva_ft(
    const chart::TraconSector& sector,
    double lat_deg,
    double lon_deg,
    const chart::Airport* dest_ap) const noexcept {
    const chart::LatLon pos{lat_deg, lon_deg};
    if (dest_ap && sector.is_mountainous &&
        chart::distance_m(pos, chart::LatLon{dest_ap->ref_lat_deg, dest_ap->ref_lon_deg}) <=
            12.0 * chart::M_PER_NM) {
        double max_terr = world->terrain_elevation_ft(pos);
        for (int az_deg = 0; az_deg < 360; az_deg += 60) {
            const double rad = az_deg * chart::DEG_TO_RAD;
            const auto s_ll = chart::enu_to_latlon(
                chart::EnuCoord{2.0 * chart::M_PER_NM * std::sin(rad),
                                2.0 * chart::M_PER_NM * std::cos(rad)},
                chart::LatLonRef{pos});
            max_terr = std::max(max_terr, world->terrain_elevation_ft(s_ll));
        }
        return std::ceil(std::max(dest_ap->elevation_ft + 1800.0, max_terr + 1400.0) / 100.0) * 100.0;
    }
    return world->tracon().minimum_vectoring_altitude_ft(
        sector, pos, world->terrain_ptr());
}

void AtcEngine::credit_sector_charlie_comms(const chart::TraconSector& sector) {
    const auto& aps = world->airports();
    for (const auto& icao : sector.airports) {
        auto it = aps.find(to_upper(icao));
        if (it != aps.end() && it->second.frequencies.airspace_class == chart::AirspaceClass::C) {
            charlie_comms_icaos.insert(to_upper(icao));
        }
    }
}

std::pair<chart::RadioFacility, std::string> AtcEngine::sector_facility_enum(
    const chart::TraconSector& sector, double freq_mhz) const {
    if (sector.id == "ZOA_SIERRA_RENO" && std::abs(freq_mhz - 119.20) <= 0.025) {
        return {chart::RadioFacility::APPROACH, "RENO APPROACH"};
    }
    if (sector.facility_type == chart::RadioFacility::CENTER) {
        return {chart::RadioFacility::CENTER, sector.facility_callsign};
    }
    return {chart::RadioFacility::APPROACH, sector.facility_callsign};
}

chart::RadioMessage AtcEngine::issue_custom_vector(
    double sim_time_s,
    const SimTruthState& truth,
    double heading_delta_deg,
    double duration_s,
    std::optional<double> freq_mhz,
    std::optional<double> altitude_msl_ft) {
    const auto& sec = world->tracon().sector_at(truth.latlon());
    const double tx_freq =
        freq_mhz.value_or(active_sector_freq_mhz > 0.0 ? active_sector_freq_mhz : sec.freq_mhz);
    const auto [fac_enum, sender] = sector_facility_enum(sec, tx_freq);
    const double mag_hdg = chart::wrap_360(truth.heading_true_deg - truth.env.mag_variation_deg);
    const double vec_hdg =
        chart::wrap_360(std::round(chart::wrap_360(mag_hdg + heading_delta_deg) / 5.0) * 5.0);
    const double mva_ft = compute_terminal_mva_ft(sec, truth.lat_deg, truth.lon_deg);
    const double vec_alt =
        altitude_msl_ft.value_or(std::max(mva_ft, std::round(truth.alt_msl_ft / 100.0) * 100.0));

    flight_following_active = true;
    active_sector_id = sec.id;
    active_sector_freq_mhz = tx_freq;
    if (assigned_squawk == 1200) {
        assigned_squawk = 4215;
    }
    radar_vector_stage = RadarVectorStage::CUSTOM;
    radar_vector_heading_mag_deg = vec_hdg;
    radar_vector_alt_msl_ft = vec_alt;
    custom_vector_release_t = sim_time_s + std::max(10.0, duration_s);
    last_vector_issue_t_ = sim_time_s;

    chart::RadioMessage msg;
    msg.sim_time_s = sim_time_s;
    msg.freq_mhz = tx_freq;
    msg.sender = sender;
    msg.recipient = player_callsign;
    msg.facility = fac_enum;
    msg.intent = chart::RadioIntent::RADAR_VECTOR;
    msg.sector_id = sec.id;
    msg.heading_deg = vec_hdg;
    msg.altitude_ft = vec_alt;
    msg.phraseology = player_callsign + ", " + to_title(sender) + ", fly heading " +
                      fmt_hdg3(vec_hdg) + ", maintain " + fmt_f0(vec_alt) + ", vectors for traffic.";
    msg.msg_id = next_id();
    transcript.push_back(msg);
    pending_direct_rx_.push_back(msg);
    return msg;
}

bool AtcEngine::has_bravo_clearance(const std::string& icao) const {
    return bravo_cleared_icaos.find(to_upper(icao)) != bravo_cleared_icaos.end();
}

bool AtcEngine::has_charlie_comms(const std::string& icao) const {
    return charlie_comms_icaos.find(to_upper(icao)) != charlie_comms_icaos.end();
}

std::optional<std::pair<const chart::Airport*, chart::RadioFacility>>
AtcEngine::match_airport_facility(double freq_mhz, double lat_deg, double lon_deg) const {
    double best_d = 1e30;
    const chart::Airport* best_ap = nullptr;
    chart::RadioFacility best_fac = chart::RadioFacility::CTAF;
    for (const auto& kv : world->airports()) {
        const auto& ap = kv.second;
        const double d = chart::distance_m(
            chart::LatLon{lat_deg, lon_deg}, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
        if (d > 85000.0) {
            continue;
        }
        const auto& f = ap.frequencies;
        auto consider = [&](const std::optional<double>& f_opt, chart::RadioFacility fac) {
            if (f_opt.has_value() && std::abs(freq_mhz - *f_opt) <= 0.025 && d < best_d) {
                best_d = d;
                best_ap = &ap;
                best_fac = fac;
            }
        };
        if (f.towered) {
            consider(f.ground_mhz, chart::RadioFacility::GROUND);
            consider(f.tower_mhz, chart::RadioFacility::TOWER);
            consider(f.approach_mhz, chart::RadioFacility::APPROACH);
        } else {
            consider(f.ctaf_mhz, chart::RadioFacility::CTAF);
            consider(f.approach_mhz, chart::RadioFacility::APPROACH);
        }
    }
    if (!best_ap) {
        return std::nullopt;
    }
    return std::make_pair(best_ap, best_fac);
}

std::string AtcEngine::choose_active_runway(
    const chart::Airport& airport, const std::string& requested_rwy) const {
    if (!requested_rwy.empty()) {
        try {
            (void)airport.get_runway_by_end(requested_rwy);
            return requested_rwy;
        } catch (const std::exception& exc) {
            (void)exc;
        }
    }
    const auto m = world->metar(MetarQuery{.icao = airport.icao});
    std::string best_id =
        airport.runways.empty() ? std::string("31") : airport.runways.begin()->second.end_a.id;
    double best_hw = -1e9;
    for (const auto& [rid, rwy] : airport.runways) {
        for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
            const double hw =
                std::cos(chart::heading_diff_deg(m.wind_dir_deg, thr->heading_true_deg) * chart::DEG_TO_RAD);
            if (hw > best_hw) {
                best_hw = hw;
                best_id = thr->id;
            }
        }
    }
    return best_id;
}

void AtcEngine::emit(std::vector<chart::RadioMessage>& out, const chart::RadioMessage& msg) {
    transcript.push_back(msg);
    out.push_back(msg);
}

std::pair<std::vector<LsfbAdsbEntry_t>, std::vector<chart::RadioMessage>> AtcEngine::step(
    double dt,
    double sim_time_s,
    const SimTruthState& truth,
    double com_freq_mhz,
    bool avionics_powered,
    const std::optional<chart::RadioMessage>& player_tx) {
    const PlayerTrafficPos player_pos{
        truth.geo_pos(),
        truth.heading_true_deg,
        truth.weight_on_wheels,
    };
    auto [adsb_targets, traffic_msgs] = traffic.step(dt, sim_time_s, player_pos);

    std::vector<chart::RadioMessage> emitted;
    if (!pending_direct_rx_.empty()) {
        emitted.insert(emitted.end(), pending_direct_rx_.begin(), pending_direct_rx_.end());
        pending_direct_rx_.clear();
    }
    for (const auto& tmsg : traffic_msgs) {
        transcript.push_back(tmsg);
        emitted.push_back(tmsg);
    }

    // 1. Process incoming pilot transmission
    if (avionics_powered && player_tx.has_value() &&
        static_cast<std::int64_t>(player_tx->msg_id) != last_tx_msg_id_) {
        last_tx_msg_id_ = static_cast<std::int64_t>(player_tx->msg_id);
        transcript.push_back(*player_tx);
        handle_player_tx(*player_tx, sim_time_s, truth, emitted);
    }

    // 1b. Proactive Ground CONTINUE_TAXI release
    if (!active_ground_hold_short_node.empty() && avionics_powered &&
        std::abs(com_freq_mhz - active_ground_hold_freq_) <= 0.025) {
        const auto* ap = world->chart_world().get_airport(active_ground_hold_airport);
        if (ap) {
            auto nit = ap->nodes.find(active_ground_hold_short_node);
            if (nit != ap->nodes.end()) {
                const auto& h_node = nit->second;
                const double d_player = chart::distance_m(
                    truth.latlon(), chart::LatLon{h_node.lat_deg, h_node.lon_deg});
                if (d_player <= 32.0 && truth.groundspeed_kt <= 1.2) {
                    bool traffic_near_hold = false;
                    for (const auto& tgt : adsb_targets) {
                        if (tgt.on_ground != 0u &&
                            chart::distance_m(
                                chart::LatLon{tgt.lat_deg, tgt.lon_deg},
                                chart::LatLon{h_node.lat_deg, h_node.lon_deg}) <= 35.0) {
                            traffic_near_hold = true;
                            break;
                        }
                    }
                    if (!traffic_near_hold) {
                        if (!ground_hold_clear_since_.has_value()) {
                            ground_hold_clear_since_ = sim_time_s;
                        } else if ((sim_time_s - *ground_hold_clear_since_) >= 2.0) {
                            const std::string node_id = active_ground_hold_short_node;
                            const double freq = active_ground_hold_freq_;
                            active_ground_hold_short_node.clear();
                            ground_hold_clear_since_.reset();
                            chart::RadioMessage msg;
                            msg.sim_time_s = sim_time_s;
                            msg.freq_mhz = freq;
                            msg.sender = ap->icao + " GROUND";
                            msg.recipient = player_callsign;
                            msg.facility = chart::RadioFacility::GROUND;
                            msg.intent = chart::RadioIntent::CONTINUE_TAXI;
                            msg.airport_icao = ap->icao;
                            msg.phraseology = player_callsign + ", traffic clear of " + node_id +
                                              ", continue taxi.";
                            msg.msg_id = next_id();
                            emit(emitted, msg);
                        }
                    } else {
                        ground_hold_clear_since_.reset();
                    }
                }
            }
        }
    }

    // 2. Proactive Tower clearance when holding short & traffic clears
    if (holding_short_airport.has_value() && avionics_powered &&
        std::abs(com_freq_mhz - holding_short_freq_) <= 0.025) {
        const auto* ap = world->chart_world().get_airport(*holding_short_airport);
        if (ap) {
            const auto occ = traffic.runway_occupancy(*ap, holding_short_rwy);
            if (occ.on_runway.empty() && occ.short_final.empty()) {
                const std::string rwy_id = holding_short_rwy;
                const double freq = holding_short_freq_;
                holding_short_airport.reset();
                takeoff_cleared_keys_.insert({ap->icao, rwy_id});
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = freq;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = player_callsign;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::CLEARED_FOR_TAKEOFF;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology = player_callsign + ", traffic clear, Runway " + rwy_id +
                                  ", cleared for takeoff.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        }
    }

    // 3. Proactive Tower base/landing clearance when extending downwind
    if (extending_downwind_airport_.has_value() && avionics_powered &&
        std::abs(com_freq_mhz - extending_downwind_freq_) <= 0.025) {
        const auto* ap = world->chart_world().get_airport(*extending_downwind_airport_);
        if (ap) {
            const auto occ = traffic.runway_occupancy(*ap, extending_downwind_rwy_);
            if (occ.on_runway.empty() && occ.base_or_final.empty()) {
                const std::string rwy_id = extending_downwind_rwy_;
                const double freq = extending_downwind_freq_;
                extending_downwind_airport_.reset();
                landing_cleared_keys_.insert({ap->icao, rwy_id});
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = freq;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = player_callsign;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::CLEARED_TO_LAND;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology =
                    player_callsign + ", turn base, Runway " + rwy_id + ", cleared to land.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        }
    }

    // 4. Proactive Tower runway-incursion GO-AROUND
    if (!truth.weight_on_wheels && truth.alt_agl_ft <= 700.0 && !traffic.aircraft.empty() &&
        (sim_time_s - last_go_around_t_) > 15.0) {
        const auto& nearest = world->nearest_airport(truth.latlon());
        if (nearest.frequencies.towered) {
            const double twr_freq = nearest.frequencies.primary_tower_freq();
            if (std::abs(com_freq_mhz - twr_freq) <= 0.025) {
                bool issued = false;
                for (const auto& [rid, rwy] : nearest.runways) {
                    for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
                        const double agl = truth.alt_msl_ft - thr->elevation_ft;
                        if (agl < 15.0 || agl > 550.0) {
                            continue;
                        }
                        if (std::abs(chart::heading_diff_deg(truth.heading_true_deg, thr->heading_true_deg)) >=
                            35.0) {
                            continue;
                        }
                        const auto [along_m, cross_m] = rwy.local_frame(chart::LocalFrameQuery{
                            thr->id,
                            truth.latlon(),
                            chart::LatLonRef{chart::LatLon{nearest.ref_lat_deg, nearest.ref_lon_deg}}});
                        if (-2200.0 <= along_m && along_m <= -60.0 && std::abs(cross_m) <= 120.0) {
                            const auto occ = traffic.runway_occupancy(nearest, thr->id);
                            if (!occ.on_runway.empty()) {
                                last_go_around_t_ = sim_time_s;
                                landing_cleared_keys_.erase({nearest.icao, thr->id});
                                chart::RadioMessage msg;
                                msg.sim_time_s = sim_time_s;
                                msg.freq_mhz = twr_freq;
                                msg.sender = nearest.icao + " TOWER";
                                msg.recipient = player_callsign;
                                msg.facility = chart::RadioFacility::TOWER;
                                msg.intent = chart::RadioIntent::GO_AROUND;
                                msg.airport_icao = nearest.icao;
                                msg.runway_id = thr->id;
                                msg.phraseology = player_callsign +
                                                  ", go around! Traffic on Runway " + thr->id + ".";
                                msg.msg_id = next_id();
                                emit(emitted, msg);
                                issued = true;
                                break;
                            }
                        }
                    }
                    if (issued) break;
                }
            }
        }
    }

    if (!truth.weight_on_wheels && !active_taxi_clearances.empty()) {
        active_taxi_clearances.clear();
    }

    // 5. Multi-Sector TRACON / Center Supervision (decimated to 4 Hz)
    if (flight_following_active && !truth.weight_on_wheels && avionics_powered &&
        (sim_time_s - last_tracon_step_t_) >= 0.25) {
        last_tracon_step_t_ = sim_time_s;
        step_tracon_supervision(sim_time_s, truth, com_freq_mhz, adsb_targets, emitted);
    }

    if (!avionics_powered) {
        return {std::move(adsb_targets), {}};
    }
    std::vector<chart::RadioMessage> rx_for_player;
    for (const auto& m : emitted) {
        if (std::abs(m.freq_mhz - com_freq_mhz) <= 0.025) {
            rx_for_player.push_back(m);
        }
    }
    return {std::move(adsb_targets), std::move(rx_for_player)};
}

void AtcEngine::step_tracon_supervision(
    double sim_time_s,
    const SimTruthState& truth,
    double com_freq_mhz,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets,
    std::vector<chart::RadioMessage>& emitted) {
    const chart::TraconSector* sec_ptr =
        active_sector_id.empty() ? nullptr : world->tracon().get(active_sector_id);
    const chart::TraconSector& cur_sec =
        sec_ptr ? *sec_ptr : world->tracon().sector_at(truth.latlon());

    const bool on_active_freq =
        (std::abs(com_freq_mhz - active_sector_freq_mhz) <= 0.025) ||
        cur_sec.matches_frequency(com_freq_mhz);
    const double active_tx_freq =
        on_active_freq ? com_freq_mhz
                       : (active_sector_freq_mhz > 0.0 ? active_sector_freq_mhz : cur_sec.freq_mhz);
    const auto [fac_enum, sender] = sector_facility_enum(cur_sec, active_tx_freq);

    // 5a. Release custom Chaos traffic vector once timer expires
    if (radar_vector_stage == RadarVectorStage::CUSTOM && custom_vector_release_t.has_value() &&
        sim_time_s >= *custom_vector_release_t && on_active_freq) {
        radar_vector_stage = RadarVectorStage::NONE;
        radar_vector_heading_mag_deg.reset();
        radar_vector_alt_msl_ft.reset();
        custom_vector_release_t.reset();
        chart::RadioMessage msg;
        msg.sim_time_s = sim_time_s;
        msg.freq_mhz = active_tx_freq;
        msg.sender = sender;
        msg.recipient = player_callsign;
        msg.facility = fac_enum;
        msg.intent = chart::RadioIntent::RESUME_OWN_NAVIGATION;
        msg.sector_id = cur_sec.id;
        msg.phraseology = player_callsign + ", " + to_title(sender) +
                          ", clear of traffic, resume own navigation.";
        msg.msg_id = next_id();
        emit(emitted, msg);
        return;
    }

    // 5b. Converging airborne traffic advisories
    if (on_active_freq && !adsb_targets.empty()) {
        const auto [p_ue, p_un] = chart::heading_to_unit_en(truth.heading_true_deg);
        const double p_ve = truth.groundspeed_kt * chart::KT_TO_MPS * p_ue;
        const double p_vn = truth.groundspeed_kt * chart::KT_TO_MPS * p_un;
        for (const auto& tgt : adsb_targets) {
            if (tgt.on_ground != 0u) continue;
            if (std::abs(static_cast<double>(tgt.alt_msl_ft) - truth.alt_msl_ft) > 1000.0) continue;
            const std::string hex_key(tgt.icao_hex, strnlen(tgt.icao_hex, sizeof(tgt.icao_hex)));
            auto it = last_traffic_advisory_t_.find(hex_key);
            const double last_t = (it != last_traffic_advisory_t_.end()) ? it->second : -100.0;
            if ((sim_time_s - last_t) < 18.0) continue;
            const auto [de, dn] = chart::latlon_to_enu_m(
                chart::LatLon{tgt.lat_deg, tgt.lon_deg}, chart::LatLonRef{truth.latlon()});
            const double dist_m = std::hypot(de, dn);
            const double dist_nm = dist_m / chart::M_PER_NM;
            if (dist_nm < 0.2 || dist_nm > 4.5) continue;
            const auto [t_ue, t_un] = chart::heading_to_unit_en(static_cast<double>(tgt.track_deg));
            const double rel_ve = static_cast<double>(tgt.groundspeed_kt) * chart::KT_TO_MPS * t_ue - p_ve;
            const double rel_vn = static_cast<double>(tgt.groundspeed_kt) * chart::KT_TO_MPS * t_un - p_vn;
            const double range_rate = (de * rel_ve + dn * rel_vn) / std::max(dist_m, 1.0);
            if (range_rate < -6.0) {
                last_traffic_advisory_t_[hex_key] = sim_time_s;
                const double brg = chart::wrap_360(std::atan2(de, dn) * chart::RAD_TO_DEG);
                const double rel_brg = chart::wrap_360(brg - truth.heading_true_deg);
                int clock = static_cast<int>(std::floor((rel_brg + 15.0) / 30.0)) % 12;
                if (clock == 0) clock = 12;
                const double alt_hundreds = std::round(static_cast<double>(tgt.alt_msl_ft) / 100.0) * 100.0;
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = active_tx_freq;
                msg.sender = sender;
                msg.recipient = player_callsign;
                msg.facility = fac_enum;
                msg.intent = chart::RadioIntent::TRAFFIC_ADVISORY;
                msg.sector_id = cur_sec.id;
                msg.altitude_ft = static_cast<double>(tgt.alt_msl_ft);
                msg.phraseology = player_callsign + ", traffic " + std::to_string(clock) +
                                  " o'clock, " + fmt_f1(dist_nm) + " miles, altitude indicates " +
                                  fmt_f0(alt_hundreds) + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        }
    }

    if (pending_handoff_freq_mhz.has_value() || !on_active_freq) {
        return;
    }

    // 5c. Sector boundary crossing handoff (1.5 nm hysteresis)
    if (radar_vector_stage == RadarVectorStage::NONE ||
        radar_vector_stage == RadarVectorStage::CLEARED) {
        const auto& next_sec = world->tracon().sector_at_with_hysteresis(
            truth.latlon(), active_sector_id, 1.5);
        if (next_sec.id != active_sector_id) {
            const double next_freq = next_sec.freq_mhz;
            const std::string& next_fac = next_sec.facility_callsign;
            pending_handoff_freq_mhz = next_freq;
            pending_handoff_issued_t = sim_time_s;
            pending_handoff_sector_id = next_sec.id;
            pending_handoff_facility = next_fac;
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = active_tx_freq;
            msg.sender = sender;
            msg.recipient = player_callsign;
            msg.facility = fac_enum;
            msg.intent = chart::RadioIntent::CONTACT_FREQUENCY;
            msg.sector_id = next_sec.id;
            msg.handoff_freq_mhz = next_freq;
            msg.handoff_facility = next_fac;
            msg.phraseology =
                player_callsign + ", contact " + to_title(next_fac) + " on " + fmt_f2(next_freq) + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
            return;
        }
    }

    const chart::Airport* dest_ap =
        destination_icao.empty() ? nullptr : world->chart_world().get_airport(destination_icao);
    if (!dest_ap) {
        return;
    }
    const double dist_dest_nm =
        chart::distance_m(truth.latlon(), chart::LatLon{dest_ap->ref_lat_deg, dest_ap->ref_lon_deg}) /
        chart::M_PER_NM;

    const bool dest_in_sector =
        std::find(cur_sec.airports.begin(), cur_sec.airports.end(), dest_ap->icao) !=
        cur_sec.airports.end();

    // 5d. Sub-sector approach handoff
    const auto dest_app_freq = dest_ap->frequencies.approach_mhz;
    if (dest_app_freq.has_value() && dest_in_sector &&
        std::abs(*dest_app_freq - active_sector_freq_mhz) > 0.05 &&
        subsector_handoff_issued_icaos_.find(dest_ap->icao) == subsector_handoff_issued_icaos_.end() &&
        9.5 <= dist_dest_nm && dist_dest_nm <= 24.0 &&
        radar_vector_stage == RadarVectorStage::NONE) {
        subsector_handoff_issued_icaos_.insert(dest_ap->icao);
        const std::string app_name =
            (dest_ap->icao == "KRNO") ? std::string("RENO APPROACH") : (dest_ap->icao + " APPROACH");
        pending_handoff_freq_mhz = dest_app_freq;
        pending_handoff_issued_t = sim_time_s;
        pending_handoff_sector_id = cur_sec.id;
        pending_handoff_facility = app_name;
        chart::RadioMessage msg;
        msg.sim_time_s = sim_time_s;
        msg.freq_mhz = active_tx_freq;
        msg.sender = sender;
        msg.recipient = player_callsign;
        msg.facility = fac_enum;
        msg.intent = chart::RadioIntent::CONTACT_FREQUENCY;
        msg.airport_icao = dest_ap->icao;
        msg.sector_id = cur_sec.id;
        msg.handoff_freq_mhz = dest_app_freq;
        msg.handoff_facility = app_name;
        msg.phraseology = player_callsign + ", contact " + to_title(app_name) + " on " +
                          fmt_f2(*dest_app_freq) + ".";
        msg.msg_id = next_id();
        emit(emitted, msg);
        return;
    }

    // 5e. MVA-safe terminal radar vectoring onto final approach course
    const double max_vec_dist_nm =
        (radar_vector_stage == RadarVectorStage::DOWNWIND ||
         radar_vector_stage == RadarVectorStage::BASE)
            ? 26.0
            : 18.0;
    if (radar_vectors_arrival && dest_in_sector &&
        radar_vector_stage != RadarVectorStage::CLEARED &&
        4.5 <= dist_dest_nm && dist_dest_nm <= max_vec_dist_nm &&
        (sim_time_s - last_vector_issue_t_) >= 4.0) {
        const std::string rwy_id = choose_active_runway(*dest_ap, destination_runway_id);
        const auto ref = dest_ap->get_runway_by_end(rwy_id);
        const auto [along_m, cross_m] = ref.runway.local_frame(chart::LocalFrameQuery{
            rwy_id,
            truth.latlon(),
            chart::LatLonRef{chart::LatLon{dest_ap->ref_lat_deg, dest_ap->ref_lon_deg}}});
        const double side = (cross_m >= 0.0) ? 1.0 : -1.0;
        const double mva_ft = compute_terminal_mva_ft(cur_sec, truth.lat_deg, truth.lon_deg, dest_ap);
        const double intercept_alt =
            std::max(mva_ft, std::round((ref.thr.elevation_ft + 2000.0) / 100.0) * 100.0);
        const double gs_dist_m =
            std::max(0.0, (intercept_alt - ref.thr.elevation_ft) * 0.3048) /
            std::tan(3.0 * chart::DEG_TO_RAD);
        const double max_base_m = cur_sec.is_mountainous ? 14500.0 : 16200.0;
        const double base_along_m = -std::clamp(gs_dist_m + 1800.0, 12000.0, max_base_m);

        std::optional<RadarVectorStage> desired_stage;
        std::optional<double> desired_hdg;
        if (along_m > base_along_m && std::abs(cross_m) > 2200.0) {
            desired_stage = RadarVectorStage::DOWNWIND;
            const double dogleg = (std::abs(cross_m) > 11000.0) ? 35.0 : 0.0;
            desired_hdg = chart::wrap_360(ref.thr.heading_mag_deg + 180.0 + side * dogleg);
        } else if (along_m <= base_along_m && std::abs(cross_m) > 2800.0) {
            desired_stage = RadarVectorStage::BASE;
            desired_hdg = chart::wrap_360(ref.thr.heading_mag_deg - side * 90.0);
        } else if (along_m <= -6500.0 && std::abs(cross_m) <= 2800.0) {
            desired_stage = RadarVectorStage::FINAL_INTERCEPT;
            const double intercept_angle = (std::abs(cross_m) > 550.0) ? 30.0 : 0.0;
            desired_hdg = chart::wrap_360(ref.thr.heading_mag_deg - side * intercept_angle);
        }

        if (desired_stage.has_value() && desired_hdg.has_value()) {
            const double rounded_hdg = chart::wrap_360(std::round(*desired_hdg / 5.0) * 5.0);
            const bool mva_step_down =
                (*desired_stage == radar_vector_stage) &&
                (*desired_stage == RadarVectorStage::DOWNWIND ||
                 *desired_stage == RadarVectorStage::BASE) &&
                radar_vector_alt_msl_ft.has_value() &&
                (intercept_alt <= *radar_vector_alt_msl_ft - 500.0) &&
                (sim_time_s - last_vector_issue_t_) >= 12.0;

            if (*desired_stage != radar_vector_stage || mva_step_down) {
                radar_vector_stage = *desired_stage;
                radar_vector_heading_mag_deg = rounded_hdg;
                radar_vector_alt_msl_ft = intercept_alt;
                last_vector_issue_t_ = sim_time_s;
                if (*desired_stage == RadarVectorStage::FINAL_INTERCEPT) {
                    const bool has_ils = ref.thr.ils.has_value();
                    const std::string proc_id = dest_ap->icao + "_RNAV_" + rwy_id;
                    radar_vector_stage = RadarVectorStage::CLEARED;
                    if (dest_ap->frequencies.airspace_class == chart::AirspaceClass::C) {
                        charlie_comms_icaos.insert(to_upper(dest_ap->icao));
                    }
                    if (dest_ap->frequencies.airspace_class == chart::AirspaceClass::B &&
                        !deny_bravo_transition) {
                        bravo_cleared_icaos.insert(to_upper(dest_ap->icao));
                    }
                    const auto metar = world->metar(MetarQuery{.icao = dest_ap->icao, .sim_time_s = sim_time_s});
                    const auto clr_intent =
                        has_ils ? chart::RadioIntent::CLEARED_ILS : chart::RadioIntent::CLEARED_APPROACH;
                    const std::string clr_desc =
                        has_ils ? ("ILS Runway " + rwy_id) : ("RNAV Runway " + rwy_id);
                    chart::RadioMessage msg;
                    msg.sim_time_s = sim_time_s;
                    msg.freq_mhz = active_tx_freq;
                    msg.sender = sender;
                    msg.recipient = player_callsign;
                    msg.facility = fac_enum;
                    msg.intent = clr_intent;
                    msg.airport_icao = dest_ap->icao;
                    msg.runway_id = rwy_id;
                    msg.procedure_id = has_ils ? std::string("") : proc_id;
                    msg.heading_deg = rounded_hdg;
                    msg.altitude_ft = intercept_alt;
                    msg.altimeter_inhg = metar.altimeter_inhg;
                    msg.sector_id = cur_sec.id;
                    msg.phraseology = player_callsign + ", turn heading " + fmt_hdg3(rounded_hdg) +
                                      ", maintain " + fmt_f0(intercept_alt) +
                                      " until established, cleared " + clr_desc +
                                      " approach, altimeter " + fmt_f2(metar.altimeter_inhg) + ".";
                    msg.msg_id = next_id();
                    emit(emitted, msg);
                    return;
                }
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = active_tx_freq;
                msg.sender = sender;
                msg.recipient = player_callsign;
                msg.facility = fac_enum;
                msg.intent = chart::RadioIntent::RADAR_VECTOR;
                msg.airport_icao = dest_ap->icao;
                msg.runway_id = rwy_id;
                msg.heading_deg = rounded_hdg;
                msg.altitude_ft = intercept_alt;
                msg.sector_id = cur_sec.id;
                msg.phraseology = player_callsign + ", " + to_title(sender) + ", fly heading " +
                                  fmt_hdg3(rounded_hdg) + ", descend and maintain " +
                                  fmt_f0(intercept_alt) + ", vectors " + dest_ap->icao +
                                  " Runway " + rwy_id + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
                return;
            }
        }
    }

    // 5f. Final handoff to Destination Tower or untowered CTAF
    const double handoff_dist_nm = radar_vectors_arrival ? 10.5 : 9.5;
    const bool ready_for_tower =
        (!radar_vectors_arrival) || (radar_vector_stage == RadarVectorStage::CLEARED);
    if (ready_for_tower && dist_dest_nm <= handoff_dist_nm &&
        tower_handoff_issued_icaos_.find(dest_ap->icao) == tower_handoff_issued_icaos_.end()) {
        tower_handoff_issued_icaos_.insert(dest_ap->icao);
        if (dest_ap->frequencies.towered && dest_ap->frequencies.tower_mhz.has_value()) {
            const double twr_freq = *dest_ap->frequencies.tower_mhz;
            const std::string twr_fac = dest_ap->icao + " TOWER";
            pending_handoff_freq_mhz = twr_freq;
            pending_handoff_issued_t = sim_time_s;
            pending_handoff_sector_id.clear();
            pending_handoff_facility = twr_fac;
            flight_following_active = false;
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = active_tx_freq;
            msg.sender = sender;
            msg.recipient = player_callsign;
            msg.facility = fac_enum;
            msg.intent = chart::RadioIntent::CONTACT_FREQUENCY;
            msg.airport_icao = dest_ap->icao;
            msg.handoff_freq_mhz = twr_freq;
            msg.handoff_facility = twr_fac;
            msg.sector_id = cur_sec.id;
            msg.phraseology = player_callsign + ", contact " + dest_ap->icao + " Tower on " +
                              fmt_f2(twr_freq) + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
        } else {
            const double ctaf_freq = dest_ap->frequencies.primary_tower_freq();
            flight_following_active = false;
            assigned_squawk = 1200;
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = active_tx_freq;
            msg.sender = sender;
            msg.recipient = player_callsign;
            msg.facility = fac_enum;
            msg.intent = chart::RadioIntent::FREQ_CHANGE_APPROVED;
            msg.airport_icao = dest_ap->icao;
            msg.handoff_freq_mhz = ctaf_freq;
            msg.handoff_facility = dest_ap->icao + " CTAF";
            msg.squawk_code = 1200;
            msg.sector_id = cur_sec.id;
            msg.phraseology = player_callsign + ", radar services terminated, squawk VFR, "
                              "frequency change to " + dest_ap->icao + " CTAF " +
                              fmt_f2(ctaf_freq) + " approved.";
            msg.msg_id = next_id();
            emit(emitted, msg);
        }
    }
}

void AtcEngine::handle_player_tx(
    const chart::RadioMessage& tx,
    double sim_time_s,
    const SimTruthState& truth,
    std::vector<chart::RadioMessage>& emitted) {
    if (pending_handoff_freq_mhz.has_value() &&
        std::abs(tx.freq_mhz - *pending_handoff_freq_mhz) <= 0.025 &&
        tx.intent != chart::RadioIntent::READBACK) {
        ++atc_handoffs_completed;
        pending_handoff_freq_mhz.reset();
        pending_handoff_issued_t.reset();
        pending_handoff_sector_id.clear();
        pending_handoff_facility.clear();
    }

    if (tx.intent == chart::RadioIntent::REQ_FLIGHT_FOLLOWING ||
        tx.intent == chart::RadioIntent::SECTOR_CHECK_IN ||
        tx.intent == chart::RadioIntent::UNABLE_VECTOR) {
        const chart::TraconSector* f_sec =
            world->tracon().sector_for_frequency(tx.freq_mhz, truth.latlon());
        const chart::TraconSector& sec =
            f_sec ? *f_sec : world->tracon().sector_at(truth.latlon());
        const auto [fac_enum, sender] = sector_facility_enum(sec, tx.freq_mhz);
        flight_following_active = true;
        active_sector_id = sec.id;
        active_sector_freq_mhz = tx.freq_mhz;
        credit_sector_charlie_comms(sec);
        if (!tx.airport_icao.empty() && world->chart_world().get_airport(tx.airport_icao)) {
            destination_icao = to_upper(tx.airport_icao);
            if (!tx.runway_id.empty()) {
                destination_runway_id = to_upper(tx.runway_id);
            }
        }
        const auto metar = world->metar(MetarQuery{.pos = truth.latlon(), .sim_time_s = sim_time_s});

        if (tx.intent == chart::RadioIntent::UNABLE_VECTOR) {
            const double mva_ft = compute_terminal_mva_ft(sec, truth.lat_deg, truth.lon_deg);
            const double safe_alt =
                std::max(mva_ft, std::round(truth.alt_msl_ft / 100.0) * 100.0);
            const double hdg = radar_vector_heading_mag_deg.value_or(
                chart::wrap_360(truth.heading_true_deg - truth.env.mag_variation_deg));
            radar_vector_alt_msl_ft = safe_alt;
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = sender;
            msg.recipient = tx.sender;
            msg.facility = fac_enum;
            msg.intent = chart::RadioIntent::RADAR_VECTOR;
            msg.sector_id = sec.id;
            msg.heading_deg = hdg;
            msg.altitude_ft = safe_alt;
            msg.phraseology = tx.sender + ", roger unable, climb and maintain " +
                              fmt_f0(safe_alt) + ", fly heading " + fmt_hdg3(hdg) + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
            return;
        }

        if (assigned_squawk == 1200) {
            assigned_squawk = (sec.facility_type == chart::RadioFacility::CENTER) ? 4521 : 4215;
        }
        const std::string phrase =
            (tx.intent == chart::RadioIntent::REQ_FLIGHT_FOLLOWING)
                ? (tx.sender + ", " + to_title(sender) + ", squawk " +
                   fmt_squawk(assigned_squawk) + ", radar contact, altimeter " +
                   fmt_f2(metar.altimeter_inhg) + ".")
                : (tx.sender + ", " + to_title(sender) + ", radar contact, altimeter " +
                   fmt_f2(metar.altimeter_inhg) + ".");
        chart::RadioMessage msg;
        msg.sim_time_s = sim_time_s;
        msg.freq_mhz = tx.freq_mhz;
        msg.sender = sender;
        msg.recipient = tx.sender;
        msg.facility = fac_enum;
        msg.intent = chart::RadioIntent::RADAR_CONTACT;
        msg.airport_icao = destination_icao;
        msg.sector_id = sec.id;
        msg.squawk_code = assigned_squawk;
        msg.altimeter_inhg = metar.altimeter_inhg;
        msg.phraseology = phrase;
        msg.msg_id = next_id();
        emit(emitted, msg);
        return;
    }

    if (tx.intent == chart::RadioIntent::READBACK) {
        return;
    }

    const chart::Airport* ap = nullptr;
    chart::RadioFacility fac = chart::RadioFacility::CTAF;
    bool resolved = false;
    if (!tx.airport_icao.empty()) {
        if (const auto* cand = world->chart_world().get_airport(tx.airport_icao)) {
            const auto& f = cand->frequencies;
            if (f.towered) {
                if (f.ground_mhz.has_value() && std::abs(tx.freq_mhz - *f.ground_mhz) <= 0.025) {
                    ap = cand; fac = chart::RadioFacility::GROUND; resolved = true;
                } else if (f.tower_mhz.has_value() && std::abs(tx.freq_mhz - *f.tower_mhz) <= 0.025) {
                    ap = cand; fac = chart::RadioFacility::TOWER; resolved = true;
                } else if (f.approach_mhz.has_value() && std::abs(tx.freq_mhz - *f.approach_mhz) <= 0.025) {
                    ap = cand; fac = chart::RadioFacility::APPROACH; resolved = true;
                }
            } else {
                if (f.ctaf_mhz.has_value() && std::abs(tx.freq_mhz - *f.ctaf_mhz) <= 0.025) {
                    ap = cand; fac = chart::RadioFacility::CTAF; resolved = true;
                } else if (f.approach_mhz.has_value() && std::abs(tx.freq_mhz - *f.approach_mhz) <= 0.025) {
                    ap = cand; fac = chart::RadioFacility::APPROACH; resolved = true;
                }
            }
            if (!resolved && tx.intent == chart::RadioIntent::REQ_AIRSPACE_TRANSITION &&
                world->tracon().sector_for_frequency(tx.freq_mhz, truth.latlon()) != nullptr) {
                ap = cand;
                fac = chart::RadioFacility::APPROACH;
                resolved = true;
            }
        }
    }

    if (!resolved) {
        const auto matched = match_airport_facility(tx.freq_mhz, truth.lat_deg, truth.lon_deg);
        if (!matched.has_value()) {
            return;
        }
        ap = matched->first;
        fac = matched->second;
    }

    const std::string rwy_id = choose_active_runway(*ap, tx.runway_id);
    const auto metar = world->metar(MetarQuery{.icao = ap->icao, .sim_time_s = sim_time_s});

    if (fac == chart::RadioFacility::CTAF) {
        return;
    }

    if (ap->frequencies.airspace_class == chart::AirspaceClass::C) {
        charlie_comms_icaos.insert(to_upper(ap->icao));
    }

    if (fac == chart::RadioFacility::GROUND) {
        if (tx.intent == chart::RadioIntent::REQ_TAXI) {
            const std::string start_node =
                ap->nearest_node_id(truth.latlon(), chart::RunwayAccess::INCLUDE);
            const std::string runup_id = "RUNUP_" + rwy_id;
            const std::string hold_id = "HOLD_" + rwy_id;
            std::string goal_node = start_node;
            if (ap->nodes.find(runup_id) != ap->nodes.end()) {
                goal_node = runup_id;
            } else if (ap->nodes.find(hold_id) != ap->nodes.end()) {
                goal_node = hold_id;
            }
            const auto occupied = traffic.occupied_taxiways(*ap);
            const auto& pref_twys = assigned_departure_taxiways;
            std::unordered_set<std::string> blk_twys;
            if (pref_twys.empty() && occupied.count("A") && !occupied.count("D")) {
                blk_twys.insert("A");
            }
            std::vector<std::string> taxi_seq;
            try {
                const auto route = ap->route_a_star(chart::RouteAStarOptions{
                    .start_id = start_node,
                    .goal_id = goal_node,
                    .runway_access = chart::RunwayAccess::EXCLUDE,
                    .turn_penalty_m = 12.0,
                    .preferred_taxiways = pref_twys,
                    .blocked_taxiways = blk_twys});
                taxi_seq = ap->extract_taxiway_sequence(route);
            } catch (const std::exception&) {
                taxi_seq = pref_twys.empty() ? std::vector<std::string>{"A"} : pref_twys;
            }
            active_taxi_clearances[to_upper(ap->icao)] = taxi_seq;
            const std::string route_phrase = format_taxiway_phrase(taxi_seq);
            const std::string hold_short_target =
                !ground_hold_short_node.empty() ? ground_hold_short_node : ("RWY_" + rwy_id);
            std::string hold_phrase;
            if (!ground_hold_short_node.empty()) {
                active_ground_hold_short_node = ground_hold_short_node;
                active_ground_hold_airport = ap->icao;
                active_ground_hold_freq_ = tx.freq_mhz;
                ground_hold_clear_since_.reset();
                hold_phrase = "hold short of " + ground_hold_short_node;
            } else {
                hold_phrase = "hold short Runway " + rwy_id;
            }
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = ap->icao + " GROUND";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::GROUND;
            msg.intent = chart::RadioIntent::TAXI_CLEARANCE;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.altimeter_inhg = metar.altimeter_inhg;
            msg.taxi_route = taxi_seq;
            msg.hold_short_of = hold_short_target;
            msg.phraseology = tx.sender + ", " + ap->icao + " Ground, Runway " + rwy_id +
                              ", taxi via " + route_phrase + ", " + hold_phrase +
                              ", altimeter " + fmt_f2(metar.altimeter_inhg) + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
        } else if (tx.intent == chart::RadioIntent::REPORT_CLEAR_RUNWAY) {
            const std::string start_node =
                ap->nearest_node_id(truth.latlon(), chart::RunwayAccess::INCLUDE);
            const std::string goal_node =
                (ap->nodes.find("PARK_1") != ap->nodes.end()) ? std::string("PARK_1") : start_node;
            const auto occupied = traffic.occupied_taxiways(*ap);
            const auto& pref_twys = assigned_arrival_taxiways;
            std::unordered_set<std::string> blk_twys;
            if (pref_twys.empty() && occupied.count("A") && !occupied.count("D")) {
                blk_twys.insert("A");
            }
            std::vector<std::string> taxi_seq;
            try {
                const auto route = ap->route_a_star(chart::RouteAStarOptions{
                    .start_id = start_node,
                    .goal_id = goal_node,
                    .runway_access = chart::RunwayAccess::EXCLUDE,
                    .turn_penalty_m = 12.0,
                    .preferred_taxiways = pref_twys,
                    .blocked_taxiways = blk_twys});
                taxi_seq = ap->extract_taxiway_sequence(route);
            } catch (const std::exception&) {
                taxi_seq = pref_twys.empty() ? std::vector<std::string>{"A"} : pref_twys;
            }
            active_taxi_clearances[to_upper(ap->icao)] = taxi_seq;
            const std::string route_phrase = format_taxiway_phrase(taxi_seq);
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = ap->icao + " GROUND";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::GROUND;
            msg.intent = chart::RadioIntent::TAXI_TO_PARKING;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.taxi_route = taxi_seq;
            msg.phraseology = tx.sender + ", " + ap->icao + " Ground, taxi to parking via " +
                              route_phrase + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
        }
        return;
    }

    if (fac == chart::RadioFacility::APPROACH) {
        if (tx.intent == chart::RadioIntent::REQ_AIRSPACE_TRANSITION) {
            if (ap->frequencies.airspace_class == chart::AirspaceClass::B) {
                if (deny_bravo_transition) {
                    bravo_cleared_icaos.erase(to_upper(ap->icao));
                    chart::RadioMessage msg;
                    msg.sim_time_s = sim_time_s;
                    msg.freq_mhz = tx.freq_mhz;
                    msg.sender = "NORCAL APPROACH";
                    msg.recipient = tx.sender;
                    msg.facility = chart::RadioFacility::APPROACH;
                    msg.intent = chart::RadioIntent::BRAVO_TRANSITION_DENIED;
                    msg.airport_icao = ap->icao;
                    msg.altimeter_inhg = metar.altimeter_inhg;
                    msg.phraseology = tx.sender + ", NorCal Approach, unable " + ap->icao +
                                      " Class Bravo transition, remain clear of Class Bravo airspace.";
                    msg.msg_id = next_id();
                    emit(emitted, msg);
                } else {
                    bravo_cleared_icaos.insert(to_upper(ap->icao));
                    chart::RadioMessage msg;
                    msg.sim_time_s = sim_time_s;
                    msg.freq_mhz = tx.freq_mhz;
                    msg.sender = "NORCAL APPROACH";
                    msg.recipient = tx.sender;
                    msg.facility = chart::RadioFacility::APPROACH;
                    msg.intent = chart::RadioIntent::CLEARED_BRAVO_TRANSITION;
                    msg.airport_icao = ap->icao;
                    msg.altimeter_inhg = metar.altimeter_inhg;
                    msg.phraseology = tx.sender + ", NorCal Approach, cleared through the " +
                                      ap->icao + " Class Bravo airspace, maintain VFR, altimeter " +
                                      fmt_f2(metar.altimeter_inhg) + ".";
                    msg.msg_id = next_id();
                    emit(emitted, msg);
                }
            } else {
                charlie_comms_icaos.insert(to_upper(ap->icao));
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = "NORCAL APPROACH";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::APPROACH;
                msg.intent = chart::RadioIntent::AIRSPACE_TRANSITION_ACK;
                msg.airport_icao = ap->icao;
                msg.altimeter_inhg = metar.altimeter_inhg;
                msg.phraseology = tx.sender + ", NorCal Approach, radar contact, " + ap->icao +
                                  " Class Charlie transition approved, altimeter " +
                                  fmt_f2(metar.altimeter_inhg) + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
            return;
        }

        if (tx.intent == chart::RadioIntent::REQ_APPROACH) {
            const std::string proc_id =
                !tx.procedure_id.empty() ? tx.procedure_id : (ap->icao + "_RNAV_" + rwy_id);
            const auto* proc = world->procedures().get(proc_id);
            if (hold_next_arrival_circuits > 0) {
                pending_hold_circuits_ = hold_next_arrival_circuits;
                hold_next_arrival_circuits = 0;
                pending_hold_proc_id_ = proc_id;
                pending_hold_airport_ = ap->icao;
                pending_hold_rwy_ = rwy_id;
                std::string hold_fix = tx.fix_name;
                if (hold_fix.empty()) {
                    if (proc && proc->iaf_hold.has_value()) {
                        hold_fix = proc->iaf_hold->fix_name;
                    } else if (proc && !proc->iaf_fixes.empty()) {
                        hold_fix = proc->iaf_fixes[0].name;
                    } else {
                        hold_fix = ap->icao + "IAF";
                    }
                }
                const double hold_alt =
                    (proc && proc->iaf_hold.has_value()) ? proc->iaf_hold->min_alt_msl_ft
                                                         : (ap->elevation_ft + 2500.0);
                pending_hold_fix_ = hold_fix;
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = "NORCAL APPROACH";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::APPROACH;
                msg.intent = chart::RadioIntent::HOLD_AT_FIX;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.altimeter_inhg = metar.altimeter_inhg;
                msg.altitude_ft = hold_alt;
                msg.fix_name = hold_fix;
                msg.procedure_id = proc_id;
                msg.phraseology = tx.sender + ", NorCal Approach, hold as published at " +
                                  hold_fix + ", maintain " + fmt_f0(hold_alt) +
                                  ", expect further clearance for " + proc_id + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            } else {
                if (ap->frequencies.airspace_class == chart::AirspaceClass::B &&
                    !deny_bravo_transition) {
                    bravo_cleared_icaos.insert(to_upper(ap->icao));
                }
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = "NORCAL APPROACH";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::APPROACH;
                msg.intent = chart::RadioIntent::CLEARED_APPROACH;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.altimeter_inhg = metar.altimeter_inhg;
                msg.procedure_id = proc_id;
                msg.phraseology = tx.sender + ", NorCal Approach, cleared " +
                                  (proc ? proc->title : proc_id) + " approach, altimeter " +
                                  fmt_f2(metar.altimeter_inhg) + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
            return;
        }

        if (tx.intent == chart::RadioIntent::REPORT_ESTABLISHED_HOLD) {
            if (pending_hold_circuits_ > 1) {
                --pending_hold_circuits_;
                const std::string hfix = !tx.fix_name.empty() ? tx.fix_name : pending_hold_fix_;
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = "NORCAL APPROACH";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::APPROACH;
                msg.intent = chart::RadioIntent::HOLD_AT_FIX;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.fix_name = hfix;
                msg.procedure_id =
                    !tx.procedure_id.empty() ? tx.procedure_id : pending_hold_proc_id_;
                msg.phraseology = tx.sender + ", roger, continue holding at " + hfix + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            } else {
                pending_hold_circuits_ = 0;
                const std::string proc_id =
                    !tx.procedure_id.empty()
                        ? tx.procedure_id
                        : (!pending_hold_proc_id_.empty() ? pending_hold_proc_id_
                                                          : (ap->icao + "_RNAV_" + rwy_id));
                const auto* proc = world->procedures().get(proc_id);
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = "NORCAL APPROACH";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::APPROACH;
                msg.intent = chart::RadioIntent::CLEARED_APPROACH;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.altimeter_inhg = metar.altimeter_inhg;
                msg.procedure_id = proc_id;
                msg.phraseology = tx.sender + ", NorCal Approach, cleared " +
                                  (proc ? proc->title : proc_id) + " approach, altimeter " +
                                  fmt_f2(metar.altimeter_inhg) + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
            return;
        }

        if (tx.intent == chart::RadioIntent::REPORT_MISSED_APPROACH) {
            const auto* proc =
                !tx.procedure_id.empty() ? world->procedures().get(tx.procedure_id) : nullptr;
            const std::string mahp_name =
                !tx.fix_name.empty() ? tx.fix_name
                                     : (proc ? proc->missed_hold.fix_name : std::string("MISSED HOLD"));
            const double mahp_alt =
                proc ? proc->missed_hold.min_alt_msl_ft : (ap->elevation_ft + 2500.0);
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = "NORCAL APPROACH";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::APPROACH;
            msg.intent = chart::RadioIntent::HOLD_AT_FIX;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.altitude_ft = mahp_alt;
            msg.fix_name = mahp_name;
            msg.procedure_id = tx.procedure_id;
            msg.phraseology = tx.sender + ", NorCal Approach, roger missed approach, climb and maintain " +
                              fmt_f0(mahp_alt) + ", hold as published at " + mahp_name + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
            return;
        }

        if (tx.intent == chart::RadioIntent::REPORT_INBOUND) {
            const auto ref = ap->get_runway_by_end(rwy_id);
            const bool has_ils = ref.thr.ils.has_value();
            const std::string pat_side =
                (ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? "right" : "left";
            const auto intent = (has_ils && metar.ceiling_agl_ft < 1200.0)
                                    ? chart::RadioIntent::CLEARED_ILS
                                    : chart::RadioIntent::ENTER_PATTERN;
            const std::string phrase =
                (intent == chart::RadioIntent::CLEARED_ILS)
                    ? (tx.sender + ", NorCal Approach, cleared ILS Runway " + rwy_id +
                       " approach, altimeter " + fmt_f2(metar.altimeter_inhg) + ".")
                    : (tx.sender + ", NorCal Approach, enter " + pat_side + " downwind Runway " +
                       rwy_id + ", altimeter " + fmt_f2(metar.altimeter_inhg) + ", contact " +
                       ap->icao + " Tower.");
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = "NORCAL APPROACH";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::APPROACH;
            msg.intent = intent;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.altimeter_inhg = metar.altimeter_inhg;
            msg.altitude_ft = ap->elevation_ft + ap->pattern_altitude_agl_ft;
            msg.phraseology = phrase;
            msg.msg_id = next_id();
            emit(emitted, msg);
        }
        return;
    }

    if (fac == chart::RadioFacility::TOWER) {
        const auto occ = traffic.runway_occupancy(*ap, rwy_id);
        if (tx.intent == chart::RadioIntent::REQ_TAKEOFF) {
            if (!occ.on_runway.empty() || !occ.short_final.empty()) {
                holding_short_airport = ap->icao;
                holding_short_rwy = rwy_id;
                holding_short_freq_ = tx.freq_mhz;
                const std::string reason =
                    !occ.on_runway.empty() ? "traffic on the runway" : "traffic on short final";
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::HOLD_SHORT;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology = tx.sender + ", hold short Runway " + rwy_id + ", " + reason + ".";
                msg.msg_id = next_id();
                emit(emitted, msg);
            } else {
                holding_short_airport.reset();
                takeoff_cleared_keys_.insert({ap->icao, rwy_id});
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::CLEARED_FOR_TAKEOFF;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology =
                    tx.sender + ", " + ap->icao + " Tower, Runway " + rwy_id + ", cleared for takeoff.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        } else if (tx.intent == chart::RadioIntent::REPORT_INBOUND) {
            const auto ref = ap->get_runway_by_end(rwy_id);
            const std::string pat_side =
                (ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? "right" : "left";
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = ap->icao + " TOWER";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::TOWER;
            msg.intent = chart::RadioIntent::ENTER_PATTERN;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.altimeter_inhg = metar.altimeter_inhg;
            msg.altitude_ft = ap->elevation_ft + ap->pattern_altitude_agl_ft;
            msg.phraseology = tx.sender + ", " + ap->icao + " Tower, enter " + pat_side +
                              " downwind Runway " + rwy_id + ", report midfield, altimeter " +
                              fmt_f2(metar.altimeter_inhg) + ".";
            msg.msg_id = next_id();
            emit(emitted, msg);
        } else if (tx.intent == chart::RadioIntent::REPORT_DOWNWIND) {
            if (!occ.on_runway.empty() || !occ.base_or_final.empty()) {
                extending_downwind_airport_ = ap->icao;
                extending_downwind_rwy_ = rwy_id;
                extending_downwind_freq_ = tx.freq_mhz;
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::EXTEND_DOWNWIND;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology =
                    tx.sender + ", extend downwind, traffic on final, I'll call your base.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            } else {
                extending_downwind_airport_.reset();
                landing_cleared_keys_.insert({ap->icao, rwy_id});
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::CLEARED_TO_LAND;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology = tx.sender + ", Runway " + rwy_id + ", cleared to land.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        } else if (tx.intent == chart::RadioIntent::REPORT_FINAL) {
            if (!occ.on_runway.empty()) {
                last_go_around_t_ = sim_time_s;
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::GO_AROUND;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology =
                    tx.sender + ", go around, traffic on Runway " + rwy_id + "!";
                msg.msg_id = next_id();
                emit(emitted, msg);
            } else {
                landing_cleared_keys_.insert({ap->icao, rwy_id});
                chart::RadioMessage msg;
                msg.sim_time_s = sim_time_s;
                msg.freq_mhz = tx.freq_mhz;
                msg.sender = ap->icao + " TOWER";
                msg.recipient = tx.sender;
                msg.facility = chart::RadioFacility::TOWER;
                msg.intent = chart::RadioIntent::CLEARED_TO_LAND;
                msg.airport_icao = ap->icao;
                msg.runway_id = rwy_id;
                msg.phraseology = tx.sender + ", Runway " + rwy_id + ", cleared to land.";
                msg.msg_id = next_id();
                emit(emitted, msg);
            }
        } else if (tx.intent == chart::RadioIntent::REPORT_CLEAR_RUNWAY) {
            landing_cleared_keys_.erase({ap->icao, rwy_id});
            chart::RadioMessage msg;
            msg.sim_time_s = sim_time_s;
            msg.freq_mhz = tx.freq_mhz;
            msg.sender = ap->icao + " TOWER";
            msg.recipient = tx.sender;
            msg.facility = chart::RadioFacility::TOWER;
            msg.intent = chart::RadioIntent::TAXI_TO_PARKING;
            msg.airport_icao = ap->icao;
            msg.runway_id = rwy_id;
            msg.phraseology = tx.sender + ", contact Ground or taxi to parking via Alpha.";
            msg.msg_id = next_id();
            emit(emitted, msg);
        }
    }
}

}  // namespace leftseat::sim
