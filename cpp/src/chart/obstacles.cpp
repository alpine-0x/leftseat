#include "leftseat/chart/obstacles.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/terrain.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

namespace leftseat::chart {
namespace {

std::string upper_copy(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

bool is_tree_runway_airport(const std::string& icao) {
    static constexpr std::array<const char*, 9> kTreeAirports = {
        "KPAO", "KTVL", "KTRK", "KPVF", "KGOO", "KDVO", "KWVI", "O22", "1C9",
    };
    const std::string u = upper_copy(icao);
    for (const char* a : kTreeAirports) {
        if (u == a) return true;
    }
    return false;
}

double elev_at(const TerrainGrid* terrain, LatLon pos, double fallback_ft) {
    if (terrain != nullptr) {
        return terrain->elevation_ft(pos);
    }
    return fallback_ft;
}

}  // namespace

nlohmann::json VerticalObstacle::to_json() const {
    return nlohmann::json{
        {"id", id},
        {"kind", to_string(kind)},
        {"name", name},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"base_elev_ft", base_elev_ft},
        {"height_agl_ft", height_agl_ft},
        {"width_m", width_m},
        {"depth_m", depth_m},
        {"heading_true_deg", heading_true_deg},
        {"lit_beacon", lit_beacon},
        {"airport_icao", airport_icao.has_value() ? nlohmann::json(*airport_icao) : nlohmann::json(nullptr)},
    };
}

VerticalObstacle VerticalObstacle::from_json(const nlohmann::json& j) {
    VerticalObstacle o;
    o.id = j.at("id").get<std::string>();
    const std::string kind_str = j.at("kind").get<std::string>();
    const auto parsed_kind = from_string<ObstacleKind>(kind_str);
    if (!parsed_kind.has_value()) {
        throw std::runtime_error("Unknown ObstacleKind: " + kind_str);
    }
    o.kind = *parsed_kind;
    o.name = j.at("name").get<std::string>();
    o.lat_deg = j.at("lat_deg").get<double>();
    o.lon_deg = j.at("lon_deg").get<double>();
    o.base_elev_ft = j.at("base_elev_ft").get<double>();
    o.height_agl_ft = j.at("height_agl_ft").get<double>();
    o.width_m = j.at("width_m").get<double>();
    o.depth_m = j.at("depth_m").get<double>();
    o.heading_true_deg = j.value("heading_true_deg", 0.0);
    o.lit_beacon = j.value("lit_beacon", false);
    if (j.contains("airport_icao") && !j.at("airport_icao").is_null()) {
        o.airport_icao = j.at("airport_icao").get<std::string>();
    }
    return o;
}

ObstacleCatalog::ObstacleCatalog(std::vector<VerticalObstacle> obstacles, double cell_deg)
    : obstacles_(std::move(obstacles)),
      cell_deg_(std::max(0.005, cell_deg)),
      inv_cell_deg_(1.0 / cell_deg_) {
    for (std::size_t idx = 0; idx < obstacles_.size(); ++idx) {
        const auto& obs = obstacles_[idx];
        const auto u = heading_to_unit_en(obs.heading_true_deg);
        const double ue = u.east_m;
        const double un = u.north_m;
        const double re = un;
        const double rn = -ue;
        const double hw = 0.5 * obs.width_m;
        const double hd = 0.5 * obs.depth_m;
        const auto [m_lat, m_lon] = wgs84_deg_to_m_scales(obs.lat_deg);
        const double half_e_m = std::abs(hw * re) + std::abs(hd * ue);
        const double half_n_m = std::abs(hw * rn) + std::abs(hd * un);
        const double pad_lat = half_n_m / 110500.0;
        const double cos_lat = std::max(0.2, std::cos(obs.lat_deg * DEG_TO_RAD));
        const double pad_lon = half_e_m / (111320.0 * cos_lat);
        const auto ci0 = static_cast<std::int32_t>(std::floor((obs.lat_deg - pad_lat) * inv_cell_deg_));
        const auto ci1 = static_cast<std::int32_t>(std::floor((obs.lat_deg + pad_lat) * inv_cell_deg_));
        const auto cj0 = static_cast<std::int32_t>(std::floor((obs.lon_deg - pad_lon) * inv_cell_deg_));
        const auto cj1 = static_cast<std::int32_t>(std::floor((obs.lon_deg + pad_lon) * inv_cell_deg_));

        const BucketEntry entry{
            idx, obs.lat_deg, obs.lon_deg, m_lat, m_lon, ue, un, re, rn, hw, hd, obs.top_msl_ft(),
        };
        for (std::int32_t ci = ci0; ci <= ci1; ++ci) {
            for (std::int32_t cj = cj0; cj <= cj1; ++cj) {
                buckets_[{ci, cj}].push_back(entry);
            }
        }
        if (obs.airport_icao.has_value() && !obs.airport_icao->empty()) {
            by_airport_[upper_copy(*obs.airport_icao)].push_back(idx);
        }
    }
}

std::vector<std::pair<const VerticalObstacle*, double>> ObstacleCatalog::obstacles_near_with_gap(
    LatLon pos, double radius_m, double pad_obb_m) const {
    std::vector<std::pair<const VerticalObstacle*, double>> out;
    if (obstacles_.empty() || !std::isfinite(pos.lat_deg) || !std::isfinite(pos.lon_deg) ||
        !std::isfinite(radius_m) || !std::isfinite(pad_obb_m)) {
        return out;
    }

    const double eff_r = radius_m + pad_obb_m;
    const double pad_lat = eff_r / 110500.0;
    const double cos_lat = std::max(0.2, std::cos(pos.lat_deg * DEG_TO_RAD));
    const double pad_lon = eff_r / (111320.0 * cos_lat);
    const auto ci0 = static_cast<std::int32_t>(std::floor((pos.lat_deg - pad_lat) * inv_cell_deg_));
    const auto ci1 = static_cast<std::int32_t>(std::floor((pos.lat_deg + pad_lat) * inv_cell_deg_));
    const auto cj0 = static_cast<std::int32_t>(std::floor((pos.lon_deg - pad_lon) * inv_cell_deg_));
    const auto cj1 = static_cast<std::int32_t>(std::floor((pos.lon_deg + pad_lon) * inv_cell_deg_));

    const double r2 = radius_m * radius_m;
    const bool single_cell = (ci0 == ci1) && (cj0 == cj1);
    std::unordered_set<std::size_t> seen;

    for (std::int32_t ci = ci0; ci <= ci1; ++ci) {
        for (std::int32_t cj = cj0; cj <= cj1; ++cj) {
            auto it = buckets_.find({ci, cj});
            if (it == buckets_.end()) continue;
            for (const auto& b : it->second) {
                if (!single_cell) {
                    if (!seen.insert(b.idx).second) continue;
                }
                const double e_o = (pos.lon_deg - b.lon_deg) * b.m_lon;
                const double n_o = (pos.lat_deg - b.lat_deg) * b.m_lat;
                double dx = std::abs(e_o * b.re + n_o * b.rn) - (b.hw + pad_obb_m);
                double dy = std::abs(e_o * b.ue + n_o * b.un) - (b.hd + pad_obb_m);
                if (dx < 0.0) dx = 0.0;
                if (dy < 0.0) dy = 0.0;
                const double d2 = dx * dx + dy * dy;
                if (d2 <= r2) {
                    out.emplace_back(&obstacles_[b.idx], std::sqrt(d2));
                }
            }
        }
    }
    return out;
}

std::vector<const VerticalObstacle*> ObstacleCatalog::obstacles_near(
    LatLon pos, double radius_m) const {
    const auto items = obstacles_near_with_gap(pos, radius_m, 0.0);
    std::vector<const VerticalObstacle*> out;
    out.reserve(items.size());
    for (const auto& item : items) {
        out.push_back(item.first);
    }
    return out;
}

std::vector<std::pair<const VerticalObstacle*, double>> ObstacleCatalog::obstacles_along_segment(
    const GeoSegment2D& seg, double corridor_half_width_m) const {
    std::vector<std::pair<const VerticalObstacle*, double>> out;
    if (obstacles_.empty() || !std::isfinite(seg.from.lat_deg) || !std::isfinite(seg.from.lon_deg) ||
        !std::isfinite(seg.to.lat_deg) || !std::isfinite(seg.to.lon_deg) ||
        !std::isfinite(corridor_half_width_m)) {
        return out;
    }

    const double seg_dist_m = distance_m(seg);
    if (seg_dist_m < 1.0) {
        for (const auto* o : obstacles_near(seg.from, corridor_half_width_m)) {
            out.emplace_back(o, 0.0);
        }
        return out;
    }

    const double pad_lat = (corridor_half_width_m + 50.0) / 110500.0;
    const double mid_lat = 0.5 * (seg.from.lat_deg + seg.to.lat_deg);
    const double cos_lat = std::max(0.2, std::cos(mid_lat * DEG_TO_RAD));
    const double pad_lon = (corridor_half_width_m + 50.0) / (111320.0 * cos_lat);

    const double min_lat = std::min(seg.from.lat_deg, seg.to.lat_deg);
    const double max_lat = std::max(seg.from.lat_deg, seg.to.lat_deg);
    const double min_lon = std::min(seg.from.lon_deg, seg.to.lon_deg);
    const double max_lon = std::max(seg.from.lon_deg, seg.to.lon_deg);

    const auto ci0 = static_cast<std::int32_t>(std::floor((min_lat - pad_lat) * inv_cell_deg_));
    const auto ci1 = static_cast<std::int32_t>(std::floor((max_lat + pad_lat) * inv_cell_deg_));
    const auto cj0 = static_cast<std::int32_t>(std::floor((min_lon - pad_lon) * inv_cell_deg_));
    const auto cj1 = static_cast<std::int32_t>(std::floor((max_lon + pad_lon) * inv_cell_deg_));

    const bool single_cell = (ci0 == ci1) && (cj0 == cj1);
    std::unordered_set<std::size_t> seen;

    for (std::int32_t ci = ci0; ci <= ci1; ++ci) {
        for (std::int32_t cj = cj0; cj <= cj1; ++cj) {
            auto it = buckets_.find({ci, cj});
            if (it == buckets_.end()) continue;
            for (const auto& b : it->second) {
                if (!single_cell) {
                    if (!seen.insert(b.idx).second) continue;
                }
                const double p1_e = (seg.from.lon_deg - b.lon_deg) * b.m_lon;
                const double p1_n = (seg.from.lat_deg - b.lat_deg) * b.m_lat;
                const double p2_e = (seg.to.lon_deg - b.lon_deg) * b.m_lon;
                const double p2_n = (seg.to.lat_deg - b.lat_deg) * b.m_lat;

                const double x1 = p1_e * b.re + p1_n * b.rn;
                const double x2 = p2_e * b.re + p2_n * b.rn;
                const double hx = b.hw + corridor_half_width_m;
                const double dx = x2 - x1;
                double t0 = 0.0;
                double t1 = 1.0;
                if (dx > -1e-9 && dx < 1e-9) {
                    if (x1 < -hx || x1 > hx) continue;
                } else {
                    const double inv_dx = 1.0 / dx;
                    double ta = (-hx - x1) * inv_dx;
                    double tb = (hx - x1) * inv_dx;
                    if (ta > tb) std::swap(ta, tb);
                    if (ta > t0) t0 = ta;
                    if (tb < t1) t1 = tb;
                    if (t0 > t1) continue;
                }

                const double y1 = p1_e * b.ue + p1_n * b.un;
                const double y2 = p2_e * b.ue + p2_n * b.un;
                const double hy = b.hd + corridor_half_width_m;
                const double dy = y2 - y1;
                if (dy > -1e-9 && dy < 1e-9) {
                    if (y1 < -hy || y1 > hy) continue;
                } else {
                    const double inv_dy = 1.0 / dy;
                    double ta = (-hy - y1) * inv_dy;
                    double tb = (hy - y1) * inv_dy;
                    if (ta > tb) std::swap(ta, tb);
                    if (ta > t0) t0 = ta;
                    if (tb < t1) t1 = tb;
                    if (t0 > t1) continue;
                }

                double along = std::clamp(t0 * seg_dist_m, 0.0, seg_dist_m);
                out.emplace_back(&obstacles_[b.idx], along);
            }
        }
    }
    return out;
}

double ObstacleCatalog::max_departure_obstacle_agl_ft(
    const Airport& airport,
    const std::string& runway_end_id,
    double corridor_len_m,
    double corridor_half_width_m) const {
    if (obstacles_.empty()) {
        return 0.0;
    }
    const auto rref = airport.get_runway_by_end(runway_end_id);
    const auto u = heading_to_unit_en(rref.thr.heading_true_deg);
    const LatLon opp_ll{rref.opp.lat_deg, rref.opp.lon_deg};
    const LatLon end_ll = enu_to_latlon(
        EnuCoord{corridor_len_m * u.east_m, corridor_len_m * u.north_m},
        LatLonRef(opp_ll));
    const auto hits = obstacles_along_segment(GeoSegment2D{opp_ll, end_ll}, corridor_half_width_m);
    double max_agl = 0.0;
    for (const auto& [obs, _along] : hits) {
        const double agl = obs->top_msl_ft() - rref.thr.elevation_ft;
        if (agl > max_agl) {
            max_agl = agl;
        }
    }
    return max_agl;
}

const VerticalObstacle* ObstacleCatalog::tower_for_airport(const std::string& icao) const {
    auto it = by_airport_.find(upper_copy(icao));
    if (it == by_airport_.end()) {
        return nullptr;
    }
    for (std::size_t idx : it->second) {
        if (obstacles_[idx].kind == ObstacleKind::TOWER) {
            return &obstacles_[idx];
        }
    }
    return nullptr;
}

ObstacleCatalog::ClearanceResult ObstacleCatalog::check_clearance(
    const GeoPosition& pos, const ClearanceQueryOptions& opts) const {
    ClearanceResult res;
    const auto near = obstacles_near_with_gap(pos.latlon(), opts.search_radius_m, opts.horiz_pad_m);
    for (const auto& [obs, gap_m] : near) {
        const double vclr = pos.alt_msl_ft - (obs->top_msl_ft() + opts.vert_pad_ft);
        if (gap_m < res.min_horiz_gap_m) {
            res.min_horiz_gap_m = gap_m;
            res.nearest_obstacle = obs;
        }
        if (gap_m <= 0.0) {
            if (vclr < res.min_vert_clearance_ft) {
                res.min_vert_clearance_ft = vclr;
            }
            if (vclr <= 0.0 && pos.alt_msl_ft >= obs->base_elev_ft - 20.0) {
                res.clear = false;
                res.nearest_obstacle = obs;
            }
        }
    }
    return res;
}

ObstacleCatalog build_norcal_obstacles(
    const std::map<std::string, Airport>& airports,
    const TerrainGrid* terrain) {
    std::vector<VerticalObstacle> obs_list;

    // 1. Procedural Airport Infrastructure
    for (const auto& [icao, ap] : airports) {
        if (ap.runways.empty()) continue;
        const Runway* primary_rwy = nullptr;
        for (const auto& [_rid, r] : ap.runways) {
            if (primary_rwy == nullptr || r.length_ft > primary_rwy->length_ft) {
                primary_rwy = &r;
            }
        }
        if (primary_rwy == nullptr) continue;
        const auto& thr_a = primary_rwy->end_a;
        const double hdg_a = thr_a.heading_true_deg;
        const auto u = heading_to_unit_en(hdg_a);
        const double ue = u.east_m;
        const double un = u.north_m;
        const double re = un;
        const double rn = -ue;
        const LatLonRef thr_ref(LatLon{thr_a.lat_deg, thr_a.lon_deg});

        double ramp_along = 0.4 * primary_rwy->length_m();
        double ramp_cross = -155.0;
        auto it_park = ap.nodes.find("PARK_1");
        if (it_park != ap.nodes.end()) {
            const auto pen = latlon_to_enu_m(
                LatLon{it_park->second.lat_deg, it_park->second.lon_deg}, thr_ref);
            ramp_along = pen.east_m * ue + pen.north_m * un;
            ramp_cross = pen.east_m * re + pen.north_m * rn;
        }
        const double s = (ramp_cross < 0.0) ? -1.0 : 1.0;
        const double base_ft = ap.elevation_ft;

        auto ap_pt = [&](double along_m, double cross_m) -> LatLon {
            const double e = along_m * ue + cross_m * re;
            const double n = along_m * un + cross_m * rn;
            return enu_to_latlon(EnuCoord{e, n}, thr_ref);
        };

        const AirspaceClass cls_code = ap.frequencies.airspace_class;
        if (ap.frequencies.towered) {
            const double twr_h = (cls_code == AirspaceClass::B)
                                     ? 190.0
                                     : ((cls_code == AirspaceClass::C) ? 140.0 : 82.0);
            const LatLon twr_ll = ap_pt(ramp_along + 68.0, ramp_cross + s * 48.0);
            obs_list.push_back(VerticalObstacle{
                icao + "_TOWER", ObstacleKind::TOWER, icao + " Control Tower",
                twr_ll.lat_deg, twr_ll.lon_deg, base_ft, twr_h, 14.0, 14.0, hdg_a, true, icao,
            });
        }

        const bool big_term = (cls_code == AirspaceClass::B || cls_code == AirspaceClass::C);
        const double term_h = big_term ? 42.0 : 28.0;
        const double term_w = big_term ? 26.0 : 20.0;
        const double term_d = big_term ? 54.0 : 34.0;
        const LatLon term_ll = ap_pt(ramp_along, ramp_cross + s * 56.0);
        obs_list.push_back(VerticalObstacle{
            icao + "_TERMINAL", ObstacleKind::TERMINAL, icao + " Terminal / FBO",
            term_ll.lat_deg, term_ll.lon_deg, base_ft, term_h, term_w, term_d, hdg_a, false, icao,
        });

        constexpr std::array<double, 3> kHangarOffsets = {-75.0, 125.0, -140.0};
        for (std::size_t h_idx = 0; h_idx < kHangarOffsets.size(); ++h_idx) {
            const LatLon h_ll = ap_pt(ramp_along + kHangarOffsets[h_idx], ramp_cross + s * 62.0);
            const std::string num = std::to_string(h_idx + 1);
            obs_list.push_back(VerticalObstacle{
                icao + "_HANGAR_" + num, ObstacleKind::HANGAR, icao + " Hangar Row " + num,
                h_ll.lat_deg, h_ll.lon_deg, base_ft, 26.0 + 4.0 * static_cast<double>(h_idx % 2),
                22.0, 32.0, hdg_a, false, icao,
            });
        }

        if (is_tree_runway_airport(icao)) {
            const double tree_h = (ap.elevation_ft > 2000.0) ? 62.0 : 44.0;
            const std::array<std::pair<const RunwayThreshold*, const RunwayThreshold*>, 2> ends = {{
                {&primary_rwy->end_a, &primary_rwy->end_b},
                {&primary_rwy->end_b, &primary_rwy->end_a},
            }};
            for (std::size_t end_idx = 0; end_idx < ends.size(); ++end_idx) {
                const auto* thr = ends[end_idx].first;
                const auto* opp = ends[end_idx].second;
                const auto eu = heading_to_unit_en(thr->heading_true_deg);
                const double e_re = eu.north_m;
                const double e_rn = -eu.east_m;
                const double along_beyond = 620.0 + 60.0 * static_cast<double>(end_idx);
                const LatLonRef opp_ref(LatLon{opp->lat_deg, opp->lon_deg});
                for (const auto& [side_tag, lat_off] :
                     {std::pair<const char*, double>{"L", -72.0}, {"R", 72.0}}) {
                    const LatLon t_ll = enu_to_latlon(
                        EnuCoord{along_beyond * eu.east_m + lat_off * e_re,
                                 along_beyond * eu.north_m + lat_off * e_rn},
                        opp_ref);
                    const double t_base = elev_at(terrain, t_ll, base_ft);
                    obs_list.push_back(VerticalObstacle{
                        icao + "_TREES_" + thr->id + "_" + side_tag,
                        ObstacleKind::TREES,
                        icao + " RWY " + thr->id + " Departure Trees (" + side_tag + ")",
                        t_ll.lat_deg, t_ll.lon_deg, t_base, tree_h, 36.0, 36.0,
                        thr->heading_true_deg, false, icao,
                    });
                }
            }
        }
    }

    // 2. Regional Downtown Skylines
    struct SkylineSpec {
        const char* id;
        const char* name;
        double lat;
        double lon;
        double h_ft;
        double w_m;
        double d_m;
        double hdg;
        bool lit;
    };
    static constexpr SkylineSpec kSkylines[] = {
        {"SF_SALESFORCE", "Salesforce Tower", 37.7897, -122.3969, 1070.0, 56.0, 56.0, 0.0, true},
        {"SF_TRANSAMERICA", "Transamerica Pyramid", 37.7952, -122.4028, 853.0, 48.0, 48.0, 0.0, true},
        {"SF_181FREMONT", "181 Fremont Tower", 37.7896, -122.3953, 802.0, 42.0, 42.0, 15.0, true},
        {"SF_555CAL", "555 California St", 37.7923, -122.4038, 779.0, 52.0, 46.0, 0.0, true},
        {"SF_MILLENNIUM", "Millennium Tower", 37.7905, -122.3961, 645.0, 40.0, 40.0, 0.0, false},
        {"SF_ONE_RINCON", "One Rincon Hill", 37.7859, -122.3922, 641.0, 40.0, 40.0, 0.0, false},
        {"SF_EMBARCADERO_4", "Four Embarcadero Center", 37.7953, -122.3962, 570.0, 48.0, 38.0, 0.0, false},
        {"SF_OCEANWIDE", "First & Mission High-Rise", 37.7909, -122.3982, 605.0, 44.0, 40.0, 0.0, false},
        {"SJ_TOWER_1", "Downtown San Jose Tower 1", 37.3358, -121.8902, 295.0, 46.0, 42.0, 319.0, true},
        {"SJ_TOWER_2", "Downtown San Jose Tower 2", 37.3340, -121.8886, 285.0, 44.0, 38.0, 319.0, true},
        {"SJ_TOWER_3", "Downtown San Jose Tower 3", 37.3372, -121.8918, 275.0, 42.0, 40.0, 319.0, false},
        {"SJ_CITY_HALL", "San Jose City Hall", 37.3379, -121.8858, 285.0, 44.0, 44.0, 319.0, false},
        {"SJ_ADOBE", "Adobe Headquarters Towers", 37.3309, -121.8942, 265.0, 50.0, 36.0, 319.0, false},
        {"SJ_FAIRMONT", "San Jose Plaza Tower", 37.3327, -121.8891, 255.0, 46.0, 36.0, 319.0, false},
        {"OAK_ORDWAY", "Ordway Building", 37.8087, -122.2662, 404.0, 46.0, 42.0, 15.0, true},
        {"OAK_KAISER", "Kaiser Center", 37.8094, -122.2647, 390.0, 54.0, 36.0, 15.0, true},
        {"OAK_1111BWAY", "1111 Broadway", 37.8030, -122.2727, 360.0, 44.0, 44.0, 0.0, false},
        {"OAK_TRIBUNE", "Oakland Tribune Tower", 37.8037, -122.2704, 305.0, 32.0, 32.0, 0.0, false},
        {"OAK_CITY_CTR", "Oakland City Center", 37.8049, -122.2738, 340.0, 42.0, 42.0, 0.0, false},
        {"SAC_WELLS", "Wells Fargo Center Sacramento", 38.5789, -121.5015, 423.0, 48.0, 48.0, 0.0, true},
        {"SAC_US_BANK", "US Bank Tower Sacramento", 38.5781, -121.4981, 404.0, 46.0, 42.0, 0.0, true},
        {"SAC_RENAISSANCE", "Renaissance Tower", 38.5798, -121.4963, 372.0, 44.0, 40.0, 0.0, false},
        {"SAC_CAPITOL", "Bank of the West Tower", 38.5772, -121.4950, 396.0, 44.0, 40.0, 0.0, false},
        {"RNO_SILVER_LEGACY", "Silver Legacy Resort Tower", 39.5305, -119.8152, 409.0, 56.0, 44.0, 0.0, true},
        {"RNO_ELDORADO", "Eldorado Resort Tower", 39.5293, -119.8147, 310.0, 52.0, 40.0, 0.0, false},
        {"RNO_PEPPERMILL", "Peppermill Tower", 39.4968, -119.8012, 265.0, 54.0, 38.0, 0.0, false},
        {"RNO_GSR", "Grand Sierra Resort Tower", 39.5233, -119.7782, 290.0, 62.0, 42.0, 0.0, true},
    };
    for (const auto& s : kSkylines) {
        const double base_ft = elev_at(terrain, LatLon{s.lat, s.lon}, 30.0);
        obs_list.push_back(VerticalObstacle{
            s.id, ObstacleKind::SKYSCRAPER, s.name, s.lat, s.lon, base_ft,
            s.h_ft, s.w_m, s.d_m, s.hdg, s.lit, std::nullopt,
        });
    }

    // 3. Major Bay Bridges (9)
    static constexpr SkylineSpec kBridges[] = {
        {"BRG_GG_SOUTH", "Golden Gate Bridge South Tower", 37.8113, -122.4783, 746.0, 32.0, 18.0, 355.0, true},
        {"BRG_GG_NORTH", "Golden Gate Bridge North Tower", 37.8267, -122.4787, 746.0, 32.0, 18.0, 355.0, true},
        {"BRG_GG_DECK", "Golden Gate Bridge Span", 37.8190, -122.4785, 220.0, 28.0, 1900.0, 355.0, false},
        {"BRG_BAY_W1", "Bay Bridge West Tower 1", 37.7930, -122.3820, 526.0, 30.0, 18.0, 47.0, true},
        {"BRG_BAY_W2", "Bay Bridge West Tower 2", 37.8035, -122.3735, 526.0, 30.0, 18.0, 47.0, true},
        {"BRG_BAY_SAS", "Bay Bridge East SAS Tower", 37.8155, -122.3465, 525.0, 30.0, 20.0, 72.0, true},
        {"BRG_SMH_SPAN", "San Mateo-Hayward Bridge Span", 37.5855, -122.2485, 135.0, 26.0, 1200.0, 62.0, true},
        {"BRG_DUMBARTON", "Dumbarton Bridge Main Span", 37.5045, -122.1195, 95.0, 26.0, 900.0, 54.0, true},
        {"BRG_CARQUINEZ", "Carquinez Bridge Towers", 38.0608, -122.2265, 420.0, 32.0, 420.0, 20.0, true},
    };
    for (const auto& b : kBridges) {
        obs_list.push_back(VerticalObstacle{
            b.id, ObstacleKind::BRIDGE, b.name, b.lat, b.lon, 0.0,
            b.h_ft, b.w_m, b.d_m, b.hdg, b.lit, std::nullopt,
        });
    }

    // 4. Mountain & Ridge FAA DOF Radio Masts (5)
    struct MastSpec {
        const char* id;
        const char* name;
        double lat;
        double lon;
        double h_ft;
    };
    static constexpr MastSpec kMasts[] = {
        {"MAST_SUTRO", "Sutro Tower", 37.7552, -122.4528, 977.0},
        {"MAST_SAN_BRUNO", "San Bruno Mountain Radio Mast", 37.6885, -122.4342, 360.0},
        {"MAST_MONUMENT_PK", "Monument Peak Radio Mast", 37.4848, -121.8725, 280.0},
        {"MAST_MT_DIABLO", "Mount Diablo Broadcast Tower", 37.8816, -121.9142, 240.0},
        {"MAST_LOMA_PRIETA", "Loma Prieta Radio Tower", 37.1108, -121.8442, 260.0},
    };
    for (const auto& m : kMasts) {
        const double base_ft = elev_at(terrain, LatLon{m.lat, m.lon}, 1200.0);
        obs_list.push_back(VerticalObstacle{
            m.id, ObstacleKind::MAST, m.name, m.lat, m.lon, base_ft,
            m.h_ft, 18.0, 18.0, 0.0, true, std::nullopt,
        });
    }

    return ObstacleCatalog(std::move(obs_list));
}

}  // namespace leftseat::chart
