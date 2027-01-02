#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace leftseat::chart {

double AirportFrequencies::primary_ground_freq() const noexcept {
    if (towered && ground_mhz.has_value()) {
        return *ground_mhz;
    }
    if (ctaf_mhz.has_value()) {
        return *ctaf_mhz;
    }
    if (tower_mhz.has_value()) {
        return *tower_mhz;
    }
    return 122.80;
}

double AirportFrequencies::primary_tower_freq() const noexcept {
    if (towered && tower_mhz.has_value()) {
        return *tower_mhz;
    }
    if (ctaf_mhz.has_value()) {
        return *ctaf_mhz;
    }
    return 122.80;
}

nlohmann::json AirportFrequencies::to_json() const {
    nlohmann::json j;
    j["towered"] = towered;
    j["airspace_class"] = to_string(airspace_class);
    j["atis_mhz"] = atis_mhz.has_value() ? nlohmann::json(*atis_mhz) : nlohmann::json(nullptr);
    j["ground_mhz"] = ground_mhz.has_value() ? nlohmann::json(*ground_mhz) : nlohmann::json(nullptr);
    j["tower_mhz"] = tower_mhz.has_value() ? nlohmann::json(*tower_mhz) : nlohmann::json(nullptr);
    j["ctaf_mhz"] = ctaf_mhz.has_value() ? nlohmann::json(*ctaf_mhz) : nlohmann::json(nullptr);
    j["approach_mhz"] = approach_mhz.has_value() ? nlohmann::json(*approach_mhz) : nlohmann::json(nullptr);
    return j;
}

AirportFrequencies AirportFrequencies::from_json(const nlohmann::json& j) {
    AirportFrequencies f;
    f.towered = j.value("towered", true);
    if (j.contains("airspace_class") && !j.at("airspace_class").is_null()) {
        const std::string raw = j.at("airspace_class").get<std::string>();
        const auto parsed = from_string<AirspaceClass>(raw);
        if (!parsed.has_value()) {
            throw std::runtime_error("Unknown AirportFrequencies AirspaceClass: " + raw);
        }
        f.airspace_class = *parsed;
    }
    auto opt_d = [&](const char* key) -> std::optional<double> {
        if (j.contains(key) && !j.at(key).is_null()) {
            return j.at(key).get<double>();
        }
        return std::nullopt;
    };
    f.atis_mhz = opt_d("atis_mhz");
    f.ground_mhz = opt_d("ground_mhz");
    f.tower_mhz = opt_d("tower_mhz");
    f.ctaf_mhz = opt_d("ctaf_mhz");
    f.approach_mhz = opt_d("approach_mhz");
    return f;
}

nlohmann::json IlsApproach::to_json() const {
    return nlohmann::json{
        {"ident", ident},
        {"freq_mhz", freq_mhz},
        {"course_true_deg", course_true_deg},
        {"course_mag_deg", course_mag_deg},
        {"glideslope_deg", glideslope_deg},
        {"loc_lat_deg", loc_lat_deg},
        {"loc_lon_deg", loc_lon_deg},
        {"gs_lat_deg", gs_lat_deg},
        {"gs_lon_deg", gs_lon_deg},
        {"gs_elev_ft", gs_elev_ft},
        {"range_nm", range_nm},
    };
}

IlsApproach IlsApproach::from_json(const nlohmann::json& j) {
    IlsApproach ils;
    ils.ident = j.at("ident").get<std::string>();
    ils.freq_mhz = j.at("freq_mhz").get<double>();
    ils.course_true_deg = j.at("course_true_deg").get<double>();
    ils.course_mag_deg = j.at("course_mag_deg").get<double>();
    ils.glideslope_deg = j.value("glideslope_deg", 3.0);
    ils.loc_lat_deg = j.at("loc_lat_deg").get<double>();
    ils.loc_lon_deg = j.at("loc_lon_deg").get<double>();
    ils.gs_lat_deg = j.at("gs_lat_deg").get<double>();
    ils.gs_lon_deg = j.at("gs_lon_deg").get<double>();
    ils.gs_elev_ft = j.at("gs_elev_ft").get<double>();
    ils.range_nm = j.value("range_nm", 18.0);
    return ils;
}

nlohmann::json VorBeacon::to_json() const {
    return nlohmann::json{
        {"ident", ident},
        {"name", name},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"elevation_ft", elevation_ft},
        {"freq_mhz", freq_mhz},
        {"mag_variation_deg", mag_variation_deg},
        {"has_dme", has_dme},
        {"range_nm", range_nm},
    };
}

VorBeacon VorBeacon::from_json(const nlohmann::json& j) {
    VorBeacon v;
    v.ident = j.at("ident").get<std::string>();
    v.name = j.at("name").get<std::string>();
    v.lat_deg = j.at("lat_deg").get<double>();
    v.lon_deg = j.at("lon_deg").get<double>();
    v.elevation_ft = j.at("elevation_ft").get<double>();
    v.freq_mhz = j.at("freq_mhz").get<double>();
    v.mag_variation_deg = j.value("mag_variation_deg", 13.0);
    v.has_dme = j.value("has_dme", true);
    v.range_nm = j.value("range_nm", 60.0);
    return v;
}

const std::vector<VorBeacon>& norcal_vors() {
    static const std::vector<VorBeacon> kVors = {
        {"SJC", "San Jose VOR-DME", 37.374722, -121.944722, 43.0, 114.10, 13.0, true, 60.0},
        {"OSI", "Woodside VOR-DME", 37.392500, -122.281389, 2270.0, 113.90, 13.0, true, 70.0},
        {"OAK", "Oakland VOR-DME", 37.725917, -122.223583, 10.0, 116.80, 13.0, true, 60.0},
        {"SNS", "Salinas VORTAC", 36.663833, -121.603194, 78.0, 117.30, 13.0, true, 70.0},
        {"MOD", "Modesto VOR-DME", 37.627361, -120.957861, 93.0, 114.60, 13.0, true, 70.0},
        {"SWR", "Squaw Valley VOR-DME", 39.180333, -120.269611, 8850.0, 113.20, 13.0, true, 80.0},
        {"PYE", "Point Reyes VORTAC", 38.079750, -122.867833, 1340.0, 113.70, 13.0, true, 80.0},
        {"CCR", "Concord VOR-DME", 38.044917, -122.045194, 10.0, 117.00, 13.0, true, 60.0},
        {"SAC", "Sacramento VORTAC", 38.443667, -121.551611, 10.0, 115.20, 13.0, true, 80.0},
        {"FMG", "Mustang VORTAC (Reno)", 39.531278, -119.656083, 5949.0, 117.90, 13.0, true, 80.0},
    };
    return kVors;
}

IlsReading compute_ils_reading(const IlsApproach& ils, const GeoPosition& pos) noexcept {
    const auto u = heading_to_unit_en(ils.course_true_deg);
    const double ue = u.east_m;
    const double un = u.north_m;
    const double re = un;
    const double rn = -ue;

    const auto loc_en = latlon_to_enu_m(
        pos.latlon(), LatLonRef(LatLon{ils.loc_lat_deg, ils.loc_lon_deg}));
    const double along_loc_m = loc_en.east_m * ue + loc_en.north_m * un;
    const double cross_loc_m = loc_en.east_m * re + loc_en.north_m * rn;
    const double dist_loc_m = std::hypot(loc_en.east_m, loc_en.north_m);
    const double dist_nm = dist_loc_m / M_PER_NM;

    if (along_loc_m >= 0.0 || dist_nm > ils.range_nm || dist_loc_m < 1.0) {
        return {};
    }

    const double loc_angle_deg = std::atan2(-cross_loc_m, -along_loc_m) * RAD_TO_DEG;
    if (std::abs(loc_angle_deg) > 35.0) {
        return {};
    }

    const double loc_dots = std::clamp(loc_angle_deg * 2.0, -5.0, 5.0);

    const auto gs_en = latlon_to_enu_m(
        pos.latlon(), LatLonRef(LatLon{ils.gs_lat_deg, ils.gs_lon_deg}));
    const double along_gs_m = gs_en.east_m * ue + gs_en.north_m * un;
    const double gs_dist_m = -along_gs_m;
    const double gs_dist_nm = gs_dist_m / M_PER_NM;
    const bool gs_valid = (gs_dist_m > 15.0) && (gs_dist_nm <= 10.0) && (std::abs(loc_angle_deg) <= 8.0);

    double gs_dots = 0.0;
    if (gs_valid) {
        const double dh_m = (pos.alt_msl_ft - ils.gs_elev_ft) * M_PER_FT;
        const double elev_angle_deg = std::atan2(dh_m, gs_dist_m) * RAD_TO_DEG;
        const double gs_err_deg = ils.glideslope_deg - elev_angle_deg;
        gs_dots = std::clamp(gs_err_deg * (5.0 / 0.7), -5.0, 5.0);
    }

    IlsReading out;
    out.valid = true;
    out.gs_valid = gs_valid;
    out.ident = ils.ident;
    out.loc_dots = loc_dots;
    out.gs_dots = gs_dots;
    out.distance_nm = dist_nm;
    return out;
}

VorReading compute_vor_reading(
    const VorBeacon& vor, const GeoPosition& pos, double obs_deg) noexcept {
    const auto en = latlon_to_enu_m(pos.latlon(), LatLonRef(LatLon{vor.lat_deg, vor.lon_deg}));
    const double d_m = std::hypot(en.east_m, en.north_m);
    const double d_nm = d_m / M_PER_NM;
    if (d_nm > vor.range_nm) {
        return {};
    }

    double h_above_vor_ft = pos.alt_msl_ft - vor.elevation_ft;
    if (h_above_vor_ft < 0.0) {
        h_above_vor_ft = 0.0;
    }
    double radio_horizon_nm = 1.23 * std::sqrt(h_above_vor_ft) + 12.0;
    if (radio_horizon_nm < 8.0) {
        radio_horizon_nm = 8.0;
    }
    if (d_nm > radio_horizon_nm) {
        return {};
    }

    const double true_brg_from = (d_m >= 1e-9) ? wrap_360(std::atan2(en.east_m, en.north_m) * RAD_TO_DEG) : 0.0;
    const double radial_mag = wrap_360(true_brg_from - vor.mag_variation_deg);
    const double brg_to_mag = wrap_360(radial_mag + 180.0);

    const double to_diff = heading_diff_deg(brg_to_mag, obs_deg);
    VorToFrom to_from = VorToFrom::OFF;
    double cdi_deg = 0.0;
    if (to_diff >= -90.0 && to_diff <= 90.0) {
        to_from = VorToFrom::TO;
        cdi_deg = to_diff;
    } else {
        to_from = VorToFrom::FROM;
        cdi_deg = heading_diff_deg(obs_deg, radial_mag);
    }

    const double cdi_dots = std::clamp(cdi_deg * 0.5, -5.0, 5.0);
    const double dh_m = (pos.alt_msl_ft - vor.elevation_ft) * M_PER_FT;
    const double dme_nm = vor.has_dme ? (std::hypot(d_m, dh_m) / M_PER_NM) : 0.0;

    VorReading out;
    out.valid = true;
    out.ident = vor.ident;
    out.radial_mag_deg = radial_mag;
    out.cdi_dots = cdi_dots;
    out.to_from = to_from;
    out.dme_nm = dme_nm;
    return out;
}

}  // namespace leftseat::chart
