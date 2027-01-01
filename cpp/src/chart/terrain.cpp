#include "leftseat/chart/terrain.hpp"

#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/obstacles.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace leftseat::chart {
namespace {

constexpr double RING_STEP_DEG = 10.0;

std::array<double, 36> make_ring_ue() noexcept {
    std::array<double, 36> arr{};
    for (int i = 0; i < 36; ++i) {
        arr[static_cast<std::size_t>(i)] = std::sin((i * RING_STEP_DEG) * DEG_TO_RAD);
    }
    return arr;
}

std::array<double, 36> make_ring_un() noexcept {
    std::array<double, 36> arr{};
    for (int i = 0; i < 36; ++i) {
        arr[static_cast<std::size_t>(i)] = std::cos((i * RING_STEP_DEG) * DEG_TO_RAD);
    }
    return arr;
}

const std::array<double, 36>& ring_ue_arr() noexcept {
    static const auto kUe = make_ring_ue();
    return kUe;
}

const std::array<double, 36>& ring_un_arr() noexcept {
    static const auto kUn = make_ring_un();
    return kUn;
}

}  // namespace

nlohmann::json EmergencyField::to_json() const {
    return nlohmann::json{
        {"id", id},
        {"name", name},
        {"lat_deg", lat_deg},
        {"lon_deg", lon_deg},
        {"elevation_ft", elevation_ft},
        {"heading_true_deg", heading_true_deg},
        {"length_ft", length_ft},
        {"width_ft", width_ft},
        {"surface", surface},
    };
}

EmergencyField EmergencyField::from_json(const nlohmann::json& j) {
    EmergencyField ef;
    ef.id = j.at("id").get<std::string>();
    ef.name = j.at("name").get<std::string>();
    ef.lat_deg = j.at("lat_deg").get<double>();
    ef.lon_deg = j.at("lon_deg").get<double>();
    ef.elevation_ft = j.at("elevation_ft").get<double>();
    ef.heading_true_deg = j.at("heading_true_deg").get<double>();
    ef.length_ft = j.at("length_ft").get<double>();
    ef.width_ft = j.at("width_ft").get<double>();
    ef.surface = j.value("surface", std::string("AG_FIELD"));
    return ef;
}

const std::vector<EmergencyField>& default_emergency_fields() {
    static const std::vector<EmergencyField> kFields = {
        {"EF_PAO_BAYLANDS", "Palo Alto Baylands Flat Levee", 37.4725, -122.1265, 6.0, 324.0, 2200.0, 120.0, "DIRT_LEVEE"},
        {"EF_HAF_HWY1", "Half Moon Bay Coastal Highway 1", 37.4820, -122.4520, 45.0, 345.0, 3200.0, 80.0, "HIGHWAY"},
        {"EF_COYOTE_VALLEY", "Coyote Valley Agricultural Field", 37.2120, -121.7450, 260.0, 325.0, 3800.0, 250.0, "AG_FIELD"},
        {"EF_LVK_EAST_AG", "Livermore East Valley Ranch Strip", 37.6880, -121.7250, 485.0, 270.0, 3500.0, 220.0, "AG_FIELD"},
        {"EF_SALINAS_AG", "Salinas River Valley Flat Field", 36.6420, -121.6650, 75.0, 315.0, 4200.0, 300.0, "AG_FIELD"},
        {"EF_TVL_MEADOW", "Upper Truckee Flat Meadow", 38.9280, -119.9920, 6240.0, 11.0, 2800.0, 180.0, "MEADOW"},
        {"EF_MARIN_PASTURE", "Novato Baylands Flat Pasture", 38.1180, -122.5250, 12.0, 315.0, 2900.0, 180.0, "PASTURE"},
        {"EF_SONOMA_VALLEY", "Santa Rosa Plain Flat Pasture", 38.4150, -122.7450, 110.0, 330.0, 3400.0, 200.0, "PASTURE"},
        {"EF_NAPA_VINEYARD", "Napa Valley Flat Hay Field", 38.3180, -122.3120, 65.0, 345.0, 3100.0, 170.0, "AG_FIELD"},
        {"EF_DELTA_LEVEE", "Sacramento Delta Flat Ag Strip", 38.1250, -121.5650, 5.0, 290.0, 3600.0, 200.0, "AG_FIELD"},
        {"EF_YOLO_BYPASS", "Yolo Bypass Agricultural Strip", 38.5550, -121.6250, 20.0, 355.0, 4500.0, 260.0, "AG_FIELD"},
        {"EF_TRACY_AG", "Tracy San Joaquin Flat Ag Field", 37.7680, -121.4450, 55.0, 285.0, 4000.0, 240.0, "AG_FIELD"},
        {"EF_MODESTO_WEST", "Modesto West Stanislaus Ag Strip", 37.6480, -121.1150, 68.0, 300.0, 3900.0, 240.0, "AG_FIELD"},
        {"EF_FOOTHILL_EL_DORADO", "El Dorado Foothill Valley Pasture", 38.6850, -120.9450, 1290.0, 260.0, 2700.0, 160.0, "PASTURE"},
        {"EF_TRUCKEE_MARTIS", "Truckee Martis Valley Meadow", 39.2980, -120.1120, 5860.0, 295.0, 3100.0, 200.0, "MEADOW"},
        {"EF_WASHOE_VALLEY", "Washoe Valley Ranch Strip", 39.2850, -119.7950, 5045.0, 355.0, 3800.0, 220.0, "PASTURE"},
    };
    return kFields;
}

std::vector<EmergencyField> load_emergency_fields(const std::filesystem::path& fields_path) {
    if (!std::filesystem::exists(fields_path)) {
        return default_emergency_fields();
    }
    std::ifstream ifs(fields_path);
    if (!ifs) {
        return default_emergency_fields();
    }
    nlohmann::json j;
    ifs >> j;
    std::vector<EmergencyField> out;
    out.reserve(j.size());
    for (const auto& item : j) {
        out.push_back(EmergencyField::from_json(item));
    }
    return out;
}

TerrainGrid::TerrainGrid(
    double lat_min_deg,
    double lat_max_deg,
    double lon_min_deg,
    double lon_max_deg,
    std::size_t n_lat,
    std::size_t n_lon,
    std::vector<float> elev_ft_grid,
    std::vector<EmergencyField> emergency_fields,
    std::vector<std::uint8_t> water_mask_bits)
    : lat_min_deg_(lat_min_deg),
      lat_max_deg_(lat_max_deg),
      lon_min_deg_(lon_min_deg),
      lon_max_deg_(lon_max_deg),
      n_lat_(n_lat),
      n_lon_(n_lon),
      dlat_((n_lat > 1) ? ((lat_max_deg - lat_min_deg) / static_cast<double>(n_lat - 1)) : 0.004),
      dlon_((n_lon > 1) ? ((lon_max_deg - lon_min_deg) / static_cast<double>(n_lon - 1)) : 0.004),
      elev_ft_grid_(std::move(elev_ft_grid)),
      emergency_fields_(std::move(emergency_fields)),
      water_mask_bits_(std::move(water_mask_bits)) {
    if (n_lat_ < 2 || n_lon_ < 2 || elev_ft_grid_.size() != n_lat_ * n_lon_) {
        throw std::invalid_argument("TerrainGrid requires 2D grid >= 2x2 matching elev_ft_grid size");
    }
}

TerrainGrid TerrainGrid::load_nsrm(
    const std::filesystem::path& bin_path,
    const std::filesystem::path& fields_path) {
    std::ifstream ifs(bin_path, std::ios::binary | std::ios::ate);
    if (!ifs) {
        throw std::runtime_error("Failed to open NSRM binary DEM: " + bin_path.string());
    }
    const std::streamsize file_size = ifs.tellg();
    if (file_size < 64) {
        throw std::runtime_error("NSRM file too small: " + bin_path.string());
    }
    ifs.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> buf(static_cast<std::size_t>(file_size));
    if (!ifs.read(reinterpret_cast<char*>(buf.data()), file_size)) {
        throw std::runtime_error("Failed to read NSRM binary DEM: " + bin_path.string());
    }

    if (std::memcmp(buf.data(), "NSRM", 4) != 0) {
        throw std::runtime_error("Invalid NSRM magic in " + bin_path.string());
    }
    const std::uint16_t version = lsrb_read_u16_le(buf.data() + 0x04);
    if (version != 1u) {
        throw std::runtime_error("Unsupported NSRM version");
    }
    const std::uint32_t hdr_n_lat = lsrb_read_u32_le(buf.data() + 0x08);
    const std::uint32_t hdr_n_lon = lsrb_read_u32_le(buf.data() + 0x0C);
    const double lat_min = lsrb_read_f64_le(buf.data() + 0x10);
    const double lat_max = lsrb_read_f64_le(buf.data() + 0x18);
    const double lon_min = lsrb_read_f64_le(buf.data() + 0x20);
    const double lon_max = lsrb_read_f64_le(buf.data() + 0x28);
    const float elev_scale = lsrb_read_f32_le(buf.data() + 0x30);
    const std::uint32_t elev_offset = lsrb_read_u32_le(buf.data() + 0x34);
    const std::uint32_t water_offset = lsrb_read_u32_le(buf.data() + 0x38);
    const std::uint32_t water_len = lsrb_read_u32_le(buf.data() + 0x3C);

    const std::size_t n_cells = static_cast<std::size_t>(hdr_n_lat) * static_cast<std::size_t>(hdr_n_lon);
    const std::size_t elev_bytes = n_cells * 2u;
    if (static_cast<std::size_t>(elev_offset) + elev_bytes > buf.size()) {
        throw std::runtime_error("NSRM elevation payload truncated");
    }
    std::vector<float> elev_grid(n_cells);
    const std::uint8_t* ep = buf.data() + elev_offset;
    for (std::size_t k = 0; k < n_cells; ++k) {
        const std::int16_t q = lsrb_read_i16_le(ep + k * 2u);
        elev_grid[k] = static_cast<float>(q) * elev_scale;
    }

    std::vector<std::uint8_t> water_bits;
    if (water_len > 0u) {
        if (static_cast<std::size_t>(water_offset) + static_cast<std::size_t>(water_len) > buf.size()) {
            throw std::runtime_error("NSRM water mask truncated");
        }
        water_bits.assign(
            buf.begin() + static_cast<std::ptrdiff_t>(water_offset),
            buf.begin() + static_cast<std::ptrdiff_t>(water_offset) +
                static_cast<std::ptrdiff_t>(water_len));
    }

    std::vector<EmergencyField> fields =
        fields_path.empty() ? default_emergency_fields() : load_emergency_fields(fields_path);

    return TerrainGrid(
        lat_min, lat_max, lon_min, lon_max,
        static_cast<std::size_t>(hdr_n_lat), static_cast<std::size_t>(hdr_n_lon),
        std::move(elev_grid), std::move(fields), std::move(water_bits));
}

double TerrainGrid::elevation_ft(double lat_deg, double lon_deg) const noexcept {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || n_lat_ < 2 || n_lon_ < 2) {
        return 0.0;
    }
    double u = (lat_deg - lat_min_deg_) / dlat_;
    double v = (lon_deg - lon_min_deg_) / dlon_;
    if (!std::isfinite(u) || !std::isfinite(v)) {
        return 0.0;
    }
    u = std::clamp(u, 0.0, static_cast<double>(n_lat_ - 1));
    v = std::clamp(v, 0.0, static_cast<double>(n_lon_ - 1));

    const auto i0 = static_cast<std::size_t>(std::floor(u));
    const auto j0 = static_cast<std::size_t>(std::floor(v));
    const std::size_t i1 = std::min(n_lat_ - 1, i0 + 1);
    const std::size_t j1 = std::min(n_lon_ - 1, j0 + 1);
    const double fu = u - static_cast<double>(i0);
    const double fv = v - static_cast<double>(j0);

    const double z00 = static_cast<double>(elev_ft_grid_[i0 * n_lon_ + j0]);
    const double z01 = static_cast<double>(elev_ft_grid_[i0 * n_lon_ + j1]);
    const double z10 = static_cast<double>(elev_ft_grid_[i1 * n_lon_ + j0]);
    const double z11 = static_cast<double>(elev_ft_grid_[i1 * n_lon_ + j1]);
    return z00 * (1.0 - fu) * (1.0 - fv) +
           z01 * (1.0 - fu) * fv +
           z10 * fu * (1.0 - fv) +
           z11 * fu * fv;
}

bool TerrainGrid::is_water_cell(std::size_t i, std::size_t j) const noexcept {
    if (i >= n_lat_ || j >= n_lon_) {
        return false;
    }
    const std::size_t bit_idx = i * n_lon_ + j;
    const std::size_t byte_idx = bit_idx >> 3u;
    if (byte_idx >= water_mask_bits_.size()) {
        return false;
    }
    const std::uint8_t mask = static_cast<std::uint8_t>(0x80u >> (bit_idx & 7u));
    return (water_mask_bits_[byte_idx] & mask) != 0u;
}

bool TerrainGrid::is_water(double lat_deg, double lon_deg) const noexcept {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || n_lat_ < 2 || n_lon_ < 2) {
        return false;
    }
    if (!water_mask_bits_.empty()) {
        double u = (lat_deg - lat_min_deg_) / dlat_;
        double v = (lon_deg - lon_min_deg_) / dlon_;
        if (!std::isfinite(u) || !std::isfinite(v)) {
            return false;
        }
        u = std::clamp(u, 0.0, static_cast<double>(n_lat_ - 1));
        v = std::clamp(v, 0.0, static_cast<double>(n_lon_ - 1));
        const auto i = static_cast<std::size_t>(std::lround(u));
        const auto j = static_cast<std::size_t>(std::lround(v));
        return is_water_cell(i, j);
    }
    return elevation_ft(lat_deg, lon_deg) <= 0.5;
}

std::pair<double, double> TerrainGrid::gradient_en(
    double lat_deg, double lon_deg, double span_m) const noexcept {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(span_m)) {
        return {0.0, 0.0};
    }
    const double span = std::max(50.0, span_m);
    constexpr double m_per_deg_lat = 110992.0;
    const double cos_lat = std::max(0.2, std::cos(lat_deg * DEG_TO_RAD));
    const double m_per_deg_lon = 111320.0 * cos_lat;
    const double delta_lat = span / m_per_deg_lat;
    const double delta_lon = span / m_per_deg_lon;
    const double z_e = elevation_ft(lat_deg, lon_deg + delta_lon);
    const double z_w = elevation_ft(lat_deg, lon_deg - delta_lon);
    const double z_n = elevation_ft(lat_deg + delta_lat, lon_deg);
    const double z_s = elevation_ft(lat_deg - delta_lat, lon_deg);
    const double inv_2span = M_PER_FT / (2.0 * span);
    return {(z_e - z_w) * inv_2span, (z_n - z_s) * inv_2span};
}

double TerrainGrid::slope_deg(double lat_deg, double lon_deg) const noexcept {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg)) {
        return 0.0;
    }
    const double z_n = elevation_ft(lat_deg + dlat_, lon_deg);
    const double z_s = elevation_ft(lat_deg - dlat_, lon_deg);
    const double z_e = elevation_ft(lat_deg, lon_deg + dlon_);
    const double z_w = elevation_ft(lat_deg, lon_deg - dlon_);
    const double dy_m = std::max(1.0, 2.0 * dlat_ * 110992.0);
    const double dx_m = std::max(
        1.0, 2.0 * dlon_ * 111320.0 * std::max(0.2, std::cos(lat_deg * DEG_TO_RAD)));
    const double dz_dn = ((z_n - z_s) * M_PER_FT) / dy_m;
    const double dz_de = ((z_e - z_w) * M_PER_FT) / dx_m;
    return std::atan(std::hypot(dz_dn, dz_de)) * RAD_TO_DEG;
}

std::pair<double, double> TerrainGrid::raycast_ridge_clearance_ft(
    double lat1,
    double lon1,
    double alt1_ft,
    double lat2,
    double lon2,
    double alt2_ft,
    double step_m,
    double clearance_pad_ft,
    const ObstacleCatalog* obstacle_catalog) const {
    if (!std::isfinite(lat1) || !std::isfinite(lon1) || !std::isfinite(alt1_ft) ||
        !std::isfinite(lat2) || !std::isfinite(lon2) || !std::isfinite(alt2_ft) ||
        !std::isfinite(step_m) || !std::isfinite(clearance_pad_ft)) {
        return {0.0, 0.0};
    }
    const double dist_m = distance_m(lat1, lon1, lat2, lon2);
    if (dist_m < 1.0) {
        const double z = elevation_ft(lat1, lon1);
        const double clr = alt1_ft - z;
        return {clr, (clr < 0.0) ? 0.0 : dist_m};
    }

    const int n_steps = std::max(2, static_cast<int>(std::ceil(dist_m / std::max(25.0, step_m))));
    double min_clr = std::numeric_limits<double>::infinity();
    double first_impact_m = dist_m;
    bool found_neg = false;

    for (int k = 1; k < n_steps; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(n_steps);
        const double la = lat1 + t * (lat2 - lat1);
        const double lo = lon1 + t * (lon2 - lon1);
        const double ray_alt = alt1_ft + t * (alt2_ft - alt1_ft);
        const double terr_alt = elevation_ft(la, lo);
        const double rem_m = (1.0 - t) * dist_m;
        const double pad = clearance_pad_ft * std::clamp(rem_m / 400.0, 0.0, 1.0);
        const double clr = ray_alt - (terr_alt + pad);
        if (clr < min_clr) {
            min_clr = clr;
        }
        if (!found_neg && clr < 0.0) {
            found_neg = true;
            first_impact_m = t * dist_m;
        }
    }

    const ObstacleCatalog* cat = (obstacle_catalog != nullptr) ? obstacle_catalog : obstacle_catalog_;
    if (cat != nullptr && !cat->empty()) {
        const auto hits = cat->obstacles_along_segment(lat1, lon1, lat2, lon2, 45.0);
        for (const auto& [obs, along_m] : hits) {
            if (along_m <= 40.0 || along_m >= dist_m - 60.0) {
                continue;
            }
            const double t_obs = along_m / dist_m;
            const double ray_alt_obs = alt1_ft + t_obs * (alt2_ft - alt1_ft);
            const double rem_obs_m = dist_m - along_m;
            const double pad_obs = clearance_pad_ft * std::clamp(rem_obs_m / 400.0, 0.0, 1.0);
            const double obs_clr = ray_alt_obs - (obs->top_msl_ft() + pad_obs);
            if (obs_clr < min_clr) {
                min_clr = obs_clr;
            }
            if (obs_clr < 0.0 && along_m < first_impact_m) {
                first_impact_m = along_m;
            }
        }
    }

    return {min_clr, first_impact_m};
}

double TerrainGrid::raycast_glide_impact_m(
    double lat_deg,
    double lon_deg,
    double start_alt_msl_ft,
    double azimuth_true_deg,
    double eff_ld,
    double max_dist_m,
    double step_m,
    const ObstacleCatalog* obstacle_catalog) const {
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) || !std::isfinite(start_alt_msl_ft) ||
        !std::isfinite(azimuth_true_deg) || !std::isfinite(eff_ld) ||
        !std::isfinite(max_dist_m) || !std::isfinite(step_m)) {
        return 0.0;
    }
    const double ld = std::max(0.5, eff_ld);
    const double start_terr = elevation_ft(lat_deg, lon_deg);
    if (start_alt_msl_ft <= start_terr) {
        return 0.0;
    }

    const double sea_level_range_m = std::max(120.0, ((start_alt_msl_ft + 50.0) * M_PER_FT) * ld);
    const double search_m = std::min(max_dist_m, sea_level_range_m);
    const int n_steps = std::max(2, static_cast<int>(std::ceil(search_m / std::max(50.0, step_m))));

    const auto u = heading_to_unit_en(azimuth_true_deg);
    constexpr double m_per_deg_lat = 110992.0;
    const double m_per_deg_lon = 111320.0 * std::max(0.2, std::cos(lat_deg * DEG_TO_RAD));

    double impact_m = search_m;
    double prev_clr = std::max(0.0, start_alt_msl_ft - start_terr);
    double prev_dist = 0.0;
    for (int k = 1; k <= n_steps; ++k) {
        const double dist = search_m * (static_cast<double>(k) / static_cast<double>(n_steps));
        const double la = lat_deg + (dist * u.north_m) / m_per_deg_lat;
        const double lo = lon_deg + (dist * u.east_m) / m_per_deg_lon;
        const double ray_alt = start_alt_msl_ft - (dist * FT_PER_M) / ld;
        const double clr = ray_alt - elevation_ft(la, lo);
        if (clr <= 0.0) {
            const double frac = std::clamp(prev_clr / std::max(1e-6, prev_clr - clr), 0.0, 1.0);
            impact_m = prev_dist + frac * (dist - prev_dist);
            break;
        }
        prev_clr = clr;
        prev_dist = dist;
    }

    const ObstacleCatalog* cat = (obstacle_catalog != nullptr) ? obstacle_catalog : obstacle_catalog_;
    if (cat != nullptr && !cat->empty() && impact_m > 50.0) {
        const LatLon end_ll = enu_to_latlon(impact_m * u.east_m, impact_m * u.north_m, lat_deg, lon_deg);
        const auto hits = cat->obstacles_along_segment(
            lat_deg, lon_deg, end_ll.lat_deg, end_ll.lon_deg, 45.0);
        for (const auto& [obs, along_m] : hits) {
            if (along_m <= 30.0 || along_m >= impact_m) {
                continue;
            }
            const double ray_alt = start_alt_msl_ft - (along_m * FT_PER_M) / ld;
            if (ray_alt <= obs->top_msl_ft()) {
                impact_m = std::min(impact_m, along_m);
            }
        }
    }

    return std::max(0.0, impact_m);
}

std::array<double, 36> TerrainGrid::raycast_glide_ring_m(
    double lat_deg,
    double lon_deg,
    const std::array<double, 36>& start_alts_msl_ft,
    const std::array<double, 36>& eff_lds,
    double max_dist_m,
    double step_m,
    const ObstacleCatalog* obstacle_catalog) const {
    std::array<double, 36> impacts{};
    if (!std::isfinite(lat_deg) || !std::isfinite(lon_deg) ||
        !std::isfinite(max_dist_m) || !std::isfinite(step_m)) {
        return impacts;
    }
    const double start_terr = elevation_ft(lat_deg, lon_deg);
    const auto& ue_arr = ring_ue_arr();
    const auto& un_arr = ring_un_arr();
    const double inv_lat = 1.0 / 110992.0;
    const double inv_lon = 1.0 / (111320.0 * std::max(0.2, std::cos(lat_deg * DEG_TO_RAD)));
    const ObstacleCatalog* cat = (obstacle_catalog != nullptr) ? obstacle_catalog : obstacle_catalog_;

    std::array<double, 36> search_m{};
    double max_search = 0.0;
    bool any_valid = false;
    for (std::size_t r = 0; r < 36; ++r) {
        if (!std::isfinite(start_alts_msl_ft[r]) || !std::isfinite(eff_lds[r]) ||
            start_alts_msl_ft[r] <= start_terr) {
            search_m[r] = 0.0;
            impacts[r] = 0.0;
            continue;
        }
        any_valid = true;
        const double ld = std::max(0.5, eff_lds[r]);
        const double sea_range = std::max(120.0, ((start_alts_msl_ft[r] + 50.0) * M_PER_FT) * ld);
        search_m[r] = std::min(max_dist_m, sea_range);
        if (search_m[r] > max_search) {
            max_search = search_m[r];
        }
    }
    if (!any_valid) {
        return impacts;
    }

    const int n_steps = std::max(2, static_cast<int>(std::ceil(max_search / std::max(50.0, step_m))));
    for (std::size_t r = 0; r < 36; ++r) {
        if (search_m[r] <= 0.0) {
            continue;
        }
        const double ld = std::max(0.5, eff_lds[r]);
        const double s_alt = start_alts_msl_ft[r];
        const double sm = search_m[r];
        double imp = sm;
        double prev_clr = std::max(0.0, s_alt - start_terr);
        double prev_d = 0.0;
        for (int k = 1; k <= n_steps; ++k) {
            const double d = sm * (static_cast<double>(k) / static_cast<double>(n_steps));
            const double la = lat_deg + (d * un_arr[r]) * inv_lat;
            const double lo = lon_deg + (d * ue_arr[r]) * inv_lon;
            const double ray_alt = s_alt - (d * FT_PER_M) / ld;
            const double clr = ray_alt - elevation_ft(la, lo);
            if (clr <= 0.0) {
                const double frac = std::clamp(prev_clr / std::max(1e-6, prev_clr - clr), 0.0, 1.0);
                imp = prev_d + frac * (d - prev_d);
                break;
            }
            prev_clr = clr;
            prev_d = d;
        }

        if (cat != nullptr && !cat->empty() && imp > 50.0) {
            const double end_lat = lat_deg + (imp * un_arr[r]) * inv_lat;
            const double end_lon = lon_deg + (imp * ue_arr[r]) * inv_lon;
            const auto hits = cat->obstacles_along_segment(lat_deg, lon_deg, end_lat, end_lon, 45.0);
            const double inv_ld_ft = FT_PER_M / ld;
            for (const auto& [obs, along_m] : hits) {
                if (along_m <= 30.0 || along_m >= imp) {
                    continue;
                }
                if (s_alt - along_m * inv_ld_ft <= obs->top_msl_ft()) {
                    imp = along_m;
                }
            }
        }
        impacts[r] = std::max(0.0, imp);
    }
    return impacts;
}

double TerrainGrid::max_elevation_along_segment_ft(
    double lat1_deg,
    double lon1_deg,
    double lat2_deg,
    double lon2_deg,
    int samples,
    double corridor_half_width_deg,
    const ObstacleCatalog* obstacle_catalog) const {
    const double seg_dist_m = distance_m(lat1_deg, lon1_deg, lat2_deg, lon2_deg);
    const int n = std::max({2, samples, static_cast<int>(std::ceil(seg_dist_m / 1200.0))});
    const double delta_lat = lat2_deg - lat1_deg;
    const double delta_lon = lon2_deg - lon1_deg;
    const double seg_len = std::hypot(delta_lat, delta_lon);
    double plat = 0.0;
    double plon = 0.0;
    if (seg_len > 1e-6) {
        plat = -delta_lon / seg_len * corridor_half_width_deg;
        plon = delta_lat / seg_len * corridor_half_width_deg;
    }

    double max_elev = -std::numeric_limits<double>::infinity();
    constexpr std::array<double, 5> kOffsets = {-1.0, -0.5, 0.0, 0.5, 1.0};
    for (int k = 0; k <= n; ++k) {
        const double t = static_cast<double>(k) / static_cast<double>(n);
        const double bla = lat1_deg + t * delta_lat;
        const double blo = lon1_deg + t * delta_lon;
        for (double s : kOffsets) {
            const double z = elevation_ft(bla + s * plat, blo + s * plon);
            if (z > max_elev) {
                max_elev = z;
            }
        }
    }

    const ObstacleCatalog* cat = (obstacle_catalog != nullptr) ? obstacle_catalog : obstacle_catalog_;
    if (cat != nullptr && !cat->empty()) {
        const double corridor_m = std::max(600.0, corridor_half_width_deg * 111000.0);
        for (const auto& [obs, _along] :
             cat->obstacles_along_segment(lat1_deg, lon1_deg, lat2_deg, lon2_deg, corridor_m)) {
            if (obs->top_msl_ft() > max_elev) {
                max_elev = obs->top_msl_ft();
            }
        }
    }

    return std::isfinite(max_elev) ? max_elev : 0.0;
}

std::vector<std::pair<const EmergencyField*, double>> TerrainGrid::nearby_emergency_fields(
    double lat_deg, double lon_deg, double radius_m) const {
    std::vector<std::pair<const EmergencyField*, double>> out;
    for (const auto& ef : emergency_fields_) {
        const double d = distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg);
        if (d <= radius_m) {
            out.emplace_back(&ef, d);
        }
    }
    std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) {
        return a.second < b.second;
    });
    return out;
}

std::size_t TerrainGrid::water_cell_count() const noexcept {
    std::size_t count = 0;
    for (std::size_t i = 0; i < n_lat_; ++i) {
        for (std::size_t j = 0; j < n_lon_; ++j) {
            if (is_water_cell(i, j)) {
                ++count;
            }
        }
    }
    return count;
}

float TerrainGrid::min_elevation_ft() const noexcept {
    if (elev_ft_grid_.empty()) return 0.0f;
    return *std::min_element(elev_ft_grid_.begin(), elev_ft_grid_.end());
}

float TerrainGrid::max_elevation_ft() const noexcept {
    if (elev_ft_grid_.empty()) return 0.0f;
    return *std::max_element(elev_ft_grid_.begin(), elev_ft_grid_.end());
}

TerrainGrid build_norcal_terrain_grid(const std::vector<std::array<double, 3>>& airport_flattening) {
    constexpr double lat_min = 36.2;
    constexpr double lat_max = 39.8;
    constexpr double lon_min = -123.3;
    constexpr double lon_max = -119.5;
    constexpr std::size_t n_lat = 181;
    constexpr std::size_t n_lon = 191;

    const std::size_t n_cells = n_lat * n_lon;
    std::vector<double> elev(n_cells, 0.0);
    std::vector<std::uint8_t> water((n_cells + 7u) / 8u, 0u);

    auto set_water = [&](std::size_t i, std::size_t j, bool w) {
        const std::size_t idx = i * n_lon + j;
        const std::size_t b = idx >> 3u;
        const std::uint8_t mask = static_cast<std::uint8_t>(0x80u >> (idx & 7u));
        if (w) {
            water[b] |= mask;
        } else {
            water[b] &= static_cast<std::uint8_t>(~mask);
        }
    };

    auto interp_coast = [](double lat) -> double {
        static constexpr std::array<double, 11> kLats = {
            36.2, 36.60, 36.85, 37.00, 37.25, 37.51, 37.78, 38.10, 38.60, 39.20, 39.80};
        static constexpr std::array<double, 11> kLons = {
            -121.88, -121.92, -121.82, -122.05, -122.41, -122.52, -122.51, -122.98, -123.35, -123.70, -123.85};
        if (lat <= kLats.front()) return kLons.front();
        if (lat >= kLats.back()) return kLons.back();
        for (std::size_t k = 0; k + 1 < kLats.size(); ++k) {
            if (lat <= kLats[k + 1]) {
                const double t = (lat - kLats[k]) / (kLats[k + 1] - kLats[k]);
                return kLons[k] + t * (kLons[k + 1] - kLons[k]);
            }
        }
        return kLons.back();
    };

    auto gauss_peak = [](double lat, double lon, double lat0, double lon0,
                         double s_lat, double s_lon, double amp) -> double {
        const double dla = (lat - lat0) / s_lat;
        const double dlo = (lon - lon0) / s_lon;
        return amp * std::exp(-0.5 * (dla * dla + dlo * dlo));
    };

    auto ridge = [](double lat, double lon, double lat1, double lon1,
                    double lat2, double lon2, double width_deg, double amp) -> double {
        const double dlat = lat2 - lat1;
        const double dlon = lon2 - lon1;
        const double seg2 = dlat * dlat + dlon * dlon;
        const double t = std::clamp(((lat - lat1) * dlat + (lon - lon1) * dlon) / std::max(1e-9, seg2), 0.0, 1.0);
        const double pla = lat1 + t * dlat;
        const double plo = lon1 + t * dlon;
        const double dist2 = (lat - pla) * (lat - pla) + (lon - plo) * (lon - plo);
        return amp * std::exp(-0.5 * dist2 / (width_deg * width_deg));
    };

    const auto& ef_list = default_emergency_fields();
    static constexpr std::array<std::array<double, 3>, 25> kDefaultPads = {{
        {37.4611, -122.1150, 4.0},     {37.5119, -122.2495, 5.0},
        {37.5134, -122.5012, 66.0},    {37.6188, -122.3754, 13.0},
        {36.5870, -121.8430, 257.0},   {37.3626, -121.9290, 62.0},
        {37.3329, -121.8198, 135.0},   {36.9357, -121.7896, 163.0},
        {36.9530, -121.4622, 153.0},   {37.7213, -122.2207, 9.0},
        {37.6592, -122.1217, 52.0},    {37.9897, -122.0569, 26.0},
        {37.6934, -121.8204, 400.0},   {38.1436, -122.5567, 2.0},
        {38.2132, -122.2807, 36.0},    {38.5090, -122.8129, 129.0},
        {38.5125, -121.4935, 24.0},    {37.8942, -121.2383, 33.0},
        {37.6258, -120.9544, 99.0},    {38.0304, -120.4146, 2121.0},
        {38.7242, -120.7533, 2585.0},  {39.2240, -121.0031, 3152.0},
        {38.8939, -119.9953, 6268.0},  {39.3201, -120.1396, 5904.0},
        {39.4991, -119.7681, 4415.0},
    }};

    for (std::size_t i = 0; i < n_lat; ++i) {
        const double lat = lat_min + (lat_max - lat_min) * (static_cast<double>(i) / static_cast<double>(n_lat - 1));
        const double coast_lon = interp_coast(lat);
        for (std::size_t j = 0; j < n_lon; ++j) {
            const double lon = lon_min + (lon_max - lon_min) * (static_cast<double>(j) / static_cast<double>(n_lon - 1));
            const double inland = std::clamp((lon - coast_lon) / 0.04, 0.0, 1.0);
            double z = inland * 120.0;

            z += ridge(lat, lon, 37.58, -122.41, 37.12, -121.92, 0.055, 2350.0);
            z += gauss_peak(lat, lon, 37.39, -122.28, 0.05, 0.04, 480.0);
            z += gauss_peak(lat, lon, 37.11, -121.84, 0.08, 0.07, 1550.0);

            z += ridge(lat, lon, 37.90, -122.20, 37.30, -121.65, 0.085, 1650.0);
            z += gauss_peak(lat, lon, 37.8816, -121.9142, 0.06, 0.06, 3550.0);
            z += gauss_peak(lat, lon, 37.34, -121.64, 0.09, 0.09, 2650.0);
            z += ridge(lat, lon, 37.58, -121.62, 36.80, -121.20, 0.14, 1850.0);
            z += ridge(lat, lon, 38.80, -122.65, 38.00, -122.55, 0.10, 1450.0);

            z += ridge(lat, lon, 36.50, -121.88, 36.30, -121.45, 0.09, 2400.0);

            const double sierra_ramp = std::pow(std::clamp((lon - (-121.15)) / 1.05, 0.0, 1.0), 1.45);
            z += sierra_ramp * 7800.0;
            z += ridge(lat, lon, 39.40, -120.22, 38.45, -119.95, 0.11, 2600.0);
            z += ridge(lat, lon, 39.35, -119.86, 38.65, -119.82, 0.08, 2200.0);

            const double bay_mask = std::max(
                ridge(lat, lon, 37.85, -122.37, 37.45, -122.07, 0.055, 1.0),
                ridge(lat, lon, 38.08, -122.40, 38.06, -122.00, 0.045, 1.0));
            z *= 1.0 - std::clamp(bay_mask * 1.45, 0.0, 1.0);
            if (bay_mask >= 0.70) z = 0.0;

            const double lv_valley = gauss_peak(lat, lon, 37.69, -121.82, 0.045, 0.075, 1.0);
            z = z * (1.0 - 0.88 * lv_valley) + 400.0 * (0.88 * lv_valley);

            const double sc_valley = ridge(lat, lon, 37.44, -122.04, 37.22, -121.78, 0.055, 0.92);
            z = z * (1.0 - sc_valley) + 85.0 * sc_valley;

            const double cv_floor = ridge(lat, lon, 39.10, -121.55, 37.40, -121.10, 0.22, 0.90);
            z = z * (1.0 - cv_floor) + 35.0 * cv_floor;

            const double reno_basin = gauss_peak(lat, lon, 39.50, -119.77, 0.09, 0.09, 1.0);
            z = z * (1.0 - 0.94 * reno_basin) + 4415.0 * (0.94 * reno_basin);

            const double tahoe_basin = gauss_peak(lat, lon, 39.09, -120.04, 0.14, 0.095, 1.0);
            z = z * (1.0 - 0.97 * tahoe_basin) + 6225.0 * (0.97 * tahoe_basin);
            const double ktvl_valley = gauss_peak(lat, lon, 38.8939, -119.9953, 0.042, 0.042, 1.0);
            z = z * (1.0 - 0.98 * ktvl_valley) + 6268.0 * (0.98 * ktvl_valley);

            z = std::max(0.0, z * inland);

            bool is_w = (lon < coast_lon) || (z <= 0.5 && lon <= -121.88);
            const double tahoe_e = ((lat - 39.095) / 0.135) * ((lat - 39.095) / 0.135) +
                                   ((lon - (-120.040)) / 0.078) * ((lon - (-120.040)) / 0.078);
            if (tahoe_e <= 1.0) {
                is_w = true;
                z = 6225.0;
            }

            for (const auto& ef : ef_list) {
                const double dist_deg = std::hypot(
                    lat - ef.lat_deg, (lon - ef.lon_deg) * std::cos(ef.lat_deg * DEG_TO_RAD));
                double blend = 0.0;
                if (dist_deg <= 0.016) {
                    blend = 1.0;
                } else if (dist_deg < 0.036) {
                    blend = 0.5 * (1.0 + std::cos(PI * (dist_deg - 0.016) / (0.036 - 0.016)));
                }
                z = z * (1.0 - blend) + ef.elevation_ft * blend;
                if (dist_deg <= 0.014) is_w = false;
            }

            const auto apply_pad = [&](double ap_lat, double ap_lon, double ap_elev) {
                const double dist_deg = std::hypot(
                    lat - ap_lat, (lon - ap_lon) * std::cos(ap_lat * DEG_TO_RAD));
                double blend = 0.0;
                if (dist_deg <= 0.025) {
                    blend = 1.0;
                } else if (dist_deg < 0.048) {
                    blend = 0.5 * (1.0 + std::cos(PI * (dist_deg - 0.025) / (0.048 - 0.025)));
                }
                z = z * (1.0 - blend) + ap_elev * blend;
                if (dist_deg <= 0.022) is_w = false;
            };
            if (!airport_flattening.empty()) {
                for (const auto& p : airport_flattening) {
                    apply_pad(p[0], p[1], p[2]);
                }
            } else {
                for (const auto& p : kDefaultPads) {
                    apply_pad(p[0], p[1], p[2]);
                }
            }

            elev[i * n_lon + j] = z;
            if (is_w) {
                set_water(i, j, true);
            }
        }
    }

    std::vector<float> elev_f32(n_cells);
    for (std::size_t k = 0; k < n_cells; ++k) {
        elev_f32[k] = static_cast<float>(elev[k]);
    }

    TerrainGrid grid(lat_min, lat_max, lon_min, lon_max, n_lat, n_lon, std::move(elev_f32), ef_list, std::move(water));
    std::vector<EmergencyField> synced;
    synced.reserve(ef_list.size());
    for (auto ef : ef_list) {
        ef.elevation_ft = std::round(grid.elevation_ft(ef.lat_deg, ef.lon_deg) * 10.0) / 10.0;
        synced.push_back(std::move(ef));
    }
    grid.set_emergency_fields(std::move(synced));
    return grid;
}

TerrainGrid load_norcal_terrain(const std::filesystem::path& data_dir) {
    std::filesystem::path terrain_dir = data_dir;
    if (std::filesystem::exists(data_dir / "terrain")) {
        terrain_dir = data_dir / "terrain";
    }
    const auto bin_path = terrain_dir / "norcal_srtm.bin";
    const auto fields_path = terrain_dir / "emergency_fields.json";
    if (std::filesystem::exists(bin_path)) {
        return TerrainGrid::load_nsrm(bin_path, fields_path);
    }
    return build_norcal_terrain_grid();
}

// ---------------------------------------------------------------------------
// 36-Azimuth Glide Ring & Emergency Site Scorer
// ---------------------------------------------------------------------------

double compute_effective_glide_ratio(
    double bearing_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double alt_msl_ft,
    double oat_c,
    const GlidePolarParams& polar) noexcept {
    if (!std::isfinite(bearing_true_deg)) bearing_true_deg = 0.0;
    if (!std::isfinite(wind_east_mps)) wind_east_mps = 0.0;
    if (!std::isfinite(wind_north_mps)) wind_north_mps = 0.0;
    if (!std::isfinite(alt_msl_ft)) alt_msl_ft = 1500.0;
    if (!std::isfinite(oat_c)) oat_c = 15.0;

    const double raw_ld = std::isfinite(polar.base_clean_ld)
        ? polar.base_clean_ld
        : leftseat::pilot::spec::BASE_CLEAN_LD;
    const double raw_ias = std::isfinite(polar.best_glide_ias_kt)
        ? polar.best_glide_ias_kt
        : leftseat::pilot::spec::BEST_GLIDE_IAS_KT;
    const double raw_flaps = std::isfinite(polar.flaps_deg) ? polar.flaps_deg : 0.0;

    const double clean_ld = std::clamp(raw_ld, 2.0, 25.0);
    const double glide_ias = std::clamp(raw_ias, 35.0, 180.0);
    const double f = std::clamp(raw_flaps, 0.0, 30.0);
    const double flap_factor = 1.0 - 0.25 * (f / 30.0);
    const double ld_still = std::max(4.5, clean_ld * flap_factor);

    const double h_ft = std::max(0.0, alt_msl_ft);
    const double sigma_isa = std::pow(std::max(0.45, 1.0 - 6.8756e-6 * h_ft), 4.256);
    const double t_isa_k = std::max(216.65, 288.15 - 0.0019812 * h_ft);
    const double t_oat_k = std::max(200.0, oat_c + 273.15);
    const double sigma = std::clamp(sigma_isa * (t_isa_k / t_oat_k), 0.40, 1.25);

    const double v_tas_mps = (glide_ias * KT_TO_MPS) / std::sqrt(sigma);
    const double v_sink_mps = v_tas_mps / ld_still;

    const auto u = heading_to_unit_en(bearing_true_deg);
    const double re = u.north_m;
    const double rn = -u.east_m;
    const double w_along = wind_east_mps * u.east_m + wind_north_mps * u.north_m;
    const double w_cross = wind_east_mps * re + wind_north_mps * rn;
    const double v_air_along = std::sqrt(std::max(4.0, v_tas_mps * v_tas_mps - w_cross * w_cross));
    const double v_ground = std::max(5.0, v_air_along + w_along);
    return std::max(0.8, v_ground / std::max(0.5, v_sink_mps));
}

double compute_effective_glide_ratio(
    double bearing_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double alt_msl_ft,
    double oat_c,
    double flaps_deg,
    double base_clean_ld,
    double best_glide_ias_kt) noexcept {
    return compute_effective_glide_ratio(
        bearing_true_deg,
        wind_east_mps,
        wind_north_mps,
        alt_msl_ft,
        oat_c,
        GlidePolarParams{base_clean_ld, best_glide_ias_kt, flaps_deg});
}

double compute_turn_altitude_loss_ft(
    double turn_angle_deg,
    double alt_msl_ft,
    double oat_c,
    double bank_deg,
    const GlidePolarParams& polar) noexcept {
    if (!std::isfinite(turn_angle_deg)) {
        return 0.0;
    }
    const double dpsi = std::abs(turn_angle_deg);
    if (dpsi < 4.0) {
        return 0.0;
    }

    if (!std::isfinite(alt_msl_ft)) alt_msl_ft = 1500.0;
    if (!std::isfinite(oat_c)) oat_c = 15.0;
    if (!std::isfinite(bank_deg)) bank_deg = 30.0;

    const double raw_ld = std::isfinite(polar.base_clean_ld)
        ? polar.base_clean_ld
        : leftseat::pilot::spec::BASE_CLEAN_LD;
    const double raw_ias = std::isfinite(polar.best_glide_ias_kt)
        ? polar.best_glide_ias_kt
        : leftseat::pilot::spec::BEST_GLIDE_IAS_KT;
    const double clean_ld = std::clamp(raw_ld, 2.0, 25.0);
    const double glide_ias = std::clamp(raw_ias, 35.0, 180.0);

    const double h_ft = std::max(0.0, alt_msl_ft);
    const double sigma_isa = std::pow(std::max(0.45, 1.0 - 6.8756e-6 * h_ft), 4.256);
    const double t_isa_k = std::max(216.65, 288.15 - 0.0019812 * h_ft);
    const double t_oat_k = std::max(200.0, oat_c + 273.15);
    const double sigma = std::clamp(sigma_isa * (t_isa_k / t_oat_k), 0.40, 1.25);

    const double v_tas_mps = (glide_ias * KT_TO_MPS) / std::sqrt(sigma);
    const double phi_rad = std::clamp(bank_deg, 15.0, 42.0) * DEG_TO_RAD;
    const double omega_rad_s = (G_MPS2 * std::tan(phi_rad)) / v_tas_mps;
    const double v_sink_level_fps = (v_tas_mps / clean_ld) * FT_PER_M;
    const double cos_phi = std::cos(phi_rad);
    const double v_sink_bank_fps = v_sink_level_fps / (cos_phi * std::sqrt(cos_phi));

    double eff_turn_deg = dpsi;
    double lag_s = leftseat::pilot::spec::FWD_ALIGN_LAG_S;
    if (dpsi >= leftseat::pilot::spec::TURNBACK_MIN_ANGLE_DEG) {
        eff_turn_deg = dpsi + leftseat::pilot::spec::TURNBACK_EXTRA_DEG;
        lag_s = leftseat::pilot::spec::TURNBACK_LAG_S;
    } else if (dpsi >= 45.0) {
        eff_turn_deg = dpsi + 10.0;
        lag_s = 1.8;
    }

    const double turn_time_s = (eff_turn_deg * DEG_TO_RAD) / std::max(0.03, omega_rad_s);
    return v_sink_bank_fps * turn_time_s + v_sink_level_fps * lag_s;
}

double compute_turn_altitude_loss_ft(
    double turn_angle_deg,
    double alt_msl_ft,
    double oat_c,
    double bank_deg,
    double best_glide_ias_kt,
    double base_clean_ld) noexcept {
    return compute_turn_altitude_loss_ft(
        turn_angle_deg,
        alt_msl_ft,
        oat_c,
        bank_deg,
        GlidePolarParams{base_clean_ld, best_glide_ias_kt, 0.0});
}

std::array<LatLon, 36> compute_glide_ring(
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double oat_c,
    double flaps_deg,
    bool prop_windmilling,
    double weight_scale_factor,
    bool airframe_icing_suspected,
    double base_seized_ld,
    double fallback_ground_elev_ft) {
    double eff_base_ld = prop_windmilling ? leftseat::pilot::spec::WINDMILL_LD : base_seized_ld;
    if (airframe_icing_suspected) {
        eff_base_ld *= leftseat::pilot::spec::ICING_LD_SCALE;
    }
    const double glide_ias_kt =
        leftseat::pilot::spec::BEST_GLIDE_IAS_KT * std::clamp(weight_scale_factor, 1.0, 1.15) +
        (airframe_icing_suspected ? leftseat::pilot::spec::ICING_GLIDE_IAS_PENALTY_KT : 0.0);

    const auto [m_per_deg_lat, m_per_deg_lon] = wgs84_deg_to_m_scales(lat_deg);
    const double inv_m_lat = 1.0 / m_per_deg_lat;
    const double inv_m_lon = 1.0 / m_per_deg_lon;
    const auto& ue_arr = ring_ue_arr();
    const auto& un_arr = ring_un_arr();

    std::array<LatLon, 36> ring{};
    if (terrain != nullptr) {
        std::array<double, 36> start_alts{};
        std::array<double, 36> eff_lds{};
        for (std::size_t idx = 0; idx < 36; ++idx) {
            const double az = static_cast<double>(idx) * RING_STEP_DEG;
            const double dpsi = std::abs(heading_diff_deg(az, heading_true_deg));
            const double t_loss = compute_turn_altitude_loss_ft(
                dpsi, alt_msl_ft, oat_c, 30.0, glide_ias_kt, eff_base_ld);
            start_alts[idx] = alt_msl_ft - t_loss;
            eff_lds[idx] = compute_effective_glide_ratio(
                az, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, flaps_deg, eff_base_ld, glide_ias_kt);
        }
        const auto r_arr = terrain->raycast_glide_ring_m(
            lat_deg, lon_deg, start_alts, eff_lds, 45000.0, 250.0, obstacles);
        for (std::size_t idx = 0; idx < 36; ++idx) {
            ring[idx] = {
                lat_deg + (r_arr[idx] * un_arr[idx]) * inv_m_lat,
                lon_deg + (r_arr[idx] * ue_arr[idx]) * inv_m_lon,
            };
        }
    } else {
        const double agl_ft = std::max(0.0, alt_msl_ft - fallback_ground_elev_ft);
        for (std::size_t idx = 0; idx < 36; ++idx) {
            const double az = static_cast<double>(idx) * RING_STEP_DEG;
            const double dpsi = std::abs(heading_diff_deg(az, heading_true_deg));
            const double t_loss = compute_turn_altitude_loss_ft(
                dpsi, alt_msl_ft, oat_c, 30.0, glide_ias_kt, eff_base_ld);
            const double ld_az = compute_effective_glide_ratio(
                az, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, flaps_deg, eff_base_ld, glide_ias_kt);
            const double h_rem_ft = std::max(0.0, agl_ft - t_loss);
            const double r_m = (h_rem_ft * M_PER_FT) * ld_az;
            ring[idx] = {
                lat_deg + (r_m * un_arr[idx]) * inv_m_lat,
                lon_deg + (r_m * ue_arr[idx]) * inv_m_lon,
            };
        }
    }
    return ring;
}

GlideSolution score_emergency_sites(
    const std::map<std::string, Airport>& airports,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double sim_time_s,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double oat_c,
    double flaps_deg,
    bool prop_windmilling,
    double weight_scale_factor,
    bool airframe_icing_suspected,
    double base_clean_ld) {
    const ObstacleCatalog* obs_cat =
        (obstacles != nullptr) ? obstacles : ((terrain != nullptr) ? terrain->obstacle_catalog() : nullptr);

    double eff_base_ld = prop_windmilling ? leftseat::pilot::spec::WINDMILL_LD : base_clean_ld;
    if (airframe_icing_suspected) {
        eff_base_ld *= leftseat::pilot::spec::ICING_LD_SCALE;
    }
    const double glide_ias_kt =
        leftseat::pilot::spec::BEST_GLIDE_IAS_KT * std::clamp(weight_scale_factor, 1.0, 1.15) +
        (airframe_icing_suspected ? leftseat::pilot::spec::ICING_GLIDE_IAS_PENALTY_KT : 0.0);

    double min_ap_elev = 0.0;
    if (!airports.empty()) {
        min_ap_elev = std::numeric_limits<double>::infinity();
        for (const auto& [_icao, ap] : airports) {
            min_ap_elev = std::min(min_ap_elev, ap.elevation_ft);
        }
    }
    const double local_terr_ft = (terrain != nullptr) ? terrain->elevation_ft(lat_deg, lon_deg) : min_ap_elev;
    const double agl_ft = std::max(0.0, alt_msl_ft - local_terr_ft);
    const bool low_efato_regime = agl_ft < GlideFootprintSolver::EFATO_LOW_AGL_FT;

    std::vector<GlideCandidate> evaluated;
    double best_turnback_margin = -9999.0;
    const auto scales = wgs84_deg_to_m_scales(lat_deg);
    const double m_per_deg_lat = scales.first;
    const double m_per_deg_lon = scales.second;

    auto eval_site = [&](
        const std::string& site_id,
        const std::string& name,
        const std::string& site_type,
        std::optional<std::string> airport_icao,
        std::optional<std::string> runway_end_id,
        double t_lat,
        double t_lon,
        double elev_ft,
        double site_hdg,
        double length_ft,
        double width_ft) {
        const double e_m = (t_lon - lon_deg) * m_per_deg_lon;
        const double n_m = (t_lat - lat_deg) * m_per_deg_lat;
        const double d2 = e_m * e_m + n_m * n_m;
        if (d2 > 2025000000.0) {
            return;
        }
        const double d_m = std::sqrt(d2);
        const double brg = (d_m > 5.0) ? wrap_360(std::atan2(e_m, n_m) * RAD_TO_DEG) : heading_true_deg;
        const double turn_deg = std::abs(heading_diff_deg(brg, heading_true_deg));
        const double site_hdg_diff = std::abs(heading_diff_deg(site_hdg, heading_true_deg));
        const double align_deg = std::abs(heading_diff_deg(site_hdg, brg));
        const bool is_turnback = (turn_deg >= leftseat::pilot::spec::TURNBACK_MIN_ANGLE_DEG) ||
                                 (site_hdg_diff >= leftseat::pilot::spec::TURNBACK_MIN_ANGLE_DEG);
        const double eff_turn_deg = is_turnback
            ? std::max(turn_deg, site_hdg_diff)
            : (turn_deg + ((d_m < 4000.0) ? (0.35 * align_deg) : (0.20 * align_deg)));

        const double turn_loss_ft = compute_turn_altitude_loss_ft(
            eff_turn_deg, alt_msl_ft, oat_c, 30.0, glide_ias_kt, eff_base_ld);
        const double eff_ld = compute_effective_glide_ratio(
            brg, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, 0.0, eff_base_ld, glide_ias_kt);
        const double glide_req_ft = (d_m * FT_PER_M) / eff_ld;
        const double h_avail_ft = alt_msl_ft - elev_ft;
        double margin_ft = h_avail_ft - turn_loss_ft - glide_req_ft;

        bool reachable = false;
        if (low_efato_regime && (is_turnback || turn_deg > 60.0 || site_hdg_diff > 60.0)) {
            reachable = false;
        } else if (is_turnback) {
            reachable = margin_ft >= GlideFootprintSolver::TURNBACK_RESERVE_FT;
        } else {
            reachable = margin_ft >= 0.0;
        }

        if (reachable && terrain != nullptr && d_m > 350.0) {
            const auto [min_clr_ft, _imp] = terrain->raycast_ridge_clearance_ft(
                lat_deg, lon_deg, alt_msl_ft - turn_loss_ft,
                t_lat, t_lon, elev_ft + 35.0,
                250.0, 50.0, obs_cat);
            if (min_clr_ft < 0.0) {
                reachable = false;
                margin_ft = std::min(margin_ft - std::abs(min_clr_ft), min_clr_ft);
            }
        }

        if (is_turnback && site_type == "RUNWAY") {
            best_turnback_margin = std::max(best_turnback_margin, margin_ft);
        }

        const auto u = heading_to_unit_en(site_hdg);
        const double headwind_mps = -(wind_east_mps * u.east_m + wind_north_mps * u.north_m);

        double score = 0.0;
        if (!reachable) {
            score = -10000.0 + margin_ft;
        } else {
            const double type_bonus =
                (site_type == "RUNWAY") ? 600.0 : ((site_type == "EMERGENCY_FIELD") ? 250.0 : 0.0);
            const double margin_score = std::min(500.0, margin_ft);
            const double len_score = std::min(220.0, length_ft * 0.05);
            const double align_penalty = 1.6 * turn_deg + 1.2 * align_deg;
            const double hw_bonus = 12.0 * headwind_mps;
            score = type_bonus + margin_score + len_score + hw_bonus - align_penalty;
        }

        evaluated.push_back(GlideCandidate{
            site_id, name, site_type, std::move(airport_icao), std::move(runway_end_id),
            t_lat, t_lon, elev_ft, site_hdg, length_ft, width_ft,
            d_m, brg, turn_deg, turn_loss_ft, eff_ld, margin_ft,
            reachable, is_turnback, score,
        });
    };

    for (const auto& [_icao, ap] : airports) {
        for (const auto& [_rid, rwy] : ap.runways) {
            for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
                eval_site(
                    ap.icao + "_RWY_" + thr->id,
                    ap.icao + " Runway " + thr->id,
                    "RUNWAY",
                    ap.icao,
                    thr->id,
                    thr->lat_deg,
                    thr->lon_deg,
                    thr->elevation_ft,
                    thr->heading_true_deg,
                    rwy.length_ft,
                    rwy.width_ft);
            }
        }
    }

    if (terrain != nullptr) {
        for (const auto& ef : terrain->emergency_fields()) {
            const double half_len_m = 0.35 * ef.length_ft * M_PER_FT;
            const std::array<std::pair<const char*, double>, 2> dirs = {{
                {"A", ef.heading_true_deg},
                {"B", wrap_360(ef.heading_true_deg + 180.0)},
            }};
            for (const auto& [suffix, hdg] : dirs) {
                const auto u = heading_to_unit_en(hdg);
                const LatLon entry = enu_to_latlon(
                    -half_len_m * u.east_m, -half_len_m * u.north_m, ef.lat_deg, ef.lon_deg);
                eval_site(
                    ef.id + "_" + suffix,
                    ef.name,
                    "EMERGENCY_FIELD",
                    std::nullopt,
                    std::nullopt,
                    entry.lat_deg,
                    entry.lon_deg,
                    ef.elevation_ft,
                    hdg,
                    ef.length_ft,
                    ef.width_ft);
            }
        }
    }

    GlideCandidate best_fwd_cand{};
    bool has_fwd_cand = false;
    for (double offset_deg : {0.0, -25.0, 25.0}) {
        const double fwd_hdg = wrap_360(heading_true_deg + offset_deg);
        const double fwd_ld = compute_effective_glide_ratio(
            fwd_hdg, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, 0.0, eff_base_ld, glide_ias_kt);
        const double fwd_dist_m = std::clamp((std::max(40.0, agl_ft) * M_PER_FT) * fwd_ld * 0.72, 120.0, 1800.0);
        const auto uf = heading_to_unit_en(fwd_hdg);
        const LatLon fwd_ll = enu_to_latlon(fwd_dist_m * uf.east_m, fwd_dist_m * uf.north_m, lat_deg, lon_deg);
        const double fwd_elev_ft = (terrain != nullptr) ? terrain->elevation_ft(fwd_ll.lat_deg, fwd_ll.lon_deg) : local_terr_ft;
        const double t_loss_f = compute_turn_altitude_loss_ft(
            std::abs(offset_deg), alt_msl_ft, oat_c, 20.0, glide_ias_kt, eff_base_ld);
        const bool fwd_is_water = (terrain != nullptr && terrain->is_water(fwd_ll.lat_deg, fwd_ll.lon_deg));
        const double raw_margin_ft = (alt_msl_ft - fwd_elev_ft) - t_loss_f - (fwd_dist_m * FT_PER_M) / fwd_ld;
        const double fwd_margin_ft = std::max(0.0, raw_margin_ft);
        const double water_penalty = fwd_is_water ? -180.0 : 0.0;
        const double fwd_score = 50.0 + std::min(180.0, raw_margin_ft) - 0.6 * std::abs(offset_deg) + water_penalty;

        GlideCandidate cand{
            "FORWARD_SECTOR", "Straight-Ahead Forced Landing Sector", "FORWARD_CORRIDOR",
            std::nullopt, std::nullopt,
            fwd_ll.lat_deg, fwd_ll.lon_deg, fwd_elev_ft, fwd_hdg,
            1800.0, 150.0, fwd_dist_m, fwd_hdg, std::abs(offset_deg), t_loss_f,
            fwd_ld, fwd_margin_ft, true, false, fwd_score,
        };
        if (!has_fwd_cand || cand.score > best_fwd_cand.score) {
            best_fwd_cand = std::move(cand);
            has_fwd_cand = true;
        }
    }

    if (terrain != nullptr && terrain->is_water(best_fwd_cand.lat_deg, best_fwd_cand.lon_deg)) {
        const double wind_spd_mps = std::hypot(wind_east_mps, wind_north_mps);
        const double wind_spd_kt = wind_spd_mps * MPS_TO_KT;
        const double wind_from_true_deg = (wind_spd_mps > 0.2)
            ? wrap_360(std::atan2(wind_east_mps, wind_north_mps) * RAD_TO_DEG + 180.0)
            : heading_true_deg;
        double ditch_hdg = (wind_spd_kt >= 6.0) ? wind_from_true_deg : best_fwd_cand.heading_true_deg;
        double ditch_ld = compute_effective_glide_ratio(
            ditch_hdg, wind_east_mps, wind_north_mps, alt_msl_ft, oat_c, 0.0, eff_base_ld, glide_ias_kt);
        double ditch_dist_m = std::clamp((std::max(40.0, agl_ft) * M_PER_FT) * ditch_ld * 0.72, 120.0, 1800.0);
        const auto ud = heading_to_unit_en(ditch_hdg);
        LatLon ditch_ll = enu_to_latlon(ditch_dist_m * ud.east_m, ditch_dist_m * ud.north_m, lat_deg, lon_deg);
        if (!terrain->is_water(ditch_ll.lat_deg, ditch_ll.lon_deg)) {
            ditch_hdg = best_fwd_cand.heading_true_deg;
            ditch_ld = best_fwd_cand.eff_ld;
            ditch_dist_m = best_fwd_cand.distance_m;
            ditch_ll = {best_fwd_cand.lat_deg, best_fwd_cand.lon_deg};
        }
        const double ditch_elev_ft = terrain->elevation_ft(ditch_ll.lat_deg, ditch_ll.lon_deg);
        const double ditch_turn_deg = std::abs(heading_diff_deg(ditch_hdg, heading_true_deg));
        const double t_loss_d = compute_turn_altitude_loss_ft(
            ditch_turn_deg, alt_msl_ft, oat_c, 25.0, glide_ias_kt, eff_base_ld);
        const double raw_margin_d = (alt_msl_ft - ditch_elev_ft) - t_loss_d - (ditch_dist_m * FT_PER_M) / ditch_ld;
        best_fwd_cand = GlideCandidate{
            "WATER_DITCHING",
            (ditch_elev_ft > 100.0) ? "Emergency Alpine Lake Ditching (Into Wind)"
                                    : "Emergency Water Ditching (Into Wind)",
            "WATER_DITCHING",
            std::nullopt, std::nullopt,
            ditch_ll.lat_deg, ditch_ll.lon_deg, ditch_elev_ft, ditch_hdg,
            1800.0, 150.0, ditch_dist_m, ditch_hdg, ditch_turn_deg, t_loss_d,
            ditch_ld, std::max(0.0, raw_margin_d), true, false, 50.0 + std::min(180.0, raw_margin_d),
        };
    }

    evaluated.push_back(best_fwd_cand);
    std::stable_sort(evaluated.begin(), evaluated.end(), [](const GlideCandidate& a, const GlideCandidate& b) {
        return a.score > b.score;
    });

    GlideCandidate best = evaluated.front();
    if (evaluated.size() > 8u) {
        evaluated.resize(8u);
    }

    const auto ring = compute_glide_ring(
        terrain, obs_cat, lat_deg, lon_deg, alt_msl_ft, heading_true_deg,
        wind_east_mps, wind_north_mps, oat_c, flaps_deg,
        prop_windmilling, weight_scale_factor, airframe_icing_suspected,
        base_clean_ld, min_ap_elev);

    const bool turnback_viable =
        (!low_efato_regime) && (best_turnback_margin >= GlideFootprintSolver::TURNBACK_RESERVE_FT);

    return GlideSolution{
        sim_time_s,
        std::move(best),
        std::move(evaluated),
        turnback_viable,
        (best_turnback_margin > -9000.0) ? best_turnback_margin : -999.0,
        ring,
    };
}

GlideFootprintSolver::GlideFootprintSolver(
    const std::map<std::string, Airport>* airports,
    const TerrainGrid* terrain,
    const ObstacleCatalog* obstacles,
    double base_clean_ld) noexcept
    : airports_(airports),
      terrain_(terrain),
      obstacles_(obstacles != nullptr ? obstacles : (terrain != nullptr ? terrain->obstacle_catalog() : nullptr)),
      base_clean_ld_(base_clean_ld) {}

void GlideFootprintSolver::reset() noexcept {
    last_solve_t_ = -1000.0;
    last_solution_.reset();
}

const GlideSolution& GlideFootprintSolver::maybe_update(
    double sim_time_s,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double oat_c,
    double flaps_deg,
    bool force,
    bool prop_windmilling,
    double weight_scale_factor,
    bool airframe_icing_suspected) {
    if (!force && last_solution_.has_value() && (sim_time_s - last_solve_t_) < UPDATE_INTERVAL_S) {
        return *last_solution_;
    }
    last_solve_t_ = sim_time_s;
    last_solution_ = solve(
        sim_time_s, lat_deg, lon_deg, alt_msl_ft, heading_true_deg,
        wind_east_mps, wind_north_mps, oat_c, flaps_deg,
        prop_windmilling, weight_scale_factor, airframe_icing_suspected);
    return *last_solution_;
}

GlideSolution GlideFootprintSolver::solve(
    double sim_time_s,
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    double wind_east_mps,
    double wind_north_mps,
    double oat_c,
    double flaps_deg,
    bool prop_windmilling,
    double weight_scale_factor,
    bool airframe_icing_suspected) const {
    static const std::map<std::string, Airport> kEmptyAirports;
    const auto& aps = (airports_ != nullptr) ? *airports_ : kEmptyAirports;
    return score_emergency_sites(
        aps, terrain_, obstacles_,
        sim_time_s, lat_deg, lon_deg, alt_msl_ft, heading_true_deg,
        wind_east_mps, wind_north_mps, oat_c, flaps_deg,
        prop_windmilling, weight_scale_factor, airframe_icing_suspected, base_clean_ld_);
}

}  // namespace leftseat::chart
