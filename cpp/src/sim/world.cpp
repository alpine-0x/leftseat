#include "leftseat/sim/world.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <mutex>

namespace leftseat::sim {

namespace {

std::filesystem::path resolve_data_dir(const std::filesystem::path& requested) {
    namespace fs = std::filesystem;
    if (!requested.empty() && fs::exists(requested / "airports" / "KPAO.json")) {
        return requested;
    }
    const std::array<fs::path, 5> candidates = {
        fs::path("data"),
        fs::path("../data"),
        fs::path("../../data"),
        fs::path("../../../data"),
        fs::path("/data"),
    };
    for (const auto& cand : candidates) {
        if (fs::exists(cand / "airports" / "KPAO.json")) {
            return cand;
        }
    }
    return requested.empty() ? fs::path("data") : requested;
}

std::string to_upper(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

const chart::ChartWorld& cached_norcal_chart_world(const std::filesystem::path& data_dir) {
    static std::mutex mu;
    static std::unordered_map<std::string, chart::ChartWorld> cache;
    const std::filesystem::path resolved = resolve_data_dir(data_dir);
    const std::string key = resolved.lexically_normal().string();
    std::lock_guard<std::mutex> lock(mu);
    auto it = cache.find(key);
    if (it == cache.end()) {
        it = cache.emplace(key, chart::ChartWorld::load_norcal(resolved)).first;
    }
    return it->second;
}

}  // namespace

WindModel::WindModel() : WindModel(0.0, 0.0, 0.0, 0.0, 0.0, 42) {}

// NOLINTBEGIN(bugprone-easily-swappable-parameters)
WindModel::WindModel(
    double wind_from_true_deg_in,
    double speed_kt_in,
    double gust_kt_in,
    double dir_var_deg_in,
    double vertical_gust_fps_in,
    std::uint64_t seed_in)
// NOLINTEND(bugprone-easily-swappable-parameters)
    : wind_from_true_deg(wind_from_true_deg_in),
      speed_kt(speed_kt_in),
      gust_kt(gust_kt_in),
      dir_var_deg(dir_var_deg_in),
      vertical_gust_fps(vertical_gust_fps_in),
      seed(seed_in) {
    std::mt19937_64 rng(seed);
    std::uniform_real_distribution<double> dist(0.0, 2.0 * chart::PI);
    for (double& p : phases) {
        p = dist(rng);
    }
}

WindSample WindModel::sample_ne_down_fps(
    double sim_time_s, double alt_agl_ft) const noexcept {
    if (speed_kt <= 1e-6 && gust_kt <= 1e-6 && vertical_gust_fps <= 1e-6) {
        return {};
    }
    const double g_wave =
        0.55 * std::sin(0.41 * sim_time_s + phases[0]) +
        0.30 * std::sin(0.89 * sim_time_s + phases[1]) +
        0.15 * std::sin(1.73 * sim_time_s + phases[2]);
    const double inst_speed_kt = std::max(0.0, speed_kt + gust_kt * g_wave);

    const double dir_wave =
        0.65 * std::sin(0.31 * sim_time_s + phases[3]) +
        0.35 * std::sin(0.77 * sim_time_s + phases[4]);
    const double inst_dir_deg = chart::wrap_360(wind_from_true_deg + dir_var_deg * dir_wave);

    const auto [vn_fps, ve_fps] = chart::wind_from_to_ne_fps(inst_dir_deg, inst_speed_kt);
    const double agl_scale = std::clamp((alt_agl_ft - 15.0) / 80.0, 0.0, 1.0);
    const double vd_fps =
        vertical_gust_fps * agl_scale * std::sin(1.13 * sim_time_s + phases[5]);
    return {vn_fps, ve_fps, vd_fps};
}

WindModel WindModel::calm() {
    return WindModel();
}

WindModel WindModel::crosswind_for_runway(
    double runway_heading_true_deg,
    double crosswind_kt,
    double gust_kt,
    bool from_right,
    double headwind_kt,
    double dir_var_deg,
    double vertical_gust_fps,
    std::uint64_t seed) {
    const double rel_rad = std::atan2(from_right ? crosswind_kt : -crosswind_kt, headwind_kt);
    const double wind_from_deg = chart::wrap_360(runway_heading_true_deg + rel_rad * chart::RAD_TO_DEG);
    const double total_spd = std::hypot(crosswind_kt, headwind_kt);
    return WindModel(
        wind_from_deg, total_spd, gust_kt, dir_var_deg, vertical_gust_fps, seed);
}

DrydenTurbulence::DrydenTurbulence(std::uint64_t seed) : rng_(seed) {}

void DrydenTurbulence::reset(std::optional<std::uint64_t> seed) {
    if (seed.has_value()) {
        rng_.seed(*seed);
    }
    u_ = 0.0;
    v_ = 0.0;
    w_ = 0.0;
    last_t_.reset();
}

WindSample DrydenTurbulence::sample(
    double sim_time_s, double intensity, double tas_kt, double alt_agl_ft) {
    if (intensity <= 1e-4) {
        u_ *= 0.9;
        v_ *= 0.9;
        w_ *= 0.9;
        last_t_ = sim_time_s;
        return {};
    }
    double dt = 1.0 / 60.0;
    if (last_t_.has_value() && sim_time_s > *last_t_) {
        dt = std::min(0.25, sim_time_s - *last_t_);
    }
    last_t_ = sim_time_s;

    const double h_ft = std::clamp(alt_agl_ft, 30.0, 2000.0);
    const double v_fps = std::max(50.0, tas_kt * chart::KT_TO_FPS);
    const double l_u = std::max(120.0, h_ft / std::pow(0.177 + 0.000823 * h_ft, 1.2));
    const double l_w = std::max(30.0, h_ft);

    const double sigma_h = 10.0 * std::clamp(intensity, 0.0, 1.0);
    const double agl_scale = std::clamp((alt_agl_ft - 12.0) / 70.0, 0.0, 1.0);
    const double sigma_w = 0.7 * sigma_h * agl_scale;

    const double tau_u = std::max(0.35, l_u / v_fps);
    const double tau_w = std::max(0.25, l_w / v_fps);
    const double a_u = std::exp(-dt / tau_u);
    const double a_w = std::exp(-dt / tau_w);
    const double noise_u = sigma_h * std::sqrt(std::max(0.0, 1.0 - a_u * a_u));
    const double noise_w = sigma_w * std::sqrt(std::max(0.0, 1.0 - a_w * a_w));

    u_ = a_u * u_ + noise_u * normal_(rng_);
    v_ = a_u * v_ + noise_u * normal_(rng_);
    w_ = a_w * w_ + noise_w * normal_(rng_);
    return {u_, v_, w_};
}

namespace {

int contam_slipperiness_rank(chart::SurfaceContamination c) noexcept {
    switch (c) {
        case chart::SurfaceContamination::DRY: return 0;
        case chart::SurfaceContamination::WET: return 1;
        case chart::SurfaceContamination::COMPACTED_SNOW: return 2;
        case chart::SurfaceContamination::DRY_SNOW: return 3;
        case chart::SurfaceContamination::STANDING_WATER: return 4;
        case chart::SurfaceContamination::SLUSH: return 5;
        case chart::SurfaceContamination::ICE: return 6;
        case chart::SurfaceContamination::WET_ICE: return 7;
    }
    return 0;
}

chart::SurfaceContamination worse_contamination(
    chart::SurfaceContamination a, chart::SurfaceContamination b) noexcept {
    return (contam_slipperiness_rank(b) > contam_slipperiness_rank(a)) ? b : a;
}

double synthesize_nexrad_dbz(PrecipType t, double rate_norm) noexcept {
    const double r = std::clamp(rate_norm, 0.0, 1.0);
    if (r <= 0.02 || t == PrecipType::NONE) {
        return 0.0;
    }
    switch (t) {
        case PrecipType::NONE: return 0.0;
        case PrecipType::DRIZZLE: return 12.0 + 10.0 * r;
        case PrecipType::RAIN: return 22.0 + 16.0 * r;
        case PrecipType::HEAVY_RAIN: return 38.0 + 12.0 * r;
        case PrecipType::SNOW: return 16.0 + 14.0 * r;
        case PrecipType::SLEET: return 24.0 + 14.0 * r;
        case PrecipType::FREEZING_RAIN: return 25.0 + 15.0 * r;
        case PrecipType::THUNDERSTORM_HAIL: return 48.0 + 16.0 * r;
    }
    return 0.0;
}

double precip_rate_mm_hr_for_type(PrecipType t, double rate_norm) noexcept {
    const double r = std::clamp(rate_norm, 0.0, 1.0);
    if (r <= 0.02 || t == PrecipType::NONE) {
        return 0.0;
    }
    switch (t) {
        case PrecipType::NONE: return 0.0;
        case PrecipType::DRIZZLE: return 1.5 * r;
        case PrecipType::RAIN: return 8.0 * r;
        case PrecipType::HEAVY_RAIN: return 35.0 * r;
        case PrecipType::SNOW: return 6.0 * r;
        case PrecipType::SLEET: return 7.0 * r;
        case PrecipType::FREEZING_RAIN: return 7.5 * r;
        case PrecipType::THUNDERSTORM_HAIL: return 48.0 * r;
    }
    return 0.0;
}

double hydrometeor_visibility_limit_sm(PrecipType t, double rate_norm) noexcept {
    const double r = std::clamp(rate_norm, 0.0, 1.0);
    if (r <= 0.02 || t == PrecipType::NONE) {
        return 100.0;
    }
    switch (t) {
        case PrecipType::NONE:
            return 100.0;
        case PrecipType::SNOW:
            return 0.35 + 3.50 * std::exp(-2.6 * r);
        case PrecipType::THUNDERSTORM_HAIL:
            return 0.60 + 5.00 * std::exp(-2.1 * r);
        case PrecipType::HEAVY_RAIN:
            return 0.85 + 5.80 * std::exp(-1.10 * r);
        case PrecipType::RAIN:
        case PrecipType::SLEET:
        case PrecipType::FREEZING_RAIN:
            return 1.20 + 6.50 * std::exp(-1.6 * r);
        case PrecipType::DRIZZLE:
            return 2.50 + 6.00 * std::exp(-1.1 * r);
    }
    return 100.0;
}

PrecipType classify_hydrometeor_phase(
    PrecipType raw_type,
    double rate_norm,
    double nexrad_dbz,
    bool convective_active,
    double oat_here_c,
    double oat_surface_c,
    double max_t_aloft_c,
    bool has_vertical_profile) noexcept {
    if (rate_norm <= 0.02) {
        return PrecipType::NONE;
    }
    if (convective_active && nexrad_dbz >= 45.0) {
        return (nexrad_dbz >= 52.0 || raw_type == PrecipType::THUNDERSTORM_HAIL)
                   ? PrecipType::THUNDERSTORM_HAIL
                   : PrecipType::HEAVY_RAIN;
    }
    if (has_vertical_profile && max_t_aloft_c > 1.0 && oat_here_c <= 0.0) {
        return (oat_here_c <= -5.5) ? PrecipType::SLEET : PrecipType::FREEZING_RAIN;
    }
    if (raw_type == PrecipType::FREEZING_RAIN && oat_here_c <= 0.5) {
        return PrecipType::FREEZING_RAIN;
    }
    if (raw_type == PrecipType::SLEET && oat_here_c <= 1.5) {
        return PrecipType::SLEET;
    }
    if (raw_type == PrecipType::SNOW && oat_here_c <= 2.0) {
        return PrecipType::SNOW;
    }
    if (std::max(oat_here_c, max_t_aloft_c) <= 0.5 && oat_surface_c <= 1.0) {
        return PrecipType::SNOW;
    }
    if (raw_type == PrecipType::THUNDERSTORM_HAIL) {
        return PrecipType::THUNDERSTORM_HAIL;
    }
    if (rate_norm >= 0.65 || raw_type == PrecipType::HEAVY_RAIN) {
        return PrecipType::HEAVY_RAIN;
    }
    if (rate_norm >= 0.20 || raw_type == PrecipType::RAIN) {
        return PrecipType::RAIN;
    }
    return PrecipType::DRIZZLE;
}

}  // namespace

double VerticalAtmosphereProfile::temp_offset_at_msl_ft(double alt_msl_ft) const noexcept {
    if (layers.empty()) {
        return 0.0;
    }
    if (layers.size() == 1u) {
        return layers[0].temp_offset_c;
    }
    if (alt_msl_ft <= layers.front().altitude_msl_ft) {
        return layers.front().temp_offset_c;
    }
    for (std::size_t i = 0; i + 1u < layers.size(); ++i) {
        const auto& a = layers[i];
        const auto& b = layers[i + 1u];
        if (alt_msl_ft <= b.altitude_msl_ft) {
            const double span = std::max(1.0, b.altitude_msl_ft - a.altitude_msl_ft);
            const double t = std::clamp((alt_msl_ft - a.altitude_msl_ft) / span, 0.0, 1.0);
            return a.temp_offset_c + t * (b.temp_offset_c - a.temp_offset_c);
        }
    }
    return layers.back().temp_offset_c;
}

std::optional<std::pair<double, double>> VerticalAtmosphereProfile::wind_aloft_ne_fps_at_msl_ft(
    double alt_msl_ft) const noexcept {
    std::vector<std::pair<double, std::pair<double, double>>> pts;
    pts.reserve(layers.size());
    for (const auto& l : layers) {
        if (l.wind_from_true_deg.has_value() && l.wind_speed_kt.has_value()) {
            pts.emplace_back(
                l.altitude_msl_ft,
                chart::wind_from_to_ne_fps(*l.wind_from_true_deg, *l.wind_speed_kt));
        }
    }
    if (pts.empty()) {
        return std::nullopt;
    }
    if (pts.size() == 1u || alt_msl_ft <= pts.front().first) {
        return pts.front().second;
    }
    for (std::size_t i = 0; i + 1u < pts.size(); ++i) {
        if (alt_msl_ft <= pts[i + 1u].first) {
            const double span = std::max(1.0, pts[i + 1u].first - pts[i].first);
            const double t = std::clamp((alt_msl_ft - pts[i].first) / span, 0.0, 1.0);
            const double vn = pts[i].second.first + t * (pts[i + 1u].second.first - pts[i].second.first);
            const double ve = pts[i].second.second + t * (pts[i + 1u].second.second - pts[i].second.second);
            return std::make_pair(vn, ve);
        }
    }
    return pts.back().second;
}

chart::LatLon WeatherCell::position_at(double sim_time_s) const noexcept {
    const double dt_s = sim_time_s - spawn_sim_time_s;
    if (drift_speed_kt <= 1e-6 || dt_s <= 0.0) {
        return {center_lat_deg, center_lon_deg};
    }
    const double d_m = drift_speed_kt * (chart::M_PER_NM / 3600.0) * dt_s;
    const auto u = chart::heading_to_unit_en(drift_heading_true_deg);
    return chart::enu_to_latlon(d_m * u.east_m, d_m * u.north_m, center_lat_deg, center_lon_deg);
}

double WeatherCell::weight_at(double lat_deg, double lon_deg, double sim_time_s) const noexcept {
    const auto pos = position_at(sim_time_s);
    const double r_m = std::max(500.0, radius_nm * chart::M_PER_NM);
    const double d_m = chart::distance_m(lat_deg, lon_deg, pos.lat_deg, pos.lon_deg);
    if (d_m >= r_m) {
        return 0.0;
    }
    const double frac = d_m / r_m;
    if (frac <= 0.40) {
        return 1.0;
    }
    const double t = (frac - 0.40) / 0.60;
    return 0.5 * (1.0 + std::cos(chart::PI * t));
}

double WeatherCell::effective_nexrad_dbz() const noexcept {
    if (nexrad_dbz > 0.0) {
        return nexrad_dbz;
    }
    return synthesize_nexrad_dbz(precip_type, precip_rate_norm);
}

WindSample WeatherCell::wind_ne_down_fps(
    double sim_time_s, double /*alt_msl_ft*/, double alt_agl_ft) const noexcept {
    auto [vn, ve, vd] = wind.sample_ne_down_fps(sim_time_s, alt_agl_ft);
    if (wind_aloft_from_deg.has_value() && wind_aloft_speed_kt.has_value()) {
        const double aloft_frac =
            std::clamp(std::max(0.0, alt_agl_ft) / std::max(500.0, wind_aloft_ref_ft), 0.0, 1.0);
        const auto [vn_a, ve_a] =
            chart::wind_from_to_ne_fps(*wind_aloft_from_deg, *wind_aloft_speed_kt);
        vn = (1.0 - aloft_frac) * vn + aloft_frac * vn_a;
        ve = (1.0 - aloft_frac) * ve + aloft_frac * ve_a;
    }
    if (std::abs(downdraft_fpm) > 1e-6) {
        const double dd_scale = std::clamp((alt_agl_ft - 35.0) / 65.0, 0.0, 1.0);
        vd += (downdraft_fpm / 60.0) * dd_scale;
    }
    return {vn, ve, vd};
}

// NOLINTBEGIN(bugprone-easily-swappable-parameters)
WorldModel::WorldModel(
    const chart::Airport& airport,
    const WindModel& wind_in,
    double oat_c_in,
    double dewpoint_c_in,
    double relative_humidity_in,
    double altimeter_inhg_in,
    double visibility_sm_in,
    double ceiling_agl_ft_in,
    bool visible_moisture_in,
    std::optional<chart::ChartWorld> chart_world,
    std::vector<WeatherCell> weather_cells_in,
    double turbulence_intensity_in,
    chart::SurfaceContamination surface_contamination_in,
    std::uint64_t seed,
    bool has_terrain)
// NOLINTEND(bugprone-easily-swappable-parameters)
    : wind(wind_in),
      weather_cells(std::move(weather_cells_in)),
      turbulence_intensity(turbulence_intensity_in),
      surface_contamination(surface_contamination_in),
      oat_c(oat_c_in),
      dewpoint_c(dewpoint_c_in),
      relative_humidity(relative_humidity_in),
      altimeter_inhg(altimeter_inhg_in),
      visibility_sm(visibility_sm_in),
      ceiling_agl_ft(ceiling_agl_ft_in),
      visible_moisture(visible_moisture_in),
      airport_(airport),
      has_terrain_(has_terrain),
      dryden_(seed + 777) {
    if (chart_world.has_value()) {
        chart_ = std::move(*chart_world);
    } else {
        chart_.airports[airport_.icao] = airport_;
        chart_.vors = chart::norcal_vors();
        chart_.airspace = chart::build_norcal_airspace(chart_.airports);
        chart_.procedures =
            chart::build_norcal_procedures(chart_.airports, chart_.vors, nullptr, nullptr);
        chart_.tracon = chart::build_norcal_tracon_catalog();
        has_terrain_ = false;
    }
    chart_.airports.try_emplace(airport_.icao, airport_);
    if (has_terrain_ && !chart_.obstacles.empty()) {
        chart_.terrain.set_obstacle_catalog(&chart_.obstacles);
    }

    base_isa_delta_t_c_ = oat_c - (15.0 - 0.0019812 * airport_.elevation_ft);
    base_oat_sl_c_ = 15.0 + base_isa_delta_t_c_;
    base_dew_sl_c_ = dewpoint_c + 0.0005 * airport_.elevation_ft;

    for (std::size_t idx = 0; idx < chart_.vors.size(); ++idx) {
        const int ch = static_cast<int>(std::llround(chart_.vors[idx].freq_mhz * 40.0));
        for (int dc = -1; dc <= 1; ++dc) {
            vor_by_chan_[ch + dc].push_back(idx);
        }
    }
    rebuild_ils_index();

    const double gust_peak = (wind.gust_kt > 0.5) ? (wind.speed_kt + wind.gust_kt) : 0.0;
    cached_metar_ = FisbMetar{
        airport_.icao,
        wind.wind_from_true_deg,
        wind.speed_kt,
        gust_peak,
        visibility_sm,
        ceiling_agl_ft,
        oat_c,
        dewpoint_c,
        altimeter_inhg,
        default_precip_type,
        precip_rate_mm_hr_for_type(default_precip_type, default_precip_rate_norm),
        chart::surface_contamination_rcc(surface_contamination),
        surface_contamination,
        false,
    };

    std::string default_surf = "ASPHALT";
    if (!airport_.runways.empty()) {
        default_surf = to_upper(airport_.runways.begin()->second.surface);
    }
    env_buf_ = EnvironmentState{};
    env_buf_.oat_c = oat_c;
    env_buf_.dewpoint_c = dewpoint_c;
    env_buf_.relative_humidity = relative_humidity;
    env_buf_.static_pressure_inhg = altimeter_inhg;
    env_buf_.field_elevation_ft = airport_.elevation_ft;
    env_buf_.mag_variation_deg = airport_.mag_variation_deg;
    env_buf_.visible_moisture = visible_moisture;
    env_buf_.visibility_sm = visibility_sm;
    env_buf_.ceiling_agl_ft = ceiling_agl_ft;
    env_buf_.surface_type = default_surf;
    env_buf_.surface_contamination = surface_contamination;
    env_buf_.runway_rcc = chart::surface_contamination_rcc(surface_contamination);
}

WorldModel WorldModel::norcal(
    const std::string& primary_icao,
    const WindModel& wind,
    std::vector<WeatherCell> weather_cells,
    double oat_c,
    double dewpoint_c,
    double altimeter_inhg,
    double turbulence_intensity,
    chart::SurfaceContamination surface_contamination,
    std::uint64_t seed,
    const std::filesystem::path& data_dir) {
    chart::ChartWorld cw = cached_norcal_chart_world(data_dir);
    const std::string key = to_upper(primary_icao);
    auto it = cw.airports.find(key);
    const chart::Airport primary =
        (it != cw.airports.end()) ? it->second : cw.airports.begin()->second;
    return WorldModel(
        primary,
        wind,
        oat_c,
        dewpoint_c,
        0.55,
        altimeter_inhg,
        10.0,
        12000.0,
        false,
        std::move(cw),
        std::move(weather_cells),
        turbulence_intensity,
        surface_contamination,
        seed,
        true);
}

void WorldModel::rebuild_ils_index() {
    ils_list_.clear();
    ils_by_chan_.clear();
    airport_coords_.clear();
    airport_coords_.reserve(chart_.airports.size());
    for (const auto& [icao, ap] : chart_.airports) {
        airport_coords_.push_back({&ap, ap.ref_lat_deg, ap.ref_lon_deg});
        for (const auto& [rid, rwy] : ap.runways) {
            for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
                if (thr->ils.has_value()) {
                    const std::size_t idx = ils_list_.size();
                    ils_list_.push_back(*thr->ils);
                    const int ch = static_cast<int>(std::llround(thr->ils->freq_mhz * 40.0));
                    for (int dc = -1; dc <= 1; ++dc) {
                        ils_by_chan_[ch + dc].push_back(idx);
                    }
                }
            }
        }
    }
}

void WorldModel::add_airport(const chart::Airport& airport) {
    chart_.airports[airport.icao] = airport;
    rebuild_ils_index();
}

void WorldModel::add_weather_cell(const WeatherCell& cell) {
    weather_cells.push_back(cell);
}

double WorldModel::terrain_elevation_ft(double lat_deg, double lon_deg) const noexcept {
    if (!has_terrain_) {
        return airport_.elevation_ft;
    }
    return chart_.terrain.elevation_ft(lat_deg, lon_deg);
}

const chart::Airport& WorldModel::nearest_airport(double lat_deg, double lon_deg) const noexcept {
    if (airport_coords_.size() <= 1) {
        return airport_coords_.empty() ? airport_ : *airport_coords_[0].airport;
    }
    const double cos_lat = std::cos(lat_deg * chart::DEG_TO_RAD);
    const chart::Airport* best_ap = &airport_;
    double best_d2 = 1e30;
    for (const auto& ac : airport_coords_) {
        const double dlat = lat_deg - ac.lat;
        const double dlon = (lon_deg - ac.lon) * cos_lat;
        const double d2 = dlat * dlat + dlon * dlon;
        if (d2 < best_d2) {
            best_d2 = d2;
            best_ap = ac.airport;
        }
    }
    return *best_ap;
}

std::string WorldModel::surface_type_at(double lat_deg, double lon_deg) const {
    const auto& ap = nearest_airport(lat_deg, lon_deg);
    if (chart::distance_m(lat_deg, lon_deg, ap.ref_lat_deg, ap.ref_lon_deg) <= 5000.0) {
        return ap.surface_at(lat_deg, lon_deg);
    }
    if (has_terrain_ && !chart_.terrain.emergency_fields().empty()) {
        for (const auto& ef : chart_.terrain.emergency_fields()) {
            const double rad = std::max(900.0, ef.length_ft * chart::M_PER_FT);
            if (chart::distance_m(lat_deg, lon_deg, ef.lat_deg, ef.lon_deg) <= rad) {
                return to_upper(ef.surface);
            }
        }
    }
    return "TURF";
}

EnvironmentState WorldModel::sample_env(
    double sim_time_s,
    double alt_agl_ft,
    std::optional<double> lat_deg,
    std::optional<double> lon_deg,
    std::optional<double> alt_msl_ft,
    double tas_kt) {
    const double live_base_oat_sl = oat_c + 0.0019812 * airport_.elevation_ft;
    const double live_base_dew_sl = dewpoint_c + 0.0005 * airport_.elevation_ft;

    if (!has_terrain_ && weather_cells.empty() && vertical_profile.empty() &&
        default_precip_rate_norm <= 1e-4 && oat_c < 32.0 && turbulence_intensity <= 1e-4) {
        const auto [vn_fps, ve_fps, vd_fps] = wind.sample_ne_down_fps(sim_time_s, alt_agl_ft);
        env_buf_.oat_c = oat_c;
        env_buf_.dewpoint_c = dewpoint_c;
        env_buf_.relative_humidity = relative_humidity;
        env_buf_.static_pressure_inhg = altimeter_inhg;
        env_buf_.wind_north_fps = vn_fps;
        env_buf_.wind_east_fps = ve_fps;
        env_buf_.wind_down_fps = vd_fps;
        env_buf_.orographic_vertical_fpm = 0.0;
        env_buf_.convective_vertical_fpm = 0.0;
        env_buf_.turbulence_intensity = 0.0;
        env_buf_.lightning_intensity = 0.0;
        env_buf_.precip_type = PrecipType::NONE;
        env_buf_.precip_rate_norm = 0.0;
        env_buf_.nexrad_dbz = 0.0;
        env_buf_.surface_contamination = surface_contamination;
        env_buf_.runway_rcc = chart::surface_contamination_rcc(surface_contamination);
        env_buf_.contaminant_depth_mm = contaminant_depth_mm;
        if (alt_agl_ft <= 35.0 && lat_deg.has_value() && lon_deg.has_value()) {
            env_buf_.surface_type = airport_.surface_at(*lat_deg, *lon_deg);
        }
        return env_buf_;
    }

    const double lat = lat_deg.value_or(airport_.ref_lat_deg);
    const double lon = lon_deg.value_or(airport_.ref_lon_deg);
    const double terr_ft = terrain_elevation_ft(lat, lon);
    const double h_msl = alt_msl_ft.value_or(terr_ft + alt_agl_ft);
    const double h_agl = std::max(0.0, h_msl - terr_ft);

    auto [base_vn, base_ve, base_vd] = wind.sample_ne_down_fps(sim_time_s, h_agl);
    if (const auto prof_wind = vertical_profile.wind_aloft_ne_fps_at_msl_ft(h_msl);
        prof_wind.has_value()) {
        const auto [mean_vn, mean_ve] =
            chart::wind_from_to_ne_fps(wind.wind_from_true_deg, wind.speed_kt);
        const double gust_vn = base_vn - mean_vn;
        const double gust_ve = base_ve - mean_ve;
        base_vn = prof_wind->first + gust_vn;
        base_ve = prof_wind->second + gust_ve;
    }

    double base_oat_sl = live_base_oat_sl;
    double base_dew_sl = live_base_dew_sl;
    double base_baro = altimeter_inhg;
    double base_vis = visibility_sm;
    double base_cloud_base_msl = terr_ft + ceiling_agl_ft;
    double base_cloud_top_msl = base_cloud_base_msl + 3000.0;
    double base_turb = turbulence_intensity;
    PrecipType raw_precip_type = default_precip_type;
    double raw_precip_rate = std::clamp(default_precip_rate_norm, 0.0, 1.0);
    double max_dbz = synthesize_nexrad_dbz(raw_precip_type, raw_precip_rate);
    double convective_vertical_fpm = 0.0;
    double lightning_intensity = 0.0;
    bool convective_core_active = false;

    if (!weather_cells.empty()) {
        double w_sum = 0.0;
        double c_vn = 0.0, c_ve = 0.0, c_vd = 0.0;
        double c_oat_sl = 0.0, c_dew_sl = 0.0, c_baro = 0.0, c_vis = 0.0;
        double c_cbase = 0.0, c_ctop = 0.0, c_turb = 0.0;
        double best_precip_w = 0.0;
        double outflow_vn = 0.0, outflow_ve = 0.0;
        double conv_turb_boost = 0.0;

        for (const auto& cell : weather_cells) {
            const auto pos = cell.position_at(sim_time_s);
            const double r_m = std::max(500.0, cell.radius_nm * chart::M_PER_NM);
            const auto off_en = chart::latlon_to_enu_m(lat, lon, pos.lat_deg, pos.lon_deg);
            const double d_m = std::hypot(off_en.east_m, off_en.north_m);
            const double r_frac = d_m / r_m;

            // 3D radial convective outflow gust-front ring (0.55 R <= r <= 1.15 R, h_AGL < 1800 ft)
            if (cell.is_convective && cell.outflow_gust_kt > 0.5 &&
                r_frac >= 0.55 && r_frac <= 1.15 && h_agl < 1800.0) {
                const double ring_phase = (r_frac - 0.55) / 0.60;
                const double ring_w = std::sin(chart::PI * std::clamp(ring_phase, 0.0, 1.0));
                const double agl_w = std::clamp(1.0 - h_agl / 1800.0, 0.0, 1.0);
                const double ue_out = (d_m > 1.0) ? (off_en.east_m / d_m) : 1.0;
                const double un_out = (d_m > 1.0) ? (off_en.north_m / d_m) : 0.0;
                const double v_out_fps = cell.outflow_gust_kt * chart::KT_TO_FPS * ring_w * agl_w;
                outflow_vn += un_out * v_out_fps;
                outflow_ve += ue_out * v_out_fps;
                conv_turb_boost = std::max(conv_turb_boost, 0.38 * ring_w * agl_w);
            }

            if (r_frac >= 1.0) {
                continue;
            }
            const double w = (r_frac <= 0.40)
                                 ? 1.0
                                 : 0.5 * (1.0 + std::cos(chart::PI * ((r_frac - 0.40) / 0.60)));
            if (w <= 1e-4) {
                continue;
            }

            const auto [vn_i, ve_i, vd_i] = cell.wind_ne_down_fps(sim_time_s, h_msl, h_agl);
            w_sum += w;
            c_vn += w * vn_i;
            c_ve += w * ve_i;
            c_vd += w * vd_i;
            c_oat_sl += w * cell.oat_sl_c;
            c_dew_sl += w * cell.dewpoint_sl_c;
            c_baro += w * cell.altimeter_inhg;
            c_vis += w * cell.visibility_sm;
            c_cbase += w * cell.cloud_base_msl_ft;
            c_ctop += w * cell.cloud_top_msl_ft;
            c_turb += w * cell.turbulence_intensity;

            const double cell_rate = std::clamp(cell.precip_rate_norm, 0.0, 1.0);
            const double cell_dbz = cell.effective_nexrad_dbz();
            if (w * cell_rate > raw_precip_rate) {
                raw_precip_rate = w * cell_rate;
            }
            if (cell_rate > 0.02 && w * cell_rate > best_precip_w) {
                best_precip_w = w * cell_rate;
                raw_precip_type = cell.precip_type;
            }
            max_dbz = std::max(max_dbz, w * cell_dbz);
            lightning_intensity =
                std::max(lightning_intensity, w * std::clamp(cell.lightning_intensity, 0.0, 1.0));

            if (cell.is_convective && (cell_dbz >= 45.0 || std::abs(cell.updraft_core_fpm) > 1.0)) {
                if (w >= 0.35 && cell_dbz >= 45.0) {
                    convective_core_active = true;
                }
                if (r_frac < 0.90 && cell_dbz >= 45.0) {
                    conv_turb_boost =
                        std::max(conv_turb_boost, 0.85 + 0.15 * (1.0 - r_frac / 0.90));
                }
                if (r_frac < 0.88 && std::abs(cell.updraft_core_fpm) > 1.0 &&
                    h_msl <= cell.cloud_top_msl_ft + 1500.0) {
                    const auto u_drift = chart::heading_to_unit_en(cell.drift_heading_true_deg);
                    const double along_drift =
                        (d_m > 1.0)
                            ? ((off_en.east_m * u_drift.east_m + off_en.north_m * u_drift.north_m) / r_m)
                            : 0.0;
                    const double core_bell =
                        std::cos(0.5 * chart::PI * std::min(1.0, r_frac / 0.88));
                    const double dipole = std::clamp(0.35 + 1.15 * along_drift, -0.85, 1.0);
                    const double agl_taper = std::clamp((h_agl - 40.0) / 260.0, 0.0, 1.0);
                    convective_vertical_fpm += cell.updraft_core_fpm * core_bell * dipole * agl_taper;
                }
            }
        }
        if (w_sum > 0.0) {
            const double blend = std::min(1.0, w_sum);
            const double inv = 1.0 / w_sum;
            base_vn = (1.0 - blend) * base_vn + blend * (c_vn * inv);
            base_ve = (1.0 - blend) * base_ve + blend * (c_ve * inv);
            base_vd = (1.0 - blend) * base_vd + blend * (c_vd * inv);
            base_oat_sl = (1.0 - blend) * base_oat_sl + blend * (c_oat_sl * inv);
            base_dew_sl = (1.0 - blend) * base_dew_sl + blend * (c_dew_sl * inv);
            base_baro = (1.0 - blend) * base_baro + blend * (c_baro * inv);
            base_vis = (1.0 - blend) * base_vis + blend * (c_vis * inv);
            base_cloud_base_msl = (1.0 - blend) * base_cloud_base_msl + blend * (c_cbase * inv);
            base_cloud_top_msl = (1.0 - blend) * base_cloud_top_msl + blend * (c_ctop * inv);
            base_turb = (1.0 - blend) * base_turb + blend * (c_turb * inv);
        }
        base_vn += outflow_vn;
        base_ve += outflow_ve;
        base_turb = std::max(base_turb, conv_turb_boost);
    }

    // Vertical profile temperature & LLWS shear turbulence
    const double prof_dt_c = vertical_profile.temp_offset_at_msl_ft(h_msl);
    const double oat_alt_c = base_oat_sl - 0.0019812 * std::max(0.0, h_msl) + prof_dt_c;
    const double oat_surface_c =
        base_oat_sl - 0.0019812 * std::max(0.0, terr_ft) + vertical_profile.temp_offset_at_msl_ft(terr_ft);

    if (!vertical_profile.empty()) {
        const auto w_lo = vertical_profile.wind_aloft_ne_fps_at_msl_ft(std::max(0.0, h_msl - 500.0));
        const auto w_hi = vertical_profile.wind_aloft_ne_fps_at_msl_ft(h_msl + 500.0);
        if (w_lo.has_value() && w_hi.has_value()) {
            const double shear_fps_per_kft =
                std::hypot(w_hi->first - w_lo->first, w_hi->second - w_lo->second);
            const double shear_kt_per_kft = shear_fps_per_kft / chart::KT_TO_FPS;
            if (shear_kt_per_kft > 6.0) {
                base_turb = std::min(1.0, base_turb + std::clamp((shear_kt_per_kft - 6.0) / 35.0, 0.0, 0.45));
            }
        }
    }

    // Planetary boundary-layer convective thermal plumes when surface OAT >= 32C (h_agl < 2100 ft)
    if (oat_surface_c >= 32.0 && h_agl > 40.0 && h_agl < 2100.0) {
        const double heat_scale = std::clamp((oat_surface_c - 31.0) / 13.0, 0.15, 1.0);
        const double pbl_env = std::sin(chart::PI * std::clamp(h_agl / 2100.0, 0.0, 1.0));
        const double plume_wave =
            0.65 * std::sin(lat * 420.0 + 0.045 * sim_time_s) *
                std::cos(lon * 420.0 - 0.038 * sim_time_s) +
            0.35 * std::sin((lat + lon) * 780.0 + 0.09 * sim_time_s);
        const double w_thermal_fpm = (150.0 + 150.0 * heat_scale) * pbl_env * plume_wave;
        convective_vertical_fpm += w_thermal_fpm;
        base_turb = std::min(1.0, base_turb + 0.24 * heat_scale * pbl_env);
    }

    if (std::abs(convective_vertical_fpm) > 1e-3) {
        base_vd -= (convective_vertical_fpm / 60.0);
    }

    // Hydrometeor phase classification from column thermodynamics
    PrecipType eff_precip_type = PrecipType::NONE;
    double eff_precip_rate = 0.0;
    if (raw_precip_rate > 0.02 && h_msl <= base_cloud_top_msl + 300.0) {
        eff_precip_rate = std::clamp(raw_precip_rate, 0.0, 1.0);
        double max_t_aloft_c = oat_alt_c;
        const double top_check_ft =
            std::max(h_msl + 500.0, std::min(base_cloud_top_msl, h_msl + 6500.0));
        for (int step = 0; step <= 10; ++step) {
            const double z_ft = h_msl + 400.0 + 650.0 * static_cast<double>(step);
            if (z_ft > top_check_ft) {
                break;
            }
            const double t_z =
                base_oat_sl - 0.0019812 * std::max(0.0, z_ft) + vertical_profile.temp_offset_at_msl_ft(z_ft);
            max_t_aloft_c = std::max(max_t_aloft_c, t_z);
        }
        eff_precip_type = classify_hydrometeor_phase(
            raw_precip_type,
            eff_precip_rate,
            max_dbz,
            convective_core_active,
            oat_alt_c,
            oat_surface_c,
            max_t_aloft_c,
            !vertical_profile.empty());
        max_dbz = std::max(max_dbz, synthesize_nexrad_dbz(eff_precip_type, eff_precip_rate));
        base_vis = std::min(base_vis, hydrometeor_visibility_limit_sm(eff_precip_type, eff_precip_rate));
    } else {
        max_dbz = 0.0;
    }

    // Dynamic per-airport spatial runway contaminant_depth_mm & SurfaceContamination integration
    if (std::abs(contaminant_depth_mm - last_seeded_contaminant_depth_mm_) > 1e-6) {
        last_seeded_contaminant_depth_mm_ = contaminant_depth_mm;
        for (const auto& ac : airport_coords_) {
            if (ac.airport != nullptr) {
                airport_contaminant_depth_mm_[ac.airport->icao] = contaminant_depth_mm;
            }
        }
        airport_contaminant_depth_mm_[airport_.icao] = contaminant_depth_mm;
    }

    auto integrate_ap_depth = [&](const chart::Airport& ap, double dt_c) {
        const auto sp = sample_airport_surface_precip(ap, sim_time_s, live_base_oat_sl);
        double acc_mm_s = 0.0;
        if (sp.precip_rate_norm > 0.02 && sp.precip_type != PrecipType::NONE) {
            const double snow_mult = (sp.precip_type == PrecipType::SNOW) ? 3.0 : 1.0;
            acc_mm_s = (0.008 + 0.045 * sp.precip_rate_norm) * snow_mult;
        }
        const double drain_mm_s =
            (sp.oat_surface_c > 1.0)
                ? (0.006 + 0.0003 * std::max(0.0, sp.oat_surface_c - 15.0))
                : 0.0004;
        auto it_d = airport_contaminant_depth_mm_.find(ap.icao);
        const double cur_d =
            (it_d != airport_contaminant_depth_mm_.end()) ? it_d->second : last_seeded_contaminant_depth_mm_;
        airport_contaminant_depth_mm_[ap.icao] =
            std::clamp(cur_d + (acc_mm_s - drain_mm_s) * dt_c, 0.0, 50.0);
    };

    if (!last_contam_sim_time_s_.has_value()) {
        last_contam_sim_time_s_ = sim_time_s;
        if (airport_contaminant_depth_mm_.empty()) {
            for (const auto& ac : airport_coords_) {
                if (ac.airport != nullptr) {
                    airport_contaminant_depth_mm_[ac.airport->icao] = contaminant_depth_mm;
                }
            }
            airport_contaminant_depth_mm_[airport_.icao] = contaminant_depth_mm;
        }
    } else if (sim_time_s > *last_contam_sim_time_s_) {
        const double dt_c = std::min(1.0, sim_time_s - *last_contam_sim_time_s_);
        last_contam_sim_time_s_ = sim_time_s;
        if (!airport_coords_.empty()) {
            for (const auto& ac : airport_coords_) {
                if (ac.airport != nullptr) {
                    integrate_ap_depth(*ac.airport, dt_c);
                }
            }
        } else {
            integrate_ap_depth(airport_, dt_c);
        }
    }

    auto resolve_contam_state = [&](PrecipType pt, double rate_norm, double surf_oat_c, double depth_mm) {
        chart::SurfaceContamination c = surface_contamination;
        if (pt == PrecipType::FREEZING_RAIN && surf_oat_c <= 0.5) {
            if (surf_oat_c >= -1.5 && rate_norm >= 0.65 && depth_mm >= 1.5) {
                c = worse_contamination(c, chart::SurfaceContamination::WET_ICE);
            } else if (rate_norm >= 0.20 || depth_mm >= 0.5) {
                c = worse_contamination(c, chart::SurfaceContamination::ICE);
            }
        } else if (pt == PrecipType::SNOW || pt == PrecipType::SLEET) {
            if (surf_oat_c >= -0.5 && surf_oat_c <= 1.8) {
                if (depth_mm >= 2.0 || rate_norm >= 0.35) {
                    c = worse_contamination(c, chart::SurfaceContamination::SLUSH);
                } else {
                    c = worse_contamination(c, chart::SurfaceContamination::WET);
                }
            } else if (surf_oat_c < -0.5) {
                if (c != chart::SurfaceContamination::COMPACTED_SNOW &&
                    (depth_mm >= 2.5 || rate_norm >= 0.30)) {
                    c = worse_contamination(c, chart::SurfaceContamination::DRY_SNOW);
                }
            }
        } else if (rate_norm > 0.02 || depth_mm >= 0.15) {
            if (surf_oat_c <= -0.8) {
                c = worse_contamination(c, chart::SurfaceContamination::ICE);
            } else if (depth_mm >= 3.0) {
                c = worse_contamination(c, chart::SurfaceContamination::STANDING_WATER);
            } else {
                c = worse_contamination(c, chart::SurfaceContamination::WET);
            }
        }
        return c;
    };

    const auto& near_ap = nearest_airport(lat, lon);
    const double near_ap_dist_m = chart::distance_m(lat, lon, near_ap.ref_lat_deg, near_ap.ref_lon_deg);
    const double near_ap_depth_mm = airport_contaminant_depth_mm(near_ap.icao);
    contaminant_depth_mm = near_ap_depth_mm;
    last_seeded_contaminant_depth_mm_ = near_ap_depth_mm;

    const chart::SurfaceContamination eff_contam = [&]() noexcept {
        if (auto it_ovr = airport_surface_overrides.find(near_ap.icao);
            it_ovr != airport_surface_overrides.end() && near_ap_dist_m <= 8000.0) {
            return it_ovr->second;
        }
        if (near_ap_dist_m <= 8000.0) {
            const auto sp_near = sample_airport_surface_precip(near_ap, sim_time_s, live_base_oat_sl);
            return resolve_contam_state(
                sp_near.precip_type, sp_near.precip_rate_norm, sp_near.oat_surface_c, near_ap_depth_mm);
        }
        return resolve_contam_state(eff_precip_type, eff_precip_rate, oat_surface_c, 0.0);
    }();

    double orographic_vertical_fpm = 0.0;
    if (has_terrain_) {
        const double v_h_fps = std::hypot(base_ve, base_vn);
        if (v_h_fps > 14.0 * chart::KT_TO_FPS && h_agl > 25.0) {
            const auto [dz_de, dz_dn] = chart_.terrain.gradient_en(lat, lon, 1000.0);
            const double grad_mag = std::hypot(dz_de, dz_dn);
            if (grad_mag >= 0.02) {
                const double w0_fps = base_ve * dz_de + base_vn * dz_dn;
                const double agl_taper = std::clamp((h_agl - 25.0) / 140.0, 0.0, 1.0);
                const double decay = std::exp(-h_agl / 2600.0);
                const double v_h_kt = v_h_fps / chart::KT_TO_FPS;
                double lee_amp = 1.0;
                if (w0_fps < 0.0 && v_h_kt >= 15.0 && grad_mag >= 0.05) {
                    lee_amp = 1.35;
                    if (h_agl < 2500.0) {
                        const double rotor_h = 1.0 - (h_agl / 2500.0);
                        const double spd_f = std::clamp((v_h_kt - 12.0) / 18.0, 0.0, 1.0);
                        const double slope_f = std::min(1.0, grad_mag / 0.14);
                        base_turb = std::min(
                            1.0, base_turb + 0.45 * spd_f * slope_f * rotor_h * agl_taper);
                    }
                }
                double w_oro_fps = std::clamp(w0_fps * lee_amp * agl_taper * decay, -28.0, 22.0);
                const double wind_ramp = std::clamp((v_h_kt - 14.0) / 4.0, 0.0, 1.0);
                w_oro_fps *= wind_ramp;
                orographic_vertical_fpm = w_oro_fps * 60.0;
                base_vd -= w_oro_fps;
            }
        }
    }

    base_turb = std::clamp(base_turb, 0.0, 1.0);
    if (base_turb > 1e-4) {
        const auto [dn, de, dd] = dryden_.sample(sim_time_s, base_turb, tas_kt, h_agl);
        base_vn += dn;
        base_ve += de;
        base_vd += dd;
    }

    const double dew_alt_c =
        std::min(oat_alt_c, base_dew_sl - 0.0005 * std::max(0.0, h_msl) + 0.4 * prof_dt_c);
    double rh = std::exp(
        (17.625 * dew_alt_c) / (243.04 + dew_alt_c) -
        (17.625 * oat_alt_c) / (243.04 + oat_alt_c));
    rh = std::clamp(rh, 0.10, 1.0);

    const bool in_cloud = (base_cloud_base_msl <= h_msl && h_msl <= base_cloud_top_msl);
    const bool has_precip = (eff_precip_type != PrecipType::NONE && eff_precip_rate > 0.02);
    const bool vis_moisture =
        visible_moisture || in_cloud || has_precip || (base_vis < 1.0);
    const double ceil_agl = std::max(0.0, base_cloud_base_msl - terr_ft);
    const std::string surf_type = (h_agl <= 35.0) ? surface_type_at(lat, lon) : std::string("ASPHALT");

    EnvironmentState env{};
    env.oat_c = oat_alt_c;
    env.dewpoint_c = dew_alt_c;
    env.relative_humidity = rh;
    env.static_pressure_inhg = base_baro;
    env.field_elevation_ft = terr_ft;
    env.mag_variation_deg = airport_.mag_variation_deg;
    env.wind_north_fps = base_vn;
    env.wind_east_fps = base_ve;
    env.wind_down_fps = base_vd;
    env.visible_moisture = vis_moisture;
    env.precip_type = eff_precip_type;
    env.precip_rate_norm = eff_precip_rate;
    env.nexrad_dbz = max_dbz;
    env.convective_vertical_fpm = convective_vertical_fpm;
    env.turbulence_intensity = base_turb;
    env.lightning_intensity = lightning_intensity;
    env.isa_delta_t_c = (base_oat_sl - 15.0) + prof_dt_c;
    env.visibility_sm = base_vis;
    env.ceiling_agl_ft = ceil_agl;
    env.orographic_vertical_fpm = orographic_vertical_fpm;
    env.surface_type = surf_type;
    env.surface_contamination = eff_contam;
    env.runway_rcc = chart::surface_contamination_rcc(eff_contam);
    env.contaminant_depth_mm = contaminant_depth_mm;
    return env;
}

double WorldModel::airport_contaminant_depth_mm(const std::string& icao) const noexcept {
    if (auto it = airport_contaminant_depth_mm_.find(icao); it != airport_contaminant_depth_mm_.end()) {
        return it->second;
    }
    return contaminant_depth_mm;
}

WorldModel::SurfacePrecipSample WorldModel::sample_airport_surface_precip(
    const chart::Airport& ap, double sim_time_s, double live_base_oat_sl) const noexcept {
    double oat_sl_eff = live_base_oat_sl;
    double ctop_eff = ap.elevation_ft + ceiling_agl_ft + 3000.0;
    PrecipType raw_pt = default_precip_type;
    double raw_rate = std::clamp(default_precip_rate_norm, 0.0, 1.0);
    double max_dbz = synthesize_nexrad_dbz(raw_pt, raw_rate);
    bool conv_active = false;

    if (!weather_cells.empty()) {
        double w_sum = 0.0;
        double c_oat_sl = 0.0;
        double c_ctop = 0.0;
        double best_pw = 0.0;
        for (const auto& cell : weather_cells) {
            const double w = cell.weight_at(ap.ref_lat_deg, ap.ref_lon_deg, sim_time_s);
            if (w <= 1e-4) {
                continue;
            }
            w_sum += w;
            c_oat_sl += w * cell.oat_sl_c;
            c_ctop += w * cell.cloud_top_msl_ft;
            const double cr = std::clamp(cell.precip_rate_norm, 0.0, 1.0);
            if (w * cr > raw_rate) {
                raw_rate = w * cr;
            }
            if (cr > 0.02 && w * cr > best_pw) {
                best_pw = w * cr;
                raw_pt = cell.precip_type;
            }
            const double c_dbz = cell.effective_nexrad_dbz();
            max_dbz = std::max(max_dbz, w * c_dbz);
            if (cell.is_convective && w >= 0.35 && c_dbz >= 45.0) {
                conv_active = true;
            }
        }
        if (w_sum > 0.0) {
            const double blend = std::min(1.0, w_sum);
            const double inv = 1.0 / w_sum;
            oat_sl_eff = (1.0 - blend) * oat_sl_eff + blend * (c_oat_sl * inv);
            ctop_eff = (1.0 - blend) * ctop_eff + blend * (c_ctop * inv);
        }
    }

    const double h_ap = std::max(0.0, ap.elevation_ft);
    const double oat_ap_c =
        oat_sl_eff - 0.0019812 * h_ap + vertical_profile.temp_offset_at_msl_ft(h_ap);
    if (raw_rate <= 0.02 || h_ap > ctop_eff + 300.0) {
        return SurfacePrecipSample{PrecipType::NONE, 0.0, oat_ap_c};
    }

    double max_t_aloft_c = oat_ap_c;
    const double top_check_ft = std::max(h_ap + 500.0, std::min(ctop_eff, h_ap + 6500.0));
    for (int step = 0; step <= 10; ++step) {
        const double z_ft = h_ap + 400.0 + 650.0 * static_cast<double>(step);
        if (z_ft > top_check_ft) {
            break;
        }
        const double t_z =
            oat_sl_eff - 0.0019812 * z_ft + vertical_profile.temp_offset_at_msl_ft(z_ft);
        max_t_aloft_c = std::max(max_t_aloft_c, t_z);
    }
    const PrecipType eff_pt = classify_hydrometeor_phase(
        raw_pt,
        raw_rate,
        max_dbz,
        conv_active,
        oat_ap_c,
        oat_ap_c,
        max_t_aloft_c,
        !vertical_profile.empty());
    return SurfacePrecipSample{eff_pt, raw_rate, oat_ap_c};
}

double WorldModel::station_qnh_inhg(
    double p_sl_inhg, double elev_ft, double oat_sl_c) noexcept {
    if (elev_ft <= 50.0 || std::abs(oat_sl_c - 15.0) < 0.25) {
        return p_sl_inhg;
    }
    const double t0_k = std::max(220.0, oat_sl_c + 273.15);
    constexpr double lapse_k_per_ft = 0.0019812;
    const double p_station_inhg =
        p_sl_inhg * std::pow(1.0 - lapse_k_per_ft * elev_ft / t0_k, 5.25588);
    constexpr double a = 0.190284;
    const double lhs =
        std::pow(p_station_inhg / 29.92126, a) + (elev_ft / 145366.45);
    const double qnh = 29.92126 * std::pow(std::max(0.1, lhs), 1.0 / a);
    return std::clamp(qnh, 28.00, 31.00);
}

FisbMetar WorldModel::metar(
    const std::optional<std::string>& icao,
    std::optional<double> lat_deg,
    std::optional<double> lon_deg,
    double sim_time_s) const {
    const double live_base_oat_sl = oat_c + 0.0019812 * airport_.elevation_ft;
    const double live_base_dew_sl = dewpoint_c + 0.0005 * airport_.elevation_ft;

    const chart::Airport* ap = &airport_;
    if (icao.has_value()) {
        const auto* found = chart_.get_airport(*icao);
        if (found) {
            ap = found;
        }
    } else if (lat_deg.has_value() && lon_deg.has_value()) {
        ap = &nearest_airport(*lat_deg, *lon_deg);
    }

    const double ap_depth_mm = airport_contaminant_depth_mm(ap->icao);
    auto resolve_ap_contam = [&](PrecipType pt, double rate_norm, double oat_ap_c) {
        if (auto it = airport_surface_overrides.find(ap->icao); it != airport_surface_overrides.end()) {
            return it->second;
        }
        chart::SurfaceContamination c = surface_contamination;
        if (pt == PrecipType::FREEZING_RAIN && oat_ap_c <= 0.5) {
            if (oat_ap_c >= -1.5 && rate_norm >= 0.65 && ap_depth_mm >= 1.5) {
                c = worse_contamination(c, chart::SurfaceContamination::WET_ICE);
            } else if (rate_norm >= 0.20 || ap_depth_mm >= 0.5) {
                c = worse_contamination(c, chart::SurfaceContamination::ICE);
            }
        } else if (pt == PrecipType::SNOW || pt == PrecipType::SLEET) {
            if (oat_ap_c >= -0.5 && oat_ap_c <= 1.8) {
                if (ap_depth_mm >= 2.0 || rate_norm >= 0.35) {
                    c = worse_contamination(c, chart::SurfaceContamination::SLUSH);
                } else if (rate_norm > 0.02 || ap_depth_mm >= 0.15) {
                    c = worse_contamination(c, chart::SurfaceContamination::WET);
                }
            } else if (oat_ap_c < -0.5 && c != chart::SurfaceContamination::COMPACTED_SNOW &&
                       (ap_depth_mm >= 2.5 || rate_norm >= 0.25)) {
                c = worse_contamination(c, chart::SurfaceContamination::DRY_SNOW);
            }
        } else if (rate_norm > 0.02 || ap_depth_mm >= 0.15) {
            if (oat_ap_c <= -0.8) {
                c = worse_contamination(c, chart::SurfaceContamination::ICE);
            } else if (ap_depth_mm >= 3.0 || rate_norm >= 0.80) {
                c = worse_contamination(c, chart::SurfaceContamination::STANDING_WATER);
            } else {
                c = worse_contamination(c, chart::SurfaceContamination::WET);
            }
        }
        return c;
    };

    const double prof_dt_ap = vertical_profile.temp_offset_at_msl_ft(ap->elevation_ft);
    if (weather_cells.empty()) {
        const double oat_ap = live_base_oat_sl - 0.0019812 * ap->elevation_ft + prof_dt_ap;
        const double dew_ap = std::min(oat_ap, live_base_dew_sl - 0.0005 * ap->elevation_ft);
        const double gust_peak = (wind.gust_kt > 0.5) ? (wind.speed_kt + wind.gust_kt) : 0.0;
        const double qnh = station_qnh_inhg(altimeter_inhg, ap->elevation_ft, live_base_oat_sl);
        double max_t_aloft = oat_ap;
        for (int step = 0; step <= 8; ++step) {
            const double z = ap->elevation_ft + 500.0 + 750.0 * static_cast<double>(step);
            if (z > ap->elevation_ft + 6000.0) {
                break;
            }
            max_t_aloft = std::max(
                max_t_aloft, live_base_oat_sl - 0.0019812 * z + vertical_profile.temp_offset_at_msl_ft(z));
        }
        const PrecipType pt = classify_hydrometeor_phase(
            default_precip_type,
            default_precip_rate_norm,
            0.0,
            false,
            oat_ap,
            oat_ap,
            max_t_aloft,
            !vertical_profile.empty());
        const double vis_eff = std::min(
            visibility_sm, hydrometeor_visibility_limit_sm(pt, default_precip_rate_norm));
        const auto contam = resolve_ap_contam(pt, default_precip_rate_norm, oat_ap);
        return FisbMetar{
            ap->icao,
            wind.wind_from_true_deg,
            wind.speed_kt,
            gust_peak,
            vis_eff,
            ceiling_agl_ft,
            oat_ap,
            dew_ap,
            qnh,
            pt,
            precip_rate_mm_hr_for_type(pt, default_precip_rate_norm),
            chart::surface_contamination_rcc(contam),
            contam,
            false,
        };
    }

    double w_sum = 0.0;
    double vn = 0.0, ve = 0.0;
    double gust_kt = 0.0;
    double oat_sl = 0.0, dew_sl = 0.0, baro = 0.0, vis = 0.0, cbase = 0.0;
    PrecipType raw_pt = default_precip_type;
    double raw_rate = std::clamp(default_precip_rate_norm, 0.0, 1.0);
    double max_dbz = 0.0;
    double best_pw = 0.0;
    bool ts_vicinity = false;
    bool conv_active = false;

    for (const auto& cell : weather_cells) {
        const auto pos = cell.position_at(sim_time_s);
        const double d_nm =
            chart::distance_m(ap->ref_lat_deg, ap->ref_lon_deg, pos.lat_deg, pos.lon_deg) /
            chart::M_PER_NM;
        if (cell.is_convective && cell.effective_nexrad_dbz() >= 40.0 &&
            d_nm <= cell.radius_nm + 10.0) {
            ts_vicinity = true;
        }
        const double w = cell.weight_at(ap->ref_lat_deg, ap->ref_lon_deg, sim_time_s);
        if (w <= 1e-4) {
            continue;
        }
        w_sum += w;
        const auto [c_vn, c_ve] =
            chart::wind_from_to_ne_fps(cell.wind.wind_from_true_deg, cell.wind.speed_kt);
        vn += w * c_vn;
        ve += w * c_ve;
        gust_kt += w * (cell.wind.gust_kt + 0.5 * cell.outflow_gust_kt);
        oat_sl += w * cell.oat_sl_c;
        dew_sl += w * cell.dewpoint_sl_c;
        baro += w * cell.altimeter_inhg;
        vis += w * cell.visibility_sm;
        cbase += w * cell.cloud_base_msl_ft;

        const double cr = std::clamp(cell.precip_rate_norm, 0.0, 1.0);
        if (w * cr > raw_rate) {
            raw_rate = w * cr;
        }
        if (cr > 0.02 && w * cr > best_pw) {
            best_pw = w * cr;
            raw_pt = cell.precip_type;
        }
        const double c_dbz = cell.effective_nexrad_dbz();
        max_dbz = std::max(max_dbz, w * c_dbz);
        if (cell.is_convective && w >= 0.35 && c_dbz >= 45.0) {
            conv_active = true;
        }
    }

    const auto [b_vn, b_ve] = chart::wind_from_to_ne_fps(wind.wind_from_true_deg, wind.speed_kt);
    double g_eff = wind.gust_kt;
    double oat_sl_eff = live_base_oat_sl;
    double dew_sl_eff = live_base_dew_sl;
    double baro_eff = altimeter_inhg;
    double vis_eff = visibility_sm;
    double ceil_eff = ceiling_agl_ft;
    if (w_sum > 0.0) {
        const double blend = std::min(1.0, w_sum);
        const double inv = 1.0 / w_sum;
        vn = (1.0 - blend) * b_vn + blend * (vn * inv);
        ve = (1.0 - blend) * b_ve + blend * (ve * inv);
        g_eff = (1.0 - blend) * wind.gust_kt + blend * (gust_kt * inv);
        oat_sl_eff = (1.0 - blend) * live_base_oat_sl + blend * (oat_sl * inv);
        dew_sl_eff = (1.0 - blend) * live_base_dew_sl + blend * (dew_sl * inv);
        baro_eff = (1.0 - blend) * altimeter_inhg + blend * (baro * inv);
        vis_eff = (1.0 - blend) * visibility_sm + blend * (vis * inv);
        ceil_eff = std::max(
            0.0,
            ((1.0 - blend) * (ap->elevation_ft + ceiling_agl_ft) + blend * (cbase * inv)) -
                ap->elevation_ft);
    } else {
        vn = b_vn;
        ve = b_ve;
    }

    const auto [w_dir, w_spd] = chart::wind_ne_fps_to_from_kt(vn, ve);
    const double oat_ap = oat_sl_eff - 0.0019812 * ap->elevation_ft + prof_dt_ap;
    const double dew_ap = std::min(oat_ap, dew_sl_eff - 0.0005 * ap->elevation_ft);
    const double qnh = station_qnh_inhg(baro_eff, ap->elevation_ft, oat_sl_eff);

    double max_t_aloft = oat_ap;
    for (int step = 0; step <= 8; ++step) {
        const double z = ap->elevation_ft + 500.0 + 750.0 * static_cast<double>(step);
        if (z > ap->elevation_ft + 6000.0) {
            break;
        }
        max_t_aloft = std::max(
            max_t_aloft, oat_sl_eff - 0.0019812 * z + vertical_profile.temp_offset_at_msl_ft(z));
    }
    const PrecipType pt = classify_hydrometeor_phase(
        raw_pt, raw_rate, max_dbz, conv_active, oat_ap, oat_ap, max_t_aloft, !vertical_profile.empty());
    vis_eff = std::min(vis_eff, hydrometeor_visibility_limit_sm(pt, raw_rate));
    const auto contam = resolve_ap_contam(pt, raw_rate, oat_ap);

    return FisbMetar{
        ap->icao,
        w_dir,
        w_spd,
        (g_eff > 0.5) ? (w_spd + g_eff) : 0.0,
        vis_eff,
        ceil_eff,
        oat_ap,
        dew_ap,
        qnh,
        pt,
        precip_rate_mm_hr_for_type(pt, raw_rate),
        chart::surface_contamination_rcc(contam),
        contam,
        ts_vicinity,
    };
}

std::vector<FisbNexradCell> WorldModel::sample_fisb_nexrad(double sim_time_s) const {
    std::vector<FisbNexradCell> cells;
    cells.reserve(weather_cells.size());
    for (const auto& cell : weather_cells) {
        const double dbz = cell.effective_nexrad_dbz();
        if (dbz < 15.0 && cell.precip_rate_norm < 0.05) {
            continue;
        }
        const auto pos = cell.position_at(sim_time_s);
        FisbNexradCell nx{};
        nx.center_lat_deg = pos.lat_deg;
        nx.center_lon_deg = pos.lon_deg;
        nx.radius_nm = cell.radius_nm;
        nx.drift_heading_true_deg = cell.drift_heading_true_deg;
        nx.drift_speed_kt = cell.drift_speed_kt;
        nx.max_dbz = dbz;
        nx.top_msl_ft = cell.cloud_top_msl_ft;
        nx.convective = cell.is_convective;
        nx.hail_likely =
            (cell.is_convective && dbz >= 52.0) || (cell.precip_type == PrecipType::THUNDERSTORM_HAIL);
        cells.push_back(nx);
    }
    return cells;
}

// NOLINTBEGIN(bugprone-easily-swappable-parameters)
bool WorldModel::compute_runway_in_sight(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double heading_true_deg,
    const EnvironmentState& env,
    bool weight_on_wheels) const {
// NOLINTEND(bugprone-easily-swappable-parameters)
    if (weight_on_wheels) {
        return env.visibility_sm >= 0.2;
    }
    const double max_vis_m = std::min(5.5 * chart::M_PER_NM, std::max(0.0, env.visibility_sm) * 1609.34);
    if (max_vis_m < 80.0) {
        return false;
    }

    const auto [m_lat, m_lon] = chart::wgs84_deg_to_m_scales(lat_deg);
    const chart::Airport* nearest_ap = nullptr;
    double best_ap_d2 = (6.5 * chart::M_PER_NM) * (6.5 * chart::M_PER_NM);
    for (const auto& ac : airport_coords_) {
        const double n_m = (ac.lat - lat_deg) * m_lat;
        const double e_m = (ac.lon - lon_deg) * m_lon;
        const double d2 = e_m * e_m + n_m * n_m;
        if (d2 < best_ap_d2) {
            best_ap_d2 = d2;
            nearest_ap = ac.airport;
        }
    }
    if (!nearest_ap) {
        return false;
    }

    const double agl_ap_ft = std::max(0.0, alt_msl_ft - nearest_ap->elevation_ft);
    if (env.ceiling_agl_ft < 8500.0 && agl_ap_ft >= std::max(0.0, env.ceiling_agl_ft - 12.0)) {
        return false;
    }
    if (env.visible_moisture && env.visibility_sm < 1.0) {
        return false;
    }

    const double max_vis_d2 = max_vis_m * max_vis_m;
    for (const auto& [rid, rwy] : nearest_ap->runways) {
        for (const auto* thr : {&rwy.end_a, &rwy.end_b}) {
            const double n_m = (thr->lat_deg - lat_deg) * m_lat;
            const double e_m = (thr->lon_deg - lon_deg) * m_lon;
            const double d_horiz_d2 = e_m * e_m + n_m * n_m;
            if (d_horiz_d2 > max_vis_d2) {
                continue;
            }
            const double dh_m = std::max(0.0, (alt_msl_ft - thr->elevation_ft) * chart::M_PER_FT);
            if (d_horiz_d2 + dh_m * dh_m > max_vis_d2) {
                continue;
            }
            if (d_horiz_d2 < 14400.0) {
                return true;
            }
            const double brg = chart::wrap_360(std::atan2(e_m, n_m) * chart::RAD_TO_DEG);
            if (std::abs(chart::heading_diff_deg(brg, heading_true_deg)) <= 85.0) {
                return true;
            }
        }
    }
    return false;
}

std::pair<chart::IlsReading, chart::VorReading> WorldModel::sample_nav_aids(
    double lat_deg,
    double lon_deg,
    double alt_msl_ft,
    double nav_freq_mhz,
    double obs_deg) const noexcept {
    const int ch = static_cast<int>(std::llround(nav_freq_mhz * 40.0));

    chart::IlsReading best_ils{};
    if (auto it = ils_by_chan_.find(ch); it != ils_by_chan_.end()) {
        double best_dist = 1e30;
        for (std::size_t idx : it->second) {
            const auto& ils = ils_list_[idx];
            if (std::abs(nav_freq_mhz - ils.freq_mhz) <= 0.025) {
                const auto rd = chart::compute_ils_reading(ils, lat_deg, lon_deg, alt_msl_ft);
                if (rd.valid && rd.distance_nm < best_dist) {
                    best_ils = rd;
                    best_dist = rd.distance_nm;
                }
            }
        }
    }

    chart::VorReading best_vor{};
    if (auto it = vor_by_chan_.find(ch); it != vor_by_chan_.end()) {
        if (it->second.size() == 1) {
            const auto& vor = chart_.vors[it->second[0]];
            if (std::abs(nav_freq_mhz - vor.freq_mhz) <= 0.025) {
                best_vor = chart::compute_vor_reading(vor, lat_deg, lon_deg, alt_msl_ft, obs_deg);
            }
        } else {
            double best_dist_m = 1e30;
            for (std::size_t idx : it->second) {
                const auto& vor = chart_.vors[idx];
                if (std::abs(nav_freq_mhz - vor.freq_mhz) <= 0.025) {
                    const auto rd = chart::compute_vor_reading(vor, lat_deg, lon_deg, alt_msl_ft, obs_deg);
                    if (rd.valid) {
                        const double d_m = chart::distance_m(vor.lat_deg, vor.lon_deg, lat_deg, lon_deg);
                        if (d_m < best_dist_m) {
                            best_vor = rd;
                            best_dist_m = d_m;
                        }
                    }
                }
            }
        }
    }

    return {best_ils, best_vor};
}

}  // namespace leftseat::sim
