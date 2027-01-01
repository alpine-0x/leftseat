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

double WeatherCell::weight_at(double lat_deg, double lon_deg) const noexcept {
    const double r_m = std::max(500.0, radius_nm * chart::M_PER_NM);
    const double d_m = chart::distance_m(lat_deg, lon_deg, center_lat_deg, center_lon_deg);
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
    bool surface_wet_in,
    std::uint64_t seed,
    bool has_terrain)
// NOLINTEND(bugprone-easily-swappable-parameters)
    : wind(wind_in),
      weather_cells(std::move(weather_cells_in)),
      turbulence_intensity(turbulence_intensity_in),
      surface_wet(surface_wet_in),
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
    env_buf_.surface_wet = surface_wet;
}

WorldModel WorldModel::norcal(
    const std::string& primary_icao,
    const WindModel& wind,
    std::vector<WeatherCell> weather_cells,
    double oat_c,
    double dewpoint_c,
    double altimeter_inhg,
    double turbulence_intensity,
    bool surface_wet,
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
        surface_wet,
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
    if (!has_terrain_ && weather_cells.empty() && turbulence_intensity <= 1e-4) {
        const auto [vn_fps, ve_fps, vd_fps] = wind.sample_ne_down_fps(sim_time_s, alt_agl_ft);
        env_buf_.wind_north_fps = vn_fps;
        env_buf_.wind_east_fps = ve_fps;
        env_buf_.wind_down_fps = vd_fps;
        env_buf_.orographic_vertical_fpm = 0.0;
        env_buf_.surface_wet = surface_wet;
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
    double base_oat_sl = base_oat_sl_c_;
    double base_dew_sl = base_dew_sl_c_;
    double base_baro = altimeter_inhg;
    double base_vis = visibility_sm;
    double base_cloud_base_msl = terr_ft + ceiling_agl_ft;
    double base_cloud_top_msl = base_cloud_base_msl + 3000.0;
    double base_turb = turbulence_intensity;
    bool base_precip = false;

    if (!weather_cells.empty()) {
        double w_sum = 0.0;
        double c_vn = 0.0, c_ve = 0.0, c_vd = 0.0;
        double c_oat_sl = 0.0, c_dew_sl = 0.0, c_baro = 0.0, c_vis = 0.0;
        double c_cbase = 0.0, c_ctop = 0.0, c_turb = 0.0;
        bool c_precip = false;
        for (const auto& cell : weather_cells) {
            const double w = cell.weight_at(lat, lon);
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
            if (cell.precipitation && w > 0.35) {
                c_precip = true;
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
            base_precip = c_precip;
        }
    }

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

    if (base_turb > 1e-4) {
        const auto [dn, de, dd] = dryden_.sample(sim_time_s, base_turb, tas_kt, h_agl);
        base_vn += dn;
        base_ve += de;
        base_vd += dd;
    }

    const double oat_alt_c = base_oat_sl - 0.0019812 * std::max(0.0, h_msl);
    const double dew_alt_c = std::min(oat_alt_c, base_dew_sl - 0.0005 * std::max(0.0, h_msl));
    double rh = std::exp(
        (17.625 * dew_alt_c) / (243.04 + dew_alt_c) -
        (17.625 * oat_alt_c) / (243.04 + oat_alt_c));
    rh = std::clamp(rh, 0.10, 1.0);

    const bool in_cloud = (base_cloud_base_msl <= h_msl && h_msl <= base_cloud_top_msl);
    const bool vis_moisture =
        visible_moisture || in_cloud || base_precip || (base_vis < 1.0);
    const double ceil_agl = std::max(0.0, base_cloud_base_msl - terr_ft);
    const bool surf_wet = surface_wet || base_precip;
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
    env.precipitation = base_precip;
    env.isa_delta_t_c = base_oat_sl - 15.0;
    env.visibility_sm = base_vis;
    env.ceiling_agl_ft = ceil_agl;
    env.orographic_vertical_fpm = orographic_vertical_fpm;
    env.surface_type = surf_type;
    env.surface_wet = surf_wet;
    return env;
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
    double /*sim_time_s*/) const {
    if (!icao.has_value() && !lat_deg.has_value() && weather_cells.empty() &&
        chart_.airports.size() == 1) {
        return cached_metar_;
    }

    const chart::Airport* ap = &airport_;
    if (icao.has_value()) {
        const auto* found = chart_.get_airport(*icao);
        if (found) {
            ap = found;
        }
    } else if (lat_deg.has_value() && lon_deg.has_value()) {
        ap = &nearest_airport(*lat_deg, *lon_deg);
    }

    if (weather_cells.empty()) {
        const double oat_ap = base_oat_sl_c_ - 0.0019812 * ap->elevation_ft;
        const double dew_ap = std::min(oat_ap, base_dew_sl_c_ - 0.0005 * ap->elevation_ft);
        const double gust_peak = (wind.gust_kt > 0.5) ? (wind.speed_kt + wind.gust_kt) : 0.0;
        const double qnh = station_qnh_inhg(altimeter_inhg, ap->elevation_ft, base_oat_sl_c_);
        return FisbMetar{
            ap->icao,
            wind.wind_from_true_deg,
            wind.speed_kt,
            gust_peak,
            visibility_sm,
            ceiling_agl_ft,
            oat_ap,
            dew_ap,
            qnh,
        };
    }

    double w_sum = 0.0;
    double vn = 0.0, ve = 0.0;
    double gust_kt = 0.0;
    double oat_sl = 0.0, dew_sl = 0.0, baro = 0.0, vis = 0.0, cbase = 0.0;
    for (const auto& cell : weather_cells) {
        const double w = cell.weight_at(ap->ref_lat_deg, ap->ref_lon_deg);
        if (w <= 1e-4) {
            continue;
        }
        w_sum += w;
        const auto [c_vn, c_ve] =
            chart::wind_from_to_ne_fps(cell.wind.wind_from_true_deg, cell.wind.speed_kt);
        vn += w * c_vn;
        ve += w * c_ve;
        gust_kt += w * cell.wind.gust_kt;
        oat_sl += w * cell.oat_sl_c;
        dew_sl += w * cell.dewpoint_sl_c;
        baro += w * cell.altimeter_inhg;
        vis += w * cell.visibility_sm;
        cbase += w * cell.cloud_base_msl_ft;
    }

    const auto [b_vn, b_ve] = chart::wind_from_to_ne_fps(wind.wind_from_true_deg, wind.speed_kt);
    double g_eff = wind.gust_kt;
    double oat_sl_eff = base_oat_sl_c_;
    double dew_sl_eff = base_dew_sl_c_;
    double baro_eff = altimeter_inhg;
    double vis_eff = visibility_sm;
    double ceil_eff = ceiling_agl_ft;
    if (w_sum > 0.0) {
        const double blend = std::min(1.0, w_sum);
        const double inv = 1.0 / w_sum;
        vn = (1.0 - blend) * b_vn + blend * (vn * inv);
        ve = (1.0 - blend) * b_ve + blend * (ve * inv);
        g_eff = (1.0 - blend) * wind.gust_kt + blend * (gust_kt * inv);
        oat_sl_eff = (1.0 - blend) * base_oat_sl_c_ + blend * (oat_sl * inv);
        dew_sl_eff = (1.0 - blend) * base_dew_sl_c_ + blend * (dew_sl * inv);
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
    const double oat_ap = oat_sl_eff - 0.0019812 * ap->elevation_ft;
    const double dew_ap = std::min(oat_ap, dew_sl_eff - 0.0005 * ap->elevation_ft);
    const double qnh = station_qnh_inhg(baro_eff, ap->elevation_ft, oat_sl_eff);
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
    };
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
