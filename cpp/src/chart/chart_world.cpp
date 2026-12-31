#include "leftseat/chart/chart_world.hpp"

#include <cctype>
#include <cmath>

namespace leftseat::chart {

ChartWorld::ChartWorld(const ChartWorld& other)
    : airports(other.airports),
      terrain(other.terrain),
      obstacles(other.obstacles),
      airspace(other.airspace),
      vors(other.vors),
      procedures(other.procedures),
      tracon(other.tracon) {
    terrain.set_obstacle_catalog(&obstacles);
}

ChartWorld& ChartWorld::operator=(const ChartWorld& other) {
    if (this != &other) {
        airports = other.airports;
        terrain = other.terrain;
        obstacles = other.obstacles;
        airspace = other.airspace;
        vors = other.vors;
        procedures = other.procedures;
        tracon = other.tracon;
        terrain.set_obstacle_catalog(&obstacles);
    }
    return *this;
}

ChartWorld::ChartWorld(ChartWorld&& other) noexcept
    : airports(std::move(other.airports)),
      terrain(std::move(other.terrain)),
      obstacles(std::move(other.obstacles)),
      airspace(std::move(other.airspace)),
      vors(std::move(other.vors)),
      procedures(std::move(other.procedures)),
      tracon(std::move(other.tracon)) {
    terrain.set_obstacle_catalog(&obstacles);
}

ChartWorld& ChartWorld::operator=(ChartWorld&& other) noexcept {
    if (this != &other) {
        airports = std::move(other.airports);
        terrain = std::move(other.terrain);
        obstacles = std::move(other.obstacles);
        airspace = std::move(other.airspace);
        vors = std::move(other.vors);
        procedures = std::move(other.procedures);
        tracon = std::move(other.tracon);
        terrain.set_obstacle_catalog(&obstacles);
    }
    return *this;
}

ChartWorld ChartWorld::load_norcal(const std::filesystem::path& data_dir) {
    ChartWorld world;
    world.airports = load_norcal_airports(data_dir);
    world.terrain = load_norcal_terrain(data_dir);
    world.obstacles = build_norcal_obstacles(world.airports, &world.terrain);
    world.terrain.set_obstacle_catalog(&world.obstacles);
    world.airspace = build_norcal_airspace(world.airports);
    world.vors = norcal_vors();
    world.procedures = build_norcal_procedures(
        world.airports, world.vors, &world.terrain, &world.obstacles);
    world.tracon = build_norcal_tracon_catalog();
    return world;
}

const Airport* ChartWorld::get_airport(const std::string& icao) const {
    std::string u = icao;
    for (char& ch : u) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    auto it = airports.find(u);
    if (it == airports.end()) return nullptr;
    return &it->second;
}

const VorBeacon* ChartWorld::find_vor_by_freq(double freq_mhz, double tol_mhz) const noexcept {
    for (const auto& v : vors) {
        if (std::abs(v.freq_mhz - freq_mhz) <= tol_mhz) {
            return &v;
        }
    }
    return nullptr;
}

}  // namespace leftseat::chart
