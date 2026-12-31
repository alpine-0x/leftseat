#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/airspace.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/procedures.hpp"
#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/tracon.hpp"

#include <filesystem>
#include <map>
#include <string>
#include <vector>

namespace leftseat::chart {

class ChartWorld {
public:
    ChartWorld() = default;
    ChartWorld(const ChartWorld& other);
    ChartWorld& operator=(const ChartWorld& other);
    ChartWorld(ChartWorld&& other) noexcept;
    ChartWorld& operator=(ChartWorld&& other) noexcept;
    ~ChartWorld() = default;

    [[nodiscard]] static ChartWorld load_norcal(const std::filesystem::path& data_dir = "data");

    [[nodiscard]] const Airport* get_airport(const std::string& icao) const;
    [[nodiscard]] const VorBeacon* find_vor_by_freq(
        double freq_mhz, double tol_mhz = 0.025) const noexcept;

    std::map<std::string, Airport> airports;
    TerrainGrid terrain;
    ObstacleCatalog obstacles;
    AirspaceCatalog airspace;
    std::vector<VorBeacon> vors;
    ProcedureCatalog procedures;
    TraconSectorCatalog tracon;
};

}  // namespace leftseat::chart
