#pragma once

#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/obstacles.hpp"
#include "leftseat/chart/terrain.hpp"

#include <cstddef>
#include <cstdint>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace leftseat::chart {

enum class ApproachType : std::uint8_t {
    ILS = 0,
    RNAV_LPV = 1,
    RNAV_LNAV = 2,
    VOR_DME = 3,
};

enum class LpvCapability : std::uint8_t {
    LNAV_ONLY = 0,
    LPV_ACTIVE = 1,
};

[[nodiscard]] const char* approach_type_to_string(ApproachType t) noexcept;
[[nodiscard]] ApproachType approach_type_from_string(const std::string& s);

struct ApproachFix {
    std::string name;
    double lat_deg = 0.0;
    double lon_deg = 0.0;
    ApproachFixRole role = ApproachFixRole::IAF;
    double min_alt_msl_ft = 0.0;
    std::optional<double> dme_nm;

    [[nodiscard]] nlohmann::json to_json() const;
    static ApproachFix from_json(const nlohmann::json& j);
};

struct HoldingPattern {
    std::string fix_name;
    double fix_lat_deg = 0.0;
    double fix_lon_deg = 0.0;
    double inbound_course_true_deg = 0.0;
    double inbound_course_mag_deg = 0.0;
    LateralDirection turn_direction = LateralDirection::RIGHT;
    double leg_time_s = 60.0;
    std::optional<double> leg_length_nm;
    double min_alt_msl_ft = 3000.0;
    HoldingNavSource nav_source = HoldingNavSource::GPS;
    std::optional<std::string> vor_ident;
    std::optional<double> vor_freq_mhz;

    [[nodiscard]] nlohmann::json to_json() const;
    static HoldingPattern from_json(const nlohmann::json& j);
};

struct InstrumentApproachProcedure {
    std::string id;
    std::string airport_icao;
    std::string runway_end_id;
    ApproachType approach_type = ApproachType::RNAV_LPV;
    std::string title;
    std::vector<ApproachFix> iaf_fixes;
    std::vector<ApproachFix> final_legs;  // IF -> FAF -> [STEPDOWN...] -> MAP
    double final_course_true_deg = 0.0;
    double final_course_mag_deg = 0.0;
    double glidepath_deg = 3.0;
    std::optional<double> da_msl_ft;
    std::optional<double> mda_msl_ft;
    double min_vis_sm = 0.75;
    HoldingPattern missed_hold;
    std::optional<std::string> vor_ident;
    std::optional<double> vor_freq_mhz;
    VorToFrom vor_to_from_final = VorToFrom::FROM;
    std::optional<HoldingPattern> iaf_hold;

    [[nodiscard]] const ApproachFix* fix_by_role(ApproachFixRole role) const;
    [[nodiscard]] std::vector<ApproachFix> stepdown_fixes() const;
    [[nodiscard]] const ApproachFix& select_best_iaf(LatLon pos) const;

    [[nodiscard]] nlohmann::json to_json() const;
    static InstrumentApproachProcedure from_json(const nlohmann::json& j);
};

struct RnavGuidanceReading {
    bool valid = false;
    RnavGuidanceMode mode = RnavGuidanceMode::TERM;
    double cdi_dots = 0.0;
    bool gp_valid = false;
    double gp_dots = 0.0;
    double cross_track_m = 0.0;
    double dist_to_map_nm = 0.0;
    double full_scale_nm = 1.0;
};

[[nodiscard]] RnavGuidanceReading compute_rnav_guidance(
    const InstrumentApproachProcedure& proc,
    const GeoPosition& gps_pos,
    ApproachFixRole active_leg_role = ApproachFixRole::FINAL,
    LpvCapability lpv_capability = LpvCapability::LPV_ACTIVE);

class ProcedureCatalog {
public:
    explicit ProcedureCatalog(std::vector<InstrumentApproachProcedure> procedures = {});

    [[nodiscard]] std::size_t size() const noexcept { return procedures_.size(); }
    [[nodiscard]] bool empty() const noexcept { return procedures_.empty(); }
    [[nodiscard]] const std::vector<InstrumentApproachProcedure>& procedures() const noexcept {
        return procedures_;
    }

    [[nodiscard]] const InstrumentApproachProcedure* get(const std::string& procedure_id) const;
    [[nodiscard]] std::vector<const InstrumentApproachProcedure*> for_airport(
        const std::string& icao) const;
    [[nodiscard]] const InstrumentApproachProcedure* find(
        const std::string& icao,
        const std::optional<std::string>& runway_end_id = std::nullopt,
        const std::optional<ApproachType>& approach_type = std::nullopt) const;

    [[nodiscard]] nlohmann::json to_json() const;

private:
    std::vector<InstrumentApproachProcedure> procedures_;
    std::unordered_map<std::string, std::size_t> by_id_;
    std::unordered_map<std::string, std::vector<std::size_t>> by_airport_;
};

[[nodiscard]] ProcedureCatalog build_norcal_procedures(
    const std::map<std::string, Airport>& airports,
    const std::vector<VorBeacon>& vors = norcal_vors(),
    const TerrainGrid* terrain = nullptr,
    const ObstacleCatalog* obstacles = nullptr);

}  // namespace leftseat::chart
