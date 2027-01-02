#include "leftseat/pilot/executive/flight_mission.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace leftseat::pilot::executive {

namespace {

std::string upper_copy(std::string s) {
    for (auto& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string title_copy(std::string s) {
    bool new_word = true;
    for (auto& ch : s) {
        const auto uch = static_cast<unsigned char>(ch);
        if (std::isalpha(uch)) {
            ch = static_cast<char>(new_word ? std::toupper(uch) : std::tolower(uch));
            new_word = false;
        } else {
            new_word = std::isspace(uch) != 0;
        }
    }
    return s;
}

std::string lower_copy(std::string s) {
    for (auto& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string replace_spaces(std::string s, char repl) {
    for (auto& ch : s) {
        if (ch == ' ') ch = repl;
    }
    return s;
}

std::string fmt_double(const char* fmt, double val) {
    char buf[64];
    if (std::strcmp(fmt, "%.2f") == 0) {
        (void)std::snprintf(buf, sizeof(buf), "%.2f", val);
    } else {
        (void)std::snprintf(buf, sizeof(buf), "%.0f", val);
    }
    return std::string(buf);
}

std::string fmt_int(const char* fmt, int val) {
    char buf[64];
    if (std::strcmp(fmt, "%03d") == 0) {
        (void)std::snprintf(buf, sizeof(buf), "%03d", val);
    } else if (std::strcmp(fmt, "%04d") == 0) {
        (void)std::snprintf(buf, sizeof(buf), "%04d", val);
    } else {
        (void)std::snprintf(buf, sizeof(buf), "%d", val);
    }
    return std::string(buf);
}

bool starts_with(const std::string& s, const char* prefix) {
    return s.rfind(prefix, 0) == 0;
}

std::string first_runway_end_id(const chart::Airport& ap) {
    if (ap.runways.empty()) {
        return "31";
    }
    return ap.runways.begin()->second.end_a.id;
}

template <std::size_t N>
std::string fixed_cstr(const char (&arr)[N]) {
    const std::size_t len = ::strnlen(arr, N);
    std::string s(arr, len);
    while (!s.empty() && s.back() == ' ') {
        s.pop_back();
    }
    return s;
}

bool adsb_runway_or_short_final_occupied(
    const chart::Airport& airport,
    const std::string& runway_end_id,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets) {
    const auto rwy_ref = airport.get_runway_by_end(runway_end_id);
    const auto& rwy = rwy_ref.runway;
    const auto& thr = rwy_ref.thr;
    for (const auto& tgt : adsb_targets) {
        if (chart::distance_m(
                chart::LatLon{tgt.lat_deg, tgt.lon_deg},
                chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}) > 10000.0) {
            continue;
        }
        const double agl_ft = static_cast<double>(tgt.alt_msl_ft) - thr.elevation_ft;
        if (agl_ft > 600.0) {
            continue;
        }
        const auto [along_m, cross_m] = rwy.local_frame(chart::LocalFrameQuery{
            runway_end_id,
            chart::LatLon{tgt.lat_deg, tgt.lon_deg},
            chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}},
        });
        if (along_m >= -120.0 && along_m <= (rwy.length_m() + 60.0) && std::abs(cross_m) <= 32.0 &&
            agl_ft <= 200.0) {
            return true;
        }
        if (along_m >= -2100.0 && along_m < -120.0 && std::abs(cross_m) <= 220.0 && agl_ft <= 580.0) {
            return true;
        }
    }
    return false;
}

bool adsb_traffic_ahead_for_spacing(
    const chart::Airport& airport,
    const std::string& runway_end_id,
    const std::vector<LsfbAdsbEntry_t>& adsb_targets) {
    const auto rwy_ref = airport.get_runway_by_end(runway_end_id);
    const auto& rwy = rwy_ref.runway;
    const auto& thr = rwy_ref.thr;
    for (const auto& tgt : adsb_targets) {
        if (chart::distance_m(
                chart::LatLon{tgt.lat_deg, tgt.lon_deg},
                chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}) > 10000.0) {
            continue;
        }
        const double agl_ft = static_cast<double>(tgt.alt_msl_ft) - thr.elevation_ft;
        if (agl_ft > 1200.0) {
            continue;
        }
        const auto [along_m, cross_m] = rwy.local_frame(chart::LocalFrameQuery{
            runway_end_id,
            chart::LatLon{tgt.lat_deg, tgt.lon_deg},
            chart::LatLonRef{chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg}},
        });
        if (along_m >= -120.0 && along_m <= (rwy.length_m() + 60.0) && std::abs(cross_m) <= 32.0 &&
            agl_ft <= 200.0) {
            return true;
        }
        if (along_m >= -3000.0 && along_m < -120.0 && std::abs(cross_m) <= 950.0 && agl_ft <= 900.0) {
            const double hdg_to_rwy =
                std::abs(chart::heading_diff_deg(tgt.track_deg, thr.heading_true_deg));
            if (hdg_to_rwy < 115.0) {
                return true;
            }
        }
    }
    return false;
}

std::tuple<std::string, std::string, std::string> resolve_runway_ground_nodes(
    const chart::Airport& airport,
    const std::string& runway_end_id,
    const std::optional<std::string>& runup_opt,
    const std::optional<std::string>& hold_opt,
    const std::optional<std::string>& lineup_opt) {
    auto resolve_one = [&](const std::optional<std::string>& explicit_id,
                           const std::string& preferred,
                           chart::NodeType ntype) -> std::string {
        if (explicit_id.has_value() && !explicit_id->empty()) {
            return *explicit_id;
        }
        if (airport.nodes.find(preferred) != airport.nodes.end()) {
            return preferred;
        }
        for (const auto& [nid, n] : airport.nodes) {
            if (n.node_type == ntype && n.runway_id.has_value() && *n.runway_id == runway_end_id) {
                return nid;
            }
        }
        for (const auto& [nid, n] : airport.nodes) {
            if (n.node_type == ntype) {
                return nid;
            }
        }
        return preferred;
    };

    return {
        resolve_one(runup_opt, "RUNUP_" + runway_end_id, chart::NodeType::RUNUP_PAD),
        resolve_one(hold_opt, "HOLD_" + runway_end_id, chart::NodeType::HOLD_SHORT),
        resolve_one(lineup_opt, "RWY_" + runway_end_id + "_LINEUP", chart::NodeType::RUNWAY_THRESHOLD),
    };
}

}  // namespace

// ---------------------------------------------------------------------------
// SyncAvionicsAndInstrumentsNode
// ---------------------------------------------------------------------------

SyncAvionicsAndInstrumentsNode::SyncAvionicsAndInstrumentsNode(
    std::string name_in, StateEstimator* estimator)
    : BTNode(std::move(name_in)), estimator_(estimator) {}

Status SyncAvionicsAndInstrumentsNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    if (!t0_.has_value()) {
        t0_ = now;
        if (bb.sensors.fisb_metar.has_value() &&
            (bb.sensors.fisb_metar->station_icao.empty() ||
             upper_copy(bb.sensors.fisb_metar->station_icao) == upper_copy(bb.departure_icao))) {
            bb.actuators.bus.kollsman_inhg = static_cast<float>(bb.sensors.fisb_metar->altimeter_inhg);
            bb.log_event("ALTIMETER_SET_" + fmt_double("%.2f", bb.actuators.bus.kollsman_inhg));
        }
        const double comp_hdg =
            (estimator_ != nullptr) ? estimator_->state().mag_compass_avg_deg : bb.sensors.mag_compass_deg;
        bb.actuators.dg_sync_heading_deg = comp_hdg;
        bb.actuators.bus.nav_lights = 1;
        bb.actuators.bus.taxi_light = 1;
        bb.log_event("DG_SYNCED_TO_COMPASS");
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (now - *t0_ >= 0.25) {
        bb.actuators.dg_sync_heading_deg.reset();
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void SyncAvionicsAndInstrumentsNode::reset() {
    BTNode::reset();
    t0_.reset();
}

// ---------------------------------------------------------------------------
// AtcTaxiClearanceNode
// ---------------------------------------------------------------------------

AtcTaxiClearanceNode::AtcTaxiClearanceNode(
    std::string name_in,
    const chart::Airport& airport,
    std::string runway_end_id,
    RadioClient* radio,
    bool use_atc,
    double timeout_s)
    : BTNode(std::move(name_in)),
      airport_(airport),
      runway_end_id_(std::move(runway_end_id)),
      radio_(radio),
      use_atc_(use_atc),
      timeout_s_(timeout_s) {}

Status AtcTaxiClearanceNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    if (!use_atc_ || radio_ == nullptr) {
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    const double now = bb.sensors.sim_time_s;
    if (!t0_.has_value()) {
        t0_ = now;
        if (airport_.frequencies.towered) {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now,
                    &airport_,
                    chart::RadioFacility::GROUND,
                    chart::RadioIntent::REQ_TAXI,
                    runway_end_id_,
                    {},
                    8.0,
                    {},
                    {},
                });
            bb.log_event("ATC_REQ_TAXI_" + airport_.icao);
        } else {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now,
                    &airport_,
                    chart::RadioFacility::CTAF,
                    chart::RadioIntent::CTAF_ADVISORY,
                    runway_end_id_,
                    airport_.icao + " traffic, " + radio_->callsign() + " taxiing from ramp to Runway " +
                        runway_end_id_ + ".",
                    8.0,
                    {},
                    {},
                });
            bb.log_event("CTAF_TAXI_" + airport_.icao);
            reset();
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
    }

    const std::string icao = upper_copy(airport_.icao);
    if (radio_->state().taxi_cleared_airports.count(icao) > 0) {
        if (const auto alt_opt = radio_->state().last_altimeter_inhg; alt_opt.has_value()) {
            bb.actuators.bus.kollsman_inhg = static_cast<float>(*alt_opt);
        }
        std::vector<std::string> assigned_route;
        if (const auto it = radio_->state().assigned_taxi_routes.find(icao);
            it != radio_->state().assigned_taxi_routes.end()) {
            assigned_route = it->second;
        }
        std::string hold_short = "Runway " + runway_end_id_;
        if (const auto it = radio_->state().assigned_hold_short.find(icao);
            it != radio_->state().assigned_hold_short.end()) {
            hold_short = it->second;
        }
        bb.assigned_taxi_route = assigned_route;
        std::string route_lbl = "Alpha";
        if (!assigned_route.empty()) {
            route_lbl.clear();
            for (std::size_t i = 0; i < assigned_route.size(); ++i) {
                if (i > 0) route_lbl += ", ";
                route_lbl += assigned_route[i];
            }
        }
        radio_->transmit(
            bb.actuators,
            RadioTransmitRequest{
                now,
                &airport_,
                chart::RadioFacility::GROUND,
                chart::RadioIntent::READBACK,
                runway_end_id_,
                "Runway " + runway_end_id_ + ", taxi via " + route_lbl + ", hold short " + hold_short + ", " +
                    radio_->callsign() + ".",
                0.0,
                {},
                {},
            });
        bb.log_event("ATC_TAXI_CLEARED_" + airport_.icao);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    if (now - *t0_ >= timeout_s_) {
        bb.log_event("ATC_TAXI_FALLBACK_" + airport_.icao);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void AtcTaxiClearanceNode::reset() {
    BTNode::reset();
    t0_.reset();
}

// ---------------------------------------------------------------------------
// HighAltitudeTakeoffLeanNode
// ---------------------------------------------------------------------------

HighAltitudeTakeoffLeanNode::HighAltitudeTakeoffLeanNode(std::string name_in)
    : BTNode(std::move(name_in)) {}

Status HighAltitudeTakeoffLeanNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double da_ft = control::estimate_density_altitude_ft(
        bb.sensors.altimeter_ft, bb.actuators.bus.kollsman_inhg, bb.sensors.oat_c);

    if (stage_ == HighDaLeanStage::INIT) {
        if (da_ft <= control::MixtureLeaningController::DA_THRESHOLD_FT) {
            bb.takeoff_mixture = 1.0;
            bb.takeoff_mixture_leaned = false;
            last_status = Status::SUCCESS;
            return Status::SUCCESS;
        }
        stage_ = HighDaLeanStage::SPOOL_UP;
        t0_ = bb.sensors.sim_time_s;
        ctrl_.reset(1.0);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RunupDiagnostics);
        bb.active_checklist = {chart::ChecklistId::HIGH_ALTITUDE_TAKEOFF_LEAN, {}};
        bb.actuators.bus.parking_brake = 1;
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.mixture = 1.0f;
        bb.log_event("HIGH_DA_LEAN_START_" + fmt_double("%.0f", da_ft) + "FT");
    }

    if (stage_ == HighDaLeanStage::SPOOL_UP) {
        bb.actuators.bus.parking_brake = 1;
        bb.actuators.bus.throttle = static_cast<float>(
            std::min(0.76, static_cast<double>(bb.actuators.bus.throttle) + 0.35 * bb.dt));
        bb.actuators.bus.mixture = 1.0f;
        if (bb.sensors.tach_rpm >= 2000.0 || (t0_.has_value() && bb.sensors.sim_time_s - *t0_ >= 3.5)) {
            stage_ = HighDaLeanStage::LEANING;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == HighDaLeanStage::LEANING) {
        bb.actuators.bus.parking_brake = 1;
        bb.actuators.bus.throttle = 0.76f;
        auto [st, done] = ctrl_.step_takeoff_lean(bb.sensors, bb.actuators, bb.dt);
        if (done) {
            double cmd_mix = st.commanded_mixture;
            // In extreme low-elevation heatwaves (>= 36C below 3500 ft MSL), retain rich evaporative cooling margin
            if (bb.sensors.oat_c >= 36.0 && bb.sensors.altimeter_ft < 3500.0) {
                cmd_mix = std::max(0.94, cmd_mix);
            }
            bb.takeoff_mixture = cmd_mix;
            bb.takeoff_mixture_leaned = st.leaned;
            bb.log_event("HIGH_DA_TAKEOFF_MIXTURE_LEANED_" + fmt_double("%.2f", cmd_mix));
            stage_ = HighDaLeanStage::IDLE_RETURN;
            t0_ = bb.sensors.sim_time_s;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    bb.actuators.bus.parking_brake = 1;
    bb.actuators.bus.throttle = static_cast<float>(
        std::max(0.16, static_cast<double>(bb.actuators.bus.throttle) - 0.45 * bb.dt));
    bb.actuators.bus.mixture = static_cast<float>(bb.takeoff_mixture);
    if (bb.sensors.tach_rpm <= 1250.0 || (t0_.has_value() && bb.sensors.sim_time_s - *t0_ >= 2.5)) {
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void HighAltitudeTakeoffLeanNode::reset() {
    BTNode::reset();
    ctrl_.reset();
    stage_ = HighDaLeanStage::INIT;
    t0_.reset();
}

// ---------------------------------------------------------------------------
// HoldShortClearanceNode
// ---------------------------------------------------------------------------

HoldShortClearanceNode::HoldShortClearanceNode(
    std::string name_in,
    const chart::Airport& airport,
    std::string runway_end_id,
    RadioClient* radio,
    bool use_atc,
    double min_pause_s,
    double max_wait_s)
    : BTNode(std::move(name_in)),
      airport_(airport),
      runway_end_id_(std::move(runway_end_id)),
      radio_(radio),
      use_atc_(use_atc),
      min_pause_s_(min_pause_s),
      max_wait_s_(max_wait_s) {}

Status HoldShortClearanceNode::tick(PilotBlackboard& bb) {
    bb.actuators.guidance.direct_surface_override = 1;
    const double now = bb.sensors.sim_time_s;
    bb.actuators.bus.parking_brake = 1;
    bb.actuators.bus.throttle = 0.14f;
    bb.actuators.bus.mixture = static_cast<float>(bb.takeoff_mixture);

    if (!t0_.has_value()) {
        t0_ = now;
        tx_sent_ = false;
        logged_wait_ = false;
    }

    const double elapsed = now - *t0_;
    const bool adsb_busy =
        adsb_runway_or_short_final_occupied(airport_, runway_end_id_, bb.sensors.adsb_targets);

    if (use_atc_ && radio_ != nullptr && !tx_sent_) {
        tx_sent_ = true;
        if (airport_.frequencies.towered) {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now,
                    &airport_,
                    chart::RadioFacility::TOWER,
                    chart::RadioIntent::REQ_TAKEOFF,
                    runway_end_id_,
                    {},
                    8.0,
                    {},
                    {},
                });
            bb.log_event("ATC_REQ_TAKEOFF_RWY_" + runway_end_id_);
        } else {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now,
                    &airport_,
                    chart::RadioFacility::CTAF,
                    chart::RadioIntent::CTAF_ADVISORY,
                    runway_end_id_,
                    airport_.icao + " traffic, " + radio_->callsign() + " holding short Runway " +
                        runway_end_id_ + ", departing when clear.",
                    8.0,
                    {},
                    {},
                });
        }
    }

    bool atc_cleared = true;
    if (use_atc_ && radio_ != nullptr && airport_.frequencies.towered) {
        const std::pair<std::string, std::string> key{upper_copy(airport_.icao), upper_copy(runway_end_id_)};
        atc_cleared = radio_->state().takeoff_cleared_keys.count(key) > 0;
        if (!atc_cleared && !radio_->state().hold_short_active && elapsed > 8.0 && elapsed < 10.0) {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now,
                    &airport_,
                    chart::RadioFacility::TOWER,
                    chart::RadioIntent::REQ_TAKEOFF,
                    runway_end_id_,
                    "",
                    5.0,
                    {},
                    {},
                });
        }
    }

    if (adsb_busy || !atc_cleared) {
        if (!logged_wait_ && elapsed >= 1.5) {
            logged_wait_ = true;
            bb.atc_hold_short_waited = true;
            bb.log_event("HOLDING_SHORT_FOR_TRAFFIC_RWY_" + runway_end_id_);
        }
        if (elapsed < max_wait_s_) {
            last_status = Status::RUNNING;
            return Status::RUNNING;
        }
    }

    if (elapsed < min_pause_s_) {
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (use_atc_ && radio_ != nullptr && !airport_.frequencies.towered) {
        radio_->transmit(
            bb.actuators,
            RadioTransmitRequest{
                now,
                &airport_,
                chart::RadioFacility::CTAF,
                chart::RadioIntent::CTAF_ADVISORY,
                runway_end_id_,
                airport_.icao + " traffic, " + radio_->callsign() + " departing Runway " + runway_end_id_ + ".",
                0.5,
                {},
                {},
            });
    }

    reset();
    last_status = Status::SUCCESS;
    return Status::SUCCESS;
}

void HoldShortClearanceNode::reset() {
    BTNode::reset();
    t0_.reset();
    tx_sent_ = false;
    logged_wait_ = false;
}

// ---------------------------------------------------------------------------
// TaxiRouteNode
// ---------------------------------------------------------------------------

TaxiRouteNode::TaxiRouteNode(
    std::string name_in,
    const chart::Airport& airport,
    StateEstimator& estimator,
    TaxiRouteEndpoints endpoints,
    chart::FlightPhase phase,
    chart::ChecklistRef checklist,
    std::optional<double> stop_before_m,
    control::TaxiStopPolicy stop_policy,
    double straight_speed_kt,
    double turn_speed_kt,
    chart::RunwayAccess allow_runway,
    TaxiLightsMode lights_mode,
    RadioClient* radio,
    AtcUsagePolicy atc_policy,
    AssignedRoutePolicy assigned_route_policy)
    : BTNode(std::move(name_in)),
      airport_(airport),
      estimator_(estimator),
      start_node_id_(std::move(endpoints.start_node_id)),
      goal_node_id_(std::move(endpoints.goal_node_id)),
      phase_(phase),
      checklist_(std::move(checklist)),
      stop_before_m_(stop_before_m),
      stop_policy_(stop_policy),
      straight_speed_kt_(straight_speed_kt),
      turn_speed_kt_(turn_speed_kt),
      allow_runway_(allow_runway),
      lights_mode_(lights_mode),
      radio_(radio),
      use_atc_(atc_policy == AtcUsagePolicy::USE_ATC),
      honor_assigned_route_(assigned_route_policy == AssignedRoutePolicy::HONOR_ASSIGNED) {}

std::unique_ptr<control::StanleyTaxiController> TaxiRouteNode::build_controller(
    const std::string& start_id,
    PilotBlackboard& bb,
    const std::vector<std::string>& pref_twys) const {
    auto route = airport_.route_a_star(chart::RouteAStarOptions{
        start_id,
        goal_node_id_,
        allow_runway_,
        12.0,
        pref_twys,
        blocked_taxiways_,
    });
    bb.active_taxi_route.clear();
    bb.active_taxi_route.reserve(route.size());
    for (const auto& n : route) {
        bb.active_taxi_route.push_back(n.id);
    }
    const auto surface_cls = (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                 ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                 : control::TaxiSurfaceClass::PAVED;
    return std::make_unique<control::StanleyTaxiController>(
        airport_,
        std::move(route),
        stop_before_m_,
        straight_speed_kt_,
        turn_speed_kt_,
        stop_policy_,
        surface_cls,
        bb.surface_contamination);
}

Status TaxiRouteNode::tick(PilotBlackboard& bb) {
    const auto& est = estimator_.state();
    const std::string icao = upper_copy(airport_.icao);
    if (!ctrl_) {
        std::vector<std::string> pref_twys;
        if (honor_assigned_route_ && radio_ != nullptr &&
            allow_runway_ == chart::RunwayAccess::EXCLUDE) {
            if (const auto it = radio_->state().assigned_taxi_routes.find(icao);
                it != radio_->state().assigned_taxi_routes.end()) {
                pref_twys = it->second;
                if (!pref_twys.empty()) {
                    bb.assigned_taxi_route = pref_twys;
                }
            }
        }
        ctrl_ = build_controller(start_node_id_, bb, pref_twys);
        (void)chart::transition_phase(bb.phase, phase_);
        bb.active_checklist = checklist_;
        bb.actuators.bus.mixture =
            static_cast<float>(bb.takeoff_mixture_leaned ? bb.takeoff_mixture : 1.0);
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.flaps_detent_deg = 0;
        if (lights_mode_ == TaxiLightsMode::TAXI) {
            bb.actuators.bus.taxi_light = 1;
            bb.actuators.bus.landing_light = 0;
            bb.actuators.bus.strobe_lights = 0;
        } else if (lights_mode_ == TaxiLightsMode::LINEUP) {
            bb.actuators.bus.taxi_light = 0;
            bb.actuators.bus.landing_light = 1;
            bb.actuators.bus.strobe_lights = 1;
        }
        bb.log_event("TAXI_START_" + start_node_id_ + "_TO_" + goal_node_id_);
    }

    std::optional<double> speed_cap_kt;
    if (!bb.sensors.adsb_targets.empty() && allow_runway_ == chart::RunwayAccess::EXCLUDE) {
        const auto advice = yield_advisor_.step(
            airport_, est, ctrl_->route(), ctrl_->active_segment_idx(), bb.sensors.adsb_targets);
        bb.ground_traffic_yield_active = advice.yield_active;
        if (advice.yield_active) {
            speed_cap_kt = advice.speed_cap_kt;
            if (!advice.threat_callsign.empty()) {
                bb.traffic_alert_level =
                    (speed_cap_kt.has_value() && *speed_cap_kt <= 0.05)
                        ? chart::TrafficAlertLevel::RA
                        : chart::TrafficAlertLevel::TA;
                bb.traffic_threat_callsign = advice.threat_callsign;
            }
            if (!yield_logged_) {
                yield_logged_ = true;
                bb.log_event(
                    "GROUND_TRAFFIC_YIELD_" + std::string(control::to_string(advice.reason)) + "_" +
                    advice.threat_callsign);
            }
            if (advice.reason == control::GroundYieldReason::HEAD_ON_BLOCKER &&
                !advice.head_on_blocked_edge.empty() &&
                blocked_taxiways_.count(advice.head_on_blocked_edge) == 0) {
                blocked_taxiways_.insert(advice.head_on_blocked_edge);
                const LsfbAdsbEntry_t* threat_tgt = nullptr;
                for (const auto& t : bb.sensors.adsb_targets) {
                    if (fixed_cstr(t.callsign) == advice.threat_callsign) {
                        threat_tgt = &t;
                        break;
                    }
                }
                const std::string cur_node = airport_.nearest_node_id(
                    chart::LatLon{est.lat_deg, est.lon_deg}, chart::RunwayAccess::INCLUDE);
                std::vector<std::string> cand_starts{cur_node};
                const auto& cur_route = ctrl_->route();
                const std::size_t seg = static_cast<std::size_t>(std::max(0, ctrl_->active_segment_idx()));
                for (std::size_t look_off : {1U, 2U}) {
                    if (seg + look_off < cur_route.size()) {
                        const std::string& nxt_id = cur_route[seg + look_off].id;
                        if (std::find(cand_starts.begin(), cand_starts.end(), nxt_id) == cand_starts.end() &&
                            airport_.nodes.find(nxt_id) != airport_.nodes.end()) {
                            cand_starts.push_back(nxt_id);
                        }
                    }
                }
                bool rerouted = false;
                for (const auto& s_id : cand_starts) {
                    try {
                        auto new_route = airport_.route_a_star(chart::RouteAStarOptions{
                            s_id,
                            goal_node_id_,
                            chart::RunwayAccess::EXCLUDE,
                            12.0,
                            {},
                            blocked_taxiways_,
                        });
                        auto new_seq = airport_.extract_taxiway_sequence(new_route);
                        const bool has_blocked = std::find(
                                                     new_seq.begin(),
                                                     new_seq.end(),
                                                     advice.head_on_blocked_edge) != new_seq.end();
                        if (new_route.size() >= 2 && !has_blocked) {
                            bool too_close = false;
                            if (threat_tgt != nullptr) {
                                for (const auto& n : new_route) {
                                    if (chart::distance_m(
                                            chart::LatLon{n.lat_deg, n.lon_deg},
                                            chart::LatLon{threat_tgt->lat_deg, threat_tgt->lon_deg}) <
                                        22.0) {
                                        too_close = true;
                                        break;
                                    }
                                }
                            }
                            if (too_close) {
                                continue;
                            }
                            std::vector<chart::AirportNode> prefix;
                            bool s_in_rem = false;
                            for (std::size_t k = seg + 1; k < cur_route.size(); ++k) {
                                if (cur_route[k].id == s_id) {
                                    s_in_rem = true;
                                    break;
                                }
                            }
                            if (s_in_rem) {
                                for (std::size_t k = seg + 1; k < cur_route.size(); ++k) {
                                    if (cur_route[k].id == s_id) {
                                        break;
                                    }
                                    prefix.push_back(cur_route[k]);
                                }
                            }
                            std::vector<chart::AirportNode> candidate_path = std::move(prefix);
                            candidate_path.insert(candidate_path.end(), new_route.begin(), new_route.end());
                            const auto& target_check =
                                (candidate_path.size() > 1 &&
                                 chart::distance_m(
                                     chart::LatLon{est.lat_deg, est.lon_deg},
                                     chart::LatLon{candidate_path[0].lat_deg, candidate_path[0].lon_deg}) <
                                     12.0)
                                    ? candidate_path[1]
                                    : candidate_path[0];
                            const double brg_next = chart::bearing_deg(chart::GeoSegment2D{
                                {est.lat_deg, est.lon_deg},
                                {target_check.lat_deg, target_check.lon_deg},
                            });
                            if (std::abs(chart::heading_diff_deg(brg_next, est.heading_true_deg)) <= 115.0) {
                                std::vector<chart::AirportNode> full_route;
                                if (chart::distance_m(
                                        chart::LatLon{est.lat_deg, est.lon_deg},
                                        chart::LatLon{candidate_path[0].lat_deg, candidate_path[0].lon_deg}) >
                                    4.0) {
                                    chart::AirportNode anchor;
                                    anchor.id = "_REROUTE_POS";
                                    anchor.node_type = chart::NodeType::TAXIWAY;
                                    anchor.lat_deg = est.lat_deg;
                                    anchor.lon_deg = est.lon_deg;
                                    full_route.push_back(std::move(anchor));
                                }
                                full_route.insert(
                                    full_route.end(), candidate_path.begin(), candidate_path.end());
                                const auto surface_cls =
                                    (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                        ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                        : control::TaxiSurfaceClass::PAVED;
                                ctrl_ = std::make_unique<control::StanleyTaxiController>(
                                    airport_,
                                    std::move(full_route),
                                    stop_before_m_,
                                    straight_speed_kt_,
                                    turn_speed_kt_,
                                    stop_policy_,
                                    surface_cls,
                                    bb.surface_contamination);
                                bb.active_taxi_route.clear();
                                for (const auto& n : candidate_path) {
                                    bb.active_taxi_route.push_back(n.id);
                                }
                                bb.log_event("GROUND_TRAFFIC_REROUTE_AVOID_" + advice.head_on_blocked_edge);
                                speed_cap_kt = 3.2;
                                rerouted = true;
                                break;
                            }
                        }
                    } catch (const std::exception&) {
                        continue;
                    }
                }
                if (!rerouted) {
                    blocked_taxiways_.erase(advice.head_on_blocked_edge);
                }
            }
        } else {
            yield_logged_ = false;
        }
    } else {
        bb.ground_traffic_yield_active = false;
    }

    if (use_atc_ && radio_ != nullptr && allow_runway_ == chart::RunwayAccess::EXCLUDE) {
        if (const auto it = radio_->state().assigned_hold_short.find(icao);
            it != radio_->state().assigned_hold_short.end()) {
            const std::string& hs_id = it->second;
            if (!hs_id.empty() && airport_.nodes.find(hs_id) != airport_.nodes.end() &&
                !radio_->state().continue_taxi_received) {
                const auto& hs_node = airport_.nodes.at(hs_id);
                const double d_hs = chart::distance_m(
                    chart::LatLon{est.lat_deg, est.lon_deg},
                    chart::LatLon{hs_node.lat_deg, hs_node.lon_deg});
                if (d_hs <= 22.0) {
                    speed_cap_kt = 0.0;
                    bb.ground_traffic_yield_active = true;
                }
            }
        }
    }

    const auto st = ctrl_->step(est, bb.actuators, bb.dt, speed_cap_kt);
    if (st.arrived) {
        bb.ground_traffic_yield_active = false;
        bb.log_event("TAXI_ARRIVED_" + goal_node_id_);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void TaxiRouteNode::reset() {
    BTNode::reset();
    ctrl_.reset();
    yield_advisor_.reset();
    blocked_taxiways_.clear();
    yield_logged_ = false;
}

// ---------------------------------------------------------------------------
// TakeoffAndClimbNode
// ---------------------------------------------------------------------------

TakeoffAndClimbNode::TakeoffAndClimbNode(
    std::string name_in,
    const chart::Airport& airport,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    std::string runway_end_id,
    double handoff_agl_ft,
    double obstacle_clearance_agl_ft)
    : BTNode(std::move(name_in)),
      airport_(airport),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      runway_end_id_(std::move(runway_end_id)),
      handoff_agl_ft_(handoff_agl_ft),
      obstacle_clearance_agl_ft_(obstacle_clearance_agl_ft) {}

Status TakeoffAndClimbNode::tick(PilotBlackboard& bb) {
    if (!ctrl_) {
        ctrl_ = std::make_unique<control::TakeoffController>(
            airport_,
            runway_end_id_,
            tecs_,
            lateral_,
            handoff_agl_ft_,
            bb.takeoff_mixture,
            obstacle_clearance_agl_ft_,
            bb.field_ops_mode,
            estimator_.state().weight_scale_factor,
            bb.surface_contamination);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::TakeoffRoll);
        bb.active_checklist = {chart::ChecklistId::TAKEOFF_AND_CLIMB, {}};
        bb.log_event("TAKEOFF_ROLL_RWY_" + runway_end_id_);
        last_sub_ = ctrl_->subphase();
    }

    const auto st = ctrl_->step(estimator_.state(), bb.actuators, bb.dt);
    if (!last_sub_.has_value() || st.subphase != *last_sub_) {
        last_sub_ = st.subphase;
        if (st.subphase == control::TakeoffSubphase::ROTATE) {
            bb.log_event("TAKEOFF_ROTATE_55_KIAS");
        } else if (st.subphase == control::TakeoffSubphase::GROUND_EFFECT_ACCEL) {
            bb.log_event("SOFT_FIELD_GROUND_EFFECT_ACCEL");
        } else if (st.subphase == control::TakeoffSubphase::CLIMB_VX) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::Climb);
            bb.log_event("LIFTOFF_CLIMB_VX");
        } else if (st.subphase == control::TakeoffSubphase::CLIMB_VY) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::Climb);
            bb.log_event("OBSTACLE_CLEAR_CLIMB_VY");
        } else if (st.subphase == control::TakeoffSubphase::ABORT_ROLL) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::AbortedTakeoff);
            bb.active_checklist = {chart::ChecklistId::ABORTED_TAKEOFF, {}};
            bb.abort_reason = chart::AbortReason::TAKEOFF_ROLL_ANOMALY;
            (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_TAKEOFF);
            bb.log_event(
                "ABORTED_TAKEOFF_" +
                std::string(control::to_string(
                    st.abort_reason.value_or(control::TakeoffAbortReason::INSUFFICIENT_ACCEL))));
        }
    }

    if (st.aborted) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::AbortedTakeoff);
        bb.abort_reason = chart::AbortReason::TAKEOFF_ROLL_ANOMALY;
        (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::ABORTED_TAKEOFF);
        bb.log_event("ABORTED_TAKEOFF_STOPPED");
        reset();
        last_status = Status::FAILURE;
        return Status::FAILURE;
    }

    if (st.complete) {
        bb.log_event("INITIAL_CLIMB_COMPLETE");
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void TakeoffAndClimbNode::reset() {
    BTNode::reset();
    ctrl_.reset();
    last_sub_.reset();
}

// ---------------------------------------------------------------------------
// CrossCountryEnrouteNode
// ---------------------------------------------------------------------------

CrossCountryEnrouteNode::CrossCountryEnrouteNode(
    std::string name_in,
    FlightPlan flight_plan,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    RadioClient* radio,
    bool use_atc,
    const chart::TerrainGrid* terrain,
    const chart::AirspaceCatalog* airspace,
    const std::map<std::string, chart::Airport>* airports_catalog,
    bool avoid_class_b)
    : BTNode(std::move(name_in)),
      plan_(std::move(flight_plan)),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      radio_(radio),
      use_atc_(use_atc),
      terrain_(terrain),
      airspace_(airspace),
      airports_catalog_(airports_catalog != nullptr ? *airports_catalog
                                                    : std::map<std::string, chart::Airport>{}),
      avoid_class_b_(avoid_class_b),
      waypoints_(plan_.waypoints),
      leg_start_lat_(plan_.departure.ref_lat_deg),
      leg_start_lon_(plan_.departure.ref_lon_deg) {}

std::pair<double, double> CrossCountryEnrouteNode::current_latlon() const noexcept {
    const auto& est = estimator_.state();
    const auto ll = estimator_.airport().enu_to_latlon(chart::EnuCoord{est.east_m, est.north_m});
    return {ll.lat_deg, ll.lon_deg};
}

Status CrossCountryEnrouteNode::tick(PilotBlackboard& bb) {
    EstimatedState est = estimator_.state();
    auto [ac_lat, ac_lon] = current_latlon();
    const auto& dest = plan_.destination;
    const double dest_pat_alt = dest.elevation_ft + dest.pattern_altitude_agl_ft;

    if (stage_ == XcStage::INIT) {
        stage_ = XcStage::CLIMB;
        wp_idx_ = 0;
        waypoints_ = plan_.waypoints;
        if (waypoints_.size() >= 2) {
            const double d_dep = chart::distance_m(
                chart::LatLon{ac_lat, ac_lon},
                chart::LatLon{plan_.departure.ref_lat_deg, plan_.departure.ref_lon_deg});
            if (d_dep > 3500.0) {
                wp_idx_ = 1;
            }
        }
        leg_start_lat_ = ac_lat;
        leg_start_lon_ = ac_lon;
        mixture_ctrl_.reset(bb.takeoff_mixture);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::Climb);
        bb.active_checklist = {chart::ChecklistId::CROSS_COUNTRY_CLIMB, {}};
        bb.log_event("XC_DEPARTING_" + plan_.departure.icao + "_TO_" + dest.icao);
    }

    if (airspace_ != nullptr && use_atc_ && radio_ != nullptr) {
        const double now_t = bb.sensors.sim_time_s;
        bb.bravo_cleared = !radio_->state().bravo_cleared_icaos.empty();

        std::vector<std::string> sorted_denied(
            radio_->state().bravo_denied_icaos.begin(), radio_->state().bravo_denied_icaos.end());
        std::sort(sorted_denied.begin(), sorted_denied.end());
        for (const auto& denied_icao : sorted_denied) {
            if (rerouted_bravo_icaos_.insert(denied_icao).second) {
                avoid_class_b_ = true;
                std::vector<RouteWaypoint> term_wps;
                for (const auto& w : waypoints_) {
                    if (starts_with(w.name, "OVERHEAD_") || starts_with(w.name, "TEARDROP_") ||
                        starts_with(w.name, "ENTRY45_") || starts_with(w.name, "DOWNWIND_")) {
                        term_wps.push_back(w);
                    }
                }
                if (term_wps.empty() && !waypoints_.empty()) {
                    term_wps.push_back(waypoints_.back());
                }
                const auto& goal_wp = term_wps.front();
                RoutePlanRequest req;
                req.start = {ac_lat, ac_lon, est.alt_msl_ft};
                req.goal = {goal_wp.lat_deg, goal_wp.lon_deg, dest_pat_alt};
                req.preferred_cruise_alt_ft = plan_.cruise_alt_msl_ft;
                req.terrain = terrain_;
                req.airspace = airspace_;
                req.airspace_filter = {true, false, radio_->state().charlie_comms_icaos};
                req.min_terrain_clearance_ft = 900.0;
                auto new_astar = plan_xc_route_3d(req);
                waypoints_ = std::move(new_astar);
                waypoints_.insert(waypoints_.end(), term_wps.begin(), term_wps.end());
                wp_idx_ = 0;
                leg_start_lat_ = ac_lat;
                leg_start_lon_ = ac_lon;
                bb.airspace_reroute_active = true;
                bb.log_event("ATC_BRAVO_DENIED_REROUTING_AROUND_SHELF");
            }
        }

        if ((now_t - last_airspace_check_t_) >= 0.5) {
            last_airspace_check_t_ = now_t;
            const double look_hdg =
                (est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
            auto [ue_l, un_l] = chart::heading_to_unit_en(look_hdg);
            auto [look_lat, look_lon] = chart::enu_to_latlon(
                chart::EnuCoord{4.8 * chart::M_PER_NM * ue_l, 4.8 * chart::M_PER_NM * un_l},
                chart::LatLonRef{chart::LatLon{ac_lat, ac_lon}});
            const double probe_alt =
                !avoid_class_b_ ? std::max(est.alt_msl_ft, plan_.cruise_alt_msl_ft) : est.alt_msl_ft;
            std::unordered_set<std::string> cleared_all = radio_->state().bravo_cleared_icaos;
            cleared_all.insert(
                radio_->state().charlie_comms_icaos.begin(),
                radio_->state().charlie_comms_icaos.end());
            const auto ahead_hits = airspace_->segment_penetrations(
                chart::GeoSegment3D{{ac_lat, ac_lon, est.alt_msl_ft}, {look_lat, look_lon, probe_alt}},
                chart::AirspaceAvoidanceFilter{!avoid_class_b_, true, cleared_all},
                chart::AirspaceSampleOptions{10, chart::PaddingOptions{200.0, 150.0}});
            for (const auto* shelf : ahead_hits) {
                const std::string prim = upper_copy(shelf->primary_icao.value_or(""));
                if (prim.empty() || requested_airspace_icaos_.count(prim) > 0 ||
                    cleared_all.count(prim) > 0) {
                    continue;
                }
                if (shelf->airspace_class == chart::AirspaceClass::B && avoid_class_b_) {
                    continue;
                }
                if (shelf->airspace_class == chart::AirspaceClass::C &&
                    radio_->state().radar_contact_active) {
                    continue;
                }
                if (shelf->airspace_class == chart::AirspaceClass::B ||
                    shelf->airspace_class == chart::AirspaceClass::C) {
                    if (const auto it = airports_catalog_.find(prim);
                        it != airports_catalog_.end() && it->second.frequencies.approach_mhz.has_value()) {
                        requested_airspace_icaos_.insert(prim);
                        if (radio_->state().radar_contact_active &&
                            radio_->state().active_sector_freq_mhz > 0.0) {
                            RadioFreqTransmitRequest freq_req;
                            freq_req.sim_time_s = now_t;
                            freq_req.freq_mhz = radio_->state().active_sector_freq_mhz;
                            freq_req.recipient = "NORCAL APPROACH";
                            freq_req.intent = chart::RadioIntent::REQ_AIRSPACE_TRANSITION;
                            freq_req.airport_icao = prim;
                            freq_req.min_repeat_s = 4.0;
                            radio_->transmit_on_freq(bb.actuators, freq_req);
                        } else {
                            radio_->transmit(
                                bb.actuators,
                                RadioTransmitRequest{
                                    now_t,
                                    &it->second,
                                    chart::RadioFacility::APPROACH,
                                    chart::RadioIntent::REQ_AIRSPACE_TRANSITION,
                                    "",
                                    "",
                                    4.0,
                                    {},
                                    {},
                                });
                        }
                        bb.log_event("ATC_REQ_AIRSPACE_TRANSITION_" + prim);
                        break;
                    }
                }
            }
        }
    }

    if (!bb.sensors.fisb_nexrad_cells.empty() &&
        (bb.sensors.sim_time_s - last_nexrad_check_t_) >= 2.0 &&
        (bb.sensors.sim_time_s - last_nexrad_reroute_t_) >= 25.0 &&
        !waypoints_.empty()) {
        last_nexrad_check_t_ = bb.sensors.sim_time_s;
        std::vector<RouteWaypoint> term_wps;
        for (const auto& w : waypoints_) {
            if (starts_with(w.name, "OVERHEAD_") || starts_with(w.name, "TEARDROP_") ||
                starts_with(w.name, "ENTRY45_") || starts_with(w.name, "DOWNWIND_")) {
                term_wps.push_back(w);
            }
        }
        if (term_wps.empty()) {
            term_wps.push_back(waypoints_.back());
        }
        std::vector<chart::LatLon> rem_pts;
        rem_pts.push_back(chart::LatLon{ac_lat, ac_lon});
        for (std::size_t k = std::min(wp_idx_, waypoints_.size() - 1); k < waypoints_.size(); ++k) {
            rem_pts.push_back(chart::LatLon{waypoints_[k].lat_deg, waypoints_[k].lon_deg});
        }
        const double gs_est = std::max(75.0, est.groundspeed_kt);
        if (route_intersects_advecting_nexrad(
                rem_pts, plan_.cruise_alt_msl_ft, bb.sensors.fisb_nexrad_cells, gs_est, 38.0, 2.8)) {
            std::unordered_set<std::string> cleared_all;
            if (use_atc_ && radio_ != nullptr) {
                cleared_all = radio_->state().bravo_cleared_icaos;
                cleared_all.insert(
                    radio_->state().charlie_comms_icaos.begin(),
                    radio_->state().charlie_comms_icaos.end());
            }
            const auto& goal_wp = term_wps.front();
            RoutePlanRequest wx_req;
            wx_req.start = {ac_lat, ac_lon, est.alt_msl_ft};
            wx_req.goal = {goal_wp.lat_deg, goal_wp.lon_deg, dest_pat_alt};
            wx_req.preferred_cruise_alt_ft = plan_.cruise_alt_msl_ft;
            wx_req.terrain = terrain_;
            wx_req.airspace = airspace_;
            wx_req.airspace_filter = {avoid_class_b_, false, cleared_all};
            wx_req.min_terrain_clearance_ft = 900.0;
            wx_req.max_ceiling_ft = 11500.0;
            wx_req.cell_size_m = 2500.0;
            wx_req.lateral_pad_m = 650.0;
            wx_req.wind = {est.wind_east_mps, est.wind_north_mps};
            wx_req.nexrad_cells = bb.sensors.fisb_nexrad_cells;
            wx_req.groundspeed_est_kt = gs_est;
            auto wx_astar = plan_xc_route_3d(wx_req);
            if (!wx_astar.empty()) {
                waypoints_ = std::move(wx_astar);
                waypoints_.insert(waypoints_.end(), term_wps.begin(), term_wps.end());
                wp_idx_ = 0;
                leg_start_lat_ = ac_lat;
                leg_start_lon_ = ac_lon;
                last_nexrad_reroute_t_ = bb.sensors.sim_time_s;
                bb.storm_avoidance_active = true;
                bb.log_event("NEXRAD_4D_CONVECTIVE_REROUTE");
            }
        }
    }

    const RouteWaypoint* wp = &waypoints_[std::min(wp_idx_, waypoints_.size() - 1)];
    bb.active_waypoint = wp->name;
    const double dist_to_wp_m = chart::distance_m(
        chart::LatLon{ac_lat, ac_lon}, chart::LatLon{wp->lat_deg, wp->lon_deg});
    const double dist_to_entry_m = chart::distance_m(
        chart::LatLon{ac_lat, ac_lon},
        chart::LatLon{plan_.pattern_entry_lat_deg, plan_.pattern_entry_lon_deg});
    const double dist_to_dest_m = chart::distance_m(
        chart::LatLon{ac_lat, ac_lon}, chart::LatLon{dest.ref_lat_deg, dest.ref_lon_deg});

    const auto c1_chk = estimator_.airport().latlon_to_enu(chart::LatLon{leg_start_lat_, leg_start_lon_});
    const auto c2_chk = estimator_.airport().latlon_to_enu(chart::LatLon{wp->lat_deg, wp->lon_deg});
    auto proj = chart::project_onto_segment_m(
        chart::EnuCoord{est.east_m, est.north_m}, chart::EnuSegment{c1_chk, c2_chk});
    bool passed_wp = (proj.seg_len_m > 100.0) &&
                     (proj.along_m >=
                      proj.seg_len_m - std::max(250.0, wp->capture_radius_m * 0.6));

    if (wp_idx_ + 1 < waypoints_.size() && (dist_to_wp_m <= wp->capture_radius_m || passed_wp)) {
        leg_start_lat_ = passed_wp ? ac_lat : wp->lat_deg;
        leg_start_lon_ = passed_wp ? ac_lon : wp->lon_deg;
        wp_idx_ += 1;
        wp = &waypoints_[wp_idx_];
        bb.log_event("XC_WAYPOINT_" + wp->name);
        passed_wp = false;
    }

    if (!switched_ref_ && dist_to_dest_m <= 14000.0) {
        switched_ref_ = true;
        estimator_.set_reference_airport(dest);
        est = estimator_.state();
        bb.log_event("XC_REF_SWITCHED_" + dest.icao);
    }

    if (dist_to_dest_m <= 37000.0) {
        if (!ils_tuned_) {
            ils_tuned_ = true;
            const auto rwy_ref = dest.get_runway_by_end(plan_.destination_runway_id);
            if (rwy_ref.thr.ils.has_value()) {
                bb.actuators.bus.nav_freq_mhz = static_cast<float>(rwy_ref.thr.ils->freq_mhz);
                bb.actuators.bus.obs_deg = static_cast<float>(rwy_ref.thr.ils->course_mag_deg);
                bb.log_event(
                    "ILS_TUNED_" + rwy_ref.thr.ils->ident + "_" +
                    fmt_double("%.2f", rwy_ref.thr.ils->freq_mhz));
            }
        }
    }

    if (dist_to_dest_m <= 18500.0) {
        if ((!dest_baro_synced_) && bb.sensors.fisb_metar.has_value() &&
            upper_copy(bb.sensors.fisb_metar->station_icao) == upper_copy(dest.icao)) {
            dest_baro_synced_ = true;
            bb.actuators.bus.kollsman_inhg = static_cast<float>(bb.sensors.fisb_metar->altimeter_inhg);
            bb.log_event("DEST_ALTIMETER_SET_" + fmt_double("%.2f", bb.actuators.bus.kollsman_inhg));
        }

        if ((!inbound_called_) && use_atc_ && radio_ != nullptr &&
            (!radio_->state().radar_contact_active) && (!radio_->state().radar_vector_active)) {
            inbound_called_ = true;
            if (dest.frequencies.towered) {
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &dest,
                        chart::RadioFacility::TOWER,
                        chart::RadioIntent::REPORT_INBOUND,
                        plan_.destination_runway_id,
                        {},
                        8.0,
                        {},
                        {},
                    });
                bb.log_event("ATC_INBOUND_" + dest.icao);
            } else {
                const auto rwy_ref = dest.get_runway_by_end(plan_.destination_runway_id);
                const std::string pat_lbl =
                    (rwy_ref.thr.traffic_pattern == chart::LateralDirection::RIGHT) ? "right" : "left";
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &dest,
                        chart::RadioFacility::CTAF,
                        chart::RadioIntent::CTAF_ADVISORY,
                        plan_.destination_runway_id,
                        dest.icao + " traffic, " + radio_->callsign() + " 10 miles inbound, entering " +
                            pat_lbl + " downwind Runway " + plan_.destination_runway_id + ".",
                        8.0,
                        {},
                        {},
                    });
                bb.log_event("CTAF_INBOUND_" + dest.icao);
            }
        }
    }

    const bool in_pattern_entry_wp =
        starts_with(wp->name, "OVERHEAD_") || starts_with(wp->name, "TEARDROP_") ||
        starts_with(wp->name, "ENTRY45_") || starts_with(wp->name, "DOWNWIND_");
    const bool is_enroute_shelf_step = wp->is_shelf_step && (!in_pattern_entry_wp);
    double cruise_alt = is_enroute_shelf_step ? wp->target_alt_msl_ft : plan_.cruise_alt_msl_ft;

    double airspace_alt_cap_ft = 1e9;
    if (airspace_ != nullptr) {
        std::unordered_set<std::string> cleared_all;
        if (use_atc_ && radio_ != nullptr) {
            cleared_all = radio_->state().bravo_cleared_icaos;
            cleared_all.insert(
                radio_->state().charlie_comms_icaos.begin(),
                radio_->state().charlie_comms_icaos.end());
        }
        const std::pair<bool, std::size_t> cap_key{avoid_class_b_, cleared_all.size()};
        const double cap_t = bb.sensors.sim_time_s;
        if (std::abs(cap_t - last_airspace_cap_t_) >= 0.25 || cap_key != cached_airspace_cap_key_) {
            last_airspace_cap_t_ = cap_t;
            cached_airspace_cap_key_ = cap_key;
            double cap_ft = 1e9;
            const double look_hdg_cap =
                (est.groundspeed_kt > 15.0) ? est.track_true_deg : est.heading_true_deg;
            auto [ue_c, un_c] = chart::heading_to_unit_en(look_hdg_cap);
            for (double d_probe_m : {0.0, 2800.0, 5600.0}) {
                double p_lat = ac_lat;
                double p_lon = ac_lon;
                if (d_probe_m > 0.0) {
                    auto [plat, plon] = chart::enu_to_latlon(
                        chart::EnuCoord{d_probe_m * ue_c, d_probe_m * un_c},
                        chart::LatLonRef{chart::LatLon{ac_lat, ac_lon}});
                    p_lat = plat;
                    p_lon = plon;
                }
                for (const auto& shelf : airspace_->shelves()) {
                    if (shelf.airspace_class == chart::AirspaceClass::B) {
                        if ((!avoid_class_b_) ||
                            cleared_all.count(upper_copy(shelf.primary_icao.value_or(""))) > 0) {
                            continue;
                        }
                    } else if (shelf.airspace_class != chart::AirspaceClass::RESTRICTED) {
                        continue;
                    }
                    if (shelf.floor_is_surface || shelf.floor_msl_ft <= 500.0) {
                        continue;
                    }
                    if (shelf.contains_2d(chart::LatLon{p_lat, p_lon}, chart::PaddingOptions{500.0, 0.0})) {
                        if (est.alt_msl_ft < shelf.floor_msl_ft + 150.0) {
                            cap_ft = std::min(cap_ft, shelf.floor_msl_ft - 250.0);
                        }
                    }
                }
            }
            cached_airspace_cap_ft_ = cap_ft;
        }
        airspace_alt_cap_ft = cached_airspace_cap_ft_;
    }
    cruise_alt = std::min(cruise_alt, airspace_alt_cap_ft);
    if (bb.icing_ceiling_msl_ft.has_value()) {
        cruise_alt = std::min(cruise_alt, std::max(dest_pat_alt, *bb.icing_ceiling_msl_ft));
    }

    const bool near_terminal_entry =
        (starts_with(wp->name, "OVERHEAD_") || starts_with(wp->name, "TEARDROP_") ||
         starts_with(wp->name, "DOWNWIND_")) &&
        dist_to_dest_m <= 6500.0;
    if (stage_ == XcStage::CLIMB) {
        if (dist_to_entry_m <= plan_.top_of_descent_dist_m || near_terminal_entry) {
            stage_ = XcStage::DESCENT;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::ApproachAndLanding);
            bb.active_checklist = {chart::ChecklistId::CROSS_COUNTRY_DESCENT, {}};
            bb.log_event("XC_TOP_OF_DESCENT_" + dest.icao);
        } else if (est.alt_msl_ft >= cruise_alt - 65.0) {
            stage_ = XcStage::CRUISE;
            cruise_stable_s_ = 0.0;
            bb.active_checklist = {chart::ChecklistId::CRUISE_NAVIGATION, {}};
            bb.log_event("XC_LEVEL_CRUISE_" + fmt_double("%.0f", cruise_alt) + "FT");
        }
    } else if (stage_ == XcStage::CRUISE) {
        if (!is_enroute_shelf_step && std::abs(est.alt_msl_ft - plan_.cruise_alt_msl_ft) < 60.0 &&
            std::abs(est.ias_kt - plan_.cruise_ias_kt) < 7.0) {
            cruise_stable_s_ += bb.dt;
            if (cruise_stable_s_ >= 1.5 && bb.phase != chart::FlightPhase::CruiseNavigation) {
                (void)chart::transition_phase(bb.phase, chart::FlightPhase::CruiseNavigation);
            }
        } else if (is_enroute_shelf_step && bb.phase == chart::FlightPhase::CruiseNavigation) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::Climb);
        }
        if (dist_to_entry_m <= plan_.top_of_descent_dist_m || near_terminal_entry) {
            stage_ = XcStage::DESCENT;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::ApproachAndLanding);
            bb.active_checklist = {chart::ChecklistId::CROSS_COUNTRY_DESCENT, {}};
            bb.log_event("XC_TOP_OF_DESCENT_" + dest.icao);
        }
    }

    if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
        bb.actuators.bus.flaps_detent_deg = 0;
    }
    bb.actuators.bus.landing_light = 0;

    const double leg_bearing_true =
        (dist_to_wp_m > 50.0)
            ? chart::bearing_deg(chart::GeoSegment2D{{ac_lat, ac_lon}, {wp->lat_deg, wp->lon_deg}})
            : est.heading_true_deg;
    const std::optional<double> vec_hdg_mag =
        (use_atc_ && radio_ != nullptr && radio_->state().radar_vector_active)
            ? radio_->state().vector_heading_mag_deg
            : std::nullopt;
    const bool vec_active = vec_hdg_mag.has_value();
    const std::optional<double> vec_hdg_true =
        vec_hdg_mag.has_value()
            ? std::optional<double>(chart::wrap_360(
                  *vec_hdg_mag + estimator_.airport().mag_variation_deg))
            : std::nullopt;

    const auto avoid_cmd = traffic_supervisor_.step(
        est,
        bb.sensors.adsb_targets,
        vec_hdg_true.value_or(leg_bearing_true),
        450.0);
    bb.traffic_alert_level = avoid_cmd.alert_level;
    bb.traffic_threat_callsign = avoid_cmd.threat_callsign;
    bb.traffic_cpa_nm = avoid_cmd.cpa_nm;
    bb.traffic_cpa_time_s = avoid_cmd.cpa_time_s;
    bb.traffic_avoidance_active = avoid_cmd.active;

    if (avoid_cmd.active && avoid_cmd.avoid_heading_true_deg.has_value()) {
        const std::string geom_str(control::to_string(avoid_cmd.geometry));
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::TrafficAvoidance);
        bb.active_checklist = {chart::ChecklistId::FAR91113, geom_str};
        if (!avoid_was_active_ || avoid_cmd.threat_callsign != avoid_logged_callsign_) {
            avoid_was_active_ = true;
            avoid_logged_callsign_ = avoid_cmd.threat_callsign;
            bb.log_event("FAR91113_AVOID_" + geom_str + "_" + avoid_cmd.threat_callsign);
        }
        double avoid_alt = std::min(cruise_alt + avoid_cmd.avoid_alt_offset_ft, airspace_alt_cap_ft);
        if (terrain_ != nullptr) {
            avoid_alt = std::max(
                avoid_alt, terrain_->elevation_ft(chart::LatLon{ac_lat, ac_lon}) + 700.0);
        }
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                plan_.cruise_ias_kt,
                avoid_alt,
                std::nullopt,
                control::TecsLimits{-500.0, 650.0, -5.0, 10.0, 0.0, 1.0},
            });
        (void)lateral_.track_heading(
            est,
            bb.actuators,
            bb.dt,
            *avoid_cmd.avoid_heading_true_deg,
            control::HeadingReference::GROUND_TRACK,
            25.0);
        last_status = Status::RUNNING;
        return Status::RUNNING;
    } else if (avoid_was_active_) {
        avoid_was_active_ = false;
        avoid_logged_callsign_.clear();
        leg_start_lat_ = ac_lat;
        leg_start_lon_ = ac_lon;
        cruise_stable_s_ = 0.0;
        bb.log_event("FAR91113_TRAFFIC_CLEAR_RESUMING_COURSE");
        if (stage_ == XcStage::CRUISE) {
            (void)chart::transition_phase(
                bb.phase,
                (std::abs(est.alt_msl_ft - plan_.cruise_alt_msl_ft) < 55.0)
                    ? chart::FlightPhase::CruiseNavigation
                    : chart::FlightPhase::Climb);
        }
    }

    if (vec_active && vec_hdg_true.has_value() && radio_ != nullptr) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RadarVectors);
        bb.active_checklist = {chart::ChecklistId::TERMINAL_RADAR_VECTORS, {}};
        if (!vector_logged_) {
            vector_logged_ = true;
            const int hdg_i = static_cast<int>(
                std::lround(radio_->state().vector_heading_mag_deg.value_or(0.0)));
            bb.log_event("TRACON_RADAR_VECTORS_HDG_" + fmt_int("%03d", hdg_i));
        }
        double vec_alt = radio_->state().vector_alt_msl_ft.value_or(cruise_alt);
        if (terrain_ != nullptr && dist_to_dest_m > 3.5 * chart::M_PER_NM) {
            if ((bb.sensors.sim_time_s - last_vec_taws_t_) >= 0.5) {
                last_vec_taws_t_ = bb.sensors.sim_time_s;
                auto [ue_v, un_v] = chart::heading_to_unit_en(*vec_hdg_true);
                const auto look_v = chart::enu_to_latlon(
                    chart::EnuCoord{3.0 * chart::M_PER_NM * ue_v, 3.0 * chart::M_PER_NM * un_v},
                    chart::LatLonRef{chart::LatLon{ac_lat, ac_lon}});
                cached_vec_terr_ft_ = terrain_->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{{ac_lat, ac_lon}, look_v}, 10, 0.012);
            }
            const double taws_floor = cached_vec_terr_ft_ + 650.0;
            if (vec_alt < taws_floor) {
                vec_alt = taws_floor;
            }
        }
        const double dest_mix =
            (dest.elevation_ft < 3000.0) ? 1.0 : std::max(0.72, bb.takeoff_mixture);
        bb.actuators.bus.mixture = static_cast<float>(
            std::min(dest_mix, static_cast<double>(bb.actuators.bus.mixture) + 0.08 * bb.dt));
        bb.actuators.bus.carb_heat = (vec_alt < est.alt_msl_ft - 150.0) ? 1 : 0;
        const double vec_ias = (dist_to_dest_m <= 24000.0) ? 82.0 : plan_.cruise_ias_kt;
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                vec_ias,
                vec_alt,
                std::nullopt,
                control::TecsLimits{-700.0, 650.0, -6.5, 9.5, 0.0, 1.0},
            });
        (void)lateral_.track_heading(
            est, bb.actuators, bb.dt, *vec_hdg_true, control::HeadingReference::GROUND_TRACK, 22.0);
        if (radio_->state().vector_cleared_approach) {
            const auto rwy_ref = dest.get_runway_by_end(plan_.destination_runway_id);
            const auto [al_v, cr_v] = rwy_ref.runway.local_frame(chart::LocalFrameQuery{
                plan_.destination_runway_id,
                chart::LatLon{ac_lat, ac_lon},
                chart::LatLonRef{chart::LatLon{dest.ref_lat_deg, dest.ref_lon_deg}},
            });
            const bool loc_close = (est.ils_valid && std::abs(est.ils_loc_dots) <= 2.1) ||
                                   (std::abs(cr_v) <= 2200.0 && al_v <= -4000.0);
            if (rwy_ref.thr.ils.has_value()) {
                if (loc_close) {
                    radio_->mutable_state().radar_vector_active = false;
                    radio_->mutable_state().vector_cleared_approach = false;
                    estimator_.set_reference_airport(dest);
                    bb.ils_approach_active = true;
                    bb.actuators.bus.carb_heat = 0;
                    bb.log_event("TRACON_VECTOR_CAPTURED_ILS_" + dest.icao + "_" + plan_.destination_runway_id);
                    reset();
                    last_status = Status::SUCCESS;
                    return Status::SUCCESS;
                }
            } else if (loc_close || dist_to_dest_m <= 16500.0) {
                radio_->mutable_state().radar_vector_active = false;
                radio_->mutable_state().vector_cleared_approach = false;
                leg_start_lat_ = ac_lat;
                leg_start_lon_ = ac_lon;
                wp_idx_ = waypoints_.size() - 1;
                bb.actuators.bus.carb_heat = 0;
                bb.log_event(
                    "TRACON_VECTOR_RELEASED_APPROACH_" + dest.icao + "_" + plan_.destination_runway_id);
            }
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    } else {
        vector_logged_ = false;
    }

    const double va_ias_cap =
        bb.turbulence_va_mode_active
            ? std::min(95.0, 86.5 * std::max(1.0, est.weight_scale_factor))
            : 140.0;

    if (stage_ == XcStage::CLIMB) {
        bb.actuators.bus.carb_heat = 0;
        if (bb.thermal_climb_active) {
            bb.actuators.bus.mixture = std::max(0.96f, static_cast<float>(bb.takeoff_mixture));
            const double cool_ias =
                std::min(va_ias_cap, std::max(88.0, 86.0 * std::max(1.0, est.weight_scale_factor)));
            const double max_thr = (est.wheel_agl_ft >= 400.0) ? 0.90 : 1.0;
            (void)tecs_.step(
                est,
                bb.actuators,
                bb.dt,
                control::TecsTargets{
                    cool_ias,
                    cruise_alt,
                    std::nullopt,
                    control::TecsLimits{80.0, 380.0, -1.0, 9.0, 0.72, max_thr},
                    control::EngineCondition::OPERATING,
                    control::TecsPriority::SPEED_PRIORITY,
                });
        } else {
            bb.actuators.bus.mixture = static_cast<float>(bb.takeoff_mixture);
            const double climb_ias = std::min(va_ias_cap, (est.flaps_deg > 12.0) ? 75.0 : 76.0);
            (void)tecs_.step(
                est,
                bb.actuators,
                bb.dt,
                control::TecsTargets{
                    climb_ias,
                    cruise_alt,
                    std::nullopt,
                    control::TecsLimits{150.0, 750.0, 0.0, 11.5, 0.95, 1.0},
                    control::EngineCondition::OPERATING,
                    control::TecsPriority::SPEED_PRIORITY,
                });
        }
        const bool climb_steady = std::abs(est.roll_deg) < 2.2 && std::abs(est.yaw_rate_dps) < 1.0 &&
                                  std::abs(est.ias_dot_mps2) < 0.22 && est.wheel_agl_ft > 500.0;
        if (climb_steady) {
            level_unaccel_s_ += bb.dt;
        } else {
            level_unaccel_s_ = std::max(0.0, level_unaccel_s_ - 1.5 * bb.dt);
        }
        if (level_unaccel_s_ >= 3.5 && (bb.sensors.sim_time_s - last_dg_sync_t_) >= 180.0) {
            const double delta_deg = chart::heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg);
            if (std::abs(delta_deg) <= 8.0) {
                bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg;
                last_dg_sync_t_ = bb.sensors.sim_time_s;
                bb.log_event("XC_CLIMB_DG_SYNCED");
            } else {
                bb.actuators.dg_sync_heading_deg.reset();
            }
        } else {
            bb.actuators.dg_sync_heading_deg.reset();
        }
    } else if (stage_ == XcStage::CRUISE) {
        if (carb_heat_timer_s_ > 0.0 && !bb.thermal_climb_active) {
            carb_heat_timer_s_ = std::max(0.0, carb_heat_timer_s_ - bb.dt);
            bb.actuators.bus.carb_heat = 1;
            if (carb_heat_timer_s_ <= 0.0) {
                carb_heat_cooldown_s_ = 12.0;
            }
        } else {
            bb.actuators.bus.carb_heat = 0;
            if (carb_heat_cooldown_s_ > 0.0) {
                carb_heat_cooldown_s_ = std::max(0.0, carb_heat_cooldown_s_ - bb.dt);
            }
            if (!bb.thermal_climb_active && !mixture_ctrl_.is_sweeping() &&
                carb_heat_cooldown_s_ <= 0.0 && est.oat_c < 25.0 &&
                est.ias_kt > 70.0 &&
                ((bb.actuators.bus.throttle >= 0.82f && est.rpm < 2130.0) ||
                 (bb.actuators.bus.throttle >= 0.92f && est.rpm < 2200.0))) {
                carb_heat_timer_s_ = 22.0;
                bb.actuators.bus.carb_heat = 1;
                bb.log_event("CRUISE_CARB_ICE_DETECTED_HEAT_ON");
            }
        }

        if (bb.thermal_climb_active) {
            bb.actuators.bus.mixture = std::max(bb.actuators.bus.mixture, 0.96f);
        } else if (!bb.actuators.bus.carb_heat) {
            AvionicsSensorInput lean_sensors = bb.sensors;
            if (est.static_port_blocked) {
                lean_sensors.altimeter_ft = est.alt_msl_ft;
            }
            const auto mix_st = mixture_ctrl_.step_cruise_lean(lean_sensors, bb.actuators, bb.dt);
            if (mix_st.leaned && !lean_logged_) {
                lean_logged_ = true;
                bb.cruise_mixture_leaned = true;
                bb.log_event(
                    "CRUISE_MIXTURE_LEANED_PEAK_EGT_" + fmt_double("%.2f", mix_st.commanded_mixture));
            }
        }
        double cruise_ias = std::min(plan_.cruise_ias_kt, va_ias_cap);
        if (est.flaps_deg > 12.0) {
            cruise_ias = std::min(cruise_ias, 75.0);
        } else if (est.flaps_deg > 2.0) {
            cruise_ias = std::min(cruise_ias, 98.0);
        }
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                cruise_ias,
                cruise_alt,
                std::nullopt,
                control::TecsLimits{-500.0, 500.0, -5.0, 9.0, 0.0, 1.0},
            });

        const bool level_steady = std::abs(est.roll_deg) < 2.5 && std::abs(est.yaw_rate_dps) < 1.2 &&
                                  std::abs(est.ias_dot_mps2) < 0.25 && std::abs(est.vsi_fpm) < 150.0;
        if (level_steady) {
            level_unaccel_s_ += bb.dt;
        } else {
            level_unaccel_s_ = std::max(0.0, level_unaccel_s_ - 2.0 * bb.dt);
        }
        if (level_unaccel_s_ >= 3.5 && (bb.sensors.sim_time_s - last_dg_sync_t_) >= 180.0) {
            const double delta_deg = chart::heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg);
            if (std::abs(delta_deg) <= 6.0) {
                bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg;
                last_dg_sync_t_ = bb.sensors.sim_time_s;
                bb.log_event("XC_CRUISE_DG_SYNCED");
            } else {
                bb.actuators.dg_sync_heading_deg.reset();
            }
        } else {
            bb.actuators.dg_sync_heading_deg.reset();
        }
    } else {
        const bool desc_steady = std::abs(est.roll_deg) < 2.5 && std::abs(est.yaw_rate_dps) < 1.2 &&
                                 std::abs(est.ias_dot_mps2) < 0.22 && std::abs(est.vsi_fpm) < 650.0;
        if (desc_steady) {
            level_unaccel_s_ += bb.dt;
        } else {
            level_unaccel_s_ = std::max(0.0, level_unaccel_s_ - 1.5 * bb.dt);
        }
        if (level_unaccel_s_ >= 3.0 && (bb.sensors.sim_time_s - last_dg_sync_t_) >= 120.0) {
            const double delta_deg = chart::heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg);
            if (std::abs(delta_deg) <= 8.0) {
                bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg;
                last_dg_sync_t_ = bb.sensors.sim_time_s;
                bb.log_event("XC_DESCENT_DG_SYNCED");
            } else {
                bb.actuators.dg_sync_heading_deg.reset();
            }
        } else {
            bb.actuators.dg_sync_heading_deg.reset();
        }

        const double dest_mix =
            (dest.elevation_ft < 3000.0) ? 1.0 : std::max(0.72, bb.takeoff_mixture);
        bb.actuators.bus.mixture = static_cast<float>(
            std::min(dest_mix, static_cast<double>(bb.actuators.bus.mixture) + 0.08 * bb.dt));
        bb.actuators.bus.carb_heat = (est.alt_msl_ft > dest_pat_alt + 120.0) ? 1 : 0;
        const double frac = std::max(
            0.0,
            std::min(1.0, (dist_to_entry_m - 1200.0) / std::max(1500.0, plan_.top_of_descent_dist_m - 1200.0)));
        double target_alt = dest_pat_alt + frac * std::max(0.0, cruise_alt - dest_pat_alt);
        if (starts_with(wp->name, "OVERHEAD_") || starts_with(wp->name, "TEARDROP_OUT_")) {
            target_alt = std::max(target_alt, wp->target_alt_msl_ft);
        }
        target_alt = std::min(target_alt, airspace_alt_cap_ft);
        if (terrain_ != nullptr && dist_to_dest_m > 2200.0) {
            if ((bb.sensors.sim_time_s - last_taws_t_) >= 0.5) {
                last_taws_t_ = bb.sensors.sim_time_s;
                const double look_dist_m = std::min(dist_to_wp_m, 4500.0);
                double look_lat = ac_lat;
                double look_lon = ac_lon;
                if (dist_to_wp_m > 100.0) {
                    const double f_look = look_dist_m / dist_to_wp_m;
                    look_lat = ac_lat + f_look * (wp->lat_deg - ac_lat);
                    look_lon = ac_lon + f_look * (wp->lon_deg - ac_lon);
                }
                cached_terr_ahead_ft_ = terrain_->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{{ac_lat, ac_lon}, {look_lat, look_lon}}, 12, 0.012);
            }
            const double clr_pad_ft = (dist_to_dest_m > 4000.0) ? 650.0 : 350.0;
            const double cold_baro_pad_ft =
                (est.gps_alt_valid && !est.static_port_blocked)
                    ? std::clamp(est.alt_msl_ft - est.gps_alt_msl_ft, 0.0, 750.0)
                    : 0.0;
            target_alt = std::max(target_alt, cached_terr_ahead_ft_ + clr_pad_ft + cold_baro_pad_ft);
        }
        const double desc_ias = std::min(va_ias_cap, (est.flaps_deg > 12.0) ? 75.0 : 90.0);
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                desc_ias,
                target_alt,
                std::nullopt,
                control::TecsLimits{
                    (target_alt < est.alt_msl_ft - 350.0) ? -700.0 : -550.0,
                    450.0,
                    -6.5,
                    9.0,
                    0.0,
                    1.0,
                },
            });
    }

    const auto c1 = estimator_.airport().latlon_to_enu(chart::LatLon{leg_start_lat_, leg_start_lon_});
    const auto c2 = estimator_.airport().latlon_to_enu(chart::LatLon{wp->lat_deg, wp->lon_deg});
    (void)lateral_.track_line(
        est,
        bb.actuators,
        bb.dt,
        chart::EnuSegment{c1, c2},
        control::L1TrackParams{22.0, 0.90, 180.0, 22.0});

    if (wp_idx_ == waypoints_.size() - 1 && (dist_to_entry_m <= 850.0 || passed_wp)) {
        if (!switched_ref_) {
            switched_ref_ = true;
            estimator_.set_reference_airport(dest);
        }
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.dg_sync_heading_deg.reset();
        bb.log_event("XC_ARRIVED_PATTERN_" + dest.icao);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void CrossCountryEnrouteNode::reset() {
    BTNode::reset();
    mixture_ctrl_.reset();
    waypoints_ = plan_.waypoints;
    stage_ = XcStage::INIT;
    wp_idx_ = 0;
    switched_ref_ = false;
    inbound_called_ = false;
    ils_tuned_ = false;
    dest_baro_synced_ = false;
    lean_logged_ = false;
    cruise_stable_s_ = 0.0;
    carb_heat_timer_s_ = 0.0;
    carb_heat_cooldown_s_ = 0.0;
    last_dg_sync_t_ = -1000.0;
    level_unaccel_s_ = 0.0;
    last_taws_t_ = -1000.0;
    cached_terr_ahead_ft_ = -9999.0;
    last_vec_taws_t_ = -1000.0;
    cached_vec_terr_ft_ = -9999.0;
    requested_airspace_icaos_.clear();
    rerouted_bravo_icaos_.clear();
    last_airspace_check_t_ = -10.0;
    last_airspace_cap_t_ = -1000.0;
    cached_airspace_cap_ft_ = 1e9;
    cached_airspace_cap_key_.reset();
    traffic_supervisor_.reset();
    avoid_was_active_ = false;
    avoid_logged_callsign_.clear();
    vector_logged_ = false;
    last_nexrad_check_t_ = -1000.0;
    last_nexrad_reroute_t_ = -1000.0;
}

// ---------------------------------------------------------------------------
// PatternAndLandingNode
// ---------------------------------------------------------------------------

PatternAndLandingNode::PatternAndLandingNode(
    std::string name_in,
    const chart::Airport& airport,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    std::string runway_end_id,
    bool start_on_downwind,
    RadioClient* radio,
    bool use_atc)
    : BTNode(std::move(name_in)),
      airport_(airport),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      runway_end_id_(std::move(runway_end_id)),
      start_on_downwind_(start_on_downwind),
      radio_(radio),
      use_atc_(use_atc),
      runway_(airport.get_runway_by_end(runway_end_id_).runway),
      thr_(airport.get_runway_by_end(runway_end_id_).thr),
      opp_(airport.get_runway_by_end(runway_end_id_).opp),
      pat_side_((thr_.traffic_pattern == chart::LateralDirection::RIGHT) ? 1.0 : -1.0),
      downwind_cross_m_(pat_side_ * std::abs(DOWNWIND_CROSS_M)),
      pat_dir_(thr_.traffic_pattern) {}

std::pair<double, double> PatternAndLandingNode::rwy_local() const noexcept {
    const auto& est = estimator_.state();
    const auto ll = airport_.enu_to_latlon(chart::EnuCoord{est.east_m, est.north_m});
    const auto loc = runway_.local_frame(chart::LocalFrameQuery{
        runway_end_id_,
        ll,
        chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}},
    });
    return {loc.along_m, loc.cross_m};
}

chart::EnuCoord PatternAndLandingNode::enu(double along_m, double cross_m) const noexcept {
    return runway_.enu_from_local(
        runway_end_id_,
        chart::RunwayLocalCoord{along_m, cross_m},
        chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}});
}

double PatternAndLandingNode::pattern_mixture(const PilotBlackboard& bb) const noexcept {
    const auto& est = estimator_.state();
    const double da_ft = control::estimate_density_altitude_ft(
        est.alt_msl_ft, bb.actuators.bus.kollsman_inhg, est.oat_c);
    if (airport_.elevation_ft >= 3000.0 && bb.takeoff_mixture_leaned) {
        return bb.takeoff_mixture;
    }
    if (da_ft >= 3050.0) {
        return std::max(0.76, std::min(0.87, 1.0 - 0.000048 * (da_ft - 1000.0)));
    }
    return 1.0;
}

Status PatternAndLandingNode::tick(PilotBlackboard& bb) {
    const auto& est = estimator_.state();
    auto [along_m, cross_m] = rwy_local();
    const double pat_alt_msl = airport_.elevation_ft + airport_.pattern_altitude_agl_ft;
    bb.pattern_alt_msl_ft = pat_alt_msl;
    const double rwy_hdg = thr_.heading_true_deg;
    const double downwind_hdg = chart::wrap_360(rwy_hdg + 180.0);
    const double pat_mix = pattern_mixture(bb);

    const std::string pat_label(chart::to_string(pat_dir_));
    if (stage_ == PatternStage::INIT) {
        base_along_m_ = BASE_ALONG_M;
        downwind_reported_ = false;
        final_reported_ = false;
        spacing_extended_ = false;
        cruise_stable_s_ = 0.0;
        level_unaccel_s_ = 0.0;
        if (start_on_downwind_) {
            xwind_along_m_ = std::max(1250.0, along_m + 100.0);
            stage_ = PatternStage::DOWNWIND_CRUISE;
            bb.active_checklist = {chart::ChecklistId::TRAFFIC_PATTERN, {}};
            bb.log_event("PATTERN_" + pat_label + "_DOWNWIND_" + airport_.icao);
        } else {
            xwind_along_m_ = std::max(1150.0, along_m + 180.0);
            stage_ = PatternStage::CROSSWIND;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::Climb);
            bb.active_checklist = {chart::ChecklistId::TRAFFIC_PATTERN, {}};
            bb.log_event("PATTERN_" + pat_label + "_CROSSWIND");
        }
    }

    if (stage_ == PatternStage::CROSSWIND) {
        const auto c1 = enu(xwind_along_m_, 0.0);
        const auto c2 = enu(xwind_along_m_, downwind_cross_m_);
        if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
            bb.actuators.bus.flaps_detent_deg = 0;
        }
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.mixture = static_cast<float>(pat_mix);
        bb.actuators.bus.landing_light = 0;
        double xwind_ias = (est.alt_msl_ft < pat_alt_msl - 80.0) ? 78.0 : bb.cruise_ias_kt;
        if (est.flaps_deg > 12.0) {
            xwind_ias = std::min(xwind_ias, 75.0);
        } else if (est.flaps_deg > 2.0) {
            xwind_ias = std::min(xwind_ias, 98.0);
        }
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                xwind_ias,
                pat_alt_msl,
                std::nullopt,
                control::TecsLimits{-450.0, 750.0, -5.0, 11.5, 0.0, 1.0},
            });
        (void)lateral_.track_line(
            est,
            bb.actuators,
            bb.dt,
            chart::EnuSegment{c1, c2},
            control::L1TrackParams{19.0, 0.88, 130.0, 22.0});
        const double vg = std::max(25.0, est.groundspeed_mps);
        const double turn_lead = std::max(
            260.0,
            std::min(420.0, 1.05 * (vg * vg) / (chart::G_MPS2 * std::tan(20.0 * chart::DEG_TO_RAD))));
        if ((cross_m * pat_side_) >= (std::abs(downwind_cross_m_) - turn_lead)) {
            stage_ = PatternStage::DOWNWIND_CRUISE;
            cruise_stable_s_ = 0.0;
            level_unaccel_s_ = 0.0;
            bb.log_event("PATTERN_" + pat_label + "_DOWNWIND");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == PatternStage::DOWNWIND_CRUISE) {
        const auto c1 = enu(xwind_along_m_, downwind_cross_m_);
        const auto c2 = enu(MAX_EXTEND_ALONG_M, downwind_cross_m_);
        if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
            bb.actuators.bus.flaps_detent_deg = 0;
        }
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.mixture = static_cast<float>(pat_mix);
        double dw_ias = bb.cruise_ias_kt;
        if (est.flaps_deg > 12.0) {
            dw_ias = std::min(dw_ias, 75.0);
        } else if (est.flaps_deg > 2.0) {
            dw_ias = std::min(dw_ias, 98.0);
        }
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                dw_ias,
                pat_alt_msl,
                std::nullopt,
                control::TecsLimits{-500.0, 600.0, -6.0, 10.0, 0.0, 1.0},
            });
        (void)lateral_.track_line(
            est,
            bb.actuators,
            bb.dt,
            chart::EnuSegment{c1, c2},
            control::L1TrackParams{20.0, 0.90, 140.0, 22.0});

        if (!downwind_reported_ && use_atc_ && radio_ != nullptr && along_m <= 650.0) {
            downwind_reported_ = true;
            if (airport_.frequencies.towered) {
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &airport_,
                        chart::RadioFacility::TOWER,
                        chart::RadioIntent::REPORT_DOWNWIND,
                        runway_end_id_,
                        {},
                        8.0,
                        {},
                        {},
                    });
                bb.log_event("ATC_REPORT_DOWNWIND_RWY_" + runway_end_id_);
            } else {
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &airport_,
                        chart::RadioFacility::CTAF,
                        chart::RadioIntent::CTAF_ADVISORY,
                        runway_end_id_,
                        airport_.icao + " traffic, " + radio_->callsign() + " midfield " +
                            lower_copy(pat_label) + " downwind Runway " + runway_end_id_ + ".",
                        8.0,
                        {},
                        {},
                    });
            }
        }

        const bool alt_ok = std::abs(est.alt_msl_ft - pat_alt_msl) < 50.0;
        const bool ias_ok = std::abs(est.ias_kt - bb.cruise_ias_kt) < 6.0;
        const bool trk_ok = std::abs(chart::heading_diff_deg(downwind_hdg, est.track_true_deg)) < 6.0;
        const bool lat_ok = std::abs(cross_m - downwind_cross_m_) < 40.0;
        if ((!bb.is_cross_country) && alt_ok && ias_ok && trk_ok && lat_ok) {
            cruise_stable_s_ += bb.dt;
            if (cruise_stable_s_ >= 1.5 && bb.phase != chart::FlightPhase::CruiseNavigation) {
                (void)chart::transition_phase(bb.phase, chart::FlightPhase::CruiseNavigation);
                bb.log_event("CRUISE_DOWNWIND_ESTABLISHED");
            }
        }

        const bool level_steady = std::abs(est.roll_deg) < 3.0 && std::abs(est.yaw_rate_dps) < 1.4 &&
                                  std::abs(est.ias_dot_mps2) < 0.28 && std::abs(est.vsi_fpm) < 320.0 &&
                                  (bb.is_cross_country || (alt_ok && ias_ok && trk_ok && lat_ok));
        if (level_steady) {
            level_unaccel_s_ += bb.dt;
        } else {
            level_unaccel_s_ = std::max(0.0, level_unaccel_s_ - 1.2 * bb.dt);
        }

        const bool sync_now_ok = std::abs(est.roll_deg) < 2.2 && std::abs(est.yaw_rate_dps) < 1.0 &&
                                 std::abs(est.ias_dot_mps2) < 0.22 && std::abs(est.vsi_fpm) < 300.0;
        if (!downwind_dg_synced_ && level_unaccel_s_ >= 3.0 && sync_now_ok) {
            const double delta_deg = chart::heading_diff_deg(est.mag_compass_avg_deg, est.heading_mag_deg);
            if (std::abs(delta_deg) <= 8.0) {
                bb.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg;
                downwind_dg_synced_ = true;
                bb.log_event("BEFORE_LANDING_DG_SYNCED");
            } else {
                bb.actuators.dg_sync_heading_deg.reset();
            }
        } else {
            bb.actuators.dg_sync_heading_deg.reset();
        }

        if (along_m <= 50.0) {
            bb.actuators.dg_sync_heading_deg.reset();
            stage_ = PatternStage::DOWNWIND_DESCENT;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::ApproachAndLanding);
            bb.active_checklist = {chart::ChecklistId::BEFORE_LANDING, {}};
            bb.log_event("ABEAM_THRESHOLD_CARB_HEAT_ON_FLAPS_10");
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == PatternStage::DOWNWIND_DESCENT) {
        const auto c1 = enu(200.0, downwind_cross_m_);
        const auto c2 = enu(MAX_EXTEND_ALONG_M - 500.0, downwind_cross_m_);
        bb.actuators.bus.carb_heat = 1;
        bb.actuators.bus.landing_light = 1;
        bb.actuators.bus.mixture = static_cast<float>(pat_mix);
        if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0 && est.ias_kt < 98.0) {
            bb.actuators.bus.flaps_detent_deg =
                static_cast<std::uint8_t>(std::max<int>(bb.actuators.bus.flaps_detent_deg, 10));
        }

        const double frac = std::max(0.0, std::min(1.0, (50.0 - along_m) / (50.0 - BASE_ALONG_M)));
        const double target_alt = pat_alt_msl - frac * (pat_alt_msl - (thr_.elevation_ft + 680.0));
        const double dw_desc_ias = (est.flaps_deg > 12.0) ? 75.0 : 78.0;
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                dw_desc_ias,
                target_alt,
                std::nullopt,
                control::TecsLimits{-550.0, 250.0, -6.0, 8.0, 0.0, 1.0},
            });
        (void)lateral_.track_line(
            est,
            bb.actuators,
            bb.dt,
            chart::EnuSegment{c1, c2},
            control::L1TrackParams{19.0, 0.90, 130.0, 22.0});

        const double vg = std::max(25.0, est.groundspeed_mps);
        const double turn_lead = std::max(
            240.0,
            std::min(400.0, 1.05 * (vg * vg) / (chart::G_MPS2 * std::tan(20.0 * chart::DEG_TO_RAD))));

        const bool atc_extend = use_atc_ && radio_ != nullptr && radio_->state().extend_downwind_active;
        const bool adsb_extend =
            adsb_traffic_ahead_for_spacing(airport_, runway_end_id_, bb.sensors.adsb_targets);
        const bool need_spacing = (atc_extend || adsb_extend) && (along_m > MAX_EXTEND_ALONG_M);

        if (along_m <= BASE_ALONG_M + turn_lead) {
            if (need_spacing) {
                if (!spacing_extended_) {
                    spacing_extended_ = true;
                    bb.pattern_downwind_extended = true;
                    bb.log_event("PATTERN_EXTENDING_DOWNWIND_FOR_SPACING");
                }
            } else {
                base_along_m_ = std::min(BASE_ALONG_M, along_m - turn_lead);
                if (spacing_extended_) {
                    bb.log_event("PATTERN_SPACING_CLEAR_TURNING_BASE");
                }
                stage_ = PatternStage::BASE;
                bb.log_event("PATTERN_" + pat_label + "_BASE_FLAPS_20");
            }
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == PatternStage::BASE) {
        const auto c1 = enu(base_along_m_, downwind_cross_m_);
        const auto c2 = enu(base_along_m_, 0.0);
        bb.actuators.bus.carb_heat = 1;
        bb.actuators.bus.landing_light = 1;
        bb.actuators.bus.mixture = static_cast<float>(pat_mix);
        auto [ue, un] = chart::heading_to_unit_en(rwy_hdg);
        const double re = un;
        const double rn = -ue;
        const double w_cross_kt =
            std::abs(est.wind_east_mps * re + est.wind_north_mps * rn) * chart::MPS_TO_KT;
        if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
            const int base_flap_cap =
                (est.airframe_icing_suspected || w_cross_kt > 10.0) ? 10 : 20;
            int desired_flaps = est.airframe_icing_suspected
                                    ? std::min(10, static_cast<int>(bb.actuators.bus.flaps_detent_deg))
                                    : static_cast<int>(bb.actuators.bus.flaps_detent_deg);
            if (est.ias_kt < 80.0) {
                desired_flaps = std::max(desired_flaps, base_flap_cap);
            } else if (est.ias_kt < 98.0) {
                desired_flaps = std::max(desired_flaps, 10);
            }
            if (est.ias_kt > 82.5 && desired_flaps > 10) {
                desired_flaps = 10;
            }
            bb.actuators.bus.flaps_detent_deg = static_cast<std::uint8_t>(desired_flaps);
        }

        const double dist_final_m = std::max(1800.0, 80.0 - base_along_m_);
        const double base_agl = std::max(
            BASE_ALT_AGL_FT,
            std::min(850.0, dist_final_m * std::tan(3.0 * chart::DEG_TO_RAD) * 3.28084));
        const double base_alt_msl = thr_.elevation_ft + base_agl;
        const bool no_flap_base =
            (est.flaps_inoperable || est.bus_voltage_v < 16.0) && est.flaps_deg < 5.0;
        const double base_ias = (no_flap_base || est.flaps_deg > 12.0) ? 75.0 : 70.0;
        (void)tecs_.step(
            est,
            bb.actuators,
            bb.dt,
            control::TecsTargets{
                base_ias,
                base_alt_msl,
                std::nullopt,
                control::TecsLimits{-600.0, 250.0, -6.0, 8.0, 0.0, 1.0},
            });
        (void)lateral_.track_line(
            est,
            bb.actuators,
            bb.dt,
            chart::EnuSegment{c1, c2},
            control::L1TrackParams{18.0, 0.90, 120.0, 22.0});

        const double vg = std::max(24.0, est.groundspeed_mps);
        const double turn_lead = std::max(
            260.0,
            std::min(460.0, 1.15 * (vg * vg) / (chart::G_MPS2 * std::tan(18.0 * chart::DEG_TO_RAD))));
        if ((cross_m * pat_side_) <= turn_lead) {
            stage_ = PatternStage::FINAL_AND_ROLLOUT;
            approach_ = std::make_unique<control::ApproachAndLandingController>(
                airport_,
                runway_end_id_,
                tecs_,
                lateral_,
                pat_mix,
                bb.field_ops_mode,
                bb.surface_contamination);
            bb.log_event("PATTERN_TURNING_FINAL_RWY_" + runway_end_id_);
            if (use_atc_ && radio_ != nullptr && !final_reported_) {
                final_reported_ = true;
                if (airport_.frequencies.towered) {
                    radio_->transmit(
                        bb.actuators,
                        RadioTransmitRequest{
                            bb.sensors.sim_time_s,
                            &airport_,
                            chart::RadioFacility::TOWER,
                            chart::RadioIntent::REPORT_FINAL,
                            runway_end_id_,
                            {},
                            8.0,
                            {},
                            {},
                        });
                } else {
                    radio_->transmit(
                        bb.actuators,
                        RadioTransmitRequest{
                            bb.sensors.sim_time_s,
                            &airport_,
                            chart::RadioFacility::CTAF,
                            chart::RadioIntent::CTAF_ADVISORY,
                            runway_end_id_,
                            airport_.icao + " traffic, " + radio_->callsign() + " turning final Runway " +
                                runway_end_id_ + ", full stop.",
                            8.0,
                            {},
                            {},
                        });
                }
            }
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    approach_->surface_contamination = bb.surface_contamination;
    const control::ApproachSubphase prev_sub = approach_->subphase();
    const control::AtcGoAroundDirective atc_go_around =
        (use_atc_ && radio_ != nullptr && radio_->consume_go_around_directive())
            ? control::AtcGoAroundDirective::GO_AROUND
            : control::AtcGoAroundDirective::NONE;
    const auto app_st = approach_->step(
        est,
        bb.actuators,
        bb.dt,
        bb.sensors.adsb_targets,
        control::ApproachAtcDirectives{
            control::GoAroundPolicy::ALLOWED,
            atc_go_around,
            control::AtcHoldDirective::NONE});
    bb.antiskid_active = app_st.antiskid_active;

    if (app_st.subphase != prev_sub) {
        if (app_st.subphase == control::ApproachSubphase::FLARE) {
            bb.log_event("RADAR_ALT_FLARE_INITIATED");
        } else if (app_st.subphase == control::ApproachSubphase::ROLLOUT) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
            bb.active_checklist = {chart::ChecklistId::AFTER_LANDING, {}};
            bb.log_event("TOUCHDOWN_ROLLOUT");
        } else if (app_st.subphase == control::ApproachSubphase::GO_AROUND) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::GoAround);
            bb.go_around_count += 1;
            bb.last_go_around_reason = app_st.go_around_reason;
            if (app_st.go_around_reason == control::GoAroundReason::WIND_SHEAR_ESCAPE) {
                bb.wind_shear_escape_triggered = true;
            }
            const std::string reason_str =
                app_st.go_around_reason.has_value()
                    ? std::string(control::to_string(*app_st.go_around_reason))
                    : "UNKNOWN";
            bb.log_event("GO_AROUND_" + reason_str);
            if (use_atc_ && radio_ != nullptr) {
                const chart::RadioFacility fac = airport_.frequencies.towered
                                                     ? chart::RadioFacility::TOWER
                                                     : chart::RadioFacility::CTAF;
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &airport_,
                        fac,
                        chart::RadioIntent::REPORT_GO_AROUND,
                        runway_end_id_,
                        "",
                        2.0,
                        {},
                        {},
                    });
            }
        }
    }

    if (app_st.go_around_complete) {
        if (bb.go_around_count >= bb.max_go_arounds) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::MissedApproachDiversion);
            bb.active_checklist = {chart::ChecklistId::MISSED_APPROACH_DIVERSION, {}};
            bb.abort_reason = chart::AbortReason::MAX_GO_AROUNDS_EXCEEDED;
            (void)chart::transition_outcome(
                bb.outcome, chart::MissionOutcome::DIVERTED_MAX_GO_AROUNDS);
            bb.log_event("MAX_GO_AROUNDS_EXCEEDED_DIVERTING");
            reset();
            last_status = Status::FAILURE;
            return Status::FAILURE;
        }
        approach_.reset();
        start_on_downwind_ = false;
        stage_ = PatternStage::INIT;
        downwind_dg_synced_ = false;
        level_unaccel_s_ = 0.0;
        bb.log_event("GO_AROUND_RESEQUENCING_PATTERN");
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (app_st.exit_ready) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
        bb.log_event("ROLLOUT_DECELERATED_FOR_EXIT");
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void PatternAndLandingNode::reset() {
    BTNode::reset();
    stage_ = PatternStage::INIT;
    approach_.reset();
    cruise_stable_s_ = 0.0;
    level_unaccel_s_ = 0.0;
    downwind_dg_synced_ = false;
    downwind_reported_ = false;
    final_reported_ = false;
    spacing_extended_ = false;
}

// ---------------------------------------------------------------------------
// RunwayExitAndTaxiToParkingNode
// ---------------------------------------------------------------------------

RunwayExitAndTaxiToParkingNode::RunwayExitAndTaxiToParkingNode(
    std::string name_in,
    const chart::Airport& airport,
    StateEstimator& estimator,
    std::string runway_end_id,
    std::string parking_node_id,
    RadioClient* radio,
    bool use_atc)
    : BTNode(std::move(name_in)),
      airport_(airport),
      estimator_(estimator),
      runway_end_id_(std::move(runway_end_id)),
      parking_node_id_(std::move(parking_node_id)),
      radio_(radio),
      use_atc_(use_atc),
      runway_(airport.get_runway_by_end(runway_end_id_).runway),
      thr_(airport.get_runway_by_end(runway_end_id_).thr) {}

std::string RunwayExitAndTaxiToParkingNode::select_runway_exit(double along_m) const {
    const double rwy_hdg = thr_.heading_true_deg;
    std::vector<std::pair<double, std::string>> forward_smooth;
    std::vector<std::pair<double, std::string>> any_exit;

    for (const auto& [nid, node] : airport_.nodes) {
        if (node.node_type != chart::NodeType::RUNWAY_EXIT &&
            node.node_type != chart::NodeType::RUNWAY_THRESHOLD) {
            continue;
        }
        const auto exit_edges = airport_.neighbors(nid, chart::RunwayAccess::EXCLUDE);
        if (exit_edges.empty()) {
            continue;
        }
        const auto [n_along, n_cross] = runway_.local_frame(chart::LocalFrameQuery{
            runway_end_id_,
            chart::LatLon{node.lat_deg, node.lon_deg},
            chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}},
        });
        if (std::abs(n_cross) > runway_.width_m() * 0.5 + 3.0) {
            continue;
        }
        any_exit.emplace_back(n_along, nid);

        const auto n_enu = airport_.node_enu(nid);
        bool smooth = false;
        for (const auto& adj : exit_edges) {
            const auto x_enu = airport_.node_enu(adj.neighbor_id);
            const double edge_hdg = chart::wrap_360(
                std::atan2(x_enu.east_m - n_enu.east_m, x_enu.north_m - n_enu.north_m) * chart::RAD_TO_DEG);
            if (std::abs(chart::heading_diff_deg(edge_hdg, rwy_hdg)) <= 105.0) {
                smooth = true;
                break;
            }
        }
        if (smooth) {
            forward_smooth.emplace_back(n_along, nid);
        }
    }

    std::sort(
        forward_smooth.begin(),
        forward_smooth.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& [n_along, nid] : forward_smooth) {
        if (n_along >= along_m + 30.0) {
            return nid;
        }
    }
    if (!forward_smooth.empty()) {
        return forward_smooth.back().second;
    }
    std::sort(
        any_exit.begin(),
        any_exit.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& [n_along, nid] : any_exit) {
        if (n_along >= along_m + 10.0) {
            return nid;
        }
    }
    return !any_exit.empty() ? any_exit.back().second : "RWY_EXIT_END";
}

void RunwayExitAndTaxiToParkingNode::start_taxi_to_parking(PilotBlackboard& bb) {
    auto route = airport_.route_a_star(chart::RouteAStarOptions{
        exit_node_id_, parking_node_id_, chart::RunwayAccess::EXCLUDE});
    bb.active_taxi_route.clear();
    bb.active_taxi_route.reserve(route.size());
    for (const auto& n : route) {
        bb.active_taxi_route.push_back(n.id);
    }
    const auto surface_cls = (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                 ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                 : control::TaxiSurfaceClass::PAVED;
    taxi_ctrl_ = std::make_unique<control::StanleyTaxiController>(
        airport_,
        std::move(route),
        0.0,
        7.2,
        2.8,
        control::TaxiStopPolicy::STOP_AT_END,
        surface_cls,
        bb.surface_contamination);
    (void)chart::transition_phase(bb.phase, chart::FlightPhase::TaxiToParking);
    bb.active_checklist = {chart::ChecklistId::TAXI_TO_PARKING, {}};
    bb.log_event("EXITING_RUNWAY_VIA_" + exit_node_id_);
}

Status RunwayExitAndTaxiToParkingNode::tick(PilotBlackboard& bb) {
    const auto& est = estimator_.state();
    const auto ll = airport_.enu_to_latlon(chart::EnuCoord{est.east_m, est.north_m});
    const double lat = ll.lat_deg;
    const double lon = ll.lon_deg;
    const auto [along_m, cross_m] = runway_.local_frame(chart::LocalFrameQuery{
        runway_end_id_,
        ll,
        chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}},
    });

    if (stage_ == RunwayExitStage::INIT) {
        if (bb.electrical_blackout_detected || (!est.valid_position) || (!est.gps_valid)) {
            stage_ = RunwayExitStage::BLACKOUT_STOP;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
            bb.actuators.bus.throttle = 0.0f;
            bb.log_event(
                bb.electrical_blackout_detected
                    ? "ELECTRICAL_BLACKOUT_STOPPING_ON_RUNWAY"
                    : "GPS_DENIED_STOPPING_ON_RUNWAY");
        }
    }

    if (stage_ == RunwayExitStage::BLACKOUT_STOP) {
        bb.actuators.guidance.direct_surface_override = 1;
        bb.actuators.bus.throttle = 0.0f;
        bb.actuators.bus.aileron = 0.0f;
        bb.actuators.bus.elevator = 0.0f;
        const double hdg_err = chart::heading_diff_deg(thr_.heading_true_deg, est.heading_true_deg);
        bb.actuators.bus.rudder = static_cast<float>(
            std::max(-0.65, std::min(0.65, 0.055 * hdg_err - 0.03 * est.yaw_rate_dps)));
        if (est.raw_pitot_ias_kt <= 10.0 && est.groundspeed_kt <= 2.0) {
            blackout_stop_s_ += bb.dt;
            if (blackout_stop_s_ >= 1.5) {
                bb.actuators.bus.left_brake = 0.0f;
                bb.actuators.bus.right_brake = 0.0f;
                bb.actuators.bus.parking_brake = 1;
                bb.flight_completed = true;
                bb.log_event("ELECTRICAL_BLACKOUT_STOPPED_SAFE");
                reset();
                last_status = Status::SUCCESS;
                return Status::SUCCESS;
            }
        } else {
            blackout_stop_s_ = 0.0;
            bb.actuators.bus.parking_brake = 0;
            bb.actuators.bus.left_brake = 0.75f;
            bb.actuators.bus.right_brake = 0.75f;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    if (stage_ == RunwayExitStage::INIT) {
        exit_node_id_ = select_runway_exit(along_m);
        clear_reported_ = false;
        bb.selected_exit_node = exit_node_id_;
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
        bb.actuators.bus.flaps_detent_deg = 0;
        bb.actuators.bus.carb_heat = 0;
        bb.actuators.bus.mixture = static_cast<float>(
            (airport_.elevation_ft >= 3000.0 && bb.takeoff_mixture_leaned) ? bb.takeoff_mixture : 1.0);

        const auto& exit_node = airport_.nodes.at(exit_node_id_);
        const auto exit_enu = airport_.node_enu(exit_node_id_);
        const double dist_to_exit =
            std::hypot(exit_enu.east_m - est.east_m, exit_enu.north_m - est.north_m);

        if (dist_to_exit > 8.0) {
            chart::AirportNode start_node;
            start_node.id = "_ROLLOUT_POS";
            start_node.node_type = chart::NodeType::RUNWAY_EXIT;
            start_node.lat_deg = lat;
            start_node.lon_deg = lon;
            const double roll_spd = (dist_to_exit > 250.0) ? 10.5 : 7.8;
            const auto surface_cls = (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                         ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                         : control::TaxiSurfaceClass::PAVED;
            runway_ctrl_ = std::make_unique<control::StanleyTaxiController>(
                airport_,
                std::vector<chart::AirportNode>{start_node, exit_node},
                0.0,
                roll_spd,
                2.8,
                control::TaxiStopPolicy::PASS_THROUGH,
                surface_cls,
                bb.surface_contamination);
            stage_ = RunwayExitStage::ROLL_TO_EXIT;
            bb.log_event("ROLLING_TO_RUNWAY_EXIT_" + exit_node_id_);
        } else {
            start_taxi_to_parking(bb);
            stage_ = RunwayExitStage::TAXI_TO_PARKING;
        }
    }

    if (stage_ == RunwayExitStage::ROLL_TO_EXIT) {
        const auto st = runway_ctrl_->step(est, bb.actuators, bb.dt);
        if (st.remaining_dist_m < 50.0 && est.groundspeed_kt > 3.0) {
            bb.actuators.bus.throttle = 0.0f;
            const float brk = static_cast<float>(
                std::min(0.65, std::max(0.32, (est.groundspeed_kt - 2.4) * 0.30)));
            bb.actuators.bus.left_brake = brk;
            bb.actuators.bus.right_brake = brk;
        }
        if (st.arrived || st.remaining_dist_m <= 2.2) {
            start_taxi_to_parking(bb);
            stage_ = RunwayExitStage::TAXI_TO_PARKING;
        }
        last_status = Status::RUNNING;
        return Status::RUNNING;
    }

    const std::string icao = upper_copy(airport_.icao);
    if (clear_reported_ && !arrival_route_applied_ && use_atc_ && radio_ != nullptr &&
        radio_->state().taxi_to_parking_airports.count(icao) > 0) {
        arrival_route_applied_ = true;
        if (const auto it = radio_->state().assigned_taxi_routes.find(icao);
            it != radio_->state().assigned_taxi_routes.end() && !it->second.empty()) {
            const auto& assigned_arr = it->second;
            bb.assigned_taxi_route = assigned_arr;
            const auto cur_seq = airport_.extract_taxiway_sequence(taxi_ctrl_->route());
            if (cur_seq != assigned_arr) {
                const std::string cur_node = airport_.nearest_node_id(
                    chart::LatLon{est.lat_deg, est.lon_deg}, chart::RunwayAccess::INCLUDE);
                try {
                    auto new_route = airport_.route_a_star(chart::RouteAStarOptions{
                        cur_node,
                        parking_node_id_,
                        chart::RunwayAccess::EXCLUDE,
                        12.0,
                        assigned_arr,
                        blocked_taxiways_,
                    });
                    if (new_route.size() >= 2) {
                        std::vector<chart::AirportNode> full_route;
                        if (chart::distance_m(
                                chart::LatLon{est.lat_deg, est.lon_deg},
                                chart::LatLon{new_route[0].lat_deg, new_route[0].lon_deg}) > 4.0) {
                            chart::AirportNode anchor;
                            anchor.id = "_REROUTE_POS";
                            anchor.node_type = chart::NodeType::TAXIWAY;
                            anchor.lat_deg = est.lat_deg;
                            anchor.lon_deg = est.lon_deg;
                            full_route.push_back(std::move(anchor));
                        }
                        full_route.insert(full_route.end(), new_route.begin(), new_route.end());
                        const auto surface_cls =
                            (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                : control::TaxiSurfaceClass::PAVED;
                        taxi_ctrl_ = std::make_unique<control::StanleyTaxiController>(
                            airport_,
                            std::move(full_route),
                            0.0,
                            7.2,
                            2.8,
                            control::TaxiStopPolicy::STOP_AT_END,
                            surface_cls,
                            bb.surface_contamination);
                        bb.active_taxi_route.clear();
                        for (const auto& n : new_route) {
                            bb.active_taxi_route.push_back(n.id);
                        }
                    }
                } catch (const std::exception& exc) {
                    (void)exc;
                }
            }
        }
    }

    std::optional<double> speed_cap_kt;
    if (!bb.sensors.adsb_targets.empty() &&
        std::abs(cross_m) >= std::max(24.0, runway_.width_m() * 0.5 + 6.0)) {
        const auto advice = yield_advisor_.step(
            airport_,
            est,
            taxi_ctrl_->route(),
            taxi_ctrl_->active_segment_idx(),
            bb.sensors.adsb_targets);
        bb.ground_traffic_yield_active = advice.yield_active;
        if (advice.yield_active) {
            speed_cap_kt = advice.speed_cap_kt;
            if (advice.reason == control::GroundYieldReason::HEAD_ON_BLOCKER &&
                !advice.head_on_blocked_edge.empty() &&
                blocked_taxiways_.count(advice.head_on_blocked_edge) == 0) {
                blocked_taxiways_.insert(advice.head_on_blocked_edge);
                const std::string cur_node = airport_.nearest_node_id(
                    chart::LatLon{est.lat_deg, est.lon_deg}, chart::RunwayAccess::INCLUDE);
                try {
                    auto new_route = airport_.route_a_star(chart::RouteAStarOptions{
                        cur_node,
                        parking_node_id_,
                        chart::RunwayAccess::EXCLUDE,
                        12.0,
                        {},
                        blocked_taxiways_,
                    });
                    if (new_route.size() >= 2) {
                        std::vector<chart::AirportNode> full_route;
                        if (chart::distance_m(
                                chart::LatLon{est.lat_deg, est.lon_deg},
                                chart::LatLon{new_route[0].lat_deg, new_route[0].lon_deg}) > 4.0) {
                            chart::AirportNode anchor;
                            anchor.id = "_REROUTE_POS";
                            anchor.node_type = chart::NodeType::TAXIWAY;
                            anchor.lat_deg = est.lat_deg;
                            anchor.lon_deg = est.lon_deg;
                            full_route.push_back(std::move(anchor));
                        }
                        full_route.insert(full_route.end(), new_route.begin(), new_route.end());
                        const auto surface_cls =
                            (bb.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD)
                                ? control::TaxiSurfaceClass::SOFT_UNPAVED
                                : control::TaxiSurfaceClass::PAVED;
                        taxi_ctrl_ = std::make_unique<control::StanleyTaxiController>(
                            airport_,
                            std::move(full_route),
                            0.0,
                            7.2,
                            2.8,
                            control::TaxiStopPolicy::STOP_AT_END,
                            surface_cls,
                            bb.surface_contamination);
                        bb.active_taxi_route.clear();
                        for (const auto& n : new_route) {
                            bb.active_taxi_route.push_back(n.id);
                        }
                        speed_cap_kt = 3.2;
                        bb.log_event("ARRIVAL_TAXI_REROUTE_AVOID_" + advice.head_on_blocked_edge);
                    }
                } catch (const std::exception& exc) {
                    (void)exc;
                }
            }
        }
    } else {
        bb.ground_traffic_yield_active = false;
    }

    const auto st = taxi_ctrl_->step(est, bb.actuators, bb.dt, speed_cap_kt);
    const double clear_dist_m = std::max(26.0, runway_.width_m() * 0.5 + 8.0);
    if (bb.actuators.bus.landing_light && std::abs(cross_m) >= clear_dist_m) {
        bb.actuators.bus.landing_light = 0;
        bb.actuators.bus.strobe_lights = 0;
        bb.actuators.bus.taxi_light = 1;
        bb.log_event("CLEAR_OF_RUNWAY_TAXI_TO_PARKING");
        if (use_atc_ && radio_ != nullptr && !clear_reported_) {
            clear_reported_ = true;
            if (airport_.frequencies.towered) {
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &airport_,
                        chart::RadioFacility::GROUND,
                        chart::RadioIntent::REPORT_CLEAR_RUNWAY,
                        runway_end_id_,
                        {},
                        8.0,
                        {},
                        {},
                    });
            } else {
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        bb.sensors.sim_time_s,
                        &airport_,
                        chart::RadioFacility::CTAF,
                        chart::RadioIntent::CTAF_ADVISORY,
                        runway_end_id_,
                        airport_.icao + " traffic, " + radio_->callsign() + " clear of Runway " +
                            runway_end_id_ + ", taxiing to ramp.",
                        8.0,
                        {},
                        {},
                    });
            }
        }
    }

    if (st.arrived) {
        bb.ground_traffic_yield_active = false;
        bb.flight_completed = true;
        bb.log_event("ARRIVED_AT_PARKING_" + parking_node_id_);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void RunwayExitAndTaxiToParkingNode::reset() {
    BTNode::reset();
    stage_ = RunwayExitStage::INIT;
    runway_ctrl_.reset();
    taxi_ctrl_.reset();
    clear_reported_ = false;
    blackout_stop_s_ = 0.0;
    yield_advisor_.reset();
    arrival_route_applied_ = false;
    blocked_taxiways_.clear();
}

// ---------------------------------------------------------------------------
// VectoredIlsApproachNode
// ---------------------------------------------------------------------------

VectoredIlsApproachNode::VectoredIlsApproachNode(
    std::string name_in,
    const chart::Airport& airport,
    std::string runway_end_id,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    RadioClient* radio,
    bool use_atc)
    : BTNode(std::move(name_in)),
      airport_(airport),
      runway_end_id_(std::move(runway_end_id)),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      radio_(radio),
      use_atc_(use_atc) {}

Status VectoredIlsApproachNode::tick(PilotBlackboard& bb) {
    const auto& est = estimator_.state();
    auto& act = bb.actuators;
    if (!ctrl_) {
        estimator_.set_reference_airport(airport_);
        const auto rwy_ref = airport_.get_runway_by_end(runway_end_id_);
        if (rwy_ref.thr.ils.has_value()) {
            act.bus.nav_freq_mhz = static_cast<float>(rwy_ref.thr.ils->freq_mhz);
            act.bus.obs_deg = static_cast<float>(rwy_ref.thr.ils->course_mag_deg);
        }
        const auto iaf_enu = rwy_ref.runway.enu_from_local(
            runway_end_id_,
            chart::RunwayLocalCoord{-11000.0, 0.0},
            chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}});
        const auto iaf_ll = airport_.enu_to_latlon(iaf_enu);
        const double iaf_alt = bb.vector_alt_msl_ft.value_or(
            std::max(rwy_ref.thr.elevation_ft + 2000.0, est.alt_msl_ft));
        const double app_mix =
            (airport_.elevation_ft >= 3000.0 && bb.takeoff_mixture_leaned)
                ? bb.takeoff_mixture
                : ((airport_.elevation_ft >= 3000.0) ? 0.78 : 1.0);
        ctrl_ = std::make_unique<control::IlsApproachController>(
            airport_,
            runway_end_id_,
            rwy_ref.thr.ils,
            tecs_,
            lateral_,
            chart::GeoPosition{iaf_ll.lat_deg, iaf_ll.lon_deg, iaf_alt},
            app_mix,
            bb.surface_contamination);
        ctrl_->set_subphase(control::IlsSubphase::LOC_CAPTURE);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::InstrumentApproach);
        bb.active_checklist = {chart::ChecklistId::ILS, airport_.icao + "_" + runway_end_id_};
        bb.log_event("VECTORED_ILS_APPROACH_" + airport_.icao + "_" + runway_end_id_);
    }

    ctrl_->surface_contamination = bb.surface_contamination;
    const control::IlsSubphase prev_sub = ctrl_->subphase();
    const control::AtcGoAroundDirective atc_ga =
        (use_atc_ && radio_ != nullptr && radio_->consume_go_around_directive())
            ? control::AtcGoAroundDirective::GO_AROUND
            : control::AtcGoAroundDirective::NONE;
    const auto st = ctrl_->step(
        est,
        act,
        bb.dt,
        bb.sensors.adsb_targets,
        control::ApproachAtcDirectives{
            control::GoAroundPolicy::DISALLOWED,
            atc_ga,
            control::AtcHoldDirective::NONE});
    bb.cold_alt_correction_active = st.cold_alt_correction_active;
    if (st.approach_status.has_value()) {
        bb.antiskid_active = st.approach_status->antiskid_active;
    }
    bb.ils_loc_captured = bb.ils_loc_captured || st.loc_captured;
    bb.ils_gs_captured = bb.ils_gs_captured || st.gs_captured;
    if (st.subphase != prev_sub) {
        bb.log_event("VECTORED_ILS_STAGE_" + std::string(control::to_string(st.subphase)));
        if (st.subphase == control::IlsSubphase::ILS_TRACK && !final_called_ && use_atc_ &&
            radio_ != nullptr) {
            final_called_ = true;
            if (airport_.frequencies.towered) {
                radio_->transmit(
                    act,
                    RadioTransmitRequest{
                        est.sim_time_s,
                        &airport_,
                        chart::RadioFacility::TOWER,
                        chart::RadioIntent::REPORT_FINAL,
                        runway_end_id_,
                        {},
                        8.0,
                        {},
                        {},
                    });
            }
        }
    }

    if (st.exit_ready) {
        bb.ils_approach_active = false;
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void VectoredIlsApproachNode::reset() {
    BTNode::reset();
    ctrl_.reset();
    final_called_ = false;
}

// ---------------------------------------------------------------------------
// InstrumentApproachAndHoldNode
// ---------------------------------------------------------------------------

InstrumentApproachAndHoldNode::InstrumentApproachAndHoldNode(
    std::string name_in,
    const chart::Airport& airport,
    const chart::InstrumentApproachProcedure& procedure,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    RadioClient* radio,
    bool use_atc,
    int hold_at_iaf_circuits,
    int missed_hold_circuits)
    : BTNode(std::move(name_in)),
      airport_(airport),
      procedure_(procedure),
      estimator_(estimator),
      tecs_(tecs),
      lateral_(lateral),
      radio_(radio),
      use_atc_(use_atc),
      hold_at_iaf_circuits_(std::max(0, hold_at_iaf_circuits)),
      missed_hold_circuits_(std::max(1, missed_hold_circuits)) {}

Status InstrumentApproachAndHoldNode::tick(PilotBlackboard& bb) {
    if (!ctrl_) {
        estimator_.set_reference_airport(airport_);
        const double app_mix =
            (airport_.elevation_ft >= 3000.0 && bb.takeoff_mixture_leaned)
                ? bb.takeoff_mixture
                : ((airport_.elevation_ft >= 3000.0) ? 0.78 : 1.0);
        ctrl_ = std::make_unique<control::InstrumentProcedureController>(
            airport_,
            procedure_,
            tecs_,
            lateral_,
            app_mix,
            hold_at_iaf_circuits_,
            missed_hold_circuits_,
            bb.surface_contamination);
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::InstrumentApproach);
        bb.active_checklist = {
            chart::ChecklistId::IFR, chart::approach_type_to_string(procedure_.approach_type)};
        bb.active_procedure_id = procedure_.id;
        bb.log_event("IFR_PROCEDURE_ACTIVE_" + procedure_.id);
    }

    const auto& est = estimator_.state();
    const double now_t = bb.sensors.sim_time_s;

    if (bb.sensors.fisb_metar.has_value() &&
        upper_copy(bb.sensors.fisb_metar->station_icao) == upper_copy(airport_.icao) &&
        (!baro_synced_ ||
         std::abs(bb.sensors.fisb_metar->altimeter_inhg -
                  static_cast<double>(bb.actuators.bus.kollsman_inhg)) > 0.015)) {
        baro_synced_ = true;
        bb.actuators.bus.kollsman_inhg = static_cast<float>(bb.sensors.fisb_metar->altimeter_inhg);
        bb.log_event("IFR_ALTIMETER_SET_" + fmt_double("%.2f", bb.actuators.bus.kollsman_inhg));
    }

    if (!approach_requested_ && use_atc_ && radio_ != nullptr) {
        approach_requested_ = true;
        if (airport_.frequencies.approach_mhz.has_value()) {
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now_t,
                    &airport_,
                    chart::RadioFacility::APPROACH,
                    chart::RadioIntent::REQ_APPROACH,
                    procedure_.runway_end_id,
                    "",
                    8.0,
                    "",
                    procedure_.id,
                });
            bb.log_event("ATC_REQ_APPROACH_" + procedure_.id);
        }
    }

    const control::AtcHoldDirective atc_hold =
        (use_atc_ && radio_ != nullptr && radio_->state().hold_active)
            ? control::AtcHoldDirective::HOLD_ACTIVE
            : control::AtcHoldDirective::NONE;
    const control::AtcGoAroundDirective atc_ga =
        (use_atc_ && radio_ != nullptr && radio_->consume_go_around_directive())
            ? control::AtcGoAroundDirective::GO_AROUND
            : control::AtcGoAroundDirective::NONE;

    ctrl_->surface_contamination = bb.surface_contamination;
    const auto st = ctrl_->step(
        est,
        bb.actuators,
        bb.dt,
        bb.sensors.adsb_targets,
        control::ApproachAtcDirectives{
            control::GoAroundPolicy::ALLOWED, atc_ga, atc_hold});
    bb.cold_alt_correction_active = st.cold_alt_correction_active;
    if (st.cold_alt_correction_active && !cold_corr_logged_) {
        cold_corr_logged_ = true;
        bb.log_event("COLD_TEMP_ALTITUDE_CORRECTION_ACTIVE");
    }
    if (st.approach_status.has_value()) {
        bb.antiskid_active = st.approach_status->antiskid_active;
    }

    bb.active_procedure_id = procedure_.id;
    bb.active_waypoint = st.active_fix;
    bb.nav_cdi_source = st.nav_cdi_source;
    bb.nav_cdi_dots = st.cdi_dots;
    bb.nav_gp_dots = st.gp_valid ? st.gp_dots : 0.0;
    bb.holding_active = st.holding_active;
    bb.holding_fix = st.holding_fix;
    bb.holding_entry_type = st.holding_entry_type;
    bb.lpv_downgraded_to_lnav = st.downgraded_to_lnav;

    if (st.downgraded_to_lnav && !downgrade_logged_) {
        downgrade_logged_ = true;
        bb.log_event("LPV_DOWNGRADED_TO_LNAV");
    }

    if (st.rnav_gps_lost && !gps_lost_logged_) {
        gps_lost_logged_ = true;
        bb.log_event("RNAV_GPS_LOST_MISSED_APPROACH");
    }

    if (st.subphase == control::IfrProcedureSubphase::COURSE_REVERSAL_HOLD &&
        st.holding_status.has_value()) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::HoldingPattern);
        bb.active_checklist = {chart::ChecklistId::HOLDING_PATTERN, {}};
        const int in_circuit_idx = st.holding_status->circuits_completed + 1;
        if (st.holding_status->subphase == control::HoldingSubphase::INBOUND &&
            in_circuit_idx > hold_reported_circuits_ && use_atc_ && radio_ != nullptr &&
            airport_.frequencies.approach_mhz.has_value()) {
            hold_reported_circuits_ = in_circuit_idx;
            radio_->transmit(
                bb.actuators,
                RadioTransmitRequest{
                    now_t,
                    &airport_,
                    chart::RadioFacility::APPROACH,
                    chart::RadioIntent::REPORT_ESTABLISHED_HOLD,
                    procedure_.runway_end_id,
                    "",
                    4.0,
                    st.holding_fix,
                    procedure_.id,
                });
        }
    } else if (st.subphase == control::IfrProcedureSubphase::MISSED_APPROACH) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::MissedApproach);
        bb.active_checklist = {chart::ChecklistId::MISSED_APPROACH, {}};
        if (!missed_reported_) {
            missed_reported_ = true;
            bb.log_event("MISSED_APPROACH_" + procedure_.id);
            if (use_atc_ && radio_ != nullptr) {
                const chart::RadioFacility fac = airport_.frequencies.approach_mhz.has_value()
                                                     ? chart::RadioFacility::APPROACH
                                                     : chart::RadioFacility::CTAF;
                radio_->transmit(
                    bb.actuators,
                    RadioTransmitRequest{
                        now_t,
                        &airport_,
                        fac,
                        chart::RadioIntent::REPORT_MISSED_APPROACH,
                        procedure_.runway_end_id,
                        "",
                        3.0,
                        procedure_.missed_hold.fix_name,
                        procedure_.id,
                    });
            }
        }
    } else if (st.subphase == control::IfrProcedureSubphase::MISSED_HOLD) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::HoldingPattern);
        bb.active_checklist = {chart::ChecklistId::MISSED_APPROACH_HOLD, {}};
        bb.missed_approach_hold_active = true;
        if (st.holding_status.has_value() && st.holding_status->established) {
            bb.log_event("MISSED_APPROACH_HOLD_ESTABLISHED_" + st.holding_fix);
        }
    } else if (st.subphase == control::IfrProcedureSubphase::FINAL_LANDING) {
        if (st.approach_status.has_value() &&
            st.approach_status->subphase == control::ApproachSubphase::ROLLOUT) {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
            bb.active_checklist = {chart::ChecklistId::AFTER_LANDING, {}};
        } else {
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::ApproachAndLanding);
            bb.active_checklist = {
                chart::ChecklistId::IFR,
                std::string(control::to_string(st.active_mode)) + "_Final",
            };
        }
    } else {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::InstrumentApproach);
        bb.active_checklist = {
            chart::ChecklistId::IFR, std::string(control::to_string(st.active_mode))};
    }

    if (st.missed_hold_complete) {
        (void)chart::transition_outcome(
            bb.outcome, chart::MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED);
        bb.log_event("MISSED_HOLD_CIRCUIT_COMPLETE_" + st.holding_fix);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    if (st.exit_ready) {
        (void)chart::transition_phase(bb.phase, chart::FlightPhase::RolloutAndExit);
        bb.holding_active = false;
        bb.log_event("IFR_LANDING_COMPLETE_" + procedure_.id);
        reset();
        last_status = Status::SUCCESS;
        return Status::SUCCESS;
    }

    last_status = Status::RUNNING;
    return Status::RUNNING;
}

void InstrumentApproachAndHoldNode::reset() {
    BTNode::reset();
    ctrl_.reset();
    approach_requested_ = false;
    missed_reported_ = false;
    gps_lost_logged_ = false;
    downgrade_logged_ = false;
    hold_reported_circuits_ = 0;
    baro_synced_ = false;
    cold_corr_logged_ = false;
}

// ---------------------------------------------------------------------------
// build_phase2_flight_mission_tree
// ---------------------------------------------------------------------------

BTNodePtr build_phase2_flight_mission_tree(
    const chart::Airport& airport,
    StateEstimator& estimator,
    control::TECSController& tecs,
    control::L1LateralController& lateral,
    const GateToGateEndpoints& endpoints,
    double mission_timeout_s,
    const FlightPlan* flight_plan,
    RadioClient* radio,
    bool use_atc,
    double obstacle_clearance_agl_ft,
    const chart::TerrainGrid* terrain,
    const chart::AirspaceCatalog* airspace,
    const std::map<std::string, chart::Airport>* airports_catalog,
    bool avoid_class_b,
    const chart::InstrumentApproachProcedure* approach_procedure,
    int hold_at_iaf_circuits) {
    const chart::Airport& dest_airport =
        (flight_plan != nullptr) ? flight_plan->destination : airport;
    const std::string dest_runway_id =
        (flight_plan != nullptr) ? flight_plan->destination_runway_id : endpoints.runway_end_id;
    const std::string dest_parking_id =
        (flight_plan != nullptr) ? flight_plan->destination_parking_id : endpoints.parking_node_id;
    const bool is_xc = (flight_plan != nullptr && flight_plan->is_cross_country);

    auto before_takeoff_check = std::make_shared<Action>(
        "BeforeTakeoffChecklist",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            (void)chart::transition_phase(bb.phase, chart::FlightPhase::HoldShort);
            bb.active_checklist = {chart::ChecklistId::BEFORE_TAKEOFF, {}};
            bb.actuators.bus.parking_brake = 1;
            bb.actuators.bus.flaps_detent_deg = 0;
            bb.actuators.bus.mixture = static_cast<float>(bb.takeoff_mixture);
            bb.actuators.bus.carb_heat = 0;
            bb.actuators.bus.landing_light = 1;
            bb.actuators.bus.strobe_lights = 1;
            bb.actuators.bus.taxi_light = 0;
            bb.log_event("BEFORE_TAKEOFF_CHECKLIST_COMPLETE");
            return Status::SUCCESS;
        });

    auto sync_dg_at_hold_short = std::make_shared<Action>(
        "SyncDgAtHoldShort",
        [&estimator](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            bb.actuators.dg_sync_heading_deg = estimator.state().mag_compass_avg_deg;
            return Status::SUCCESS;
        });

    auto release_dg_knob = std::make_shared<Action>(
        "ReleaseDgSyncAndLineup",
        [](PilotBlackboard& bb) {
            bb.actuators.guidance.direct_surface_override = 1;
            bb.actuators.dg_sync_heading_deg.reset();
            bb.log_event("CLEARED_FOR_TAKEOFF_LINEUP");
            return Status::SUCCESS;
        });

    auto mark_mission_complete = std::make_shared<Action>(
        "MarkGateToGateComplete",
        [](PilotBlackboard& bb) {
            if (bb.abort_reason == chart::AbortReason::NONE) {
                (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::FLIGHT_COMPLETE);
                bb.log_event("GATE_TO_GATE_FLIGHT_COMPLETE");
            }
            return Status::SUCCESS;
        });

    std::vector<BTNodePtr> airborne_steps{
        std::make_shared<TakeoffAndClimbNode>(
            "TakeoffAndInitialClimb",
            airport,
            estimator,
            tecs,
            lateral,
            endpoints.runway_end_id,
            450.0,
            obstacle_clearance_agl_ft),
    };
    if (is_xc && flight_plan != nullptr) {
        airborne_steps.push_back(std::make_shared<CrossCountryEnrouteNode>(
            "CrossCountryEnroute",
            *flight_plan,
            estimator,
            tecs,
            lateral,
            radio,
            use_atc,
            terrain,
            airspace,
            airports_catalog,
            avoid_class_b));
    }
    if (approach_procedure != nullptr) {
        airborne_steps.push_back(std::make_shared<InstrumentApproachAndHoldNode>(
            "InstrumentApproachAndHold",
            dest_airport,
            *approach_procedure,
            estimator,
            tecs,
            lateral,
            radio,
            use_atc,
            hold_at_iaf_circuits));
        airborne_steps.push_back(std::make_shared<Selector>(
            "IfrLandingOrMissedHoldComplete",
            std::vector<BTNodePtr>{
                std::make_shared<Condition>(
                    "MissedHoldEstablished",
                    [](const PilotBlackboard& bb) {
                        return bb.outcome == chart::MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED;
                    }),
                std::make_shared<Sequence>(
                    "IfrExitAndShutdown",
                    std::vector<BTNodePtr>{
                        std::make_shared<RunwayExitAndTaxiToParkingNode>(
                            "ExitRunwayAndTaxiToParking",
                            dest_airport,
                            estimator,
                            dest_runway_id,
                            dest_parking_id,
                            radio,
                            use_atc),
                        build_shutdown_tree("PostFlightShutdownAndSecure"),
                        mark_mission_complete,
                    },
                    BtMemoryPolicy::WITH_MEMORY),
            },
            BtMemoryPolicy::WITH_MEMORY));
    } else {
        airborne_steps.push_back(std::make_shared<Selector>(
            "VectoredIlsOrPattern",
            std::vector<BTNodePtr>{
                std::make_shared<Sequence>(
                    "VectoredIlsSeq",
                    std::vector<BTNodePtr>{
                        std::make_shared<Condition>(
                            "IsVectoredIls",
                            [](const PilotBlackboard& bb) { return bb.ils_approach_active; }),
                        std::make_shared<VectoredIlsApproachNode>(
                            "VectoredIlsApproach",
                            dest_airport,
                            dest_runway_id,
                            estimator,
                            tecs,
                            lateral,
                            radio,
                            use_atc),
                    },
                    BtMemoryPolicy::WITH_MEMORY),
                std::make_shared<PatternAndLandingNode>(
                    "TrafficPatternAndLanding",
                    dest_airport,
                    estimator,
                    tecs,
                    lateral,
                    dest_runway_id,
                    is_xc,
                    radio,
                    use_atc),
            },
            BtMemoryPolicy::WITH_MEMORY));
        airborne_steps.push_back(std::make_shared<RunwayExitAndTaxiToParkingNode>(
            "ExitRunwayAndTaxiToParking",
            dest_airport,
            estimator,
            dest_runway_id,
            dest_parking_id,
            radio,
            use_atc));
        airborne_steps.push_back(build_shutdown_tree("PostFlightShutdownAndSecure"));
        airborne_steps.push_back(mark_mission_complete);
    }

    auto flight_sequence = std::make_shared<Sequence>(
        "NominalGateToGateFlight",
        std::vector<BTNodePtr>{
            build_cold_start_tree(),
            std::make_shared<Selector>(
                "PostStartOrSkip",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "AbortedInStart",
                        [](const PilotBlackboard& bb) {
                            return bb.abort_reason != chart::AbortReason::NONE;
                        }),
                    build_post_start_tree(),
                },
                BtMemoryPolicy::WITH_MEMORY),
            std::make_shared<Selector>(
                "TaxiRunupOrSkip",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "AbortedBeforeTaxi",
                        [](const PilotBlackboard& bb) {
                            return bb.abort_reason != chart::AbortReason::NONE;
                        }),
                    std::make_shared<Sequence>(
                        "TaxiAndRunup",
                        std::vector<BTNodePtr>{
                            std::make_shared<SyncAvionicsAndInstrumentsNode>(
                                "SyncAvionicsPostStart", &estimator),
                            std::make_shared<AtcTaxiClearanceNode>(
                                "AtcTaxiClearance", airport, endpoints.runway_end_id, radio, use_atc),
                            std::make_shared<TaxiRouteNode>(
                                "TaxiToRunupPad",
                                airport,
                                estimator,
                                TaxiRouteEndpoints{
                                    endpoints.parking_node_id, endpoints.runup_node_id},
                                chart::FlightPhase::TaxiToRunup,
                                chart::ChecklistRef{chart::ChecklistId::TAXI_TO_RUNUP, {}},
                                0.0,
                                control::TaxiStopPolicy::STOP_AT_END,
                                7.2,
                                2.8,
                                chart::RunwayAccess::EXCLUDE,
                                TaxiLightsMode::TAXI,
                                radio,
                                use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
                                AssignedRoutePolicy::HONOR_ASSIGNED),
                            build_runup_tree(),
                            std::make_shared<Selector>(
                                "HighDaLeanOrSkip",
                                std::vector<BTNodePtr>{
                                    std::make_shared<Condition>(
                                        "AbortedInRunupForLean",
                                        [](const PilotBlackboard& bb) {
                                            return bb.abort_reason != chart::AbortReason::NONE;
                                        }),
                                    std::make_shared<HighAltitudeTakeoffLeanNode>(
                                        "HighAltitudeTakeoffLean"),
                                },
                                BtMemoryPolicy::WITH_MEMORY),
                        },
                        BtMemoryPolicy::WITH_MEMORY),
                },
                BtMemoryPolicy::WITH_MEMORY),
            std::make_shared<Selector>(
                "FlightOpsOrSkip",
                std::vector<BTNodePtr>{
                    std::make_shared<Condition>(
                        "AbortedInRunup",
                        [](const PilotBlackboard& bb) {
                            return bb.abort_reason != chart::AbortReason::NONE;
                        }),
                    std::make_shared<Sequence>(
                        "DeparturePatternLandingAndReturn",
                        std::vector<BTNodePtr>{
                            std::make_shared<TaxiRouteNode>(
                                "TaxiToHoldShort",
                                airport,
                                estimator,
                                TaxiRouteEndpoints{
                                    endpoints.runup_node_id, endpoints.hold_short_node_id},
                                chart::FlightPhase::HoldShort,
                                chart::ChecklistRef{chart::ChecklistId::HOLD_SHORT, {}},
                                5.0,
                                control::TaxiStopPolicy::STOP_AT_END,
                                5.5,
                                2.8,
                                chart::RunwayAccess::EXCLUDE,
                                TaxiLightsMode::TAXI,
                                radio,
                                use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
                                AssignedRoutePolicy::IGNORE_ASSIGNED),
                            before_takeoff_check,
                            std::make_shared<HoldShortClearanceNode>(
                                "HoldShortClearance",
                                airport,
                                endpoints.runway_end_id,
                                radio,
                                use_atc,
                                2.0),
                            sync_dg_at_hold_short,
                            std::make_shared<WaitDuration>("HoldShortDgSyncPulse", 0.2),
                            release_dg_knob,
                            std::make_shared<TaxiRouteNode>(
                                "TaxiLineupRunway",
                                airport,
                                estimator,
                                TaxiRouteEndpoints{
                                    endpoints.hold_short_node_id, endpoints.lineup_node_id},
                                chart::FlightPhase::Lineup,
                                chart::ChecklistRef{chart::ChecklistId::LINEUP, {}},
                                0.0,
                                control::TaxiStopPolicy::STOP_AT_END,
                                5.0,
                                2.8,
                                chart::RunwayAccess::INCLUDE,
                                TaxiLightsMode::LINEUP),
                            std::make_shared<Selector>(
                                "TakeoffAndFlightOrAbort",
                                std::vector<BTNodePtr>{
                                    std::make_shared<Sequence>(
                                        "TakeoffPatternLandingAndReturn",
                                        std::move(airborne_steps),
                                        BtMemoryPolicy::WITH_MEMORY),
                                    std::make_shared<Sequence>(
                                        "AbortedTakeoffShutdownSeq",
                                        std::vector<BTNodePtr>{
                                            std::make_shared<Condition>(
                                                "IsAbortedTakeoff",
                                                [](const PilotBlackboard& bb) {
                                                    return bb.outcome ==
                                                           chart::MissionOutcome::ABORTED_TAKEOFF;
                                                }),
                                            build_shutdown_tree("AbortedTakeoffShutdown"),
                                        },
                                        BtMemoryPolicy::WITH_MEMORY),
                                    std::make_shared<Condition>(
                                        "DivertedMaxGoArounds",
                                        [](const PilotBlackboard& bb) {
                                            return bb.outcome ==
                                                   chart::MissionOutcome::DIVERTED_MAX_GO_AROUNDS;
                                        }),
                                },
                                BtMemoryPolicy::WITH_MEMORY),
                        },
                        BtMemoryPolicy::WITH_MEMORY),
                },
                BtMemoryPolicy::WITH_MEMORY),
        },
        BtMemoryPolicy::WITH_MEMORY);

    return std::make_shared<Timeout>(
        "GateToGateMissionTimeout", std::move(flight_sequence), mission_timeout_s);
}

// ---------------------------------------------------------------------------
// GateToGatePilot Implementation
// ---------------------------------------------------------------------------

namespace {

std::map<std::string, chart::Airport> build_initial_catalog(
    const chart::Airport& dep_ap,
    const chart::Airport& dst_ap,
    const PilotConfig& cfg) {
    std::map<std::string, chart::Airport> cat;
    if (cfg.airports_catalog.has_value()) {
        cat = *cfg.airports_catalog;
    } else if (cfg.terrain != nullptr || dst_ap.icao != dep_ap.icao) {
        try {
            cat = chart::load_norcal_airports();
        } catch (const std::exception& exc) {
            (void)exc;
        }
    }
    cat[dep_ap.icao] = dep_ap;
    cat[dst_ap.icao] = dst_ap;
    return cat;
}

chart::FieldOpsMode resolve_field_ops_mode(
    const chart::Airport& dep_ap,
    const chart::Airport& dst_ap,
    const PilotConfig& cfg,
    const std::string& dep_rwy_id,
    const std::string& dst_rwy_id,
    const chart::WeightAndBalanceReport& wb_report,
    double dep_obs_agl_ft) {
    const auto dep_ref = dep_ap.get_runway_by_end(dep_rwy_id);
    const auto dst_ref = dst_ap.get_runway_by_end(dst_rwy_id);
    if (cfg.field_ops_mode == chart::FieldOpsMode::AUTO) {
        auto is_soft = [](chart::SurfaceType s) {
            return s == chart::SurfaceType::TURF || s == chart::SurfaceType::GRASS ||
                   s == chart::SurfaceType::GRAVEL || s == chart::SurfaceType::DIRT;
        };
        if (is_soft(dep_ref.runway.surface) || is_soft(dst_ref.runway.surface)) {
            return chart::FieldOpsMode::SOFT_FIELD;
        }
        if (dep_ref.runway.length_ft <= 2800.0 &&
            (wb_report.gross_weight_lbs >= 2200.0 || dep_obs_agl_ft >= 40.0)) {
            return chart::FieldOpsMode::SHORT_FIELD;
        }
        return chart::FieldOpsMode::NORMAL;
    }
    return cfg.field_ops_mode;
}

std::string build_bt_signature(const PilotBlackboard& bb, const std::vector<std::string>& path = {}) {
    std::string sig = std::string(chart::to_string(bb.phase)) + "|" +
                      std::string(chart::to_string(bb.active_checklist.id)) + "|" +
                      bb.active_checklist.detail + "|" +
                      std::string(chart::to_string(bb.outcome)) + "|" +
                      std::string(chart::to_string(bb.abort_reason)) + "|" +
                      bb.active_waypoint + "|" +
                      bb.emergency_landing_site_id.value_or("") + "|" +
                      bb.active_procedure_id.value_or("") + "|" + bb.holding_fix + "|" +
                      std::string(chart::to_string(bb.holding_entry_type)) + "|" +
                      bb.traffic_threat_callsign;
    for (const auto& p : path) {
        sig.push_back('|');
        sig += p;
    }
    return sig;
}

chart::DiversionReason map_go_around_to_diversion(control::GoAroundReason r) noexcept {
    switch (r) {
    case control::GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT:
        return chart::DiversionReason::EXCESSIVE_CROSSWIND_LIMIT;
    case control::GoAroundReason::BALKED_LANDING_GUST:
        return chart::DiversionReason::BALKED_LANDING_GUST;
    case control::GoAroundReason::WIND_SHEAR_ESCAPE:
        return chart::DiversionReason::WIND_SHEAR_ESCAPE;
    default:
        return chart::DiversionReason::EXCESSIVE_CROSSWIND;
    }
}

}  // namespace

GateToGatePilot::GateToGatePilot(PilotConfig config)
    : airport(config.airport),
      destination_airport(
          config.destination_airport.has_value() ? *config.destination_airport : airport),
      terrain(config.terrain),
      obstacles(
          config.obstacles != nullptr
              ? config.obstacles
              : (config.terrain != nullptr ? config.terrain->obstacle_catalog() : nullptr)),
      airports_catalog(build_initial_catalog(airport, destination_airport, config)),
      tracon(chart::build_norcal_tracon_catalog()),
      weight_balance(config.weight_balance),
      enable_emergencies(config.enable_emergencies),
      start_airborne(config.start_airborne),
      stop_after_diversion_landing(config.stop_after_diversion_landing),
      avoid_class_b(config.avoid_class_b),
      pattern_entry_mode(config.pattern_entry_mode),
      hold_at_iaf_circuits(std::max(0, config.hold_at_iaf_circuits)),
      use_atc(config.use_atc),
      scenario_id(std::move(config.scenario_id)),
      destination_parking_id_(config.destination_parking_id),
      initial_fuel_left_gal_(config.initial_fuel_left_gal),
      initial_fuel_right_gal_(config.initial_fuel_right_gal),
      enforce_wb_gate_(config.enforce_wb_gate),
      wb_report_(weight_balance.evaluate(initial_fuel_left_gal_, initial_fuel_right_gal_)),
      estimator_(airport, weight_balance),
      radio_(config.callsign),
      glide_solver_(&airports_catalog, terrain, obstacles),
      airframe_icing_supervisor_(tecs_, lateral_, airports_catalog, terrain),
      mountain_downdraft_supervisor_(tecs_, lateral_, terrain),
      convective_supervisor_(tecs_, lateral_, terrain),
      has_been_airborne_(config.start_airborne),
      force_ils_approach_(config.force_ils_approach) {
    fcc_init(&fcc_);
    adahrs_voter_reset(&shadow_voter_);

    const std::string dep_rwy_id = config.runway_end_id.value_or(first_runway_end_id(airport));
    std::string dst_rwy_id = config.destination_runway_id.value_or(
        (destination_airport.icao == airport.icao)
            ? dep_rwy_id
            : first_runway_end_id(destination_airport));

    if (config.airspace.has_value()) {
        airspace = std::move(config.airspace);
    } else if (airports_catalog.size() > 1 || avoid_class_b) {
        airspace = chart::build_norcal_airspace(airports_catalog);
    }

    if (config.procedures.has_value()) {
        procedures = std::move(config.procedures);
    } else if (config.approach_procedure_id.has_value()) {
        procedures = chart::build_norcal_procedures(
            airports_catalog, chart::norcal_vors(), terrain, obstacles);
    }

    if (config.approach_procedure_id.has_value() && procedures.has_value()) {
        if (const auto* proc = procedures->get(*config.approach_procedure_id)) {
            approach_procedure = *proc;
            dst_rwy_id = approach_procedure->runway_end_id;
        }
    }
    dst_rwy_id_ = dst_rwy_id;

    const chart::AirspaceCatalog* airspace_ptr = airspace.has_value() ? &(*airspace) : nullptr;
    FlightPlanRequest fp_req;
    fp_req.departure = &airport;
    fp_req.destination = &destination_airport;
    fp_req.departure_runway_id = dep_rwy_id;
    fp_req.destination_runway_id = dst_rwy_id;
    fp_req.departure_parking_id = config.parking_node_id;
    fp_req.destination_parking_id = config.destination_parking_id;
    fp_req.cruise_alt_msl_ft = config.cruise_alt_msl_ft;
    fp_req.cruise_ias_kt = config.cruise_ias_kt;
    fp_req.terrain = terrain;
    fp_req.obstacles = obstacles;
    fp_req.wind_from_true_deg = 310.0;
    fp_req.min_terrain_clearance_ft = 1200.0;
    fp_req.airspace = airspace_ptr;
    fp_req.airspace_filter = {avoid_class_b, false, {}};
    fp_req.pattern_entry_mode = pattern_entry_mode;
    fp_req.wind = {config.wind_east_mps, config.wind_north_mps};
    flight_plan_ = build_flight_plan(fp_req);

    const double dep_obs_agl_ft =
        (obstacles != nullptr) ? obstacles->max_departure_obstacle_agl_ft(airport, dep_rwy_id, 1500.0) : 0.0;
    departure_obstacle_clearance_agl_ft =
        (dep_obs_agl_ft > 15.0) ? std::max(50.0, std::min(250.0, dep_obs_agl_ft + 35.0)) : 50.0;

    field_ops_mode = resolve_field_ops_mode(
        airport, destination_airport, config, dep_rwy_id, dst_rwy_id, wb_report_, dep_obs_agl_ft);

    const auto dst_rwy_ref = destination_airport.get_runway_by_end(dst_rwy_id);
    diversion_heading_true_deg_ = dst_rwy_ref.thr.heading_true_deg;

    auto [resolved_runup, resolved_hold, resolved_lineup] = resolve_runway_ground_nodes(
        airport, dep_rwy_id, config.runup_node_id, config.hold_short_node_id, config.lineup_node_id);

    if (start_airborne && (config.force_ils_approach || approach_procedure.has_value())) {
        estimator_.set_reference_airport(destination_airport);
    }

    const double route_dist_m = chart::distance_m(
        chart::LatLon{airport.ref_lat_deg, airport.ref_lon_deg},
        chart::LatLon{destination_airport.ref_lat_deg, destination_airport.ref_lon_deg});
    const double xc_min_timeout_s = std::max(2600.0, route_dist_m / 24.0 + 1800.0);
    effective_timeout_s_ = flight_plan_.is_cross_country
                               ? std::max(config.mission_timeout_s, xc_min_timeout_s)
                               : config.mission_timeout_s;

    bb_.shutdown_after_runup = false;
    bb_.runway_end_id = dep_rwy_id;
    bb_.parking_node_id = config.destination_parking_id;
    bb_.pattern_alt_msl_ft = destination_airport.elevation_ft + config.pattern_alt_agl_ft;
    bb_.cruise_ias_kt = config.cruise_ias_kt;
    bb_.max_go_arounds = config.max_go_arounds;
    bb_.departure_icao = airport.icao;
    bb_.destination_icao = destination_airport.icao;
    bb_.destination_runway_id = dst_rwy_id;
    bb_.is_cross_country = flight_plan_.is_cross_country;
    bb_.cruise_alt_msl_ft = flight_plan_.cruise_alt_msl_ft;
    bb_.field_ops_mode = field_ops_mode;
    bb_.surface_contamination = config.surface_contamination;
    bb_.runway_rcc = chart::surface_contamination_rcc(config.surface_contamination);
    bb_.wb_within_envelope = wb_report_.within_normal_envelope;
    bb_.gross_weight_lbs = wb_report_.gross_weight_lbs;
    bb_.cg_x_in = wb_report_.cg_x_in;

    if (start_airborne) {
        bb_.actuators = PilotControlState::cold_and_dark();
        bb_.actuators.guidance.direct_surface_override = 0;
        bb_.actuators.bus.parking_brake = 0;
        bb_.actuators.bus.flaps_detent_deg = 0;
        bb_.actuators.bus.throttle = 0.65f;
        bb_.actuators.bus.mixture = 1.0f;
        bb_.actuators.bus.carb_heat = 0;
        bb_.actuators.bus.primer_locked = 1;
        bb_.actuators.bus.fuel_selector = FUEL_SEL_BOTH;
        bb_.actuators.bus.magneto_switch = MAG_BOTH;
        bb_.actuators.bus.master_bat = 1;
        bb_.actuators.bus.master_alt = 1;
        bb_.actuators.bus.avionics_master = 1;
        bb_.actuators.bus.beacon_light = 1;
        bb_.actuators.bus.nav_lights = 1;
        bb_.actuators.bus.strobe_lights = 1;

        bb_.phase = chart::FlightPhase::CruiseNavigation;
        bb_.active_checklist = {chart::ChecklistId::AIRBORNE_MISSION, {}};
        if (approach_procedure.has_value()) {
            bb_.phase = chart::FlightPhase::InstrumentApproach;
            bb_.active_checklist = {
                chart::ChecklistId::IFR,
                chart::approach_type_to_string(approach_procedure->approach_type),
            };
            bb_.active_procedure_id = approach_procedure->id;
            tree_ = build_airborne_mission_tree();
        } else if (config.force_ils_approach && dst_rwy_ref.thr.ils.has_value()) {
            std::map<std::string, chart::Airport> single_ap{
                {destination_airport.icao, destination_airport}};
            WeatherDiversionRequest wx_req;
            wx_req.pos = {destination_airport.ref_lat_deg, destination_airport.ref_lon_deg};
            wx_req.airports = &single_ap;
            wx_req.wind_from_true_deg = 310.0;
            wx_req.terrain = terrain;
            wx_req.reason = chart::DiversionReason::IMC_ILS_APPROACH;
            wx_req.require_ils = true;
            auto div = select_weather_diversion_alternate(wx_req);
            if (div.runway_end_id != dst_rwy_id && dst_rwy_ref.thr.ils.has_value()) {
                const auto iaf_enu = dst_rwy_ref.runway.enu_from_local(
                    dst_rwy_id,
                    chart::RunwayLocalCoord{-10500.0, 0.0},
                    chart::LatLonRef{chart::LatLon{
                        destination_airport.ref_lat_deg, destination_airport.ref_lon_deg}});
                const auto iaf_ll = destination_airport.enu_to_latlon(iaf_enu);
                div = DiversionPlan{
                    chart::DiversionReason::IMC_ILS_APPROACH,
                    destination_airport,
                    dst_rwy_id,
                    dst_rwy_ref.thr.ils,
                    iaf_ll.lat_deg,
                    iaf_ll.lon_deg,
                    dst_rwy_ref.thr.elevation_ft + 1850.0,
                    dst_rwy_ref.thr.heading_true_deg,
                    10500.0,
                };
            }
            tree_ = std::make_shared<Timeout>(
                "AirborneIlsTimeout",
                std::make_shared<WeatherDiversionAndIlsNode>(
                    "DirectIlsApproach",
                    std::move(div),
                    estimator_,
                    tecs_,
                    lateral_,
                    terrain,
                    &radio_,
                    use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
                    stop_after_diversion_landing ? PostLandingPolicy::STOP_ON_RUNWAY
                                                 : PostLandingPolicy::CONTINUE_TAXI),
                effective_timeout_s_);
        } else {
            tree_ = build_airborne_mission_tree();
        }
    } else {
        const auto* proc_ptr = approach_procedure.has_value() ? &(*approach_procedure) : nullptr;
        tree_ = build_phase2_flight_mission_tree(
            airport,
            estimator_,
            tecs_,
            lateral_,
            GateToGateEndpoints{
                config.parking_node_id,
                resolved_runup,
                resolved_hold,
                resolved_lineup,
                dep_rwy_id,
            },
            effective_timeout_s_,
            &flight_plan_,
            &radio_,
            use_atc,
            departure_obstacle_clearance_agl_ft,
            terrain,
            airspace_ptr,
            &airports_catalog,
            avoid_class_b,
            proc_ptr,
            hold_at_iaf_circuits);
    }

    prev_bt_signature_ = build_bt_signature(bb_);
}

void GateToGatePilot::reset_fcc_faults() noexcept {
    fcc_reset_fault_latches(&fcc_);
    adahrs_voter_reset(&shadow_voter_);
}

void GateToGatePilot::trigger_weather_diversion(
    const EstimatedState& est,
    chart::DiversionReason reason,
    bool exclude_dest,
    const std::unordered_set<std::string>& extra_exclude) {
    if (exclude_dest) {
        excluded_diversion_icaos_.insert(upper_copy(destination_airport.icao));
    }
    for (const auto& c : extra_exclude) {
        excluded_diversion_icaos_.insert(upper_copy(c));
    }
    WeatherDiversionRequest req;
    req.pos = {est.lat_deg, est.lon_deg};
    req.airports = &airports_catalog;
    req.exclude_icaos = excluded_diversion_icaos_;
    req.wind_from_true_deg = (est.wind_speed_kt > 2.0) ? est.wind_from_true_deg : 310.0;
    req.terrain = terrain;
    req.reason = reason;
    req.require_ils = true;
    req.station_metars = observed_metars_.empty() ? nullptr : &observed_metars_;
    const auto div = select_weather_diversion_alternate(req);
    bb_.log_event("VFR_INTO_IMC_ABORTING_" + destination_airport.icao);
    active_emergency_node_ = std::make_shared<WeatherDiversionAndIlsNode>(
        "WeatherDiversionAndIls",
        div,
        estimator_,
        tecs_,
        lateral_,
        terrain,
        &radio_,
        use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
        stop_after_diversion_landing ? PostLandingPolicy::STOP_ON_RUNWAY
                                     : PostLandingPolicy::CONTINUE_TAXI);
}

void GateToGatePilot::trigger_nearest_runway_diversion(
    const EstimatedState& est, chart::DiversionReason reason) {
    const double wind_dir = (est.wind_speed_kt > 2.0) ? est.wind_from_true_deg : 310.0;
    double best_score = -1e12;
    const chart::Airport* best_ap = nullptr;
    std::string best_rwy_id;
    for (const auto& [icao, ap] : airports_catalog) {
        (void)icao;
        const double d_m = chart::distance_m(
            chart::LatLon{est.lat_deg, est.lon_deg}, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg});
        for (const auto& [rid, rwy] : ap.runways) {
            (void)rid;
            for (const auto* thr_ptr : {&rwy.end_a, &rwy.end_b}) {
                const double hw =
                    std::cos(chart::heading_diff_deg(wind_dir, thr_ptr->heading_true_deg) * chart::DEG_TO_RAD);
                const double score = -d_m + 300.0 * hw + std::min(300.0, rwy.length_ft * 0.05);
                if (score > best_score) {
                    best_score = score;
                    best_ap = &ap;
                    best_rwy_id = thr_ptr->id;
                }
            }
        }
    }
    if (best_ap == nullptr) {
        return;
    }
    const auto rwy_ref = best_ap->get_runway_by_end(best_rwy_id);
    const double iaf_dist_m = 3600.0;
    const auto iaf_enu = rwy_ref.runway.enu_from_local(
        best_rwy_id,
        chart::RunwayLocalCoord{-iaf_dist_m, 0.0},
        chart::LatLonRef{chart::LatLon{best_ap->ref_lat_deg, best_ap->ref_lon_deg}});
    const auto iaf_ll = best_ap->enu_to_latlon(iaf_enu);
    const double gs_deg = rwy_ref.thr.ils.has_value() ? rwy_ref.thr.ils->glideslope_deg : 3.0;
    double iaf_alt =
        rwy_ref.thr.elevation_ft +
        (iaf_dist_m * std::tan(gs_deg * chart::DEG_TO_RAD) * chart::FT_PER_M);
    iaf_alt = std::max(
        rwy_ref.thr.elevation_ft + 700.0, std::min(rwy_ref.thr.elevation_ft + 1200.0, iaf_alt));
    if (terrain != nullptr) {
        iaf_alt = std::max(iaf_alt, terrain->elevation_ft(iaf_ll) + 600.0);
    }
    DiversionPlan div{
        reason,
        *best_ap,
        best_rwy_id,
        rwy_ref.thr.ils,
        iaf_ll.lat_deg,
        iaf_ll.lon_deg,
        iaf_alt,
        rwy_ref.thr.heading_true_deg,
        chart::distance_m(
            chart::LatLon{est.lat_deg, est.lon_deg},
            chart::LatLon{best_ap->ref_lat_deg, best_ap->ref_lon_deg}),
    };
    active_emergency_node_ = std::make_shared<WeatherDiversionAndIlsNode>(
        "LowOilPrecautionaryDiversion",
        std::move(div),
        estimator_,
        tecs_,
        lateral_,
        terrain,
        &radio_,
        use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
        stop_after_diversion_landing ? PostLandingPolicy::STOP_ON_RUNWAY
                                     : PostLandingPolicy::CONTINUE_TAXI);
}

void GateToGatePilot::trigger_warm_valley_diversion(
    const EstimatedState& est, const chart::Airport& warm_ap) {
    const double wind_dir = (est.wind_speed_kt > 2.0) ? est.wind_from_true_deg : 310.0;
    double best_score = -1e12;
    std::string best_rwy_id = first_runway_end_id(warm_ap);
    for (const auto& [rid, rwy] : warm_ap.runways) {
        (void)rid;
        const bool is_paved = (rwy.surface == chart::SurfaceType::ASPHALT ||
                               rwy.surface == chart::SurfaceType::CONCRETE);
        const double paved_bonus = is_paved ? 150.0 : 0.0;
        for (const auto* thr_ptr : {&rwy.end_a, &rwy.end_b}) {
            const double hw =
                std::cos(chart::heading_diff_deg(wind_dir, thr_ptr->heading_true_deg) * chart::DEG_TO_RAD);
            const double ils_bonus = thr_ptr->ils.has_value() ? 200.0 : 0.0;
            const double score =
                300.0 * hw + ils_bonus + paved_bonus + std::min(250.0, rwy.length_ft * 0.04);
            if (score > best_score) {
                best_score = score;
                best_rwy_id = thr_ptr->id;
            }
        }
    }
    const auto rwy_ref = warm_ap.get_runway_by_end(best_rwy_id);
    const double iaf_dist_m = 4500.0;
    const auto iaf_enu = rwy_ref.runway.enu_from_local(
        best_rwy_id,
        chart::RunwayLocalCoord{-iaf_dist_m, 0.0},
        chart::LatLonRef{chart::LatLon{warm_ap.ref_lat_deg, warm_ap.ref_lon_deg}});
    const auto iaf_ll = warm_ap.enu_to_latlon(iaf_enu);
    const double gs_deg = rwy_ref.thr.ils.has_value() ? rwy_ref.thr.ils->glideslope_deg : 3.0;
    double iaf_alt =
        rwy_ref.thr.elevation_ft +
        (iaf_dist_m * std::tan(gs_deg * chart::DEG_TO_RAD) * chart::FT_PER_M);
    iaf_alt = std::max(
        rwy_ref.thr.elevation_ft + 800.0, std::min(rwy_ref.thr.elevation_ft + 1500.0, iaf_alt));
    if (terrain != nullptr) {
        iaf_alt = std::max(iaf_alt, terrain->elevation_ft(iaf_ll) + 600.0);
    }
    DiversionPlan div{
        chart::DiversionReason::AIRFRAME_ICING_WARM_VALLEY_DIVERSION,
        warm_ap,
        best_rwy_id,
        rwy_ref.thr.ils,
        iaf_ll.lat_deg,
        iaf_ll.lon_deg,
        iaf_alt,
        rwy_ref.thr.heading_true_deg,
        chart::distance_m(
            chart::LatLon{est.lat_deg, est.lon_deg},
            chart::LatLon{warm_ap.ref_lat_deg, warm_ap.ref_lon_deg}),
    };
    destination_airport = warm_ap;
    bb_.destination_icao = warm_ap.icao;
    bb_.destination_runway_id = best_rwy_id;
    bb_.log_event("AIRFRAME_ICING_DIVERTING_TO_" + warm_ap.icao + "_RWY_" + best_rwy_id);
    active_emergency_node_ = std::make_shared<WeatherDiversionAndIlsNode>(
        "AirframeIcingWarmDiversion",
        std::move(div),
        estimator_,
        tecs_,
        lateral_,
        terrain,
        &radio_,
        use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
        stop_after_diversion_landing ? PostLandingPolicy::STOP_ON_RUNWAY
                                     : PostLandingPolicy::CONTINUE_TAXI);
}

void GateToGatePilot::trigger_wind_diversion(
    const EstimatedState& est, const AvionicsSensorInput& sensors, chart::DiversionReason reason) {
    const double w_dir =
        (est.wind_speed_kt > 2.0)
            ? est.wind_from_true_deg
            : (sensors.fisb_metar.has_value() ? sensors.fisb_metar->wind_dir_deg : 310.0);
    const double w_spd = std::max(
        est.wind_speed_kt, sensors.fisb_metar.has_value() ? sensors.fisb_metar->wind_speed_kt : 0.0);
    std::unordered_set<std::string> exclude{upper_copy(destination_airport.icao)};
    WindDiversionRequest req;
    req.pos = {est.lat_deg, est.lon_deg};
    req.airports = &airports_catalog;
    req.wind_from_true_deg = w_dir;
    req.wind_speed_kt = w_spd;
    req.exclude_icaos = std::move(exclude);
    req.terrain = terrain;
    req.reason = reason;
    const auto div = select_wind_diversion_alternate(req);
    bb_.abort_reason = chart::AbortReason::NONE;
    (void)chart::transition_outcome(bb_.outcome, chart::MissionOutcome::IN_PROGRESS);
    last_status_ = Status::RUNNING;
    bb_.log_event("WIND_DIVERSION_TO_" + div.alternate_airport.icao + "_RWY_" + div.runway_end_id);
    active_emergency_node_ = std::make_shared<WeatherDiversionAndIlsNode>(
        "WindDiversionAndIls",
        div,
        estimator_,
        tecs_,
        lateral_,
        terrain,
        &radio_,
        use_atc ? AtcUsagePolicy::USE_ATC : AtcUsagePolicy::NONE,
        PostLandingPolicy::STOP_ON_RUNWAY);
}

void GateToGatePilot::update_emergency_monitors(
    const AvionicsSensorInput& sensors, EstimatedState& est, double dt) {
    if (!enable_emergencies) {
        return;
    }

    if ((!est.weight_on_wheels) && est.wheel_agl_ft >= 25.0) {
        has_been_airborne_ = true;
    }

    if (est.pitot_blocked) {
        bb_.pitot_fault_detected = true;
        auto_pitot_heat_ = true;
        if (!pitot_fault_logged_) {
            pitot_fault_logged_ = true;
            bb_.log_event("PITOT_BLOCKED_SYNTHETIC_IAS_ACTIVE");
            bb_.log_event("PITOT_HEAT_AUTO_ON");
        }
    } else {
        if (pitot_fault_logged_) {
            pitot_fault_logged_ = false;
            bb_.log_event("PITOT_BLOCKED_RECOVERED");
        }
        if (est.pitot_heat_recommended && !alt_supervisor_.load_shed_active()) {
            auto_pitot_heat_ = true;
        } else if (est.oat_c > 4.0 && auto_pitot_heat_) {
            auto_pitot_heat_ = false;
        }
    }

    if (est.static_port_blocked) {
        bb_.static_port_fault_detected = true;
        if (!static_fault_logged_) {
            static_fault_logged_ = true;
            bb_.log_event("STATIC_PORT_BLOCKED_GPS_ALT_ACTIVE");
        }
    } else {
        if (static_fault_logged_) {
            static_fault_logged_ = false;
            bb_.log_event("STATIC_PORT_BLOCKED_RECOVERED");
        }
    }

    if (est.vacuum_gyro_failed) {
        bb_.vacuum_fault_detected = true;
        bb_.partial_panel_active = true;
        if (!vac_fault_logged_) {
            vac_fault_logged_ = true;
            bb_.log_event("VACUUM_GYRO_FAILED_PARTIAL_PANEL_ACTIVE");
        }
    } else {
        bb_.partial_panel_active = false;
    }

    const bool is_engine_out_node =
        dynamic_cast<EngineOutEmergencyNode*>(active_emergency_node_.get()) != nullptr;

    if (has_been_airborne_ && (!est.weight_on_wheels) && est.wheel_agl_ft >= 25.0 &&
        sensors.engine_audible_firing && sensors.tach_rpm >= 900.0 &&
        sensors.bus_voltage_v < 10.0 && (!is_engine_out_node) && (!bb_.flight_completed)) {
        blackout_s_ += dt;
        if (blackout_s_ >= 0.5) {
            bb_.electrical_blackout_detected = true;
            estimator_.mutable_state().flaps_inoperable = true;
            est.flaps_inoperable = true;
            bb_.log_event("ELECTRICAL_BLACKOUT_STEAM_GAUGES_ONLY");
        }
    } else {
        blackout_s_ = 0.0;
    }

    const double flap_rate_dps =
        prev_flaps_pos_deg_.has_value()
            ? (std::abs(sensors.flaps_position_deg - *prev_flaps_pos_deg_) / std::max(1e-4, dt))
            : 0.0;
    prev_flaps_pos_deg_ = sensors.flaps_position_deg;
    const double flap_err_deg =
        std::abs(static_cast<double>(bb_.actuators.bus.flaps_detent_deg) - sensors.flaps_position_deg);
    if (bb_.actuators.bus.master_bat && sensors.bus_voltage_v >= 18.0) {
        if (!est.flaps_inoperable) {
            if (flap_err_deg > 4.0 && flap_rate_dps < 0.8) {
                flaps_stuck_s_ += dt;
                if (flaps_stuck_s_ >= 2.2) {
                    estimator_.mutable_state().flaps_inoperable = true;
                    est.flaps_inoperable = true;
                    bb_.flaps_inoperable_detected = true;
                    bb_.flaps_stuck_deg = sensors.flaps_position_deg;
                    bb_.log_event(
                        "FLAPS_INOPERABLE_DETECTED_AT_" +
                        fmt_double("%.0f", std::round(sensors.flaps_position_deg)) + "DEG");
                }
            } else {
                flaps_stuck_s_ = std::max(0.0, flaps_stuck_s_ - 2.0 * dt);
            }
        } else {
            if (flap_err_deg <= 2.0) {
                flaps_track_ok_s_ += dt;
                if (flaps_track_ok_s_ >= 1.0) {
                    estimator_.mutable_state().flaps_inoperable = false;
                    est.flaps_inoperable = false;
                    flaps_stuck_s_ = 0.0;
                    flaps_track_ok_s_ = 0.0;
                    bb_.log_event("FLAPS_OPERATION_RESTORED");
                }
            } else {
                flaps_track_ok_s_ = 0.0;
            }
        }
    } else {
        flaps_stuck_s_ = 0.0;
        flaps_track_ok_s_ = 0.0;
    }

    if (has_been_airborne_ && (!est.weight_on_wheels) && est.wheel_agl_ft >= 100.0 &&
        sensors.engine_audible_firing && sensors.tach_rpm >= 1000.0 &&
        sensors.oil_pressure_psi < 25.0 && (!is_engine_out_node) && (!bb_.flight_completed)) {
        low_oil_s_ += dt;
        if (low_oil_s_ >= 3.0) {
            if (!bb_.low_oil_pressure_inflight_detected) {
                bb_.low_oil_pressure_inflight_detected = true;
                bb_.log_event("INFLIGHT_LOW_OIL_PRESSURE_PRECAUTIONARY_DIVERSION");
            }
            if (!active_emergency_node_ && est.valid_position) {
                trigger_nearest_runway_diversion(est, chart::DiversionReason::LOW_OIL_PRESSURE);
            }
        }
    } else {
        low_oil_s_ = std::max(0.0, low_oil_s_ - 2.0 * dt);
    }

    const bool ua_excluded_phase =
        (bb_.phase == chart::FlightPhase::TakeoffRoll ||
         bb_.phase == chart::FlightPhase::AbortedTakeoff ||
         bb_.phase == chart::FlightPhase::RolloutAndExit ||
         bb_.phase == chart::FlightPhase::TaxiToParking ||
         bb_.phase == chart::FlightPhase::ShutdownAndSecure ||
         bb_.phase == chart::FlightPhase::UnusualAttitudeRecovery);
    if (has_been_airborne_ && (!est.weight_on_wheels) && est.wheel_agl_ft >= 80.0 &&
        (!ua_recovery_active_) && (!is_engine_out_node) && (!bb_.flight_completed) &&
        (!ua_excluded_phase)) {
        const bool severe_upset =
            std::abs(est.roll_deg) > 42.0 || est.pitch_deg > 22.0 || est.pitch_deg < -18.0;
        const bool deep_stall =
            (bb_.phase != chart::FlightPhase::ApproachAndLanding) && est.stall_warning &&
            (est.ias_kt < 52.0 || std::abs(est.roll_deg) > 22.0 || est.pitch_deg > 16.0);
        if (severe_upset || deep_stall) {
            auto_stall_s_ += dt;
            if (auto_stall_s_ >= 0.15) {
                auto_stall_s_ = 0.0;
                ua_recovery_active_ = true;
                ua_stable_s_ = 0.0;
                ua_elapsed_s_ = 0.0;
                ua_pre_phase_ = bb_.phase;
                lateral_.reset();
                tecs_.reset(
                    std::max(0.20, std::min(1.0, static_cast<double>(bb_.actuators.bus.throttle))),
                    std::max(-10.0, std::min(12.0, est.pitch_deg)),
                    std::max(-0.55, std::min(0.55, static_cast<double>(bb_.actuators.bus.elevator_trim))));
                (void)chart::transition_phase(bb_.phase, chart::FlightPhase::UnusualAttitudeRecovery);
                bb_.active_checklist = {chart::ChecklistId::UNUSUAL_ATTITUDE_RECOVERY, {}};
                bb_.log_event("AUTO_STALL_UPSET_RECOVERY_ENGAGED");
            }
        } else {
            auto_stall_s_ = std::max(0.0, auto_stall_s_ - 2.0 * dt);
        }
    } else {
        auto_stall_s_ = 0.0;
    }

    if (has_been_airborne_ && (!est.weight_on_wheels) && est.valid_position && (!is_engine_out_node)) {
        chart::GlideQuery q;
        q.airports = &airports_catalog;
        q.terrain = terrain;
        q.obstacles = obstacles;
        q.sim_time_s = est.sim_time_s;
        q.pos = {est.lat_deg, est.lon_deg, est.alt_msl_ft};
        q.heading_true_deg = est.heading_true_deg;
        q.wind = {est.wind_east_mps, est.wind_north_mps};
        q.oat_c = est.oat_c;
        q.flaps_deg = est.flaps_deg;
        q.prop_state =
            est.prop_windmilling ? chart::PropState::WINDMILLING : chart::PropState::SEIZED;
        q.weight_scale_factor = est.weight_scale_factor;
        q.icing_state =
            est.airframe_icing_suspected ? chart::IcingState::AIRFRAME_ICING_SUSPECTED
                                         : chart::IcingState::CLEAN;
        const auto& sol = glide_solver_.maybe_update(q, chart::SolvePolicy::CACHED);
        bb_.glide_footprint_ring.assign(
            sol.footprint_ring_latlon.begin(), sol.footprint_ring_latlon.end());
    }

    if (has_been_airborne_ && (!est.weight_on_wheels) && est.wheel_agl_ft >= 35.0 &&
        (!is_engine_out_node) && (!bb_.flight_completed)) {
        const bool engine_dead =
            (!sensors.engine_audible_firing) ||
            (sensors.tach_rpm < 500.0 && bb_.actuators.bus.throttle > 0.25f);
        if (engine_dead) {
            engine_fail_s_ += dt;
            if (engine_fail_s_ >= 0.45) {
                engine_fail_s_ = 0.0;
                suspended_emergency_node_ = active_emergency_node_;
                pre_engine_out_airport_ = estimator_.airport();
                active_emergency_node_ = std::make_shared<EngineOutEmergencyNode>(
                    "EngineOutEmergency",
                    estimator_,
                    tecs_,
                    lateral_,
                    glide_solver_,
                    airports_catalog,
                    &radio_,
                    use_atc,
                    terrain);
                return;
            }
        } else {
            engine_fail_s_ = std::max(0.0, engine_fail_s_ - 2.0 * dt);
        }
    }

    if (has_been_airborne_ && (!est.weight_on_wheels) && est.valid_position &&
        sensors.fisb_metar.has_value()) {
        if (dynamic_cast<WeatherDiversionAndIlsNode*>(active_emergency_node_.get()) != nullptr &&
            bb_.diversion_airport_icao.has_value() && est.wheel_agl_ft >= 400.0 &&
            upper_copy(sensors.fisb_metar->station_icao) == upper_copy(*bb_.diversion_airport_icao) &&
            is_metar_below_ils_minimums(sensors.fisb_metar)) {
            const std::string cur_div = upper_copy(*bb_.diversion_airport_icao);
            bool has_remaining = false;
            for (const auto& [ap_code, ap] : airports_catalog) {
                (void)ap;
                const std::string uc = upper_copy(ap_code);
                if (excluded_diversion_icaos_.count(uc) == 0 && uc != cur_div) {
                    has_remaining = true;
                    break;
                }
            }
            if (has_remaining) {
                alt_below_min_s_ += dt;
                if (alt_below_min_s_ >= 0.8) {
                    alt_below_min_s_ = 0.0;
                    bb_.log_event("DIVERSION_ALTERNATE_BELOW_ILS_MINIMUMS_" + cur_div);
                    trigger_weather_diversion(
                        est, chart::DiversionReason::ALTERNATE_BELOW_ILS_MINIMUMS, true, {cur_div});
                    return;
                }
            }
        } else {
            alt_below_min_s_ = 0.0;
        }
    }

    if ((!force_ils_approach_) && has_been_airborne_ && (!est.weight_on_wheels) &&
        (!active_emergency_node_) && (!approach_procedure.has_value()) &&
        (!bb_.weather_diversion_active) && est.valid_position &&
        sensors.fisb_metar.has_value() && is_metar_imc(sensors.fisb_metar) &&
        upper_copy(sensors.fisb_metar->station_icao) == upper_copy(destination_airport.icao)) {
        imc_detect_s_ += dt;
        if (imc_detect_s_ >= 0.8) {
            imc_detect_s_ = 0.0;
            const auto dst_ref = destination_airport.get_runway_by_end(bb_.destination_runway_id);
            if (!dst_ref.thr.ils.has_value()) {
                trigger_weather_diversion(est, chart::DiversionReason::VFR_INTO_IMC, true);
            } else if (est.wheel_agl_ft >= 600.0) {
                trigger_weather_diversion(est, chart::DiversionReason::IMC_DESTINATION_ILS, false);
            }
        }
    } else {
        imc_detect_s_ = 0.0;
    }
}

BTNodePtr GateToGatePilot::build_airborne_mission_tree() {
    auto mark_airborne_complete = std::make_shared<Action>(
        "MarkAirborneComplete",
        [](PilotBlackboard& bb) {
            if (bb.abort_reason == chart::AbortReason::NONE) {
                (void)chart::transition_outcome(bb.outcome, chart::MissionOutcome::FLIGHT_COMPLETE);
                bb.log_event("AIRBORNE_FLIGHT_COMPLETE");
            }
            return Status::SUCCESS;
        });

    std::vector<BTNodePtr> steps;
    const chart::AirspaceCatalog* airspace_ptr = airspace.has_value() ? &(*airspace) : nullptr;
    if (flight_plan_.is_cross_country && !approach_procedure.has_value()) {
        steps.push_back(std::make_shared<CrossCountryEnrouteNode>(
            "CrossCountryEnroute",
            flight_plan_,
            estimator_,
            tecs_,
            lateral_,
            &radio_,
            use_atc,
            terrain,
            airspace_ptr,
            &airports_catalog,
            avoid_class_b));
    }

    if (approach_procedure.has_value()) {
        steps.push_back(std::make_shared<InstrumentApproachAndHoldNode>(
            "InstrumentApproachAndHold",
            destination_airport,
            *approach_procedure,
            estimator_,
            tecs_,
            lateral_,
            &radio_,
            use_atc,
            hold_at_iaf_circuits));
        steps.push_back(std::make_shared<Selector>(
            "AirborneIfrLandingOrMissedHold",
            std::vector<BTNodePtr>{
                std::make_shared<Condition>(
                    "AirborneMissedHoldEstablished",
                    [](const PilotBlackboard& bb) {
                        return bb.outcome == chart::MissionOutcome::MISSED_APPROACH_HOLD_ESTABLISHED;
                    }),
                std::make_shared<Sequence>(
                    "AirborneIfrExitAndComplete",
                    std::vector<BTNodePtr>{
                        std::make_shared<RunwayExitAndTaxiToParkingNode>(
                            "ExitRunwayAndTaxiToParking",
                            destination_airport,
                            estimator_,
                            dst_rwy_id_,
                            destination_parking_id_,
                            &radio_,
                            use_atc),
                        build_shutdown_tree("PostFlightShutdownAndSecure"),
                        mark_airborne_complete,
                    },
                    BtMemoryPolicy::WITH_MEMORY),
            },
            BtMemoryPolicy::WITH_MEMORY));
    } else {
        steps.push_back(std::make_shared<Selector>(
            "AirborneVectoredIlsOrPattern",
            std::vector<BTNodePtr>{
                std::make_shared<Sequence>(
                    "AirborneVectoredIlsSeq",
                    std::vector<BTNodePtr>{
                        std::make_shared<Condition>(
                            "IsAirborneVectoredIls",
                            [](const PilotBlackboard& bb) { return bb.ils_approach_active; }),
                        std::make_shared<VectoredIlsApproachNode>(
                            "VectoredIlsApproach",
                            destination_airport,
                            dst_rwy_id_,
                            estimator_,
                            tecs_,
                            lateral_,
                            &radio_,
                            use_atc),
                    },
                    BtMemoryPolicy::WITH_MEMORY),
                std::make_shared<PatternAndLandingNode>(
                    "TrafficPatternAndLanding",
                    destination_airport,
                    estimator_,
                    tecs_,
                    lateral_,
                    dst_rwy_id_,
                    true,
                    &radio_,
                    use_atc),
            },
            BtMemoryPolicy::WITH_MEMORY));
        steps.push_back(std::make_shared<RunwayExitAndTaxiToParkingNode>(
            "ExitRunwayAndTaxiToParking",
            destination_airport,
            estimator_,
            dst_rwy_id_,
            destination_parking_id_,
            &radio_,
            use_atc));
        steps.push_back(build_shutdown_tree("PostFlightShutdownAndSecure"));
        steps.push_back(mark_airborne_complete);
    }

    return std::make_shared<Timeout>(
        "AirborneMissionTimeout",
        std::make_shared<Sequence>("AirborneFlightSeq", std::move(steps), BtMemoryPolicy::WITH_MEMORY),
        effective_timeout_s_);
}

std::vector<std::string> GateToGatePilot::active_bt_path() const {
    if (ua_recovery_active_) {
        return {"UnusualAttitudeRecovery", "StabilizeAttitudeAndAirspeed"};
    }
    if (active_emergency_node_) {
        return active_emergency_node_->active_path();
    }
    return tree_->active_path();
}

EstimatedState GateToGatePilot::step_manual_shadow(
    const AvionicsSensorInput& sensors,
    const CockpitActuatorBus_t& manual_actuators,
    double dt,
    const FccFaultInjectionBus_t* fcc_faults,
    chart::EspPolicy esp_policy) {
    AvionicsSensorInput eff_sensors = sensors;
    if (!eff_sensors.has_adahrs) {
        const auto wb = weight_balance.evaluate(eff_sensors.fuel_left_gal, eff_sensors.fuel_right_gal);
        eff_sensors.sync_adahrs_from_scalars(estimator_.airport().mag_variation_deg, wb.speed_scale_factor);
    }

    FccFaultInjectionBus_t zero_faults{};
    const FccFaultInjectionBus_t* faults_ptr = fcc_faults;
    if (faults_ptr == nullptr) {
        fcc_fault_injection_bus_init(&zero_faults);
        faults_ptr = &zero_faults;
    }

    AdahrsVoterOutput_t shadow_voter_out{};
    adahrs_voter_step(&shadow_voter_, &eff_sensors.adahrs, faults_ptr, &shadow_voter_out);

    const auto& est = estimator_.update(eff_sensors, dt, &shadow_voter_out);
    radio_.update(eff_sensors);
    bb_.sensors = eff_sensors;
    bb_.dt = dt;
    bb_.actuators.bus = manual_actuators;
    bb_.actuators.dg_sync_heading_deg =
        manual_actuators.dg_sync_requested
            ? std::optional<double>(manual_actuators.dg_sync_heading_deg)
            : std::nullopt;
    bb_.actuators.radio_tx.reset();
    bb_.actuators.guidance.ap_engaged = 0u;
    bb_.actuators.guidance.esp_enabled = (esp_policy == chart::EspPolicy::ENABLED) ? 1u : 0u;
    bb_.actuators.guidance.control_mode_manual = 1u;
    bb_.actuators.guidance.direct_surface_override = 1u;
    bb_.actuators.guidance.icing_suspected = est.airframe_icing_suspected ? 1u : 0u;
    bb_.actuators.guidance.turbulence_mode =
        (bb_.turbulence_va_mode_active || est.severe_turbulence_detected) ? 1u : 0u;
    bb_.actuators.sync_switches_to_guidance();

    CockpitActuatorBus_t interlocked_bus{};
    fcc_step(
        &fcc_,
        &eff_sensors.adahrs,
        &bb_.actuators.guidance,
        faults_ptr,
        static_cast<float>(dt),
        &interlocked_bus);
    bb_.actuators.bus = interlocked_bus;

    if ((!est.weight_on_wheels) && est.wheel_agl_ft >= 25.0) {
        has_been_airborne_ = true;
    }

    bb_.pitot_fault_detected = bb_.pitot_fault_detected || est.pitot_blocked;
    bb_.static_port_fault_detected = bb_.static_port_fault_detected || est.static_port_blocked;
    bb_.vacuum_fault_detected = bb_.vacuum_fault_detected || est.vacuum_gyro_failed;
    bb_.partial_panel_active = est.partial_panel_active;
    if (has_been_airborne_ && (!est.weight_on_wheels) && est.valid_position) {
        chart::GlideQuery q;
        q.airports = &airports_catalog;
        q.terrain = terrain;
        q.obstacles = obstacles;
        q.sim_time_s = est.sim_time_s;
        q.pos = {est.lat_deg, est.lon_deg, est.alt_msl_ft};
        q.heading_true_deg = est.heading_true_deg;
        q.wind = {est.wind_east_mps, est.wind_north_mps};
        q.oat_c = est.oat_c;
        q.flaps_deg = est.flaps_deg;
        q.prop_state =
            est.prop_windmilling ? chart::PropState::WINDMILLING : chart::PropState::SEIZED;
        q.weight_scale_factor = est.weight_scale_factor;
        q.icing_state =
            est.airframe_icing_suspected ? chart::IcingState::AIRFRAME_ICING_SUSPECTED
                                         : chart::IcingState::CLEAN;
        const auto& sol = glide_solver_.maybe_update(q, chart::SolvePolicy::CACHED);
        bb_.glide_footprint_ring.assign(
            sol.footprint_ring_latlon.begin(), sol.footprint_ring_latlon.end());
    }
    return est;
}

EngageOutcome GateToGatePilot::engage_from_manual(
    const AvionicsSensorInput& sensors, const CockpitActuatorBus_t& current_actuators) {
    if (bb_.flight_completed) {
        bb_.actuators.guidance.ap_engaged = 0u;
        bb_.log_event("ENGAGE_LEFTSEAT_NOT_ENGAGED");
        return EngageOutcome::NOT_ENGAGED;
    }
    const auto& est = estimator_.state();
    bb_.sensors = sensors;
    bb_.actuators.bus = current_actuators;
    bb_.actuators.guidance.control_mode_manual = 0u;
    bb_.actuators.guidance.ap_engaged = 1u;

    lateral_.reset();
    tecs_.reset(
        std::max(0.20, std::min(1.0, static_cast<double>(current_actuators.throttle))),
        std::max(-10.0, std::min(12.0, est.pitch_deg)),
        std::max(-0.55, std::min(0.55, static_cast<double>(current_actuators.elevator_trim))));

    const bool airborne = (!est.weight_on_wheels) && (est.wheel_agl_ft >= 25.0);
    if (airborne) {
        has_been_airborne_ = true;
        if (last_status_ != Status::RUNNING && !bb_.flight_completed) {
            last_status_ = Status::RUNNING;
        }

        static const std::unordered_set<std::string> ground_nodes{
            "ColdAndDarkStartup", "PostStartColdOilWarmup", "TaxiRunupOrSkip", "TaxiAndRunup",
            "TaxiToRunupPad", "RunupColdOilWarmup", "ColdOilWarmup", "RunupDiagnostics",
            "TaxiToHoldShort", "TaxiLineupRunway", "TakeoffRoll",
            "ExitRunwayAndTaxiToParking", "PostFlightShutdownAndSecure",
        };
        bool in_ground = chart::is_ground_phase(bb_.phase);
        if (!in_ground && tree_) {
            for (const auto& node_name : tree_->active_path()) {
                if (ground_nodes.count(node_name) > 0) {
                    in_ground = true;
                    break;
                }
            }
        }
        if (in_ground) {
            tree_ = build_airborne_mission_tree();
            (void)chart::transition_phase(bb_.phase, chart::FlightPhase::ManualTakeover);
            (void)chart::transition_phase(bb_.phase, chart::FlightPhase::CruiseNavigation);
            bb_.active_checklist = {chart::ChecklistId::AIRBORNE_MISSION, {}};
            bb_.actuators.bus.parking_brake = 0;
            bb_.actuators.bus.left_brake = 0.0f;
            bb_.actuators.bus.right_brake = 0.0f;
            bb_.log_event("FAST_FORWARD_AIRBORNE_MISSION");
        }

        const bool upset =
            std::abs(est.roll_deg) > 20.0 || std::abs(est.pitch_deg) > 12.0 ||
            est.ias_kt < 60.0 || est.ias_kt > 120.0 || sensors.stall_warning_horn ||
            std::abs(est.vsi_fpm) > 1200.0;
        if (upset) {
            ua_recovery_active_ = true;
            ua_stable_s_ = 0.0;
            ua_elapsed_s_ = 0.0;
            ua_pre_phase_ = bb_.phase;
            (void)chart::transition_phase(bb_.phase, chart::FlightPhase::UnusualAttitudeRecovery);
            bb_.active_checklist = {chart::ChecklistId::UNUSUAL_ATTITUDE_RECOVERY, {}};
            bb_.log_event("ENGAGE_LEFTSEAT_UA_RECOVERY");
            return EngageOutcome::UPSET_RECOVERY_ARMED;
        }
    }

    ua_recovery_active_ = false;
    bb_.log_event("ENGAGE_LEFTSEAT_NOMINAL");
    return EngageOutcome::NOMINAL;
}

bool GateToGatePilot::step_unusual_attitude_recovery(
    const EstimatedState& est, PilotControlState& act, double dt) {
    ua_elapsed_s_ += dt;
    if (est.weight_on_wheels) {
        ua_recovery_active_ = false;
        return false;
    }

    (void)chart::transition_phase(bb_.phase, chart::FlightPhase::UnusualAttitudeRecovery);
    bb_.active_checklist = {chart::ChecklistId::UNUSUAL_ATTITUDE_RECOVERY, {}};

    if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
        if (act.bus.flaps_detent_deg > 10 && est.ias_kt > 82.0) {
            act.bus.flaps_detent_deg = 10;
        } else if (act.bus.flaps_detent_deg > 0 && est.ias_kt > 104.0) {
            act.bus.flaps_detent_deg = 0;
        }
    }

    if (act.bus.mixture < 0.80f) {
        act.bus.mixture = 1.0f;
    }
    act.bus.parking_brake = 0;
    act.bus.left_brake = 0.0f;
    act.bus.right_brake = 0.0f;

    const bool flaps_extended = est.flaps_deg > 12.0;
    const double fast_limit_kt = flaps_extended ? 79.0 : 108.0;
    const bool nose_low_or_fast =
        est.pitch_deg < -8.0 || est.ias_kt > fast_limit_kt ||
        (est.vsi_fpm < -1500.0 && !(est.pitch_deg > 0.0 && est.ias_kt < 60.0));
    const bool nose_high_or_slow =
        (!nose_low_or_fast) && (est.pitch_deg > 10.0 || est.ias_kt < 64.0 || est.stall_warning);

    (void)lateral_.apply_bank_and_yaw(est, act, dt, 0.0, 35.0);
    if (est.partial_panel_active && (std::abs(est.roll_deg) > 8.0 || std::abs(est.yaw_rate_dps) > 2.0)) {
        act.bus.aileron = static_cast<float>(std::max(
            -0.42,
            std::min(0.42, static_cast<double>(act.bus.aileron) - 0.016 * est.roll_deg - 0.022 * est.yaw_rate_dps)));
    }

    if (std::abs(est.roll_deg) > 60.0) {
        if (est.ias_kt > (flaps_extended ? 76.0 : 95.0) || est.pitch_deg < -10.0) {
            act.bus.throttle = 0.05f;
        } else if (est.ias_kt < 65.0) {
            act.bus.carb_heat = 0;
            act.bus.throttle = 0.65f;
        } else {
            act.bus.throttle = 0.25f;
        }
        act.bus.elevator =
            static_cast<float>(std::max(-0.08, std::min(0.08, -0.015 * est.pitch_rate_dps)));
        act.guidance.direct_surface_override = 1u;
    } else if (nose_high_or_slow) {
        act.bus.carb_heat = 0;
        act.bus.throttle = 1.0f;
        if (est.stall_warning || est.ias_kt < 62.0) {
            const double target_pitch = -5.0;
            const double max_up = est.stall_warning ? -0.02 : 0.08;
            act.bus.elevator = static_cast<float>(std::max(
                -0.60,
                std::min(max_up, 0.055 * (target_pitch - est.pitch_deg) - 0.022 * est.pitch_rate_dps)));
        } else {
            const double target_pitch = (est.vsi_fpm < -300.0) ? 1.5 : 0.5;
            act.bus.elevator = static_cast<float>(std::max(
                -0.45,
                std::min(0.32, 0.048 * (target_pitch - est.pitch_deg) - 0.020 * est.pitch_rate_dps)));
        }
        act.guidance.direct_surface_override = 1u;
    } else if (nose_low_or_fast) {
        const double sigma_ua = std::max(
            0.45,
            std::min(
                1.15,
                std::pow(std::max(0.1, 1.0 - 6.8756e-6 * std::max(0.0, est.alt_msl_ft)), 5.2559) *
                    (288.15 / std::max(220.0, est.oat_c + 273.15))));
        const double v_3d_ias_kt =
            std::hypot(est.ias_kt, est.vs_mps * std::sqrt(sigma_ua) * chart::MPS_TO_KT);
        const double v_kt = std::max({85.0, est.ias_kt, v_3d_ias_kt});
        act.bus.throttle = (v_kt > (flaps_extended ? 76.0 : 102.0)) ? 0.05f : 0.30f;
        const double q_scale = std::pow(85.0 / v_kt, 2.3);
        const double v_tas_mps = std::max(25.0, (v_kt / chart::MPS_TO_KT) / std::sqrt(sigma_ua));
        const double est_nz =
            std::cos(est.pitch_deg * chart::DEG_TO_RAD) *
                std::cos(std::max(-80.0, std::min(80.0, est.roll_deg)) * chart::DEG_TO_RAD) +
            (v_tas_mps * (est.pitch_rate_dps * chart::DEG_TO_RAD)) / chart::G_MPS2;
        const bool pp_rolling_or_turning =
            est.partial_panel_active &&
            (std::abs(est.roll_deg) > 10.0 || std::abs(est.roll_rate_dps) > 10.0 ||
             std::abs(est.yaw_rate_dps) > 2.0);
        double target_pitch = 0.0;
        double max_pull = 0.0;
        if (std::abs(est.roll_deg) > 35.0 || pp_rolling_or_turning) {
            target_pitch = std::min(0.0, est.pitch_deg + 1.0);
            max_pull = std::min(0.05, 0.06 * q_scale);
        } else {
            target_pitch = (est.vsi_fpm < -400.0) ? 2.0 : 1.0;
            const double base_pull = est.partial_panel_active ? 0.16 : 0.22;
            max_pull = std::min(base_pull, base_pull * q_scale);
        }
        if (est_nz > 2.75) {
            max_pull = std::min(max_pull, std::max(-0.04, 0.08 * (3.05 - est_nz)));
        }
        const double pitch_err = target_pitch - est.pitch_deg;
        const double q_damp = 0.038 * est.pitch_rate_dps;
        act.bus.elevator = static_cast<float>(
            std::max(-0.35, std::min(max_pull, 0.032 * q_scale * pitch_err - q_damp)));
        act.guidance.direct_surface_override = 1u;
    } else {
        const double target_alt = std::max(est.alt_msl_ft, bb_.pattern_alt_msl_ft);
        const double ua_ias = flaps_extended ? 75.0 : 85.0;
        (void)tecs_.step(
            est,
            act,
            dt,
            control::TecsTargets{
                ua_ias,
                target_alt,
                std::nullopt,
                control::TecsLimits{-500.0, 650.0, -5.0, 9.0, 0.0, 1.0},
            });
    }

    act.bus.elevator_trim = static_cast<float>(
        std::max(-0.35, std::min(0.35, static_cast<double>(act.bus.elevator_trim) * (1.0 - 0.6 * dt))));

    const double max_stab_ias = flaps_extended ? 79.0 : 114.0;
    const bool stabilized = std::abs(est.roll_deg) < 7.0 && est.pitch_deg >= -5.5 &&
                            est.pitch_deg <= 10.5 && est.ias_kt >= 64.0 &&
                            est.ias_kt <= max_stab_ias && (!est.stall_warning) &&
                            std::abs(est.vsi_fpm) < 950.0;
    if (stabilized) {
        ua_stable_s_ += dt;
    } else {
        ua_stable_s_ = std::max(0.0, ua_stable_s_ - 2.0 * dt);
    }

    if (ua_stable_s_ >= 1.2 || (ua_elapsed_s_ >= 20.0 && std::abs(est.roll_deg) < 12.0)) {
        ua_recovery_active_ = false;
        lateral_.reset();
        tecs_.reset(
            std::max(0.35, std::min(0.90, static_cast<double>(act.bus.throttle))),
            std::max(-4.0, std::min(8.0, est.pitch_deg)),
            static_cast<double>(act.bus.elevator_trim));
        if (ua_pre_phase_.has_value() && !chart::is_ground_phase(*ua_pre_phase_) &&
            *ua_pre_phase_ != chart::FlightPhase::UnusualAttitudeRecovery) {
            (void)chart::transition_phase(bb_.phase, *ua_pre_phase_);
        } else {
            (void)chart::transition_phase(bb_.phase, chart::FlightPhase::CruiseNavigation);
        }
        ua_pre_phase_.reset();
        bb_.log_event("UNUSUAL_ATTITUDE_RECOVERED");
        return false;
    }

    return true;
}

void GateToGatePilot::step_tracon_comms(
    const EstimatedState& est, const AvionicsSensorInput& sensors) {
    if ((!use_atc) || (!sensors.avionics_powered) || bb_.electrical_blackout_detected) {
        return;
    }
    auto& st = radio_.mutable_state();
    auto& act = bb_.actuators;
    const double now = sensors.sim_time_s;

    act.bus.squawk_code = st.assigned_squawk;
    bb_.active_tracon_sector = st.active_sector_id;
    bb_.radar_vectors_active = st.radar_vector_active;
    bb_.vector_heading_mag_deg = st.vector_heading_mag_deg;
    bb_.vector_alt_msl_ft = st.vector_alt_msl_ft;

    if (flight_plan_.is_cross_country && (!est.weight_on_wheels) && est.wheel_agl_ft >= 700.0 &&
        (!ff_requested_) && (!active_emergency_node_) && (!bb_.flight_completed) &&
        est.valid_position) {
        ff_requested_ = true;
        const auto& sec = tracon.sector_at(chart::LatLon{est.lat_deg, est.lon_deg});
        RadioFreqTransmitRequest ff_req;
        ff_req.sim_time_s = now;
        ff_req.freq_mhz = sec.freq_mhz;
        ff_req.recipient = sec.facility_callsign;
        ff_req.intent = chart::RadioIntent::REQ_FLIGHT_FOLLOWING;
        ff_req.airport_icao = destination_airport.icao;
        ff_req.runway_id = dst_rwy_id_;
        ff_req.altitude_ft = flight_plan_.cruise_alt_msl_ft;
        ff_req.sector_id = sec.id;
        ff_req.min_repeat_s = 0.0;
        ff_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
        radio_.transmit_on_freq(act, ff_req);
        bb_.log_event("ATC_REQ_FLIGHT_FOLLOWING_" + sec.id);
    }

    if (st.assigned_squawk != 1200 && st.assigned_squawk != squawk_readback_code_) {
        squawk_readback_code_ = st.assigned_squawk;
        const double rb_freq =
            (st.active_sector_freq_mhz > 0.0) ? st.active_sector_freq_mhz : act.bus.com_freq_mhz;
        const std::string sq_str = fmt_int("%04d", static_cast<int>(st.assigned_squawk));
        RadioFreqTransmitRequest sq_req;
        sq_req.sim_time_s = now;
        sq_req.freq_mhz = rb_freq;
        sq_req.recipient = "APPROACH";
        sq_req.intent = chart::RadioIntent::READBACK;
        sq_req.phraseology = "Squawk " + sq_str + ", " + radio_.callsign() + ".";
        sq_req.squawk_code = st.assigned_squawk;
        sq_req.min_repeat_s = 0.0;
        sq_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
        radio_.transmit_on_freq(act, sq_req);
        bb_.log_event("ATC_SQUAWK_" + sq_str);
    }

    if (st.radar_vector_active) {
        const std::pair<std::optional<double>, std::optional<double>> vkey{
            st.vector_heading_mag_deg, st.vector_alt_msl_ft};
        if (vkey != last_vector_readback_key_ && st.vector_heading_mag_deg.has_value()) {
            last_vector_readback_key_ = vkey;
            const double rb_freq =
                (st.active_sector_freq_mhz > 0.0) ? st.active_sector_freq_mhz : act.bus.com_freq_mhz;
            bool unsafe_alt = false;
            if (terrain != nullptr && est.valid_position && st.vector_alt_msl_ft.has_value()) {
                const double d_dest = chart::distance_m(
                    chart::LatLon{est.lat_deg, est.lon_deg},
                    chart::LatLon{destination_airport.ref_lat_deg, destination_airport.ref_lon_deg});
                const double vec_hdg_t =
                    chart::wrap_360(*st.vector_heading_mag_deg + estimator_.airport().mag_variation_deg);
                auto [ue_t, un_t] = chart::heading_to_unit_en(vec_hdg_t);
                const double look_nm = (d_dest > 4.0 * chart::M_PER_NM) ? 3.0 : 0.5;
                const auto look_pt = chart::enu_to_latlon(
                    chart::EnuCoord{look_nm * chart::M_PER_NM * ue_t, look_nm * chart::M_PER_NM * un_t},
                    chart::LatLonRef{chart::LatLon{est.lat_deg, est.lon_deg}});
                const double max_terr = terrain->max_elevation_along_segment_ft(
                    chart::GeoSegment2D{{est.lat_deg, est.lon_deg}, look_pt}, 10, 0.012);
                const double taws_floor = max_terr + 600.0;
                if (*st.vector_alt_msl_ft < taws_floor) {
                    unsafe_alt = true;
                }
            }
            if (unsafe_alt) {
                RadioFreqTransmitRequest un_req;
                un_req.sim_time_s = now;
                un_req.freq_mhz = rb_freq;
                un_req.recipient = "APPROACH";
                un_req.intent = chart::RadioIntent::UNABLE_VECTOR;
                un_req.phraseology =
                    "Unable " + fmt_double("%.0f", *st.vector_alt_msl_ft) + " due to terrain, " +
                    radio_.callsign() + ".";
                un_req.altitude_ft = st.vector_alt_msl_ft;
                un_req.sector_id = st.active_sector_id;
                un_req.min_repeat_s = 0.0;
                un_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
                radio_.transmit_on_freq(act, un_req);
                bb_.log_event("ATC_VECTOR_UNABLE_TERRAIN_FLOOR");
            } else {
                int hdg_i = static_cast<int>(std::lround(*st.vector_heading_mag_deg));
                if (hdg_i == 0) hdg_i = 360;
                const std::string alt_txt =
                    st.vector_alt_msl_ft.has_value()
                        ? (", maintain " + fmt_double("%.0f", *st.vector_alt_msl_ft))
                        : "";
                RadioFreqTransmitRequest rb_req;
                rb_req.sim_time_s = now;
                rb_req.freq_mhz = rb_freq;
                rb_req.recipient = "APPROACH";
                rb_req.intent = chart::RadioIntent::READBACK;
                rb_req.phraseology =
                    "Fly heading " + fmt_int("%03d", hdg_i) + alt_txt + ", " + radio_.callsign() + ".";
                rb_req.sector_id = st.active_sector_id;
                rb_req.min_repeat_s = 0.0;
                rb_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
                radio_.transmit_on_freq(act, rb_req);
            }
        }
    } else {
        last_vector_readback_key_ = {std::nullopt, std::nullopt};
    }

    if (st.pending_handoff_freq_mhz.has_value()) {
        const double target_freq = *st.pending_handoff_freq_mhz;
        const std::string target_fac =
            st.pending_handoff_facility.empty() ? "APPROACH" : st.pending_handoff_facility;
        const std::string target_sec = st.pending_handoff_sector_id;
        const std::string target_icao =
            st.pending_handoff_airport_icao.empty() ? destination_airport.icao : st.pending_handoff_airport_icao;
        const bool is_ctaf_release = st.freq_change_approved;
        st.pending_handoff_freq_mhz.reset();

        const double out_freq =
            (st.active_sector_freq_mhz > 0.0) ? st.active_sector_freq_mhz : act.bus.com_freq_mhz;
        RadioFreqTransmitRequest ho_rb;
        ho_rb.sim_time_s = now;
        ho_rb.freq_mhz = out_freq;
        ho_rb.recipient = "APPROACH";
        ho_rb.intent = chart::RadioIntent::READBACK;
        ho_rb.phraseology =
            is_ctaf_release
                ? ("Squawk VFR, frequency change to " + fmt_double("%.2f", target_freq) +
                   " approved, " + radio_.callsign() + ".")
                : (title_copy(target_fac) + " on " + fmt_double("%.2f", target_freq) + ", " +
                   radio_.callsign() + ".");
        ho_rb.min_repeat_s = 0.0;
        ho_rb.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
        radio_.transmit_on_freq(act, ho_rb);
        if (is_ctaf_release) {
            RadioFreqTransmitRequest ctaf_req;
            ctaf_req.sim_time_s = now;
            ctaf_req.freq_mhz = target_freq;
            ctaf_req.recipient = target_icao + " TRAFFIC";
            ctaf_req.intent = chart::RadioIntent::CTAF_ADVISORY;
            ctaf_req.airport_icao = target_icao;
            ctaf_req.runway_id = dst_rwy_id_;
            ctaf_req.phraseology =
                target_icao + " traffic, " + radio_.callsign() + " 10 miles inbound for Runway " +
                dst_rwy_id_ + ".";
            ctaf_req.min_repeat_s = 0.0;
            ctaf_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
            radio_.transmit_on_freq(act, ctaf_req);
        } else if (upper_copy(target_fac).find("TOWER") != std::string::npos) {
            RadioFreqTransmitRequest twr_req;
            twr_req.sim_time_s = now;
            twr_req.freq_mhz = target_freq;
            twr_req.recipient = target_fac;
            twr_req.intent = chart::RadioIntent::REPORT_INBOUND;
            twr_req.airport_icao = target_icao;
            twr_req.runway_id = dst_rwy_id_;
            twr_req.min_repeat_s = 0.0;
            twr_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
            radio_.transmit_on_freq(act, twr_req);
        } else {
            const double rounded_alt = std::round(est.alt_msl_ft / 100.0) * 100.0;
            RadioFreqTransmitRequest sec_req;
            sec_req.sim_time_s = now;
            sec_req.freq_mhz = target_freq;
            sec_req.recipient = target_fac;
            sec_req.intent = chart::RadioIntent::SECTOR_CHECK_IN;
            sec_req.airport_icao = destination_airport.icao;
            sec_req.runway_id = dst_rwy_id_;
            sec_req.altitude_ft = rounded_alt;
            sec_req.sector_id = target_sec;
            sec_req.min_repeat_s = 0.0;
            sec_req.queue_policy = TxQueuePolicy::ENQUEUE_IF_BUSY;
            radio_.transmit_on_freq(act, sec_req);
        }
        bb_.log_event("ATC_HANDOFF_" + replace_spaces(target_fac, '_') + "_" + fmt_double("%.2f", target_freq));
    }

    if (!act.radio_tx.has_value()) {
        (void)radio_.flush_pending_tx(act, now, 0.25);
    }
}

void GateToGatePilot::update_sequence_counters(const std::vector<std::string>& path) {
    std::string sig = build_bt_signature(bb_, path);
    if (sig != prev_bt_signature_) {
        prev_bt_signature_ = std::move(sig);
        ++bt_seq_;
    }
    if (bb_.active_taxi_route != prev_active_taxi_ || bb_.assigned_taxi_route != prev_assigned_taxi_) {
        prev_active_taxi_ = bb_.active_taxi_route;
        prev_assigned_taxi_ = bb_.assigned_taxi_route;
        ++taxi_seq_;
    }
}

FccTelemetryState_t GateToGatePilot::fcc_telemetry(chart::ControlMode control_mode) const noexcept {
    const bool control_mode_manual = (control_mode == chart::ControlMode::MANUAL);
    FccTelemetryState_t out{};
    out.fcc_redundancy_mode = fcc_.mvs.redundancy_mode;
    out.active_lane = fcc_.mvs.active_lane;
    std::uint8_t lane_mask = 0u;
    for (int i = 0; i < MAX_FCC_LANES; ++i) {
        if (fcc_.mvs.lane_healthy[i]) {
            lane_mask = static_cast<std::uint8_t>(lane_mask | (1u << i));
        }
    }
    lane_mask |= (1u << 3);  // MON simplex always alive
    out.lane_health_mask = lane_mask;
    out.adahrs_health_mask = fcc_.last_sensors.channel_healthy_mask;
    out.adahrs_ssm_packed = static_cast<std::uint8_t>(
        ((fcc_.last_sensors.channel_ssm[0] & 0x3u) << 0u) |
        ((fcc_.last_sensors.channel_ssm[1] & 0x3u) << 2u) |
        ((fcc_.last_sensors.channel_ssm[2] & 0x3u) << 4u));
    out.gfc_lat_mode = bb_.actuators.guidance.lat_mode;
    out.gfc_vert_mode = bb_.actuators.guidance.vert_mode;
    out.gfc_lat_armed = bb_.actuators.guidance.lat_armed;
    out.gfc_vert_armed = bb_.actuators.guidance.vert_armed;
    out.fd_pitch_deg = fcc_.fd_pitch_deg;
    out.fd_roll_deg = fcc_.fd_roll_deg;
    out.fd_active = control_mode_manual ? 0u : fcc_.fd_active;
    out.esp_currently_intervening = bb_.actuators.bus.esp_currently_intervening != 0;
    return out;
}

PilotMindTelemetry GateToGatePilot::mind_telemetry(chart::ControlMode control_mode) const {
    const bool control_mode_manual = (control_mode == chart::ControlMode::MANUAL);
    PilotMindTelemetry t{};
    const auto path = active_bt_path();
    const auto& est = estimator_.state();

    t.phase = bb_.phase;
    t.active_checklist = bb_.active_checklist;
    t.active_node = path.empty() ? std::string(chart::to_string(bb_.phase)) : path.back();
    t.outcome = bb_.outcome;
    t.abort_reason = bb_.abort_reason;
    t.bt_active_path = path;
    t.bt_seq = bt_seq_;
    t.taxi_seq = taxi_seq_;
    t.departure_icao = bb_.departure_icao;
    t.destination_icao = bb_.destination_icao;
    t.diversion_icao = bb_.diversion_airport_icao.value_or("");
    t.destination_runway_id = bb_.destination_runway_id;
    t.diversion_runway_id = bb_.diversion_runway_id.value_or("");
    t.tracon_sector_enum = tracon.sector_enum(bb_.active_tracon_sector);
    t.estimated_state = est;
    t.fcc_telemetry = fcc_telemetry(control_mode);

    std::uint32_t lo = 0u;
    if (control_mode_manual) lo |= LSFB_PILOT_LO_CONTROL_MANUAL;
    if (ua_recovery_active_) lo |= LSFB_PILOT_LO_UA_RECOVERY;
    if (bb_.pitot_fault_detected) lo |= LSFB_PILOT_LO_PITOT_DET;
    if (bb_.vacuum_fault_detected) lo |= LSFB_PILOT_LO_VAC_DET;
    if (bb_.partial_panel_active) lo |= LSFB_PILOT_LO_PARTIAL_PANEL;
    if (bb_.alternator_failed_detected) lo |= LSFB_PILOT_LO_ALT_FAIL_DET;
    if (bb_.electrical_load_shed_active) lo |= LSFB_PILOT_LO_ELEC_LOAD_SHED;
    if (bb_.inflight_carb_ice_detected) lo |= LSFB_PILOT_LO_CARB_ICE_DET;
    if (bb_.engine_failure_detected) lo |= LSFB_PILOT_LO_ENG_FAIL_DET;
    if (bb_.engine_restart_attempted) lo |= LSFB_PILOT_LO_ENG_RESTART_ATT;
    if (bb_.engine_restarted) lo |= LSFB_PILOT_LO_ENG_RESTARTED;
    if (bb_.efato_triggered) lo |= LSFB_PILOT_LO_EFATO_TRIG;
    if (bb_.efato_turnback_rejected) lo |= LSFB_PILOT_LO_EFATO_TURN_REJ;
    if (bb_.weather_diversion_active) lo |= LSFB_PILOT_LO_WX_DIV_ACTIVE;
    if (bb_.ils_approach_active) lo |= LSFB_PILOT_LO_ILS_APP_ACTIVE;
    if (bb_.ils_loc_captured) lo |= LSFB_PILOT_LO_ILS_LOC_CAP;
    if (bb_.ils_gs_captured) lo |= LSFB_PILOT_LO_ILS_GS_CAP;
    if (bb_.cruise_mixture_leaned) lo |= LSFB_PILOT_LO_CRUISE_MIX_LEANED;
    if (bb_.static_port_fault_detected) lo |= LSFB_PILOT_LO_STATIC_DET;
    if (bb_.low_oil_pressure_inflight_detected) lo |= LSFB_PILOT_LO_LOW_OIL_DET;
    if (bb_.flaps_inoperable_detected) lo |= LSFB_PILOT_LO_FLAPS_INOP_DET;
    if (bb_.water_ditching_active) lo |= LSFB_PILOT_LO_WATER_DITCH;
    if (bb_.electrical_blackout_detected) lo |= LSFB_PILOT_LO_ELEC_BLACKOUT;
    if (bb_.holding_active) lo |= LSFB_PILOT_LO_HOLDING_ACTIVE;
    if (bb_.bravo_cleared) lo |= LSFB_PILOT_LO_BRAVO_CLEARED;
    if (bb_.airspace_reroute_active) lo |= LSFB_PILOT_LO_AIRSPACE_REROUTE;
    if (bb_.lpv_downgraded_to_lnav) lo |= LSFB_PILOT_LO_LPV_DOWNGRADED;
    if (bb_.missed_approach_hold_active) lo |= LSFB_PILOT_LO_MISSED_HOLD;
    if (bb_.airframe_icing_detected) lo |= LSFB_PILOT_LO_AIRFRAME_ICE_DET;
    if (bb_.icing_escape_active) lo |= LSFB_PILOT_LO_ICING_ESCAPE;
    if (bb_.mountain_wave_escape_active) lo |= LSFB_PILOT_LO_MTN_WAVE_ESCAPE;
    if (bb_.fuel_balance_active) lo |= LSFB_PILOT_LO_FUEL_BALANCE;
    t.pilot_flags_lo = lo;

    std::uint32_t hi = 0u;
    if (bb_.wb_within_envelope) hi |= LSFB_PILOT_HI_WB_ENVELOPE;
    if (bb_.radar_vectors_active) hi |= LSFB_PILOT_HI_RADAR_VECTORS;
    if (bb_.traffic_avoidance_active) hi |= LSFB_PILOT_HI_TRAFFIC_AVOID;
    if (bb_.ground_traffic_yield_active) hi |= LSFB_PILOT_HI_GROUND_YIELD;
    if (est.pitot_blocked) hi |= LSFB_PILOT_HI_VOTER_PITOT_BLK;
    if (est.pitot_heat_recommended) hi |= LSFB_PILOT_HI_VOTER_PITOT_REC;
    if (est.vacuum_gyro_failed) hi |= LSFB_PILOT_HI_VOTER_VAC_FAIL;
    if (est.static_port_blocked) hi |= LSFB_PILOT_HI_VOTER_STATIC_BLK;

    std::uint32_t field_ops_code = 0u;
    if (bb_.field_ops_mode == chart::FieldOpsMode::SHORT_FIELD) field_ops_code = 1u;
    else if (bb_.field_ops_mode == chart::FieldOpsMode::SOFT_FIELD) field_ops_code = 2u;
    hi |= ((field_ops_code & 0x3u) << LSFB_PILOT_HI_FIELD_OPS_SHIFT);

    std::uint32_t nav_pos_code = 0u;  // 0=GPS, 1=VOR_DME, 2=DR
    if (!est.gps_valid) {
        nav_pos_code = est.vor_valid ? 1u : 2u;
    }
    hi |= ((nav_pos_code & 0x3u) << LSFB_PILOT_HI_NAV_POS_SHIFT);

    std::uint32_t nav_cdi_code = 0u;  // 0=GPS, 1=ILS, 2=VOR, 3=LPV, 4=LNAV
    switch (bb_.nav_cdi_source) {
    case chart::NavCdiSource::ILS:
        nav_cdi_code = 1u;
        break;
    case chart::NavCdiSource::VOR:
        nav_cdi_code = 2u;
        break;
    case chart::NavCdiSource::LPV:
        nav_cdi_code = 3u;
        break;
    case chart::NavCdiSource::LNAV:
        nav_cdi_code = 4u;
        break;
    case chart::NavCdiSource::GPS:
        nav_cdi_code = 0u;
        break;
    }
    hi |= ((nav_cdi_code & 0x7u) << LSFB_PILOT_HI_NAV_CDI_SHIFT);

    std::uint32_t alert_code = 0u;  // 0=NONE, 1=PROX, 2=TA, 3=RA
    switch (bb_.traffic_alert_level) {
    case chart::TrafficAlertLevel::PROXIMITY:
        alert_code = 1u;
        break;
    case chart::TrafficAlertLevel::TA:
        alert_code = 2u;
        break;
    case chart::TrafficAlertLevel::RA:
        alert_code = 3u;
        break;
    case chart::TrafficAlertLevel::NONE:
        alert_code = 0u;
        break;
    }
    hi |= ((alert_code & 0x3u) << LSFB_PILOT_HI_TRAFFIC_ALERT_SHIFT);

    if (bb_.actuators.bus.esp_currently_intervening != 0) {
        hi |= LSFB_PILOT_HI_ESP_INTERVENING;
    }
    if (bb_.storm_avoidance_active) hi |= LSFB_PILOT_HI_STORM_AVOID;
    if (bb_.turbulence_va_mode_active) hi |= LSFB_PILOT_HI_TURB_VA_MODE;
    if (bb_.cold_alt_correction_active) hi |= LSFB_PILOT_HI_COLD_ALT_CORR;
    if (bb_.thermal_climb_active) hi |= LSFB_PILOT_HI_THERMAL_CLIMB;
    if (bb_.antiskid_active) hi |= LSFB_PILOT_HI_ANTISKID_ACTIVE;
    if (bb_.cold_warmup_hold_active) hi |= LSFB_PILOT_HI_COLD_WARMUP_HOLD;
    t.pilot_flags_hi = hi;

    t.paths_and_strings.scenario_id = scenario_id;
    t.paths_and_strings.active_waypoint = bb_.active_waypoint;
    t.paths_and_strings.active_checklist = bb_.active_checklist;
    t.paths_and_strings.active_node = t.active_node;
    t.paths_and_strings.outcome = bb_.outcome;
    t.paths_and_strings.abort_reason = bb_.abort_reason;
    t.paths_and_strings.active_procedure_id = bb_.active_procedure_id.value_or("");
    t.paths_and_strings.holding_fix = bb_.holding_fix;
    t.paths_and_strings.holding_entry_type = bb_.holding_entry_type;
    t.paths_and_strings.emergency_site_id = bb_.emergency_landing_site_id.value_or("");
    t.paths_and_strings.traffic_threat_callsign = bb_.traffic_threat_callsign;
    t.paths_and_strings.bt_active_path = path;
    t.paths_and_strings.assigned_taxi_route = bb_.assigned_taxi_route;
    t.paths_and_strings.active_taxi_route = bb_.active_taxi_route;

    return t;
}

PilotStepOutput GateToGatePilot::step(
    const AvionicsSensorInput& sensors,
    double dt,
    const FccFaultInjectionBus_t* fcc_faults,
    chart::ControlMode control_mode,
    chart::EspPolicy esp_policy) {
    const bool control_mode_manual = (control_mode == chart::ControlMode::MANUAL);
    const bool esp_enabled = (esp_policy == chart::EspPolicy::ENABLED);
    AvionicsSensorInput eff_sensors = sensors;
    if (!eff_sensors.has_adahrs) {
        const auto wb = weight_balance.evaluate(eff_sensors.fuel_left_gal, eff_sensors.fuel_right_gal);
        eff_sensors.sync_adahrs_from_scalars(estimator_.airport().mag_variation_deg, wb.speed_scale_factor);
    }

    FccFaultInjectionBus_t zero_faults{};
    const FccFaultInjectionBus_t* faults_ptr = fcc_faults;
    if (faults_ptr == nullptr) {
        fcc_fault_injection_bus_init(&zero_faults);
        faults_ptr = &zero_faults;
    }

    AdahrsVoterOutput_t shadow_voter_out{};
    adahrs_voter_step(&shadow_voter_, &eff_sensors.adahrs, faults_ptr, &shadow_voter_out);

    EstimatedState est = estimator_.update(eff_sensors, dt, &shadow_voter_out);
    radio_.update(eff_sensors);
    for (const auto& rm : eff_sensors.fisb_regional_metars) {
        const std::string rm_u = upper_copy(rm.station_icao);
        if (!rm_u.empty()) {
            observed_metars_[rm_u] = rm;
        }
    }
    if (eff_sensors.fisb_metar.has_value()) {
        const auto& m = *eff_sensors.fisb_metar;
        const std::string st_u = upper_copy(m.station_icao);
        if (!st_u.empty()) {
            observed_metars_[st_u] = m;
        }
        const std::string active_ap_u = upper_copy(
            bb_.diversion_airport_icao.value_or(
                (est.weight_on_wheels && !has_been_airborne_) ? bb_.departure_icao : bb_.destination_icao));
        if (st_u == active_ap_u || (est.weight_on_wheels && st_u == upper_copy(estimator_.airport().icao))) {
            bb_.surface_contamination = m.surface_contamination;
            bb_.runway_rcc = m.runway_rcc;
        } else if (auto it_act = observed_metars_.find(active_ap_u); it_act != observed_metars_.end()) {
            bb_.surface_contamination = it_act->second.surface_contamination;
            bb_.runway_rcc = it_act->second.runway_rcc;
        }
    }
    if (est.weight_on_wheels && bb_.phase == chart::FlightPhase::TaxiToParking) {
        bb_.antiskid_active = false;
    }
    bb_.sensors = eff_sensors;
    bb_.dt = dt;
    bb_.actuators.radio_tx.reset();
    if (dg_sync_pulse_active_) {
        bb_.actuators.dg_sync_heading_deg.reset();
        dg_sync_pulse_active_ = false;
    }
    dg_sync_cooldown_s_ = std::max(0.0, dg_sync_cooldown_s_ - dt);

    auto run_fcc_and_build_output = [&](bool complete) {
        bb_.actuators.guidance.esp_enabled = esp_enabled ? 1u : 0u;
        bb_.actuators.guidance.control_mode_manual = control_mode_manual ? 1u : 0u;
        bb_.actuators.guidance.ap_engaged = control_mode_manual ? 0u : 1u;
        bb_.actuators.guidance.icing_suspected = est.airframe_icing_suspected ? 1u : 0u;
        bb_.actuators.guidance.turbulence_mode =
            (bb_.turbulence_va_mode_active || est.severe_turbulence_detected) ? 1u : 0u;
        bb_.actuators.sync_switches_to_guidance();

        CockpitActuatorBus_t act_out{};
        fcc_step(
            &fcc_,
            &eff_sensors.adahrs,
            &bb_.actuators.guidance,
            faults_ptr,
            static_cast<float>(dt),
            &act_out);
        bb_.actuators.bus = act_out;

        update_sequence_counters(active_bt_path());

        PilotStepOutput out;
        out.actuators = act_out;
        out.complete = complete;
        out.radio_tx = bb_.actuators.radio_tx;
        if (bb_.actuators.radio_tx.has_value()) {
            out.outgoing_radio_messages.push_back(*bb_.actuators.radio_tx);
        }
        out.fcc_state = fcc_telemetry(control_mode);
        out.telemetry = mind_telemetry(control_mode);
        return out;
    };

    if (!wb_preflight_checked_) {
        wb_preflight_checked_ = true;
        if (enforce_wb_gate_ && (!start_airborne) && (!wb_report_.within_normal_envelope)) {
            bb_.wb_within_envelope = false;
            (void)chart::transition_phase(bb_.phase, chart::FlightPhase::PreflightRejected);
            bb_.active_checklist = {
                chart::ChecklistId::PREFLIGHT_WEIGHT_AND_BALANCE,
                wb_report_.violation_reason.value_or("OUT_OF_ENVELOPE"),
            };
            (void)chart::transition_outcome(bb_.outcome, chart::MissionOutcome::PREFLIGHT_WB_REJECTED);
            bb_.abort_reason = chart::AbortReason::PREFLIGHT_WB_REJECTED;
            bb_.flight_completed = true;
            bb_.log_event("PREFLIGHT_WB_REJECTED");
            bb_.actuators = PilotControlState::cold_and_dark();
            last_status_ = Status::FAILURE;
            return run_fcc_and_build_output(true);
        }
    }

    if ((eff_sensors.sim_time_s - last_wb_sync_t_) >= 0.5 && eff_sensors.bus_voltage_v >= 12.0 &&
        (eff_sensors.fuel_left_gal > 0.05 || eff_sensors.fuel_right_gal > 0.05)) {
        last_wb_sync_t_ = eff_sensors.sim_time_s;
        const auto live_wb =
            weight_balance.evaluate(eff_sensors.fuel_left_gal, eff_sensors.fuel_right_gal);
        bb_.gross_weight_lbs = live_wb.gross_weight_lbs;
        bb_.cg_x_in = live_wb.cg_x_in;
        bb_.wb_within_envelope = live_wb.within_normal_envelope;
    }

    if (last_status_ != Status::RUNNING) {
        if (bb_.outcome == chart::MissionOutcome::DIVERTED_MAX_GO_AROUNDS) {
            auto& act = bb_.actuators;
            if ((!est.flaps_inoperable) && est.bus_voltage_v >= 16.0) {
                act.bus.flaps_detent_deg = 0;
            }
            act.bus.carb_heat = 0;
            act.bus.mixture =
                static_cast<float>(bb_.takeoff_mixture_leaned ? bb_.takeoff_mixture : 1.0);
            act.bus.landing_light = 0;
            double target_ias =
                (est.alt_msl_ft < bb_.pattern_alt_msl_ft - 80.0) ? 76.0 : bb_.cruise_ias_kt;
            if (est.flaps_deg > 12.0) {
                target_ias = std::min(target_ias, 75.0);
            }
            (void)tecs_.step(
                est,
                act,
                dt,
                control::TecsTargets{
                    target_ias,
                    bb_.pattern_alt_msl_ft,
                    std::nullopt,
                    control::TecsLimits{-400.0, 750.0, -5.0, 11.0, 0.0, 1.0},
                });
            (void)lateral_.track_heading(
                est, act, dt, diversion_heading_true_deg_, control::HeadingReference::GROUND_TRACK, 18.0);
        }
        return run_fcc_and_build_output(true);
    }

    update_emergency_monitors(eff_sensors, est, dt);

    bool in_dead_stick =
        dynamic_cast<EngineOutEmergencyNode*>(active_emergency_node_.get()) != nullptr;
    if (ua_recovery_active_ && !in_dead_stick) {
        if (step_unusual_attitude_recovery(est, bb_.actuators, dt)) {
            if (enable_emergencies && bb_.actuators.bus.master_bat) {
                if (auto_pitot_heat_) {
                    bb_.actuators.bus.pitot_heat = 1;
                }
                alt_supervisor_.update(est, bb_);
            }
            return run_fcc_and_build_output(false);
        }
    }

    if (active_emergency_node_) {
        const Status em_status = active_emergency_node_->tick(bb_);
        if (em_status != Status::RUNNING) {
            const auto* eng_out = dynamic_cast<const EngineOutEmergencyNode*>(active_emergency_node_.get());
            if (em_status == Status::SUCCESS && eng_out != nullptr &&
                eng_out->recovered_via_restart() && (!bb_.flight_completed)) {
                bb_.engine_failure_detected = false;
                bb_.efato_triggered = false;
                tecs_.reset(
                    std::max(0.35, static_cast<double>(bb_.actuators.bus.throttle)),
                    est.pitch_deg,
                    static_cast<double>(bb_.actuators.bus.elevator_trim));
                if (suspended_emergency_node_) {
                    auto resumed = std::move(suspended_emergency_node_);
                    suspended_emergency_node_.reset();
                    active_emergency_node_ = std::move(resumed);
                    if (const auto* wx_div =
                            dynamic_cast<const WeatherDiversionAndIlsNode*>(active_emergency_node_.get())) {
                        estimator_.set_reference_airport(wx_div->diversion.alternate_airport);
                        (void)chart::transition_phase(bb_.phase, chart::FlightPhase::WeatherDiversion);
                    }
                    bb_.log_event("RESUMING_DIVERSION_AFTER_ENGINE_RESTART");
                } else {
                    active_emergency_node_.reset();
                    if (pre_engine_out_airport_.has_value()) {
                        estimator_.set_reference_airport(*pre_engine_out_airport_);
                    }
                    (void)chart::transition_phase(bb_.phase, chart::FlightPhase::Climb);
                    bb_.log_event("RESUMING_POWERED_FLIGHT_AFTER_RESTART");
                }
                pre_engine_out_airport_.reset();
            } else {
                last_status_ = em_status;
            }
        }
    } else {
        if (enable_emergencies && has_been_airborne_) {
            (void)thermal_supervisor_.update(est, bb_);
        }
        bool ice_escape_active =
            enable_emergencies && has_been_airborne_ &&
            airframe_icing_supervisor_.update(est, bb_, destination_airport);
        if (const auto warm_div_ap = airframe_icing_supervisor_.consume_warm_diversion_airport();
            warm_div_ap.has_value() && est.valid_position) {
            trigger_warm_valley_diversion(est, *warm_div_ap);
            ice_escape_active = true;
        }
        const bool mtn_escape_active =
            (!ice_escape_active) && enable_emergencies && has_been_airborne_ &&
            mountain_downdraft_supervisor_.update(est, bb_);
        bool conv_escape_active =
            (!ice_escape_active) && (!mtn_escape_active) && enable_emergencies &&
            has_been_airborne_ && convective_supervisor_.update(est, bb_, destination_airport);
        if (convective_supervisor_.consume_destination_storm_diversion() &&
            est.valid_position && (!active_emergency_node_) && airports_catalog.size() > 1) {
            trigger_weather_diversion(est, chart::DiversionReason::DESTINATION_CONVECTIVE_STORM, true);
            conv_escape_active = true;
        }
        if (!ice_escape_active && !mtn_escape_active && !conv_escape_active) {
            last_status_ = tree_->tick(bb_);
        }
        if (enable_emergencies && (!active_emergency_node_) && airports_catalog.size() > 1 &&
            bb_.last_go_around_reason.has_value()) {
            const auto ga_reason = *bb_.last_go_around_reason;
            const bool wind_reason =
                (ga_reason == control::GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT ||
                 ga_reason == control::GoAroundReason::BALKED_LANDING_GUST ||
                 ga_reason == control::GoAroundReason::WIND_SHEAR_ESCAPE);
            const bool should_wind_divert =
                (bb_.outcome == chart::MissionOutcome::DIVERTED_MAX_GO_AROUNDS && wind_reason) ||
                (ga_reason == control::GoAroundReason::EXCESSIVE_CROSSWIND_LIMIT &&
                 bb_.go_around_count >= 1 && est.wheel_agl_ft >= 450.0 && est.vsi_fpm > 100.0 &&
                 (est.flaps_deg < 2.0 || est.flaps_inoperable));
            if (should_wind_divert) {
                trigger_wind_diversion(est, eff_sensors, map_go_around_to_diversion(ga_reason));
            }
        }
    }

    const bool hot_convective_enroute =
        est.valid_position && (est.oat_c >= 32.0) && (est.wheel_agl_ft > 650.0) &&
        (bb_.phase == chart::FlightPhase::Climb ||
         bb_.phase == chart::FlightPhase::CruiseNavigation);
    const double roll_lim = est.valid_position ? (hot_convective_enroute ? 3.2 : 2.6) : 0.8;
    const double roll_rate_lim = hot_convective_enroute ? 2.8 : 1.5;
    const double yaw_lim = est.valid_position ? (hot_convective_enroute ? 1.4 : 1.0) : 0.4;
    const double ias_dot_lim = est.valid_position ? (hot_convective_enroute ? 0.50 : 0.25) : 0.14;
    in_dead_stick =
        dynamic_cast<EngineOutEmergencyNode*>(active_emergency_node_.get()) != nullptr;
    if ((!est.weight_on_wheels) && (!est.partial_panel_active) && (!in_dead_stick) &&
        std::abs(est.roll_deg) < roll_lim && std::abs(est.roll_rate_dps) < roll_rate_lim &&
        std::abs(est.yaw_rate_dps) < yaw_lim && std::abs(est.ias_dot_mps2) < ias_dot_lim) {
        dg_steady_s_ += dt;
        const double cd = est.valid_position ? 15.0 : 10.0;
        const double steady_req = hot_convective_enroute ? 2.5 : (est.valid_position ? 1.0 : 3.8);
        const double thresh = est.valid_position ? 0.35 : 0.12;
        if (dg_steady_s_ >= steady_req && dg_sync_cooldown_s_ <= 0.0 &&
            std::abs(chart::heading_diff_deg(est.heading_mag_deg, est.mag_compass_avg_deg)) > thresh) {
            bb_.actuators.dg_sync_heading_deg = est.mag_compass_avg_deg;
            dg_sync_pulse_active_ = true;
            dg_sync_cooldown_s_ = cd;
            dg_steady_s_ = 0.0;
        }
    } else {
        dg_steady_s_ = hot_convective_enroute ? std::max(0.0, dg_steady_s_ - 1.5 * dt) : 0.0;
    }

    if (enable_emergencies && (!in_dead_stick) && bb_.actuators.bus.master_bat) {
        if (auto_pitot_heat_) {
            bb_.actuators.bus.pitot_heat = 1;
        }
        if (has_been_airborne_ && (!est.weight_on_wheels)) {
            if (bb_.phase != chart::FlightPhase::CruiseNavigation || est.engine_roughness_g >= 0.075 ||
                carb_ice_supervisor_.active()) {
                carb_ice_supervisor_.update(est, bb_);
            }
            fuel_balance_supervisor_.update(est, bb_);
        }
        alt_supervisor_.update(est, bb_);
    }

    if (!approach_procedure.has_value()) {
        if (est.ils_valid) {
            bb_.nav_cdi_source = chart::NavCdiSource::ILS;
            bb_.nav_cdi_dots = est.ils_loc_dots;
            bb_.nav_gp_dots = est.ils_gs_valid ? est.ils_gs_dots : 0.0;
        } else if (est.vor_valid) {
            bb_.nav_cdi_source = chart::NavCdiSource::VOR;
            bb_.nav_cdi_dots = est.vor_cdi_dots;
            bb_.nav_gp_dots = 0.0;
        } else {
            bb_.nav_cdi_source = chart::NavCdiSource::GPS;
            bb_.nav_cdi_dots = 0.0;
            bb_.nav_gp_dots = 0.0;
        }
    }
    bb_.bravo_cleared = !radio_.state().bravo_cleared_icaos.empty();
    step_tracon_comms(est, eff_sensors);

    return run_fcc_and_build_output(last_status_ != Status::RUNNING);
}

}  // namespace leftseat::pilot::executive
