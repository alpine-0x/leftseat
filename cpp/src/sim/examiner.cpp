#include "leftseat/sim/examiner.hpp"

#include "leftseat/chart/geo.hpp"
#include "leftseat/chart/nav.hpp"
#include "leftseat/chart/weight_balance.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <sstream>

namespace leftseat::sim {

namespace {

std::string to_upper(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    }
    return s;
}

std::string fmt_f(double v, int prec) {
    char buf[48];
    (void)std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
    return std::string(buf);
}

}  // namespace

std::string CheckrideReport::summary() const {
    std::ostringstream oss;
    oss << "Checkride " << (passed ? "PASS" : "FAIL")
        << " (score=" << fmt_f(score, 1) << "/100)\n"
        << "  Duration: " << fmt_f(metrics.duration_s, 1) << "s"
        << " | MaxIAS: " << fmt_f(metrics.max_ias_kt, 1) << "kt"
        << " | G: [" << fmt_f(metrics.min_load_factor_g, 2)
        << ", " << fmt_f(metrics.max_load_factor_g, 2) << "]\n"
        << "  Taxi: straight_max=" << fmt_f(metrics.taxi_max_straight_kt, 1) << "kt"
        << ", turn_max=" << fmt_f(metrics.taxi_max_turn_kt, 1) << "kt"
        << ", cl_rms=" << fmt_f(metrics.taxi_centerline_rms_m, 2) << "m"
        << ", cl_max=" << fmt_f(metrics.taxi_centerline_max_m, 2) << "m";
    if (!metrics.touchdowns.empty()) {
        const auto& td = metrics.touchdowns[0];
        const std::string td_label =
            (td.kind == chart::TouchdownKind::RUNWAY)
                ? ("RWY " + td.runway_end_id)
                : std::string(chart::to_string(td.kind));
        oss << "\n  Touchdown " << td_label
            << ": along=" << fmt_f(td.along_m, 1) << "m"
            << ", cross=" << (td.cross_m >= 0.0 ? "+" : "") << fmt_f(td.cross_m, 2) << "m"
            << ", sink=" << fmt_f(td.sink_rate_fpm, 1) << "fpm"
            << ", crab=" << fmt_f(td.crab_deg, 2) << "deg";
    }
    if (!violations.empty()) {
        oss << "\n  Violations (" << violations.size() << "):";
        for (const auto& v : violations) {
            oss << "\n    [" << chart::to_string(v.severity) << "] "
                << chart::to_string(v.code)
                << " @ t=" << fmt_f(v.sim_time_s, 1) << "s: " << v.message;
        }
    }
    return oss.str();
}

CheckrideExaminer::CheckrideExaminer(
    const chart::Airport& airport,
    const std::string& target_runway_id,
    const std::string& parking_node_id,
    std::optional<double> cruise_alt_msl_ft,
    std::optional<double> cruise_ias_kt,
    std::optional<double> cruise_heading_true_deg,
    bool require_gate_to_gate,
    const chart::Airport* destination_airport,
    const std::string& destination_runway_id,
    const std::string& destination_parking_id,
    bool require_high_da_leaning,
    bool emergency_mode_in,
    const std::map<std::string, chart::Airport>* alternate_airports,
    const chart::TerrainGrid* terrain,
    const chart::ObstacleCatalog* obstacles,
    double ignore_initial_stall_s,
    const chart::AirspaceCatalog* airspace,
    const AtcEngine* atc,
    bool enforce_airspace,
    bool allow_fuel_imbalance_in)
    : emergency_mode(emergency_mode_in),
      allow_fuel_imbalance(allow_fuel_imbalance_in),
      airport_(airport),
      dest_airport_(destination_airport ? *destination_airport : airport),
      target_runway_id_(destination_runway_id.empty() ? target_runway_id : destination_runway_id),
      parking_node_id_(destination_parking_id.empty() ? parking_node_id : destination_parking_id),
      cruise_alt_msl_ft_(cruise_alt_msl_ft),
      cruise_ias_kt_(cruise_ias_kt),
      cruise_heading_true_deg_(cruise_heading_true_deg),
      require_gate_to_gate_(require_gate_to_gate),
      require_high_da_leaning_(require_high_da_leaning),
      alternate_airports_(alternate_airports),
      terrain_(terrain),
      obstacle_catalog_(obstacles ? obstacles : (terrain ? terrain->obstacle_catalog() : nullptr)),
      ignore_initial_stall_s_(std::max(0.0, ignore_initial_stall_s)),
      airspace_(airspace),
      atc_(atc),
      enforce_airspace_(enforce_airspace) {
    const auto ref = dest_airport_.get_runway_by_end(target_runway_id_);
    runway_ = ref.runway;
    rwy_thr_ = ref.thr;
    rwy_opp_ = ref.opp;

    const auto thr_enu = dest_airport_.latlon_to_enu(
        chart::LatLon{rwy_thr_.lat_deg, rwy_thr_.lon_deg});
    thr_e_ = thr_enu.east_m;
    thr_n_ = thr_enu.north_m;
    const auto unit = chart::heading_to_unit_en(rwy_thr_.heading_true_deg);
    rwy_ue_ = unit.east_m;
    rwy_un_ = unit.north_m;
    rwy_re_ = rwy_un_;
    rwy_rn_ = -rwy_ue_;
}

bool CheckrideExaminer::is_on_any_airport_surface(chart::LatLon pos) const {
    std::unordered_set<std::string> checked;
    auto check_ap = [&](const chart::Airport& ap) -> bool {
        if (!checked.insert(ap.icao).second) {
            return false;
        }
        if (chart::distance_m(pos, chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg}) > 6500.0) {
            return false;
        }
        const chart::LatLonRef ref{chart::LatLon{ap.ref_lat_deg, ap.ref_lon_deg}};
        for (const auto& [rid, rwy] : ap.runways) {
            const auto [al_m, cr_m] = rwy.local_frame(
                chart::LocalFrameQuery{rwy.end_a.id, pos, ref});
            if (-40.0 <= al_m && al_m <= (rwy.length_m() + 40.0) &&
                std::abs(cr_m) <= (rwy.width_m() * 0.5 + 18.0)) {
                return true;
            }
        }
        const auto [twy_dist_m, edge] =
            ap.nearest_taxiway_distance_m(pos, chart::RunwayAccess::INCLUDE);
        (void)edge;
        return twy_dist_m <= 22.0;
    };

    if (check_ap(dest_airport_)) return true;
    if (check_ap(airport_)) return true;
    if (alternate_airports_) {
        for (const auto& [icao, ap] : *alternate_airports_) {
            if (check_ap(ap)) return true;
        }
    }
    return false;
}

bool CheckrideExaminer::is_on_emergency_field(chart::LatLon pos) const {
    if (!terrain_ || terrain_->emergency_fields().empty()) {
        return false;
    }
    for (const auto& ef : terrain_->emergency_fields()) {
        const chart::LatLon ef_ll{ef.lat_deg, ef.lon_deg};
        const double d_m = chart::distance_m(pos, ef_ll);
        const double half_len_m = 0.5 * ef.length_ft * chart::M_PER_FT + 120.0;
        if (d_m > half_len_m + 150.0) {
            continue;
        }
        const auto en = chart::latlon_to_enu_m(pos, chart::LatLonRef{ef_ll});
        const auto u = chart::heading_to_unit_en(ef.heading_true_deg);
        const double re = u.north_m;
        const double rn = -u.east_m;
        const double al = std::abs(en.east_m * u.east_m + en.north_m * u.north_m);
        const double cr = std::abs(en.east_m * re + en.north_m * rn);
        if (al <= half_len_m && cr <= (0.5 * ef.width_ft * chart::M_PER_FT + 60.0)) {
            return true;
        }
    }
    return false;
}

void CheckrideExaminer::add_violation(
    chart::ViolationCode code,
    chart::ViolationSeverity severity,
    double sim_time_s,
    const std::string& message,
    double measured,
    double limit,
    bool once) {
    if (once && recorded_codes_.count(code) != 0u) {
        return;
    }
    recorded_codes_.insert(code);
    violations_.push_back(CheckrideViolation{
        code, severity, sim_time_s, message, measured, limit});
}

void CheckrideExaminer::update(
    const SimTruthState& truth,
    const CockpitActuatorBus_t& actuators,
    double dt,
    std::optional<chart::FlightPhase> pilot_phase,
    const FccAuditSnapshot* fcc_audit,
    const FccFaultInjectionBus_t* fcc_faults) {
    const double t = truth.sim_time_s;
    metrics.duration_s = t;
    last_truth_ = truth;
    last_actuators_ = actuators;

    if (!initialized_) {
        initialized_ = true;
        prev_wow_ = truth.weight_on_wheels;
        prev_vs_fpm_ = truth.vertical_speed_fpm;
        if (!truth.engine_running && truth.weight_on_wheels && truth.groundspeed_kt < 0.5) {
            metrics.started_cold_and_dark = true;
        }
    }

    // Phase 12: Actuator finite guard & FCC failover audit
    if (!std::isfinite(actuators.aileron) || !std::isfinite(actuators.elevator) ||
        !std::isfinite(actuators.rudder) || !std::isfinite(actuators.elevator_trim) ||
        !std::isfinite(actuators.throttle)) {
        ++metrics.fcc_non_finite_actuator_events;
        add_violation(
            chart::ViolationCode::FCC_NON_FINITE_ACTUATOR,
            chart::ViolationSeverity::FAIL,
            t,
            "Non-finite control surface command emitted across actuator bus",
            0.0,
            0.0);
    }
    if (fcc_audit && fcc_audit->available) {
        if (fcc_audit->redundancy_mode > prev_fcc_redundancy_) {
            ++metrics.fcc_failover_events;
        }
        prev_fcc_redundancy_ = fcc_audit->redundancy_mode;
        if (fcc_audit->redundancy_mode == 2u) {
            metrics.fcc_simplex_engaged = true;
        }
        if (fcc_faults && pilot_phase != chart::FlightPhase::ManualTakeover) {
            for (std::size_t i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
                const bool fault_active = (fcc_faults->lane_fault_mode[i] != FCC_FAULT_NONE);
                const bool lane_still_healthy = ((fcc_audit->lane_health_mask & (1u << i)) != 0u);
                if (fault_active && lane_still_healthy &&
                    fcc_faults->lane_fault_mode[i] != FCC_FAULT_SLOW_DRIFT &&
                    fcc_faults->lane_fault_mode[i] != FCC_FAULT_FREEZE) {
                    lane_fault_persist_s_[i] += dt;
                    if (lane_fault_persist_s_[i] > 0.55) {
                        add_violation(
                            chart::ViolationCode::FCC_FAULT_ISOLATION_TIMEOUT,
                            chart::ViolationSeverity::FAIL,
                            t,
                            "Faulted FCC lane was not isolated within 0.55 s",
                            lane_fault_persist_s_[i],
                            0.55);
                    }
                } else {
                    lane_fault_persist_s_[i] = 0.0;
                }
            }
        }
    }

    // 1. POH Airspeed & Flap Envelope
    const double ias = truth.ias_true_kt;
    metrics.max_ias_kt = std::max(metrics.max_ias_kt, ias);
    if (ias > VNE_KIAS) {
        add_violation(
            chart::ViolationCode::VNE_EXCEEDED,
            chart::ViolationSeverity::FAIL,
            t,
            "Airspeed " + fmt_f(ias, 1) + " KIAS exceeded Vne (" + fmt_f(VNE_KIAS, 0) + " KIAS)",
            ias,
            VNE_KIAS);
    }

    if (truth.flaps_deg > 12.0) {
        metrics.max_flaps30_ias_kt = std::max(metrics.max_flaps30_ias_kt, ias);
        if (ias > VFE_30_KIAS) {
            add_violation(
                chart::ViolationCode::VFE_30_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Airspeed " + fmt_f(ias, 1) + " KIAS exceeded Vfe(20-30 deg) (" +
                    fmt_f(VFE_30_KIAS, 0) + " KIAS) at flaps=" + fmt_f(truth.flaps_deg, 1) + " deg",
                ias,
                VFE_30_KIAS);
        }
    } else if (truth.flaps_deg > 2.0) {
        metrics.max_flaps10_ias_kt = std::max(metrics.max_flaps10_ias_kt, ias);
        if (ias > VFE_10_KIAS) {
            add_violation(
                chart::ViolationCode::VFE_10_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Airspeed " + fmt_f(ias, 1) + " KIAS exceeded Vfe(10 deg) (" +
                    fmt_f(VFE_10_KIAS, 0) + " KIAS) at flaps=" + fmt_f(truth.flaps_deg, 1) + " deg",
                ias,
                VFE_10_KIAS);
        }
    }

    // 2. Airborne Load Factor & Stall Break Audit
    if (!truth.weight_on_wheels) {
        airborne_time_s_ += dt;
        metrics.max_alt_agl_ft = std::max(metrics.max_alt_agl_ft, truth.alt_agl_ft);
        if (truth.alt_agl_ft >= 25.0 && truth.ias_true_kt >= 35.0) {
            metrics.took_off = true;
        }
        if (airborne_time_s_ > 0.3) {
            metrics.max_load_factor_g = std::max(metrics.max_load_factor_g, truth.load_factor_g);
            metrics.min_load_factor_g = std::min(metrics.min_load_factor_g, truth.load_factor_g);
            if (truth.load_factor_g > MAX_LOAD_G) {
                add_violation(
                    chart::ViolationCode::MAX_G_EXCEEDED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Load factor " + fmt_f(truth.load_factor_g, 2) + "G exceeded +" + fmt_f(MAX_LOAD_G, 2) + "G",
                    truth.load_factor_g,
                    MAX_LOAD_G);
            }
            if (truth.load_factor_g < MIN_LOAD_G) {
                add_violation(
                    chart::ViolationCode::MIN_G_EXCEEDED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Load factor " + fmt_f(truth.load_factor_g, 2) + "G below " + fmt_f(MIN_LOAD_G, 2) + "G",
                    truth.load_factor_g,
                    MIN_LOAD_G);
            }
        }
        if (truth.alt_agl_ft > 15.0) {
            metrics.max_alpha_airborne_deg = std::max(metrics.max_alpha_airborne_deg, truth.alpha_deg);
            const double eff_stall_alpha =
                STALL_ALPHA_DEG - 3.5 * std::clamp(truth.airframe_ice_fraction, 0.0, 1.0);
            if (t >= ignore_initial_stall_s_ && truth.alpha_deg >= eff_stall_alpha) {
                stall_sustained_s_ += dt;
                if (stall_sustained_s_ >= 0.35) {
                    add_violation(
                        chart::ViolationCode::AERODYNAMIC_STALL,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Aerodynamic stall break in flight (alpha=" + fmt_f(truth.alpha_deg, 1) +
                            " deg >= " + fmt_f(eff_stall_alpha, 1) + " deg, IAS=" + fmt_f(ias, 1) + " kt)",
                        truth.alpha_deg,
                        eff_stall_alpha);
                }
            } else {
                stall_sustained_s_ = 0.0;
            }
        }
    } else {
        airborne_time_s_ = 0.0;
        stall_sustained_s_ = 0.0;
    }

    // 2b. Phase 10: Structural airframe icing & W&B audit
    metrics.max_airframe_ice_fraction =
        std::max(metrics.max_airframe_ice_fraction, truth.airframe_ice_fraction);
    metrics.max_gross_weight_lbs = std::max(metrics.max_gross_weight_lbs, truth.gross_weight_lbs);
    metrics.final_fuel_imbalance_gal = std::abs(truth.fuel_left_gal - truth.fuel_right_gal);
    metrics.min_oat_c = std::min(metrics.min_oat_c, truth.env.oat_c);
    metrics.max_oat_c = std::max(metrics.max_oat_c, truth.env.oat_c);
    metrics.max_nexrad_dbz_encountered =
        std::max(metrics.max_nexrad_dbz_encountered, truth.env.nexrad_dbz);
    if (truth.weight_on_wheels) {
        metrics.min_surface_static_friction =
            std::min(metrics.min_surface_static_friction, truth.gear_static_friction);
    }
    if (truth.engine_running) {
        metrics.max_cht_f = std::max(metrics.max_cht_f, truth.cht_f);
        metrics.max_oil_temp_f = std::max(metrics.max_oil_temp_f, truth.oil_temp_f);
    }
    if (truth.airframe_ice_fraction >= 0.85) {
        severe_ice_s_ += dt;
        if (severe_ice_s_ >= 1.0) {
            add_violation(
                chart::ViolationCode::SEVERE_AIRFRAME_ICING_UNMITIGATED,
                chart::ViolationSeverity::FAIL,
                t,
                "Severe structural airframe icing reached " +
                    fmt_f(truth.airframe_ice_fraction * 100.0, 0) + "% without warm-air escape",
                truth.airframe_ice_fraction,
                0.85);
        }
    } else {
        severe_ice_s_ = 0.0;
    }

    // 2c. Phase 13: Engine thermal limits, cold-oil abuse, convective core & severe turbulence Va audit
    if (truth.engine_running && truth.cht_f > CHT_REDLINE_F) {
        cht_redline_s_ += dt;
        if (cht_redline_s_ >= 1.0) {
            add_violation(
                chart::ViolationCode::ENGINE_CHT_REDLINE_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Cylinder head temperature " + fmt_f(truth.cht_f, 1) +
                    " F exceeded 500 F redline",
                truth.cht_f,
                CHT_REDLINE_F);
        }
    } else {
        cht_redline_s_ = 0.0;
    }

    if (truth.engine_running && truth.oil_temp_f > OIL_TEMP_REDLINE_F) {
        oil_temp_redline_s_ += dt;
        if (oil_temp_redline_s_ >= 1.0) {
            add_violation(
                chart::ViolationCode::ENGINE_OIL_TEMP_REDLINE_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Engine oil temperature " + fmt_f(truth.oil_temp_f, 1) +
                    " F exceeded 245 F redline",
                truth.oil_temp_f,
                OIL_TEMP_REDLINE_F);
        }
    } else {
        oil_temp_redline_s_ = 0.0;
    }

    if (truth.engine_running &&
        (truth.weight_on_wheels || actuators.throttle > 0.35f) &&
        truth.oil_temp_f < COLD_OIL_MIN_TEMP_F &&
        (truth.rpm > COLD_OIL_MAX_RPM || truth.oil_pressure_psi > COLD_OIL_MAX_PSI)) {
        cold_oil_abuse_s_ += dt;
        if (cold_oil_abuse_s_ >= 2.0) {
            add_violation(
                chart::ViolationCode::COLD_OIL_RPM_ABUSE,
                chart::ViolationSeverity::FAIL,
                t,
                "High RPM/pressure (" + fmt_f(truth.rpm, 0) + " RPM, " +
                    fmt_f(truth.oil_pressure_psi, 0) + " psi) while oil cold (" +
                    fmt_f(truth.oil_temp_f, 1) + " F < " + fmt_f(COLD_OIL_MIN_TEMP_F, 0) + " F)",
                truth.oil_temp_f,
                COLD_OIL_MIN_TEMP_F);
        }
    } else {
        cold_oil_abuse_s_ = 0.0;
    }

    if (!truth.weight_on_wheels && truth.env.nexrad_dbz >= CONVECTIVE_CORE_DBZ) {
        convective_core_s_ += dt;
        if (convective_core_s_ >= 2.0) {
            add_violation(
                chart::ViolationCode::CONVECTIVE_CORE_PENETRATION,
                chart::ViolationSeverity::FAIL,
                t,
                "Penetrated hazardous convective core (" + fmt_f(truth.env.nexrad_dbz, 1) +
                    " dBZ >= 50 dBZ)",
                truth.env.nexrad_dbz,
                CONVECTIVE_CORE_DBZ);
        }
    } else {
        convective_core_s_ = 0.0;
    }

    const double va_limit_kt = std::min(
        99.0,
        88.5 * std::sqrt(std::clamp(truth.gross_weight_lbs / 1920.0, 1.0, 1.5625)));
    if (!truth.weight_on_wheels && truth.env.turbulence_intensity >= 0.75 &&
        ias > (va_limit_kt + 6.0)) {
        turb_va_exceed_s_ += dt;
        if (turb_va_exceed_s_ >= 3.0) {
            add_violation(
                chart::ViolationCode::TURBULENCE_VA_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Airspeed " + fmt_f(ias, 1) + " KIAS exceeded Va (" + fmt_f(va_limit_kt, 1) +
                    " KIAS + 6 kt) in severe turbulence",
                ias,
                va_limit_kt + 6.0);
        }
    } else {
        turb_va_exceed_s_ = 0.0;
    }

    const double clean_gross_lbs =
        truth.gross_weight_lbs - 65.0 * std::clamp(truth.airframe_ice_fraction, 0.0, 1.0);
    const double fwd_lim = chart::forward_cg_limit_in(clean_gross_lbs);
    const bool overweight = clean_gross_lbs > chart::MAX_GROSS_NORMAL_LBS + 0.5;
    const bool baggage_exceeded = truth.baggage_lbs > chart::MAX_BAGGAGE_LBS + 0.5;
    const bool cg_aft_exceeded = truth.cg_x_in > (chart::AFT_CG_LIMIT_NORMAL_IN + 0.15);
    const bool cg_fwd_exceeded = truth.cg_x_in < (fwd_lim - 0.15);
    const bool wb_ok = !(overweight || baggage_exceeded || cg_aft_exceeded || cg_fwd_exceeded);
    if (!wb_ok) {
        metrics.wb_within_envelope = false;
        if (!truth.weight_on_wheels || truth.groundspeed_kt > 15.0) {
            double wb_measured = truth.cg_x_in;
            double wb_limit = fwd_lim;
            if (overweight) {
                wb_measured = clean_gross_lbs;
                wb_limit = chart::MAX_GROSS_NORMAL_LBS;
            } else if (baggage_exceeded) {
                wb_measured = truth.baggage_lbs;
                wb_limit = chart::MAX_BAGGAGE_LBS;
            } else if (cg_aft_exceeded) {
                wb_measured = truth.cg_x_in;
                wb_limit = chart::AFT_CG_LIMIT_NORMAL_IN;
            }
            add_violation(
                chart::ViolationCode::WEIGHT_BALANCE_ENVELOPE_EXCEEDED,
                chart::ViolationSeverity::FAIL,
                t,
                "Operated outside POH Section 6 W&B envelope",
                wb_measured,
                wb_limit);
        }
    }

    // 3. Systems & Checklist Audit
    metrics.avionics_on_during_crank_events = std::max(
        metrics.avionics_on_during_crank_events, truth.avionics_on_during_crank_events);
    if (truth.avionics_on_during_crank_events > 0) {
        add_violation(
            chart::ViolationCode::AVIONICS_ON_DURING_START,
            chart::ViolationSeverity::FAIL,
            t,
            "Avionics Master was ON during starter cranking",
            static_cast<double>(truth.avionics_on_during_crank_events),
            0.0);
    }

    if (truth.engine_running) {
        metrics.engine_started = true;
        if (!engine_first_run_t_.has_value()) {
            engine_first_run_t_ = t;
        }
        if (!metrics.oil_pressure_time_s.has_value() && truth.oil_pressure_psi >= 25.0) {
            metrics.oil_pressure_time_s = t - *engine_first_run_t_;
        }
        if (!metrics.oil_pressure_time_s.has_value() &&
            (t - *engine_first_run_t_) > OIL_PRESS_TIMEOUT_S) {
            add_violation(
                chart::ViolationCode::OIL_PRESSURE_TIMEOUT,
                chart::ViolationSeverity::FAIL,
                t,
                "Engine ran > " + fmt_f(OIL_PRESS_TIMEOUT_S, 0) + "s without oil pressure >= 25 psi",
                t - *engine_first_run_t_,
                OIL_PRESS_TIMEOUT_S);
        }
    }

    if (!metrics.took_off && truth.weight_on_wheels && truth.rpm >= 1450.0) {
        if (actuators.magneto_switch == MAG_RIGHT) {
            metrics.runup_mag_right_checked = true;
        } else if (actuators.magneto_switch == MAG_LEFT) {
            metrics.runup_mag_left_checked = true;
        }
        if (actuators.carb_heat != 0u) {
            metrics.runup_carb_heat_checked = true;
        }
    }

    if (!truth.weight_on_wheels && metrics.took_off && actuators.carb_heat != 0u &&
        actuators.throttle < 0.65f) {
        metrics.carb_heat_used_on_approach = true;
    }

    const double sigma = std::clamp(truth.air_density_slug_ft3 / 0.0023769, 0.35, 1.25);
    const double da_ft = std::max(0.0, (1.0 - std::pow(sigma, 1.0 / 4.256)) / 6.8756e-6);
    metrics.max_density_alt_ft = std::max(metrics.max_density_alt_ft, da_ft);
    if (truth.engine_running && actuators.throttle > 0.35f) {
        metrics.min_flight_mixture =
            std::min(metrics.min_flight_mixture, static_cast<double>(actuators.mixture));
        if (da_ft >= 3200.0 &&
            (pilot_phase == chart::FlightPhase::TakeoffRoll ||
             pilot_phase == chart::FlightPhase::Climb ||
             pilot_phase == chart::FlightPhase::CruiseNavigation)) {
            high_da_duration_s_ += dt;
            if (actuators.mixture <= 0.90f) {
                metrics.high_da_mixture_leaned = true;
            }
        }
    }

    if (pilot_phase == chart::FlightPhase::CruiseNavigation && !truth.weight_on_wheels) {
        metrics.min_enroute_agl_ft = std::min(metrics.min_enroute_agl_ft, truth.alt_agl_ft);
    }

    // 3b. 3D Vertical Obstacle Collision & Proximity Audit
    if (obstacle_catalog_ && !obstacle_catalog_->empty()) {
        constexpr double ac_rad_m = 6.0;
        const double ac_half_h_ft = 2.5 * chart::FT_PER_M;
        const auto nearby_obs = obstacle_catalog_->obstacles_near_with_gap(
            truth.latlon(), 120.0, ac_rad_m);
        for (const auto& [obs, horiz_gap_m] : nearby_obs) {
            const bool vert_overlap =
                (truth.alt_msl_ft - ac_half_h_ft <= obs->top_msl_ft()) &&
                (truth.alt_msl_ft + ac_half_h_ft >= obs->base_elev_ft);
            if (horiz_gap_m <= 0.0 && vert_overlap) {
                metrics.min_obstacle_clearance_ft = 0.0;
                add_violation(
                    chart::ViolationCode::OBSTACLE_COLLISION,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "3D collision with " + obs->name + " (" +
                        std::string(chart::to_string(obs->kind)) + ", top=" +
                        fmt_f(obs->top_msl_ft(), 0) + " ft MSL)",
                    truth.alt_msl_ft,
                    obs->top_msl_ft());
            } else if (!truth.weight_on_wheels) {
                double dz_ft = 0.0;
                if (truth.alt_msl_ft - ac_half_h_ft > obs->top_msl_ft()) {
                    dz_ft = (truth.alt_msl_ft - ac_half_h_ft) - obs->top_msl_ft();
                } else if (truth.alt_msl_ft + ac_half_h_ft < obs->base_elev_ft) {
                    dz_ft = obs->base_elev_ft - (truth.alt_msl_ft + ac_half_h_ft);
                }
                const double clr_ft = std::hypot(horiz_gap_m * chart::FT_PER_M, dz_ft);
                metrics.min_obstacle_clearance_ft =
                    std::min(metrics.min_obstacle_clearance_ft, clr_ft);
            }
        }
    }

    // 3c. Ground-Truth CFIT Audit
    if ((metrics.max_alt_agl_ft >= 50.0 || metrics.took_off) &&
        (truth.alt_agl_ft <= 1.0 || truth.weight_on_wheels) &&
        pilot_phase != chart::FlightPhase::PostStartCheck &&
        pilot_phase != chart::FlightPhase::ColdOilWarmup &&
        pilot_phase != chart::FlightPhase::TaxiToRunup &&
        pilot_phase != chart::FlightPhase::HoldShort &&
        pilot_phase != chart::FlightPhase::TaxiToParking &&
        pilot_phase != chart::FlightPhase::ShutdownAndSecure) {
        if (!is_on_any_airport_surface(truth.latlon())) {
            const double slope_deg =
                terrain_ ? terrain_->slope_deg(truth.latlon()) : 0.0;
            if (slope_deg > 12.0) {
                add_violation(
                    chart::ViolationCode::TERRAIN_CFIT_IMPACT,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Steep-terrain CFIT impact (slope=" + fmt_f(slope_deg, 1) + " deg > 12.0 deg)",
                    slope_deg,
                    12.0);
            } else if (!emergency_mode && !is_on_emergency_field(truth.latlon())) {
                add_violation(
                    chart::ViolationCode::TERRAIN_CFIT_IMPACT,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Controlled flight into terrain outside runway/taxiway/emergency strip (AGL=" +
                        fmt_f(truth.alt_agl_ft, 1) + " ft)",
                    truth.alt_agl_ft,
                    1.0);
            }
        }
    }

    // 3d. 3D Airspace Compliance Audit
    if (airspace_ && !truth.weight_on_wheels && truth.alt_agl_ft >= 50.0) {
        const double d_rest_m = airspace_->min_distance_to_class_m(
            truth.geo_pos(), chart::AirspaceClass::RESTRICTED);
        metrics.min_restricted_clearance_m = std::min(metrics.min_restricted_clearance_m, d_rest_m);

        const auto active_shelves = airspace_->shelves_at(truth.geo_pos());
        const std::string dep_u = to_upper(airport_.icao);
        const std::string dst_u = to_upper(dest_airport_.icao);
        for (const auto* shelf : active_shelves) {
            if (shelf->airspace_class == chart::AirspaceClass::RESTRICTED) {
                if (recorded_codes_.count(chart::ViolationCode::RESTRICTED_AIRSPACE_BUST) == 0u) {
                    ++metrics.airspace_bust_count;
                }
                add_violation(
                    chart::ViolationCode::RESTRICTED_AIRSPACE_BUST,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Entered active Restricted airspace " + shelf->id + " (" + shelf->name +
                        ") at " + fmt_f(truth.alt_msl_ft, 0) + " ft MSL",
                    truth.alt_msl_ft,
                    shelf->ceiling_msl_ft);
            } else if (shelf->airspace_class == chart::AirspaceClass::B &&
                       !emergency_mode && (atc_ != nullptr || enforce_airspace_) && t >= 1.0) {
                const std::string prim =
                    shelf->primary_icao.has_value() ? to_upper(*shelf->primary_icao) : std::string("");
                const bool cleared = (prim == dep_u || prim == dst_u) ||
                                     (atc_ != nullptr && atc_->has_bravo_clearance(prim));
                if (!cleared) {
                    if (recorded_codes_.count(chart::ViolationCode::CLASS_B_AIRSPACE_BUST) == 0u) {
                        ++metrics.airspace_bust_count;
                    }
                    add_violation(
                        chart::ViolationCode::CLASS_B_AIRSPACE_BUST,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Entered Class B shelf " + shelf->id + " (" + prim +
                            ") without ATC Bravo clearance at " + fmt_f(truth.alt_msl_ft, 0) + " ft MSL",
                        truth.alt_msl_ft,
                        shelf->floor_msl_ft);
                }
            } else if (shelf->airspace_class == chart::AirspaceClass::C &&
                       !emergency_mode && (atc_ != nullptr || enforce_airspace_) && t >= 1.0) {
                const std::string prim =
                    shelf->primary_icao.has_value() ? to_upper(*shelf->primary_icao) : std::string("");
                const bool cleared = (prim == dep_u || prim == dst_u) ||
                                     (atc_ != nullptr && atc_->has_charlie_comms(prim));
                if (!cleared) {
                    if (recorded_codes_.count(chart::ViolationCode::CLASS_C_AIRSPACE_BUST) == 0u) {
                        ++metrics.airspace_bust_count;
                    }
                    add_violation(
                        chart::ViolationCode::CLASS_C_AIRSPACE_BUST,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Entered Class C shelf " + shelf->id + " (" + prim +
                            ") without two-way ATC comms at " + fmt_f(truth.alt_msl_ft, 0) + " ft MSL",
                        truth.alt_msl_ft,
                        shelf->floor_msl_ft);
                }
            }
        }
    }

    // 3e. Airborne NMAC, Surface Ground Collision, Handoff & Explicit Taxi Route Audits
    if (atc_) {
        metrics.atc_handoffs_completed =
            std::max(metrics.atc_handoffs_completed, atc_->atc_handoffs_completed);

        if (!emergency_mode && atc_->pending_handoff_freq_mhz.has_value() &&
            atc_->pending_handoff_issued_t.has_value() &&
            truth.bus_voltage_v >= 18.0 && actuators.avionics_master != 0u) {
            if ((t - *atc_->pending_handoff_issued_t) > 35.0 &&
                std::abs(static_cast<double>(actuators.com_freq_mhz) -
                         *atc_->pending_handoff_freq_mhz) > 0.025) {
                add_violation(
                    chart::ViolationCode::ATC_HANDOFF_MISSED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Failed to retune COM1 to handoff frequency " +
                        fmt_f(*atc_->pending_handoff_freq_mhz, 2) + " MHz within 35 s",
                    t - *atc_->pending_handoff_issued_t,
                    35.0);
            }
        }

        if (!atc_->traffic.aircraft.empty()) {
            const bool own_wow = truth.weight_on_wheels;
            const double own_lat = truth.lat_deg;
            const double own_lon = truth.lon_deg;
            const double own_alt = truth.alt_msl_ft;
            for (const auto& ac : atc_->traffic.aircraft) {
                if (!ac.active || own_wow != ac.on_ground) {
                    continue;
                }
                const auto& tgt = ac.cached_adsb_target();
                if (own_wow) {
                    if (std::abs(own_lat - tgt.lat_deg) > 0.05 ||
                        std::abs(own_lon - tgt.lon_deg) > 0.06) {
                        continue;
                    }
                    const double d_horiz_m = chart::distance_m(
                        truth.latlon(), chart::LatLon{tgt.lat_deg, tgt.lon_deg});
                    metrics.min_ground_traffic_sep_m =
                        std::min(metrics.min_ground_traffic_sep_m, d_horiz_m);
                    if (d_horiz_m < 15.0 && t > 0.5) {
                        add_violation(
                            chart::ViolationCode::GROUND_TRAFFIC_COLLISION,
                            chart::ViolationSeverity::FAIL,
                            t,
                            "Ground wingtip/taxi collision with " + ac.callsign +
                                " (sep=" + fmt_f(d_horiz_m, 1) + " m < 15.0 m)",
                            d_horiz_m,
                            15.0);
                    }
                } else {
                    const double d_vert_ft = std::abs(own_alt - static_cast<double>(tgt.alt_msl_ft));
                    if (d_vert_ft > 1000.0) {
                        continue;
                    }
                    const double d_horiz_m = chart::distance_m(
                        truth.latlon(), chart::LatLon{tgt.lat_deg, tgt.lon_deg});
                    const double d_horiz_nm = d_horiz_m / chart::M_PER_NM;
                    metrics.min_airborne_traffic_sep_nm =
                        std::min(metrics.min_airborne_traffic_sep_nm, d_horiz_nm);
                    if (d_horiz_m < (500.0 * chart::M_PER_FT) && d_vert_ft < 200.0 && t > 1.0) {
                        add_violation(
                            chart::ViolationCode::NEAR_MIDAIR_COLLISION,
                            chart::ViolationSeverity::FAIL,
                            t,
                            "Near mid-air collision with " + ac.callsign + " (horiz=" +
                                fmt_f(d_horiz_m * chart::FT_PER_M, 0) + " ft, vert=" +
                                fmt_f(d_vert_ft, 0) + " ft)",
                            d_horiz_m * chart::FT_PER_M,
                            500.0);
                    }
                }
            }
        }

        if (truth.weight_on_wheels && truth.groundspeed_kt >= 2.0) {
            const std::string& hs_node_id = atc_->active_ground_hold_short_node;
            const std::string& hs_icao = atc_->active_ground_hold_airport;
            if (!hs_node_id.empty() && !hs_icao.empty() && atc_->world) {
                if (const auto* hs_ap = atc_->world->chart_world().get_airport(hs_icao)) {
                    auto nit = hs_ap->nodes.find(hs_node_id);
                    if (nit != hs_ap->nodes.end()) {
                        const double d_hs = chart::distance_m(
                            truth.latlon(),
                            chart::LatLon{nit->second.lat_deg, nit->second.lon_deg});
                        if (d_hs < 6.5) {
                            add_violation(
                                chart::ViolationCode::HOLD_SHORT_BUST,
                                chart::ViolationSeverity::FAIL,
                                t,
                                "Crossed active ground hold-short point '" + hs_node_id + "' at " +
                                    hs_icao + " without CONTINUE_TAXI clearance",
                                d_hs,
                                6.5);
                        }
                    }
                }
            }
            if (atc_->holding_short_airport.has_value() && !metrics.took_off &&
                *atc_->holding_short_airport == airport_.icao) {
                const std::string hs_rwy =
                    !atc_->holding_short_rwy.empty() ? atc_->holding_short_rwy : target_runway_id_;
                const auto dep_ref = airport_.get_runway_by_end(hs_rwy);
                const auto [dep_al, dep_cr] = dep_ref.runway.local_frame(chart::LocalFrameQuery{
                    hs_rwy,
                    truth.latlon(),
                    chart::LatLonRef{chart::LatLon{airport_.ref_lat_deg, airport_.ref_lon_deg}}});
                if (-20.0 <= dep_al && dep_al <= (dep_ref.runway.length_m() + 20.0) &&
                    std::abs(dep_cr) <= (dep_ref.runway.width_m() * 0.5 + 2.0)) {
                    add_violation(
                        chart::ViolationCode::HOLD_SHORT_BUST,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Entered Runway " + hs_rwy + " at " + airport_.icao +
                            " while Tower HOLD_SHORT active",
                        std::abs(dep_cr),
                        dep_ref.runway.width_m() * 0.5 + 2.0);
                }
            }
        }
    }

    // 4. Destination runway local coordinates
    const auto ac_enu = dest_airport_.latlon_to_enu(truth.latlon());
    const double pe = ac_enu.east_m - thr_e_;
    const double pn = ac_enu.north_m - thr_n_;
    double along_m = pe * rwy_ue_ + pn * rwy_un_;
    double cross_m = pe * rwy_re_ + pn * rwy_rn_;

    // 5. Touchdown Detection & Precision Audit
    const bool is_taxi_phase =
        (pilot_phase == chart::FlightPhase::TaxiToRunup ||
         pilot_phase == chart::FlightPhase::HoldShort ||
         pilot_phase == chart::FlightPhase::TaxiToParking);
    if (!prev_wow_ && truth.weight_on_wheels && metrics.max_alt_agl_ft >= 50.0 &&
        !metrics.exited_runway && !is_taxi_phase) {
        const double sink_fpm = std::max(0.0, -std::min(prev_vs_fpm_, truth.vertical_speed_fpm));
        chart::Runway td_rwy = runway_;
        chart::RunwayThreshold td_thr = rwy_thr_;
        std::string td_rwy_id = target_runway_id_;
        double td_along = along_m;
        double td_cross = cross_m;

        bool on_runway =
            (-5.0 <= td_along && td_along <= td_rwy.length_m()) &&
            (std::abs(td_cross) <= td_rwy.width_m() * 0.5);
        if (!on_runway && alternate_airports_) {
            for (const auto& [alt_icao, alt_ap] : *alternate_airports_) {
                if (chart::distance_m(
                        truth.latlon(), chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg}) >
                    6000.0) {
                    continue;
                }
                const chart::LatLonRef alt_ref{
                    chart::LatLon{alt_ap.ref_lat_deg, alt_ap.ref_lon_deg}};
                for (const auto& [rid, rwy_cand] : alt_ap.runways) {
                    for (const auto* thr_cand : {&rwy_cand.end_a, &rwy_cand.end_b}) {
                        if (std::abs(chart::heading_diff_deg(
                                truth.heading_true_deg, thr_cand->heading_true_deg)) > 60.0) {
                            continue;
                        }
                        const auto [al_c, cr_c] = rwy_cand.local_frame(
                            chart::LocalFrameQuery{thr_cand->id, truth.latlon(), alt_ref});
                        if ((-10.0 <= al_c && al_c <= rwy_cand.length_m()) &&
                            (std::abs(cr_c) <= rwy_cand.width_m() * 0.5 + 2.0)) {
                            td_rwy = rwy_cand;
                            td_thr = *thr_cand;
                            td_rwy_id = thr_cand->id;
                            td_along = al_c;
                            td_cross = cr_c;
                            on_runway = true;
                            dest_airport_ = alt_ap;
                            target_runway_id_ = thr_cand->id;
                            runway_ = rwy_cand;
                            rwy_thr_ = *thr_cand;
                            const auto te = alt_ap.latlon_to_enu(
                                chart::LatLon{thr_cand->lat_deg, thr_cand->lon_deg});
                            thr_e_ = te.east_m;
                            thr_n_ = te.north_m;
                            const auto u = chart::heading_to_unit_en(thr_cand->heading_true_deg);
                            rwy_ue_ = u.east_m;
                            rwy_un_ = u.north_m;
                            rwy_re_ = rwy_un_;
                            rwy_rn_ = -rwy_ue_;
                            (void)al_c;
                            cross_m = cr_c;
                            break;
                        }
                    }
                    if (on_runway) break;
                }
                if (on_runway) break;
            }
        }

        const bool is_emergency_off_field = emergency_mode && !on_runway;
        const bool is_water_td =
            is_emergency_off_field &&
            ((terrain_ && terrain_->is_water(truth.latlon())) ||
             (pilot_phase == chart::FlightPhase::WaterDitching &&
              (truth.alt_msl_ft <= 8.0 || truth.alt_agl_ft <= 12.0)));
        const chart::TouchdownKind td_kind =
            on_runway ? chart::TouchdownKind::RUNWAY
                      : (is_water_td ? chart::TouchdownKind::WATER_DITCHING
                                     : chart::TouchdownKind::OFF_FIELD);
        const std::string td_rwy_end_out = on_runway ? td_rwy_id : std::string{};
        const double crab_deg =
            std::abs(chart::heading_diff_deg(truth.heading_true_deg, td_thr.heading_true_deg));

        metrics.touchdowns.push_back(TouchdownRecord{
            t,
            td_kind,
            td_rwy_end_out,
            td_along,
            td_cross,
            sink_fpm,
            crab_deg,
            truth.ias_true_kt,
            truth.groundspeed_kt,
            truth.pitch_deg,
            truth.roll_deg,
        });

        if (on_runway) {
            metrics.landed_on_runway = true;
        }
        const bool is_dead_stick_phase =
            emergency_mode &&
            (pilot_phase == chart::FlightPhase::EFATOForcedLanding ||
             pilot_phase == chart::FlightPhase::EngineOutGlide);

        const double first_third_m = td_rwy.length_m() / 3.0;
        if (metrics.touchdowns.size() == 1 && !is_emergency_off_field && !is_dead_stick_phase) {
            if (td_along < 0.0 || td_along > first_third_m) {
                add_violation(
                    chart::ViolationCode::TOUCHDOWN_ZONE_MISSED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Touchdown at " + fmt_f(td_along, 1) + "m outside first third [0, " +
                        fmt_f(first_third_m, 1) + "]m",
                    td_along,
                    first_third_m);
            }
            if (std::abs(td_cross) >= MAX_TOUCHDOWN_CROSS_M) {
                add_violation(
                    chart::ViolationCode::TOUCHDOWN_CENTERLINE_OFFSET,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Touchdown centerline offset " + fmt_f(std::abs(td_cross), 2) + "m >= " +
                        fmt_f(MAX_TOUCHDOWN_CROSS_M, 1) + "m",
                    std::abs(td_cross),
                    MAX_TOUCHDOWN_CROSS_M);
            }
            if (crab_deg >= MAX_TOUCHDOWN_CRAB_DEG) {
                add_violation(
                    chart::ViolationCode::TOUCHDOWN_CRAB_EXCESSIVE,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Touchdown crab angle " + fmt_f(crab_deg, 2) + " deg >= " +
                        fmt_f(MAX_TOUCHDOWN_CRAB_DEG, 1) + " deg",
                    crab_deg,
                    MAX_TOUCHDOWN_CRAB_DEG);
            }
        }

        double sink_limit = MAX_TOUCHDOWN_SINK_FPM;
        if (is_water_td) {
            sink_limit = 350.0;
        } else if (is_emergency_off_field || is_dead_stick_phase) {
            sink_limit = 380.0;
        }
        if (sink_fpm >= sink_limit) {
            add_violation(
                chart::ViolationCode::HARD_LANDING,
                chart::ViolationSeverity::FAIL,
                t,
                "Touchdown sink rate " + fmt_f(sink_fpm, 1) + " fpm >= " + fmt_f(sink_limit, 0) + " fpm",
                sink_fpm,
                sink_limit);
        }
        const double imb = std::abs(truth.fuel_left_gal - truth.fuel_right_gal);
        if (!allow_fuel_imbalance && !emergency_mode && imb > 7.0) {
            add_violation(
                chart::ViolationCode::FUEL_IMBALANCE_EXCESSIVE,
                chart::ViolationSeverity::WARNING,
                t,
                "Excessive wing tank fuel imbalance at touchdown (" + fmt_f(imb, 1) + " gal > 7.0 gal)",
                imb,
                7.0);
        }
    }

    // Rollout runway containment & exit tracking
    if (metrics.landed_on_runway && truth.weight_on_wheels) {
        if (!metrics.exited_runway && pilot_phase != chart::FlightPhase::TaxiToParking &&
            pilot_phase != chart::FlightPhase::ShutdownAndSecure) {
            metrics.max_rollout_cross_m = std::max(metrics.max_rollout_cross_m, std::abs(cross_m));
            if (std::abs(cross_m) > runway_.width_m() * 0.5 + 1.0) {
                add_violation(
                    chart::ViolationCode::RUNWAY_EXCURSION,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Lateral runway excursion during rollout (" + fmt_f(cross_m, 1) + "m)",
                    std::abs(cross_m),
                    runway_.width_m() * 0.5);
            }
        }
        const double exit_clear_m = std::max(28.0, runway_.width_m() * 0.5 + 8.0);
        if (std::abs(cross_m) >= exit_clear_m) {
            metrics.exited_runway = true;
        }
    }

    // 6. Ground Taxi Speed & Centerline Precision Audit
    bool in_taxi_phase =
        (pilot_phase == chart::FlightPhase::TaxiToRunup ||
         pilot_phase == chart::FlightPhase::HoldShort ||
         pilot_phase == chart::FlightPhase::TaxiToParking);
    if (!pilot_phase.has_value() && truth.weight_on_wheels) {
        in_taxi_phase = std::abs(cross_m) > (runway_.width_m() * 0.5 + 3.0);
    }

    if (in_taxi_phase && truth.weight_on_wheels && truth.groundspeed_kt >= 1.2) {
        const double gs = truth.groundspeed_kt;
        const double yaw_dps = std::abs(truth.r_rad_s * chart::RAD_TO_DEG);
        if (yaw_dps > 6.5) {
            turn_sustained_s_ += dt;
        } else {
            turn_sustained_s_ = 0.0;
        }

        if (turn_sustained_s_ >= 0.30) {
            metrics.taxi_max_turn_kt = std::max(metrics.taxi_max_turn_kt, gs);
            if (gs > MAX_TAXI_TURN_KT) {
                add_violation(
                    chart::ViolationCode::TAXI_TURN_OVERSPEED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Taxi turn speed " + fmt_f(gs, 1) + " kt exceeded " +
                        fmt_f(MAX_TAXI_TURN_KT, 1) + " kt",
                    gs,
                    MAX_TAXI_TURN_KT);
            }
        } else {
            metrics.taxi_max_straight_kt = std::max(metrics.taxi_max_straight_kt, gs);
            if (gs > MAX_TAXI_STRAIGHT_KT) {
                add_violation(
                    chart::ViolationCode::TAXI_STRAIGHT_OVERSPEED,
                    chart::ViolationSeverity::FAIL,
                    t,
                    "Taxi straightaway speed " + fmt_f(gs, 1) + " kt exceeded " +
                        fmt_f(MAX_TAXI_STRAIGHT_KT, 1) + " kt",
                    gs,
                    MAX_TAXI_STRAIGHT_KT);
            }
        }

        const chart::Airport& taxi_airport =
            (pilot_phase == chart::FlightPhase::TaxiToParking) ? dest_airport_ : airport_;
        const auto [cl_err_m, nearest_twy_edge] =
            taxi_airport.nearest_taxiway_distance_m(truth.latlon(), chart::RunwayAccess::EXCLUDE);
        ++metrics.taxi_samples;
        taxi_sq_err_sum_ += cl_err_m * cl_err_m;
        metrics.taxi_centerline_rms_m =
            std::sqrt(taxi_sq_err_sum_ / static_cast<double>(metrics.taxi_samples));
        metrics.taxi_centerline_max_m = std::max(metrics.taxi_centerline_max_m, cl_err_m);

        if (atc_ && gs >= 2.0 && nearest_twy_edge && cl_err_m <= 12.0) {
            auto cit = atc_->active_taxi_clearances.find(to_upper(taxi_airport.icao));
            const std::string ename = to_upper(nearest_twy_edge->name);
            const bool is_neutral =
                ename.empty() || ename == "RAMP" || ename.rfind("RWY", 0) == 0;
            if (cit != atc_->active_taxi_clearances.end() && !cit->second.empty() && !is_neutral &&
                std::find(cit->second.begin(), cit->second.end(), ename) == cit->second.end()) {
                const auto occ_twys = atc_->traffic.occupied_taxiways(taxi_airport);
                bool cleared_blocked = false;
                for (const auto& c : cit->second) {
                    if (occ_twys.count(c) != 0u) {
                        cleared_blocked = true;
                        break;
                    }
                }
                if (!cleared_blocked) {
                    taxi_route_dev_s_ += dt;
                    if (taxi_route_dev_s_ > 4.5) {
                        add_violation(
                            chart::ViolationCode::TAXI_ROUTE_DEVIATION,
                            chart::ViolationSeverity::FAIL,
                            t,
                            "Taxied on uncleared taxiway '" + ename + "' for " +
                                fmt_f(taxi_route_dev_s_, 1) + "s",
                            taxi_route_dev_s_,
                            4.5);
                    }
                } else {
                    taxi_route_dev_s_ = 0.0;
                }
            } else {
                taxi_route_dev_s_ = 0.0;
            }
        }
    } else {
        taxi_route_dev_s_ = 0.0;
    }

    // 7. Cruise / Level Pattern Precision Audit
    const bool in_vector_or_avoid =
        (pilot_phase == chart::FlightPhase::RadarVectors ||
         pilot_phase == chart::FlightPhase::TrafficAvoidance ||
         pilot_phase == chart::FlightPhase::ConvectiveStormEscape) ||
        (atc_ != nullptr && atc_->radar_vector_stage != RadarVectorStage::NONE);
    const bool in_convective_or_thermal_turb =
        (truth.env.turbulence_intensity >= 0.45) ||
        (std::abs(truth.env.convective_vertical_fpm) >= 120.0) ||
        (truth.env.nexrad_dbz >= 35.0) ||
        (truth.env.oat_c >= 24.0 && truth.alt_agl_ft < 2800.0) ||
        (truth.env.isa_delta_t_c.value_or(0.0) >= 20.0);
    if (pilot_phase == chart::FlightPhase::CruiseNavigation && !in_vector_or_avoid &&
        !truth.weight_on_wheels && !emergency_mode && metrics.max_airframe_ice_fraction < 0.12) {
        if (!cruise_entered_t_.has_value()) {
            cruise_entered_t_ = t;
        } else if ((t - *cruise_entered_t_) >= 4.0) {
            ++metrics.cruise_samples;
            if (cruise_alt_msl_ft_.has_value()) {
                auto isa_alt_from_inhg = [](double p_inhg) noexcept -> double {
                    const double p_clamp = std::clamp(p_inhg, 2.0, 35.0);
                    return 145442.16 * (1.0 - std::pow(p_clamp / 29.92126, 0.190263));
                };
                const double true_static_inhg = truth.static_pressure_psf / 70.7262;
                const double indicated_baro_ft =
                    isa_alt_from_inhg(true_static_inhg) -
                    isa_alt_from_inhg(static_cast<double>(actuators.kollsman_inhg));
                const double isa_dt = truth.env.isa_delta_t_c.value_or(0.0);
                const double baro_shift_ft = (*cruise_alt_msl_ft_) * (isa_dt / 288.15);
                const double alt_err = std::min({
                    std::abs(truth.alt_msl_ft - *cruise_alt_msl_ft_),
                    std::abs(indicated_baro_ft - *cruise_alt_msl_ft_),
                    std::abs((truth.alt_msl_ft - baro_shift_ft) - *cruise_alt_msl_ft_),
                });
                metrics.cruise_max_alt_err_ft = std::max(metrics.cruise_max_alt_err_ft, alt_err);
                double alt_lim = MAX_CRUISE_ALT_ERR_FT;
                if (in_convective_or_thermal_turb) {
                    alt_lim += 120.0;
                } else if (std::abs(truth.env.orographic_vertical_fpm) >= 80.0) {
                    alt_lim += 100.0;
                }
                if (alt_err > alt_lim) {
                    add_violation(
                        chart::ViolationCode::CRUISE_ALTITUDE_DEVIATION,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Cruise altitude deviation " + fmt_f(alt_err, 1) + " ft > " +
                            fmt_f(alt_lim, 0) + " ft",
                        alt_err,
                        alt_lim);
                }
            }
            if (cruise_ias_kt_.has_value()) {
                const double ias_err = std::abs(truth.ias_true_kt - *cruise_ias_kt_);
                metrics.cruise_max_ias_err_kt = std::max(metrics.cruise_max_ias_err_kt, ias_err);
                const bool va_or_cooling_ias_reduced =
                    (in_convective_or_thermal_turb || truth.cht_f >= 425.0 ||
                     truth.oil_temp_f >= 215.0) &&
                    (truth.ias_true_kt <= *cruise_ias_kt_ + MAX_CRUISE_IAS_ERR_KT);
                if (!va_or_cooling_ias_reduced && ias_err > MAX_CRUISE_IAS_ERR_KT) {
                    add_violation(
                        chart::ViolationCode::CRUISE_AIRSPEED_DEVIATION,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Cruise airspeed deviation " + fmt_f(ias_err, 1) + " kt > " +
                            fmt_f(MAX_CRUISE_IAS_ERR_KT, 0) + " kt",
                        ias_err,
                        MAX_CRUISE_IAS_ERR_KT);
                }
            }
            if (cruise_heading_true_deg_.has_value()) {
                const double hdg_err =
                    std::abs(chart::heading_diff_deg(truth.track_true_deg, *cruise_heading_true_deg_));
                metrics.cruise_max_hdg_err_deg = std::max(metrics.cruise_max_hdg_err_deg, hdg_err);
                if (hdg_err > MAX_CRUISE_HDG_ERR_DEG) {
                    add_violation(
                        chart::ViolationCode::CRUISE_HEADING_DEVIATION,
                        chart::ViolationSeverity::FAIL,
                        t,
                        "Cruise track deviation " + fmt_f(hdg_err, 1) + " deg > " +
                            fmt_f(MAX_CRUISE_HDG_ERR_DEG, 0) + " deg",
                        hdg_err,
                        MAX_CRUISE_HDG_ERR_DEG);
                }
            }
        }
    } else {
        cruise_entered_t_.reset();
    }

    prev_wow_ = truth.weight_on_wheels;
    prev_vs_fpm_ = truth.vertical_speed_fpm;
}

CheckrideReport CheckrideExaminer::snapshot() const {
    int fail_count = 0;
    int warn_count = 0;
    for (const auto& v : violations_) {
        if (v.severity == chart::ViolationSeverity::FAIL) ++fail_count;
        else if (v.severity == chart::ViolationSeverity::WARNING) ++warn_count;
    }
    double score = std::max(0.0, 100.0 - 20.0 * fail_count - 5.0 * warn_count);
    if (!metrics.touchdowns.empty()) {
        const auto& td = metrics.touchdowns[0];
        const double cl_penalty =
            (td.kind != chart::TouchdownKind::RUNWAY) ? 0.0 : std::abs(td.cross_m) * 0.5;
        score = std::max(
            0.0, score - std::max(0.0, (td.sink_rate_fpm - 120.0) / 60.0) - cl_penalty);
    }
    score = std::clamp(score, 0.0, 100.0);
    return CheckrideReport{fail_count == 0, score, violations_, metrics};
}

CheckrideReport CheckrideExaminer::finalize() {
    const double t = metrics.duration_s;

    if (metrics.taxi_samples > 0 && metrics.taxi_centerline_rms_m >= MAX_TAXI_CENTERLINE_RMS_M) {
        add_violation(
            chart::ViolationCode::TAXI_CENTERLINE_DEVIATION,
            chart::ViolationSeverity::FAIL,
            t,
            "Taxi centerline RMS error " + fmt_f(metrics.taxi_centerline_rms_m, 2) + "m >= " +
                fmt_f(MAX_TAXI_CENTERLINE_RMS_M, 1) + "m",
            metrics.taxi_centerline_rms_m,
            MAX_TAXI_CENTERLINE_RMS_M);
    }

    if (last_truth_.has_value() && last_actuators_.has_value()) {
        const auto& lt = *last_truth_;
        const auto& la = *last_actuators_;
        auto nit = dest_airport_.nodes.find(parking_node_id_);
        if (nit != dest_airport_.nodes.end()) {
            const double park_dist_m = chart::distance_m(
                lt.latlon(), chart::LatLon{nit->second.lat_deg, nit->second.lon_deg});
            if (metrics.exited_runway && lt.weight_on_wheels && lt.groundspeed_kt < 0.8 &&
                park_dist_m <= 8.0) {
                metrics.returned_to_parking = true;
            }
        }
        if (!lt.engine_running && lt.rpm < 30.0 && la.magneto_switch == MAG_OFF &&
            la.master_bat == 0u && la.master_alt == 0u && la.avionics_master == 0u) {
            metrics.shutdown_secured = true;
        }
    }

    if (require_high_da_leaning_ && metrics.took_off && high_da_duration_s_ >= 45.0 &&
        !metrics.high_da_mixture_leaned) {
        add_violation(
            chart::ViolationCode::HIGH_DA_MIXTURE_NOT_LEANED,
            chart::ViolationSeverity::FAIL,
            t,
            "Operated " + fmt_f(high_da_duration_s_, 0) + "s above 3,200 ft DA without leaning mixture",
            metrics.min_flight_mixture,
            0.90);
    }

    if (require_gate_to_gate_) {
        if (!metrics.started_cold_and_dark) {
            add_violation(
                chart::ViolationCode::NOT_COLD_AND_DARK,
                chart::ViolationSeverity::FAIL,
                0.0,
                "Mission did not start cold-and-dark");
        }
        if (!(metrics.runup_mag_right_checked && metrics.runup_mag_left_checked &&
              metrics.runup_carb_heat_checked)) {
            add_violation(
                chart::ViolationCode::RUNUP_INCOMPLETE,
                chart::ViolationSeverity::FAIL,
                t,
                "Run-up incomplete before takeoff");
        }
        if (!metrics.took_off) {
            add_violation(
                chart::ViolationCode::NO_TAKEOFF,
                chart::ViolationSeverity::FAIL,
                t,
                "Aircraft never became airborne");
        }
        if (!metrics.landed_on_runway) {
            add_violation(
                chart::ViolationCode::NO_RUNWAY_LANDING,
                chart::ViolationSeverity::FAIL,
                t,
                "Aircraft did not land on target runway");
        } else if (!metrics.carb_heat_used_on_approach) {
            add_violation(
                chart::ViolationCode::CARB_HEAT_NOT_USED_APPROACH,
                chart::ViolationSeverity::FAIL,
                t,
                "Carburetor heat was not applied during approach/descent throttle reduction");
        }
        if (!metrics.exited_runway) {
            add_violation(
                chart::ViolationCode::NO_RUNWAY_EXIT,
                chart::ViolationSeverity::FAIL,
                t,
                "Aircraft did not exit runway");
        }
        if (!metrics.returned_to_parking) {
            add_violation(
                chart::ViolationCode::NOT_RETURNED_TO_PARKING,
                chart::ViolationSeverity::FAIL,
                t,
                "Aircraft did not return to ramp parking");
        }
        if (!metrics.shutdown_secured) {
            add_violation(
                chart::ViolationCode::NOT_SHUTDOWN_SECURED,
                chart::ViolationSeverity::FAIL,
                t,
                "Aircraft was not shut down and secured");
        }
    }

    return snapshot();
}

}  // namespace leftseat::sim
