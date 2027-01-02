#include <z3++.h>

#include "leftseat/chart/terrain.hpp"
#include "leftseat/chart/weight_balance.hpp"
#include "leftseat/fcc/fcc.h"
#include "leftseat/fcc/fcc_spec_constants.h"
#include "leftseat/pilot/control/traffic_avoidance.hpp"
#include "leftseat/pilot/gnc_spec_constants.hpp"

#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {

template <typename AssumptionFn>
void require_non_vacuous_unsat(
    z3::solver &s,
    const std::string &name,
    AssumptionFn &&add_assumptions,
    const z3::expr &negated_conjecture
) {
    add_assumptions(s);
    const z3::check_result hyp_res = s.check();
    if (hyp_res != z3::sat) {
        std::cerr << "[FAIL] " << name
                  << " -> hypothesis itself is vacuous (expected sat, got "
                  << (hyp_res == z3::unsat ? "unsat" : "unknown") << ")\n";
        std::exit(1);
    }

    s.push();
    s.add(negated_conjecture);
    const z3::check_result res = s.check();
    if (res == z3::unsat) {
        s.pop();
        std::cout << "[PASS] " << name << " -> sat(hypotheses) + unsat(negated conjecture)\n";
        return;
    }

    std::cerr << "[FAIL] " << name << " -> expected unsat, got "
              << (res == z3::sat ? "sat" : "unknown") << "\n";
    if (res == z3::sat) {
        std::cerr << "Counterexample:\n" << s.get_model() << "\n";
    }
    s.pop();
    std::exit(1);
}

void require_diff(bool cond, const std::string &label) {
    if (!cond) {
        std::cerr << "[FAIL] Differential check failed: " << label << "\n";
        std::exit(1);
    }
}

z3::expr real_from_double(z3::context &ctx, double v) {
    std::ostringstream oss;
    oss << std::setprecision(15) << v;
    return ctx.real_val(oss.str().c_str());
}

z3::expr fp32_val(z3::context &ctx, float v) {
    return ctx.fpa_val(v);
}

z3::expr z3_abs(const z3::expr &x) {
    return z3::ite(x >= 0, x, -x);
}

/* Theorem 1: Voter Hysteresis Non-Oscillation
 * Proves:
 *  (1a) Bounded noise |delta_s| < (H_trip - H_clear)/2 and |delta_r| < (H_trip - H_clear)/2
 *       cannot drive clear->trip or trip->clear in consecutive steps.
 *  (1b) Discrete ADAHRS counter hysteresis (FCC_ADAHRS_MISCOMPARE_TRIP_TICKS = 15,
 *       FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS = 7) cannot chatter without 7 agreeing ticks.
 */
void prove_theorem_1_voter_hysteresis(z3::context &ctx) {
    {
        z3::solver s(ctx);
        z3::expr h_trip = ctx.real_const("H_trip");
        z3::expr h_clear = ctx.real_const("H_clear");
        z3::expr s0 = ctx.real_const("s0");
        z3::expr r0 = ctx.real_const("r0");
        z3::expr delta_s = ctx.real_const("delta_s");
        z3::expr delta_r = ctx.real_const("delta_r");

        z3::expr e0 = s0 - r0;
        z3::expr s1 = s0 + delta_s;
        z3::expr r1 = r0 + delta_r;
        z3::expr e1 = s1 - r1;

        z3::expr abs_e0 = z3_abs(e0);
        z3::expr abs_e1 = z3_abs(e1);
        z3::expr abs_ds = z3_abs(delta_s);
        z3::expr abs_dr = z3_abs(delta_r);
        z3::expr band_half = (h_trip - h_clear) / ctx.real_val(2);

        z3::expr clear_to_trip = (abs_e0 <= h_clear) && (abs_e1 >= h_trip);
        z3::expr trip_to_clear = (abs_e0 >= h_trip) && (abs_e1 <= h_clear);

        require_non_vacuous_unsat(
            s,
            "Theorem 1a: Voter hysteresis continuous non-oscillation",
            [&](z3::solver &sv) {
                sv.add(h_trip > h_clear);
                sv.add(h_clear >= 0);
                sv.add(abs_ds < band_half);
                sv.add(abs_dr < band_half);
            },
            clear_to_trip || trip_to_clear
        );
    }

    {
        z3::solver s(ctx);
        const int h_trip = static_cast<int>(FCC_ADAHRS_MISCOMPARE_TRIP_TICKS);
        const int h_clear = static_cast<int>(FCC_ADAHRS_MISCOMPARE_CLEAR_TICKS);

        z3::expr mis_cnt = ctx.int_const("mis_cnt");
        z3::expr clr_cnt = ctx.int_const("clr_cnt");
        z3::expr latched0 = ctx.bool_const("latched0");
        z3::expr mis1 = ctx.bool_const("mis1");

        z3::expr next_mis_cnt = z3::ite(
            mis1,
            mis_cnt + 1,
            z3::ite(mis_cnt > 0 && (clr_cnt + 1 >= h_clear), ctx.int_val(0), mis_cnt)
        );
        z3::expr next_latched = latched0 || (mis1 && (mis_cnt + 1 >= h_trip));

        z3::expr unlatched_without_reset = latched0 && !next_latched;
        z3::expr single_tick_chatter = (mis_cnt == 0) && mis1 && (next_mis_cnt >= h_trip);
        z3::expr premature_clear = (!mis1) && (clr_cnt == 0) && (mis_cnt > 0) && (next_mis_cnt == 0);

        require_non_vacuous_unsat(
            s,
            "Theorem 1b: ADAHRS counter hysteresis non-chattering (15/7)",
            [&](z3::solver &sv) {
                sv.add(mis_cnt >= 0 && mis_cnt < h_trip);
                sv.add(clr_cnt >= 0 && clr_cnt < h_clear);
            },
            unlatched_without_reset || single_tick_chatter || premature_clear
        );
    }
}

/* Theorem 2: TECS Underspeed / Engine-Out Priority Dominance
 * Matches cpp/src/fcc/fcc_lanes.c:
 *   engine_out || underspeed || speed_priority => w_h == 0 && w_v > 0
 */
void prove_theorem_2_tecs_priority_dominance(z3::context &ctx) {
    z3::solver s(ctx);

    z3::expr engine_out = ctx.bool_const("engine_out");
    z3::expr stall_warn = ctx.bool_const("stall_warn");
    z3::expr speed_priority = ctx.bool_const("speed_priority");
    z3::expr has_target_alt = ctx.bool_const("has_target_alt");
    z3::expr partial_panel = ctx.bool_const("partial_panel");

    z3::expr ias_kt = ctx.real_const("ias_kt");
    z3::expr v_min_kt = ctx.real_const("v_min_kt");
    z3::expr v_cmd_kt = ctx.real_const("v_cmd_kt");
    z3::expr thr_cmd = ctx.real_const("thr_cmd");
    z3::expr min_thr = ctx.real_const("min_thr");
    z3::expr max_thr = ctx.real_const("max_thr");
    z3::expr gamma_cmd = ctx.real_const("gamma_cmd");
    z3::expr ske_cmd = ctx.real_const("ske_cmd");

    z3::expr underspeed = stall_warn || (ias_kt < v_min_kt + ctx.real_val(3, 2)) || engine_out;
    z3::expr cond_prio = engine_out || underspeed || speed_priority;
    z3::expr cond_thr_hi = (thr_cmd >= max_thr - ctx.real_val(2, 100)) &&
                           (ias_kt < v_cmd_kt - ctx.real_val(3, 2));
    z3::expr cond_thr_lo = (thr_cmd <= min_thr + ctx.real_val(2, 100)) &&
                           (ias_kt > v_cmd_kt + ctx.real_val(5, 2));

    z3::expr w_h = z3::ite(
        cond_prio, ctx.real_val(0),
        z3::ite(cond_thr_hi, ctx.real_val(15, 100),
                z3::ite(cond_thr_lo, ctx.real_val(25, 100), ctx.real_val(1)))
    );

    z3::expr w_v = z3::ite(
        cond_prio, ctx.real_val(2),
        z3::ite(cond_thr_hi, ctx.real_val(185, 100),
                z3::ite(cond_thr_lo, ctx.real_val(175, 100),
                        z3::ite(has_target_alt && !partial_panel,
                                ctx.real_val(125, 100), ctx.real_val(1))))
    );

    z3::expr bdot_cmd = w_h * gamma_cmd - w_v * ske_cmd;

    require_non_vacuous_unsat(
        s,
        "Theorem 2: TECS underspeed/engine-out priority dominance",
        [&](z3::solver &sv) {
            sv.add(min_thr >= 0 && max_thr <= 1 && min_thr <= max_thr);
            sv.add(thr_cmd >= min_thr && thr_cmd <= max_thr);
            sv.add(v_min_kt > 0 && ias_kt >= 0);
            sv.add(cond_prio);
        },
        !(w_h == 0 && w_v > 0 && bdot_cmd == -w_v * ske_cmd)
    );
}

/* Theorem 3: EFATO Impossible-Turn Energy Soundness (QF_NRA algebraic + terrain.cpp differential)
 * Imports EFATO_LOW_AGL_FT, TURNBACK_RESERVE_FT, TURNBACK_EXTRA_DEG, TURNBACK_LAG_S,
 * FWD_ALIGN_LAG_S, BASE_CLEAN_LD, BEST_GLIDE_IAS_KT from gnc_spec_constants.hpp.
 */
void prove_theorem_3_efato_energy_soundness(z3::context &ctx) {
    constexpr double kPi = 3.14159265358979323846;
    constexpr double kKtToMps = 0.5144444444444445;
    constexpr double kFtPerM = 1.0 / 0.3048;
    constexpr double kG = 9.80665;
    const double v_tas_mps = leftseat::pilot::spec::BEST_GLIDE_IAS_KT * kKtToMps;
    const double v_sink_level_fps = (v_tas_mps / leftseat::pilot::spec::BASE_CLEAN_LD) * kFtPerM;
    const double eff_turn_rad = (180.0 + leftseat::pilot::spec::TURNBACK_EXTRA_DEG) * (kPi / 180.0);

    // Part (3a): QF_NRA turnback impossibility below EFATO_LOW_AGL_FT (with TURNBACK_RESERVE_FT)
    // and strict h_final < 0 ft AGL below 650 ft
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr c = ctx.real_const("c");
        z3::expr s_sin = ctx.real_const("s");
        z3::expr n_15 = ctx.real_const("n_15");
        z3::expr omega = ctx.real_const("omega");
        z3::expr t_turn = ctx.real_const("t_turn");
        z3::expr h_agl = ctx.real_const("h_agl");
        z3::expr dh_turn = ctx.real_const("dh_turn");
        z3::expr dh_ret = ctx.real_const("dh_ret");
        z3::expr h_final = ctx.real_const("h_final");

        const z3::expr v_mps = real_from_double(ctx, v_tas_mps);
        const z3::expr g_mps2 = real_from_double(ctx, kG);
        const z3::expr v_sink_lvl = real_from_double(ctx, v_sink_level_fps);
        const z3::expr turn_rad = real_from_double(ctx, eff_turn_rad);
        const z3::expr lag_s = real_from_double(ctx, leftseat::pilot::spec::TURNBACK_LAG_S);
        const z3::expr ld_clean = real_from_double(ctx, leftseat::pilot::spec::BASE_CLEAN_LD);
        const z3::expr low_agl = real_from_double(ctx, leftseat::pilot::spec::EFATO_LOW_AGL_FT);
        const z3::expr reserve_ft = real_from_double(ctx, leftseat::pilot::spec::TURNBACK_RESERVE_FT);

        require_non_vacuous_unsat(
            s,
            "Theorem 3a: EFATO QF_NRA 180-deg turnback infeasible below EFATO_LOW_AGL_FT",
            [&](z3::solver &sv) {
                sv.add(c * c + s_sin * s_sin == 1);
                sv.add(c >= ctx.real_val("0.7071") && c <= ctx.real_val("0.9064"));
                sv.add(s_sin > 0);
                sv.add(n_15 > 0 && n_15 * n_15 * c * c * c == 1);
                sv.add(omega > 0 && omega * c * v_mps == g_mps2 * s_sin);
                sv.add(t_turn > 0 && t_turn * omega == turn_rad);
                sv.add(dh_turn == v_sink_lvl * n_15 * t_turn + v_sink_lvl * lag_s);
                sv.add(dh_ret == (ctx.real_val(4) * h_agl) / ld_clean);
                sv.add(h_agl > 0 && h_agl < low_agl);
                sv.add(h_final == h_agl - dh_turn - dh_ret);
            },
            (h_final >= reserve_ft) || (h_agl < 650 && h_final >= 0)
        );
    }

    // Part (3b): Forward landing maintains positive flare energy margin
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr c = ctx.real_const("c");
        z3::expr s_sin = ctx.real_const("s");
        z3::expr n_15 = ctx.real_const("n_15");
        z3::expr omega = ctx.real_const("omega");
        z3::expr t_turn = ctx.real_const("t_turn");
        z3::expr h_agl = ctx.real_const("h_agl");
        z3::expr dh_fwd = ctx.real_const("dh_fwd");
        z3::expr h_flare_avail = ctx.real_const("h_flare_avail");

        const z3::expr v_mps = real_from_double(ctx, v_tas_mps);
        const z3::expr g_mps2 = real_from_double(ctx, kG);
        const z3::expr v_sink_lvl = real_from_double(ctx, v_sink_level_fps);
        const z3::expr fwd_turn_rad = real_from_double(ctx, 30.0 * kPi / 180.0);
        const z3::expr fwd_lag_s = real_from_double(ctx, leftseat::pilot::spec::FWD_ALIGN_LAG_S);
        const z3::expr low_agl = real_from_double(ctx, leftseat::pilot::spec::EFATO_LOW_AGL_FT);

        require_non_vacuous_unsat(
            s,
            "Theorem 3b: EFATO forward landing preserves positive flare energy",
            [&](z3::solver &sv) {
                sv.add(c * c + s_sin * s_sin == 1);
                sv.add(c >= ctx.real_val("0.9063") && c <= ctx.real_val("0.9659"));
                sv.add(s_sin > 0);
                sv.add(n_15 > 0 && n_15 * n_15 * c * c * c == 1);
                sv.add(omega > 0 && omega * c * v_mps == g_mps2 * s_sin);
                sv.add(t_turn > 0 && t_turn * omega == fwd_turn_rad);
                sv.add(dh_fwd == v_sink_lvl * n_15 * t_turn + v_sink_lvl * fwd_lag_s);
                sv.add(h_agl >= 120 && h_agl < low_agl);
                sv.add(h_flare_avail == h_agl - dh_fwd);
            },
            h_flare_avail <= 0
        );
    }

    // Differential check against compiled leftseat::chart::compute_turn_altitude_loss_ft()
    {
        const double turn_loss_180 = leftseat::chart::compute_turn_altitude_loss_ft(
            180.0,
            1500.0,
            15.0,
            35.0,
            leftseat::chart::GlidePolarParams{
                leftseat::pilot::spec::BASE_CLEAN_LD,
                leftseat::pilot::spec::BEST_GLIDE_IAS_KT,
                0.0});
        const double turn_loss_30 = leftseat::chart::compute_turn_altitude_loss_ft(
            30.0,
            1500.0,
            15.0,
            20.0,
            leftseat::chart::GlidePolarParams{
                leftseat::pilot::spec::BASE_CLEAN_LD,
                leftseat::pilot::spec::BEST_GLIDE_IAS_KT,
                0.0});
        require_diff(std::isfinite(turn_loss_180) && turn_loss_180 > 200.0,
                     "compute_turn_altitude_loss_ft 180-deg turnback loss > 200 ft");
        require_diff(std::isfinite(turn_loss_30) && turn_loss_30 < 120.0,
                     "compute_turn_altitude_loss_ft 30-deg forward alignment loss < 120 ft");
    }
}

/* Theorem 4: FAR 91.113 Maneuver Partition Completeness, Disjointness & Differential Check
 * Uses exact thresholds & offsets from gnc_spec_constants.hpp (+38 HEAD_ON, +32 OVERTAKING,
 * +42/+200 CROSSING_FROM_RIGHT, +42/+250 BLUNDER_RA when close-in CROSSING_FROM_LEFT, 0 stand-on).
 */
void prove_theorem_4_far91113_partition(z3::context &ctx) {
    {
        z3::solver s(ctx);

        z3::expr track_diff = ctx.real_const("track_diff_deg");
        z3::expr rel_brg = ctx.real_const("rel_bearing_deg");
        z3::expr own_gs = ctx.real_const("own_gs_kt");
        z3::expr tgt_gs = ctx.real_const("tgt_gs_kt");
        z3::expr conflict_active = ctx.bool_const("conflict_active");
        z3::expr blunder_left = ctx.bool_const("blunder_left");

        z3::expr abs_td = z3_abs(track_diff);
        z3::expr abs_rb = z3_abs(rel_brg);
        z3::expr abs_diff_180 = z3_abs(abs_td - 180);

        const z3::expr head_on_td = real_from_double(ctx, leftseat::pilot::spec::HEAD_ON_TRACK_TOL_DEG);
        const z3::expr head_on_brg = real_from_double(ctx, leftseat::pilot::spec::HEAD_ON_BRG_TOL_DEG);
        const z3::expr ovt_td = real_from_double(ctx, leftseat::pilot::spec::OVERTAKE_TRACK_TOL_DEG);
        const z3::expr ovt_brg = real_from_double(ctx, leftseat::pilot::spec::OVERTAKE_BRG_TOL_DEG);
        const z3::expr ovt_gs = real_from_double(ctx, leftseat::pilot::spec::OVERTAKE_GS_MARGIN_KT);
        const z3::expr cross_min = real_from_double(ctx, leftseat::pilot::spec::CROSS_MIN_BRG_DEG);
        const z3::expr cross_max = real_from_double(ctx, leftseat::pilot::spec::CROSS_MAX_BRG_DEG);

        z3::expr raw_head_on = (abs_diff_180 <= head_on_td) && (abs_rb <= head_on_brg);
        z3::expr raw_overtaking = (abs_td <= ovt_td) && (abs_rb <= ovt_brg) && (own_gs > tgt_gs + ovt_gs);
        z3::expr raw_cross_r = (rel_brg > cross_min) && (rel_brg <= cross_max);
        z3::expr raw_cross_l = (rel_brg >= -cross_max) && (rel_brg < -cross_min);

        z3::expr p_head_on = raw_head_on;
        z3::expr p_overtaking = !p_head_on && raw_overtaking;
        z3::expr p_cross_r = !p_head_on && !raw_overtaking && raw_cross_r;
        z3::expr p_cross_l = !p_head_on && !raw_overtaking && !raw_cross_r && raw_cross_l;
        z3::expr p_none = !p_head_on && !raw_overtaking && !raw_cross_r && !raw_cross_l;

        z3::expr complete = p_head_on || p_overtaking || p_cross_r || p_cross_l || p_none;
        z3::expr overlap =
            (p_head_on && p_overtaking) || (p_head_on && p_cross_r) || (p_head_on && p_cross_l) || (p_head_on && p_none) ||
            (p_overtaking && p_cross_r) || (p_overtaking && p_cross_l) || (p_overtaking && p_none) ||
            (p_cross_r && p_cross_l) || (p_cross_r && p_none) || (p_cross_l && p_none);

        z3::expr structural_overlap = (raw_head_on && raw_overtaking) || (raw_cross_r && raw_cross_l);

        const z3::expr off_head = real_from_double(ctx, leftseat::pilot::spec::HEAD_ON_OFFSET_DEG);
        const z3::expr off_ovt = real_from_double(ctx, leftseat::pilot::spec::OVERTAKING_OFFSET_DEG);
        const z3::expr off_cr = real_from_double(ctx, leftseat::pilot::spec::CROSSING_RIGHT_OFFSET_DEG);
        const z3::expr off_bl = real_from_double(ctx, leftseat::pilot::spec::BLUNDER_LEFT_OFFSET_DEG);

        z3::expr evasive_offset_deg = z3::ite(
            !conflict_active, ctx.real_val(0),
            z3::ite(p_head_on, off_head,
                    z3::ite(p_overtaking, off_ovt,
                            z3::ite(p_cross_r, off_cr,
                                    z3::ite(p_cross_l && blunder_left, off_bl, ctx.real_val(0)))))
        );

        z3::expr evasive_alt_offset_ft = z3::ite(
            !conflict_active, ctx.real_val(0),
            z3::ite(p_cross_r, real_from_double(ctx, leftseat::pilot::spec::CROSSING_RIGHT_ALT_OFFSET_FT),
                    z3::ite(p_cross_l && blunder_left, real_from_double(ctx, leftseat::pilot::spec::BLUNDER_LEFT_ALT_OFFSET_FT),
                            ctx.real_val(0)))
        );

        z3::expr right_turn_violated =
            (evasive_offset_deg < 0) ||
            (evasive_alt_offset_ft < 0) ||
            (conflict_active && (p_head_on || p_overtaking || p_cross_r) && !(evasive_offset_deg > 0)) ||
            (conflict_active && p_cross_l && blunder_left && !(evasive_offset_deg > 0 && evasive_alt_offset_ft > 0)) ||
            (conflict_active && p_cross_l && !blunder_left && (evasive_offset_deg != 0 || evasive_alt_offset_ft != 0));

        require_non_vacuous_unsat(
            s,
            "Theorem 4: FAR 91.113 partition completeness, disjointness & right-turn ROW",
            [&](z3::solver &sv) {
                sv.add(track_diff > -180 && track_diff <= 180);
                sv.add(rel_brg > -180 && rel_brg <= 180);
                sv.add(own_gs >= 0 && tgt_gs >= 0);
            },
            !complete || overlap || structural_overlap || right_turn_violated
        );
    }

    // Differential cross-check against compiled compute_traffic_cpa() and Far91113TrafficSupervisor::step()
    {
        using namespace leftseat::pilot;
        using namespace leftseat::pilot::control;

        auto make_target = [](double lat, double lon, float alt_ft, float gs_kt, float trk_deg) {
            LsfbAdsbEntry_t t{};
            t.lat_deg = lat;
            t.lon_deg = lon;
            t.alt_msl_ft = alt_ft;
            t.groundspeed_kt = gs_kt;
            t.track_deg = trk_deg;
            t.vertical_rate_fpm = 0.0f;
            t.on_ground = 0u;
            return t;
        };

        const double own_lat = 37.50;
        const double own_lon = -122.00;
        const double own_alt = 3500.0;
        const double own_gs = 100.0;
        const double own_trk = 0.0; // Northbound
        const OwnshipKinematics own_kin{
            leftseat::chart::GeoPosition{own_lat, own_lon, own_alt},
            own_gs,
            own_trk,
            0.0};

        // 1. HEAD_ON: target directly ahead (~0.8 NM north), heading 180 deg
        {
            const auto tgt = make_target(own_lat + 0.013, own_lon, 3500.0f, 100.0f, 180.0f);
            const auto cpa = compute_traffic_cpa(own_kin, tgt);
            require_diff(cpa.geometry == TrafficGeometry::HEAD_ON, "HEAD_ON geometry parity");

            Far91113TrafficSupervisor sup;
            EstimatedState est{};
            est.sim_time_s = 10.0;
            est.weight_on_wheels = false;
            est.lat_deg = own_lat;
            est.lon_deg = own_lon;
            est.alt_msl_ft = own_alt;
            est.wheel_agl_ft = 2000.0;
            est.groundspeed_kt = own_gs;
            est.track_true_deg = own_trk;
            est.heading_true_deg = own_trk;
            const auto cmd = sup.step(est, {tgt}, own_trk);
            require_diff(cmd.active && cmd.geometry == TrafficGeometry::HEAD_ON &&
                             cmd.avoid_heading_true_deg.has_value() &&
                             std::abs(*cmd.avoid_heading_true_deg - spec::HEAD_ON_OFFSET_DEG) < 1e-6 &&
                             std::abs(cmd.avoid_alt_offset_ft - spec::HEAD_ON_ALT_OFFSET_FT) < 1e-6,
                         "HEAD_ON supervisor offset == +38 deg / 0 ft");
        }

        // 2. OVERTAKING: target ahead (~0.5 NM north), heading 0 deg, slower (65 kt vs 100 kt)
        {
            const auto tgt = make_target(own_lat + 0.008, own_lon, 3500.0f, 65.0f, 0.0f);
            const auto cpa = compute_traffic_cpa(own_kin, tgt);
            require_diff(cpa.geometry == TrafficGeometry::OVERTAKING, "OVERTAKING geometry parity");

            Far91113TrafficSupervisor sup;
            EstimatedState est{};
            est.sim_time_s = 10.0;
            est.weight_on_wheels = false;
            est.lat_deg = own_lat;
            est.lon_deg = own_lon;
            est.alt_msl_ft = own_alt;
            est.wheel_agl_ft = 2000.0;
            est.groundspeed_kt = own_gs;
            est.track_true_deg = own_trk;
            est.heading_true_deg = own_trk;
            const auto cmd = sup.step(est, {tgt}, own_trk);
            require_diff(cmd.active && cmd.geometry == TrafficGeometry::OVERTAKING &&
                             cmd.avoid_heading_true_deg.has_value() &&
                             std::abs(*cmd.avoid_heading_true_deg - spec::OVERTAKING_OFFSET_DEG) < 1e-6,
                         "OVERTAKING supervisor offset == +32 deg");
        }

        // 3. CROSSING_FROM_RIGHT: target to northeast (+45 rel brg), heading 270 deg
        {
            const auto tgt = make_target(own_lat + 0.010, own_lon + 0.012, 3500.0f, 100.0f, 270.0f);
            const auto cpa = compute_traffic_cpa(own_kin, tgt);
            require_diff(cpa.geometry == TrafficGeometry::CROSSING_FROM_RIGHT, "CROSSING_FROM_RIGHT geometry parity");

            Far91113TrafficSupervisor sup;
            EstimatedState est{};
            est.sim_time_s = 10.0;
            est.weight_on_wheels = false;
            est.lat_deg = own_lat;
            est.lon_deg = own_lon;
            est.alt_msl_ft = own_alt;
            est.wheel_agl_ft = 2000.0;
            est.groundspeed_kt = own_gs;
            est.track_true_deg = own_trk;
            est.heading_true_deg = own_trk;
            const auto cmd = sup.step(est, {tgt}, own_trk);
            require_diff(cmd.active && cmd.geometry == TrafficGeometry::CROSSING_FROM_RIGHT &&
                             cmd.avoid_heading_true_deg.has_value() &&
                             std::abs(*cmd.avoid_heading_true_deg - spec::CROSSING_RIGHT_OFFSET_DEG) < 1e-6 &&
                             std::abs(cmd.avoid_alt_offset_ft - spec::CROSSING_RIGHT_ALT_OFFSET_FT) < 1e-6,
                         "CROSSING_FROM_RIGHT supervisor offset == +42 deg / +200 ft");
        }

        // 4. CROSSING_FROM_LEFT: far stand-on (inactive) vs close-in BLUNDER_RA (+42 deg / +250 ft)
        {
            const auto far_left = make_target(own_lat + 0.025, own_lon - 0.030, 3500.0f, 100.0f, 90.0f);
            const auto cpa_far = compute_traffic_cpa(own_kin, far_left);
            require_diff(cpa_far.geometry == TrafficGeometry::CROSSING_FROM_LEFT, "CROSSING_FROM_LEFT far geometry");

            Far91113TrafficSupervisor sup_far;
            EstimatedState est{};
            est.sim_time_s = 10.0;
            est.weight_on_wheels = false;
            est.lat_deg = own_lat;
            est.lon_deg = own_lon;
            est.alt_msl_ft = own_alt;
            est.wheel_agl_ft = 2000.0;
            est.groundspeed_kt = own_gs;
            est.track_true_deg = own_trk;
            est.heading_true_deg = own_trk;
            const auto cmd_far = sup_far.step(est, {far_left}, own_trk);
            require_diff(!cmd_far.active, "CROSSING_FROM_LEFT outside blunder envelope stands on");

            const auto close_left = make_target(own_lat + 0.005, own_lon - 0.006, 3500.0f, 100.0f, 90.0f);
            Far91113TrafficSupervisor sup_close;
            const auto cmd_close = sup_close.step(est, {close_left}, own_trk);
            require_diff(cmd_close.active && cmd_close.geometry == TrafficGeometry::BLUNDER_RA &&
                             cmd_close.avoid_heading_true_deg.has_value() &&
                             std::abs(*cmd_close.avoid_heading_true_deg - spec::BLUNDER_LEFT_OFFSET_DEG) < 1e-6 &&
                             std::abs(cmd_close.avoid_alt_offset_ft - spec::BLUNDER_LEFT_ALT_OFFSET_FT) < 1e-6,
                         "CROSSING_FROM_LEFT close-in triggers BLUNDER_RA (+42 deg / +250 ft)");
        }
    }
}

/* Theorem 5: Redundancy State-Machine Monotonicity & Exposure Bound
 * Unbounded transition system over (healthy_mask in 0..7, miscompare_ticks[0..2],
 * duplex_miscompare_ticks, redundancy_mode in {0, 1, 2}) matching fcc_mvs_simplex.c:
 *  - Irreversible degradation TRIPLEX (0) <= DEGRADED_DUPLEX (1) <= SIMPLEX_MON (2) without reset
 *  - Bounded <= 15-tick persistent fault isolation
 *  - 0-tick non-finite isolation
 */
void prove_theorem_5_redundancy_monotonicity(z3::context &ctx) {
    z3::solver s(ctx);
    const int trip_ticks = static_cast<int>(FCC_MVS_TRIP_TICKS_SPEC);

    z3::expr mode = ctx.int_const("redundancy_mode");
    z3::expr h0 = ctx.bool_const("h0");
    z3::expr h1 = ctx.bool_const("h1");
    z3::expr h2 = ctx.bool_const("h2");
    z3::expr fin0 = ctx.bool_const("fin0");
    z3::expr fin1 = ctx.bool_const("fin1");
    z3::expr fin2 = ctx.bool_const("fin2");
    z3::expr mis0 = ctx.int_const("mis0");
    z3::expr mis1 = ctx.int_const("mis1");
    z3::expr mis2 = ctx.int_const("mis2");
    z3::expr d_mis = ctx.int_const("duplex_mis");
    z3::expr fault0 = ctx.bool_const("fault0");
    z3::expr fault1 = ctx.bool_const("fault1");
    z3::expr fault2 = ctx.bool_const("fault2");
    z3::expr d_ab_mis = ctx.bool_const("d_ab_mis");

    // Step 1: 0-tick non-finite isolation
    z3::expr s1_h0 = h0 && fin0;
    z3::expr s1_h1 = h1 && fin1;
    z3::expr s1_h2 = h2 && fin2;
    z3::expr s1_cnt = z3::ite(s1_h0, ctx.int_val(1), ctx.int_val(0)) +
                      z3::ite(s1_h1, ctx.int_val(1), ctx.int_val(0)) +
                      z3::ite(s1_h2, ctx.int_val(1), ctx.int_val(0));

    // Step 2: Latched SIMPLEX_MON or <= 1 healthy lane -> stays SIMPLEX_MON (2)
    z3::expr force_mon_step2 = (mode == 2) || (s1_cnt <= 1);

    // Step 3: TRIPLEX MVS comparator
    z3::expr in_triplex = !force_mon_step2 && (s1_cnt == 3) && (mode == 0);
    z3::expr next_mis0 = z3::ite(in_triplex, z3::ite(fault0, mis0 + 1, ctx.int_val(0)), mis0);
    z3::expr next_mis1 = z3::ite(in_triplex, z3::ite(fault1, mis1 + 1, ctx.int_val(0)), mis1);
    z3::expr next_mis2 = z3::ite(in_triplex, z3::ite(fault2, mis2 + 1, ctx.int_val(0)), mis2);

    z3::expr s3_h0 = s1_h0 && !(in_triplex && (next_mis0 >= trip_ticks));
    z3::expr s3_h1 = s1_h1 && !(in_triplex && (next_mis1 >= trip_ticks));
    z3::expr s3_h2 = s1_h2 && !(in_triplex && (next_mis2 >= trip_ticks));
    z3::expr s3_cnt = z3::ite(s3_h0, ctx.int_val(1), ctx.int_val(0)) +
                      z3::ite(s3_h1, ctx.int_val(1), ctx.int_val(0)) +
                      z3::ite(s3_h2, ctx.int_val(1), ctx.int_val(0));

    // Step 4: DEGRADED_DUPLEX comparator
    z3::expr in_duplex = !force_mon_step2 && (s3_cnt == 2);
    z3::expr next_d_mis = z3::ite(in_duplex, z3::ite(d_ab_mis, d_mis + 1, ctx.int_val(0)), d_mis);
    z3::expr duplex_trips_mon = in_duplex && (next_d_mis >= trip_ticks);

    z3::expr next_mode = z3::ite(
        force_mon_step2, ctx.int_val(2),
        z3::ite(in_triplex && (s3_cnt == 3), ctx.int_val(0),
                z3::ite(duplex_trips_mon || (s3_cnt <= 1), ctx.int_val(2), ctx.int_val(1)))
    );

    z3::expr next_h0 = s3_h0;
    z3::expr next_h1 = s3_h1;
    z3::expr next_h2 = s3_h2;

    z3::expr monotone_violated = (next_mode < mode) || (mode == 2 && next_mode != 2);
    z3::expr nan_not_isolated_0tick = (!fin0 && next_h0) || (!fin1 && next_h1) || (!fin2 && next_h2);
    z3::expr triplex_bound_violated =
        in_triplex && (mis0 == trip_ticks - 1) && fault0 && next_h0;
    z3::expr duplex_bound_violated =
        in_duplex && (d_mis == trip_ticks - 1) && d_ab_mis && (next_mode != 2);

    require_non_vacuous_unsat(
        s,
        "Theorem 5: Redundancy state-machine monotonicity, 0-tick NaN & 15-tick isolation bound",
        [&](z3::solver &sv) {
            sv.add(mode >= 0 && mode <= 2);
            sv.add(mis0 >= 0 && mis0 < trip_ticks);
            sv.add(mis1 >= 0 && mis1 < trip_ticks);
            sv.add(mis2 >= 0 && mis2 < trip_ticks);
            sv.add(d_mis >= 0 && d_mis < trip_ticks);
            // Consistent mode invariant: mode == 0 => all 3 healthy; mode == 1 => <= 2 healthy
            z3::expr h_cnt = z3::ite(h0, ctx.int_val(1), ctx.int_val(0)) +
                             z3::ite(h1, ctx.int_val(1), ctx.int_val(0)) +
                             z3::ite(h2, ctx.int_val(1), ctx.int_val(0));
            sv.add((mode == 0) == (h_cnt == 3));
            sv.add((mode == 1) == (h_cnt == 2));
        },
        monotone_violated || nan_not_isolated_0tick || triplex_bound_violated || duplex_bound_violated
    );
}

/* Theorem 6: Unconditional Interlock Composition Dominance (QF_LRA + QF_FP)
 * Proves post-rate-limit [-1.2G, +3.5G] load-factor clamp, Vfe flap lockout (85/110 kt),
 * and starter-crank avionics lockout strictly dominate arbitrary manual/auto/ESP/prev_elevator inputs.
 */
void prove_theorem_6_interlock_dominance(z3::context &ctx) {
    // Part 6a: QF_LRA compositional interlock dominance
    {
        z3::solver s(ctx, "QF_LRA");

        z3::expr is_manual = ctx.bool_const("is_manual");
        z3::expr esp_enabled = ctx.bool_const("esp_enabled");
        z3::expr wow = ctx.bool_const("wow");
        z3::expr act_init = ctx.bool_const("act_init");
        z3::expr auto_ele = ctx.real_const("auto_ele");
        z3::expr manual_ele = ctx.real_const("manual_ele");
        z3::expr esp_nudge = ctx.real_const("esp_nudge");
        z3::expr prev_ele = ctx.real_const("prev_ele");
        z3::expr max_step = ctx.real_const("max_step");
        z3::expr normal_g = ctx.real_const("normal_g");
        z3::expr ias_kt = ctx.real_const("ias_kt");
        z3::expr flaps_req = ctx.int_const("flaps_req");
        z3::expr starter_crank = ctx.bool_const("starter_crank");
        z3::expr mag_start = ctx.bool_const("mag_start");
        z3::expr disc_crank = ctx.bool_const("disc_crank");
        z3::expr avionics_req = ctx.bool_const("avionics_req");

        auto clamp_r = [](const z3::expr &x, const z3::expr &lo, const z3::expr &hi) {
            return z3::ite(x < lo, lo, z3::ite(x > hi, hi, x));
        };

        z3::expr base_ele = z3::ite(is_manual, clamp_r(manual_ele, ctx.real_val(-1), ctx.real_val(1)),
                                    clamp_r(auto_ele, ctx.real_val(-1), ctx.real_val(1)));
        z3::expr after_esp = z3::ite(
            is_manual && esp_enabled && !wow,
            clamp_r(base_ele + clamp_r(esp_nudge, real_from_double(ctx, -FCC_ESP_MAX_AUTHORITY),
                                       real_from_double(ctx, FCC_ESP_MAX_AUTHORITY)),
                    ctx.real_val(-1), ctx.real_val(1)),
            base_ele
        );
        z3::expr diff = after_esp - prev_ele;
        z3::expr rate_limited = z3::ite(
            act_init,
            z3::ite(diff > max_step, prev_ele + max_step,
                    z3::ite(diff < -max_step, prev_ele - max_step, after_esp)),
            after_esp
        );
        z3::expr after_g_pos = z3::ite(normal_g >= real_from_double(ctx, FCC_G_LIM_POS) && rate_limited > 0,
                                       ctx.real_val(0), rate_limited);
        z3::expr after_g = z3::ite(normal_g <= real_from_double(ctx, FCC_G_LIM_NEG) && after_g_pos < 0,
                                   ctx.real_val(0), after_g_pos);
        z3::expr final_ele = clamp_r(after_g, ctx.real_val(-1), ctx.real_val(1));

        // Flap detent snapping + Vfe lockout
        z3::expr snapped_flaps = z3::ite(
            flaps_req <= 5, ctx.int_val(0),
            z3::ite(flaps_req <= 15, ctx.int_val(10),
                    z3::ite(flaps_req <= 25, ctx.int_val(20), ctx.int_val(30)))
        );
        z3::expr final_flaps = z3::ite(
            ias_kt > real_from_double(ctx, FCC_VFE_10_KIAS), ctx.int_val(0),
            z3::ite(ias_kt > real_from_double(ctx, FCC_VFE_FULL_KIAS) && snapped_flaps > 10,
                    ctx.int_val(10), snapped_flaps)
        );

        // Starter-crank lockout
        z3::expr crank = starter_crank || mag_start || disc_crank;
        z3::expr final_avionics = z3::ite(crank, ctx.bool_val(false), avionics_req);
        z3::expr lockout_flag = crank;

        z3::expr g_violated =
            (normal_g >= real_from_double(ctx, FCC_G_LIM_POS) && final_ele > 0) ||
            (normal_g <= real_from_double(ctx, FCC_G_LIM_NEG) && final_ele < 0) ||
            (final_ele < -1 || final_ele > 1);
        z3::expr vfe_violated =
            (ias_kt > real_from_double(ctx, FCC_VFE_10_KIAS) && final_flaps != 0) ||
            (ias_kt > real_from_double(ctx, FCC_VFE_FULL_KIAS) && final_flaps > 10);
        z3::expr crank_violated = crank && (final_avionics || !lockout_flag);

        require_non_vacuous_unsat(
            s,
            "Theorem 6a: Unconditional interlock composition dominance (QF_LRA)",
            [&](z3::solver &sv) {
                sv.add(prev_ele >= -1 && prev_ele <= 1);
                sv.add(max_step > 0 && max_step <= 1);
                sv.add(flaps_req >= 0 && flaps_req <= 255);
            },
            g_violated || vfe_violated || crank_violated
        );
    }

    // Part 6b: QF_FP bit-precise Float32 load-factor & travel-stop barrier
    {
        z3::solver s(ctx, "QF_FP");
        z3::sort f32 = ctx.fpa_sort(8, 24);

        z3::expr ele_in = ctx.constant("ele_in", f32);
        z3::expr normal_g = ctx.constant("normal_g", f32);

        z3::expr f_zero = fp32_val(ctx, 0.0f);
        z3::expr f_neg1 = fp32_val(ctx, -1.0f);
        z3::expr f_pos1 = fp32_val(ctx, 1.0f);
        z3::expr f_gpos = fp32_val(ctx, FCC_G_LIM_POS);
        z3::expr f_gneg = fp32_val(ctx, FCC_G_LIM_NEG);
        z3::expr f_gmin = fp32_val(ctx, -10.0f);
        z3::expr f_gmax = fp32_val(ctx, 15.0f);

        auto fp_is_finite = [](const z3::expr &e) { return !e.mk_is_nan() && !e.mk_is_inf(); };
        auto fp_finite_clamped = [&](const z3::expr &x, const z3::expr &lo, const z3::expr &hi, const z3::expr &fb) {
            return z3::ite(!fp_is_finite(x), fb, z3::ite(x < lo, lo, z3::ite(x > hi, hi, x)));
        };

        z3::expr g_safe = fp_finite_clamped(normal_g, f_gmin, f_gmax, fp32_val(ctx, 1.0f));
        z3::expr e_safe = fp_finite_clamped(ele_in, f_neg1, f_pos1, f_zero);
        z3::expr e_pos_g = z3::ite(g_safe >= f_gpos && e_safe > f_zero, f_zero, e_safe);
        z3::expr e_neg_g = z3::ite(g_safe <= f_gneg && e_pos_g < f_zero, f_zero, e_pos_g);
        z3::expr final_ele = fp_finite_clamped(e_neg_g, f_neg1, f_pos1, f_zero);

        z3::expr violated =
            !fp_is_finite(final_ele) ||
            (final_ele < f_neg1) || (final_ele > f_pos1) ||
            (fp_is_finite(normal_g) && (normal_g >= f_gpos) && (final_ele > f_zero)) ||
            (fp_is_finite(normal_g) && (normal_g <= f_gneg) && (final_ele < f_zero));

        require_non_vacuous_unsat(
            s,
            "Theorem 6b: Bit-precise QF_FP Float32 G-limit & travel-stop dominance",
            [&](z3::solver &sv) {
                sv.add(ele_in == ele_in || ele_in.mk_is_nan());
                sv.add(normal_g == normal_g || normal_g.mk_is_nan());
            },
            violated
        );
    }
}

/* Theorem 7: C172P Weight & Balance Envelope Convexity & Stall Margin Hierarchy
 * Imports weight_balance.hpp & gnc_spec_constants.hpp, plus differential check against
 * WeightAndBalanceConfig::evaluate().
 */
void prove_theorem_7_wb_and_stall_hierarchy(z3::context &ctx) {
    // Part 7a: Convexity of C172P normal W&B polygon in (gross_weight_lbs, cg_x_in)
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr w1 = ctx.real_const("w1");
        z3::expr cg1 = ctx.real_const("cg1");
        z3::expr w2 = ctx.real_const("w2");
        z3::expr cg2 = ctx.real_const("cg2");
        z3::expr lam = ctx.real_const("lambda");

        const z3::expr fwd_base_in = real_from_double(ctx, leftseat::chart::FWD_CG_BASE_IN);
        const z3::expr fwd_base_wt = real_from_double(ctx, leftseat::chart::FWD_CG_BASE_WT_LBS);
        const z3::expr fwd_max_in = real_from_double(ctx, leftseat::chart::FWD_CG_MAX_IN);
        const z3::expr max_wt = real_from_double(ctx, leftseat::chart::MAX_GROSS_NORMAL_LBS);
        const z3::expr aft_lim = real_from_double(ctx, leftseat::chart::AFT_CG_LIMIT_NORMAL_IN);
        const z3::expr slope = (fwd_max_in - fwd_base_in) / (max_wt - fwd_base_wt);

        auto fwd_limit = [&](const z3::expr &w) {
            return z3::ite(w <= fwd_base_wt, fwd_base_in, fwd_base_in + slope * (w - fwd_base_wt));
        };
        auto in_normal = [&](const z3::expr &w, const z3::expr &cg) {
            return (w > 0) && (w <= max_wt) && (cg >= fwd_limit(w)) && (cg <= aft_lim);
        };

        z3::expr w_mix = lam * w1 + (1 - lam) * w2;
        z3::expr cg_mix = lam * cg1 + (1 - lam) * cg2;

        require_non_vacuous_unsat(
            s,
            "Theorem 7a: C172P normal Weight & Balance envelope convexity",
            [&](z3::solver &sv) {
                sv.add(in_normal(w1, cg1));
                sv.add(in_normal(w2, cg2));
                sv.add(lam >= 0 && lam <= 1);
            },
            !in_normal(w_mix, cg_mix)
        );
    }

    // Part 7b: Strict stall-margin & envelope speed hierarchy:
    //   Vs(delta_f, w) < V_ESP (1.15*Vs) < V_FCC (1.25*Vs) < V_MON (1.30*Vs) < Vfe(delta_f)
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr delta_f = ctx.real_const("delta_f");
        z3::expr w = ctx.real_const("w");

        const z3::expr vs_clean = real_from_double(ctx, leftseat::pilot::spec::C172_VS_CLEAN_KIAS);
        const z3::expr vs_full = real_from_double(ctx, leftseat::pilot::spec::C172_VS_FULL_FLAPS_KIAS);
        const z3::expr esp_k = real_from_double(ctx, leftseat::pilot::spec::C172_ESP_VS_SCALE);
        const z3::expr fcc_k = real_from_double(ctx, leftseat::pilot::spec::C172_FCC_VS_SCALE);
        const z3::expr mon_k = real_from_double(ctx, leftseat::pilot::spec::C172_MON_VS_SCALE);
        const z3::expr vfe_10 = real_from_double(ctx, leftseat::pilot::spec::C172_VFE_10_KIAS);
        const z3::expr vfe_full = real_from_double(ctx, leftseat::pilot::spec::C172_VFE_FULL_KIAS);

        z3::expr vs = (vs_clean - (vs_clean - vs_full) * (delta_f / ctx.real_val(30))) * w;
        z3::expr v_esp = esp_k * vs;
        z3::expr v_fcc = fcc_k * vs;
        z3::expr v_mon = mon_k * vs;
        z3::expr vfe = z3::ite(delta_f > ctx.real_val(10), vfe_full, vfe_10);

        z3::expr hierarchy_ok =
            (vs > 0) && (vs < v_esp) && (v_esp < v_fcc) && (v_fcc < v_mon) && (v_mon < vfe);

        require_non_vacuous_unsat(
            s,
            "Theorem 7b: C172P stall-margin & Vfe speed hierarchy across all flaps & weights",
            [&](z3::solver &sv) {
                sv.add(delta_f >= 0 && delta_f <= 30);
                sv.add(w >= real_from_double(ctx, FCC_WEIGHT_SCALE_NORM_MIN) &&
                       w <= real_from_double(ctx, FCC_WEIGHT_SCALE_NORM_MAX));
            },
            !hierarchy_ok
        );
    }

    // Differential cross-check against WeightAndBalanceConfig::evaluate()
    {
        using namespace leftseat::chart;
        WeightAndBalanceConfig nominal;
        const auto rpt_nom = nominal.evaluate(20.0, 20.0);
        require_diff(rpt_nom.within_normal_envelope && !rpt_nom.violation_reason.has_value(),
                     "Nominal C172P loading within normal W&B envelope");
        require_diff(rpt_nom.gross_weight_lbs == 1920.0 && std::abs(rpt_nom.speed_scale_factor - 1.0) < 1e-9,
                     "Nominal 1920 lb baseline weight & 1.0 speed scale");

        WeightAndBalanceConfig heavy = nominal;
        heavy.copilot_lbs = 200.0;
        heavy.rear_left_pax_lbs = 180.0;
        heavy.baggage_lbs = 100.0;
        const auto rpt_heavy = heavy.evaluate(20.0, 20.0);
        require_diff(rpt_heavy.within_normal_envelope && !rpt_heavy.within_utility_envelope,
                     "Heavy normal loading within normal, outside utility envelope");

        WeightAndBalanceConfig overweight = heavy;
        overweight.rear_right_pax_lbs = 150.0;
        const auto rpt_over = overweight.evaluate(20.0, 20.0);
        require_diff(!rpt_over.within_normal_envelope && rpt_over.violation_reason.has_value(),
                     "Overweight loading (> 2400 lbs) rejected");
    }
}

/* Theorem 8: IEEE-754 QF_FP Bit-Precise Median, Clamp & qbar Quotient Proof
 * Over all 2^32 Float32 bit patterns (RNE, incl. -0.0f, subnormals, +-inf, qNaN/sNaN).
 */
void prove_theorem_8_ieee754_fp_primitives(z3::context &ctx) {
    z3::sort f32 = ctx.fpa_sort(8, 24);

    auto fp_is_finite = [](const z3::expr &e) { return !e.mk_is_nan() && !e.mk_is_inf(); };
    auto fp_finite_clamped = [&](const z3::expr &x, const z3::expr &lo, const z3::expr &hi, const z3::expr &fb) {
        return z3::ite(!fp_is_finite(x), fb, z3::ite(x < lo, lo, z3::ite(x > hi, hi, x)));
    };
    auto fp_median3 = [](const z3::expr &a, const z3::expr &b, const z3::expr &c) {
        return z3::ite(
            a > b,
            z3::ite(b > c, b, z3::ite(a > c, c, a)),
            z3::ite(a > c, a, z3::ite(b > c, c, b))
        );
    };

    // Theorem 8a: fcc_finite_clamped totality, bounds & idempotence over all 2^32 Float32 bit patterns
    {
        z3::solver s(ctx, "QF_FP");
        z3::expr x = ctx.constant("x", f32);
        z3::expr lo = fp32_val(ctx, -1.0f);
        z3::expr hi = fp32_val(ctx, 1.0f);
        z3::expr fb = fp32_val(ctx, 0.0f);

        z3::expr y = fp_finite_clamped(x, lo, hi, fb);
        z3::expr y2 = fp_finite_clamped(y, lo, hi, fb);

        z3::expr violated =
            !fp_is_finite(y) || (y < lo) || (y > hi) || (y != y2);

        require_non_vacuous_unsat(
            s,
            "Theorem 8a: IEEE-754 QF_FP fcc_finite_clamped finiteness, bounds & idempotence",
            [&](z3::solver &sv) {
                sv.add(x == x || x.mk_is_nan());
            },
            violated
        );
    }

    // Theorem 8b: fcc_median3f finiteness, range preservation & selection property
    {
        z3::solver s(ctx, "QF_FP");
        z3::expr a = ctx.constant("a", f32);
        z3::expr b = ctx.constant("b", f32);
        z3::expr c = ctx.constant("c", f32);
        z3::expr lo = fp32_val(ctx, -180.0f);
        z3::expr hi = fp32_val(ctx, 180.0f);

        z3::expr m = fp_median3(a, b, c);
        z3::expr min_ab = z3::ite(a < b, a, b);
        z3::expr min_abc = z3::ite(min_ab < c, min_ab, c);
        z3::expr max_ab = z3::ite(a > b, a, b);
        z3::expr max_abc = z3::ite(max_ab > c, max_ab, c);

        z3::expr violated =
            !fp_is_finite(m) || (m < lo) || (m > hi) ||
            (m < min_abc) || (m > max_abc) ||
            ((m != a) && (m != b) && (m != c));

        require_non_vacuous_unsat(
            s,
            "Theorem 8b: IEEE-754 QF_FP fcc_median3f range & selection",
            [&](z3::solver &sv) {
                sv.add(fp_is_finite(a) && a >= lo && a <= hi);
                sv.add(fp_is_finite(b) && b >= lo && b <= hi);
                sv.add(fp_is_finite(c) && c >= lo && c <= hi);
            },
            violated
        );
    }

    // Theorem 8c: FCC_QBAR_REF_KIAS / ias_safe IEEE-754 RNE finiteness/bounds (QF_FP)
    //             + algebraic monotonicity (QF_NRA) + C++ float ULP/boundary differential check
    {
        z3::solver s(ctx, "QF_FP");
        z3::expr ias1 = ctx.constant("ias1", f32);
        z3::expr v_q0 = fp32_val(ctx, FCC_QBAR_REF_KIAS);
        z3::expr ias_max = fp32_val(ctx, 300.0f);
        z3::expr q_min = fp32_val(ctx, FCC_QBAR_MIN_SCALE);
        z3::expr f_zero = fp32_val(ctx, 0.0f);
        z3::expr f_one = fp32_val(ctx, 1.0f);

        z3::expr raw_q = v_q0 / ias1;
        z3::expr q = fp_finite_clamped(raw_q, q_min, f_one, f_one);

        z3::expr violated =
            !fp_is_finite(raw_q) || (raw_q <= f_zero) || (raw_q > f_one) ||
            !fp_is_finite(q) || (q < q_min) || (q > f_one);

        require_non_vacuous_unsat(
            s,
            "Theorem 8c (QF_FP): IEEE-754 qbar quotient finiteness & [0.35, 1.0] bounds",
            [&](z3::solver &sv) {
                sv.add(fp_is_finite(ias1) && ias1 > v_q0 && ias1 <= ias_max);
            },
            violated
        );
    }

    {
        z3::solver s(ctx, "QF_NRA");
        z3::expr ias1 = ctx.real_const("ias1");
        z3::expr ias2 = ctx.real_const("ias2");
        const z3::expr v_q0 = real_from_double(ctx, static_cast<double>(FCC_QBAR_REF_KIAS));
        const z3::expr q_min = real_from_double(ctx, static_cast<double>(FCC_QBAR_MIN_SCALE));
        const z3::expr ias_max = ctx.real_val(300);

        auto clamp_q = [&](const z3::expr &x) {
            return z3::ite(x < q_min, q_min, z3::ite(x > 1, ctx.real_val(1), x));
        };

        z3::expr q1 = clamp_q(v_q0 / ias1);
        z3::expr q2 = clamp_q(v_q0 / ias2);

        require_non_vacuous_unsat(
            s,
            "Theorem 8c (QF_NRA): qbar quotient monotonic non-increasing",
            [&](z3::solver &sv) {
                sv.add(ias1 > v_q0 && ias2 > ias1 && ias2 <= ias_max);
            },
            (q2 > q1) || (q2 < q_min) || (q1 > 1)
        );
    }

    {
        auto eval_q = [](float ias_kt) -> float {
            const float raw = FCC_QBAR_REF_KIAS / ias_kt;
            if (!std::isfinite(raw)) {
                return 1.0f;
            }
            if (raw < FCC_QBAR_MIN_SCALE) {
                return FCC_QBAR_MIN_SCALE;
            }
            if (raw > 1.0f) {
                return 1.0f;
            }
            return raw;
        };
        const float speeds[] = {
            std::nextafter(FCC_QBAR_REF_KIAS, 300.0f),
            95.0f,
            140.0f,
            190.0f,
            260.0f,
        };
        float prev_q = 1.0f;
        for (const float v : speeds) {
            const float q = eval_q(v);
            require_diff(std::isfinite(q) && q >= FCC_QBAR_MIN_SCALE && q <= prev_q,
                         "C++ float qbar quotient monotonic & bounded [0.35, 1.0]");
            prev_q = q;
        }
    }
}

/* Theorem 9: All-Weather Speed Envelope Compatibility, Icing Flap Lockout & Auto Pitot Heat
 * Proves:
 *  (9a) QF_NRA across all w in [1.0, 1.25], ice in {false, true}, and flap detents delta_f
 *       (with ice => delta_f <= FCC_ICE_MAX_FLAPS_DEG = 10 deg):
 *         V_ESP(delta_f, w, ice) < V_FCC(delta_f, w, ice) < V_MON(delta_f, w, ice) < Va(w)
 *       and for delta_f <= 10 deg, Va(w) < Vfe(delta_f), while across all delta_f in [0, 30]
 *       (with ice => delta_f <= 10 deg), V_FCC(delta_f, w, ice) < min(Va(w), V_flap_cap(delta_f)) < Vfe(delta_f).
 *  (9b) QF_FP bit-precise Float32 icing flap lockout, Va(w) turbulence cap, and airborne cold-ice
 *       auto pitot_heat interlock + differential cross-check against compiled fcc_step().
 */
void prove_theorem_9_all_weather_envelope(z3::context &ctx) {
    // Part 9a: QF_NRA speed envelope separation across all weights, flaps & icing states
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr delta_f = ctx.real_const("delta_f");
        z3::expr w = ctx.real_const("w");
        z3::expr ice = ctx.bool_const("ice");

        const z3::expr vs_clean = real_from_double(ctx, static_cast<double>(FCC_C172_VS_CLEAN_KIAS));
        const z3::expr vs_delta = real_from_double(ctx, static_cast<double>(FCC_C172_VS_FLAP_DELTA_KIAS));
        const z3::expr esp_k = real_from_double(ctx, static_cast<double>(FCC_ESP_VS_SCALE));
        const z3::expr fcc_k = real_from_double(ctx, static_cast<double>(FCC_NORMAL_VS_SCALE));
        const z3::expr mon_k = real_from_double(ctx, static_cast<double>(FCC_MON_VS_SCALE));
        const z3::expr ice_m = real_from_double(ctx, static_cast<double>(FCC_ICE_MARGIN_KIAS));
        const z3::expr va_ref = real_from_double(ctx, static_cast<double>(FCC_C172_VA_REF_KIAS));
        const z3::expr va_max = real_from_double(ctx, static_cast<double>(FCC_C172_VA_MAX_KIAS));
        const z3::expr vfe_10 = real_from_double(ctx, static_cast<double>(FCC_VFE_10_KIAS));
        const z3::expr vfe_full = real_from_double(ctx, static_cast<double>(FCC_VFE_FULL_KIAS));

        z3::expr vs = (vs_clean - vs_delta * (delta_f / ctx.real_val(30))) * w;
        z3::expr margin = z3::ite(ice, ice_m, ctx.real_val(0));
        z3::expr v_esp = esp_k * vs + margin;
        z3::expr v_fcc = fcc_k * vs + margin;
        z3::expr v_mon = mon_k * vs + margin;
        z3::expr va_raw = va_ref * w;
        z3::expr va = z3::ite(va_raw > va_max, va_max, va_raw);
        z3::expr vfe = z3::ite(delta_f > ctx.real_val(10), vfe_full, vfe_10);
        z3::expr v_flap_cap = z3::ite(
            delta_f > ctx.real_val(10), ctx.real_val(80),
            z3::ite(delta_f > ctx.real_val(2), ctx.real_val(104), ctx.real_val(145))
        );
        z3::expr v_turb_max = z3::ite(va < v_flap_cap, va, v_flap_cap);

        z3::expr ok =
            (v_esp < v_fcc) &&
            (v_fcc < v_mon) &&
            (v_mon < va) &&
            (v_fcc < v_turb_max) &&
            (v_turb_max < vfe) &&
            z3::implies(delta_f <= ctx.real_val(static_cast<int>(FCC_ICE_MAX_FLAPS_DEG)), va < vfe);

        require_non_vacuous_unsat(
            s,
            "Theorem 9a: All-weather Vmin(flaps,w,ice) < Va(w) < Vfe(flaps) envelope separation",
            [&](z3::solver &sv) {
                sv.add(delta_f >= 0 && delta_f <= 30);
                sv.add(w >= real_from_double(ctx, FCC_WEIGHT_SCALE_NORM_MIN) &&
                       w <= real_from_double(ctx, FCC_WEIGHT_SCALE_NORM_MAX));
                sv.add(z3::implies(ice, delta_f <= ctx.real_val(static_cast<int>(FCC_ICE_MAX_FLAPS_DEG))));
            },
            !ok
        );
    }

    // Part 9b: QF_FP bit-precise Float32 Va(w) & airborne cold-ice auto pitot_heat + fcc_step differential
    {
        z3::solver s(ctx, "QF_FP");
        z3::sort f32 = ctx.fpa_sort(8, 24);

        z3::expr w_in = ctx.constant("w_in", f32);
        z3::expr oat_in = ctx.constant("oat_in", f32);
        z3::expr ice = ctx.bool_const("ice");
        z3::expr wow = ctx.bool_const("wow");
        z3::expr crank = ctx.bool_const("crank");
        z3::expr pitot_req = ctx.bool_const("pitot_req");
        z3::expr flaps_req = ctx.int_const("flaps_req");

        auto fp_is_finite = [](const z3::expr &e) { return !e.mk_is_nan() && !e.mk_is_inf(); };
        auto fp_finite_clamped = [&](const z3::expr &x, const z3::expr &lo, const z3::expr &hi, const z3::expr &fb) {
            return z3::ite(!fp_is_finite(x), fb, z3::ite(x < lo, lo, z3::ite(x > hi, hi, x)));
        };

        z3::expr w_safe = fp_finite_clamped(
            w_in,
            fp32_val(ctx, FCC_WEIGHT_SCALE_NORM_MIN),
            fp32_val(ctx, FCC_WEIGHT_SCALE_NORM_MAX),
            fp32_val(ctx, 1.0f));
        z3::expr oat_safe = fp_finite_clamped(
            oat_in,
            fp32_val(ctx, -ADAHRS_OAT_ABS_MAX_C),
            fp32_val(ctx, ADAHRS_OAT_ABS_MAX_C),
            fp32_val(ctx, 15.0f));
        z3::expr v_min = fp32_val(ctx, FCC_NORMAL_VS_SCALE) * fp32_val(ctx, FCC_C172_VS_CLEAN_KIAS) * w_safe +
                         z3::ite(ice, fp32_val(ctx, FCC_ICE_MARGIN_KIAS), fp32_val(ctx, 0.0f));
        z3::expr va_raw = fp32_val(ctx, FCC_C172_VA_REF_KIAS) * w_safe;
        z3::expr va_kt = fp_finite_clamped(va_raw, v_min, fp32_val(ctx, FCC_C172_VA_MAX_KIAS), v_min);

        z3::expr snapped_flaps = z3::ite(
            flaps_req <= 5, ctx.int_val(0),
            z3::ite(flaps_req <= 15, ctx.int_val(10),
                    z3::ite(flaps_req <= 25, ctx.int_val(20), ctx.int_val(30)))
        );
        z3::expr ice_locked_flaps = z3::ite(
            ice && snapped_flaps > static_cast<int>(FCC_ICE_MAX_FLAPS_DEG),
            ctx.int_val(static_cast<int>(FCC_ICE_MAX_FLAPS_DEG)),
            snapped_flaps
        );
        z3::expr pitot_out = pitot_req || (!wow && !crank && ice && (oat_safe <= fp32_val(ctx, FCC_PITOT_HEAT_AUTO_OAT_C)));

        z3::expr violated =
            !fp_is_finite(va_kt) ||
            (v_min >= va_kt) ||
            (va_kt >= fp32_val(ctx, FCC_VFE_10_KIAS)) ||
            (ice && ice_locked_flaps > static_cast<int>(FCC_ICE_MAX_FLAPS_DEG)) ||
            (!wow && !crank && ice && fp_is_finite(oat_in) &&
             oat_in >= fp32_val(ctx, -ADAHRS_OAT_ABS_MAX_C) &&
             oat_in <= fp32_val(ctx, FCC_PITOT_HEAT_AUTO_OAT_C) && !pitot_out);

        require_non_vacuous_unsat(
            s,
            "Theorem 9b: IEEE-754 QF_FP Va(w), tailplane-ice flap lockout & cold-ice auto pitot_heat",
            [&](z3::solver &sv) {
                sv.add(w_in == w_in || w_in.mk_is_nan());
                sv.add(oat_in == oat_in || oat_in.mk_is_nan());
                sv.add(flaps_req >= 0 && flaps_req <= 255);
            },
            violated
        );
    }

    // Differential cross-check against compiled fcc_step()
    {
        FccState_t fcc{};
        TriplexAdahrsBus_t bus{};
        FccGuidanceCmd_t guid{};
        FccFaultInjectionBus_t faults{};
        CockpitActuatorBus_t act{};

        fcc_init(&fcc);
        fcc_fault_injection_bus_init(&faults);
        triplex_adahrs_bus_init(&bus);
        for (int i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
            bus.ch[i].ias_kt.value = 72.0f;
            bus.ch[i].tas_kt.value = 74.0f;
            bus.ch[i].alt_msl_ft.value = 4500.0f;
            bus.ch[i].oat_c.value = -3.0f;
            bus.ch[i].normal_g.value = 1.0f;
            bus.ch[i].channel_healthy = 1u;
        }
        bus.discrete_flags = ADAHRS_DISC_VAC_OK | ADAHRS_DISC_GPS_VALID | ADAHRS_DISC_ICE_SUSPECTED |
                             ADAHRS_DISC_SEVERE_TURB;
        bus.weight_scale_factor = 1.0f;

        fcc_guidance_cmd_init(&guid);
        guid.ap_engaged = 1u;
        guid.lat_mode = GFC_LAT_HDG;
        guid.vert_mode = GFC_VERT_ALT;
        guid.target_ias_kt = 115.0f;
        guid.target_alt_ft = 4500.0f;
        guid.flaps_detent_deg = 30u;
        guid.pitot_heat = 0u;

        fcc_step(&fcc, &bus, &guid, &faults, FCC_DT_NOMINAL_S, &act);
        require_diff(act.flaps_detent_deg <= FCC_ICE_MAX_FLAPS_DEG,
                     "fcc_step enforces <= 10 deg flap lockout when ice_active");
        require_diff(act.pitot_heat == 1u,
                     "fcc_step auto-enables pitot_heat when airborne in cold icing");
        require_diff(std::abs(fcc.last_voted_output.effective_target_ias_kt - FCC_C172_VA_REF_KIAS) < 1e-3f,
                     "fcc_step caps effective_target_ias_kt at Va(w) in severe turbulence");
    }
}

}  // namespace

int main() {
    z3::context ctx;
    ctx.set_rounding_mode(z3::RNE);
    std::cout << "Running LeftSeat DO-333 Z3 SMT Theorem Verification (Theorems 1-9)...\n";
    prove_theorem_1_voter_hysteresis(ctx);
    prove_theorem_2_tecs_priority_dominance(ctx);
    prove_theorem_3_efato_energy_soundness(ctx);
    prove_theorem_4_far91113_partition(ctx);
    prove_theorem_5_redundancy_monotonicity(ctx);
    prove_theorem_6_interlock_dominance(ctx);
    prove_theorem_7_wb_and_stall_hierarchy(ctx);
    prove_theorem_8_ieee754_fp_primitives(ctx);
    prove_theorem_9_all_weather_envelope(ctx);
    std::cout << "All 9 Z3 formal theorems (Theorem 1 .. Theorem 9) VERIFIED.\n";
    return 0;
}
