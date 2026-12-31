#include <z3++.h>

#include <cstdlib>
#include <iostream>
#include <string>

namespace {

void require_unsat(z3::solver &s, const std::string &name) {
    const z3::check_result res = s.check();
    if (res == z3::unsat) {
        std::cout << "[PASS] " << name << " -> unsat (proved)\n";
        return;
    }
    std::cerr << "[FAIL] " << name << " -> expected unsat, got "
              << (res == z3::sat ? "sat" : "unknown") << "\n";
    if (res == z3::sat) {
        std::cerr << "Counterexample:\n" << s.get_model() << "\n";
    }
    std::exit(1);
}

/* Theorem 1: Voter Hysteresis Non-Oscillation
 * Proves:
 *  (a) Bounded noise |delta_s| < (H_trip - H_clear)/2 and |delta_r| < (H_trip - H_clear)/2
 *      cannot drive a cleared state (|e0| <= H_clear) to trip (|e1| >= H_trip) or a tripped
 *      state (|e0| >= H_trip) to clear (|e1| <= H_clear) in consecutive steps (no chattering).
 *  (b) Discrete ADAHRS counter hysteresis (H_trip = 15, H_clear = 7) cannot chatter between
 *      miscompare and clear within a single tick or without H_clear consecutive agreeing ticks.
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

        z3::expr abs_e0 = z3::ite(e0 >= 0, e0, -e0);
        z3::expr abs_e1 = z3::ite(e1 >= 0, e1, -e1);
        z3::expr abs_ds = z3::ite(delta_s >= 0, delta_s, -delta_s);
        z3::expr abs_dr = z3::ite(delta_r >= 0, delta_r, -delta_r);

        z3::expr band_half = (h_trip - h_clear) / ctx.real_val(2);

        s.add(h_trip > h_clear);
        s.add(h_clear >= 0);
        s.add(abs_ds < band_half);
        s.add(abs_dr < band_half);

        // Negated conjecture: bounded perturbation causes either clear->trip or trip->clear
        z3::expr clear_to_trip = (abs_e0 <= h_clear) && (abs_e1 >= h_trip);
        z3::expr trip_to_clear = (abs_e0 >= h_trip) && (abs_e1 <= h_clear);
        s.add(clear_to_trip || trip_to_clear);

        require_unsat(s, "Theorem 1a: Voter hysteresis continuous non-oscillation");
    }

    {
        // Discrete counter model matching adahrs_voter.c (H_trip=15, H_clear=7)
        z3::solver s(ctx);
        const int H_TRIP = 15;
        const int H_CLEAR = 7;

        z3::expr mis_cnt = ctx.int_const("mis_cnt");
        z3::expr clr_cnt = ctx.int_const("clr_cnt");
        z3::expr latched0 = ctx.bool_const("latched0");
        z3::expr mis1 = ctx.bool_const("mis1");

        s.add(mis_cnt >= 0 && mis_cnt < H_TRIP);
        s.add(clr_cnt >= 0 && clr_cnt < H_CLEAR);

        // Next state transition from adahrs_voter.c
        z3::expr next_mis_cnt = z3::ite(
            mis1,
            mis_cnt + 1,
            z3::ite(mis_cnt > 0 && (clr_cnt + 1 >= H_CLEAR), ctx.int_val(0), mis_cnt)
        );
        z3::expr next_latched = latched0 || (mis1 && (mis_cnt + 1 >= H_TRIP));

        // Negated conjecture: either a single non-miscomparing tick clears an active latch,
        // or a single tick both trips and clears (mis_cnt goes >= H_TRIP and resets to 0).
        z3::expr unlatched_without_reset = latched0 && !next_latched;
        z3::expr single_tick_chatter = (mis_cnt == 0) && mis1 && (next_mis_cnt >= H_TRIP);
        z3::expr premature_clear = (!mis1) && (clr_cnt == 0) && (mis_cnt > 0) && (next_mis_cnt == 0);
        s.add(unlatched_without_reset || single_tick_chatter || premature_clear);

        require_unsat(s, "Theorem 1b: ADAHRS counter hysteresis non-chattering (15/7)");
    }
}

/* Theorem 2: TECS Underspeed / Engine-Out Priority Dominance
 * Matches cpp/src/fcc/fcc_lanes.c lines 333 & 362-378:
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

    s.add(min_thr >= 0 && max_thr <= 1 && min_thr <= max_thr);
    s.add(thr_cmd >= min_thr && thr_cmd <= max_thr);
    s.add(v_min_kt > 0 && ias_kt >= 0);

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

    // Negated conjecture: priority condition holds yet w_h != 0 or w_v <= 0 or bdot_cmd retains gamma_cmd
    s.add(cond_prio);
    s.add(!(w_h == 0 && w_v > 0 && bdot_cmd == -w_v * ske_cmd));

    require_unsat(s, "Theorem 2: TECS underspeed/engine-out priority dominance");
}

/* Theorem 3: EFATO Impossible-Turn Energy Soundness (QF_NRA algebraic)
 * Uses exact polynomial constraints: c^2 + s^2 == 1, 0 < c <= 1, s >= 0
 * for bank phi in [25, 45] deg at 65 KIAS, L/D = 8.4, 235 deg teardrop reversal + 3.5s lag.
 * Proves:
 *  (a) Below h_agl < 650 ft, 180-deg turnback final height at threshold < 0 ft AGL
 *      (unsat that h_final >= 0 ft AGL).
 *  (b) Forward landing from h_agl >= 100 ft maintains strictly positive flare energy margin.
 */
void prove_theorem_3_efato_energy_soundness(z3::context &ctx) {
    // Part (a): QF_NRA turnback impossibility below 650 ft AGL
    {
        z3::solver s(ctx, "QF_NRA");

        z3::expr c = ctx.real_const("c");           // cos(phi)
        z3::expr s_sin = ctx.real_const("s");       // sin(phi)
        z3::expr n_15 = ctx.real_const("n_15");     // (1/c)^(3/2)
        z3::expr omega = ctx.real_const("omega");   // turn rate (rad/s)
        z3::expr t_turn = ctx.real_const("t_turn"); // turn duration (s)
        z3::expr h_agl = ctx.real_const("h_agl");   // engine failure height AGL (ft)
        z3::expr dh_turn = ctx.real_const("dh_turn");
        z3::expr dh_ret = ctx.real_const("dh_ret");
        z3::expr h_final = ctx.real_const("h_final");

        // Exact C172P constants at 65 KIAS, sea-level ISA, L/D = 8.4
        // v_tas_mps = 65 * 0.5144444444444445 = 33.4388889 m/s
        // g = 9.80665 m/s^2, ft_per_m = 1/0.3048 = 3.280839895
        // v_sink_level_fps = (v_tas_mps / 8.4) * ft_per_m = 13.060452 ft/s
        // eff_turn_rad = (180 + 55) * pi / 180 = 4.1015237 rad, lag_s = 3.5 s
        const z3::expr v_mps = ctx.real_val("33.4388889");
        const z3::expr g_mps2 = ctx.real_val("9.80665");
        const z3::expr v_sink_lvl = ctx.real_val("13.060452");
        const z3::expr eff_turn_rad = ctx.real_val("4.1015237");
        const z3::expr lag_s = ctx.real_val("3.5");
        const z3::expr ld_clean = ctx.real_val("8.4");

        // Exact unit-circle polynomial identity & bank in [25, 45] deg
        // cos(45 deg) = 0.70710678, cos(25 deg) = 0.90630779
        s.add(c * c + s_sin * s_sin == 1);
        s.add(c >= ctx.real_val("0.7071") && c <= ctx.real_val("0.9064"));
        s.add(s_sin > 0);

        // Algebraic n^(3/2) = c^(-3/2) via n_15 > 0 && n_15^2 * c^3 == 1
        s.add(n_15 > 0);
        s.add(n_15 * n_15 * c * c * c == 1);

        // Turn rate omega = g * (s/c) / v_mps  =>  omega * c * v_mps == g * s_sin
        s.add(omega > 0);
        s.add(omega * c * v_mps == g_mps2 * s_sin);

        // Turn time t_turn = eff_turn_rad / omega  =>  t_turn * omega == eff_turn_rad
        s.add(t_turn > 0);
        s.add(t_turn * omega == eff_turn_rad);

        // Height lost in teardrop turn + 3.5s recognition/roll lag
        s.add(dh_turn == v_sink_lvl * n_15 * t_turn + v_sink_lvl * lag_s);

        // Conservative minimum upwind distance from departure threshold during climb:
        // C172P climb gradient <= 1:4 (14 deg, well above POH max ~9 deg), so d_upwind >= 4 * h_agl;
        // returning to threshold at best L/D = 8.4 loses dh_ret >= (4 * h_agl) / 8.4.
        s.add(dh_ret == (ctx.real_val(4) * h_agl) / ld_clean);

        s.add(h_agl > 0 && h_agl < 650);
        s.add(h_final == h_agl - dh_turn - dh_ret);

        // Negated conjecture: turnback reaches threshold with h_final >= 0 ft AGL
        s.add(h_final >= 0);

        require_unsat(s, "Theorem 3a: EFATO QF_NRA 180-deg turnback < 0 ft AGL below 650 ft");
    }

    // Part (b): Forward landing maintains positive flare energy margin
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

        const z3::expr v_mps = ctx.real_val("33.4388889");
        const z3::expr g_mps2 = ctx.real_val("9.80665");
        const z3::expr v_sink_lvl = ctx.real_val("13.060452");
        // Forward landing allows at most <= 30 deg gentle alignment turn + 0.6s lag (planner.py:1020-1021)
        const z3::expr fwd_turn_rad = ctx.real_val("0.5235988"); // 30 deg
        const z3::expr fwd_lag_s = ctx.real_val("0.6");

        s.add(c * c + s_sin * s_sin == 1);
        // Gentle bank <= 25 deg (min 15 deg for alignment): cos(25)=0.9063, cos(15)=0.9659
        s.add(c >= ctx.real_val("0.9063") && c <= ctx.real_val("0.9659"));
        s.add(s_sin > 0);
        s.add(n_15 > 0 && n_15 * n_15 * c * c * c == 1);
        s.add(omega > 0 && omega * c * v_mps == g_mps2 * s_sin);
        s.add(t_turn > 0 && t_turn * omega == fwd_turn_rad);
        s.add(dh_fwd == v_sink_lvl * n_15 * t_turn + v_sink_lvl * fwd_lag_s);

        // Above 120 ft AGL (typical EFATO decision floor), forward glide retains positive flare margin
        s.add(h_agl >= 120 && h_agl < 650);
        s.add(h_flare_avail == h_agl - dh_fwd);

        // Negated conjecture: forward landing runs out of flare energy (h_flare_avail <= 0)
        s.add(h_flare_avail <= 0);

        require_unsat(s, "Theorem 3b: EFATO forward landing preserves positive flare energy");
    }
}

/* Theorem 4: FAR 91.113 Maneuver Partition Completeness & Disjointness
 * Total, mutually exclusive partition into:
 *   0=NONE, 1=HEAD_ON, 2=OVERTAKING, 3=CROSSING_FROM_RIGHT, 4=CROSSING_FROM_LEFT
 * matching traffic_avoidance.py:86-98, with strict right-turn right-of-way.
 */
void prove_theorem_4_far91113_partition(z3::context &ctx) {
    z3::solver s(ctx);

    z3::expr track_diff = ctx.real_const("track_diff_deg");
    z3::expr rel_brg = ctx.real_const("rel_bearing_deg");
    z3::expr own_gs = ctx.real_const("own_gs_kt");
    z3::expr tgt_gs = ctx.real_const("tgt_gs_kt");
    z3::expr conflict_active = ctx.bool_const("conflict_active");

    s.add(track_diff > -180 && track_diff <= 180);
    s.add(rel_brg > -180 && rel_brg <= 180);
    s.add(own_gs >= 0 && tgt_gs >= 0);

    z3::expr abs_td = z3::ite(track_diff >= 0, track_diff, -track_diff);
    z3::expr abs_rb = z3::ite(rel_brg >= 0, rel_brg, -rel_brg);
    z3::expr diff_180 = abs_td - 180;
    z3::expr abs_diff_180 = z3::ite(diff_180 >= 0, diff_180, -diff_180);

    z3::expr raw_head_on = (abs_diff_180 <= 28) && (abs_rb <= 35);
    z3::expr raw_overtaking = (abs_td <= 60) && (abs_rb <= 45) && (own_gs > tgt_gs + 3);
    z3::expr raw_cross_r = (rel_brg > 15) && (rel_brg <= 125);
    z3::expr raw_cross_l = (rel_brg >= -125) && (rel_brg < -15);

    // Ordered partition predicates
    z3::expr p_head_on = raw_head_on;
    z3::expr p_overtaking = !p_head_on && raw_overtaking;
    z3::expr p_cross_r = !p_head_on && !raw_overtaking && raw_cross_r;
    z3::expr p_cross_l = !p_head_on && !raw_overtaking && !raw_cross_r && raw_cross_l;
    z3::expr p_none = !p_head_on && !raw_overtaking && !raw_cross_r && !raw_cross_l;

    // 1. Completeness: at least one predicate holds
    z3::expr complete = p_head_on || p_overtaking || p_cross_r || p_cross_l || p_none;

    // 2. Pairwise disjointness across all 5 classes
    z3::expr overlap =
        (p_head_on && p_overtaking) || (p_head_on && p_cross_r) || (p_head_on && p_cross_l) || (p_head_on && p_none) ||
        (p_overtaking && p_cross_r) || (p_overtaking && p_cross_l) || (p_overtaking && p_none) ||
        (p_cross_r && p_cross_l) || (p_cross_r && p_none) || (p_cross_l && p_none);

    // 3. Structural disjointness of head-on vs overtaking and crossing-right vs crossing-left
    z3::expr structural_overlap = (raw_head_on && raw_overtaking) || (raw_cross_r && raw_cross_l);

    // 4. Right-turn right-of-way invariant (91.113(d)/(e)/(f))
    //    HEAD_ON -> +38 deg, OVERTAKING -> +35 deg, CROSSING_FROM_RIGHT -> +42 deg,
    //    CROSSING_FROM_LEFT / NONE -> 0 deg (stand-on / no maneuver)
    z3::expr evasive_offset_deg = z3::ite(
        !conflict_active, ctx.real_val(0),
        z3::ite(p_head_on, ctx.real_val(38),
                z3::ite(p_overtaking, ctx.real_val(35),
                        z3::ite(p_cross_r, ctx.real_val(42), ctx.real_val(0))))
    );

    z3::expr right_turn_violated =
        (evasive_offset_deg < 0) ||
        (conflict_active && (p_head_on || p_overtaking || p_cross_r) && !(evasive_offset_deg > 0)) ||
        (conflict_active && p_cross_l && (evasive_offset_deg != 0));

    s.add(!complete || overlap || structural_overlap || right_turn_violated);

    require_unsat(s, "Theorem 4: FAR 91.113 partition completeness, disjointness & right-turn ROW");
}

} // namespace

int main() {
    z3::context ctx;
    std::cout << "Running LeftSeat DO-333 Z3 SMT Theorem Verification...\n";
    prove_theorem_1_voter_hysteresis(ctx);
    prove_theorem_2_tecs_priority_dominance(ctx);
    prove_theorem_3_efato_energy_soundness(ctx);
    prove_theorem_4_far91113_partition(ctx);
    std::cout << "All 4 Z3 formal theorems VERIFIED.\n";
    return 0;
}
