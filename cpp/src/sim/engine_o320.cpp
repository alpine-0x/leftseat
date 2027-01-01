#include "leftseat/sim/engine_o320.hpp"

#include "leftseat/chart/geo.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace leftseat::sim {

namespace {

constexpr double c_to_f(double temp_c) noexcept {
    return temp_c * 9.0 / 5.0 + 32.0;
}

constexpr double f_to_c(double temp_f) noexcept {
    return (temp_f - 32.0) * 5.0 / 9.0;
}

}  // namespace

LycomingO320Engine::LycomingO320Engine(
    double initial_fuel_left_gal,
    double initial_fuel_right_gal,
    double ambient_c) {
    reset(initial_fuel_left_gal, initial_fuel_right_gal, ambient_c, nullptr, false);
}

void LycomingO320Engine::reset(
    double initial_fuel_left_gal,
    double initial_fuel_right_gal,
    double ambient_c,
    const FaultConfig* faults,
    bool warm_start) {
    fuel_left_gal_ = std::clamp(initial_fuel_left_gal, 0.0, TANK_CAPACITY_GAL);
    fuel_right_gal_ = std::clamp(initial_fuel_right_gal, 0.0, TANK_CAPACITY_GAL);
    header_fuel_gal_ = HEADER_CAPACITY_GAL;
    rpm_ = 0.0;
    running_ = false;
    last_primer_count_ = 0;
    primer_fuel_mass_g_ = faults ? faults->initial_primer_fuel_g : 0.0;
    carb_ice_fraction_ = faults ? faults->initial_carb_ice : 0.0;
    fouling_left_ = faults ? faults->initial_fouling_left : 0.0;
    fouling_right_ = faults ? faults->initial_fouling_right : 0.0;

    const double ambient_f = c_to_f(ambient_c);
    if (warm_start) {
        cht_f_ = std::max(ambient_f, 185.0);
        oil_temp_f_ = std::max(ambient_f, 130.0);
        egt_f_ = std::max(ambient_f, 200.0);
    } else {
        cht_f_ = ambient_f;
        oil_temp_f_ = ambient_f;
        egt_f_ = ambient_f;
    }
    oil_pressure_psi_ = 0.0;
    oil_gallery_prime_ = 0.0;

    last_output_ = EngineOutput{};
    last_output_.fuel_left_gal = fuel_left_gal_;
    last_output_.fuel_right_gal = fuel_right_gal_;
    last_output_.primer_fuel_mass_g = primer_fuel_mass_g_;
    last_output_.carb_ice_fraction = carb_ice_fraction_;
    last_output_.fouling_left = fouling_left_;
    last_output_.fouling_right = fouling_right_;
    last_output_.oil_temp_f = oil_temp_f_;
    last_output_.cht_f = cht_f_;
    last_output_.egt_f = egt_f_;
}

void LycomingO320Engine::set_airborne_warm_state(double throttle) {
    running_ = true;
    rpm_ = 1400.0 + 1100.0 * throttle;
    oil_gallery_prime_ = 1.0;
    oil_pressure_psi_ = 65.0;
    egt_f_ = 1250.0;
    cht_f_ = 320.0;
    oil_temp_f_ = 180.0;
}

void LycomingO320Engine::set_carb_ice_fraction(double v) noexcept {
    carb_ice_fraction_ = std::clamp(v, 0.0, 1.0);
    last_output_.carb_ice_fraction = carb_ice_fraction_;
}

LycomingO320Engine::TankFeed LycomingO320Engine::tank_feed_available(
    uint8_t selector, double slip_ball_norm) const noexcept {
    bool left_ok = fuel_left_gal_ > 0.01;
    bool right_ok = fuel_right_gal_ > 0.01;

    if (fuel_left_gal_ < 3.0 && std::abs(slip_ball_norm) > 0.35 && slip_ball_norm < 0.0) {
        left_ok = false;
    }
    if (fuel_right_gal_ < 3.0 && std::abs(slip_ball_norm) > 0.35 && slip_ball_norm > 0.0) {
        right_ok = false;
    }

    if (selector == FUEL_SEL_OFF) {
        return {false, false, false};
    }
    if (selector == FUEL_SEL_LEFT) {
        return {left_ok, left_ok, false};
    }
    if (selector == FUEL_SEL_RIGHT) {
        return {right_ok, false, right_ok};
    }
    return {left_ok || right_ok, left_ok, right_ok};
}

std::pair<bool, bool> LycomingO320Engine::active_magnetos(
    uint8_t mag_pos, const FaultConfig& faults) const noexcept {
    if (mag_pos == MAG_OFF) {
        return {false, false};
    }
    if (mag_pos == MAG_LEFT) {
        return {!faults.left_mag_dead, false};
    }
    if (mag_pos == MAG_RIGHT) {
        return {false, !faults.right_mag_dead};
    }
    if (mag_pos == MAG_START) {
        return {!faults.left_mag_dead, false};
    }
    return {!faults.left_mag_dead, !faults.right_mag_dead};
}

double LycomingO320Engine::stoich_mixture_setting(double density_ratio) const noexcept {
    return std::clamp(0.74 * density_ratio, 0.25, 0.85);
}

std::pair<double, double> LycomingO320Engine::mixture_combustion_factor(
    double mixture_cmd, double density_ratio) const noexcept {
    if (mixture_cmd <= 0.04) {
        return {0.0, 0.0};
    }
    const double stoich = stoich_mixture_setting(density_ratio);
    const double phi = mixture_cmd / stoich;
    if (phi < 0.62) {
        return {0.0, phi};
    }
    if (phi > 2.2) {
        return {std::max(0.0, 1.0 - (phi - 2.2) * 1.2), phi};
    }
    if (phi < 1.12) {
        const double t = (phi - 0.62) / 0.50;
        const double power = 0.35 + 0.65 * std::sin(t * chart::PI * 0.5);
        return {power, phi};
    }
    const double rich_excess = phi - 1.12;
    const double power = std::max(0.70, 1.0 - 0.14 * rich_excess);
    return {power, phi};
}

EngineOutput LycomingO320Engine::step(
    double dt,
    const CockpitActuatorBus_t& actuators,
    const ElectricalOutput& elec,
    const EnvironmentState& env,
    const FaultConfig& faults,
    double tas_kt,
    double air_density_slug_ft3,
    double slip_ball_norm) {
    constexpr double rho_sl = 0.0023769;
    const double density_ratio = std::clamp(air_density_slug_ft3 / rho_sl, 0.35, 1.25);
    const double ambient_f = c_to_f(env.oat_c);

    // Phase 10: Asymmetric wing tank fuel leak
    if (faults.fuel_leak_side.has_value() && faults.fuel_leak_rate_gph > 0.0) {
        const double leak_gal = faults.fuel_leak_rate_gph * (dt / 3600.0);
        std::string side = *faults.fuel_leak_side;
        for (char& ch : side) {
            ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
        }
        if (side == "LEFT") {
            fuel_left_gal_ = std::max(0.0, fuel_left_gal_ - leak_gal);
        } else if (side == "RIGHT") {
            fuel_right_gal_ = std::max(0.0, fuel_right_gal_ - leak_gal);
        }
    }

    // 1. Fuel tank selection & gravity-feed header line
    const TankFeed feed = tank_feed_available(actuators.fuel_selector, slip_ball_norm);
    if (feed.any_feed) {
        header_fuel_gal_ = std::min(HEADER_CAPACITY_GAL, header_fuel_gal_ + 0.025 * dt);
    }

    // 2. Manual primer plunger strokes
    const int primer_cnt = static_cast<int>(actuators.primer_stroke_count);
    if (primer_cnt > last_primer_count_) {
        const int strokes = primer_cnt - last_primer_count_;
        if (feed.any_feed) {
            primer_fuel_mass_g_ =
                std::min(45.0, primer_fuel_mass_g_ + static_cast<double>(strokes) * PRIMER_STROKE_GRAMS);
        }
    }
    last_primer_count_ = primer_cnt;

    const bool primer_locked = actuators.primer_locked != 0;
    if (!primer_locked && rpm_ > 300.0 && feed.any_feed) {
        primer_fuel_mass_g_ = std::min(20.0, primer_fuel_mass_g_ + 0.35 * dt);
    }

    // 3. Magneto ignition availability & effective ignition efficiency
    const auto [left_on, right_on] = active_magnetos(actuators.magneto_switch, faults);
    const bool any_spark = left_on || right_on;

    double mag_efficiency = 0.0;
    double fouling_roughness = 0.0;
    double eff_l = std::max(0.12, 1.0 - 0.55 * fouling_left_);
    double eff_r = std::max(0.12, 1.0 - 0.55 * fouling_right_);
    if (faults.left_mag_partial_fault) {
        eff_l *= 0.62;
    }
    if (faults.right_mag_partial_fault) {
        eff_r *= 0.62;
    }
    const double partial_rough_l = faults.left_mag_partial_fault ? 0.30 : 0.0;
    const double partial_rough_r = faults.right_mag_partial_fault ? 0.30 : 0.0;
    if (left_on && right_on) {
        const double miss_l = 1.0 - eff_l;
        const double miss_r = 1.0 - eff_r;
        mag_efficiency = std::min(1.0, 0.905 * (1.0 - miss_l * miss_r) + 0.095 * (eff_l * eff_r));
        fouling_roughness = std::max(
            0.18 * (fouling_left_ * fouling_right_ + 0.35 * std::max(fouling_left_, fouling_right_)),
            0.25 * std::max(partial_rough_l, partial_rough_r));
    } else if (left_on) {
        mag_efficiency = 0.905 * eff_l;
        fouling_roughness = std::max(0.55 * fouling_left_, partial_rough_l);
    } else if (right_on) {
        mag_efficiency = 0.905 * eff_r;
        fouling_roughness = std::max(0.55 * fouling_right_, partial_rough_r);
    }

    // 4. Carburetor venturi thermodynamics & icing ODE
    const double u_thr = static_cast<double>(actuators.throttle);
    const bool carb_heat = actuators.carb_heat != 0;
    const double exhaust_temp_c = std::max(env.oat_c, f_to_c(egt_f_));
    const double exhaust_temp_k = exhaust_temp_c + 273.15;
    const double venturi_drop_c = (rpm_ > 350.0) ? 18.0 * (1.0 - 0.35 * u_thr) : 0.0;
    const double carb_heat_rise_c =
        carb_heat ? 0.095 * std::max(0.0, exhaust_temp_c - env.oat_c) : 0.0;
    const double carb_throat_temp_c = env.oat_c - venturi_drop_c + carb_heat_rise_c;

    double f_temp = 0.0;
    if (-18.0 <= carb_throat_temp_c && carb_throat_temp_c <= 3.0 && rpm_ > 350.0) {
        const double z = (carb_throat_temp_c + 5.0) / 6.5;
        f_temp = std::exp(-0.5 * z * z);
    }

    constexpr double k_ice = 0.0025;
    constexpr double k_melt = 0.00018;
    double accretion_rate =
        k_ice * env.relative_humidity * f_temp * (1.0 - 0.6 * u_thr) +
        ((rpm_ > 350.0) ? faults.force_carb_icing_rate : 0.0);
    double melt_rate = 0.0;
    if (carb_heat) {
        if (carb_throat_temp_c > 2.0) {
            accretion_rate = 0.0;
        }
        melt_rate = k_melt * std::max(40.0, exhaust_temp_k - 273.15);
    } else if (carb_ice_fraction_ > 0.0) {
        melt_rate = 0.005 * std::max(0.0, carb_throat_temp_c - 4.0);
    }

    const double dm_ice_dt = accretion_rate - melt_rate;
    const double prev_ice = carb_ice_fraction_;
    carb_ice_fraction_ = std::clamp(carb_ice_fraction_ + dm_ice_dt * dt, 0.0, 1.0);
    const bool actively_melting =
        carb_heat && prev_ice > 0.02 && (carb_ice_fraction_ < prev_ice);

    const double u_thr_eff = u_thr * (1.0 - 0.72 * carb_ice_fraction_);
    const double carb_heat_density_factor = carb_heat ? 0.935 : 1.0;
    const double melt_power_dip = actively_melting ? 0.92 : 1.0;
    const double melt_roughness = actively_melting ? 0.32 : 0.0;
    const double ice_roughness = 0.20 * carb_ice_fraction_;

    // 5. Priming, flooding & cranking/starting thermodynamics
    const double cht_c = f_to_c(cht_f_);
    const double t_eff_c = 0.65 * cht_c + 0.35 * env.oat_c;
    const double eta_vap = std::clamp(0.24 + 0.0085 * t_eff_c, 0.10, 0.75);

    const double crank_airflow = std::max(0.35, 0.85 + 2.55 * u_thr);
    const double crank_airflow_eff = std::pow(crank_airflow, 0.45);

    const double phi_primer = (eta_vap * primer_fuel_mass_g_) / (3.1 * crank_airflow_eff);
    const double carb_crank_gain = std::clamp(0.42 + 0.011 * std::max(0.0, t_eff_c - 10.0), 0.35, 0.95);
    const bool fuel_in_bowl = header_fuel_gal_ > 0.0005;
    const double u_mix = static_cast<double>(actuators.mixture);
    const double phi_carb = fuel_in_bowl ? (carb_crank_gain * u_mix) : 0.0;
    const double phi_crank = phi_primer + phi_carb;

    constexpr double phi_lean_limit = 0.65;
    constexpr double phi_rich_limit = 1.55;
    const bool cylinders_flooded = phi_crank > phi_rich_limit;

    if (running_) {
        primer_fuel_mass_g_ = std::max(0.0, primer_fuel_mass_g_ * std::exp(-0.90 * dt));
    } else if (elec.starter_engaged || rpm_ > 120.0) {
        const double rpm_purge_scale = std::clamp(rpm_ / 170.0, 0.6, 1.35);
        const double purge_rate =
            (0.035 * (1.0 - 0.55 * u_mix) +
             0.30 * std::pow(u_thr, 1.6) * (1.0 - 0.40 * u_mix)) *
            rpm_purge_scale;
        primer_fuel_mass_g_ = std::max(0.0, primer_fuel_mass_g_ * std::exp(-purge_rate * dt));
    } else {
        primer_fuel_mass_g_ = std::max(0.0, primer_fuel_mass_g_ * std::exp(-(1.0 / 180.0) * dt));
    }

    // 6. Combustion state & torque generation
    double effective_run_mixture = u_mix;
    if (!primer_locked && running_ && feed.any_feed && u_mix > 0.04) {
        effective_run_mixture = std::min(1.0, u_mix + 0.14);
    }
    const auto [mix_power_factor, phi_run] =
        mixture_combustion_factor(effective_run_mixture, density_ratio);
    const bool fuel_starved = !fuel_in_bowl;

    bool audible_firing = false;
    double bhp = 0.0;
    double fuel_flow_gph = 0.0;

    if (faults.engine_seized) {
        running_ = false;
        rpm_ = std::max(0.0, rpm_ - 2500.0 * dt);
    } else {
        double combustion_torque = 0.0;
        if (!running_) {
            const bool cranking_fast_enough = rpm_ >= 95.0;
            const bool windmill_relight =
                rpm_ >= 500.0 && any_spark && fuel_in_bowl && mix_power_factor > 0.2 && !cylinders_flooded;
            if (windmill_relight) {
                audible_firing = true;
                running_ = true;
                combustion_torque = 55.0 * mag_efficiency * (0.65 + 0.35 * u_thr_eff);
            } else if (
                cranking_fast_enough &&
                any_spark &&
                (phi_lean_limit <= phi_crank && phi_crank <= phi_rich_limit) &&
                (fuel_in_bowl || primer_fuel_mass_g_ > 0.3)) {
                audible_firing = true;
                combustion_torque = 55.0 * mag_efficiency * (0.65 + 0.35 * u_thr_eff);
                if (rpm_ >= 360.0 && fuel_in_bowl && mix_power_factor > 0.2) {
                    running_ = true;
                }
            } else if (elec.starter_engaged && cranking_fast_enough && any_spark && cylinders_flooded) {
                audible_firing = false;
            }
        } else {
            const bool can_sustain =
                any_spark && !fuel_starved && (mix_power_factor > 0.05) && (rpm_ >= 320.0);
            if (!can_sustain) {
                running_ = false;
            } else {
                audible_firing = true;
                const double throttle_curve = 0.072 + 0.928 * std::pow(u_thr_eff, 0.92);
                const double rpm_frac = std::clamp(rpm_ / RATED_RPM, 0.15, 1.15);
                const double vol_eff = 0.86 + 0.18 * std::sin(std::min(1.0, rpm_frac) * chart::PI * 0.65);
                const double bhp_raw =
                    MAX_BHP *
                    throttle_curve *
                    density_ratio *
                    vol_eff *
                    mix_power_factor *
                    mag_efficiency *
                    carb_heat_density_factor *
                    melt_power_dip *
                    std::pow(rpm_frac, 0.88);
                bhp = std::clamp(bhp_raw * 1.03, 0.0, MAX_BHP * 1.05);
                combustion_torque = 5252.0 * bhp / std::max(300.0, rpm_);

                const double base_gph = 1.15 + 0.076 * bhp;
                const double richness_scale = std::clamp(0.82 + 0.18 * phi_run, 0.70, 1.30);
                const double primer_leak_gph = (!primer_locked && feed.any_feed) ? 0.46 : 0.0;
                fuel_flow_gph = base_gph * richness_scale + primer_leak_gph;

                const double fuel_used_gal = fuel_flow_gph * (dt / 3600.0);
                if (feed.any_feed) {
                    if (feed.left_feed && feed.right_feed) {
                        const double half = 0.5 * fuel_used_gal;
                        fuel_left_gal_ = std::max(0.0, fuel_left_gal_ - half);
                        fuel_right_gal_ = std::max(0.0, fuel_right_gal_ - half);
                    } else if (feed.left_feed) {
                        fuel_left_gal_ = std::max(0.0, fuel_left_gal_ - fuel_used_gal);
                    } else if (feed.right_feed) {
                        fuel_right_gal_ = std::max(0.0, fuel_right_gal_ - fuel_used_gal);
                    }
                } else {
                    header_fuel_gal_ = std::max(0.0, header_fuel_gal_ - fuel_used_gal);
                }
            }
        }

        // 7. Starter torque, propeller load torque & RPM integration
        const double cold_start_frac =
            (oil_temp_f_ < 50.0) ? std::clamp((50.0 - oil_temp_f_) / 55.0, 0.0, 1.0) : 0.0;
        double starter_torque = 0.0;
        if (elec.starter_engaged && rpm_ < 320.0) {
            const double starter_gain = 28.0 + 30.0 * cold_start_frac;
            starter_torque = starter_gain * elec.starter_power_factor * std::max(0.0, 1.0 - rpm_ / 310.0);
        }

        const double advance_unload = std::max(0.68, 1.0 - 0.0023 * std::max(0.0, tas_kt));
        const double prop_torque = 5.85e-5 * density_ratio * advance_unload * (rpm_ * rpm_);
        const double cold_viscous_drag = (rpm_ > 5.0) ? (4.0 * cold_start_frac) : 0.0;
        const double friction_torque =
            (rpm_ > 5.0) ? (4.5 + 0.006 * rpm_ + cold_viscous_drag) : 0.0;

        const double v_eas_kt = std::max(0.0, tas_kt) * std::sqrt(density_ratio);
        double windmill_torque = 0.0;
        if (!running_ && v_eas_kt >= 45.0) {
            const double rpm_wm = 13.5 * v_eas_kt;
            const double wm_ramp = std::min(1.0, (v_eas_kt - 45.0) / 5.0);
            const double eq_load =
                5.85e-5 * density_ratio * advance_unload * (rpm_wm * rpm_wm) + (4.5 + 0.006 * rpm_wm);
            windmill_torque =
                wm_ramp * eq_load * std::max(0.0, 1.0 + 0.0018 * (rpm_wm - rpm_));
        }

        const double net_torque =
            combustion_torque + starter_torque + windmill_torque - prop_torque - friction_torque;
        const double drpm_dt = (9.5493 / 1.45) * net_torque;
        rpm_ = std::clamp(rpm_ + drpm_dt * dt, 0.0, 3100.0);

        if (running_ && rpm_ < 300.0) {
            running_ = false;
        }
    }

    // 8. Propeller thrust vs. windmilling disc drag (lbs)
    const double v_eas_kt = std::max(0.0, tas_kt) * std::sqrt(density_ratio);
    const bool prop_windmilling =
        (!running_) && (!faults.engine_seized) && (rpm_ >= 350.0) && (v_eas_kt >= 42.0);
    double thrust_lbs = 0.0;
    double prop_drag_lbs = 0.0;
    if (prop_windmilling) {
        const double ratio = std::max(0.0, tas_kt) / 65.0;
        prop_drag_lbs = 23.5 * density_ratio * (ratio * ratio) * std::min(1.15, rpm_ / 880.0);
        thrust_lbs = 0.0;
    } else if (running_ && rpm_ > 50.0) {
        const double v_fps = std::max(0.0, tas_kt * 1.68781);
        const double rpm_ratio = rpm_ / 2350.0;
        const double static_thrust = 445.0 * density_ratio * (rpm_ratio * rpm_ratio);
        const double speed_factor =
            std::max(0.15, 1.0 - 0.0024 * v_fps * (2400.0 / std::max(800.0, rpm_)));
        thrust_lbs = std::max(0.0, static_thrust * speed_factor);
        prop_drag_lbs = 0.0;
    }

    // 9. Spark plug fouling accumulation & high-RPM leaned burnoff ODE
    if (running_) {
        if (rpm_ < 1050.0 && u_mix > 0.85) {
            const double foul_rate = 0.012 * (u_mix - 0.80) * (1.0 - rpm_ / 1100.0);
            fouling_left_ = std::min(1.0, fouling_left_ + foul_rate * dt);
            fouling_right_ = std::min(1.0, fouling_right_ + foul_rate * dt);
        } else if (rpm_ >= 1900.0 && 0.85 <= phi_run && phi_run <= 1.15) {
            const double rpm_bonus = std::clamp((rpm_ - 1700.0) / 300.0, 0.75, 1.5);
            const double egt_bonus = std::clamp((egt_f_ - 1050.0) / 250.0, 0.5, 1.3);
            const double burn_rate = 0.055 * rpm_bonus * egt_bonus;
            fouling_left_ = std::max(0.0, fouling_left_ - burn_rate * dt);
            fouling_right_ = std::max(0.0, fouling_right_ - burn_rate * dt);
        }
    }

    // 10. Coupled thermal ODEs: EGT, CHT, Oil Temp, Oil Pressure
    {
        double egt_target_f = ambient_f;
        double tau_egt = 25.0;
        if (running_) {
            const double power_frac = std::clamp(bhp / MAX_BHP, 0.05, 1.1);
            const double peak_egt_f = 980.0 + 500.0 * std::pow(power_frac, 0.65);
            const double dphi = phi_run - 1.0;
            double egt_offset = -520.0 * (dphi * dphi);
            if (left_on ^ right_on) {
                egt_offset += 40.0;
            }
            egt_target_f = std::max(ambient_f + 120.0, peak_egt_f + egt_offset);
            tau_egt = 3.5;
        }
        egt_f_ += ((egt_target_f - egt_f_) / tau_egt) * dt;
    }

    const double v_eas_cool_kt = std::max(0.0, tas_kt) * std::sqrt(density_ratio);
    const double airflow_cooling = 1.0 + 0.015 * v_eas_cool_kt + 0.00022 * rpm_;
    {
        double cht_target_f = ambient_f;
        double tau_cht = 120.0;
        if (running_) {
            const double lean_heat = 1.0 + 0.24 * std::max(0.0, 1.15 - phi_run);
            const double rich_cool = 1.0 + 0.18 * std::clamp(phi_run - 1.15, 0.0, 0.65);
            const double hot_day_factor = 1.0 + 0.0065 * std::max(0.0, ambient_f - 85.0);
            cht_target_f =
                ambient_f + (205.0 + 340.0 * (bhp / MAX_BHP)) * lean_heat * hot_day_factor /
                                (rich_cool * (0.65 + 0.35 * airflow_cooling));
            tau_cht = 40.0;
        }
        cht_f_ += ((cht_target_f - cht_f_) / tau_cht) * dt;
    }

    {
        double oil_temp_target_f = ambient_f;
        double tau_oil = 160.0;
        if (running_) {
            const double oil_cooler_flow = 0.78 + 0.14 * airflow_cooling;
            const double oil_raw =
                ambient_f + (0.34 * (cht_f_ - ambient_f) + 20.0 * (bhp / MAX_BHP)) / oil_cooler_flow;
            // Vernatherm oil-cooler bypass valve closes below ~175F to accelerate cold-oil warmup
            const double vernatherm_boost =
                30.0 * std::clamp((175.0 - oil_raw) / 55.0, 0.0, 1.0) *
                std::clamp((cht_f_ - ambient_f) / 130.0, 0.0, 1.0);
            oil_temp_target_f = oil_raw + vernatherm_boost;
            tau_oil = (oil_temp_f_ < 155.0) ? 30.0 : 80.0;
        }
        oil_temp_f_ += ((oil_temp_target_f - oil_temp_f_) / tau_oil) * dt;
    }

    {
        double target_oil_psi = 0.0;
        if (faults.oil_pump_failed) {
            target_oil_psi = 3.0 * std::min(1.0, rpm_ / 1000.0);
            oil_gallery_prime_ = 0.0;
        } else if (rpm_ > 150.0) {
            const double cold_oil_frac = std::clamp((50.0 - oil_temp_f_) / 55.0, 0.0, 1.0);
            const double prime_tau_s = 3.5 + 5.0 * cold_oil_frac;  // 3.5s warm -> 8.5s sub-zero
            oil_gallery_prime_ = std::min(1.0, oil_gallery_prime_ + (dt / prime_tau_s));
            const double rpm_psi_factor = std::clamp((rpm_ - 120.0) / 850.0, 0.0, 1.0);
            double viscosity_factor =
                (oil_temp_f_ >= 60.0)
                    ? std::clamp(1.25 - 0.0028 * (oil_temp_f_ - 60.0), 0.72, 1.28)
                    : std::clamp(1.25 + 0.30 * ((60.0 - oil_temp_f_) / 65.0), 1.25, 1.55);
            if (viscosity_factor > 1.25) {
                const double high_rpm_overpress =
                    0.18 + 0.82 * std::clamp((rpm_ - 950.0) / 650.0, 0.0, 1.0);
                viscosity_factor = 1.25 + (viscosity_factor - 1.25) * high_rpm_overpress;
            }
            target_oil_psi = 70.0 * rpm_psi_factor * viscosity_factor * oil_gallery_prime_;
        } else {
            oil_gallery_prime_ = std::max(0.0, oil_gallery_prime_ - dt / 15.0);
            target_oil_psi = 0.0;
        }
        oil_pressure_psi_ += ((target_oil_psi - oil_pressure_psi_) / 1.2) * dt;
    }

    // 11. Observable airframe vibration / engine roughness (0..1)
    double roughness = 0.0;
    if (running_) {
        roughness = fouling_roughness + melt_roughness + ice_roughness;
        if (!primer_locked) {
            roughness += 0.12;
        }
        if (phi_run < 0.72) {
            roughness += 0.25 * (0.72 - phi_run) / 0.10;
        }
        if (env.oat_c >= 36.0 && cht_f_ >= 160.0 && fuel_flow_gph < 4.2) {
            const double vapor_f =
                std::clamp((env.oat_c - 35.0) / 10.0, 0.0, 1.0) *
                std::clamp((4.2 - fuel_flow_gph) / 2.2, 0.0, 1.0) *
                (1.0 - 0.55 * std::clamp(phi_run - 1.15, 0.0, 0.60));
            roughness += 0.22 * vapor_f;
        }
        roughness = std::clamp(roughness, 0.0, 1.0);
    }

    EngineOutput out{};
    out.running = running_;
    out.audible_firing = audible_firing;
    out.rpm = rpm_;
    out.bhp = bhp;
    out.thrust_lbs = thrust_lbs;
    out.fuel_left_gal = fuel_left_gal_;
    out.fuel_right_gal = fuel_right_gal_;
    out.fuel_flow_gph = fuel_flow_gph;
    out.fuel_starved = fuel_starved;
    out.primer_fuel_mass_g = primer_fuel_mass_g_;
    out.cylinders_flooded = cylinders_flooded;
    out.carb_ice_fraction = carb_ice_fraction_;
    out.carb_throat_temp_c = carb_throat_temp_c;
    out.fouling_left = fouling_left_;
    out.fouling_right = fouling_right_;
    out.oil_pressure_psi = oil_pressure_psi_;
    out.oil_temp_f = oil_temp_f_;
    out.cht_f = cht_f_;
    out.egt_f = egt_f_;
    out.roughness = roughness;
    out.exhaust_temp_k = exhaust_temp_k;
    out.prop_drag_lbs = prop_drag_lbs;
    out.prop_windmilling = prop_windmilling;
    last_output_ = out;
    return out;
}

}  // namespace leftseat::sim
