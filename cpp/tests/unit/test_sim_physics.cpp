#include "test_harness.hpp"

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/sim/electrical.hpp"
#include "leftseat/sim/engine_o320.hpp"
#include "leftseat/sim/instruments.hpp"
#include "leftseat/sim/jsbsim_bridge.hpp"
#include "leftseat/sim/scenarios.hpp"
#include "leftseat/sim/simulation.hpp"
#include "leftseat/sim/world.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace {

using namespace leftseat;
using namespace leftseat::sim;

CockpitActuatorBus_t make_cruise_actuators() {
    CockpitActuatorBus_t act{};
    cockpit_actuator_bus_cold_and_dark(&act);
    act.master_bat = 1;
    act.master_alt = 1;
    act.avionics_master = 1;
    act.beacon_light = 1;
    act.nav_lights = 1;
    act.fuel_selector = FUEL_SEL_BOTH;
    act.magneto_switch = MAG_BOTH;
    act.throttle = 0.72f;
    act.mixture = 0.88f;
    act.primer_locked = 1;
    act.kollsman_inhg = 29.92f;
    return act;
}

LS_TEST(jsbsim_bridge_parked_and_airborne_flight_controls) {
    JSBSimBridge bridge(1.0 / 120.0, leftseat::test::aircraft_dir());
    EnvironmentState env{};
    ParkedInitSpec parked_spec;
    parked_spec.pos = chart::LatLon{37.4611, -122.1150};
    parked_spec.field_elevation_ft = 4.0;
    parked_spec.heading_true_deg = 310.0;
    parked_spec.env = &env;
    parked_spec.fuel = FuelTankPair{20.0, 20.0};
    parked_spec.settle_seconds = 1.0;
    const auto parked = bridge.reset_parked(parked_spec);
    LS_CHECK(parked.weight_on_wheels);
    LS_CHECK_NEAR(parked.tas_kt, 0.0, 2.0);
    LS_CHECK_NEAR(parked.alt_msl_ft, 4.0, 10.0);

    // Reset airborne in smooth cruise
    AirborneInitSpec air_spec;
    air_spec.pos = chart::GeoPosition{37.4611, -122.1150, 3500.0};
    air_spec.ias_kt = 100.0;
    air_spec.heading_true_deg = 270.0;
    air_spec.pitch_deg = 1.0;
    air_spec.roll_deg = 0.0;
    air_spec.flaps_deg = 0.0;
    air_spec.throttle = 0.70;
    air_spec.field_elevation_ft = 4.0;
    air_spec.env = &env;
    const auto air0 = bridge.reset_airborne(air_spec);
    LS_CHECK(!air0.weight_on_wheels);
    LS_CHECK_NEAR(air0.alt_msl_ft, 3500.0, 5.0);
    LS_CHECK_NEAR(air0.tas_kt, 100.0, 15.0);

    CockpitActuatorBus_t act = make_cruise_actuators();
    ElectricalOutput elec{};
    elec.bus_voltage_v = 28.0;
    elec.avionics_powered = true;
    elec.turn_coord_powered = true;
    EngineOutput eng{};
    eng.running = true;
    eng.rpm = 2350.0;
    eng.bhp = 110.0;
    eng.thrust_lbs = 260.0;
    eng.fuel_left_gal = 18.0;
    eng.fuel_right_gal = 18.0;

    // Positive right aileron command should bank right
    act.aileron = 0.45f;
    SimTruthState last = air0;
    for (int i = 0; i < 60; ++i) {
        const auto policy = (i == 59) ? TruthReadPolicy::READ_FULL : TruthReadPolicy::SKIP;
        if (auto t = bridge.step(act, elec, eng, env, policy)) {
            last = *t;
        }
    }
    LS_CHECK_MSG(last.roll_deg > 5.0, "Positive aileron should roll right");

    // Negative elevator command (pull back -> negative or positive? check pitch delta vs positive)
    AirborneInitSpec pull_spec = air_spec;
    pull_spec.pitch_deg = 0.0;
    const auto air_pull = bridge.reset_airborne(pull_spec);
    act = make_cruise_actuators();
    act.elevator = 0.40f;
    SimTruthState t_pos = air_pull;
    for (int i = 0; i < 60; ++i) {
        const auto policy = (i == 59) ? TruthReadPolicy::READ_FULL : TruthReadPolicy::SKIP;
        if (auto t = bridge.step(act, elec, eng, env, policy)) {
            t_pos = *t;
        }
    }
    bridge.reset_airborne(pull_spec);
    act.elevator = -0.40f;
    SimTruthState t_neg = air_pull;
    for (int i = 0; i < 60; ++i) {
        const auto policy = (i == 59) ? TruthReadPolicy::READ_FULL : TruthReadPolicy::SKIP;
        if (auto t = bridge.step(act, elec, eng, env, policy)) {
            t_neg = *t;
        }
    }
    LS_CHECK(std::abs(t_pos.pitch_deg - t_neg.pitch_deg) > 4.0);
}

LS_TEST(o320_engine_start_carb_ice_fouling_oil_and_windmilling) {
    EnvironmentState env{};
    env.oat_c = 12.0;
    env.relative_humidity = 0.90;
    FaultConfig faults{};

    // 1. Cold crank -> flooding vs primed start
    LycomingO320Engine eng(FuelTankPair{20.0, 20.0}, 12.0);
    CockpitActuatorBus_t act{};
    cockpit_actuator_bus_cold_and_dark(&act);
    act.master_bat = 1;
    act.fuel_selector = FUEL_SEL_BOTH;
    act.throttle = 0.15f;
    act.mixture = 1.0f;
    act.magneto_switch = MAG_START;
    act.primer_stroke_count = 6;  // excessive primer strokes should flood

    ElectricalOutput elec{};
    elec.bus_voltage_v = 22.0;
    elec.starter_engaged = true;
    elec.starter_power_factor = 1.0;

    EngineOutput out = eng.step(0.1, act, elec, env, faults);
    LS_CHECK_MSG(out.cylinders_flooded, "6 primer strokes + full rich mixture should flood");

    // Nominal start with warm/moderate prime
    eng.reset(FuelTankPair{20.0, 20.0}, 20.0, nullptr, true);
    act.primer_stroke_count = 1;
    act.throttle = 0.20f;
    act.mixture = 1.0f;
    for (int i = 0; i < 40; ++i) {
        out = eng.step(0.1, act, elec, env, faults);
    }
    LS_CHECK_MSG(out.running, "Engine should start with 1 prime & crank");
    LS_CHECK(out.rpm > 600.0);
    act.magneto_switch = MAG_BOTH;
    elec.starter_engaged = false;
    elec.starter_power_factor = 0.0;
    for (int i = 0; i < 60; ++i) {
        out = eng.step(0.1, act, elec, env, faults);
    }
    LS_CHECK(out.oil_pressure_psi > 40.0);

    // 2. Carburetor icing & carb heat melt
    eng.reset(FuelTankPair{20.0, 20.0}, 8.0, nullptr, true);
    eng.set_airborne_warm_state(0.70);
    eng.set_carb_ice_fraction(0.65);
    act.throttle = 0.70f;
    act.mixture = 0.85f;
    act.carb_heat = 0;
    const auto iced_out = eng.step(0.1, act, elec, env, faults, 95.0);
    act.carb_heat = 1;
    const auto melt_start = eng.step(0.1, act, elec, env, faults, 95.0);
    LS_CHECK_MSG(melt_start.roughness > 0.20, "Active carb ice melting causes engine roughness");
    for (int i = 0; i < 600; ++i) {
        out = eng.step(0.1, act, elec, env, faults, 95.0);
    }
    LS_CHECK_MSG(out.carb_ice_fraction < 0.05, "Carb heat melts ice over time");
    LS_CHECK(out.rpm > iced_out.rpm);

    // 3. Fouled spark plug burnoff at high RPM + leaned mixture
    FaultConfig foul_faults{};
    foul_faults.initial_fouling_left = 0.85;
    foul_faults.initial_fouling_right = 0.85;
    eng.reset(FuelTankPair{20.0, 20.0}, 15.0, &foul_faults, true);
    eng.set_airborne_warm_state(0.92);
    act.carb_heat = 0;
    act.throttle = 0.92f;
    act.mixture = 0.78f;
    for (int i = 0; i < 300; ++i) {
        out = eng.step(0.1, act, elec, env, foul_faults, 110.0);
    }
    LS_CHECK_MSG(out.fouling_left < 0.40 && out.fouling_right < 0.40,
                 "High-RPM lean burnoff must reduce spark plug fouling");

    // 4. Oil pump failure -> oil pressure collapses below 25 psi
    FaultConfig oil_faults{};
    oil_faults.oil_pump_failed = true;
    eng.reset(FuelTankPair{20.0, 20.0}, 15.0, &oil_faults, true);
    eng.set_airborne_warm_state(0.75);
    act.throttle = 0.75f;
    act.mixture = 0.88f;
    for (int i = 0; i < 80; ++i) {
        out = eng.step(0.1, act, elec, env, oil_faults, 100.0);
    }
    LS_CHECK_MSG(out.oil_pressure_psi < 10.0, "Oil pump failure drops oil pressure near zero");

    // 5. Windmilling vs seized prop drag (higher drag when windmilling -> worse L/D)
    eng.reset(FuelTankPair{20.0, 20.0}, 15.0, nullptr, true);
    eng.set_airborne_warm_state(0.0);
    act.fuel_selector = FUEL_SEL_OFF;
    act.throttle = 0.15f;
    act.mixture = 0.0f;
    for (int i = 0; i < 100; ++i) {
        out = eng.step(0.1, act, elec, env, faults, 70.0);
    }
    LS_CHECK(!out.running);
    LS_CHECK_MSG(out.prop_windmilling && out.prop_drag_lbs > 5.0,
                 "Unseized dead prop at 70 KTAS must windmill with positive disc drag");

    FaultConfig seized{};
    seized.engine_seized = true;
    for (int i = 0; i < 100; ++i) {
        out = eng.step(0.1, act, elec, env, seized, 70.0);
    }
    LS_CHECK_MSG(!out.prop_windmilling && out.prop_drag_lbs == 0.0,
                 "Seized prop stops windmilling and removes windmilling disc drag");
}

LS_TEST(electrical_bus_capacity_crank_sag_gating_and_overvoltage) {
    LS_CHECK_NEAR(ElectricalSystem::BATTERY_CAPACITY_AH, 12.7, 1e-9);

    ElectricalSystem elec(0.95, 0.0);
    FaultConfig faults{};
    CockpitActuatorBus_t act{};
    cockpit_actuator_bus_cold_and_dark(&act);
    act.master_bat = 1;
    act.master_alt = 1;
    act.avionics_master = 1;
    act.pitot_heat = 1;

    // 1. Starter crank sag & avionics-on-during-crank tracking
    const auto idle_bat = elec.step(0.05, act, 0.0, faults);
    LS_CHECK(idle_bat.bus_voltage_v > 23.0);
    LS_CHECK(idle_bat.avionics_powered);
    LS_CHECK(idle_bat.pitot_heat_active);
    LS_CHECK(idle_bat.turn_coord_powered);

    act.magneto_switch = MAG_START;
    const auto crank = elec.step(0.05, act, 150.0, faults);
    LS_CHECK(crank.starter_engaged);
    LS_CHECK_MSG(crank.bus_voltage_v < idle_bat.bus_voltage_v - 3.0,
                 "Starter crank must sag battery bus voltage");
    LS_CHECK_EQ(crank.avionics_on_during_crank_events, 1);

    // 2. Alternator regulated charging at >= 1500 RPM
    act.magneto_switch = MAG_BOTH;
    const auto alt_on = elec.step(0.1, act, 1800.0, faults);
    LS_CHECK_NEAR(alt_on.bus_voltage_v, 28.0, 0.1);
    LS_CHECK(!alt_on.low_volts_light);
    LS_CHECK(alt_on.battery_current_a > 0.0);

    // 3. Alternator overvoltage relay trip & reset by cycling master_alt
    FaultConfig ov_faults{};
    ov_faults.alternator_overvoltage = true;
    const auto tripped = elec.step(0.1, act, 1800.0, ov_faults);
    LS_CHECK(tripped.overvoltage_relay_tripped);
    LS_CHECK(tripped.bus_voltage_v < 26.0);
    act.master_alt = 0;
    (void)elec.step(0.05, act, 1800.0, faults);
    act.master_alt = 1;
    const auto recovered = elec.step(0.05, act, 1800.0, faults);
    LS_CHECK(!recovered.overvoltage_relay_tripped);
    LS_CHECK_NEAR(recovered.bus_voltage_v, 28.0, 0.1);

    // 4. Bus voltage gating thresholds: V >= 18 avionics, V >= 16 pitot/flaps, V >= 14 turn coord
    auto test_at_soc = [](double soc) {
        ElectricalSystem e(soc, 0.0);
        CockpitActuatorBus_t a{};
        cockpit_actuator_bus_cold_and_dark(&a);
        a.master_bat = 1;
        a.avionics_master = 1;
        a.pitot_heat = 1;
        a.flaps_detent_deg = 20;
        FaultConfig f{};
        f.alternator_failed = true;
        return e.step(0.1, a, 0.0, f);
    };
    const auto mid_low = test_at_soc(0.032);  // OCV ~ 19.2 V -> load sags below 18 V or ~17 V
    const auto very_low = test_at_soc(0.017); // OCV ~ 15.3 V -> < 14 V under load
    LS_CHECK(mid_low.bus_voltage_v >= 14.0 && mid_low.bus_voltage_v < 18.0);
    LS_CHECK(!mid_low.avionics_powered);
    LS_CHECK(mid_low.turn_coord_powered);
    LS_CHECK_EQ(mid_low.pitot_heat_active, (mid_low.bus_voltage_v >= 16.0));
    LS_CHECK_EQ(mid_low.flaps_deg > 0.0, (mid_low.bus_voltage_v >= 16.0));

    LS_CHECK(very_low.bus_voltage_v < 14.0);
    LS_CHECK(!very_low.avionics_powered);
    LS_CHECK(!very_low.pitot_heat_active);
    LS_CHECK(!very_low.turn_coord_powered);
    LS_CHECK_NEAR(very_low.flaps_deg, 0.0, 1e-9);
}

LS_TEST(instruments_vacuum_pitot_static_and_adahrs_flags) {
    InstrumentSuite inst(77, 0.0);  // noise_scale = 0 for deterministic physics check
    inst.reset(77, 300.0);

    SimTruthState truth{};
    truth.lat_deg = 37.5;
    truth.lon_deg = -122.1;
    truth.alt_msl_ft = 4000.0;
    truth.heading_true_deg = 313.0;
    truth.pitch_deg = 2.0;
    truth.roll_deg = 0.0;
    truth.static_pressure_psf = 1827.7;  // ~4000 ft
    truth.dynamic_pressure_psf = 34.0;   // ~100 kt IAS

    CockpitActuatorBus_t act = make_cruise_actuators();
    ElectricalOutput elec{};
    elec.bus_voltage_v = 28.0;
    elec.avionics_powered = true;
    elec.turn_coord_powered = true;
    EngineOutput eng{};
    eng.running = true;
    eng.rpm = 2400.0;
    EnvironmentState env{};
    FaultConfig faults{};

    InstrumentOutput out{};
    for (int i = 0; i < 400; ++i) {
        out = inst.step(0.1, truth, act, elec, eng, env, faults);
    }
    LS_CHECK(out.vacuum_inhg >= 4.5 && out.vacuum_inhg <= 5.2);
    LS_CHECK(inst.gyro_spin_fraction() >= 0.90);
    LS_CHECK_NEAR(out.attitude_pitch_deg, 2.0, 0.2);

    // 1. Vacuum pump failure -> gyro spin drops -> attitude tumbles
    FaultConfig vac_fail{};
    vac_fail.vacuum_pump_failed = true;
    for (int i = 0; i < 350; ++i) {
        out = inst.step(0.1, truth, act, elec, eng, env, vac_fail);
    }
    LS_CHECK(out.vacuum_inhg < 0.5);
    LS_CHECK(inst.gyro_spin_fraction() < 0.70);
    LS_CHECK_MSG(std::abs(out.attitude_roll_deg) > 10.0,
                 "Vacuum failure must spin down and tumble attitude gyro");

    // 2. Pitot blockage freezes total pressure -> climb decreases IAS abnormally
    inst.reset(77, 300.0);
    inst.set_airborne_warm_state();
    out = inst.step(0.1, truth, act, elec, eng, env, faults);
    const double base_ias = out.ias_kt;
    FaultConfig pitot_fail{};
    pitot_fail.pitot_blocked = true;
    out = inst.step(0.1, truth, act, elec, eng, env, pitot_fail);
    truth.static_pressure_psf = 1700.0;  // climb ~1500 ft with constant dynamic pressure
    const auto pitot_climbed = inst.step(0.1, truth, act, elec, eng, env, pitot_fail);
    LS_CHECK_MSG(pitot_climbed.ias_kt > base_ias + 40.0,
                 "Blocked pitot trapped pressure reads dangerously high IAS on climb");

    // 3. Static port blockage freezes altimeter despite altitude change
    truth.static_pressure_psf = 1827.7;
    FaultConfig static_fail{};
    static_fail.static_port_blocked = true;
    const auto static_0 = inst.step(0.1, truth, act, elec, eng, env, static_fail);
    truth.static_pressure_psf = 1600.0;
    const auto static_1 = inst.step(0.1, truth, act, elec, eng, env, static_fail);
    LS_CHECK_NEAR(static_1.altimeter_ft, static_0.altimeter_ft, 0.5);

    // 4. Pitot icing in visible moisture + subzero OAT cleared by pitot heat
    inst.reset(77, 300.0);
    inst.set_airborne_warm_state();
    EnvironmentState icy_env{};
    icy_env.visible_moisture = true;
    icy_env.oat_c = -6.0;
    for (int i = 0; i < 300; ++i) {
        inst.step(0.1, truth, act, elec, eng, icy_env, faults);
    }
    LS_CHECK(inst.pitot_ice_fraction() >= 0.85);
    elec.pitot_heat_active = true;
    for (int i = 0; i < 150; ++i) {
        inst.step(0.1, truth, act, elec, eng, icy_env, faults);
    }
    LS_CHECK(inst.pitot_ice_fraction() < 0.05);
}

LS_TEST(mountain_wave_lee_135x_downdraft_in_norcal_world) {
    WorldModel world = WorldModel::norcal(
        "KPAO",
        WindModel::calm(),
        {},
        15.0,
        8.0,
        29.92,
        0.0,
        chart::SurfaceContamination::DRY,
        42,
        leftseat::test::data_dir());
    LS_CHECK(world.terrain_ptr() != nullptr);

    // Find a steep mountain slope in NorCal terrain (Santa Cruz Mtns / Diablo / Sierra grid)
    double best_lat = 0.0;
    double best_lon = 0.0;
    double best_grad = 0.0;
    double best_de = 0.0;
    double best_dn = 0.0;
    for (int lat_idx = 0; lat_idx <= 35; ++lat_idx) {
        const double lat = 37.10 + static_cast<double>(lat_idx) * 0.01;
        for (int lon_idx = 0; lon_idx <= 75; ++lon_idx) {
            const double lon = -122.35 + static_cast<double>(lon_idx) * 0.01;
            const auto [de, dn] = world.terrain_ptr()->gradient_en(chart::LatLon{lat, lon}, 1000.0);
            const double g = std::hypot(de, dn);
            if (g > best_grad) {
                best_grad = g;
                best_lat = lat;
                best_lon = lon;
                best_de = de;
                best_dn = dn;
            }
        }
    }
    LS_CHECK_MSG(best_grad >= 0.08, "Must locate steep NorCal terrain ridge for mountain wave test");

    // Wind vector strictly aligned with terrain gradient (windward upslope: w0_fps > 0)
    // Remember WindModel wind_from_true_deg is direction wind blows FROM; vector blowing TO has heading brg_to.
    // chart::wind_from_to_ne_fps uses speed blowing TO vector: let's compute exact wind_from so (ve, vn) aligns with (best_de, best_dn).
    const double brg_to_rad = std::atan2(best_de, best_dn);
    const double brg_to_deg = chart::wrap_360(brg_to_rad * chart::RAD_TO_DEG);
    const double wind_from_upslope_deg = chart::wrap_360(brg_to_deg + 180.0);
    const double wind_from_lee_deg = brg_to_deg;  // blows directly downslope (w0_fps < 0)

    const double terr_ft = world.terrain_elevation_ft(chart::LatLon{best_lat, best_lon});
    const double test_msl_ft = terr_ft + 800.0;

    world.wind = WindModel(wind_from_upslope_deg, 24.0, 0.0, 0.0, 0.0, 1);
    const auto env_upslope = world.sample_env(
        EnvSampleQuery{0.0, 800.0, chart::LatLon{best_lat, best_lon}, test_msl_ft, 100.0});

    world.wind = WindModel(wind_from_lee_deg, 24.0, 0.0, 0.0, 0.0, 1);
    const auto env_lee = world.sample_env(
        EnvSampleQuery{0.0, 800.0, chart::LatLon{best_lat, best_lon}, test_msl_ft, 100.0});

    LS_CHECK(env_upslope.orographic_vertical_fpm > 50.0);
    LS_CHECK(env_lee.orographic_vertical_fpm < -50.0);
    const double ratio =
        std::abs(env_lee.orographic_vertical_fpm) / std::abs(env_upslope.orographic_vertical_fpm);
    LS_CHECK_NEAR(ratio, 1.35, 0.02);
}

LS_TEST(structural_icing_airframe_ice_pointmass5_and_weight_cg_shift) {
    EnvironmentState env{};
    env.oat_c = -6.0;
    env.visible_moisture = true;
    FaultConfig faults{};
    faults.force_airframe_icing_rate = 0.25;  // fast controlled accumulation (0.25/sec -> 1.0 in 4s)

    SimulationConfig sim_cfg;
    sim_cfg.env = &env;
    sim_cfg.faults = &faults;
    sim_cfg.seed = 42;
    sim_cfg.noise_scale = 0.0;
    sim_cfg.warm_start = true;
    sim_cfg.fuel = FuelTankPair{18.0, 18.0};
    sim_cfg.pos = chart::LatLon{37.4611, -122.1150};
    sim_cfg.heading_true_deg = 270.0;
    sim_cfg.aircraft_root_dir = leftseat::test::aircraft_dir();
    C172PSimulation sim(sim_cfg);

    AirborneInitSpec ab_spec;
    ab_spec.pos = chart::GeoPosition{37.4611, -122.1150, 4500.0};
    ab_spec.ias_kt = 100.0;
    ab_spec.heading_true_deg = 270.0;
    ab_spec.pitch_deg = 1.0;
    ab_spec.roll_deg = 0.0;
    ab_spec.flaps_deg = 0.0;
    ab_spec.throttle = 0.72;
    ab_spec.fuel = FuelTankPair{18.0, 18.0};
    sim.reset_airborne(ab_spec);
    sim.env_mut() = env;
    sim.faults_mut() = faults;

    CockpitActuatorBus_t act = make_cruise_actuators();
    sim.step_physics(&act, std::nullopt, PhysicsStepOptions{false, false, std::nullopt, true, true});
    const double w0 = sim.truth().gross_weight_lbs;
    const double cg0 = sim.truth().cg_x_in;

    // Step 5 seconds -> airframe_ice_fraction saturates at 1.0 -> pointmass[5] adds 65.0 lbs
    for (int i = 0; i < 600; ++i) {
        sim.step_physics(
            &act, std::nullopt, PhysicsStepOptions{false, i == 599, std::nullopt, true, true});
    }

    LS_CHECK_NEAR(sim.truth().airframe_ice_fraction, 1.0, 0.01);
    LS_CHECK_NEAR(sim.truth().gross_weight_lbs - w0, 65.0, 2.0);
    LS_CHECK_MSG(std::abs(sim.truth().cg_x_in - cg0) > 0.005,
                 "AirframeIce pointmass[5] must shift CG");
}

LS_TEST(phase13_cold_battery_thermodynamics_fzra_inversion_and_nexrad) {
    // 1. Cold-soaked battery internal resistance k_R(-20 C) ~= 2.9x sags cranking voltage well below +20 C
    {
        ElectricalSystem bat_warm(1.0);
        ElectricalSystem bat_arctic(1.0);
        bat_warm.reset(1.0, 0.0, 20.0);
        bat_arctic.reset(1.0, 0.0, -20.0);

        CockpitActuatorBus_t crank_act{};
        cockpit_actuator_bus_cold_and_dark(&crank_act);
        crank_act.master_bat = 1u;
        crank_act.magneto_switch = MAG_START;
        FaultConfig no_faults{};

        const auto out_warm = bat_warm.step(0.05, crank_act, 120.0, no_faults, 20.0);
        const auto out_arctic = bat_arctic.step(0.05, crank_act, 120.0, no_faults, -20.0);
        LS_CHECK(out_arctic.bus_voltage_v < out_warm.bus_voltage_v - 3.5);
        LS_CHECK(out_arctic.bus_voltage_v >= 12.0);
    }

    // 2. Sub-zero (-20 C) O-320 requires cold priming & exhibits slow oil-gallery prime + high cold viscosity PSI,
    //    while +44 C hot-day full-power climb exceeds 450 F CHT without rich cooling climb
    {
        FaultConfig no_faults{};
        EnvironmentState cold_env{};
        cold_env.oat_c = -20.0;
        cold_env.dewpoint_c = -24.0;
        cold_env.relative_humidity = 0.65;

        LycomingO320Engine eng_cold(FuelTankPair{18.0, 18.0}, -20.0);
        CockpitActuatorBus_t act{};
        cockpit_actuator_bus_cold_and_dark(&act);
        act.master_bat = 1u;
        act.fuel_selector = FUEL_SEL_BOTH;
        act.mixture = 1.0f;
        act.throttle = 0.16f;
        act.primer_locked = 0u;
        act.primer_stroke_count = 6u;
        act.magneto_switch = MAG_START;

        ElectricalOutput elec{};
        elec.bus_voltage_v = 17.5;
        elec.starter_engaged = true;
        elec.starter_power_factor = 0.72;
        for (int i = 0; i < 180; ++i) {
            if (eng_cold.running()) {
                act.magneto_switch = MAG_BOTH;
                act.primer_locked = 1u;
                elec.starter_engaged = false;
                elec.starter_power_factor = 0.0;
                elec.bus_voltage_v = 27.8;
            }
            (void)eng_cold.step(0.05, act, elec, cold_env, no_faults, 0.0, 0.00268, 0.0);
        }
        LS_CHECK_MSG(eng_cold.running(), "-20 C O-320 must start reliably with 6 primer strokes");

        EnvironmentState hot_env{};
        hot_env.oat_c = 44.0;
        hot_env.dewpoint_c = 10.0;
        LycomingO320Engine eng_hot(FuelTankPair{18.0, 18.0}, 44.0);
        eng_hot.reset(FuelTankPair{18.0, 18.0}, 44.0, &no_faults, true);
        eng_hot.set_airborne_warm_state(1.0);
        cockpit_actuator_bus_cold_and_dark(&act);
        act.master_bat = 1u;
        act.master_alt = 1u;
        act.fuel_selector = FUEL_SEL_BOTH;
        act.magneto_switch = MAG_BOTH;
        act.throttle = 1.0f;
        act.mixture = 0.65f;  // leaned slow climb on +44 C day -> hot CHT
        elec.starter_engaged = false;
        elec.bus_voltage_v = 28.0;
        for (int i = 0; i < 1800; ++i) {
            (void)eng_hot.step(0.1, act, elec, hot_env, no_faults, 62.0, 0.00195, 0.0);
        }
        const double hot_lean_cht = eng_hot.last_output().cht_f;
        LS_CHECK_MSG(hot_lean_cht > 460.0, "+44 C slow leaned climb must drive uncapped CHT > 460 F");

        // Rich mixture + faster cooling airspeed cools CHT significantly
        act.mixture = 1.0f;
        act.throttle = 0.90f;
        for (int i = 0; i < 1200; ++i) {
            (void)eng_hot.step(0.1, act, elec, hot_env, no_faults, 96.0, 0.00195, 0.0);
        }
        LS_CHECK(eng_hot.last_output().cht_f < hot_lean_cht - 45.0);
    }

    // 3. Warm-nose VerticalAtmosphereProfile inversion -> FREEZING_RAIN + advecting convective NEXRAD cell
    {
        WorldModel world = WorldModel::norcal(
            "KPVF",
            WindModel::calm(),
            {},
            10.5,
            6.0,
            29.92,
            0.0,
            chart::SurfaceContamination::DRY,
            1302,
            leftseat::test::data_dir());
        world.vertical_profile.layers = {
            AtmosphericLayer{0.0, 0.0, std::nullopt, std::nullopt},
            AtmosphericLayer{6500.0, -5.5, std::nullopt, std::nullopt},
            AtmosphericLayer{9000.0, 7.0, std::nullopt, std::nullopt},
            AtmosphericLayer{12000.0, 0.0, std::nullopt, std::nullopt},
        };
        const auto* kpvf = world.chart_world().get_airport("KPVF");
        LS_CHECK(kpvf != nullptr);

        WeatherCell fzra;
        fzra.name = "WarmNoseFzra";
        fzra.center_lat_deg = kpvf->ref_lat_deg;
        fzra.center_lon_deg = kpvf->ref_lon_deg;
        fzra.radius_nm = 16.0;
        fzra.oat_sl_c = 15.5;
        fzra.dewpoint_sl_c = 15.1;
        fzra.cloud_base_msl_ft = 5000.0;
        fzra.cloud_top_msl_ft = 10500.0;
        fzra.visibility_sm = 1.5;
        fzra.precip_type = chart::PrecipType::RAIN;  // column phase classifier upgrades to FREEZING_RAIN!
        fzra.precip_rate_norm = 0.70;
        world.add_weather_cell(fzra);

        const auto env_fz = world.sample_env(
            EnvSampleQuery{0.0, 4000.0, chart::LatLon{kpvf->ref_lat_deg, kpvf->ref_lon_deg}, 7000.0, 88.0});
        LS_CHECK(env_fz.oat_c < -1.0);
        LS_CHECK_EQ(static_cast<int>(env_fz.precip_type), static_cast<int>(chart::PrecipType::FREEZING_RAIN));

        WeatherCell ts;
        ts.name = "MovingSquall";
        ts.center_lat_deg = 38.10;
        ts.center_lon_deg = -121.65;
        ts.radius_nm = 6.0;
        ts.drift_heading_true_deg = 90.0;
        ts.drift_speed_kt = 18.0;
        ts.is_convective = true;
        ts.nexrad_dbz = 55.0;
        ts.precip_type = chart::PrecipType::THUNDERSTORM_HAIL;
        ts.precip_rate_norm = 0.90;
        ts.cloud_top_msl_ft = 28000.0;
        world.add_weather_cell(ts);

        const auto p0 = ts.position_at(0.0);
        const auto p600 = ts.position_at(600.0);  // 10 min @ 18 kt east = 3.0 NM east
        LS_CHECK_NEAR(chart::distance_m(p0, p600) / chart::M_PER_NM, 3.0, 0.05);
        const auto nex = world.sample_fisb_nexrad(600.0);
        LS_CHECK(nex.size() >= 2u);
        bool saw_hail_ts = false;
        for (const auto& nx : nex) {
            if (nx.convective && nx.hail_likely && nx.max_dbz >= 54.0) {
                saw_hail_ts = true;
                LS_CHECK_NEAR(nx.center_lon_deg, p600.lon_deg, 1e-4);
            }
        }
        LS_CHECK(saw_hail_ts);

        // Per-airport spatial runway contaminant accumulation: localized downpour over KPAO floods KPAO
        // to STANDING_WATER (RCC 2) while clear-sky KLVK 30 NM east stays DRY (RCC 6), even if aircraft
        // flies through the KPAO rain cell enroute toward KLVK!
        auto wx_world = WorldModel::norcal(
            "KPAO",
            WindModel::calm(),
            {},
            18.0,
            15.0,
            29.92,
            0.0,
            chart::SurfaceContamination::DRY,
            1309,
            leftseat::test::data_dir());
        const auto* kpao_ap = wx_world.chart_world().get_airport("KPAO");
        const auto* klvk_ap = wx_world.chart_world().get_airport("KLVK");
        LS_CHECK(kpao_ap != nullptr && klvk_ap != nullptr);

        WeatherCell pao_rain;
        pao_rain.name = "PaoDownpour";
        pao_rain.center_lat_deg = kpao_ap->ref_lat_deg;
        pao_rain.center_lon_deg = kpao_ap->ref_lon_deg;
        pao_rain.radius_nm = 6.0;
        pao_rain.oat_sl_c = 17.0;
        pao_rain.dewpoint_sl_c = 16.5;
        pao_rain.cloud_base_msl_ft = 900.0;
        pao_rain.cloud_top_msl_ft = 9500.0;
        pao_rain.visibility_sm = 1.5;
        pao_rain.precip_type = chart::PrecipType::HEAVY_RAIN;
        pao_rain.precip_rate_norm = 0.85;
        wx_world.add_weather_cell(pao_rain);

        // Aircraft orbits in the KPAO rain cell for 110s, then arrives at clear-sky KLVK
        for (int step = 0; step <= 110; ++step) {
            (void)wx_world.sample_env(EnvSampleQuery{
                static_cast<double>(step),
                1200.0,
                chart::LatLon{kpao_ap->ref_lat_deg, kpao_ap->ref_lon_deg},
                1210.0,
                90.0});
        }
        LS_CHECK(wx_world.airport_contaminant_depth_mm("KPAO") >= 3.0);
        LS_CHECK_NEAR(wx_world.airport_contaminant_depth_mm("KLVK"), 0.0, 1e-6);

        const auto env_pao = wx_world.sample_env(EnvSampleQuery{
            111.0,
            0.0,
            chart::LatLon{kpao_ap->ref_lat_deg, kpao_ap->ref_lon_deg},
            kpao_ap->elevation_ft,
            0.0});
        const auto env_lvk = wx_world.sample_env(EnvSampleQuery{
            111.0,
            0.0,
            chart::LatLon{klvk_ap->ref_lat_deg, klvk_ap->ref_lon_deg},
            klvk_ap->elevation_ft,
            0.0});
        LS_CHECK_EQ(
            static_cast<int>(env_pao.surface_contamination),
            static_cast<int>(chart::SurfaceContamination::STANDING_WATER));
        LS_CHECK_EQ(env_pao.runway_rcc, 2u);
        LS_CHECK_EQ(
            static_cast<int>(env_lvk.surface_contamination),
            static_cast<int>(chart::SurfaceContamination::DRY));
        LS_CHECK_EQ(env_lvk.runway_rcc, 6u);
        LS_CHECK_EQ(wx_world.metar(MetarQuery{std::string("KPAO"), std::nullopt, 111.0}).runway_rcc, 2u);
        LS_CHECK_EQ(wx_world.metar(MetarQuery{std::string("KLVK"), std::nullopt, 111.0}).runway_rcc, 6u);

        // Regional FIS-B METAR datalink & cold-oil examiner guard (< 52 F)
        SimulationConfig fisb_cfg;
        fisb_cfg.seed = 42;
        fisb_cfg.noise_scale = 0.0;
        fisb_cfg.warm_start = true;
        fisb_cfg.fuel = FuelTankPair{18.0, 18.0};
        fisb_cfg.world = &wx_world;
        fisb_cfg.parking_node_id = "PARK_1";
        fisb_cfg.aircraft_root_dir = leftseat::test::data_dir() / "aircraft";
        C172PSimulation fisb_sim(fisb_cfg);
        CockpitActuatorBus_t act_pwr{};
        cockpit_actuator_bus_cold_and_dark(&act_pwr);
        act_pwr.master_bat = 1u;
        act_pwr.master_alt = 1u;
        act_pwr.avionics_master = 1u;
        std::set<std::string> seen_stations;
        for (int tick = 0; tick < 12; ++tick) {
            const auto s_out = fisb_sim.step_pilot_tick(act_pwr);
            LS_CHECK(s_out.fisb_metar.has_value() && s_out.fisb_metar->station_icao == "KPAO");
            for (const auto& rm : s_out.fisb_regional_metars) {
                seen_stations.insert(rm.station_icao);
            }
        }
        LS_CHECK_MSG(seen_stations.size() >= 6u,
                     "FIS-B regional METAR uplink must report multiple regional NorCal stations within 95 NM");

        CheckrideExaminer cold_exam(*kpao_ap);
        SimTruthState cold_truth{};
        cold_truth.engine_running = true;
        cold_truth.weight_on_wheels = true;
        cold_truth.oil_temp_f = 46.0;  // 46 F < 52 F COLD_OIL_MIN_TEMP_F
        cold_truth.rpm = 1850.0;
        cold_truth.oil_pressure_psi = 88.0;
        for (int k = 0; k < 25; ++k) {
            cold_truth.sim_time_s = 0.1 * static_cast<double>(k + 1);
            cold_exam.update(cold_truth, act_pwr, 0.1, chart::FlightPhase::PostStartCheck);
        }
        const auto cold_rep = cold_exam.snapshot();
        bool found_cold_oil_viol = false;
        for (const auto& v : cold_rep.violations) {
            if (v.code == chart::ViolationCode::COLD_OIL_RPM_ABUSE) {
                found_cold_oil_viol = true;
                LS_CHECK(v.message.find("< 52 F") != std::string::npos);
            }
        }
        LS_CHECK(found_cold_oil_viol);
    }
}

LS_TEST(sim_typed_domain_apis_and_examiner_invariants) {
    // 1. CrosswindSpec with LateralDirection
    const WindModel right_xw = WindModel::crosswind_for_runway(CrosswindSpec{
        310.0, 12.0, 3.0, chart::LateralDirection::RIGHT, 2.0, 0.0, 0.0, 42});
    const WindModel left_xw = WindModel::crosswind_for_runway(CrosswindSpec{
        310.0, 12.0, 3.0, chart::LateralDirection::LEFT, 2.0, 0.0, 0.0, 42});
    LS_CHECK(std::abs(chart::heading_diff_deg(right_xw.wind_from_true_deg, left_xw.wind_from_true_deg)) > 90.0);

    // 2. OwnshipKinematics + compute_adsb_threat_level -> TrafficAlertLevel
    LsfbAdsbEntry_t headon{};
    headon.lat_deg = 37.5000;
    headon.lon_deg = -122.1000;
    headon.alt_msl_ft = 3500.0f;
    headon.groundspeed_kt = 100.0f;
    headon.track_deg = 180.0f;
    headon.vertical_rate_fpm = 0.0f;
    const OwnshipKinematics own{
        chart::GeoPosition{37.4920, -122.1000, 3500.0},
        100.0,
        0.0,
        0.0,
    };
    const auto alert = compute_adsb_threat_level(own, headon);
    LS_CHECK_EQ(static_cast<int>(alert), static_cast<int>(chart::TrafficAlertLevel::RA));

    // 3. VorToFrom & SurfaceType helpers
    LS_CHECK_EQ(static_cast<int>(chart::VorToFrom::TO), 1);
    LS_CHECK_EQ(static_cast<int>(chart::VorToFrom::FROM), 2);
    LS_CHECK_EQ(
        static_cast<int>(chart::surface_to_lsfb(chart::SurfaceType::WATER)),
        static_cast<int>(LSFB_SURF_WATER));

    // 4. Examiner !pilot_phase.has_value() && truth.weight_on_wheels ground-ops check
    const auto kpao = chart::build_kpao_airport();
    CheckrideExaminer no_phase_exam(kpao);
    SimTruthState wow_truth{};
    wow_truth.sim_time_s = 1.0;
    wow_truth.weight_on_wheels = true;
    wow_truth.lat_deg = kpao.ref_lat_deg;
    wow_truth.lon_deg = kpao.ref_lon_deg;
    CockpitActuatorBus_t act{};
    cockpit_actuator_bus_cold_and_dark(&act);
    no_phase_exam.update(wow_truth, act, 0.1, std::nullopt);
    LS_CHECK(no_phase_exam.snapshot().metrics.started_cold_and_dark);

    // 5. Scenario catalog typed profiles & SimSession enums
    const auto* efato = find_live_scenario("efato_kpao_350ft");
    LS_CHECK(efato != nullptr && efato->timed_trigger.has_value());
    if (efato && efato->timed_trigger.has_value()) {
        const auto& trig = *efato->timed_trigger;
        LS_CHECK_EQ(static_cast<int>(trig.type), static_cast<int>(TimedTriggerType::ALT_AGL_FT));
        LS_CHECK(trig.chaos == ChaosFaultId::KILL_ENGINE);
    }

    const auto* soft = find_live_scenario("o22_columbia_soft_field_turf_gate_to_gate");
    LS_CHECK(soft != nullptr);
    LS_CHECK(soft->field_ops_mode == chart::FieldOpsMode::SOFT_FIELD);

    const auto* gauntlet = find_live_scenario("enroute_far91113_headon_and_crossing_xc");
    LS_CHECK(gauntlet != nullptr);
    LS_CHECK(gauntlet->traffic_profile == TrafficProfileId::FAR91113_GAUNTLET_KLVK_KMOD);

    const auto* imc = find_live_scenario("imc_ksjc_ils");
    LS_CHECK(imc != nullptr);
    LS_CHECK(imc->weather_profile == WeatherProfileId::SAN_JOSE_IMC);

    SimSession session("airborne_bay_cruise", {}, leftseat::test::data_dir(), leftseat::test::aircraft_dir());
    LS_CHECK(session.control_mode() == chart::ControlMode::AUTONOMOUS);
    LS_CHECK(session.esp_policy() == chart::EspPolicy::ENABLED);
    LS_CHECK(session.set_esp_policy(chart::EspPolicy::DISABLED) == chart::EspPolicy::DISABLED);
    LS_CHECK(session.set_control_mode(chart::ControlMode::MANUAL));
    LS_CHECK(session.control_mode() == chart::ControlMode::MANUAL);
    LS_CHECK(session.inject_chaos(ChaosFaultId::FAIL_VACUUM));
    LS_CHECK((session.active_faults_mask() & (1u << 2)) != 0u);
    session.step_n(2, StepPolicy::FORCE);
    const auto frame = session.build_lsfb_frame(FrameDetail::FULL_TLV, StreamMode::LIVE);
    LS_CHECK(frame.size() >= sizeof(LsfbHeader_t));
    const auto world_bytes = session.build_lswb_world(WorldCatalogMode::INCLUDE_SCENARIOS);
    LS_CHECK(!world_bytes.empty());
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_sim_physics");
}
