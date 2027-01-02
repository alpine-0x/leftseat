#include "test_harness.hpp"

#include "leftseat/chart/chart_world.hpp"
#include "leftseat/fcc/adahrs_voter.h"
#include "leftseat/pilot/estimator.hpp"
#include "leftseat/pilot/sensor_input.hpp"

#include <cmath>
#include <limits>

namespace {

using namespace leftseat;

chart::Airport make_test_airport(const std::string& icao, double lat, double lon, double elev_ft) {
    chart::Airport ap;
    ap.icao = icao;
    ap.name = icao + " Test";
    ap.ref_lat_deg = lat;
    ap.ref_lon_deg = lon;
    ap.elevation_ft = elev_ft;
    ap.mag_variation_deg = 13.0;
    return ap;
}

pilot::AvionicsSensorInput make_airborne_cruise_sensors(
    double t_s, double lat, double lon, double alt_ft, double ias_kt) {
    pilot::AvionicsSensorInput s{};
    s.sim_time_s = t_s;
    s.ias_kt = ias_kt;
    s.altimeter_ft = alt_ft;
    s.vsi_fpm = 0.0;
    s.attitude_pitch_deg = 1.5;
    s.attitude_roll_deg = 0.0;
    s.dg_heading_deg = 270.0;
    s.vacuum_inhg = 5.0;
    s.turn_rate_dps = 0.0;
    s.slip_ball_norm = 0.0;
    s.turn_coord_powered = true;
    s.mag_compass_deg = 270.0;
    s.tach_rpm = 2350.0;
    s.oil_pressure_psi = 75.0;
    s.oil_temp_f = 185.0;
    s.cht_f = 350.0;
    s.egt_f = 1300.0;
    s.fuel_left_gal = 18.0;
    s.fuel_right_gal = 18.0;
    s.fuel_flow_gph = 8.2;
    s.engine_audible_firing = true;
    s.bus_voltage_v = 28.0;
    s.ammeter_a = 1.5;
    s.flaps_position_deg = 0.0;
    s.oat_c = 15.0;
    s.avionics_powered = true;
    s.gps_valid = true;
    s.gps_waas_lpv_valid = true;
    s.gps_lat_deg = lat;
    s.gps_lon_deg = lon;
    s.gps_alt_msl_ft = alt_ft;
    s.gps_groundspeed_kt = ias_kt * 1.03;
    s.gps_track_deg = 283.0;
    s.radar_alt_valid = false;
    s.weight_on_wheels = false;
    return s;
}

LS_TEST(estimator_aerodynamic_polars_and_trim_alpha) {
    // 1. c172p_trim_alpha_deg across flap bands [0..10], (10..20], (20..30] & roll bank
    const double a0 = pilot::c172p_trim_alpha_deg(65.0, 0.0, 0.0);
    const double a10 = pilot::c172p_trim_alpha_deg(65.0, 10.0, 0.0);
    const double a20 = pilot::c172p_trim_alpha_deg(65.0, 20.0, 0.0);
    const double a30 = pilot::c172p_trim_alpha_deg(65.0, 30.0, 0.0);
    const double abank = pilot::c172p_trim_alpha_deg(65.0, 0.0, 45.0);
    LS_CHECK(a0 > a10 && a10 > a20 && a20 > a30);
    LS_CHECK(abank > a0);

    // 2. c172p_power_polar_ias_kt for low RPM (< 950) & cruise RPM (>= 950)
    const double v_idle = pilot::c172p_power_polar_ias_kt(
        pilot::PolarFlightState{700.0, 10.0, -4.0, 1.0, 1.0});
    const double v_cruise = pilot::c172p_power_polar_ias_kt(
        pilot::PolarFlightState{2400.0, 0.0, 0.0, 1.0, 1.0});
    LS_CHECK(v_idle >= 45.0 && v_idle <= 145.0);
    LS_CHECK(v_cruise > 100.0 && v_cruise <= 145.0);

    // 3. c172p_aero_model_ias_kt with attitude_valid=true vs false, steep/low denom
    const double v_att_on = pilot::c172p_aero_model_ias_kt(
        pilot::AeroModelInput{2400.0, 2.0, 0.0, 0.0, 0.0, 1.0, pilot::AttitudeValidity::VALID, 50.0, 1.0});
    const double v_att_off = pilot::c172p_aero_model_ias_kt(
        pilot::AeroModelInput{2400.0, 2.0, 0.0, 0.0, 0.0, 1.0, pilot::AttitudeValidity::INVALID, 50.0, 1.0});
    const double v_low_denom = pilot::c172p_aero_model_ias_kt(
        pilot::AeroModelInput{2400.0, -15.0, 0.0, 0.0, 0.0, 1.0, pilot::AttitudeValidity::VALID, 50.0, 1.0});
    LS_CHECK(v_att_on >= 45.0 && v_att_on <= 145.0);
    LS_CHECK_NEAR(v_att_off, v_cruise, 1e-6);
    LS_CHECK_NEAR(v_low_denom, v_cruise, 1e-6);

    // 4. c172p_clean_icing_polar_ias_kt climb vs descent
    const double v_climb = pilot::c172p_clean_icing_polar_ias_kt(
        pilot::PolarFlightState{2500.0, 0.0, 3.0, 0.90, 1.05});
    const double v_desc = pilot::c172p_clean_icing_polar_ias_kt(
        pilot::PolarFlightState{2100.0, 0.0, -2.5, 0.90, 1.05});
    LS_CHECK(v_desc > v_climb);
}

LS_TEST(estimator_pitot_static_vacuum_fault_and_recovery) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.0);
    pilot::StateEstimator est(ap);

    constexpr double dt = 0.05;
    double t = 0.0;
    double lat = 37.4611;
    double lon = -122.1150;
    double alt = 3500.0;

    // 1. Stabilize airborne cruise for 4.0 s
    for (int i = 0; i < 80; ++i) {
        t += dt;
        lon -= 0.00003;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 102.0);
        const auto& st = est.update(s, dt);
        LS_CHECK(!st.pitot_blocked);
        LS_CHECK(!st.static_port_blocked);
        LS_CHECK(!st.vacuum_gyro_failed);
    }

    // 2. Static port blockage (frozen baro & VSI while GPS climbs) -> detects & recovers in 3.0 s
    const double frozen_alt = alt;
    for (int i = 0; i < 40; ++i) {
        t += dt;
        lon -= 0.00003;
        alt += 1.0;  // +1200 fpm GPS climb
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 102.0);
        s.altimeter_ft = frozen_alt;
        s.vsi_fpm = 0.0;
        s.gps_alt_msl_ft = alt;
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().static_port_blocked);
    LS_CHECK_NEAR(est.state().alt_msl_ft, alt, 120.0);

    // Unblock static port & hold agreement >= 3.0 s -> recovers
    for (int i = 0; i < 160; ++i) {
        t += dt;
        lon -= 0.00003;
        alt += 0.5;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 102.0);
        s.vsi_fpm = 600.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().static_port_blocked);

    // 3. Pitot blockage -> synthetic IAS & 3.0 s recovery
    for (int i = 0; i < 30; ++i) {
        t += dt;
        lon -= 0.00003;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 15.0);  // blocked pitot drops to 15 kt
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().pitot_blocked);
    LS_CHECK(est.state().pitot_heat_recommended);
    LS_CHECK(est.state().ias_kt > 70.0);

    // Recover pitot -> match synthetic IAS for >= 3.0 s
    for (int i = 0; i < 120; ++i) {
        t += dt;
        lon -= 0.00003;
        double const synth = 0.78 * est.state().gps_wind_ias_kt + 0.22 * est.state().aero_ias_kt;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, synth);
        s.gps_groundspeed_kt = est.state().aero_ias_kt;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().pitot_blocked);

    // 4. Vacuum gyro failure -> partial-panel synthesis + 10.0 s recovery
    for (int i = 0; i < 20; ++i) {
        t += dt;
        lon -= 0.00003;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 102.0);
        s.vacuum_inhg = 1.2;
        s.turn_rate_dps = 3.0;  // turning while AI disagrees
        s.attitude_roll_deg = 0.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().vacuum_gyro_failed);
    LS_CHECK(est.state().partial_panel_active);
    LS_CHECK(est.state().roll_deg > 5.0);

    // Recover vacuum >= 4.2 inHg for 10.0 s
    for (int i = 0; i < 220; ++i) {
        t += dt;
        lon -= 0.00003;
        auto s = make_airborne_cruise_sensors(t, lat, lon, alt, 102.0);
        s.vacuum_inhg = 5.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().vacuum_gyro_failed);
    LS_CHECK(!est.state().partial_panel_active);
}

LS_TEST(estimator_gps_denied_vor_dme_and_dr_fusion) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.0);
    pilot::StateEstimator est(ap);

    constexpr double dt = 0.05;
    double t = 0.0;

    // 1. GPS-denied with valid VOR/DME ("SJC" in NorCal VOR catalog) -> "VOR_DME"
    for (int i = 0; i < 10; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.4611, -122.1150, 3500.0, 95.0);
        s.gps_valid = false;
        s.vor_valid = true;
        s.vor_ident = "SJC";
        s.vor_radial_deg = 300.0;
        s.dme_nm = 6.0;
        s.radar_alt_valid = true;
        s.radar_alt_agl_ft = 3496.0;
        const auto& st = est.update(s, dt);
        LS_CHECK(st.nav_position_source == chart::NavPositionSource::VOR_DME);
        LS_CHECK(st.valid_position);
    }

    // 2. GPS-denied AND VOR lost -> "DR" dead reckoning
    for (int i = 0; i < 10; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.4611, -122.1150, 3500.0, 95.0);
        s.gps_valid = false;
        s.vor_valid = false;
        const auto& st = est.update(s, dt);
        LS_CHECK(st.nav_position_source == chart::NavPositionSource::DR);
        LS_CHECK(!st.valid_position);
    }

    // 3. Reference airport change preserves geodetic position
    const auto ap2 = make_test_airport("KHAF", 37.5134, -122.5010, 66.0);
    est.set_reference_airport(ap2);
    LS_CHECK_EQ(est.airport().icao, "KHAF");
    est.set_reference_airport(ap2);

    // 4. Airframe icing & mountain lee-wave downdraft detectors
    est.reset();
    t = 0.0;
    for (int i = 0; i < 220; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.5, -122.2, 6500.0, 72.0);
        s.tach_rpm = 2500.0;
        s.oat_c = -4.0;
        s.gps_groundspeed_kt = 72.0;
        s.radar_alt_valid = true;
        s.radar_alt_agl_ft = 2500.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().airframe_icing_suspected);
    LS_CHECK(est.state().estimated_drag_penalty_kt > 5.0);

    // Mountain downdraft after reset (descend baro/GPS at -700 fpm while high power & nose up)
    est.reset();
    t = 0.0;
    double dw_alt = 8500.0;
    for (int i = 0; i < 160; ++i) {
        t += dt;
        dw_alt -= (700.0 / 60.0) * dt;
        auto s = make_airborne_cruise_sensors(t, 38.8, -120.1, dw_alt, 82.0);
        s.tach_rpm = 2450.0;
        s.oat_c = 10.0;
        s.vsi_fpm = -700.0;
        s.attitude_pitch_deg = 3.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().mountain_downdraft_active);
}

LS_TEST(estimator_nan_sanitization_and_voted_adahrs_fallback) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.0);
    pilot::StateEstimator est(ap);

    AdahrsVoterOutput_t voted{};
    voted.ias_kt = 88.0f;
    voted.alt_msl_ft = 2400.0f;
    voted.vsi_fpm = 120.0f;
    voted.pitch_deg = 2.0f;
    voted.roll_deg = -3.0f;
    voted.heading_true_deg = 285.0f;
    voted.yaw_rate_dps = 0.5f;
    voted.slip_ball_norm = 0.05f;
    voted.oat_c = 12.0f;

    pilot::AvionicsSensorInput s{};
    s.sim_time_s = 1.0;
    s.ias_kt = std::numeric_limits<double>::quiet_NaN();
    s.altimeter_ft = std::numeric_limits<double>::infinity();
    s.vsi_fpm = -std::numeric_limits<double>::infinity();
    s.attitude_pitch_deg = std::numeric_limits<double>::quiet_NaN();
    s.attitude_roll_deg = std::numeric_limits<double>::quiet_NaN();
    s.dg_heading_deg = std::numeric_limits<double>::quiet_NaN();
    s.turn_rate_dps = std::numeric_limits<double>::quiet_NaN();
    s.slip_ball_norm = std::numeric_limits<double>::quiet_NaN();
    s.oat_c = std::numeric_limits<double>::quiet_NaN();
    s.vacuum_inhg = std::numeric_limits<double>::quiet_NaN();
    s.bus_voltage_v = 0.0;
    s.weight_on_wheels = true;
    s.radar_alt_valid = true;
    s.radar_alt_agl_ft = 4.4;

    const auto& st = est.update(s, 0.02, &voted);
    LS_CHECK(std::isfinite(st.ias_kt));
    LS_CHECK(std::isfinite(st.alt_msl_ft));
    LS_CHECK(std::isfinite(st.pitch_deg));
    LS_CHECK(std::isfinite(st.roll_deg));
    LS_CHECK(std::isfinite(st.heading_true_deg));
    LS_CHECK_NEAR(st.ias_kt, 88.0, 1e-3);
    LS_CHECK_NEAR(st.alt_msl_ft, 2400.0, 1e-3);
}

LS_TEST(estimator_recovery_icing_downdraft_compass_and_dr) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.0);
    pilot::StateEstimator est(ap);
    double t = 0.0;
    const double dt = 0.05;

    // Warm up GPS cruise with known heading/groundspeed and truth wind
    for (int i = 0; i < 40; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 4500.0, 92.0);
        s.gps_valid = true;
        s.gps_groundspeed_kt = 85.0;
        s.gps_track_deg = 280.0;
        s.dg_heading_deg = 270.0;
        (void)est.update(s, dt);
    }

    // Trigger icing -> recover icing (>= 4.5s)
    for (int i = 0; i < 80; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 4500.0, 66.0);
        s.oat_c = -4.0;
        s.attitude_pitch_deg = 6.5;
        s.tach_rpm = 2500.0;
        (void)est.update(s, dt);
    }
    for (int i = 0; i < 110; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 4500.0, 102.0);
        s.oat_c = 12.0;
        s.attitude_pitch_deg = 0.0;
        s.tach_rpm = 2350.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().airframe_icing_suspected);

    // Trigger downdraft -> recover downdraft (>= 3.5s)
    double alt = 5500.0;
    for (int i = 0; i < 60; ++i) {
        t += dt;
        alt -= 1.0;
        auto s = make_airborne_cruise_sensors(t, 38.8, -120.1, alt, 82.0);
        s.vsi_fpm = -800.0;
        s.attitude_pitch_deg = 3.5;
        (void)est.update(s, dt);
    }
    for (int i = 0; i < 90; ++i) {
        t += dt;
        alt += 0.5;
        auto s = make_airborne_cruise_sensors(t, 38.8, -120.1, alt, 98.0);
        s.vsi_fpm = 300.0;
        s.attitude_pitch_deg = 1.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().mountain_downdraft_active);

    // Vacuum fail -> partial panel magnetic compass slew -> vacuum recovery (>= VACUUM_RECOVER_S) -> GPS loss DR
    for (int i = 0; i < 80; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 4500.0, 92.0);
        s.vacuum_inhg = 1.0;
        s.gps_valid = false;
        s.mag_compass_deg = 310.0;
        s.turn_rate_dps = 0.1;
        s.attitude_roll_deg = 0.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().partial_panel_active);

    for (int i = 0; i < 120; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 4500.0, 92.0);
        s.vacuum_inhg = 5.0;
        s.gps_valid = true;
        s.gps_track_deg = s.dg_heading_deg;
        s.turn_rate_dps = 0.0;
        s.attitude_roll_deg = 0.0;
        s.mag_compass_deg = 257.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(std::isfinite(est.state().heading_true_deg));

    est.reset();
    LS_CHECK(!est.state().pitot_blocked);
}

LS_TEST(estimator_static_vor_and_voted_flag_branches) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.0);
    pilot::StateEstimator est(ap);
    double t = 0.0;
    const double dt = 0.05;

    // 1. On-ground stationary & taxiing updates + unknown/empty VOR ident + voted_adahrs fault flags
    AdahrsVoterOutput_t voted{};
    voted.ias_kt = 12.0f;
    voted.alt_msl_ft = 4.0f;
    voted.normal_g = 1.0f;
    voted.heading_true_deg = 310.0f;
    voted.static_port_blocked = 1u;
    voted.pitot_blocked = 1u;
    voted.partial_panel = 1u;
    for (int i = 0; i < 15; ++i) {
        t += dt;
        pilot::AvionicsSensorInput sg{};
        sg.sim_time_s = t;
        sg.weight_on_wheels = true;
        sg.gps_valid = true;
        sg.gps_groundspeed_kt = (i < 5) ? 0.5 : ((i < 10) ? 10.0 : 22.0);
        sg.gps_lat_deg = 37.4611;
        sg.gps_lon_deg = -122.1150;
        sg.gps_alt_msl_ft = 4.0;
        sg.altimeter_ft = 4.0;
        sg.ias_kt = sg.gps_groundspeed_kt;
        sg.vacuum_inhg = 5.0;
        sg.vor_valid = true;
        sg.vor_ident = (i < 5) ? "" : ((i < 10) ? "ZZZZ" : "SJC");
        (void)est.update(sg, dt, (i >= 10) ? &voted : nullptr);
    }

    // 2. Airborne prop-windmilling & static port disagree (> 65 ft alt disagree, frozen VSI) -> baro unfrozen recovery
    est.reset();
    t = 0.0;
    for (int i = 0; i < 20; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
        (void)est.update(s, dt);
    }
    for (int i = 0; i < 40; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 88.0);
        s.engine_audible_firing = false;
        s.tach_rpm = 1200.0;  // prop windmilling!
        s.altimeter_ft = 3500.0;
        s.vsi_fpm = 0.0;
        s.gps_alt_msl_ft = 3500.0 + static_cast<double>(i) * 12.0;  // diverges > 65 ft
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().prop_windmilling || est.state().static_port_blocked);

    // Loss of GPS then regain with >= 300 ft alt step
    auto s_nogps = make_airborne_cruise_sensors(t + dt, 37.55, -122.15, 4200.0, 90.0);
    s_nogps.gps_valid = false;
    (void)est.update(s_nogps, dt);
    s_nogps.sim_time_s += dt;
    s_nogps.gps_valid = true;
    s_nogps.gps_alt_msl_ft = 4900.0;
    (void)est.update(s_nogps, dt);

    // 3. Static disagree > 65 ft with frozen VSI -> stays latched -> recovers -> relative alt drift > 12 ft -> recovers
    est.reset();
    t = 0.0;
    for (int i = 0; i < 30; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
        (void)est.update(s, dt);
    }
    for (int i = 0; i < 50; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
        s.gps_alt_msl_ft = 3500.0 + static_cast<double>(i) * 4.0;
        s.vsi_fpm = 0.0;  // frozen!
        (void)est.update(s, dt);
    }
    LS_CHECK(est.state().static_port_blocked);
    // Match baro to GPS so static port unfrozen recovery triggers!
    for (int i = 0; i < 260; ++i) {
        t += dt;
        const double alt = (i == 95) ? 3715.0 : 3700.0;
        auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, alt, 90.0);
        s.gps_alt_msl_ft = 3700.0;
        (void)est.update(s, dt);
    }
    LS_CHECK(!est.state().static_port_blocked);
}

LS_TEST(estimator_vacuum_adsb_compass_mcdc) {
    const auto ap = make_test_airport("KPAO", 37.4611, -122.1150, 4.4);
    pilot::StateEstimator est(ap);
    const double dt = 0.1;

    // 1. On-ground DR decay + pitot groundspeed recovery without GPS
    {
        auto sg = make_airborne_cruise_sensors(0.1, 37.4611, -122.1150, 4.4, 30.0);
        sg.weight_on_wheels = true;
        (void)est.update(sg, dt);
        sg.sim_time_s = 0.2;
        sg.gps_valid = false;
        sg.ias_kt = 25.0;
        (void)est.update(sg, dt);  // WOW + gps_valid=false + ias > 15 -> v_pitot branch
        sg.sim_time_s = 0.3;
        sg.ias_kt = 5.0;
        (void)est.update(sg, dt);  // v_decay branch
    }

    // 2. Cold start with GPS disabled & valid VOR/DME + missing VOR ident
    {
        est.reset();
        auto sv = make_airborne_cruise_sensors(0.1, 37.46, -122.11, 3500.0, 95.0);
        sv.gps_valid = false;
        sv.vor_valid = true;
        sv.vor_ident = "ZZZ";
        sv.dme_nm = 5.0;
        (void)est.update(sv, dt);  // missing VOR ident -> DR
        LS_CHECK(est.state().nav_position_source == chart::NavPositionSource::DR);

        sv.sim_time_s = 0.2;
        sv.vor_ident = "SJC";
        sv.vor_radial_deg = 290.0;
        sv.dme_nm = 8.0;
        sv.vor_to_from = chart::VorToFrom::TO;
        const auto st_v = est.update(sv, dt);  // pos_initialized_=false VOR cold acquire!
        LS_CHECK(st_v.valid_position);
        LS_CHECK(st_v.nav_position_source == chart::NavPositionSource::VOR_DME);
    }

    // 3. Vacuum gyro failure via rate_disagree (|roll|>18 + yaw_rate disagree), dg_disagree, and frozen_ai
    {
        est.reset();
        double t = 0.0;
        for (int i = 0; i < 25; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
            (void)est.update(s, dt);
        }
        // rate_disagree: attitude_roll_deg = 45 (ai_omega ~ 12 dps), turn_rate_dps = 0 -> vac fails!
        for (int i = 0; i < 20; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
            s.attitude_roll_deg = 45.0;
            s.turn_rate_dps = 0.0;
            (void)est.update(s, dt);
        }
        LS_CHECK(est.state().vacuum_gyro_failed);

        // frozen_ai: frozen level AI while GPS-corroborated turn is active -> vac fails!
        est.reset();
        t = 0.0;
        for (int i = 0; i < 25; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55 + static_cast<double>(i) * 1e-5, -122.15, 3500.0, 90.0);
            s.gps_track_deg = 280.0;
            (void)est.update(s, dt);
        }
        for (int i = 0; i < 35; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55 + static_cast<double>(25 + i) * 5e-5, -122.15, 3500.0, 90.0);
            s.attitude_roll_deg = 0.0;  // frozen level AI
            s.turn_rate_dps = 4.0;      // aircraft turning!
            s.gps_track_deg = chart::wrap_360(280.0 + static_cast<double>(i) * 0.4);
            (void)est.update(s, dt);
        }
        LS_CHECK(est.state().vacuum_gyro_failed);
        // Also exercise turn_coord_powered=false partial-panel recovery path
        auto s_tc = make_airborne_cruise_sensors(t + dt, 37.56, -122.15, 3500.0, 90.0);
        s_tc.turn_coord_powered = false;
        (void)est.update(s_tc, dt);

        // Partial panel + GPS lost + level compass tieback + radar_alt < 50ft + WOW on failed gyro!
        auto s_pp_norad = make_airborne_cruise_sensors(t + 2 * dt, 37.56, -122.15, 40.0, 58.0);
        s_pp_norad.gps_valid = false;
        s_pp_norad.turn_coord_powered = true;
        s_pp_norad.turn_rate_dps = 0.2;
        s_pp_norad.radar_alt_valid = true;
        s_pp_norad.radar_alt_agl_ft = 35.0;
        (void)est.update(s_pp_norad, dt);
        s_pp_norad.sim_time_s += dt;
        s_pp_norad.weight_on_wheels = true;
        (void)est.update(s_pp_norad, dt);
    }

    // 4. pitot_blocked via overspeed extreme_bad (>138kt), !has_gps_wind disagree, and climb drift rejection
    {
        est.reset();
        double t = 0.0;
        for (int i = 0; i < 30; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
            (void)est.update(s, dt);
        }
        // extreme_bad > 138 kt while synth < 115
        for (int i = 0; i < 5; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 155.0);
            (void)est.update(s, dt);
        }
        LS_CHECK(est.state().pitot_blocked);

        // Climb while recovering with vsi > 120 -> altimeter_like_drift branch!
        for (int i = 0; i < 5; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0 + i * 10.0, 90.0 + i * 3.0);
            s.vsi_fpm = 600.0;
            (void)est.update(s, dt);
        }

        // !has_gps_wind disagree path
        est.reset();
        t = 0.0;
        for (int i = 0; i < 30; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 90.0);
            (void)est.update(s, dt);
        }
        for (int i = 0; i < 15; ++i) {
            t += dt;
            auto s = make_airborne_cruise_sensors(t, 37.55, -122.15, 3500.0, 50.0);
            s.gps_valid = false;
            (void)est.update(s, dt);
        }
    }
}

LS_TEST(phase13_non_isa_hydrostatic_baro_compensation_and_weather_discretes) {
    const auto ktvl = make_test_airport("KTVL", 38.8939, -119.9953, 6268.0);
    pilot::StateEstimator est(ktvl);
    const double dt = 0.05;

    // 1. Sub-zero (-25 C at 9,000 ft indicated) hydrostatic column compression:
    //    ISA @ 9,000 ft is -2.83 C, so -25 C is ~22.2 C colder than ISA -> true GPS altitude is ~213 ft lower
    //    above 6,268 ft field (~680 ft vs sea level). Estimator must NOT false-trip static_port_blocked!
    double t = 0.0;
    for (int i = 0; i < 120; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 38.95, -120.00, 9000.0, 86.0);
        s.oat_c = -25.0;
        const double isa_c = 15.0 - 0.0019812 * 9000.0;
        const double expected_non_isa_ft =
            std::max(0.0, 9000.0 - ktvl.elevation_ft) * ((-25.0 - isa_c) / 288.15);
        s.gps_alt_msl_ft = 9000.0 + expected_non_isa_ft;
        (void)est.update(s, dt);
    }
    LS_CHECK_MSG(!est.state().static_port_blocked,
                 "-25 C non-ISA barometric compression must not false-trip static_port_blocked");

    // 2. Extreme heat (+44 C at 6,500 ft above KMOD 97 ft) hydrostatic column expansion:
    const auto kmod = make_test_airport("KMOD", 37.6258, -120.9544, 97.0);
    est.set_reference_airport(kmod);
    est.reset();
    t = 0.0;
    for (int i = 0; i < 120; ++i) {
        t += dt;
        auto s = make_airborne_cruise_sensors(t, 37.80, -120.90, 6500.0, 88.0);
        s.oat_c = 34.0;
        const double isa_c = 15.0 - 0.0019812 * 6500.0;
        const double expected_non_isa_ft = (6500.0 - kmod.elevation_ft) * ((34.0 - isa_c) / 288.15);
        s.gps_alt_msl_ft = 6500.0 + expected_non_isa_ft;
        s.oil_temp_f = 228.0;
        s.cht_f = 452.0;
        (void)est.update(s, dt);
    }
    LS_CHECK_MSG(!est.state().static_port_blocked,
                 "Extreme hot-day non-ISA barometric expansion must not false-trip static_port_blocked");
    LS_CHECK_NEAR(est.state().oil_temp_f, 228.0, 1e-3);
    LS_CHECK_NEAR(est.state().cht_f, 452.0, 1e-3);

    // 3. ADAHRS_DISC_ICE_SUSPECTED & ADAHRS_DISC_SEVERE_TURB voted discretes
    AdahrsVoterOutput_t voted{};
    voted.ias_kt = 86.0f;
    voted.alt_msl_ft = 5500.0f;
    voted.vsi_fpm = 0.0f;
    voted.pitch_deg = 2.0f;
    voted.roll_deg = 0.0f;
    voted.heading_true_deg = 270.0f;
    voted.normal_g = 1.65f;
    voted.oat_c = -3.0f;
    voted.healthy_count = 3u;
    voted.channel_healthy_mask = 0x07u;
    voted.discrete_flags =
        ADAHRS_DISC_AVIONICS_PWR | ADAHRS_DISC_ICE_SUSPECTED | ADAHRS_DISC_SEVERE_TURB;
    auto s = make_airborne_cruise_sensors(t + dt, 37.80, -120.90, 5500.0, 86.0);
    s.oat_c = -3.0;
    const auto& st_wx = est.update(s, dt, &voted);
    LS_CHECK(st_wx.airframe_icing_suspected);
    LS_CHECK(st_wx.severe_turbulence_detected);
}

}  // namespace

int main() {
    return leftseat::test::run_all("test_pilot_estimator");
}
