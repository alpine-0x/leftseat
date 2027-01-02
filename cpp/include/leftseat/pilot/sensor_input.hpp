#pragma once

#include "leftseat/bus/actuator_bus.h"
#include "leftseat/bus/arinc429.h"
#include "leftseat/bus/lsrb_protocol.h"
#include "leftseat/chart/airport.hpp"
#include "leftseat/chart/domain_types.hpp"
#include "leftseat/chart/radio.hpp"
#include "leftseat/fcc/gfc_modes.h"

#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace leftseat::pilot {

struct FisbMetar {
    std::string station_icao;
    double wind_dir_deg = 0.0;
    double wind_speed_kt = 0.0;
    double wind_gust_kt = 0.0;
    double visibility_sm = 10.0;
    double ceiling_agl_ft = 12000.0;
    double oat_c = 15.0;
    double dewpoint_c = 5.0;
    double altimeter_inhg = 29.92;
    chart::PrecipType precip_type = chart::PrecipType::NONE;
    double precip_rate_mm_hr = 0.0;
    std::uint8_t runway_rcc = 6;
    chart::SurfaceContamination surface_contamination = chart::SurfaceContamination::DRY;
    bool thunderstorm_vicinity = false;
};

struct AvionicsSensorInput {
    double sim_time_s = 0.0;

    // Triplex ADAHRS bus (Sim -> FCC & Pilot)
    TriplexAdahrsBus_t adahrs{};
    bool has_adahrs = false;

    // Pitot-Static Six-Pack instruments
    double ias_kt = 0.0;
    double altimeter_ft = 0.0;
    double vsi_fpm = 0.0;

    // Vacuum-driven gyros
    double attitude_pitch_deg = 0.0;
    double attitude_roll_deg = 0.0;
    double dg_heading_deg = 0.0;
    double vacuum_inhg = 0.0;

    // Electric Turn Coordinator (28V DC)
    double turn_rate_dps = 0.0;
    double slip_ball_norm = 0.0;
    bool turn_coord_powered = false;

    // Magnetic compass
    double mag_compass_deg = 0.0;

    // Engine & fuel gauges
    double tach_rpm = 0.0;
    double oil_pressure_psi = 0.0;
    double oil_temp_f = 59.0;
    double cht_f = 59.0;
    double egt_f = 59.0;
    double fuel_left_gal = 0.0;
    double fuel_right_gal = 0.0;
    double fuel_flow_gph = 0.0;
    double engine_roughness_g = 0.0;
    bool engine_audible_firing = false;

    // Electrical gauges & annunciators
    double bus_voltage_v = 0.0;
    double ammeter_a = 0.0;
    bool low_volts_annunciator = false;
    double flaps_position_deg = 0.0;

    // Cockpit OAT probe
    double oat_c = 15.0;

    // Retrofit Avionics Suite (gated by avionics_powered)
    bool avionics_powered = false;
    bool gps_valid = false;
    bool gps_waas_lpv_valid = true;
    double gps_lat_deg = 0.0;
    double gps_lon_deg = 0.0;
    double gps_alt_msl_ft = 0.0;
    double gps_groundspeed_kt = 0.0;
    double gps_track_deg = 0.0;
    bool radar_alt_valid = false;
    double radar_alt_agl_ft = 0.0;
    bool ils_valid = false;
    bool ils_gs_valid = false;
    std::string ils_ident;
    double ils_loc_dots = 0.0;
    double ils_gs_dots = 0.0;
    bool vor_valid = false;
    std::string vor_ident;
    double vor_radial_deg = 0.0;
    double vor_cdi_dots = 0.0;
    chart::VorToFrom vor_to_from = chart::VorToFrom::OFF;
    double dme_nm = 0.0;
    std::vector<LsfbAdsbEntry_t> adsb_targets;
    std::optional<FisbMetar> fisb_metar;
    std::vector<FisbMetar> fisb_regional_metars;
    std::vector<chart::FisbNexradCell> fisb_nexrad_cells;
    std::vector<chart::RadioMessage> radio_rx;

    // Physical airframe / pneumatic / visual pilot cues
    bool weight_on_wheels = true;
    bool stall_warning_horn = false;
    bool runway_in_sight = true;

    // Optional helper to build a consistent TriplexAdahrsBus_t from scalar fields
    // when callers don't populate `adahrs` directly (e.g. unit tests).
    void sync_adahrs_from_scalars(double mag_variation_deg = 13.0, double weight_scale = 1.0) {
        triplex_adahrs_bus_init(&adahrs);
        const float true_hdg = static_cast<float>(
            std::fmod(std::fmod(dg_heading_deg + mag_variation_deg, 360.0) + 360.0, 360.0));
        for (int i = 0; i < MAX_ADAHRS_CHANNELS; ++i) {
            adahrs.ch[i].channel_healthy = 1u;
            adahrs.ch[i].ias_kt.value = static_cast<float>(ias_kt);
            adahrs.ch[i].tas_kt.value = static_cast<float>(ias_kt);
            adahrs.ch[i].alt_msl_ft.value = static_cast<float>(altimeter_ft);
            adahrs.ch[i].vsi_fpm.value = static_cast<float>(vsi_fpm);
            adahrs.ch[i].pitch_deg.value = static_cast<float>(attitude_pitch_deg);
            adahrs.ch[i].roll_deg.value = static_cast<float>(attitude_roll_deg);
            adahrs.ch[i].heading_true_deg.value = true_hdg;
            adahrs.ch[i].yaw_rate_dps.value = static_cast<float>(turn_rate_dps);
            adahrs.ch[i].normal_g.value = 1.0f;
            adahrs.ch[i].slip_ball_norm.value = static_cast<float>(slip_ball_norm);
            adahrs.ch[i].oat_c.value = static_cast<float>(oat_c);
        }
        adahrs.gps_lat_deg.value = static_cast<float>(gps_lat_deg);
        adahrs.gps_lon_deg.value = static_cast<float>(gps_lon_deg);
        adahrs.gps_alt_msl_ft.value = static_cast<float>(gps_alt_msl_ft);
        adahrs.gps_gs_kt.value = static_cast<float>(gps_groundspeed_kt);
        adahrs.gps_track_deg.value = static_cast<float>(gps_track_deg);
        adahrs.radar_alt_agl_ft.value = static_cast<float>(radar_alt_agl_ft);
        adahrs.ils_loc_dots.value = static_cast<float>(ils_loc_dots);
        adahrs.ils_gs_dots.value = static_cast<float>(ils_gs_dots);
        adahrs.vor_cdi_dots.value = static_cast<float>(vor_cdi_dots);
        adahrs.dme_nm.value = static_cast<float>(dme_nm);
        adahrs.bus_voltage_v.value = static_cast<float>(bus_voltage_v);
        adahrs.flaps_pos_deg.value = static_cast<float>(flaps_position_deg);
        adahrs.rpm.value = static_cast<float>(tach_rpm);
        adahrs.weight_scale_factor = static_cast<float>(weight_scale);

        uint32_t disc = 0u;
        if (weight_on_wheels) disc |= ADAHRS_DISC_WOW;
        if (stall_warning_horn) disc |= ADAHRS_DISC_STALL_HORN;
        if (avionics_powered) disc |= ADAHRS_DISC_AVIONICS_PWR;
        if (gps_valid) disc |= ADAHRS_DISC_GPS_VALID;
        if (gps_waas_lpv_valid) disc |= ADAHRS_DISC_WAAS_LPV;
        if (ils_valid) disc |= ADAHRS_DISC_ILS_VALID;
        if (ils_gs_valid) disc |= ADAHRS_DISC_ILS_GS_VALID;
        if (vor_valid) disc |= ADAHRS_DISC_VOR_VALID;
        if (radar_alt_valid) disc |= ADAHRS_DISC_RADALT_VALID;
        if (vacuum_inhg >= 3.5) disc |= ADAHRS_DISC_VAC_OK;
        if ((!weight_on_wheels) && (!engine_audible_firing) && tach_rpm >= 350.0) {
            disc |= ADAHRS_DISC_PROP_WINDMILLING;
        }
        adahrs.discrete_flags = disc;
        has_adahrs = true;
    }
};

// Pilot command state carried inside Blackboard / passed to controllers.
// Mirrors CockpitActuatorBus_t switches + GFC-500 outer-loop guidance + direct surfaces
// + non-C11 radio TX / DG-sync pulses. All physical outputs flow through fcc_step().
struct PilotControlState {
    CockpitActuatorBus_t bus{};
    FccGuidanceCmd_t guidance{};
    std::optional<double> dg_sync_heading_deg;
    std::optional<chart::RadioMessage> radio_tx;

    static PilotControlState cold_and_dark() {
        PilotControlState s;
        cockpit_actuator_bus_cold_and_dark(&s.bus);
        fcc_guidance_cmd_init(&s.guidance);
        s.guidance.direct_surface_override = 1u;
        return s;
    }

    // Sync discrete switches & knobs from bus -> guidance before calling fcc_step()
    void sync_switches_to_guidance() {
        guidance.flaps_detent_deg = bus.flaps_detent_deg;
        guidance.fuel_selector = bus.fuel_selector;
        guidance.magneto_switch = bus.magneto_switch;
        guidance.primer_stroke_count = bus.primer_stroke_count;
        guidance.carb_heat = bus.carb_heat;
        guidance.pitot_heat = bus.pitot_heat;
        guidance.avionics_master = bus.avionics_master;
        guidance.master_bat = bus.master_bat;
        guidance.master_alt = bus.master_alt;
        guidance.starter_crank = (bus.magneto_switch == static_cast<uint8_t>(MAG_START)) ? 1u : 0u;
        guidance.parking_brake = bus.parking_brake;
        guidance.primer_locked = bus.primer_locked;
        guidance.beacon_light = bus.beacon_light;
        guidance.nav_lights = bus.nav_lights;
        guidance.strobe_lights = bus.strobe_lights;
        guidance.taxi_light = bus.taxi_light;
        guidance.landing_light = bus.landing_light;
        guidance.dg_sync_requested = dg_sync_heading_deg.has_value() ? 1u : 0u;
        guidance.dg_sync_heading_deg = dg_sync_heading_deg.has_value()
                                           ? static_cast<float>(*dg_sync_heading_deg)
                                           : 0.0f;
        guidance.squawk_code = bus.squawk_code;

        guidance.mixture = bus.mixture;
        guidance.left_brake = bus.left_brake;
        guidance.right_brake = bus.right_brake;
        guidance.kollsman_inhg = bus.kollsman_inhg;
        guidance.com_freq_mhz = bus.com_freq_mhz;
        guidance.nav_freq_mhz = bus.nav_freq_mhz;
        guidance.obs_deg = bus.obs_deg;

        guidance.direct_aileron = bus.aileron;
        guidance.direct_elevator = bus.elevator;
        guidance.direct_rudder = bus.rudder;
        guidance.direct_elevator_trim = bus.elevator_trim;
        guidance.direct_throttle = bus.throttle;
    }
};

}  // namespace leftseat::pilot
