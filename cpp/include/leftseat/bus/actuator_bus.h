#ifndef LEFTSEAT_BUS_ACTUATOR_BUS_H
#define LEFTSEAT_BUS_ACTUATOR_BUS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FUEL_SEL_OFF   = 0,
    FUEL_SEL_LEFT  = 1,
    FUEL_SEL_BOTH  = 2,
    FUEL_SEL_RIGHT = 3
} FuelSelector_t;

typedef enum {
    MAG_OFF   = 0,
    MAG_RIGHT = 1,
    MAG_LEFT  = 2,
    MAG_BOTH  = 3,
    MAG_START = 4
} MagnetoPosition_t;

/* Physical pilot/FCC actuator command bus crossing FCC -> Sim */
typedef struct {
    /* Primary flight controls (-1.0 .. +1.0) */
    float aileron;
    float elevator;
    float rudder;
    float elevator_trim;

    /* Brakes & engine levers (0.0 .. 1.0) */
    float left_brake;
    float right_brake;
    float throttle;
    float mixture;

    /* Instrument / radio stack knobs */
    float kollsman_inhg;
    float com_freq_mhz;
    float nav_freq_mhz;
    float obs_deg;
    float dg_sync_heading_deg;

    uint16_t squawk_code;
    uint8_t  flaps_detent_deg; /* 0, 10, 20, 30 */
    uint8_t  fuel_selector;    /* FuelSelector_t */
    uint8_t  magneto_switch;   /* MagnetoPosition_t */
    uint8_t  primer_stroke_count;
    uint8_t  carb_heat;
    uint8_t  pitot_heat;
    uint8_t  avionics_master;
    uint8_t  master_bat;
    uint8_t  master_alt;
    uint8_t  parking_brake;
    uint8_t  beacon_light;
    uint8_t  nav_lights;
    uint8_t  strobe_lights;
    uint8_t  taxi_light;
    uint8_t  landing_light;
    uint8_t  primer_locked;
    uint8_t  starter_crank_lockout;
    uint8_t  esp_currently_intervening;
    uint8_t  dg_sync_requested;
    uint8_t  _pad[3];
} CockpitActuatorBus_t;

void cockpit_actuator_bus_cold_and_dark(CockpitActuatorBus_t *bus);
void cockpit_actuator_bus_clamp(CockpitActuatorBus_t *bus);

#ifdef __cplusplus
}
#endif

#endif /* LEFTSEAT_BUS_ACTUATOR_BUS_H */
