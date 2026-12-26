#pragma once

#include <stdbool.h>

/*
 * External-power presence detection (pure logic, host-testable).
 *
 * The ESP32 senses a *separate* battery pack (not its own supply)
 * through a resistor divider into an ADC pin; this module turns the
 * measured pack voltage into a debounced present/absent state with
 * hysteresis:
 *   absent  -> present when voltage >= present_on_v  for on_time_s
 *   present -> absent  when voltage <= present_off_v for off_time_s
 * The present->absent transition latches a one-shot "removed" event
 * (consumer acts once, e.g. motor spins + feral clip). Brief dips
 * (switch bounce, load sag) shorter than off_time_s are ignored.
 * Sense downstream of the pack's switch so switch-off reads absent.
 */

typedef struct {
    float present_on_v;
    float present_off_v;
    float on_time_s;
    float off_time_s;
} pow_config_t;

typedef enum {
    POW_UNKNOWN = 0,
    POW_ABSENT,
    POW_PRESENT,
} pow_state_t;

typedef struct {
    pow_config_t cfg;
    pow_state_t state;
    float on_s;  /* continuous time at/above present_on_v */
    float off_s; /* continuous time at/below present_off_v */
    bool removed; /* latched present->absent event */
} pow_detector_t;

void pow_init(pow_detector_t *d, const pow_config_t *cfg);
void pow_update(pow_detector_t *d, float pack_volts, float dt_s);
bool pow_is_present(const pow_detector_t *d);
bool pow_take_removed(pow_detector_t *d);
