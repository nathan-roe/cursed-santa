#pragma once

#include <stdbool.h>

/*
 * Throw/shake detection from accelerometer samples (pure logic, no
 * hardware deps — also compiled by the host-side unit test).
 *
 * Samples are acceleration in g units (a resting sensor reads a
 * total magnitude of ~1 g from gravity). The detector tracks a
 * low-pass gravity baseline and fires when:
 *   - the deviation from that baseline exceeds spike_threshold_g for
 *     a sustained spike_time_s (a hard shake/jolt), or
 *   - the sensor goes near weightless (free-fall, total < threshold)
 *     for freefall_time_s and then impacts (deviation >
 *     impact_threshold_g) — the classic "picked up and thrown" arc.
 * After firing, a cooldown suppresses retriggering. Slow
 * reorientation does not fire: the baseline follows gravity when the
 * motion is gentle, and pure rotation keeps total magnitude ~1 g.
 */

typedef struct {
    float spike_threshold_g;   /* deviation from gravity baseline */
    float spike_time_s;        /* sustained deviation needed */
    float freefall_threshold_g; /* total magnitude below = free-fall */
    float freefall_time_s;     /* falling this long arms the impact */
    float impact_threshold_g;  /* deviation after free-fall = impact */
    float baseline_tau_s;      /* gravity baseline time constant */
    float cooldown_s;          /* no retrigger for this long after firing */
} throw_config_t;

typedef struct {
    throw_config_t cfg;
    float bgx, bgy, bgz; /* gravity baseline (g) */
    float spike_s;       /* continuous time above spike threshold */
    float fall_s;        /* continuous time in free-fall */
    float cooldown_s;    /* remaining cooldown */
    bool initialized;
    bool triggered;      /* latched event */
} throw_detector_t;

void throw_init(throw_detector_t *d, const throw_config_t *cfg);

/* Feed one accelerometer sample (g units). Returns the latched-event
 * state via throw_take_triggered(). */
void throw_update(throw_detector_t *d, float ax, float ay, float az, float dt_s);

/* True exactly once per detected throw. Consumes the latched event. */
bool throw_take_triggered(throw_detector_t *d);
