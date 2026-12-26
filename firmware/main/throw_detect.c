#include "throw_detect.h"

#include <math.h>

void throw_init(throw_detector_t *d, const throw_config_t *cfg)
{
    d->cfg = *cfg;
    d->bgx = d->bgy = d->bgz = 0.0f;
    d->spike_s = 0.0f;
    d->fall_s = 0.0f;
    d->cooldown_s = 0.0f;
    d->initialized = false;
    d->triggered = false;
}

void throw_update(throw_detector_t *d, float ax, float ay, float az, float dt_s)
{
    const throw_config_t *c = &d->cfg;
    if (dt_s <= 0.0f) return;
    if (dt_s > 0.2f) dt_s = 0.2f;

    if (!d->initialized) {
        d->bgx = ax;
        d->bgy = ay;
        d->bgz = az;
        d->initialized = true;
        return;
    }

    if (d->cooldown_s > 0.0f) {
        d->cooldown_s -= dt_s;
        if (d->cooldown_s < 0.0f) d->cooldown_s = 0.0f;
    }

    float total = sqrtf(ax * ax + ay * ay + az * az);
    float dx = ax - d->bgx, dy = ay - d->bgy, dz = az - d->bgz;
    float dev = sqrtf(dx * dx + dy * dy + dz * dz);

    /* Adapt the gravity baseline only while near-static, so throws
     * don't drag the reference along with them. */
    if (total > 0.7f && total < 1.3f && dev < 1.0f) {
        float alpha = dt_s / (c->baseline_tau_s + dt_s);
        d->bgx += alpha * dx;
        d->bgy += alpha * dy;
        d->bgz += alpha * dz;
    }

    d->fall_s = (total < c->freefall_threshold_g) ? d->fall_s + dt_s : 0.0f;
    d->spike_s = (dev > c->spike_threshold_g) ? d->spike_s + dt_s : 0.0f;

    bool spike_hit = d->spike_s >= c->spike_time_s;
    bool impact_hit = d->fall_s >= c->freefall_time_s && dev > c->impact_threshold_g;
    if ((spike_hit || impact_hit) && d->cooldown_s <= 0.0f) {
        d->triggered = true;
        d->cooldown_s = c->cooldown_s;
        d->spike_s = 0.0f;
        d->fall_s = 0.0f;
    }
}

bool throw_take_triggered(throw_detector_t *d)
{
    bool r = d->triggered;
    d->triggered = false;
    return r;
}
