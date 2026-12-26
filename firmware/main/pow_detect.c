#include "pow_detect.h"

void pow_init(pow_detector_t *d, const pow_config_t *cfg)
{
    d->cfg = *cfg;
    d->state = POW_UNKNOWN;
    d->on_s = 0.0f;
    d->off_s = 0.0f;
    d->removed = false;
}

void pow_update(pow_detector_t *d, float pack_volts, float dt_s)
{
    const pow_config_t *c = &d->cfg;
    if (dt_s <= 0.0f) return;
    if (dt_s > 1.0f) dt_s = 1.0f;

    if (d->state == POW_PRESENT) {
        if (pack_volts <= c->present_off_v) {
            d->off_s += dt_s;
            if (d->off_s >= c->off_time_s) {
                d->state = POW_ABSENT;
                d->off_s = 0.0f;
                d->on_s = 0.0f;
                d->removed = true;
            }
        } else {
            d->off_s = 0.0f;
        }
    } else {
        /* UNKNOWN or ABSENT: qualify presence before arming, so a
         * removal event can only fire after real presence. */
        if (pack_volts >= c->present_on_v) {
            d->on_s += dt_s;
            if (d->on_s >= c->on_time_s) {
                d->state = POW_PRESENT;
                d->on_s = 0.0f;
                d->off_s = 0.0f;
            }
        } else {
            d->on_s = 0.0f;
            d->state = POW_ABSENT;
        }
    }
}

bool pow_is_present(const pow_detector_t *d)
{
    return d->state == POW_PRESENT;
}

bool pow_take_removed(pow_detector_t *d)
{
    bool r = d->removed;
    d->removed = false;
    return r;
}
