/* Host-side unit test for throw/shake detection (no ESP-IDF needed):
 *   cc -Wall -Wextra -I../firmware/main ../firmware/main/throw_detect.c test_throw_detect.c -o test_throw_detect -lm
 * Samples are accelerometer readings in g units, fed at 50 Hz.
 */
#include <math.h>
#include <stdio.h>
#include "throw_detect.h"

static int failures = 0;
#define DT 0.02f

static void check(const char *name, int ok)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) failures++;
}

static int feed_const(throw_detector_t *d, float ax, float ay, float az, float seconds)
{
    int fired = 0;
    for (float t = 0; t < seconds; t += DT) {
        throw_update(d, ax, ay, az, DT);
        if (throw_take_triggered(d)) fired++;
    }
    return fired;
}

int main(void)
{
    throw_config_t cfg = {
        .spike_threshold_g = 2.0f,
        .spike_time_s = 0.04f,
        .freefall_threshold_g = 0.4f,
        .freefall_time_s = 0.08f,
        .impact_threshold_g = 1.6f,
        .baseline_tau_s = 0.6f,
        .cooldown_s = 3.0f,
    };
    throw_detector_t d;

    /* At rest: gravity only, never fires. */
    throw_init(&d, &cfg);
    check("resting sensor never fires", feed_const(&d, 0, 0, 1.0f, 5.0f) == 0);

    /* Slow reorientation (90 deg over 2 s): baseline follows, no fire. */
    throw_init(&d, &cfg);
    feed_const(&d, 0, 0, 1.0f, 1.0f);
    int fired = 0;
    for (int i = 0; i <= 100; i++) {
        float th = (3.14159265f / 2.0f) * (float)i / 100.0f;
        throw_update(&d, sinf(th), 0, cosf(th), DT);
        if (throw_take_triggered(&d)) fired++;
    }
    fired += feed_const(&d, 1.0f, 0, 0, 2.0f);
    check("slow reorientation does not fire", fired == 0);

    /* Gentle handheld shake (0.5 g lateral sine): no fire. */
    throw_init(&d, &cfg);
    feed_const(&d, 0, 0, 1.0f, 1.0f);
    fired = 0;
    for (int i = 0; i < 150; i++) {
        float t = i * DT;
        throw_update(&d, 0.5f * sinf(2.0f * 3.14159265f * 1.5f * t), 0, 1.0f, DT);
        if (throw_take_triggered(&d)) fired++;
    }
    check("gentle shake does not fire", fired == 0);

    /* Single-sample glitch spike: too brief to fire. */
    throw_init(&d, &cfg);
    feed_const(&d, 0, 0, 1.0f, 1.0f);
    throw_update(&d, 0, 0, 4.0f, DT); /* one 20 ms sample */
    fired = feed_const(&d, 0, 0, 1.0f, 1.0f);
    check("single-sample glitch does not fire", fired == 0 && !throw_take_triggered(&d));

    /* Thrown: free-fall then impact spike; fires once, cooldown blocks
     * an immediate retrigger, then re-arms. */
    throw_init(&d, &cfg);
    feed_const(&d, 0, 0, 1.0f, 1.0f);
    feed_const(&d, 0, 0, 0.0f, 0.3f); /* free-fall */
    fired = feed_const(&d, 0, 0, 3.5f, 0.1f); /* impact */
    check("throw (free-fall + impact) fires", fired == 1);
    fired = feed_const(&d, 0, 0, 3.5f, 0.5f); /* still spiking, in cooldown */
    check("cooldown blocks retrigger", fired == 0);
    feed_const(&d, 0, 0, 1.0f, 3.5f); /* rest past cooldown */
    fired = feed_const(&d, 0, 0, 3.5f, 0.1f);
    check("re-arms after cooldown", fired == 1);

    /* Hard shake without free-fall: sustained deviation fires. */
    throw_init(&d, &cfg);
    feed_const(&d, 0, 0, 1.0f, 1.0f);
    fired = feed_const(&d, 2.5f, 0, 1.0f, 0.1f);
    check("sustained hard shake fires", fired == 1);

    printf(failures ? "FAILURES: %d\n" : "ALL PASS\n", failures);
    return failures ? 1 : 0;
}
