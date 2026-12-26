/* Host-side unit test for external-power presence detection:
 *   cc -Wall -Wextra -I../firmware/main ../firmware/main/pow_detect.c test_pow_detect.c -o test_pow_detect -lm
 * Samples are pack voltages fed at 10 Hz.
 */
#include <stdio.h>
#include "pow_detect.h"

static int failures = 0;
#define DT 0.1f

static void check(const char *name, int ok)
{
    printf("%s  %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) failures++;
}

static int feed(pow_detector_t *d, float volts, float seconds)
{
    int removed = 0;
    for (float t = 0; t < seconds; t += DT) {
        pow_update(d, volts, DT);
        if (pow_take_removed(d)) removed++;
    }
    return removed;
}

int main(void)
{
    /* Generic presence thresholds (2.5 V on / 2.0 V off, 0.5 s to arm,
     * 1.0 s of loss to trigger) — see pow_sense.c for per-pack values. */
    pow_config_t cfg = {
        .present_on_v = 2.5f,
        .present_off_v = 2.0f,
        .on_time_s = 0.5f,
        .off_time_s = 1.0f,
    };
    pow_detector_t d;

    pow_init(&d, &cfg);
    int removed = feed(&d, 0.0f, 2.0f);
    check("no pack: absent, no removal event", removed == 0 && !pow_is_present(&d));

    removed = feed(&d, 9.0f, 0.3f);
    check("brief appearance (< on_time) does not arm", !pow_is_present(&d));
    feed(&d, 0.0f, 1.0f);
    check("still absent after brief appearance", !pow_is_present(&d) && removed == 0);

    feed(&d, 9.0f, 1.0f);
    check("sustained voltage arms presence", pow_is_present(&d));

    removed = feed(&d, 0.0f, 0.5f); /* dip shorter than off_time */
    feed(&d, 9.0f, 1.0f);
    check("brief dip does not trigger removal", removed == 0 && pow_is_present(&d));

    removed = feed(&d, 0.0f, 2.0f);
    check("sustained loss triggers removal once", removed == 1 && !pow_is_present(&d));
    removed = feed(&d, 0.0f, 1.0f);
    check("removal does not refire while absent", removed == 0);

    /* Hysteresis band (2.0-2.5 V): neither arms from absent nor drops
     * from present. */
    feed(&d, 2.25f, 2.0f);
    check("hysteresis band does not arm from absent", !pow_is_present(&d));
    feed(&d, 9.0f, 1.0f);
    removed = feed(&d, 2.25f, 2.0f);
    check("hysteresis band does not drop from present", removed == 0 && pow_is_present(&d));

    printf(failures ? "FAILURES: %d\n" : "ALL PASS\n", failures);
    return failures ? 1 : 0;
}
