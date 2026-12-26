#pragma once

#include <stdbool.h>

/*
 * External-power sense task: reads a separate battery pack (NOT the
 * ESP32's own supply) through a resistor divider into GPIO33
 * (ADC1_CH5) and feeds the pow_detect logic. On the present->absent
 * transition it queues a feral clip (whose SHOW row in clips.c runs
 * the motors, red-eye LEDs and 1-rev stepper head spin).
 * There is no pack switch: pack+ feeds the divider directly, so
 * unplugging the pack is what reads as power removed.
 * See tracker/README.md for wiring (10 kΩ/1 kΩ divider, common GND).
 */
void pow_sense_start(void);

/* Last sampled pack voltage / debounced presence (for console 'v'
 * wiring debugging; 0/false until the first sample lands). */
float pow_sense_pack_volts(void);
bool pow_sense_present(void);

/* Decoy-pack (toy batteries) sense: true while the toy's battery
 * pack + terminal (via a 10k/1k divider into GPIO34 / ADC1_CH6)
 * reads live. Detects the batteries being taken out (or put back)
 * even though the toy's motors now run from the 5V rail via ESP32
 * transistors - see pow_sense.c transitions logged at WARN. */
bool pow_sense_secondary_powered(void);
