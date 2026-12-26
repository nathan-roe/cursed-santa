#pragma once

#include <stdbool.h>

/*
 * Direct outputs of the unified circuit (see board_pins.h):
 *   LED1   GPIO26 -> 220R -> LED anode, cathode -> GND
 *   LED2   GPIO27 -> 220R -> LED anode, cathode -> GND
 *   Motor1 GPIO12 -> 1k -> NPN base (10k pulldown); collector ->
 *          motor1-, emitter -> GND, motor1+ -> 5V rail, flyback
 *          diode across the motor
 *   Motor2 GPIO19 -> 1k -> NPN base (10k pulldown); same topology
 *   Button GPIO32 input (internal pullup); button contact -> GND.
 *          A debounced press queues a merry clip via
 *          clips_on_button_trigger() - see clips.c.
 *   Decoy-pack sense GPIO34 (pow_sense.c): toy batteries presence
 *          (pack+ via 10k/1k divider) - removal logged, shown by 'o'.
 *
 * What runs during which clip is defined by the SHOW TABLE in
 * clips.c (show_outputs_t below): edit that table to remap
 * motors/LEDs/stepper per clip type - no hardware changes needed,
 * the outputs are independent GPIOs. clips.c applies motor1/motor2/
 * leds via secondary_outputs_apply() and requests stepper_revs via
 * motor_request_spins() (motor.h) at clip start.
 */
typedef struct {
    bool motor1; /* movement of the dogs the toy Santa is holding */
    bool motor2; /* the Santa figure's own movement */
    bool leds; /* both LEDs together (the toy's red eyes) */
    int stepper_revs; /* 360-degree head spins (1 rev lands facing front) */
} show_outputs_t;

void secondary_init(void);

void secondary_set_led(int idx, bool on); /* idx: 1 or 2 */
void secondary_toggle_led(int idx);
void secondary_set_motor(int idx, bool on); /* idx: 1 or 2 (bench/manual) */
void secondary_toggle_motor(int idx);
/* Motor speed (PWM duty, both motors): delta in 10% steps clamped
 * 0..100 (console 'z'/'x'); default 100% at boot, runtime-only. */
void secondary_adjust_motor_speed(int delta_pct);
void secondary_print_state(void); /* log current LED/motor/button states */

/* Apply a clip's show outputs at playback start / clear all at end
 * (called by clips.c around play_clip()). */
void secondary_outputs_apply(const show_outputs_t *show);
void secondary_outputs_off(void);

/* Narrated wiring self-test (console 's', see main.c): pulses LED1,
 * LED2, both together, then motor1 and motor2, logging each step so
 * a builder watching the board+monitor can verify each wire/leg.
 * Blocking (~4 s); call from a task/console context only. */
void secondary_run_wiring_test(void);
