#pragma once

/*
 * Stepper motor driver (28BYJ-48 geared stepper via a ULN2003
 * driver board). "Spin" means one full output revolution, so the
 * shaft lands in the same position after every burst - the reason
 * for using a stepper here instead of the former timed DC bursts.
 * motor_request_spins() is non-blocking; revolutions run in the
 * stepper task (full-step sequence, ramped step rate).
 */
void motor_init(void);
void motor_request_spins(int count);
