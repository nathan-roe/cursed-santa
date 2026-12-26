#pragma once

/*
 * SD-card clip player (see clips.c). Starts a background task that:
 * mounts the microSD slot (1-bit SDMMC, GPIO 14/15/2 on the classic
 * WROVER CAM board), scans /sdcard/merry, /sdcard/upset and
 * /sdcard/feral for .mp3 files. Playback is interaction-only (no
 * startup clip, no automatic scheduling): merry clips play from the
 * shuffled deck only on a toy-button press
 * (clips_on_button_trigger(), GPIO32, or console 'r'/'p'), "upset"
 * clips on clips_on_upset_trigger() (a throw detected by imu.c), and
 * "feral" clips on clips_on_power_removed() (external pack
 * unplugged, see pow_sense.c). Console 'r' also stops a playing
 * clip. What moves/lights during each clip type - both toy motors,
 * the red-eye LEDs and the stepper head spins - is the SHOW TABLE
 * at the top of clips.c.
 * If no card/clips are present it logs how to prepare a card and exits;
 * the tracker and tones keep working regardless.
 */
void clips_start(void);

/* Queue an upset clip to play next (called when imu.c detects a
 * throw). Non-blocking. */
void clips_on_upset_trigger(void);

/* Queue a feral clip to play next (called when the external pack
 * is removed, see pow_sense.c). Non-blocking. */
void clips_on_power_removed(void);

/* Queue a merry clip to play next (called on a debounced press of
 * the toy button, see secondary_outputs.c). Non-blocking. */
void clips_on_button_trigger(void);

/* Console toggle (key 'r'): if a clip is playing, stop it now
 * (outputs off, DAC released); otherwise queue a random merry clip
 * to play next. Non-blocking. */
void clips_toggle_scheduled(void);
