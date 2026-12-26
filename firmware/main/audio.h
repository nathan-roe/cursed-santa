#pragma once

#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * Analog audio output: ESP32 internal DAC1_CH0 (GPIO25) -> audio
 * module analog L input -> PAM8403 amp -> speaker. Mono.
 * One DAC channel shared by two sources:
 *   - the tone generator (44.1 kHz bench tone test)
 *   - the SD clip player (clips.c), which temporarily reconfigures
 *     the DAC to the clip's sample rate while it owns the output
 *     and feeds stereo int16 PCM (downmixed to mono, volume-scaled
 *     and noise-shaped here)
 *
 * audio_acquire_for_clip() mutes the tones and reconfigures the
 * DAC; audio_release_to_tones() restores the tone configuration.
 *
 * NOTE: the module's ES7148 I2S section is dead on the bench unit
 * (25 MHz reference crystal/oscillator not running - see audio.c).
 * The I2S backend is preserved in audio_i2s_backup.c.txt for use
 * with a replacement module.
 */
void audio_init(void);
void audio_set_tone_hz(int hz);
/* Console volume: delta in 10% steps, clamped 0..10 (100%). */
void audio_adjust_volume(int steps_delta);

/* Hand the DAC to the clip player at the given sample rate. */
esp_err_t audio_acquire_for_clip(int sample_rate_hz);
/* Write interleaved stereo int16 PCM (while acquired for a clip). */
esp_err_t audio_write_pcm_stereo(const int16_t *buf, size_t bytes);
/* Hand the DAC back to tone generator (restores the idle
 * 44.1 kHz tone configuration after a clip). */
esp_err_t audio_release_to_tones(void);
