#include "audio.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/dac_continuous.h"
#include "esp_log.h"

/* Analog audio backend (replaces the ES7148 I2S DAC path):
 * the module's PAM8403 analog L input is driven directly from the
 * ESP32's internal DAC1_CH0 (GPIO25), mono, via the DAC continuous
 * (DMA) driver - hardware-paced, jitter-free sample output.
 * The ES7148 digital section of the sample module produced no
 * output for any I2S clock/format/power variant (verified
 * extensively on the bench), while its PAM8403 half is fully
 * functional via the analog input (DAC injection test).
 * Root cause found 2026-12-23: the module's 25 MHz reference
 * crystal/oscillator is dead (SCK pin 0 V floating, crystal pads
 * 0 V/.7 V with no toggling and no 3.3 V, SCK pin isolated from
 * the crystal net) - the ES7148 never receives CLKIN and never
 * leaves power-down, in any I2S format or SCK state. Its VDD
 * regulator (3.3 V) and the PAM8403/speaker paths are healthy.
 * I2S backend preserved in audio_i2s_backup.c.txt for use with a
 * replacement module.
 * NOTE: GPIO25 must remain DAC-owned - motor.c's STEP_IN1 is
 * GPIO13; if anything reconfigures GPIO25 as a digital output
 * after audio_init, the DAC is silently disconnected. */
#define TONE_RATE_HZ 44100
#define BLOCK_FRAMES 256
#define AMPLITUDE 16000 /* int16, ~0.49 of full scale (bench tone test) */

static const char *TAG = "audio";

static dac_continuous_handle_t s_dac = NULL;
static int s_rate_hz = 0; /* rate the live DAC channel was created at */
static int32_t s_idle_code = 128; /* last DAC code emitted (idle ramp) */
/* s_lock guards s_muted / s_users only; never held across a DAC write. */
static SemaphoreHandle_t s_lock;
static int s_users = 0;
static volatile int s_tone_hz = 0;
static volatile bool s_muted = false; /* clip player owns the DAC */
static volatile int s_volume_steps = 10; /* 10 = 100% boot default (more DAC codes = less grain) */

/* Sample conversion state (single producer at a time by ownership):
 * one-pole smoothing + first-order error-feedback noise shaping,
 * plus an envelope fade for starts (boot: from code 0; stream
 * starts: from mid-scale 128, suppressing coupling-cap clicks). */
static int32_t s_lp = 0;
static int32_t s_qerr = 0;
static int32_t s_fade_from = 128;
static int32_t s_fade_pos = 0;
static int32_t s_fade_len = 256;

static void reset_filter_state(int32_t fade_from, int32_t fade_len)
{
    /* Only the fade envelope resets; s_lp/s_qerr deliberately carry
     * across stream switches so clip ends/starts don't step. */
    s_fade_from = fade_from;
    s_fade_pos = 0;
    s_fade_len = fade_len;
}

static uint32_t s_lfsr = 0xACE1u; /* dither source (xorshift32) */

static uint8_t convert_sample(int16_t mono)
{
    s_lp += ((int32_t)mono - s_lp) >> 2; /* pre-quantizer smoothing (~2.3 kHz;
                                          * >>3 tested - static is in-band rail
                                          * noise, unaffected; keep voice bright) */
    int32_t target;
    if (mono > -256 && mono < 256 && s_lp > -256 && s_lp < 256) {
        /* Sub-LSB silence: constant mid-scale, no dither. Without
         * this gate the error-feedback loop limit-cycles at low
         * levels and whistles (high-pitch beep in clip pauses). */
        s_lp = 0;
        s_qerr = 0;
        target = 128;
    } else {
        /* TPDF dither (+-1 LSB): decorrelates quantization
         * distortion (harsh static) into smoother hiss. */
        s_lfsr ^= s_lfsr << 13; s_lfsr ^= s_lfsr >> 17; s_lfsr ^= s_lfsr << 5;
        uint32_t b1 = s_lfsr & 0xFF;
        s_lfsr ^= s_lfsr << 13; s_lfsr ^= s_lfsr >> 17; s_lfsr ^= s_lfsr << 5;
        int32_t dither = (int32_t)(b1 + (s_lfsr & 0xFF)) - 255;
        int32_t acc = s_lp + s_qerr + dither;
        target = 128 + (acc >> 8);
        if (target < 0) target = 0;
        if (target > 255) target = 255;
        s_qerr = acc - ((target - 128) << 8);
        if (s_qerr > 4096) s_qerr = 4096;
        if (s_qerr < -4096) s_qerr = -4096;
    }
    int32_t out = target;
    if (s_fade_pos < s_fade_len) {
        int32_t env = (int32_t)(((int64_t)s_fade_pos << 8) / s_fade_len);
        out = s_fade_from + (int32_t)(((int64_t)(target - s_fade_from) * env) >> 8);
        s_fade_pos++;
    }
    if (out < 0) out = 0;
    if (out > 255) out = 255;
    s_idle_code = out; /* idle ramp resumes from the last emitted code */
    return (uint8_t)out;
}

void audio_set_tone_hz(int hz)
{
    if (hz < 0) hz = 0;
    if (hz > 2000) hz = 2000;
    if (hz > 0 && s_tone_hz == 0) {
        reset_filter_state(128, 2048); /* fade in from mid-scale (~46 ms, anti-blip) */
    }
    s_tone_hz = hz;
}

void audio_adjust_volume(int steps_delta)
{
    int v = s_volume_steps + steps_delta;
    if (v < 0) v = 0;
    if (v > 10) v = 10;
    s_volume_steps = v;
    ESP_LOGI(TAG, "volume %d%%", v * 10);
}

static esp_err_t create_channel(int sample_rate_hz)
{
    dac_continuous_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.chan_mask = DAC_CHANNEL_MASK_CH0; /* DAC1_CH0 = GPIO25 */
    /* chan_cfg left zeroed: voltage-output mode, full swing buffer. */
    cfg.desc_num = 8;
    cfg.buf_size = 1024;
    cfg.freq_hz = (uint32_t)sample_rate_hz;
    cfg.offset = 0; /* samples are centred at 128 (mid-scale ~1.65 V) */
    cfg.clk_src = 0; /* default digital clock source */
    cfg.chan_mode = DAC_CHANNEL_MODE_SIMUL;
    esp_err_t err = dac_continuous_new_channels(&cfg, &s_dac);
    if (err != ESP_OK) return err;
    s_rate_hz = sample_rate_hz;
    err = dac_continuous_enable(s_dac);
    if (err != ESP_OK) {
        dac_continuous_del_channels(s_dac);
        s_dac = NULL;
        s_rate_hz = 0;
    }
    return err;
}

static void delete_channel(void)
{
    if (s_dac) {
        dac_continuous_disable(s_dac);
        dac_continuous_del_channels(s_dac);
        s_dac = NULL;
        s_rate_hz = 0;
    }
}

/* Blocking write of 8-bit DAC samples (hardware-paced by DMA). */
static esp_err_t dac_write_all(const uint8_t *buf, size_t samples)
{
    size_t done = 0;
    esp_err_t err = ESP_OK;
    while (done < samples) {
        size_t loaded = 0;
        err = dac_continuous_write(s_dac, buf + done, samples - done,
                                   &loaded, 1000);
        if (loaded == 0) break; /* timeout with nothing queued */
        done += loaded;
    }
    if (done < samples) {
        return err == ESP_OK ? ESP_ERR_TIMEOUT : err;
    }
    return ESP_OK;
}

static void audio_task(void *arg)
{
    (void)arg;
    static uint8_t block[BLOCK_FRAMES];
    float phase = 0.0f;
    for (;;) {
        /* Register as a DAC writer (unless the clip player owns
         * the DAC), then write WITHOUT holding the lock. */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        bool active = !s_muted && s_dac;
        if (active) s_users++;
        xSemaphoreGive(s_lock);

        if (!active) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        int hz = s_tone_hz;
        if (hz == 0) {
            /* Idle: ramp to constant mid-scale code (<=1 code/sample),
             * NO noise-shaping dither (that buzzed through the PAM
             * gain), and no step from the last tone/clip code (blip). */
            for (int i = 0; i < BLOCK_FRAMES; i++) {
                if (s_idle_code < 128) s_idle_code++;
                else if (s_idle_code > 128) s_idle_code--;
                block[i] = (uint8_t)s_idle_code;
            }
            s_lp = 0;
            s_qerr = 0;
        } else {
            float step = 2.0f * 3.14159265f * (float)hz / (float)TONE_RATE_HZ;
            for (int i = 0; i < BLOCK_FRAMES; i++) {
                int16_t v = (int16_t)(sinf(phase) * (float)AMPLITUDE);
                v = (int16_t)((int32_t)v * s_volume_steps / 10);
                block[i] = convert_sample(v);
                phase += step;
                if (phase > 6.2831853f) phase -= 6.2831853f;
            }
        }
        (void)dac_write_all(block, BLOCK_FRAMES);

        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_users--;
        xSemaphoreGive(s_lock);
    }
}

void audio_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    reset_filter_state(0, 4410); /* boot fade 0 -> mid-scale, ~100 ms */
    ESP_ERROR_CHECK(create_channel(TONE_RATE_HZ));
    xTaskCreate(audio_task, "audio", 4096, NULL, 5, NULL);
}

esp_err_t audio_acquire_for_clip(int sample_rate_hz)
{
    /* Mute tones first, then wait for any in-flight tone write to drain
     * (new tone writes stop once muted), then swap the channel rate. */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_muted = true;
    xSemaphoreGive(s_lock);
    for (;;) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        int users = s_users;
        xSemaphoreGive(s_lock);
        if (users == 0) break;
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    /* Keep-alive fast path: prepared clips are all 44.1 kHz, the
     * tone rate - recreating the DAC channel per clip made audible
     * enable/disable blips. Only recreate for a different rate. */
    if (s_dac && s_rate_hz == sample_rate_hz) {
        reset_filter_state(128, 2048);
        ESP_LOGI(TAG, "DAC handed to clip player at %d Hz (channel kept)", sample_rate_hz);
        return ESP_OK;
    }
    delete_channel();
    esp_err_t err = create_channel(sample_rate_hz);
    reset_filter_state(128, 2048); /* fade in from mid-scale (~46 ms, anti-blip) */
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "DAC handed to clip player at %d Hz", sample_rate_hz);
    }
    return err;
}

esp_err_t audio_write_pcm_stereo(const int16_t *buf, size_t bytes)
{
    /* Only the clip task calls this, while it owns the DAC (tones
     * muted and drained), so no lock is needed. Downmixes stereo
     * int16 to mono 8-bit DAC samples centred at 128 (volume and
     * smoothing/noise-shaping applied in convert_sample). */
    if (!s_dac) return ESP_ERR_INVALID_STATE;
    size_t frames = bytes / 4; /* stereo int16 frame = 4 bytes */
    static uint8_t out[512];
    while (frames > 0) {
        size_t chunk = frames > 512 ? 512 : frames;
        for (size_t i = 0; i < chunk; i++) {
            int32_t l = buf[2 * i];
            int32_t r = buf[2 * i + 1];
            int32_t mono = (l + r) / 2;
            mono = mono * s_volume_steps / 10;
            out[i] = convert_sample((int16_t)mono);
        }
        esp_err_t err = dac_write_all(out, chunk);
        if (err != ESP_OK) return err;
        buf += 2 * chunk;
        frames -= chunk;
    }
    return ESP_OK;
}

esp_err_t audio_release_to_tones(void)
{
    if (s_dac && s_rate_hz == TONE_RATE_HZ) {
        /* Channel never left the tone rate: no recreate pop. The
         * tone task's idle ramp brings the output back to 128. */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_muted = false;
        xSemaphoreGive(s_lock);
        ESP_LOGI(TAG, "DAC handed back to tone generator (channel kept)");
        return ESP_OK;
    }
    delete_channel();
    esp_err_t err = create_channel(TONE_RATE_HZ);
    reset_filter_state(128, 2048); /* fade in from mid-scale (~46 ms, anti-blip) */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_muted = false;
    xSemaphoreGive(s_lock);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "DAC handed back to tone generator");
    }
    return err;
}
