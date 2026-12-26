#include "clips.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "audio.h"
#include "board_pins.h"
#include "motor.h"
#include "secondary_outputs.h"
#include "esp_audio_dec_default.h"
#include "esp_audio_simple_dec.h"
#include "esp_audio_simple_dec_default.h"

#define TAG "clips"
#define SD_MOUNT "/sdcard"
#define MAX_CLIPS 32
#define PATH_LEN 72
#define IN_CHUNK 4096

typedef struct {
    char path[PATH_LEN];
    bool merry;
    bool upset;  /* not in the rotation: plays only on throw trigger */
    bool feral;  /* not in the rotation: plays only on power removal */
} clip_t;

/* Priority-queue message types for s_event_q. */
#define PRIO_UPSET 1
#define PRIO_FERAL 2
#define PRIO_BUTTON 3

/* SHOW TABLE: outputs run for the duration of each clip type.
 * Edit freely and recompile - no hardware changes needed (motors
 * and LEDs are independent GPIO outputs, see secondary_outputs.h).
 * Channel legend (toy mechanics):
 *   motor1 = dogs Santa is holding, motor2 = Santa's own movement,
 *   leds   = red eyes, stepper_revs = 360-degree head spins
 *   merry (toy-button press):    Santa + dogs bob along, eyes normal,
 *                                head stays facing front (no spin)
 *   upset (throw detected):      thrashing Santa + dogs, red eyes,
 *                                1 head spin
 *   feral (external pack removed): same hostile preset as upset -
 *                                the scare differs by trigger (thrown
 *                                vs unplugged), not by outputs
 * The stepper is requested here at clip start (motor_request_spins()
 * is non-blocking; each ~5 s revolution runs in its own task, landing
 * facing front again). */
static const show_outputs_t SHOW_MERRY = { .motor1 = true, .motor2 = true, .leds = false, .stepper_revs = 0 };
static const show_outputs_t SHOW_UPSET = { .motor1 = true, .motor2 = true, .leds = true,  .stepper_revs = 1 };
static const show_outputs_t SHOW_FERAL = { .motor1 = true, .motor2 = true, .leds = true,  .stepper_revs = 1 };

static clip_t s_clips[MAX_CLIPS];
static int s_nclips = 0;

/* Shuffle-bag deck: indices into s_clips. */
static int s_deck[MAX_CLIPS];
static int s_deck_len = 0;
static int s_deck_pos = 0;
static int s_startup = -1; /* clip index for the startup merry playback */
static int s_last = -1;

static uint32_t rnd_below(uint32_t n)
{
    return n ? (uint32_t)(esp_random() % n) : 0;
}

static QueueHandle_t s_event_q = NULL; /* upset/feral/button trigger signals */
static volatile bool s_playing = false; /* a clip is inside play_clip() */
static volatile bool s_stop_requested = false; /* console 'r' toggle stop */

/* Upset clips have their own shuffle bag (played on throw detection). */
static int s_upset_deck[MAX_CLIPS];
static int s_upset_len = 0;
static int s_upset_pos = 0;
static int s_upset_last = -1;

static void upset_refill(void)
{
    s_upset_len = 0;
    for (int i = 0; i < s_nclips; i++) {
        if (s_clips[i].upset) s_upset_deck[s_upset_len++] = i;
    }
    for (int i = s_upset_len - 1; i > 0; i--) {
        int j = (int)rnd_below((uint32_t)(i + 1));
        int tmp = s_upset_deck[i];
        s_upset_deck[i] = s_upset_deck[j];
        s_upset_deck[j] = tmp;
    }
    if (s_upset_len > 1 && s_upset_deck[0] == s_upset_last) {
        int j = 1 + (int)rnd_below((uint32_t)(s_upset_len - 1));
        int tmp = s_upset_deck[0];
        s_upset_deck[0] = s_upset_deck[j];
        s_upset_deck[j] = tmp;
    }
    s_upset_pos = 0;
}

static int upset_next(void)
{
    if (s_upset_pos >= s_upset_len) upset_refill();
    if (s_upset_len == 0) return -1;
    int idx = s_upset_deck[s_upset_pos++];
    s_upset_last = idx;
    return idx;
}

/* Feral clips have their own shuffle bag (played on power removal). */
static int s_feral_deck[MAX_CLIPS];
static int s_feral_len = 0;
static int s_feral_pos = 0;
static int s_feral_last = -1;

static void feral_refill(void)
{
    s_feral_len = 0;
    for (int i = 0; i < s_nclips; i++) {
        if (s_clips[i].feral) s_feral_deck[s_feral_len++] = i;
    }
    for (int i = s_feral_len - 1; i > 0; i--) {
        int j = (int)rnd_below((uint32_t)(i + 1));
        int tmp = s_feral_deck[i];
        s_feral_deck[i] = s_feral_deck[j];
        s_feral_deck[j] = tmp;
    }
    if (s_feral_len > 1 && s_feral_deck[0] == s_feral_last) {
        int j = 1 + (int)rnd_below((uint32_t)(s_feral_len - 1));
        int tmp = s_feral_deck[0];
        s_feral_deck[0] = s_feral_deck[j];
        s_feral_deck[j] = tmp;
    }
    s_feral_pos = 0;
}

static int feral_next(void)
{
    if (s_feral_pos >= s_feral_len) feral_refill();
    if (s_feral_len == 0) return -1;
    int idx = s_feral_deck[s_feral_pos++];
    s_feral_last = idx;
    return idx;
}

static void deck_refill(int exclude)
{
    s_deck_len = 0;
    for (int i = 0; i < s_nclips; i++) {
        if (i != exclude && !s_clips[i].upset && !s_clips[i].feral) s_deck[s_deck_len++] = i;
    }
    /* Fisher-Yates shuffle */
    for (int i = s_deck_len - 1; i > 0; i--) {
        int j = (int)rnd_below((uint32_t)(i + 1));
        int tmp = s_deck[i];
        s_deck[i] = s_deck[j];
        s_deck[j] = tmp;
    }
    /* No immediate repeat across the pass boundary */
    if (s_deck_len > 1 && s_deck[0] == s_last) {
        int j = 1 + (int)rnd_below((uint32_t)(s_deck_len - 1));
        int tmp = s_deck[0];
        s_deck[0] = s_deck[j];
        s_deck[j] = tmp;
    }
    s_deck_pos = 0;
}

static int deck_next(void)
{
    if (s_startup >= 0) {
        int idx = s_startup;
        s_startup = -1;
        s_last = idx;
        return idx;
    }
    if (s_deck_pos >= s_deck_len) deck_refill(-1);
    if (s_deck_len == 0) return -1; /* no scheduled clips at all */
    int idx = s_deck[s_deck_pos++];
    s_last = idx;
    return idx;
}

static void deck_init(void)
{
    /* Startup: one random merry clip (excluded from the first pass). */
    s_startup = -1;
    int merry_idx[MAX_CLIPS];
    int n_merry = 0;
    for (int i = 0; i < s_nclips; i++) {
        if (s_clips[i].merry) merry_idx[n_merry++] = i;
    }
    if (n_merry > 0) {
        s_startup = merry_idx[rnd_below((uint32_t)n_merry)];
    }
    s_last = -1;
    deck_refill(s_startup);
}

static bool has_mp3_suffix(const char *name)
{
    size_t len = strlen(name);
    return len > 4 && strcasecmp(name + len - 4, ".mp3") == 0;
}

static void scan_dir(const char *dir, bool merry, bool upset, bool feral)
{
    DIR *d = opendir(dir);
    if (!d) {
        ESP_LOGW(TAG, "no %s directory (copy clips there with prepare_sd.py)", dir);
        return;
    }
    struct dirent *e;
    while ((e = readdir(d)) != NULL && s_nclips < MAX_CLIPS) {
        if (!has_mp3_suffix(e->d_name)) continue;
        clip_t *c = &s_clips[s_nclips];
        if (snprintf(c->path, sizeof(c->path), "%s/%s", dir, e->d_name) >= (int)sizeof(c->path)) {
            ESP_LOGW(TAG, "path too long, skipping: %s", e->d_name);
            continue;
        }
        c->merry = merry;
        c->upset = upset;
        c->feral = feral;
        s_nclips++;
    }
    closedir(d);
}

static bool mount_sd(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1; /* this board's slot is wired 1-bit only */
    slot.clk = SD_CLK_GPIO;
    slot.cmd = SD_CMD_GPIO;
    slot.d0 = SD_D0_GPIO;
    slot.d1 = -1;
    slot.d2 = -1;
    slot.d3 = -1;
    const esp_vfs_fat_sdmmc_mount_config_t mount = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 0,
    };
    sdmmc_card_t *card = NULL;
    /* Retry: mount intermittently times out right after a software
     * reset (card still busy from before) - a short pause fixes it. */
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 3; attempt++) {
        err = esp_vfs_fat_sdmmc_mount(SD_MOUNT, &host, &slot, &mount, &card);
        if (err == ESP_OK) break;
        ESP_LOGW(TAG, "SD mount attempt %d failed (%s), retrying", attempt + 1, esp_err_to_name(err));
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "SD mount failed (%s) - clips disabled, tones continue", esp_err_to_name(err));
        return false;
    }
    ESP_LOGI(TAG, "SD mounted: %s", card ? card->cid.name : "?");
    return true;
}

/* Write decoded PCM (16-bit stereo) to the DAC backend (downmixed to mono there). */
static int16_t *s_stereo = NULL;
static size_t s_stereo_cap = 0;

static esp_err_t write_pcm(const esp_audio_simple_dec_info_t *info, const uint8_t *pcm, size_t bytes)
{
    if (info->channel == 2) {
        return audio_write_pcm_stereo((const int16_t *)pcm, bytes);
    }
    if (info->channel != 1) {
        ESP_LOGW(TAG, "unsupported channel count %d, skipping frame", info->channel);
        return ESP_OK;
    }
    size_t need = bytes * 2; /* mono samples -> stereo pairs */
    if (need > s_stereo_cap) {
        int16_t *nb = realloc(s_stereo, need);
        if (!nb) return ESP_ERR_NO_MEM;
        s_stereo = nb;
        s_stereo_cap = need;
    }
    const int16_t *mono = (const int16_t *)pcm;
    size_t frames = bytes / 2;
    for (size_t i = 0; i < frames; i++) {
        s_stereo[2 * i] = mono[i];
        s_stereo[2 * i + 1] = mono[i];
    }
    return audio_write_pcm_stereo(s_stereo, need);
}

static void play_clip(const clip_t *clip)
{
    s_playing = true;
    s_stop_requested = false;
    FILE *f = fopen(clip->path, "rb");
    if (!f) {
        ESP_LOGW(TAG, "cannot open %s", clip->path);
        s_playing = false;
        return;
    }

    static bool registered = false;
    if (!registered) {
        esp_audio_dec_register_default();
        esp_audio_simple_dec_register_default();
        registered = true;
    }

    static uint8_t dec_cfg_buf[32] = {0};
    esp_audio_simple_dec_cfg_t cfg = {
        .dec_type = ESP_AUDIO_SIMPLE_DEC_TYPE_MP3,
        .dec_cfg = dec_cfg_buf,
        .cfg_size = 0,
        .use_frame_dec = false,
    };
    ESP_LOGI(TAG, "CLIP opening %s", clip->path);
    esp_audio_simple_dec_handle_t dec = NULL;
    esp_audio_err_t err = esp_audio_simple_dec_open(&cfg, &dec);
    ESP_LOGI(TAG, "CLIP decoder open err=%d", err);
    if (err != ESP_AUDIO_ERR_OK || dec == NULL) {
        ESP_LOGW(TAG, "decoder open failed %d for %s", err, clip->path);
        fclose(f);
        s_playing = false;
        return;
    }

    /* Buffer the whole clip into RAM first: SD read bursts during
     * streaming coupled into the DAC/PAM rails as loud static under
     * voice (tone test with SD idle was clean; files measure clean
     * on the host). Clips are small (<= ~400 KB, heap is ~4 MB);
     * fall back to file streaming if malloc fails. */
    uint8_t *file_buf = NULL;
    size_t file_size = 0;
    size_t file_pos = 0;
    if (fseek(f, 0, SEEK_END) == 0) {
        long sz = ftell(f);
        if (sz > 0 && sz <= 4 * 1024 * 1024) {
            file_buf = malloc((size_t)sz);
            if (file_buf && fseek(f, 0, SEEK_SET) == 0 &&
                fread(file_buf, 1, (size_t)sz, f) == (size_t)sz) {
                file_size = (size_t)sz;
                ESP_LOGI(TAG, "CLIP buffered %u bytes in RAM", (unsigned)file_size);
            } else {
                free(file_buf);
                file_buf = NULL;
            }
        }
    }
    if (!file_buf) fseek(f, 0, SEEK_SET); /* file-stream fallback */

    uint8_t *in_buf = malloc(IN_CHUNK);
    size_t out_cap = 8192;
    uint8_t *out_buf = malloc(out_cap);
    bool acquired = false;
    bool logged = false;
    bool failed = false;
    if (in_buf && out_buf) {
        size_t have = 0;
        bool eof = false;
        while (!failed && !s_stop_requested && (!eof || have > 0)) {
            if (!eof && have < IN_CHUNK) {
                size_t got = 0;
                if (file_buf) {
                    if (file_pos < file_size) {
                        got = IN_CHUNK - have;
                        if (got > file_size - file_pos) got = file_size - file_pos;
                        memcpy(in_buf + have, file_buf + file_pos, got);
                        file_pos += got;
                    }
                    if (file_pos >= file_size) eof = true;
                } else {
                    got = fread(in_buf + have, 1, IN_CHUNK - have, f);
                    if (got == 0) eof = true;
                }
                if (got > 0) {
                    have += got;
                    if (!logged) ESP_LOGD(TAG, "CLIP first read %u bytes", (unsigned)got);
                }
            }
            if (have == 0) break;

            esp_audio_simple_dec_raw_t raw = {
                .buffer = in_buf,
                .len = have,
                .consumed = 0,
                .eos = eof,
            };
            esp_audio_simple_dec_out_t out = {
                .buffer = out_buf,
                .len = out_cap,
                .decoded_size = 0,
            };
            err = esp_audio_simple_dec_process(dec, &raw, &out);
            if (!logged) {
                ESP_LOGD(TAG, "CLIP first process err=%d consumed=%u decoded=%u",
                         err, (unsigned)raw.consumed, (unsigned)out.decoded_size);
            }
            if (err == ESP_AUDIO_ERR_BUFF_NOT_ENOUGH && out.needed_size > out_cap) {
                uint8_t *nb = realloc(out_buf, out.needed_size);
                if (!nb) break;
                out_buf = nb;
                out_cap = out.needed_size;
                continue; /* retry same raw input */
            }
            if (err != ESP_AUDIO_ERR_OK) {
                ESP_LOGW(TAG, "decode error %d in %s", err, clip->path);
                failed = true;
                break;
            }
            if (out.decoded_size > 0) {
                esp_audio_simple_dec_info_t info = {0};
                esp_audio_simple_dec_get_info(dec, &info);
                if (!acquired) {
                    if (info.bits_per_sample != 16 || info.sample_rate == 0) {
                        ESP_LOGW(TAG, "unsupported stream %d Hz/%d-bit, skipping %s",
                                 info.sample_rate, info.bits_per_sample, clip->path);
                        failed = true;
                        break;
                    }
                    if (audio_acquire_for_clip((int)info.sample_rate) != ESP_OK) {
                        failed = true;
                        break;
                    }
                    acquired = true;
                }
                if (!logged) {
                    ESP_LOGI(TAG, "CLIP play %s (%u Hz, %d ch)", clip->path,
                             (unsigned)info.sample_rate, info.channel);
                    logged = true;
                }
                if (write_pcm(&info, out_buf, out.decoded_size) != ESP_OK) {
                    failed = true;
                    break;
                }
            }
            if (raw.consumed == 0 && out.decoded_size == 0) {
                if (eof || have >= IN_CHUNK) {
                    ESP_LOGW(TAG, "decoder made no progress in %s", clip->path);
                    failed = true;
                }
                continue; /* read more input */
            }
            have -= raw.consumed;
            if (have > 0 && raw.consumed > 0) {
                memmove(in_buf, in_buf + raw.consumed, have);
            }
        }
    }

    esp_audio_simple_dec_close(dec);
    free(in_buf);
    free(out_buf);
    free(file_buf);
    fclose(f);
    if (acquired) {
        audio_release_to_tones();
    }
    ESP_LOGI(TAG, "CLIP done %s%s", clip->path,
             s_stop_requested ? " (stopped by toggle)" : (failed ? " (with errors)" : ""));
    s_playing = false;
}

static void clips_task(void *arg)
{
    (void)arg;
    if (!mount_sd()) {
        vTaskDelete(NULL);
        return;
    }
    scan_dir(SD_MOUNT "/merry", true, false, false);
    scan_dir(SD_MOUNT "/upset", false, true, false);
    scan_dir(SD_MOUNT "/feral", false, false, true);
    int n_merry = 0, n_upset = 0, n_feral = 0;
    for (int i = 0; i < s_nclips; i++) {
        if (s_clips[i].merry) n_merry++;
        if (s_clips[i].upset) n_upset++;
        if (s_clips[i].feral) n_feral++;
    }
    if (s_nclips == 0) {
        ESP_LOGW(TAG, "no .mp3 clips under %s/merry, %s/upset or %s/feral - "
                      "run scripts/prepare_sd.py and copy the clips to the card",
                 SD_MOUNT, SD_MOUNT, SD_MOUNT);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "%d clips found (%d merry scheduled, "
                  "%d upset on throw, %d feral on power removal); clips play on trigger only (button/shake/pack)",
             s_nclips, n_merry, n_upset, n_feral);

    deck_init();
    /* Interaction-only playback: NO startup clip and NO automatic
     * scheduled rotation (removed by request). Clips play solely on
     * triggers queued by button press (scheduled deck), throw
     * (upset) or pack removal (feral). */
    for (;;) {
        uint8_t prio_type = PRIO_UPSET;
        if (!s_event_q ||
            xQueueReceive(s_event_q, &prio_type, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if (prio_type == PRIO_BUTTON) {
            int bi = deck_next();
            if (bi >= 0) {
                ESP_LOGI(TAG, "button pressed -> playing merry clip");
                secondary_outputs_apply(&SHOW_MERRY);
                motor_request_spins(SHOW_MERRY.stepper_revs);
                play_clip(&s_clips[bi]);
                secondary_outputs_off();
            }
        } else if (prio_type == PRIO_UPSET) {
            int ui = upset_next();
            if (ui >= 0) {
                ESP_LOGI(TAG, "throw detected -> playing upset clip");
                secondary_outputs_apply(&SHOW_UPSET);
                motor_request_spins(SHOW_UPSET.stepper_revs);
                play_clip(&s_clips[ui]);
                secondary_outputs_off();
            }
        } else if (prio_type == PRIO_FERAL) {
            int fi = feral_next();
            if (fi >= 0) {
                ESP_LOGI(TAG, "power removed -> playing feral clip");
                secondary_outputs_apply(&SHOW_FERAL);
                motor_request_spins(SHOW_FERAL.stepper_revs);
                play_clip(&s_clips[fi]);
                secondary_outputs_off();
            }
        }
    }
}

void clips_on_upset_trigger(void)
{
    if (s_event_q) {
        uint8_t type = PRIO_UPSET;
        if (xQueueSend(s_event_q, &type, 0) != pdTRUE) {
            ESP_LOGW(TAG, "upset queue full, upset clip skipped");
        }
    }
}

void clips_on_power_removed(void)
{
    if (s_event_q) {
        uint8_t type = PRIO_FERAL;
        if (xQueueSend(s_event_q, &type, 0) != pdTRUE) {
            ESP_LOGW(TAG, "power-removed queue full, feral clip skipped");
        }
    }
}

void clips_on_button_trigger(void)
{
    if (s_event_q) {
        uint8_t type = PRIO_BUTTON;
        if (xQueueSend(s_event_q, &type, 0) != pdTRUE) {
            ESP_LOGW(TAG, "button queue full, button clip skipped");
        }
    }
}

void clips_toggle_scheduled(void)
{
    if (s_playing) {
        s_stop_requested = true;
        ESP_LOGI(TAG, "toggle: stopping current clip");
    } else {
        ESP_LOGI(TAG, "toggle: starting random scheduled clip");
        clips_on_button_trigger();
    }
}

void clips_start(void)
{
    s_event_q = xQueueCreate(4, sizeof(uint8_t));
    /* MP3 decoding wants a large stack (~20 KB); use 32 KB. */
    if (xTaskCreate(clips_task, "clips", 32768, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create clip player task");
    }
}
