#include "pow_sense.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "clips.h"
#include "pow_detect.h"

#define TAG "pow_sense"

/* GPIO33 = ADC1_CH5 on classic ESP32. Divider: pack+ -> 10k -> GPIO33
 * -> 1k -> GND, pack- -> ESP32 GND (common ground). (GPIO3 is UART0 RX
 * on classic ESP32 -- never connect the divider there.) Change
 * DIVIDER_RATIO if your resistor pair differs:
 * pack_volts = pin_volts * (R_top + R_bottom)/R_bottom. */
#define POW_ADC_UNIT ADC_UNIT_1
#define POW_ADC_CHANNEL ADC_CHANNEL_5
#define DEV_ADC_CHANNEL ADC_CHANNEL_6 /* GPIO34: decoy-pack (toy batteries) sense */
#define DEV_ON_MV 200 /* pin mV above this = decoy pack present (~450 mV live) */
#define DIVIDER_RATIO 11.0f
#define SAMPLES_PER_READ 16
#define SAMPLE_PERIOD_MS 500

static adc_oneshot_unit_handle_t s_adc_unit = NULL;
static adc_cali_handle_t s_cali = NULL;
static float s_last_pack_v = 0.0f;
static bool s_last_present = false;
static bool s_dev_adc_ok = false;

static bool read_pin_mv(adc_channel_t channel, int *out_mv)
{
    long sum = 0;
    for (int i = 0; i < SAMPLES_PER_READ; i++) {
        int mv = 0;
        esp_err_t err;
        if (s_cali) {
            err = adc_oneshot_get_calibrated_result(s_adc_unit, s_cali, channel, &mv);
        } else {
            int raw = 0;
            err = adc_oneshot_read(s_adc_unit, channel, &raw);
            if (err == ESP_OK) mv = raw * 3300 / 4095;
        }
        if (err != ESP_OK) return false;
        sum += mv;
    }
    *out_mv = (int)(sum / SAMPLES_PER_READ);
    return true;
}

static void pow_task(void *arg)
{
    (void)arg;
    const pow_config_t pcfg = {
        /* Generic presence thresholds for an unregulated pack.
         * Tune per pack: 9 V -> on 7.0 / off 6.0; 2xAA -> on 2.6 / off 2.2;
         * 5 V bank -> on 4.5 / off 4.0 (presence only, regulated rail). */
        .present_on_v = 2.5f,
        .present_off_v = 2.0f,
        .on_time_s = 0.5f,
        .off_time_s = 1.0f,
    };
    pow_detector_t det;
    pow_init(&det, &pcfg);

    int64_t last_us = esp_timer_get_time();
    bool was_present = false;
    for (;;) {
        int mv = 0;
        if (read_pin_mv(POW_ADC_CHANNEL, &mv)) {
            float pack_v = (mv / 1000.0f) * DIVIDER_RATIO;
            int64_t now_us = esp_timer_get_time();
            float dt = (float)(now_us - last_us) / 1000000.0f;
            last_us = now_us;
            pow_update(&det, pack_v, dt);

            bool present = pow_is_present(&det);
            s_last_pack_v = pack_v;
            s_last_present = present;
            if (present && !was_present) {
                ESP_LOGI(TAG, "external power PRESENT (pack=%.2f V)", (double)pack_v);
            }
            was_present = present;

            if (pow_take_removed(&det)) {
                /* The feral clip's SHOW row (clips.c) runs the motors,
                 * red-eye LEDs and the 1-rev head spin. */
                ESP_LOGI(TAG, "POWER removed (pack=%.2f V) - feral clip",
                         (double)pack_v);
                clips_on_power_removed();
            }
        }
        /* Decoy-pack (toy batteries) presence transitions on GPIO34:
         * log removal/insertion so tampering with the toy is visible. */
        {
            /* Debounced (3 samples = 1.5 s stable) so loose/near-flat
             * toy batteries bouncing at the threshold don't spam
             * inserted/REMOVED transitions. */
            static bool dev_was = false;
            static bool dev_seen = false;
            static int dev_opposite = 0;
            bool dev_now = pow_sense_secondary_powered();
            if (!dev_seen) {
                dev_was = dev_now;
                dev_seen = true;
                dev_opposite = 0;
                ESP_LOGI(TAG, "decoy pack %s at boot (GPIO34 sense)", dev_was ? "present" : "absent");
            } else if (dev_now != dev_was) {
                if (++dev_opposite >= 3) {
                    dev_was = dev_now;
                    dev_opposite = 0;
                    if (dev_was) {
                        ESP_LOGI(TAG, "decoy batteries inserted (GPIO34 sense live)");
                    } else {
                        ESP_LOGW(TAG, "decoy batteries REMOVED (GPIO34 sense lost - toy batteries taken out)");
                    }
                }
            } else {
                dev_opposite = 0;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

float pow_sense_pack_volts(void)
{
    return s_last_pack_v;
}

bool pow_sense_present(void)
{
    return s_last_present;
}

bool pow_sense_secondary_powered(void)
{
    if (!s_adc_unit || !s_dev_adc_ok) return false;
    int mv = 0;
    /* Decoy-pack presence check (pin ~450 mV with pack in, ~0 out). */
    long sum = 0;
    for (int i = 0; i < 8; i++) {
        int one = 0;
        if (!read_pin_mv(DEV_ADC_CHANNEL, &one)) return false;
        sum += one;
    }
    mv = (int)(sum / 8);
    return mv > DEV_ON_MV;
}

void pow_sense_start(void)
{
    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = POW_ADC_UNIT,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    if (adc_oneshot_new_unit(&unit_cfg, &s_adc_unit) != ESP_OK) {
        ESP_LOGW(TAG, "ADC unit init failed - power sensing disabled");
        return;
    }
    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_oneshot_config_channel(s_adc_unit, POW_ADC_CHANNEL, &chan_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "ADC channel config failed - power sensing disabled");
        return;
    }
    if (adc_oneshot_config_channel(s_adc_unit, DEV_ADC_CHANNEL, &chan_cfg) == ESP_OK) {
        s_dev_adc_ok = true;
    } else {
        ESP_LOGW(TAG, "decoy-pack sense channel config failed - assuming absent");
    }
    /* Classic ESP32 ADC calibration uses line fitting. */
    const adc_cali_line_fitting_config_t cali_cfg = {
        .unit_id = POW_ADC_UNIT,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .default_vref = 1100,
    };
    if (adc_cali_create_scheme_line_fitting(&cali_cfg, &s_cali) != ESP_OK) {
        ESP_LOGW(TAG, "ADC calibration unavailable - using nominal 3.3 V reference");
        s_cali = NULL;
    }
    if (xTaskCreate(pow_task, "pow", 4096, NULL, 2, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create power sense task");
    }
}
