#include "secondary_outputs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"
#include "board_pins.h"
#include "clips.h"
#include "pow_sense.h"

#define TAG "secondary"

/* Unified-circuit outputs (see board_pins.h / secondary_outputs.h):
 * LED1=GPIO26, LED2=GPIO27, motor1 drive=GPIO23, motor2 drive=GPIO19,
 * button input=GPIO32 (active low, internal pullup). The former
 * secondary-device button-pulse + GPIO34 power-sense design is gone:
 * the toy's motors are now driven directly and its button is an input. */

static bool s_led1_on = false;
static bool s_led2_on = false;
static bool s_motor1_on = false;
static bool s_motor2_on = false;

/* Motor drive is 20 kHz LEDC PWM (duty = speed); plain GPIO on/off
 * ran the toy motors at full 5V speed. Speed % is global to both
 * motors (show-table on/off unchanged), adjustable via console
 * 'z'/'x', runtime-only (boot default 100%). */
static int s_motor_speed_pct = 100;
#define MOTOR1_LEDC_CH LEDC_CHANNEL_0
#define MOTOR2_LEDC_CH LEDC_CHANNEL_1

static void apply_motor_duty(int idx)
{
    ledc_channel_t ch = (idx == 1) ? MOTOR1_LEDC_CH : MOTOR2_LEDC_CH;
    bool on = (idx == 1) ? s_motor1_on : s_motor2_on;
    uint32_t duty = on ? (uint32_t)s_motor_speed_pct * 1023 / 100 : 0;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

void secondary_set_led(int idx, bool on)
{
    if (idx != 1 && idx != 2) return;
    gpio_set_level(idx == 1 ? LED1_GPIO : LED2_GPIO, on ? 1 : 0);
    if (idx == 1) s_led1_on = on; else s_led2_on = on;
    ESP_LOGI(TAG, "LED%d %s", idx, on ? "on" : "off");
}

void secondary_toggle_led(int idx)
{
    if (idx == 1) secondary_set_led(1, !s_led1_on);
    else if (idx == 2) secondary_set_led(2, !s_led2_on);
}

void secondary_set_motor(int idx, bool on)
{
    if (idx != 1 && idx != 2) return;
    if (idx == 1) s_motor1_on = on; else s_motor2_on = on;
    apply_motor_duty(idx);
    ESP_LOGI(TAG, "motor%d %s", idx, on ? "on" : "off");
}

void secondary_adjust_motor_speed(int delta_pct)
{
    int v = s_motor_speed_pct + delta_pct;
    if (v < 0) v = 0;
    if (v > 100) v = 100;
    s_motor_speed_pct = v;
    apply_motor_duty(1);
    apply_motor_duty(2);
    ESP_LOGI(TAG, "motor speed %d%%", v);
}

void secondary_toggle_motor(int idx)
{
    if (idx == 1) secondary_set_motor(1, !s_motor1_on);
    else if (idx == 2) secondary_set_motor(2, !s_motor2_on);
}

void secondary_print_state(void)
{
    ESP_LOGI(TAG, "state: LED1=%d LED2=%d motor1=%d motor2=%d button=%d (1=released, 0=pressed) decoy-pack=%d (1=batteries in)",
             s_led1_on ? 1 : 0, s_led2_on ? 1 : 0,
             s_motor1_on ? 1 : 0, s_motor2_on ? 1 : 0,
             gpio_get_level(BUTTON_GPIO),
             pow_sense_secondary_powered() ? 1 : 0);
}

void secondary_outputs_apply(const show_outputs_t *show)
{
    if (!show) return;
    secondary_set_motor(1, show->motor1);
    secondary_set_motor(2, show->motor2);
    secondary_set_led(1, show->leds);
    secondary_set_led(2, show->leds);
}

void secondary_outputs_off(void)
{
    secondary_set_motor(1, false);
    secondary_set_motor(2, false);
    secondary_set_led(1, false);
    secondary_set_led(2, false);
}

/* Button press -> scheduled clip. Polled at 100 Hz, 30 ms debounce,
 * edge-triggered on press (active low), re-armed on release. */
static void button_task(void *arg)
{
    (void)arg;
    int stable = 1; /* released (pullup) */
    int candidate = 1;
    int run = 0;
    for (;;) {
        int level = gpio_get_level(BUTTON_GPIO);
        if (level == candidate) {
            run++;
        } else {
            candidate = level;
            run = 1;
        }
        if (run >= 3 && candidate != stable) {
            stable = candidate;
            if (stable == 0) {
                ESP_LOGI(TAG, "button pressed -> merry clip");
                clips_on_button_trigger();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void secondary_init(void)
{
    const gpio_num_t outs[2] = {LED1_GPIO, LED2_GPIO};
    for (int i = 0; i < 2; i++) {
        gpio_config_t cfg = {
            .pin_bit_mask = 1ULL << outs[i],
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_ERROR_CHECK(gpio_config(&cfg));
        gpio_set_level(outs[i], 0);
    }
    /* Motors: 20 kHz LEDC PWM (10-bit duty), both channels on timer 0. */
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 20000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));
    const struct { gpio_num_t gpio; ledc_channel_t ch; } motor_ch[2] = {
        { MOTOR1_GPIO, MOTOR1_LEDC_CH },
        { MOTOR2_GPIO, MOTOR2_LEDC_CH },
    };
    for (int i = 0; i < 2; i++) {
        ledc_channel_config_t ch_cfg = {
            .gpio_num = motor_ch[i].gpio,
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = motor_ch[i].ch,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
    gpio_config_t btn_cfg = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn_cfg));

    if (xTaskCreate(button_task, "button", 2048, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create button task");
    }
    ESP_LOGI(TAG, "outputs ready (LED1=%d LED2=%d motor1=%d motor2=%d button=%d)",
             LED1_GPIO, LED2_GPIO, MOTOR1_GPIO, MOTOR2_GPIO, BUTTON_GPIO);
}

static void test_step(const char *what, int ms)
{
    ESP_LOGI(TAG, "TEST: %s", what);
    vTaskDelay(pdMS_TO_TICKS(ms));
}

void secondary_run_wiring_test(void)
{
    ESP_LOGI(TAG, "=== wiring self-test start (watch the board) ===");
    secondary_set_led(1, true);
    test_step("LED1 on (GPIO26 -> 220R -> LED1 anode)", 700);
    secondary_set_led(1, false);
    secondary_set_led(2, true);
    test_step("LED2 on (GPIO27 -> 220R -> LED2 anode)", 700);
    secondary_set_led(1, true);
    test_step("both LEDs on", 700);
    secondary_set_led(1, false);
    secondary_set_led(2, false);
    secondary_set_motor(1, true);
    test_step("motor1 on (GPIO23 -> 1k -> NPN -> motor1)", 1200);
    secondary_set_motor(1, false);
    secondary_set_motor(2, true);
    test_step("motor2 on (GPIO19 -> 1k -> NPN -> motor2)", 1200);
    secondary_set_motor(2, false);
    ESP_LOGI(TAG, "=== wiring self-test done (LEDs+motors) ===");
}
