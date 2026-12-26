#include "motor.h"

#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

/* Classic build: ULN2003 driver inputs IN1..IN4 on former camera /
 * freed pins (see board_pins.h). */
#define STEP_IN1 GPIO_NUM_13 /* must match STEPPER_IN1 in board_pins.h (GPIO25 is DAC audio) */
#define STEP_IN2 GPIO_NUM_4
#define STEP_IN3 GPIO_NUM_5
#define STEP_IN4 GPIO_NUM_18

/* 28BYJ-48 full-step: 2048 steps per output revolution (64:1 gear,
 * 32 full steps/motor rev). Adjust if a different stepper is fitted. */
#define STEPS_PER_REV 2048
#define STEP_MIN_US 2000   /* fastest step interval (~500 steps/s; 900 us buzzed/failed to start) */
#define STEP_MAX_US 4000   /* ramp start/end interval (gentle pull-in from rest) */
#define RAMP_STEPS 300     /* accel/decel steps at each end of a rev */

static const char *TAG = "motor";
static QueueHandle_t s_queue;

/* Full-step sequence (IN1..IN4 bits): two coils on at a time. */
static const uint8_t SEQ[4] = {0x3, 0x6, 0xC, 0x9};

static const gpio_num_t s_pins[4] = {STEP_IN1, STEP_IN2, STEP_IN3, STEP_IN4};

static void apply_seq(uint8_t seq)
{
    for (int i = 0; i < 4; i++) {
        gpio_set_level(s_pins[i], (seq >> i) & 1);
    }
}

/* Spin-yield until an absolute deadline (the 100 Hz tick is far too
 * coarse for ~1 ms steps; yielding keeps same-priority tasks fed). */
static void wait_until_us(int64_t deadline_us)
{
    while (esp_timer_get_time() < deadline_us) {
        taskYIELD();
    }
}

static uint32_t step_interval_us(int step_in_rev)
{
    int ramp = step_in_rev;
    int from_end = STEPS_PER_REV - 1 - step_in_rev;
    if (from_end < ramp) ramp = from_end;
    if (ramp >= RAMP_STEPS) return STEP_MIN_US;
    /* Linear ramp STEP_MAX_US -> STEP_MIN_US over RAMP_STEPS steps. */
    return (uint32_t)(STEP_MAX_US -
                      (STEP_MAX_US - STEP_MIN_US) * ramp / RAMP_STEPS);
}

static void run_revolutions(int count)
{
    static int phase = 0; /* next sequence index; carried across bursts
                             * so consecutive bursts continue smoothly */
    for (int r = 0; r < count; r++) {
        int64_t deadline = esp_timer_get_time();
        for (int s = 0; s < STEPS_PER_REV; s++) {
            apply_seq(SEQ[phase]);
            phase = (phase + 3) & 3; /* direction reversed (was CW, now CCW):
                                      * unwraps wire twist from previous bursts */
            deadline += (int64_t)step_interval_us(s);
            wait_until_us(deadline);
        }
    }
    apply_seq(0); /* de-energize coils between bursts (no holding heat) */
}

static void motor_task(void *arg)
{
    (void)arg;
    uint8_t count = 0;
    for (;;) {
        if (xQueueReceive(s_queue, &count, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "stepper %d revolution(s)", count);
            run_revolutions(count);
            ESP_LOGI(TAG, "stepper done");
        }
    }
}

void motor_init(void)
{
    uint64_t mask = 0;
    for (int i = 0; i < 4; i++) {
        mask |= 1ULL << s_pins[i];
    }
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));
    apply_seq(0);
    s_queue = xQueueCreate(4, sizeof(uint8_t));
    xTaskCreate(motor_task, "stepper", 4096, NULL, 3, NULL);
}

void motor_request_spins(int count)
{
    if (count <= 0) return;
    uint8_t n = (uint8_t)count;
    if (s_queue && xQueueSend(s_queue, &n, 0) != pdTRUE) {
        ESP_LOGW(TAG, "stepper queue full, revolution request dropped");
    }
}
