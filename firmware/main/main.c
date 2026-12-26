/*
 * Motion audio tracker (no camera): MPU-6050 shake/throw ->
 * upset clip; external-pack removal -> feral clip; merry clips on
 * toy-button press or console 'r' (interaction-only, no automatic
 * scheduling). Per-clip motors/LEDs/head-spin are the SHOW TABLE
 * in clips.c.
 *
 * Classic-hardware build: Freenove ESP32-WROVER CAM (FNK0060, classic
 * ESP32) seated in its classic GPIO Extension Board. The board's
 * attached OV2640 camera is NOT used (no camera/tracking firmware in
 * this build — its former DVP pins are free GPIOs, see board_pins.h).
 * See docs/BEGINNER_SETUP.md.
 *
 * Pin map (classic ESP32):
 *   Analog audio : DAC1_CH0 GPIO25 -> module analog L input
 *                  (PAM8403 amp; ES7148 I2S section dead on bench
 *                  module - 25 MHz crystal not running, see audio.c.
 *                  I2S backend: audio_i2s_backup.c.txt)
 *   IMU I2C      : SDA 21, SCL 22 (MPU-6050/6500/9250 @ 0x68)
 *   Pack sense   : GPIO33 ADC1_CH5 (10k/1k divider node)
 *   Stepper      : ULN2003 IN1..IN4 = GPIO13/4/5/18 (28BYJ-48, one
 *                  counted revolution per burst, CCW; GPIO2 is SD DATA)
 *   Toy motors   : motor1 GPIO12, motor2 GPIO19 (each ->1k->NPN,
 *                  collector->motor-, emitter->GND, motor+ -> 5V)
 *   Toy button   : GPIO32 input (internal pullup, contact -> GND;
 *                  press triggers a merry clip, SHOW_MERRY in clips.c)
 *   LED1 / LED2  : GPIO26 / GPIO27 via 220R
 *   microSD      : CLK 14, CMD 15, DATA 2 (1-bit SDMMC)
 *   Console      : UART0 GPIO1/3 via CH340 (USB-C/Micro-USB)
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "audio.h"
#include "board_pins.h"
#include "clips.h"
#include "imu.h"
#include "motor.h"
#include "pow_sense.h"
#include "secondary_outputs.h"

static const char *TAG = "tracker";

/* Serial-console keys (USB monitor):
 *   'a' 880 Hz tone test (3 s),
 *   's' wiring self-test (motors, LEDs),
 *   'v' print pack voltage/presence,
 *   '+'/'-' volume up/down (10% steps), 'o' print states,
 *   '1'/'2' toggle LED1/LED2, 'm'/'n' toggle motor1/motor2,
 *   't' stepper 1 rev (CCW), 'p' simulate toy-button press,
 *   'r' toggle random merry clip (start/stop),
 *   'z'/'x' motor speed down/up (10% steps, boot default 100%).
 *   (The physical toy button, GPIO32, also triggers a clip.) */
static void console_task(void *arg)
{
    (void)arg;
    for (;;) {
        int c = fgetc(stdin);
        if (c == EOF) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        /* Bench-test hooks for the outputs (motors/LEDs are
         * otherwise driven by clip playback, see clips.c SHOW TABLE). */
        if (c == '1') secondary_toggle_led(1);
        if (c == '2') secondary_toggle_led(2);
        if (c == 'm' || c == 'M') secondary_toggle_motor(1);
        if (c == 'n' || c == 'N') secondary_toggle_motor(2);
        if (c == 't' || c == 'T') {
            ESP_LOGI(TAG, "TEST: stepper 1 rev CCW (console 't')");
            motor_request_spins(1);
        }
        if (c == 'p' || c == 'P') {
            ESP_LOGI(TAG, "TEST: simulated button press (console 'p')");
            clips_on_button_trigger();
        }
        if (c == 'r' || c == 'R') {
            ESP_LOGI(TAG, "TEST: toggle random clip (console 'r')");
            clips_toggle_scheduled();
        }
        if (c == 'z' || c == 'Z') secondary_adjust_motor_speed(-10);
        if (c == 'x' || c == 'X') secondary_adjust_motor_speed(10);
        if (c == 'a' || c == 'A') {
            /* Bench-test hook: fixed-level 880 Hz tone to prove the
             * amp/speaker path independently of SD clip levels. */
            ESP_LOGI(TAG, "TEST: 880 Hz tone 3 s (listen at the speaker)");
            audio_set_tone_hz(880);
            vTaskDelay(pdMS_TO_TICKS(3000));
            audio_set_tone_hz(0);
        }
        if (c == '+') audio_adjust_volume(1);
        if (c == '-') audio_adjust_volume(-1);
        if (c == 'o' || c == 'O') secondary_print_state();
        if (c == 'v' || c == 'V') {
            ESP_LOGI(TAG, "pack sense: %.2f V, present=%d (divider 10k/1k into GPIO33; "
                          "~0 V with pack unplugged, ~pack volts plugged in)",
                     (double)pow_sense_pack_volts(),
                     pow_sense_present() ? 1 : 0);
        }
        if (c == 's' || c == 'S') {
            /* Wiring self-test: narrated one output at a time so a
             * builder can match each log line to the part that moves
             * or lights. Blocking ~5 s in this console task. */
            secondary_run_wiring_test();
            ESP_LOGI(TAG, "TEST: stepper one revolution (GPIO13/4/5/18 -> ULN2003)");
            motor_request_spins(1);
            vTaskDelay(pdMS_TO_TICKS(6000)); /* one slow rev takes ~5 s */
            ESP_LOGI(TAG, "=== full wiring self-test done ===");
        }
    }
}

void app_main(void)
{
    /* Boot diagnostics for wiring/power debugging: why did we reset
     * (power-on vs brownout vs watchdog) is the first thing to check
     * when the motors make the board restart. */
    const char *rst_name = "unknown";
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON: rst_name = "power-on"; break;
        case ESP_RST_EXT: rst_name = "external reset"; break;
        case ESP_RST_SW: rst_name = "software reset"; break;
        case ESP_RST_PANIC: rst_name = "panic/exception"; break;
        case ESP_RST_INT_WDT: rst_name = "interrupt watchdog"; break;
        case ESP_RST_TASK_WDT: rst_name = "task watchdog"; break;
        case ESP_RST_WDT: rst_name = "watchdog"; break;
        case ESP_RST_BROWNOUT: rst_name = "BROWNOUT (supply sagging -- check PSU/loads)"; break;
        case ESP_RST_USB: rst_name = "USB reset"; break;
        default: break;
    }
    ESP_LOGI(TAG, "boot: reset reason=%s (%d) free heap=%u",
             rst_name, (int)esp_reset_reason(),
             (unsigned)esp_get_free_heap_size());

    audio_init();
    motor_init();
    secondary_init();
    /* Boot heartbeat: brief both-LED flash proves LED1+LED2 wiring
     * (GPIO26/27 via 220R) before anything else depends on them.
     * Motors are deliberately NOT pulsed at boot. */
    secondary_set_led(1, true);
    secondary_set_led(2, true);
    vTaskDelay(pdMS_TO_TICKS(300));
    secondary_set_led(1, false);
    secondary_set_led(2, false);
    ESP_LOGI(TAG, "LED boot flash done (press 's' in monitor for full wiring self-test)");
    ESP_LOGI(TAG, "audio ready (no camera in this build)");

    xTaskCreate(console_task, "console", 4096, NULL, 4, NULL);
    clips_start(); /* SD clip player (tones work even without a card) */
    imu_start(); /* MPU-6050 throw detection (-> upset clip); safe if absent */
    pow_sense_start(); /* external pack presence (-> feral clip on removal) */

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
