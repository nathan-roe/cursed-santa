#pragma once

#include "hal/gpio_types.h" /* gpio_num_t (IDF 6.x) */

/* Classic-hardware pin map (the only build variant in this tree):
 * Freenove ESP32-WROVER CAM (FNK0060, classic ESP32) seated in its
 * classic GPIO Extension Board. The camera is NOT used (no camera /
 * tracking firmware in this build), so its former DVP pins are free
 * outputs/inputs again. SD slot (GPIO2/14/15) and UART0 console
 * (GPIO1/3 via CH340) keep their pins; everything else fits direct:
 *
 *   Toy motors/button (ex-secondary device, now direct ESP32
 *   outputs - one unified circuit, no separate powered device):
 *     Motor1 drive : GPIO23 -> 1k -> NPN (collector->motor1-,
 *                    emitter->GND; motor1+ -> 5V rail, diode across)
 *     Motor2 drive : GPIO19 -> 1k -> NPN (same topology, motor2)
 *     Button input : GPIO32 (internal pullup; button contact -> GND,
 *                    press reads low; triggers a scheduled clip)
 *   Analog audio: DAC1_CH0 GPIO25 -> module analog L input
 *                  (PAM8403 amp; bench module's ES7148 I2S section
 *                  is dead - 25 MHz crystal not running. I2S pinout
 *                  DIN23/BCK32/LCK19/SCK0 preserved in
 *                  audio_i2s_backup.c.txt for a replacement module)
 *   IMU I2C     : SDA GPIO21, SCL GPIO22 (MPU-6050/6500/9250 family
 *                 at 0x68 - bench module is an MPU-6500, see imu.c)
 *   Pack sense  : GPIO33 ADC1_CH5 (divider node, 10k/1k)
 *   Stepper     : ULN2003 IN1..IN4 = GPIO13/4/5/18 (28BYJ-48; one
 *   counted revolution per burst, lands on the same spot)
 *   LED1 / LED2 : GPIO26 / GPIO27 via 220R
 *   microSD     : CLK GPIO14, CMD GPIO15, DATA GPIO2 (1-bit SDMMC)
 *
 * See docs/BEGINNER_SETUP.md.
 */
#define IMU_SDA      GPIO_NUM_21
#define IMU_SCL      GPIO_NUM_22
#define DAC_AUDIO    GPIO_NUM_25 /* DAC1_CH0 -> module analog L (see audio.c) */
#define STEPPER_IN1  GPIO_NUM_13
#define STEPPER_IN2  GPIO_NUM_4
#define STEPPER_IN3  GPIO_NUM_5
#define STEPPER_IN4  GPIO_NUM_18
#define MOTOR1_GPIO  GPIO_NUM_23 /* ->1k->NPN base. Was GPIO12: pin read 0V at the
                                  * metal with firmware driving it (bench diagnosis
                                  * 2026-12-23) - GPIO23 proven toggling, use it. */
#define MOTOR2_GPIO  GPIO_NUM_19 /* ->1k->NPN base (add 10k pulldown) */
#define BUTTON_GPIO  GPIO_NUM_32 /* input, internal pullup; button contact -> GND (press = low) */
#define LED1_GPIO    GPIO_NUM_26
#define LED2_GPIO    GPIO_NUM_27
#define SD_CLK_GPIO  14
#define SD_CMD_GPIO  15
#define SD_D0_GPIO   2
