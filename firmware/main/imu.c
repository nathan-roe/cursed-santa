#include "imu.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "clips.h"
#include "throw_detect.h"

/* Classic ESP32 default I2C pins (SDA21/SCL22) via the extension
 * tongue. (No camera in this build, so 21/22 are free.) */
#define IMU_SDA GPIO_NUM_21
#define IMU_SCL GPIO_NUM_22

#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_ACCEL_OUT 0x3B
#define MPU6050_REG_ACCEL_CFG 0x1C
#define MPU6050_REG_WHO_AM_I 0x75
/* GY-521 modules ship with varied silicon: MPU-6050 (0x68), MPU-6500
 * (0x70, the bench unit) or MPU-9250 (0x71). Accel register map,
 * PWR_MGMT_1/ACCEL_CFG layout and +/-4 g sensitivity (8192 LSB/g)
 * are compatible across all three for this accel-only firmware. */
#define MPU_WHO_6050 0x68
#define MPU_WHO_6500 0x70
#define MPU_WHO_9250 0x71
#define ACCEL_TOP_SENSITIVITY 8192.0f /* LSB/g at +/-4 g range */

static const char *TAG = "imu";

static bool sccb_write(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t w[2] = {reg, val};
    return i2c_master_transmit(dev, w, sizeof(w), 100) == ESP_OK;
}

static bool sccb_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, 100) == ESP_OK;
}

static i2c_master_dev_handle_t probe_mpu6050(i2c_master_bus_handle_t bus, uint8_t addr)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 100000,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(bus, &cfg, &dev) != ESP_OK) {
        return NULL;
    }
    uint8_t who = 0;
    bool responded = sccb_read(dev, MPU6050_REG_WHO_AM_I, &who);
    bool known = (who == MPU_WHO_6050 || who == MPU_WHO_6500 || who == MPU_WHO_9250);
    if (!responded) {
        ESP_LOGW(TAG, "probe 0x%02x: no response (check power/GND, SDA/SCL)", addr);
    } else if (!known) {
        ESP_LOGW(TAG, "probe 0x%02x: WHO_AM_I=0x%02x (unknown IMU?)", addr, who);
    }
    bool ok = responded && known;
    if (ok) {
        /* Wake up, set accelerometer to +/-4 g range. */
        ok = sccb_write(dev, MPU6050_REG_PWR_MGMT_1, 0x00) &&
             sccb_write(dev, MPU6050_REG_ACCEL_CFG, 0x08);
    }
    if (!ok) {
        i2c_master_bus_rm_device(dev);
        return NULL;
    }
    ESP_LOGI(TAG, "%s found at 0x%02x (WHO_AM_I=0x%02x)",
             who == MPU_WHO_6050 ? "MPU-6050" : (who == MPU_WHO_6500 ? "MPU-6500" : "MPU-9250"),
             addr, who);
    return dev;
}

static bool read_accel_g(i2c_master_dev_handle_t dev, float *ax, float *ay, float *az)
{
    uint8_t buf[6];
    uint8_t reg = MPU6050_REG_ACCEL_OUT;
    if (i2c_master_transmit_receive(dev, &reg, 1, buf, sizeof(buf), 100) != ESP_OK) {
        return false;
    }
    int16_t x = (int16_t)((buf[0] << 8) | buf[1]);
    int16_t y = (int16_t)((buf[2] << 8) | buf[3]);
    int16_t z = (int16_t)((buf[4] << 8) | buf[5]);
    *ax = x / ACCEL_TOP_SENSITIVITY;
    *ay = y / ACCEL_TOP_SENSITIVITY;
    *az = z / ACCEL_TOP_SENSITIVITY;
    return true;
}

/* Log every address that ACKs on the bus (diagnostic for a missing
 * IMU: distinguishes dead bus / no device / device at other addr). */
static void scan_bus(i2c_master_bus_handle_t bus)
{
    int found = 0;
    for (int addr = 0x08; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus, (uint8_t)addr, 100) == ESP_OK) {
            ESP_LOGW(TAG, "I2C scan: device ACKs at 0x%02x", addr);
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "I2C scan: nothing ACKs (bus dead, device unpowered, or SDA/SCL miswired)");
    }
}

static void imu_task(void *arg)
{
    (void)arg;
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,
        .sda_io_num = IMU_SDA,
        .scl_io_num = IMU_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    if (i2c_new_master_bus(&bus_cfg, &bus) != ESP_OK) {
        ESP_LOGW(TAG, "I2C bus create failed - throw detection disabled");
        vTaskDelete(NULL);
        return;
    }
    const throw_config_t tcfg = {
        .spike_threshold_g = 2.0f,
        .spike_time_s = 0.04f,
        .freefall_threshold_g = 0.4f,
        .freefall_time_s = 0.08f,
        .impact_threshold_g = 1.6f,
        .baseline_tau_s = 0.6f,
        .cooldown_s = 3.0f,
    };

    /* Retry forever instead of dying at boot: wiring/power fixes
     * then take effect without a reboot. If reads start failing
     * mid-run (bus wedged by a flexed wire during a shake), reset
     * the bus and re-probe rather than hammering timeouts forever. */
    for (;;) {
        i2c_master_dev_handle_t dev = NULL;
        while (!dev) {
            dev = probe_mpu6050(bus, 0x68);
            if (!dev) dev = probe_mpu6050(bus, 0x69); /* AD0 high strap */
            if (!dev) {
                ESP_LOGW(TAG, "no MPU-6050 on I2C (SDA=%d SCL=%d) - scanning, retry in 5 s",
                         IMU_SDA, IMU_SCL);
                scan_bus(bus);
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
        }

        throw_detector_t det;
        throw_init(&det, &tcfg);
        int64_t last_us = esp_timer_get_time();
        int read_fails = 0;
        while (dev) {
            float ax, ay, az;
            if (read_accel_g(dev, &ax, &ay, &az)) {
                read_fails = 0;
                int64_t now_us = esp_timer_get_time();
                float dt = (float)(now_us - last_us) / 1000000.0f;
                last_us = now_us;
                throw_update(&det, ax, ay, az, dt);
                if (throw_take_triggered(&det)) {
                    /* The upset clip's SHOW row (clips.c) runs the motors,
                     * red-eye LEDs and the 1-rev head spin. */
                    ESP_LOGI(TAG, "THROW detected (a=%.2f,%.2f,%.2f g) - upset clip", ax, ay, az);
                    clips_on_upset_trigger();
                }
            } else if (++read_fails >= 3) {
                ESP_LOGW(TAG, "IMU reads failing - resetting I2C bus and re-probing");
                i2c_master_bus_reset(bus);
                i2c_master_bus_rm_device(dev);
                dev = NULL;
            }
            vTaskDelay(pdMS_TO_TICKS(20)); /* 50 Hz sampling */
        }
    }
}

void imu_start(void)
{
    if (xTaskCreate(imu_task, "imu", 4096, NULL, 3, NULL) != pdPASS) {
        ESP_LOGE(TAG, "failed to create IMU task");
    }
}
