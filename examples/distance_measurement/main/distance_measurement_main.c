/*
 * SPDX-FileCopyrightText: 2026
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include "vl53l1x.h"

#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "DISTANCE_MEAS";

#define I2C_MASTER_PORT                 I2C_NUM_0
#define I2C_MASTER_SDA_GPIO             GPIO_NUM_4
#define I2C_MASTER_SCL_GPIO             GPIO_NUM_5
#define I2C_MASTER_FREQ_HZ              400000
#define VL53L1X_I2C_ADDRESS             0x29
#define VL53L1X_XSHUT_GPIO              (-1)
#define VL53L1X_DISTANCE_MODE_LONG      2
#define VL53L1X_TIMING_BUDGET_MS        100
#define VL53L1X_INTERMEASUREMENT_MS     120
#define SAMPLE_LOG_PERIOD_MS            250

static void i2c_scan(i2c_port_t i2c_port)
{
    bool found_any = false;

    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        i2c_cmd_handle_t cmd = i2c_cmd_link_create();
        if (cmd == NULL) {
            ESP_LOGE(TAG, "Failed to allocate I2C command link");
            return;
        }

        i2c_master_start(cmd);
        i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
        i2c_master_stop(cmd);
        esp_err_t err = i2c_master_cmd_begin(i2c_port, cmd, pdMS_TO_TICKS(20));
        i2c_cmd_link_delete(cmd);

        if (err == ESP_OK) {
            ESP_LOGI(TAG, "I2C device detected at 0x%02X", addr);
            found_any = true;
        }
    }

    if (!found_any) {
        ESP_LOGW(TAG, "No I2C devices found on SDA=%d SCL=%d", I2C_MASTER_SDA_GPIO, I2C_MASTER_SCL_GPIO);
    }
}

void app_main(void)
{
    vl53l1x_dev_t sensor = {0};
    vl53l1x_measurement_t measurement = {0};
    uint16_t sensor_id = 0;

    vl53l1x_config_t config = {
        .i2c_port = I2C_MASTER_PORT,
        .i2c_address = VL53L1X_I2C_ADDRESS,
        .sda_gpio = I2C_MASTER_SDA_GPIO,
        .scl_gpio = I2C_MASTER_SCL_GPIO,
        .xshut_gpio = VL53L1X_XSHUT_GPIO,
        .i2c_clock_hz = I2C_MASTER_FREQ_HZ,
        .timing_budget_ms = VL53L1X_TIMING_BUDGET_MS,
        .intermeasurement_ms = VL53L1X_INTERMEASUREMENT_MS,
        .distance_mode = VL53L1X_DISTANCE_MODE_LONG,
    };

    ESP_LOGI(TAG, "Initializing VL53L1X on ESP32-H2");
    ESP_LOGI(TAG, "Pins: SDA=%d SCL=%d XSHUT=%d", I2C_MASTER_SDA_GPIO, I2C_MASTER_SCL_GPIO, VL53L1X_XSHUT_GPIO);

    esp_err_t err = vl53l1x_init(&sensor, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "VL53L1X init failed: %s", esp_err_to_name(err));
        if (sensor.i2c_initialized) {
            i2c_scan(config.i2c_port);
        }
        return;
    }

    err = vl53l1x_get_sensor_id(&sensor, &sensor_id);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read sensor ID: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI(TAG, "VL53L1X sensor ID: 0x%04X", sensor_id);

    ESP_LOGI(TAG, "Single-shot ranging ready");

    while (true) {
        err = vl53l1x_read_single_measurement(&sensor, &measurement, config.intermeasurement_ms + 100);
        if (err == ESP_OK) {
            ESP_LOGI(TAG,
                     "distance=%u mm status=%s(%u) signal=%u kcps ambient=%u kcps spads=%u stream=%u",
                     measurement.distance_mm,
                     vl53l1x_range_status_to_str(measurement.range_status),
                     measurement.range_status,
                     measurement.signal_rate_kcps,
                     measurement.ambient_rate_kcps,
                     measurement.effective_spad_count,
                     measurement.stream_count);
        } else {
            ESP_LOGW(TAG, "Measurement failed: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_LOG_PERIOD_MS));
    }
}
