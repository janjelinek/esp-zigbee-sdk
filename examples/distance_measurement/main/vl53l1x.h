/*
 * SPDX-FileCopyrightText: 2026
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Minimal VL53L1X ESP-IDF port based on STMicroelectronics VL53L1X API.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"

typedef struct {
    i2c_port_t i2c_port;
    uint8_t i2c_address;
    gpio_num_t sda_gpio;
    gpio_num_t scl_gpio;
    int xshut_gpio;
    uint32_t i2c_clock_hz;
    uint16_t timing_budget_ms;
    uint16_t intermeasurement_ms;
    uint16_t distance_mode;
} vl53l1x_config_t;

typedef struct {
    vl53l1x_config_t cfg;
    bool i2c_initialized;
} vl53l1x_dev_t;

typedef struct {
    uint16_t distance_mm;
    uint16_t signal_rate_kcps;
    uint16_t ambient_rate_kcps;
    uint16_t effective_spad_count;
    uint8_t range_status;
    uint8_t stream_count;
} vl53l1x_measurement_t;

esp_err_t vl53l1x_init(vl53l1x_dev_t *dev, const vl53l1x_config_t *config);
esp_err_t vl53l1x_start_ranging(vl53l1x_dev_t *dev);
esp_err_t vl53l1x_stop_ranging(vl53l1x_dev_t *dev);
esp_err_t vl53l1x_read_measurement(vl53l1x_dev_t *dev, vl53l1x_measurement_t *measurement, uint32_t timeout_ms);
esp_err_t vl53l1x_read_single_measurement(vl53l1x_dev_t *dev, vl53l1x_measurement_t *measurement, uint32_t timeout_ms);
esp_err_t vl53l1x_get_sensor_id(vl53l1x_dev_t *dev, uint16_t *sensor_id);
const char *vl53l1x_range_status_to_str(uint8_t range_status);
