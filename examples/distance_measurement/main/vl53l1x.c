/*
 * SPDX-FileCopyrightText: 2026
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
 * Minimal VL53L1X ESP-IDF port based on STMicroelectronics VL53L1X API.
 */

#include "vl53l1x.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "VL53L1X";

#define VL53L1X_SOFT_RESET                                                   0x0000
#define VL53L1X_OSC_MEASURED__FAST_OSC__FREQUENCY                            0x0006
#define VL53L1X_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND                        0x0008
#define VL53L1X_VHV_CONFIG__INIT                                             0x000B
#define VL53L1X_ALGO__PART_TO_PART_RANGE_OFFSET_MM                           0x001E
#define VL53L1X_MM_CONFIG__OUTER_OFFSET_MM                                   0x0022
#define VL53L1X_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS                           0x0024
#define VL53L1X_PAD_I2C_HV__EXTSUP_CONFIG                                    0x002E
#define VL53L1X_FIRMWARE__SYSTEM_STATUS                                      0x00E5
#define VL53L1X_IDENTIFICATION__MODEL_ID                                     0x010F
#define SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS                            0x0036
#define SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS                          0x0037
#define ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM                         0x0039
#define ALGO__RANGE_IGNORE_VALID_HEIGHT_MM                                   0x003E
#define ALGO__RANGE_MIN_CLIP                                                 0x003F
#define ALGO__CONSISTENCY_CHECK__TOLERANCE                                   0x0040
#define VL53L1X_RESULT__RANGE_STATUS                                         0x0089
#define VL53L1X_RESULT__STREAM_COUNT                                         0x008B
#define VL53L1X_RESULT__DSS_ACTUAL_EFFECTIVE_SPADS_SD0                       0x008C
#define VL53L1X_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0               0x0096
#define VL53L1X_RESULT__PEAK_SIGNAL_COUNT_RATE_CROSSTALK_CORRECTED_MCPS_SD0  0x0098
#define VL53L1X_RESULT__OSC_CALIBRATE_VAL                                    0x00DE
#define SYSTEM__THRESH_RATE_HIGH                                             0x0050
#define SYSTEM__THRESH_RATE_LOW                                              0x0052
#define DSS_CONFIG__APERTURE_ATTENUATION                                     0x0057
#define VL53L1X_SYSTEM__INTERMEASUREMENT_PERIOD                              0x006C
#define RANGE_CONFIG__SIGMA_THRESH                                           0x0064
#define RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS                          0x0066
#define SYSTEM__GROUPED_PARAMETER_HOLD_0                                     0x0071
#define SYSTEM__SEED_CONFIG                                                  0x0077
#define VL53L1X_SYSTEM__MODE_START                                           0x0087
#define SYSTEM__SEQUENCE_CONFIG                                              0x0081
#define SYSTEM__GROUPED_PARAMETER_HOLD                                       0x0082
#define GPIO_HV_MUX__CTRL                                                    0x0030
#define GPIO__TIO_HV_STATUS                                                  0x0031
#define SYSTEM__INTERRUPT_CLEAR                                              0x0086
#define PHASECAL_CONFIG__TIMEOUT_MACROP                                      0x004B
#define DSS_CONFIG__ROI_MODE_CONTROL                                         0x004F
#define DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT                            0x0054
#define RANGE_CONFIG__TIMEOUT_MACROP_A_HI                                    0x005E
#define RANGE_CONFIG__TIMEOUT_MACROP_B_HI                                    0x0061
#define RANGE_CONFIG__VCSEL_PERIOD_A                                         0x0060
#define RANGE_CONFIG__VCSEL_PERIOD_B                                         0x0063
#define RANGE_CONFIG__VALID_PHASE_HIGH                                       0x0069
#define SD_CONFIG__WOI_SD0                                                   0x0078
#define SD_CONFIG__INITIAL_PHASE_SD0                                         0x007A
#define SYSTEM__GROUPED_PARAMETER_HOLD_1                                     0x007C
#define SD_CONFIG__QUANTIFIER                                                0x007E
#define RESULT__AMBIENT_COUNT_RATE_MCPS_SD                                   0x0090

#define VL53L1X_BOOT_TIMEOUT_MS                                              1000
#define VL53L1X_DATA_READY_POLL_MS                                           5
#define VL53L1X_I2C_TIMEOUT_MS                                               100

static esp_err_t vl53l1x_write(vl53l1x_dev_t *dev, uint16_t reg, const uint8_t *data, size_t len)
{
    uint8_t buffer[10];

    if (len + 2 > sizeof(buffer)) {
        return ESP_ERR_INVALID_SIZE;
    }

    buffer[0] = (uint8_t)(reg >> 8);
    buffer[1] = (uint8_t)(reg & 0xFF);
    if (len > 0 && data != NULL) {
        memcpy(&buffer[2], data, len);
    }

    return i2c_master_write_to_device(dev->cfg.i2c_port, dev->cfg.i2c_address, buffer, len + 2,
                                      pdMS_TO_TICKS(VL53L1X_I2C_TIMEOUT_MS));
}

static esp_err_t vl53l1x_read(vl53l1x_dev_t *dev, uint16_t reg, uint8_t *data, size_t len)
{
    uint8_t reg_buf[2] = {
        (uint8_t)(reg >> 8),
        (uint8_t)(reg & 0xFF),
    };

    return i2c_master_write_read_device(dev->cfg.i2c_port, dev->cfg.i2c_address, reg_buf, sizeof(reg_buf), data, len,
                                        pdMS_TO_TICKS(VL53L1X_I2C_TIMEOUT_MS));
}

static esp_err_t vl53l1x_write_byte(vl53l1x_dev_t *dev, uint16_t reg, uint8_t value)
{
    return vl53l1x_write(dev, reg, &value, 1);
}

static esp_err_t vl53l1x_write_word(vl53l1x_dev_t *dev, uint16_t reg, uint16_t value)
{
    uint8_t data[2] = {
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF),
    };

    return vl53l1x_write(dev, reg, data, sizeof(data));
}

static esp_err_t vl53l1x_write_dword(vl53l1x_dev_t *dev, uint16_t reg, uint32_t value)
{
    uint8_t data[4] = {
        (uint8_t)(value >> 24),
        (uint8_t)(value >> 16),
        (uint8_t)(value >> 8),
        (uint8_t)(value & 0xFF),
    };

    return vl53l1x_write(dev, reg, data, sizeof(data));
}

static esp_err_t vl53l1x_read_byte(vl53l1x_dev_t *dev, uint16_t reg, uint8_t *value)
{
    return vl53l1x_read(dev, reg, value, 1);
}

static esp_err_t vl53l1x_read_word(vl53l1x_dev_t *dev, uint16_t reg, uint16_t *value)
{
    uint8_t data[2];
    esp_err_t err = vl53l1x_read(dev, reg, data, sizeof(data));
    if (err != ESP_OK) {
        return err;
    }

    *value = ((uint16_t)data[0] << 8) | data[1];
    return ESP_OK;
}

static esp_err_t vl53l1x_wait_for_boot(vl53l1x_dev_t *dev)
{
    uint8_t state = 0;
    esp_err_t last_err = ESP_ERR_TIMEOUT;

    for (uint32_t elapsed = 0; elapsed < VL53L1X_BOOT_TIMEOUT_MS; elapsed += VL53L1X_DATA_READY_POLL_MS) {
        esp_err_t err = vl53l1x_read_byte(dev, VL53L1X_FIRMWARE__SYSTEM_STATUS, &state);
        if (err == ESP_OK && (state & 0x01) != 0) {
            return ESP_OK;
        }
        last_err = err;
        vTaskDelay(pdMS_TO_TICKS(VL53L1X_DATA_READY_POLL_MS));
    }

    return (last_err == ESP_OK) ? ESP_ERR_TIMEOUT : last_err;
}

static esp_err_t vl53l1x_soft_reset(vl53l1x_dev_t *dev)
{
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_SOFT_RESET, 0x00), "", "soft reset low failed");
    esp_rom_delay_us(100);
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_SOFT_RESET, 0x01), "", "soft reset high failed");
    vTaskDelay(pdMS_TO_TICKS(5));
    return ESP_OK;
}

static esp_err_t vl53l1x_check_data_ready(vl53l1x_dev_t *dev, bool *ready)
{
    uint8_t mux_ctrl = 0;
    uint8_t status = 0;
    uint8_t polarity = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, GPIO_HV_MUX__CTRL, &mux_ctrl), "", "gpio mux read failed");
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, GPIO__TIO_HV_STATUS, &status), "", "data ready status failed");
    polarity = !((mux_ctrl & 0x10) >> 4);
    *ready = ((status & 0x01) == polarity);
    return ESP_OK;
}

static void vl53l1x_log_timeout_state(vl53l1x_dev_t *dev)
{
    uint8_t mux_ctrl = 0xFF;
    uint8_t gpio_status = 0xFF;
    uint8_t mode_start = 0xFF;
    uint8_t stream_count = 0xFF;
    uint8_t range_status = 0xFF;
    uint8_t firmware_status = 0xFF;
    esp_err_t err_mux = vl53l1x_read_byte(dev, GPIO_HV_MUX__CTRL, &mux_ctrl);
    esp_err_t err_gpio = vl53l1x_read_byte(dev, GPIO__TIO_HV_STATUS, &gpio_status);
    esp_err_t err_mode = vl53l1x_read_byte(dev, VL53L1X_SYSTEM__MODE_START, &mode_start);
    esp_err_t err_stream = vl53l1x_read_byte(dev, VL53L1X_RESULT__STREAM_COUNT, &stream_count);
    esp_err_t err_range = vl53l1x_read_byte(dev, VL53L1X_RESULT__RANGE_STATUS, &range_status);
    esp_err_t err_fw = vl53l1x_read_byte(dev, VL53L1X_FIRMWARE__SYSTEM_STATUS, &firmware_status);

    ESP_LOGW(TAG,
             "timeout diag: mux_ctrl=0x%02X(%s) gpio_status=0x%02X(%s) mode_start=0x%02X(%s) stream=0x%02X(%s) range_status=0x%02X(%s) fw_status=0x%02X(%s)",
             mux_ctrl, esp_err_to_name(err_mux),
             gpio_status, esp_err_to_name(err_gpio),
             mode_start, esp_err_to_name(err_mode),
             stream_count, esp_err_to_name(err_stream),
             range_status, esp_err_to_name(err_range),
             firmware_status, esp_err_to_name(err_fw));
}

static esp_err_t vl53l1x_clear_interrupt(vl53l1x_dev_t *dev)
{
    return vl53l1x_write_byte(dev, SYSTEM__INTERRUPT_CLEAR, 0x01);
}

static esp_err_t vl53l1x_get_timing_budget_ms(vl53l1x_dev_t *dev, uint16_t *timing_budget_ms)
{
    uint16_t value = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, &value), "", "timing budget read failed");

    switch (value) {
    case 0x001D:
        *timing_budget_ms = 15;
        break;
    case 0x0051:
    case 0x001E:
        *timing_budget_ms = 20;
        break;
    case 0x00D6:
    case 0x0060:
        *timing_budget_ms = 33;
        break;
    case 0x01AE:
    case 0x00AD:
        *timing_budget_ms = 50;
        break;
    case 0x02E1:
    case 0x01CC:
        *timing_budget_ms = 100;
        break;
    case 0x03E1:
    case 0x02D9:
        *timing_budget_ms = 200;
        break;
    case 0x0591:
    case 0x048F:
        *timing_budget_ms = 500;
        break;
    default:
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

static esp_err_t vl53l1x_set_timing_budget_ms(vl53l1x_dev_t *dev, uint16_t timing_budget_ms)
{
    uint16_t distance_mode = 0;
    uint8_t phasecal = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, PHASECAL_CONFIG__TIMEOUT_MACROP, &phasecal), "", "distance mode read failed");
    distance_mode = (phasecal == 0x14) ? 1 : (phasecal == 0x0A ? 2 : 0);
    ESP_RETURN_ON_FALSE(distance_mode != 0, ESP_ERR_INVALID_STATE, "", "unsupported distance mode");

    if (distance_mode == 1) {
        switch (timing_budget_ms) {
        case 15:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x001D), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x0027), "", "tb short b");
            break;
        case 20:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x0051), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x006E), "", "tb short b");
            break;
        case 33:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x00D6), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x006E), "", "tb short b");
            break;
        case 50:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x01AE), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x01E8), "", "tb short b");
            break;
        case 100:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x02E1), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x0388), "", "tb short b");
            break;
        case 200:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x03E1), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x0496), "", "tb short b");
            break;
        case 500:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x0591), "", "tb short a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x05C1), "", "tb short b");
            break;
        default:
            return ESP_ERR_INVALID_ARG;
        }
    } else {
        switch (timing_budget_ms) {
        case 20:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x001E), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x0022), "", "tb long b");
            break;
        case 33:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x0060), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x006E), "", "tb long b");
            break;
        case 50:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x00AD), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x00C6), "", "tb long b");
            break;
        case 100:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x01CC), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x01EA), "", "tb long b");
            break;
        case 200:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x02D9), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x02F8), "", "tb long b");
            break;
        case 500:
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_A_HI, 0x048F), "", "tb long a");
            ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__TIMEOUT_MACROP_B_HI, 0x04A4), "", "tb long b");
            break;
        default:
            return ESP_ERR_INVALID_ARG;
        }
    }

    return ESP_OK;
}

static esp_err_t vl53l1x_set_distance_mode(vl53l1x_dev_t *dev, uint16_t distance_mode)
{
    ESP_RETURN_ON_FALSE(distance_mode == 1 || distance_mode == 2, ESP_ERR_INVALID_ARG, "", "invalid distance mode");

    if (distance_mode == 1) {
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, PHASECAL_CONFIG__TIMEOUT_MACROP, 0x14), "", "dm short phase");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VCSEL_PERIOD_A, 0x07), "", "dm short vcsel a");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VCSEL_PERIOD_B, 0x05), "", "dm short vcsel b");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VALID_PHASE_HIGH, 0x38), "", "dm short phase high");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SD_CONFIG__WOI_SD0, 0x0705), "", "dm short woi");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SD_CONFIG__INITIAL_PHASE_SD0, 0x0606), "", "dm short init phase");
    } else {
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, PHASECAL_CONFIG__TIMEOUT_MACROP, 0x0A), "", "dm long phase");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VCSEL_PERIOD_A, 0x0F), "", "dm long vcsel a");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VCSEL_PERIOD_B, 0x0D), "", "dm long vcsel b");
        ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, RANGE_CONFIG__VALID_PHASE_HIGH, 0xB8), "", "dm long phase high");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SD_CONFIG__WOI_SD0, 0x0F0D), "", "dm long woi");
        ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SD_CONFIG__INITIAL_PHASE_SD0, 0x0E0E), "", "dm long init phase");
    }

    return ESP_OK;
}

static esp_err_t vl53l1x_set_intermeasurement_ms(vl53l1x_dev_t *dev, uint16_t intermeasurement_ms)
{
    uint16_t osc = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_RESULT__OSC_CALIBRATE_VAL, &osc), "", "osc read failed");
    osc &= 0x03FF;
    ESP_RETURN_ON_FALSE(osc != 0, ESP_ERR_INVALID_RESPONSE, "", "invalid osc calibration");

    return vl53l1x_write_dword(dev, VL53L1X_SYSTEM__INTERMEASUREMENT_PERIOD,
                               (uint32_t)(osc * intermeasurement_ms * 1.075f));
}

static esp_err_t vl53l1x_sensor_init_sequence(vl53l1x_dev_t *dev)
{
    uint16_t offset_mm = 0;

    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_DSS_CONFIG__TARGET_TOTAL_RATE_MCPS, 0x0A00), "", "target total rate failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, GPIO__TIO_HV_STATUS, 0x02), "", "gpio status config failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SIGMA_ESTIMATOR__EFFECTIVE_PULSE_WIDTH_NS, 0x08), "", "pulse width failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SIGMA_ESTIMATOR__EFFECTIVE_AMBIENT_WIDTH_NS, 0x10), "", "ambient width failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, ALGO__CROSSTALK_COMPENSATION_VALID_HEIGHT_MM, 0x01), "", "xtalk height failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, ALGO__RANGE_IGNORE_VALID_HEIGHT_MM, 0xFF), "", "range ignore failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, ALGO__RANGE_MIN_CLIP, 0x00), "", "range min clip failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, ALGO__CONSISTENCY_CHECK__TOLERANCE, 0x02), "", "consistency tolerance failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SYSTEM__THRESH_RATE_HIGH, 0x0000), "", "thresh high failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, SYSTEM__THRESH_RATE_LOW, 0x0000), "", "thresh low failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, DSS_CONFIG__APERTURE_ATTENUATION, 0x38), "", "aperture attenuation failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__SIGMA_THRESH, 360), "", "sigma threshold failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, RANGE_CONFIG__MIN_COUNT_RATE_RTN_LIMIT_MCPS, 192), "", "count rate limit failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SYSTEM__GROUPED_PARAMETER_HOLD_0, 0x01), "", "gph0 failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SYSTEM__GROUPED_PARAMETER_HOLD_1, 0x01), "", "gph1 failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SD_CONFIG__QUANTIFIER, 0x02), "", "quantifier failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SYSTEM__GROUPED_PARAMETER_HOLD, 0x00), "", "gph failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SYSTEM__SEED_CONFIG, 0x01), "", "seed config failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, SYSTEM__SEQUENCE_CONFIG, 0x8B), "", "sequence config failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, DSS_CONFIG__MANUAL_EFFECTIVE_SPADS_SELECT, 200U << 8), "", "manual spads failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, DSS_CONFIG__ROI_MODE_CONTROL, 0x02), "", "roi mode failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_VHV_CONFIG__TIMEOUT_MACROP_LOOP_BOUND, 0x09), "", "vhv config failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_VHV_CONFIG__INIT, 0x00), "", "vhv init failed");
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_MM_CONFIG__OUTER_OFFSET_MM, &offset_mm), "", "offset read failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_word(dev, VL53L1X_ALGO__PART_TO_PART_RANGE_OFFSET_MM, (uint16_t)(offset_mm * 4U)), "",
                        "part to part offset failed");
    return ESP_OK;
}

esp_err_t vl53l1x_init(vl53l1x_dev_t *dev, const vl53l1x_config_t *config)
{
    ESP_RETURN_ON_FALSE(dev != NULL && config != NULL, ESP_ERR_INVALID_ARG, "", "invalid args");
    ESP_RETURN_ON_FALSE(config->intermeasurement_ms >= config->timing_budget_ms, ESP_ERR_INVALID_ARG, "",
                        "intermeasurement must be >= timing budget");

    memset(dev, 0, sizeof(*dev));
    dev->cfg = *config;

    if (dev->cfg.xshut_gpio >= 0) {
        gpio_config_t io_conf = {
            .pin_bit_mask = 1ULL << dev->cfg.xshut_gpio,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&io_conf), "", "xshut gpio config failed");
        gpio_set_level(dev->cfg.xshut_gpio, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(dev->cfg.xshut_gpio, 1);
    }

    i2c_config_t i2c_cfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = dev->cfg.sda_gpio,
        .scl_io_num = dev->cfg.scl_gpio,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = dev->cfg.i2c_clock_hz,
    };

    ESP_RETURN_ON_ERROR(i2c_param_config(dev->cfg.i2c_port, &i2c_cfg), "", "i2c param config failed");
    ESP_RETURN_ON_ERROR(i2c_driver_install(dev->cfg.i2c_port, I2C_MODE_MASTER, 0, 0, 0), "", "i2c driver install failed");
    dev->i2c_initialized = true;

    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_RETURN_ON_ERROR(vl53l1x_soft_reset(dev), "", "sensor soft reset failed");
    ESP_RETURN_ON_ERROR(vl53l1x_wait_for_boot(dev), "", "sensor boot timeout");
    uint16_t sensor_id = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_IDENTIFICATION__MODEL_ID, &sensor_id), "", "sensor id read failed");
    ESP_RETURN_ON_FALSE(sensor_id == 0xEACC, ESP_ERR_INVALID_RESPONSE, "", "unexpected sensor id");
    uint8_t extsup = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_PAD_I2C_HV__EXTSUP_CONFIG, &extsup), "", "i2c extsup read failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_PAD_I2C_HV__EXTSUP_CONFIG, extsup | 0x01), "", "i2c extsup write failed");
    uint16_t fast_osc = 0;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_OSC_MEASURED__FAST_OSC__FREQUENCY, &fast_osc), "", "fast osc read failed");
    (void)fast_osc;
    ESP_RETURN_ON_ERROR(vl53l1x_sensor_init_sequence(dev), "", "sensor init sequence failed");
    ESP_RETURN_ON_ERROR(vl53l1x_set_distance_mode(dev, dev->cfg.distance_mode), "", "distance mode failed");
    ESP_RETURN_ON_ERROR(vl53l1x_set_timing_budget_ms(dev, dev->cfg.timing_budget_ms), "", "timing budget failed");
    ESP_RETURN_ON_ERROR(vl53l1x_set_intermeasurement_ms(dev, dev->cfg.intermeasurement_ms), "", "intermeasurement failed");
    return ESP_OK;
}

esp_err_t vl53l1x_get_sensor_id(vl53l1x_dev_t *dev, uint16_t *sensor_id)
{
    ESP_RETURN_ON_FALSE(dev != NULL && sensor_id != NULL, ESP_ERR_INVALID_ARG, "", "invalid args");
    return vl53l1x_read_word(dev, VL53L1X_IDENTIFICATION__MODEL_ID, sensor_id);
}

esp_err_t vl53l1x_start_ranging(vl53l1x_dev_t *dev)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, "", "invalid device");
    return vl53l1x_write_byte(dev, VL53L1X_SYSTEM__MODE_START, 0x40);
}

esp_err_t vl53l1x_stop_ranging(vl53l1x_dev_t *dev)
{
    ESP_RETURN_ON_FALSE(dev != NULL, ESP_ERR_INVALID_ARG, "", "invalid device");
    return vl53l1x_write_byte(dev, VL53L1X_SYSTEM__MODE_START, 0x80);
}

esp_err_t vl53l1x_read_measurement(vl53l1x_dev_t *dev, vl53l1x_measurement_t *measurement, uint32_t timeout_ms)
{
    bool ready = false;
    uint16_t raw = 0;

    ESP_RETURN_ON_FALSE(dev != NULL && measurement != NULL, ESP_ERR_INVALID_ARG, "", "invalid args");

    for (uint32_t elapsed = 0; elapsed < timeout_ms; elapsed += VL53L1X_DATA_READY_POLL_MS) {
        ESP_RETURN_ON_ERROR(vl53l1x_check_data_ready(dev, &ready), "", "data ready poll failed");
        if (ready) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(VL53L1X_DATA_READY_POLL_MS));
    }

    if (!ready) {
        vl53l1x_log_timeout_state(dev);
        ESP_RETURN_ON_FALSE(false, ESP_ERR_TIMEOUT, "", "measurement timeout");
    }

    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_RESULT__STREAM_COUNT, &measurement->stream_count), "", "stream count failed");
    ESP_RETURN_ON_ERROR(vl53l1x_read_byte(dev, VL53L1X_RESULT__RANGE_STATUS, &measurement->range_status), "", "range status failed");
    measurement->range_status &= 0x1F;
    switch (measurement->range_status) {
    case 9:
        measurement->range_status = 0;
        break;
    case 6:
        measurement->range_status = 1;
        break;
    case 4:
        measurement->range_status = 2;
        break;
    case 8:
        measurement->range_status = 3;
        break;
    case 5:
        measurement->range_status = 4;
        break;
    case 3:
        measurement->range_status = 5;
        break;
    case 19:
        measurement->range_status = 6;
        break;
    case 7:
        measurement->range_status = 7;
        break;
    case 12:
        measurement->range_status = 9;
        break;
    case 18:
        measurement->range_status = 10;
        break;
    case 22:
        measurement->range_status = 11;
        break;
    case 23:
        measurement->range_status = 12;
        break;
    case 13:
        measurement->range_status = 13;
        break;
    default:
        measurement->range_status = 255;
        break;
    }

    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_RESULT__FINAL_CROSSTALK_CORRECTED_RANGE_MM_SD0, &measurement->distance_mm), "",
                        "distance read failed");
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_RESULT__PEAK_SIGNAL_COUNT_RATE_CROSSTALK_CORRECTED_MCPS_SD0, &raw), "",
                        "signal read failed");
    measurement->signal_rate_kcps = raw * 8;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, RESULT__AMBIENT_COUNT_RATE_MCPS_SD, &raw), "", "ambient read failed");
    measurement->ambient_rate_kcps = raw * 8;
    ESP_RETURN_ON_ERROR(vl53l1x_read_word(dev, VL53L1X_RESULT__DSS_ACTUAL_EFFECTIVE_SPADS_SD0, &raw), "", "spad read failed");
    measurement->effective_spad_count = raw >> 8;

    return vl53l1x_clear_interrupt(dev);
}

esp_err_t vl53l1x_read_single_measurement(vl53l1x_dev_t *dev, vl53l1x_measurement_t *measurement, uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(dev != NULL && measurement != NULL, ESP_ERR_INVALID_ARG, "", "invalid args");
    ESP_RETURN_ON_ERROR(vl53l1x_clear_interrupt(dev), "", "pre-trigger clear interrupt failed");
    ESP_RETURN_ON_ERROR(vl53l1x_write_byte(dev, VL53L1X_SYSTEM__MODE_START, 0x10), "", "single-shot trigger failed");
    return vl53l1x_read_measurement(dev, measurement, timeout_ms);
}

const char *vl53l1x_range_status_to_str(uint8_t range_status)
{
    switch (range_status) {
    case 0:
        return "valid";
    case 1:
        return "sigma_fail";
    case 2:
        return "signal_fail";
    case 3:
        return "min_range_clipped";
    case 4:
        return "out_of_bounds";
    case 5:
        return "hardware_fail";
    case 6:
        return "wrap_check_fail";
    case 7:
        return "wrap_target_fail";
    case 9:
        return "xtalk_signal_fail";
    case 10:
        return "sync_int";
    case 11:
        return "merged_pulse";
    case 12:
        return "target_present_lack_signal";
    case 13:
        return "min_range_fail";
    default:
        return "unknown";
    }
}
