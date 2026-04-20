/*
 * SPDX-FileCopyrightText: 2026
 *
 * SPDX-License-Identifier: CC0-1.0
 */

#include "esp_zb_air_quality.h"

#include <math.h>
#include <string.h>
#include <inttypes.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "nvs_flash.h"

#include "esp_zigbee_attribute.h"
#include "esp_zigbee_cluster.h"
#include "zcl_utility.h"
#include "zcl/esp_zigbee_zcl_analog_input.h"
#include "zcl/esp_zigbee_zcl_basic.h"
#include "zcl/esp_zigbee_zcl_carbon_dioxide_measurement.h"
#include "zcl/esp_zigbee_zcl_common.h"
#include "zcl/esp_zigbee_zcl_humidity_meas.h"
#include "zcl/esp_zigbee_zcl_temperature_meas.h"

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile sensor (End Device) source code.
#endif

static const char *TAG = "ESP_ZB_AIR_QUALITY";

#define AIR_SENSOR_ENDPOINT                  1
#define TVOC_SENSOR_ENDPOINT                 2
#define PAIRING_GPIO                         GPIO_NUM_10
#define PAIRING_HOLD_TIME_MS                 3000

#define I2C_MASTER_NUM                       I2C_NUM_0
#define I2C_MASTER_SCL_IO                    GPIO_NUM_5
#define I2C_MASTER_SDA_IO                    GPIO_NUM_4
#define I2C_MASTER_FREQ_HZ                   100000
#define I2C_TIMEOUT_MS                       100

#define LED_GREEN_GPIO                       GPIO_NUM_1
#define LED_YELLOW_GPIO                      GPIO_NUM_2
#define LED_RED_GPIO                         GPIO_NUM_3

#define AHT21_I2C_ADDR                       0x38
#define AHT21_CMD_INIT                       0xBE
#define AHT21_CMD_MEASURE                    0xAC

#define ENS160_REG_OPMODE                    0x10
#define ENS160_REG_TEMP_IN                   0x13
#define ENS160_REG_RH_IN                     0x15
#define ENS160_REG_DATA_STATUS               0x20
#define ENS160_REG_AQI                       0x21
#define ENS160_REG_TVOC                      0x22
#define ENS160_REG_ECO2                      0x24

#define ENS160_OPMODE_RESET                  0xF0
#define ENS160_OPMODE_IDLE                   0x01
#define ENS160_OPMODE_STANDARD               0x02

#define SENSOR_POLL_INTERVAL_MS              10000
#define AHT21_MEASURE_DELAY_MS               100
#define ENS160_BOOT_DELAY_MS                 250
#define NETWORK_STATUS_BLINK_INTERVAL_MS     5000
#define NETWORK_STATUS_BLINK_DURATION_MS     150
#define TEMPERATURE_OFFSET_C                 (-3.7f)
#define CO2_REPORT_MIN_INTERVAL_S            5
#define CO2_REPORT_MAX_INTERVAL_S            30
#define CO2_REPORT_DELTA_PPM                 1.0f

typedef struct {
    float temperature_c;
    float humidity_percent;
    uint16_t eco2_ppm;
    uint16_t tvoc_ppb;
    uint8_t aqi;
    bool valid;
} air_quality_sample_t;

static TaskHandle_t s_sensor_task = NULL;
static uint8_t s_ens160_i2c_addr = 0x53;
static bool s_aht21_detected = false;
static volatile bool s_network_joined = false;
static bool s_led_green = false;
static bool s_led_yellow = false;
static bool s_led_red = false;
static int16_t s_temperature_zcl = ESP_ZB_ZCL_TEMP_MEASUREMENT_MEASURED_VALUE_DEFAULT;
static uint16_t s_humidity_zcl = ESP_ZB_ZCL_REL_HUMIDITY_MEASUREMENT_MEASURED_VALUE_DEFAULT;
static float s_co2_zcl = ESP_ZB_ZCL_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_DEFAULT;
static float s_tvoc_ppb = 0.0f;
static float s_tvoc_min = 0.0f;
static float s_tvoc_max = 65000.0f;
static uint8_t s_tvoc_status_flags = ESP_ZB_ZCL_ANALOG_INPUT_STATUS_FLAG_NORMAL;
static bool s_tvoc_out_of_service = false;
static uint32_t s_tvoc_app_type = ESP_ZB_ZCL_AI_PPM_OTHER;
static uint8_t s_tvoc_description[] = "\x08""TVOC ppb";

static int16_t zb_temperature_to_s16(float temp_c)
{
    return (int16_t)lrintf(temp_c * 100.0f);
}

static uint16_t zb_humidity_to_u16(float humidity_percent)
{
    if (humidity_percent < 0.0f) {
        humidity_percent = 0.0f;
    }
    if (humidity_percent > 100.0f) {
        humidity_percent = 100.0f;
    }
    return (uint16_t)lrintf(humidity_percent * 100.0f);
}

static float zb_co2_fraction(float eco2_ppm)
{
    if (eco2_ppm < 0.0f) {
        eco2_ppm = 0.0f;
    }
    return eco2_ppm / 1000000.0f;
}

static float apply_temperature_offset(float temp_c)
{
    return temp_c + TEMPERATURE_OFFSET_C;
}

static esp_err_t i2c_write_reg(uint8_t dev_addr, uint8_t reg_addr, const uint8_t *data, size_t len)
{
    uint8_t buffer[8];

    if (len + 1 > sizeof(buffer)) {
        return ESP_ERR_INVALID_SIZE;
    }

    buffer[0] = reg_addr;
    if (len > 0 && data != NULL) {
        memcpy(&buffer[1], data, len);
    }

    return i2c_master_write_to_device(I2C_MASTER_NUM, dev_addr, buffer, len + 1, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t i2c_read_reg(uint8_t dev_addr, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(I2C_MASTER_NUM, dev_addr, &reg_addr, 1, data, len, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static bool i2c_device_present(uint8_t dev_addr)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    esp_err_t err;

    if (cmd == NULL) {
        return false;
    }

    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (dev_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);
    err = i2c_master_cmd_begin(I2C_MASTER_NUM, cmd, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    return err == ESP_OK;
}

static void i2c_scan_and_log(void)
{
    bool found_any = false;

    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_device_present(addr)) {
            ESP_LOGI(TAG, "I2C device detected at 0x%02X", addr);
            found_any = true;
        }
    }

    if (!found_any) {
        ESP_LOGW(TAG, "No I2C devices detected on SDA=%d SCL=%d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);
    }
}

static esp_err_t detect_sensor_addresses(void)
{
    s_aht21_detected = i2c_device_present(AHT21_I2C_ADDR);
    if (!s_aht21_detected) {
        ESP_LOGE(TAG, "AHT21 not detected at 0x%02X", AHT21_I2C_ADDR);
    }

    if (i2c_device_present(0x53)) {
        s_ens160_i2c_addr = 0x53;
    } else if (i2c_device_present(0x52)) {
        s_ens160_i2c_addr = 0x52;
    } else {
        ESP_LOGE(TAG, "ENS160 not detected at 0x52 or 0x53");
        return ESP_ERR_NOT_FOUND;
    }

    ESP_LOGI(TAG, "Using ENS160 I2C address 0x%02X", s_ens160_i2c_addr);
    return s_aht21_detected ? ESP_OK : ESP_ERR_NOT_FOUND;
}

static esp_err_t i2c_master_init_once(void)
{
    static bool initialized = false;
    if (initialized) {
        return ESP_OK;
    }

    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };

    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_MASTER_NUM, &conf), TAG, "Failed to configure I2C");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_MASTER_NUM, conf.mode, 0, 0, 0), TAG, "Failed to install I2C driver");
    initialized = true;
    return ESP_OK;
}

static esp_err_t aht21_init(void)
{
    const uint8_t init_cmd[] = {AHT21_CMD_INIT, 0x08, 0x00};
    ESP_RETURN_ON_ERROR(i2c_master_write_to_device(I2C_MASTER_NUM, AHT21_I2C_ADDR, init_cmd, sizeof(init_cmd), pdMS_TO_TICKS(I2C_TIMEOUT_MS)),
                        TAG, "Failed to initialize AHT21");
    vTaskDelay(pdMS_TO_TICKS(20));
    return ESP_OK;
}

static esp_err_t aht21_read(float *temperature_c, float *humidity_percent)
{
    const uint8_t measure_cmd[] = {AHT21_CMD_MEASURE, 0x33, 0x00};
    uint8_t data[6] = {0};

    ESP_RETURN_ON_ERROR(
        i2c_master_write_to_device(I2C_MASTER_NUM, AHT21_I2C_ADDR, measure_cmd, sizeof(measure_cmd), pdMS_TO_TICKS(I2C_TIMEOUT_MS)),
        TAG, "Failed to trigger AHT21 measurement");
    vTaskDelay(pdMS_TO_TICKS(AHT21_MEASURE_DELAY_MS));
    ESP_RETURN_ON_ERROR(i2c_master_read_from_device(I2C_MASTER_NUM, AHT21_I2C_ADDR, data, sizeof(data), pdMS_TO_TICKS(I2C_TIMEOUT_MS)),
                        TAG, "Failed to read AHT21 measurement");

    if (data[0] & 0x80) {
        return ESP_ERR_INVALID_STATE;
    }

    uint32_t raw_humidity = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | ((uint32_t)data[3] >> 4);
    uint32_t raw_temperature = (((uint32_t)data[3] & 0x0F) << 16) | ((uint32_t)data[4] << 8) | data[5];

    *humidity_percent = ((float)raw_humidity * 100.0f) / 1048576.0f;
    *temperature_c = apply_temperature_offset(((float)raw_temperature * 200.0f) / 1048576.0f - 50.0f);
    return ESP_OK;
}

static esp_err_t ens160_set_opmode(uint8_t mode)
{
    return i2c_write_reg(s_ens160_i2c_addr, ENS160_REG_OPMODE, &mode, 1);
}

static esp_err_t ens160_set_env_data(float temperature_c, float humidity_percent)
{
    uint16_t temp_data = (uint16_t)lrintf((temperature_c + 273.15f) * 64.0f);
    uint16_t rh_data = (uint16_t)lrintf(humidity_percent * 512.0f);
    uint8_t temp_buf[2] = {(uint8_t)(temp_data & 0xFF), (uint8_t)(temp_data >> 8)};
    uint8_t rh_buf[2] = {(uint8_t)(rh_data & 0xFF), (uint8_t)(rh_data >> 8)};

    ESP_RETURN_ON_ERROR(i2c_write_reg(s_ens160_i2c_addr, ENS160_REG_TEMP_IN, temp_buf, sizeof(temp_buf)), TAG, "Failed to write ENS160 temperature compensation");
    ESP_RETURN_ON_ERROR(i2c_write_reg(s_ens160_i2c_addr, ENS160_REG_RH_IN, rh_buf, sizeof(rh_buf)), TAG, "Failed to write ENS160 humidity compensation");
    return ESP_OK;
}

static esp_err_t ens160_init(void)
{
    ESP_RETURN_ON_ERROR(ens160_set_opmode(ENS160_OPMODE_RESET), TAG, "Failed to reset ENS160");
    vTaskDelay(pdMS_TO_TICKS(ENS160_BOOT_DELAY_MS));
    ESP_RETURN_ON_ERROR(ens160_set_opmode(ENS160_OPMODE_IDLE), TAG, "Failed to set ENS160 idle mode");
    vTaskDelay(pdMS_TO_TICKS(ENS160_BOOT_DELAY_MS));
    ESP_RETURN_ON_ERROR(ens160_set_opmode(ENS160_OPMODE_STANDARD), TAG, "Failed to set ENS160 standard mode");
    vTaskDelay(pdMS_TO_TICKS(ENS160_BOOT_DELAY_MS));
    return ESP_OK;
}

static esp_err_t ens160_read(air_quality_sample_t *sample)
{
    uint8_t status = 0;
    uint8_t aqi = 0;
    uint8_t tvoc_buf[2] = {0};
    uint8_t eco2_buf[2] = {0};

    ESP_RETURN_ON_ERROR(i2c_read_reg(s_ens160_i2c_addr, ENS160_REG_DATA_STATUS, &status, 1), TAG, "Failed to read ENS160 status");
    ESP_RETURN_ON_ERROR(i2c_read_reg(s_ens160_i2c_addr, ENS160_REG_AQI, &aqi, 1), TAG, "Failed to read ENS160 AQI");
    ESP_RETURN_ON_ERROR(i2c_read_reg(s_ens160_i2c_addr, ENS160_REG_TVOC, tvoc_buf, sizeof(tvoc_buf)), TAG, "Failed to read ENS160 TVOC");
    ESP_RETURN_ON_ERROR(i2c_read_reg(s_ens160_i2c_addr, ENS160_REG_ECO2, eco2_buf, sizeof(eco2_buf)), TAG, "Failed to read ENS160 eCO2");

    sample->aqi = aqi;
    sample->tvoc_ppb = (uint16_t)((tvoc_buf[1] << 8) | tvoc_buf[0]);
    sample->eco2_ppm = (uint16_t)((eco2_buf[1] << 8) | eco2_buf[0]);
    sample->valid = (status & 0x01) != 0 || (sample->aqi > 0 && sample->eco2_ppm > 0);
    return ESP_OK;
}

static void leds_set_state(bool green, bool yellow, bool red)
{
    s_led_green = green;
    s_led_yellow = yellow;
    s_led_red = red;
    gpio_set_level(LED_GREEN_GPIO, green);
    gpio_set_level(LED_YELLOW_GPIO, yellow);
    gpio_set_level(LED_RED_GPIO, red);
}

static void update_air_quality_leds(const air_quality_sample_t *sample)
{
    if (!sample->valid) {
        leds_set_state(false, false, false);
        return;
    }

    if (sample->aqi >= 4 || sample->eco2_ppm >= 1500 || sample->tvoc_ppb >= 500) {
        leds_set_state(false, false, true);
    } else if (sample->aqi >= 3 || sample->eco2_ppm >= 1000 || sample->tvoc_ppb >= 250) {
        leds_set_state(false, true, false);
    } else {
        leds_set_state(true, false, false);
    }
}

static void network_status_led_task(void *pvParameters)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(NETWORK_STATUS_BLINK_INTERVAL_MS));

        if (s_network_joined) {
            continue;
        }

        bool green = s_led_green;
        bool yellow = s_led_yellow;
        bool red = s_led_red;

        gpio_set_level(LED_GREEN_GPIO, 1);
        gpio_set_level(LED_YELLOW_GPIO, 1);
        gpio_set_level(LED_RED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(NETWORK_STATUS_BLINK_DURATION_MS));
        gpio_set_level(LED_GREEN_GPIO, green);
        gpio_set_level(LED_YELLOW_GPIO, yellow);
        gpio_set_level(LED_RED_GPIO, red);
    }
}

static void report_attribute_to_coordinator(uint8_t endpoint, uint16_t cluster_id, uint16_t attr_id)
{
    esp_zb_zcl_report_attr_cmd_t report_attr_cmd = {0};

    report_attr_cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    report_attr_cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;
    report_attr_cmd.zcl_basic_cmd.dst_endpoint = 1;
    report_attr_cmd.zcl_basic_cmd.src_endpoint = endpoint;
    report_attr_cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    report_attr_cmd.clusterID = cluster_id;
    report_attr_cmd.attributeID = attr_id;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_report_attr_cmd_req(&report_attr_cmd);
    esp_zb_lock_release();
}

static void update_zigbee_measurements(const air_quality_sample_t *sample)
{
    s_temperature_zcl = zb_temperature_to_s16(sample->temperature_c);
    s_humidity_zcl = zb_humidity_to_u16(sample->humidity_percent);
    s_co2_zcl = zb_co2_fraction((float)sample->eco2_ppm);
    s_tvoc_ppb = (float)sample->tvoc_ppb;

    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_zcl_set_attribute_val(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID,
                                 &s_temperature_zcl, false);
    esp_zb_zcl_set_attribute_val(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID,
                                 &s_humidity_zcl, false);
    esp_zb_zcl_set_attribute_val(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID,
                                 &s_co2_zcl, false);
    esp_zb_zcl_set_attribute_val(TVOC_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                                 ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID,
                                 &s_tvoc_ppb, false);
    esp_zb_lock_release();

    report_attribute_to_coordinator(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
                                    ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID);
}

static void sensor_task(void *pvParameters)
{
    air_quality_sample_t sample = {0};

    while (true) {
        esp_err_t err = aht21_read(&sample.temperature_c, &sample.humidity_percent);
        if (err == ESP_OK) {
            (void)ens160_set_env_data(sample.temperature_c, sample.humidity_percent);
            err = ens160_read(&sample);
        }

        if (err == ESP_OK && sample.valid) {
            update_air_quality_leds(&sample);
            if (s_network_joined) {
                update_zigbee_measurements(&sample);
            }
            ESP_LOGI(TAG, "T=%.2f C RH=%.2f %% eCO2=%u ppm TVOC=%u ppb AQI=%u",
                     sample.temperature_c, sample.humidity_percent, sample.eco2_ppm, sample.tvoc_ppb, sample.aqi);
        } else {
            ESP_LOGW(TAG, "Sensor read failed: %s", esp_err_to_name(err));
            leds_set_state(false, false, false);
        }

        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_INTERVAL_MS));
    }
}

static void pairing_button_task(void *pvParameters)
{
    bool last_state = gpio_get_level(PAIRING_GPIO);
    int hold_count = 0;
    const int required_samples = PAIRING_HOLD_TIME_MS / 100;
    bool button_was_pressed = false;

    vTaskDelay(pdMS_TO_TICKS(1000));

    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        bool current_state = gpio_get_level(PAIRING_GPIO);

        if (current_state == 0) {
            if (last_state != 0) {
                hold_count = 1;
                button_was_pressed = true;
            } else {
                hold_count++;
            }
            if (hold_count >= required_samples && button_was_pressed) {
                ESP_LOGW(TAG, "Pairing button held, performing factory reset");
                esp_zb_factory_reset();
                vTaskDelete(NULL);
                return;
            }
        } else if (last_state == 0 && button_was_pressed) {
            hold_count = 0;
            button_was_pressed = false;
        }

        last_state = current_state;
    }
}

static esp_err_t hardware_init_once(void)
{
    static bool initialized = false;
    if (initialized) {
        return ESP_OK;
    }

    gpio_config_t input_config = {
        .pin_bit_mask = 1ULL << PAIRING_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config_t led_config = {
        .pin_bit_mask = (1ULL << LED_GREEN_GPIO) | (1ULL << LED_YELLOW_GPIO) | (1ULL << LED_RED_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_RETURN_ON_ERROR(gpio_config(&input_config), TAG, "Failed to configure pairing button");
    ESP_RETURN_ON_ERROR(gpio_config(&led_config), TAG, "Failed to configure status LEDs");
    leds_set_state(false, false, false);

    ESP_RETURN_ON_ERROR(i2c_master_init_once(), TAG, "Failed to initialize I2C");
    i2c_scan_and_log();
    ESP_RETURN_ON_ERROR(detect_sensor_addresses(), TAG, "Failed to detect sensor addresses");
    ESP_RETURN_ON_ERROR(aht21_init(), TAG, "Failed to initialize AHT21");
    ESP_RETURN_ON_ERROR(ens160_init(), TAG, "Failed to initialize ENS160");

    if (s_sensor_task == NULL) {
        xTaskCreate(sensor_task, "air_sensor_task", 4096, NULL, 5, &s_sensor_task);
    }
    xTaskCreate(pairing_button_task, "pairing_button_task", 3072, NULL, 5, NULL);
    xTaskCreate(network_status_led_task, "network_led_task", 2048, NULL, 4, NULL);

    initialized = true;
    return ESP_OK;
}

static void configure_reporting(uint8_t endpoint, uint16_t cluster_id, uint16_t attr_id,
                                union esp_zb_zcl_attr_var_u delta, uint16_t min_interval, uint16_t max_interval)
{
    esp_zb_zcl_reporting_info_t reporting_info = {
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
        .ep = endpoint,
        .cluster_id = cluster_id,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .u.send_info.min_interval = min_interval,
        .u.send_info.max_interval = max_interval,
        .u.send_info.def_min_interval = min_interval,
        .u.send_info.def_max_interval = max_interval,
        .u.send_info.delta = delta,
        .attr_id = attr_id,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
    };

    esp_zb_zcl_update_reporting_info(&reporting_info);
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, , TAG,
                        "Failed to start Zigbee BDB commissioning");
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p = signal_struct->p_app_signal;
    esp_err_t err_status = signal_struct->esp_err_status;
    esp_zb_app_signal_type_t sig_type = *p_sg_p;

    switch (sig_type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        ESP_LOGI(TAG, "Initialize Zigbee stack");
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (err_status == ESP_OK) {
            bool factory_new = esp_zb_bdb_is_factory_new();
            ESP_LOGI(TAG, "Device started in%s factory-reset mode", factory_new ? "" : " non");
            if (hardware_init_once() != ESP_OK) {
                ESP_LOGE(TAG, "Hardware initialization failed");
            }
            if (factory_new) {
                s_network_joined = false;
                ESP_LOGI(TAG, "Start network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
                s_network_joined = true;
                ESP_LOGI(TAG, "Rejoined existing Zigbee network");
            }
        } else {
            ESP_LOGW(TAG, "%s failed with status: %s, retrying", esp_zb_zdo_signal_to_string(sig_type),
                     esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_INITIALIZATION, 1000);
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            s_network_joined = true;
            ESP_LOGI(TAG,
                     "Joined network successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, "
                     "PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
        } else {
            s_network_joined = false;
            ESP_LOGI(TAG, "Network steering was not successful (status: %s)", esp_err_to_name(err_status));
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                   ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        }
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static esp_zb_cluster_list_t *air_sensor_clusters_create(void)
{
    esp_zb_basic_cluster_cfg_t basic_cfg = {
        .zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = ESP_ZB_ZCL_BASIC_POWER_SOURCE_DEFAULT_VALUE,
    };
    esp_zb_identify_cluster_cfg_t identify_cfg = {
        .identify_time = ESP_ZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE,
    };
    esp_zb_temperature_meas_cluster_cfg_t temp_cfg = {
        .measured_value = s_temperature_zcl,
        .min_value = -1000,
        .max_value = 8000,
    };
    esp_zb_humidity_meas_cluster_cfg_t humidity_cfg = {
        .measured_value = s_humidity_zcl,
        .min_value = 0,
        .max_value = 10000,
    };
    esp_zb_carbon_dioxide_measurement_cluster_cfg_t co2_cfg = {
        .measured_value = s_co2_zcl,
        .min_measured_value = 0.0004f,
        .max_measured_value = 0.0050f,
    };

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(&basic_cfg);
    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(cluster_list, esp_zb_identify_cluster_create(&identify_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(cluster_list, esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_IDENTIFY), ESP_ZB_ZCL_CLUSTER_CLIENT_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_temperature_meas_cluster(cluster_list, esp_zb_temperature_meas_cluster_create(&temp_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_humidity_meas_cluster(cluster_list, esp_zb_humidity_meas_cluster_create(&humidity_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_carbon_dioxide_measurement_cluster(cluster_list, esp_zb_carbon_dioxide_measurement_cluster_create(&co2_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    (void)info;
    return cluster_list;
}

static esp_zb_cluster_list_t *tvoc_sensor_clusters_create(void)
{
    esp_zb_basic_cluster_cfg_t basic_cfg = {
        .zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE,
        .power_source = ESP_ZB_ZCL_BASIC_POWER_SOURCE_DEFAULT_VALUE,
    };
    esp_zb_identify_cluster_cfg_t identify_cfg = {
        .identify_time = ESP_ZB_ZCL_IDENTIFY_IDENTIFY_TIME_DEFAULT_VALUE,
    };
    esp_zb_analog_input_cluster_cfg_t analog_cfg = {
        .out_of_service = s_tvoc_out_of_service,
        .present_value = s_tvoc_ppb,
        .status_flags = s_tvoc_status_flags,
    };

    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();
    esp_zb_attribute_list_t *basic_cluster = esp_zb_basic_cluster_create(&basic_cfg);
    esp_zb_attribute_list_t *tvoc_cluster = esp_zb_analog_input_cluster_create(&analog_cfg);

    ESP_ERROR_CHECK(esp_zb_analog_input_cluster_add_attr(tvoc_cluster, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID, s_tvoc_description));
    ESP_ERROR_CHECK(esp_zb_analog_input_cluster_add_attr(tvoc_cluster, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_MIN_PRESENT_VALUE_ID, &s_tvoc_min));
    ESP_ERROR_CHECK(esp_zb_analog_input_cluster_add_attr(tvoc_cluster, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_MAX_PRESENT_VALUE_ID, &s_tvoc_max));
    ESP_ERROR_CHECK(esp_zb_analog_input_cluster_add_attr(tvoc_cluster, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_APPLICATION_TYPE_ID, &s_tvoc_app_type));

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(cluster_list, basic_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_identify_cluster(cluster_list, esp_zb_identify_cluster_create(&identify_cfg), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_analog_input_cluster(cluster_list, tvoc_cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE));
    return cluster_list;
}

static esp_zb_ep_list_t *air_sensor_ep_create(uint8_t endpoint_id)
{
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint = endpoint_id,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0,
    };

    esp_zb_ep_list_add_ep(ep_list, air_sensor_clusters_create(), endpoint_config);
    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };
    ESP_ERROR_CHECK(esp_zcl_utility_add_ep_basic_manufacturer_info(ep_list, endpoint_id, &info));
    return ep_list;
}

static esp_zb_ep_list_t *tvoc_sensor_ep_create(uint8_t endpoint_id)
{
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_endpoint_config_t endpoint_config = {
        .endpoint = endpoint_id,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0,
    };

    esp_zb_ep_list_add_ep(ep_list, tvoc_sensor_clusters_create(), endpoint_config);
    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = "ENS160_TVOC",
    };
    ESP_ERROR_CHECK(esp_zcl_utility_add_ep_basic_manufacturer_info(ep_list, endpoint_id, &info));
    return ep_list;
}

static void esp_zb_task(void *pvParameters)
{
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    union esp_zb_zcl_attr_var_u delta = {0};

    esp_zb_init(&zb_nwk_cfg);

    esp_zb_device_register(air_sensor_ep_create(AIR_SENSOR_ENDPOINT));
    esp_zb_device_register(tvoc_sensor_ep_create(TVOC_SENSOR_ENDPOINT));

    delta.s16 = 50;
    configure_reporting(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT,
                        ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, delta, 5, 300);
    delta.u16 = 100;
    configure_reporting(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
                        ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID, delta, 5, 300);
    delta.f32 = CO2_REPORT_DELTA_PPM / 1000000.0f;
    configure_reporting(AIR_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
                        ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID, delta,
                        CO2_REPORT_MIN_INTERVAL_S, CO2_REPORT_MAX_INTERVAL_S);
    delta.f32 = 10.0f;
    configure_reporting(TVOC_SENSOR_ENDPOINT, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                        ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, delta, 5, 300);

    esp_zb_set_primary_network_channel_set(ESP_ZB_PRIMARY_CHANNEL_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };

    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    if (hardware_init_once() != ESP_OK) {
        ESP_LOGE(TAG, "Hardware initialization failed during app startup");
    }

    xTaskCreate(esp_zb_task, "Zigbee_main", 6144, NULL, 5, NULL);
}
