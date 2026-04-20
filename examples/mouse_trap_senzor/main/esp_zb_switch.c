/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: CC0-1.0
 *
 * Zigbee HA_on_off_switch Example
 *
 * This example code is in the Public Domain (or CC0 licensed, at your option.)
 *
 * Unless required by applicable law or agreed to in writing, this
 * software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
 * CONDITIONS OF ANY KIND, either express or implied.
 */

#include "esp_check.h"
#include "esp_err.h"
#include "string.h"
#include <inttypes.h>
#include "nvs_flash.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "time.h"
#include "sys/time.h"
#include "ha/esp_zigbee_ha_standard.h"
#include "zcl/esp_zigbee_zcl_binary_input.h"
#include "esp_zb_switch.h"

#if !defined ZB_ED_ROLE
#error Define ZB_ED_ROLE in idf.py menuconfig to compile sensor (End Device) source code.
#endif

static const char *TAG = "ESP_ZB_MOUSE_TRAP";

#define TRAP_ENDPOINT 1
#define TRAP_GPIO GPIO_NUM_9
#define PAIRING_GPIO GPIO_NUM_10
#define PAIRING_HOLD_TIME_MS 3000  /* Hold pairing button for 3 seconds to enter pairing mode */
#define SLEEP_DELAY_AFTER_REPORT_MS 10000  /* Wait 10 seconds after report before sleeping (Zigbee needs time for APS frame delivery) */

static RTC_DATA_ATTR struct timeval s_sleep_enter_time;
static bool s_network_joined = false;
static int s_rejoin_fail_count = 0;
#define MAX_REJOIN_RETRIES 10  /* More retries for rejoin attempts */

static bool s_last_trap_state = false;
static QueueHandle_t s_trap_evt_queue = NULL;
static TaskHandle_t s_sleep_task = NULL;
static volatile bool s_should_sleep = false;
static volatile bool s_sleep_after_join = false;

static bool trap_read_state(void)
{
    return gpio_get_level(TRAP_GPIO) == 0;
}

static bool check_pairing_mode(void)
{
    /* Quick check if pairing button (GPIO 10) is currently pressed */
    /* Note: This is a quick check - actual hold time verification should be done in a task */
    return (gpio_get_level(PAIRING_GPIO) == 0);  /* Assuming pull-up, LOW = pressed */
}

static void pairing_button_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Pairing button monitor task started");
    
    /* Wait a bit before starting to check - avoid false triggers during startup */
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    bool last_state = gpio_get_level(PAIRING_GPIO);
    int hold_count = 0;
    const int required_samples = PAIRING_HOLD_TIME_MS / 100;  /* Check every 100ms */
    bool button_was_pressed = false;
    
    ESP_LOGI(TAG, "Pairing button initial state: %s (GPIO %d)", last_state ? "HIGH (released)" : "LOW (pressed)", PAIRING_GPIO);
    
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));  /* Check every 100ms */
        
        bool current_state = gpio_get_level(PAIRING_GPIO);
        
        if (current_state == 0) {  /* Button pressed (LOW) */
            if (last_state != 0) {  /* Button just pressed */
                hold_count = 1;
                button_was_pressed = true;
                ESP_LOGI(TAG, "Pairing button pressed, monitoring hold time... (need %d ms)", PAIRING_HOLD_TIME_MS);
            } else {
                hold_count++;
            }
            
            if (hold_count >= required_samples && button_was_pressed) {
                ESP_LOGI(TAG, "*** Pairing button held for %d ms - performing factory reset! ***", PAIRING_HOLD_TIME_MS);
                esp_zb_factory_reset();
                /* Device will restart */
                vTaskDelete(NULL);
                return;
            }
        } else {  /* Button released (HIGH) */
            if (last_state == 0 && button_was_pressed) {  /* Button just released */
                ESP_LOGI(TAG, "Pairing button released after %d ms (need %d ms)", hold_count * 100, PAIRING_HOLD_TIME_MS);
                hold_count = 0;
                button_was_pressed = false;
            }
        }
        
        last_state = current_state;
    }
}

static void zb_deep_sleep_init(void)
{
    /* Print wake-up reason */
    struct timeval now;
    gettimeofday(&now, NULL);
    int sleep_time_ms = 0;
    if (s_sleep_enter_time.tv_sec != 0 || s_sleep_enter_time.tv_usec != 0) {
        sleep_time_ms = (now.tv_sec - s_sleep_enter_time.tv_sec) * 1000 +
                        (now.tv_usec - s_sleep_enter_time.tv_usec) / 1000;
    }

    esp_sleep_wakeup_cause_t wake_up_cause = esp_sleep_get_wakeup_cause();
    switch (wake_up_cause) {
    case ESP_SLEEP_WAKEUP_EXT1:
        ESP_LOGI(TAG, "Wake up from GPIO (EXT1). Time spent in deep sleep: %dms", sleep_time_ms);
        break;
    case ESP_SLEEP_WAKEUP_TIMER:
        ESP_LOGI(TAG, "Wake up from timer. Time spent in deep sleep: %dms", sleep_time_ms);
        break;
    case ESP_SLEEP_WAKEUP_UNDEFINED:
    default:
        ESP_LOGI(TAG, "Not a deep sleep reset (first boot or other reason)");
        break;
    }

    /* Configure GPIO input + pull-up (trap switch pulls to GND when triggered) */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << TRAP_GPIO) | (1ULL << PAIRING_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE  /* Disable interrupts during boot/rejoin to avoid false triggers */
    };
    gpio_config(&io_conf);

    /* Note: we do NOT set ext1 wake here permanently.
       We set it right before sleeping based on the current trap state.
       This avoids wake-loops on level-triggered EXT1. */
    ESP_LOGI(TAG, "Deep sleep GPIO prepared on GPIO %d (pull-up enabled)", TRAP_GPIO);
}

static void zb_deep_sleep_start(void)
{
    if (!s_network_joined) {
        ESP_LOGW(TAG, "Cannot enter sleep - network not joined yet");
        return;
    }


    /* Decide which level should wake us next.
       - If trap is TRIGGERED now (GPIO LOW), we already reported it; sleep until it becomes READY (GPIO HIGH).
       - If trap is READY now (GPIO HIGH), sleep until it becomes TRIGGERED (GPIO LOW).

       EXT1 is level-triggered, so we must choose a wake level that is NOT currently active.
    */
    const bool triggered_now = trap_read_state();
    const uint64_t gpio_wakeup_pin_mask = 1ULL << TRAP_GPIO;
    const uint64_t ext_wakeup_mode = triggered_now ? 1 : 0; /* 1=HIGH, 0=LOW */

    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(gpio_wakeup_pin_mask, ext_wakeup_mode));

    gettimeofday(&s_sleep_enter_time, NULL);
    ESP_LOGI(TAG,
             "Entering deep sleep. Trap is %s; will wake on GPIO %d %s",
             triggered_now ? "TRIGGERED" : "READY",
             TRAP_GPIO,
             triggered_now ? "HIGH (reset/re-armed)" : "LOW (triggered)");

    esp_deep_sleep_start();
}

static void trap_report_state(bool triggered)
{
    esp_zb_lock_acquire(portMAX_DELAY);
    /* Update the attribute value locally */
    esp_zb_zcl_set_attribute_val(
        TRAP_ENDPOINT,
        ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID,
        &triggered,
        false
    );
    
    /* Send report to coordinator - use endpoint present mode (required by some coordinators) */
    esp_zb_zcl_report_attr_cmd_t report_attr_cmd = {0};
    report_attr_cmd.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    report_attr_cmd.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000;  /* Coordinator address */
    report_attr_cmd.zcl_basic_cmd.dst_endpoint = 1;  /* Coordinator endpoint */
    report_attr_cmd.attributeID = ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID;
    report_attr_cmd.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    report_attr_cmd.clusterID = ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT;
    report_attr_cmd.zcl_basic_cmd.src_endpoint = TRAP_ENDPOINT;
    
    esp_zb_zcl_report_attr_cmd_req(&report_attr_cmd);
    esp_zb_lock_release();
    ESP_LOGI(TAG, "Trap state changed: %s (report sent to coordinator)", triggered ? "TRIGGERED" : "READY");
}

static void IRAM_ATTR trap_gpio_isr_handler(void *arg)
{
    uint32_t gpio_num = (uint32_t)TRAP_GPIO;
    if (s_trap_evt_queue) {
        xQueueSendFromISR(s_trap_evt_queue, &gpio_num, NULL);
    }
}

static void trap_monitor_task(void *pvParameters)
{
    uint32_t io_num;
    s_last_trap_state = trap_read_state();
    
    for (;;) {
        if (xQueueReceive(s_trap_evt_queue, &io_num, portMAX_DELAY)) {
            // debounce
            vTaskDelay(pdMS_TO_TICKS(50));
            bool new_state = trap_read_state();

            if (new_state != s_last_trap_state) {
                s_last_trap_state = new_state;

                ESP_LOGI(TAG, "Trap GPIO changed: %s", new_state ? "TRIGGERED" : "READY");

                if (s_network_joined) {
                    trap_report_state(new_state);
                    s_should_sleep = true;
                } else {
                    ESP_LOGW(TAG, "Not joined yet -> state change not reported");
                }
            }
        }
    }
}

static void sleep_manager_task(void *pvParameters)
{
    ESP_LOGI(TAG, "Sleep manager task started");
    
    for (;;) {
        if (s_should_sleep && s_network_joined) {
            s_should_sleep = false;
            ESP_LOGI(TAG, "Sleep manager: waiting %d ms for Zigbee delivery...", SLEEP_DELAY_AFTER_REPORT_MS);
            vTaskDelay(pdMS_TO_TICKS(SLEEP_DELAY_AFTER_REPORT_MS));
            zb_deep_sleep_start();
        } else {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

static void trap_handle_wakeup(void)
{
    /* This function is called when device wakes from deep sleep via GPIO */
    bool current_state = trap_read_state();
    ESP_LOGI(TAG, "*** Device woke up from GPIO interrupt! Current trap state: %s ***", current_state ? "TRIGGERED" : "READY");
    
    /* Store the state so we can report it after network rejoin */
    s_last_trap_state = current_state;
    
    /* We need to wait for network to be ready before sending report */
    /* The report will be sent after network joins/rejoins in ESP_ZB_BDB_SIGNAL_STEERING */
}

static void bdb_start_top_level_commissioning_cb(uint8_t mode_mask)
{
    ESP_RETURN_ON_FALSE(esp_zb_bdb_start_top_level_commissioning(mode_mask) == ESP_OK, , TAG, "Failed to start Zigbee bdb commissioning");
}


void esp_zb_app_signal_handler(esp_zb_app_signal_t *signal_struct)
{
    uint32_t *p_sg_p       = signal_struct->p_app_signal;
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
            /* Reset rejoin fail counter on success */
            s_rejoin_fail_count = 0;
            
            /* Quick check for pairing mode - if button is pressed, perform factory reset immediately */
            /* Note: This is a quick check without blocking delays to avoid watchdog timeout */
            /* Temporarily disabled to debug watchdog reset issue */
            /*
            if (check_pairing_mode()) {
                ESP_LOGI(TAG, "Pairing button detected - performing factory reset");
                esp_zb_factory_reset();
                return;
            }
            */
            
            /* Check if we woke from GPIO interrupt */
            esp_sleep_wakeup_cause_t wake_cause = esp_sleep_get_wakeup_cause();
            if (wake_cause == ESP_SLEEP_WAKEUP_EXT1) {
                /* Woke from GPIO - log it, but continue with network join */
                trap_handle_wakeup();
            }
            
            /* Rejoin network (will be fast if already paired) */
            if (esp_zb_bdb_is_factory_new()) {
                ESP_LOGI(TAG, "Factory new device, starting network steering");
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            } else {
                ESP_LOGI(TAG, "Device has stored network info, attempting to rejoin");
                /* Try to rejoin - keep retrying without factory reset */
                esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_NETWORK_STEERING);
            }
        } else {
            s_rejoin_fail_count++;
            ESP_LOGW(TAG, "%s failed with status: %s (attempt %d/%d)", 
                     esp_zb_zdo_signal_to_string(sig_type),
                     esp_err_to_name(err_status), s_rejoin_fail_count, MAX_REJOIN_RETRIES);
            
            if (s_rejoin_fail_count >= MAX_REJOIN_RETRIES) {
                ESP_LOGW(TAG, "Too many rejoin failures (%d). Will keep retrying...", MAX_REJOIN_RETRIES);
                ESP_LOGW(TAG, "Make sure Zigbee2MQTT has 'Permit Join' enabled!");
                s_rejoin_fail_count = 0;  /* Reset counter and keep trying */
                /* Retry after longer delay */
                esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                       ESP_ZB_BDB_MODE_NETWORK_STEERING, 5000);
            } else {
                /* Retry initialization */
                esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb,
                                       ESP_ZB_BDB_MODE_INITIALIZATION, 2000);
            }
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (err_status == ESP_OK) {
            esp_zb_ieee_addr_t extended_pan_id;
            esp_zb_get_extended_pan_id(extended_pan_id);
            ESP_LOGI(TAG, "Joined network successfully (Extended PAN ID: %02x:%02x:%02x:%02x:%02x:%02x:%02x:%02x, PAN ID: 0x%04hx, Channel:%d, Short Address: 0x%04hx)",
                     extended_pan_id[7], extended_pan_id[6], extended_pan_id[5], extended_pan_id[4],
                     extended_pan_id[3], extended_pan_id[2], extended_pan_id[1], extended_pan_id[0],
                     esp_zb_get_pan_id(), esp_zb_get_current_channel(), esp_zb_get_short_address());
            s_network_joined = true;
            
            /* Enable GPIO interrupts after successful join (to avoid false triggers during boot/rejoin) */
            gpio_set_intr_type(TRAP_GPIO, GPIO_INTR_ANYEDGE);
            ESP_LOGI(TAG, "GPIO interrupts enabled for TRAP_GPIO after successful join");
            
            /* Read state with debouncing to ensure accurate reading */
            vTaskDelay(pdMS_TO_TICKS(100)); /* Small delay for GPIO stabilization */
            bool current_state = trap_read_state();
            /* Read again after small delay to debounce */
            vTaskDelay(pdMS_TO_TICKS(50));
            bool current_state_confirm = trap_read_state();
            if (current_state != current_state_confirm) {
                /* If readings differ, wait a bit more and read again */
                vTaskDelay(pdMS_TO_TICKS(100));
                current_state = trap_read_state();
            }
            
            s_last_trap_state = current_state;
            ESP_LOGI(TAG, "Reading trap state after join: %s", current_state ? "TRIGGERED" : "READY");
            
            /* Send report */
            trap_report_state(current_state);
            
            /* Schedule sleep via sleep manager task */
            s_should_sleep = true;
        } else {
            uint8_t current_channel = esp_zb_get_current_channel();
            uint32_t current_channel_mask = esp_zb_get_primary_network_channel_set();
            ESP_LOGW(TAG, "Network steering failed (status: %s). Possible reasons:", esp_err_to_name(err_status));
            ESP_LOGW(TAG, "  - No networks found in range");
            ESP_LOGW(TAG, "  - Networks found but not allowing joins");
            ESP_LOGW(TAG, "  - Security/authentication mismatch");
            ESP_LOGW(TAG, "  - Channel mismatch (coordinator on different channel)");
            ESP_LOGW(TAG, "  Current channel: %d, Channel mask: 0x%08" PRIx32, current_channel, current_channel_mask);
            ESP_LOGI(TAG, "Retrying network steering in 3 seconds...");
            ESP_LOGI(TAG, "Make sure Zigbee2MQTT has 'Permit Join' enabled!");
            esp_zb_scheduler_alarm((esp_zb_callback_t)bdb_start_top_level_commissioning_cb, ESP_ZB_BDB_MODE_NETWORK_STEERING, 3000);
        }
        break;
    case ESP_ZB_NWK_SIGNAL_PERMIT_JOIN_STATUS:
        if (err_status == ESP_OK) {
            if (*(uint8_t *)esp_zb_app_signal_get_params(p_sg_p)) {
                ESP_LOGI(TAG, "Network(0x%04hx) is open for %d seconds - device can join", esp_zb_get_pan_id(), *(uint8_t *)esp_zb_app_signal_get_params(p_sg_p));
            } else {
                ESP_LOGW(TAG, "Network(0x%04hx) closed, devices joining not allowed.", esp_zb_get_pan_id());
            }
        } else {
            ESP_LOGW(TAG, "Permit join status signal error: %s", esp_err_to_name(err_status));
        }
        break;
    case ESP_ZB_NWK_SIGNAL_DEVICE_ASSOCIATED:
        ESP_LOGI(TAG, "Device associated with network (status: %s)", esp_err_to_name(err_status));
        break;
    case ESP_ZB_COMMON_SIGNAL_CAN_SLEEP:
        ESP_LOGI(TAG, "Zigbee stack indicates device can sleep");
        break;
    default:
        ESP_LOGI(TAG, "ZDO signal: %s (0x%x), status: %s", esp_zb_zdo_signal_to_string(sig_type), sig_type,
                 esp_err_to_name(err_status));
        break;
    }
}

static void esp_zb_task(void *pvParameters)
{
    /* initialize Zigbee stack */
    esp_zb_cfg_t zb_nwk_cfg = ESP_ZB_ZED_CONFIG();
    esp_zb_init(&zb_nwk_cfg);
    
    /* Create endpoint with Binary Input cluster */
    esp_zb_ep_list_t *ep_list = esp_zb_ep_list_create();
    esp_zb_cluster_list_t *cluster_list = esp_zb_zcl_cluster_list_create();

    esp_zb_basic_cluster_cfg_t basic_cfg = {0};
    ESP_ERROR_CHECK(esp_zb_cluster_list_add_basic_cluster(
        cluster_list,
        esp_zb_basic_cluster_create(&basic_cfg),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE
    ));

    esp_zb_binary_input_cluster_cfg_t bin_cfg = {
        .out_of_service = false,
        .status_flags = 0,
        .present_value = false
    };

    ESP_ERROR_CHECK(esp_zb_cluster_list_add_binary_input_cluster(
        cluster_list,
        esp_zb_binary_input_cluster_create(&bin_cfg),
        ESP_ZB_ZCL_CLUSTER_SERVER_ROLE
    ));

    esp_zb_endpoint_config_t ep_cfg = {
        .endpoint = TRAP_ENDPOINT,
        .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .app_device_id = ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID,
        .app_device_version = 0
    };

    esp_zb_ep_list_add_ep(ep_list, cluster_list, ep_cfg);

    zcl_basic_manufacturer_info_t info = {
        .manufacturer_name = ESP_MANUFACTURER_NAME,
        .model_identifier = ESP_MODEL_IDENTIFIER,
    };

    esp_zcl_utility_add_ep_basic_manufacturer_info(ep_list, TRAP_ENDPOINT, &info);
    esp_zb_device_register(ep_list);
    
    /* Configure reporting for Binary Input PresentValue attribute */
    esp_zb_zcl_reporting_info_t reporting_info = {
        .direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI,
        .ep = TRAP_ENDPOINT,
        .cluster_id = ESP_ZB_ZCL_CLUSTER_ID_BINARY_INPUT,
        .cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
        .dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID,
        .u.send_info.min_interval = 0,
        .u.send_info.max_interval = 600,
        .u.send_info.def_min_interval = 0,
        .u.send_info.def_max_interval = 600,
        .u.send_info.delta.u8 = 1,  /* Report on any boolean change (use u8 for bool) */
        .attr_id = ESP_ZB_ZCL_ATTR_BINARY_INPUT_PRESENT_VALUE_ID,
        .manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC,
    };
    esp_zb_zcl_update_reporting_info(&reporting_info);
    ESP_LOGI(TAG, "Configured reporting for Binary Input cluster");
    
    uint32_t channel_mask = ESP_ZB_PRIMARY_CHANNEL_MASK;
    ESP_LOGI(TAG, "Setting channel mask: 0x%08" PRIx32 " (channels 11-26)", channel_mask);
    esp_err_t ret = esp_zb_set_primary_network_channel_set(channel_mask);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set channel mask: %s", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "Channel mask set successfully");
    }
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void app_main(void)
{
    ESP_LOGI(TAG, "app_main() started");
    
    esp_zb_platform_config_t config = {
        .radio_config = ESP_ZB_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_ZB_DEFAULT_HOST_CONFIG(),
    };
    ESP_ERROR_CHECK(nvs_flash_init());
    ESP_LOGI(TAG, "NVS flash initialized");
    
    ESP_ERROR_CHECK(esp_zb_platform_config(&config));
    ESP_LOGI(TAG, "Zigbee platform configured");

    /* Initialize deep sleep with GPIO wake-up */
    zb_deep_sleep_init();
    ESP_LOGI(TAG, "Deep sleep initialized");

    /* Declare ret variable for task creation */
    BaseType_t ret;

    /* Initialize GPIO interrupt handler, queue and monitor task */
    s_trap_evt_queue = xQueueCreate(10, sizeof(uint32_t));
    if (s_trap_evt_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create trap event queue");
    } else {
        ESP_LOGI(TAG, "Trap event queue created");
    }
    
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {  /* ESP_ERR_INVALID_STATE if already installed */
        ESP_LOGE(TAG, "Failed to install GPIO ISR service: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "GPIO ISR service installed");
    }
    
    err = gpio_isr_handler_add(TRAP_GPIO, trap_gpio_isr_handler, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to add GPIO ISR handler: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "GPIO interrupt handler installed for GPIO %d", TRAP_GPIO);
    }
    
    ret = xTaskCreate(trap_monitor_task, "trap_monitor", 4096, NULL, 6, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create trap monitor task");
    } else {
        ESP_LOGI(TAG, "Trap monitor task created");
    }

    ret = xTaskCreate(esp_zb_task, "Zigbee_main", 4096, NULL, 5, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create Zigbee task");
    } else {
        ESP_LOGI(TAG, "Zigbee task created - initialization complete");
    }
    
    /* Start pairing button monitor task - works even during rejoin failures */
    ret = xTaskCreate(pairing_button_task, "pairing_btn", 2048, NULL, 4, NULL);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create pairing button task");
    } else {
        ESP_LOGI(TAG, "Pairing button monitor task created - hold GPIO %d for %d ms to factory reset", PAIRING_GPIO, PAIRING_HOLD_TIME_MS);
    }
    
    /* Start sleep manager task */
    ret = xTaskCreate(sleep_manager_task, "sleep_mgr", 2048, NULL, 3, &s_sleep_task);
    if (ret != pdPASS) {
        ESP_LOGE(TAG, "Failed to create sleep manager task");
    } else {
        ESP_LOGI(TAG, "Sleep manager task created");
    }
}
